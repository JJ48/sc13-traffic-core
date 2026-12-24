//! CONTRACT 27.8 and 27.10's bench cases on the small grid (4 x 3 junctions, a fixed-time
//! signal at (2, 1)). The approach is segment 4 eastbound; its left is segment 15
//! northbound, its right segment 11 southbound, straight on segment 5.
//! - 27.8: a lot's exit 15 m before the line, the vehicle needing the inner lane for its left,
//!   a queue standing in that lane through the red. It leaves within one cycle by its own
//!   lane's movement and reaches its stop.
//! - 27.10 (i): the same with the exit beside the queue's fourth vehicle: it is let over
//!   before the line, or 27.8 takes it at the line in the green; which one is printed.
//! - 27.10 (ii): three lanes, a queue in the middle lane, two askers from both sides of it.
//! - In every case: no two vehicles of one lane overlap in any frame.
mod common;

use common::*;
use traffic_contract::*;
use traffic_core::rules::{
    Rules, SignalController, SignalInputs, SignalKind, SignalPhase, SignalState,
};
use traffic_core::{Config, Core};

/// A fixed cycle of `CYCLE_S`: group 1 green first, then group 0.
#[derive(Debug)]
struct Fixed;
const CYCLE_S: f32 = 200.0;
/// Group 1 green until 5 s before here, yellow 3 s, all red 2 s; group 0 green from
/// `G0_FROM_S` for 60 s, yellow 3 s, all red to the cycle's end.
const G0_FROM_S: f32 = 120.0;

impl Fixed {
    fn set(s: &mut SignalState, hold: bool) {
        let t = s.aux[0];
        let (phase, lights) = if hold {
            (SignalPhase::AllRed { next: 0 }, [Light::Red, Light::Red])
        } else if t < G0_FROM_S - 5.0 {
            (SignalPhase::Green1, [Light::Red, Light::Green])
        } else if t < G0_FROM_S - 2.0 {
            (SignalPhase::Yellow1, [Light::Red, Light::Yellow])
        } else if t < G0_FROM_S {
            (SignalPhase::AllRed { next: 0 }, [Light::Red, Light::Red])
        } else if t < G0_FROM_S + 60.0 {
            (SignalPhase::Green0, [Light::Green, Light::Red])
        } else if t < G0_FROM_S + 63.0 {
            (SignalPhase::Yellow0, [Light::Yellow, Light::Red])
        } else {
            (SignalPhase::AllRed { next: 1 }, [Light::Red, Light::Red])
        };
        if s.phase != phase {
            s.in_phase_s = 0.0;
        }
        s.phase = phase;
        s.lights = lights;
    }
}

impl SignalController for Fixed {
    fn reset(&self, s: &mut SignalState) {
        *s = SignalState::default();
        Self::set(s, false);
    }
    fn update(&self, s: &mut SignalState, i: &SignalInputs) {
        s.aux[0] = (s.aux[0] + i.dt_s) % CYCLE_S;
        s.in_phase_s += i.dt_s;
        Self::set(s, i.box_hold);
    }
}

const APPROACH: u32 = 4;
/// Seat groups: on the left (segment 15 a→b), straight on (segment 5 a→b), on the right
/// (segment 11 b→a).
const LEFT: u32 = 30;
const STRAIGHT: u32 = 10;
const RIGHT: u32 = 23;
/// Buildings: upstream on segment 3 a→b; the lot's on segment 4 a→b; on segment 14 b→a
/// (southbound into (1, 1), whose left lands in the approach's inner lane).
const UPSTREAM: u32 = 6;
const LOT_BUILDING: u32 = 8;
const NORTH: u32 = 29;

/// The grid with `lanes` lanes and one lot, building 8's, its exit `exit_m` before the line.
fn network(lanes: u8, exit_m: f32) -> Network {
    let g = grid(4, 3, 150.0, lanes, &[(2, 1)], false);
    let seg_len = g.net.segments[APPROACH as usize].length_m;
    let mut one = g.net.clone();
    one.lots.clear();
    for b in &mut one.buildings {
        b.lot = None;
    }
    let mut with = one.clone();
    let b = LOT_BUILDING as usize;
    with.buildings[b].curb = Some(CurbAccess {
        segment: SegmentId(APPROACH),
        direction: Direction::AToB,
        param: 1.0 - exit_m / seg_len,
    });
    add_lots(&mut with, 2);
    let lot_ix = with.buildings[b].lot.expect("the lot building has a lot");
    let mut lot = with.lots[lot_ix as usize].clone();
    lot.connectors.truncate(1);
    lot.curves.truncate(1);
    one.buildings[b].lot = Some(0);
    one.lots = vec![lot];
    one
}

#[derive(Clone, Copy)]
struct Trip {
    id: u32,
    origin: u32,
    dest: u32,
    at_s: f64,
}

struct Case {
    lanes: u8,
    exit_m: f32,
    trips: Vec<Trip>,
    /// The trips whose outcome is kept.
    watch: Vec<u32>,
    head_goes: bool,
    let_over: bool,
    hold_to_place: bool,
    let_many: bool,
}

#[derive(Clone, Copy, Debug, Default)]
struct Outcome {
    /// When it first stood within 6 m of the line, s, and in which lane.
    at_line: Option<(f64, u8)>,
    /// The lane it was in on the approach first, and each change on it (time, new lane).
    first_lane: Option<u8>,
    changes: [Option<(f64, u8)>; 2],
    /// When it left the approach, s, and the segment it was on next.
    left: Option<(f64, u32)>,
    delivered: Option<f64>,
}

struct Run {
    out: Vec<Outcome>,
    replans: u32,
    /// 27.10: asks begun, askers in, asks lapsed.
    lets: [u32; 3],
    /// Every vehicle that left the approach: (time, trip, lane it left from).
    order: Vec<(f64, u32, u8)>,
    /// Frames where some lane had two or more askers answered at once.
    lanes_two_answered: u32,
}

fn run(case: &Case) -> Run {
    let net = network(case.lanes, case.exit_m);
    let mut cfg = Config {
        tick_s: 0.5,
        threads: 2,
        max_vehicles: 256,
        ..Config::default()
    };
    cfg.net.lots = true;
    cfg.net.lane_use.head_goes = case.head_goes;
    cfg.net.lane_use.let_over = case.let_over;
    cfg.net.lane_use.hold_to_place = case.hold_to_place;
    cfg.net.lane_use.let_many = case.let_many;
    let mut rules = Rules::lane3(SignalKind::Actuated);
    rules.signals = Box::new(Fixed);
    let mut core = Core::new(cfg, rules);
    // The cases are timed with the dataset's acceleration: the flow pack (its
    // `FLOW_ACCEL_SCALE`) off.
    core.p.flow_pack = 2;
    core.rebuild(&net);
    for gi in 0..net.seat_groups.len() as u32 {
        core.set_free_seats(SimTime(0), gi, 50).unwrap();
    }
    for t in &case.trips {
        let at = SimTime((t.at_s * 1e6) as u64);
        core.add_trip(at, &trip(t.id, t.origin, &[t.dest], 10.0))
            .unwrap();
    }
    let len = car(10.0).length_m;
    let lane_len = net.segments[APPROACH as usize].length_m;
    let mut out = vec![Outcome::default(); case.watch.len()];
    let mut on_approach: std::collections::HashMap<u32, u8> = Default::default();
    let mut order = Vec::new();
    let mut lanes_two_answered = 0u32;
    for f in 0..2400u64 {
        core.step(SimDuration::from_secs_f64(1.0), &mut AcceptAll);
        let t = (f + 1) as f64;
        let o = core.output();
        for e in o.events {
            if let Event::Delivered { trip, .. } = e.event {
                if let Some(k) = case.watch.iter().position(|&w| w == trip.0) {
                    out[k].delivered.get_or_insert(t);
                }
            }
        }
        // No two vehicles of one lane overlap.
        let mut on_lanes: Vec<(u32, u8, u8, f32, u32)> = Vec::new();
        let mut now_on: std::collections::HashMap<u32, u8> = Default::default();
        for v in o.vehicles {
            if let Place::Road {
                segment,
                direction,
                lane,
                offset_m,
            } = v.place
            {
                if v.state != VehicleState::Ended {
                    on_lanes.push((segment, direction as u8, lane, offset_m, v.trip.0));
                }
                if segment == APPROACH && direction == Direction::AToB {
                    now_on.insert(v.trip.0, lane);
                }
            }
            if let Some(k) = case.watch.iter().position(|&w| w == v.trip.0) {
                let w = &mut out[k];
                match v.place {
                    Place::Road {
                        segment,
                        direction: Direction::AToB,
                        lane,
                        offset_m,
                    } if segment == APPROACH => {
                        match w.first_lane {
                            None => w.first_lane = Some(lane),
                            Some(_) => {
                                let last = w
                                    .changes
                                    .iter()
                                    .flatten()
                                    .last()
                                    .map_or(w.first_lane.unwrap(), |c| c.1);
                                if lane != last {
                                    if let Some(c) = w.changes.iter_mut().find(|c| c.is_none()) {
                                        *c = Some((t, lane));
                                    }
                                }
                            }
                        }
                        if w.at_line.is_none() && lane_len - offset_m < 6.0 && v.speed_m_s < 0.1 {
                            w.at_line = Some((t, lane));
                        }
                    }
                    Place::Road { segment, .. } if w.first_lane.is_some() && w.left.is_none() => {
                        w.left = Some((t, segment));
                    }
                    _ => {}
                }
            }
        }
        for (trip, lane) in &on_approach {
            if !now_on.contains_key(trip) {
                order.push((t, *trip, *lane));
            }
        }
        on_approach = now_on;
        on_lanes.sort_by(|a, b| {
            (a.0, a.1, a.2)
                .cmp(&(b.0, b.1, b.2))
                .then(a.3.total_cmp(&b.3))
        });
        for w in on_lanes.windows(2) {
            let (a, b) = (w[0], w[1]);
            if (a.0, a.1, a.2) == (b.0, b.1, b.2) {
                assert!(
                    b.3 - len >= a.3 - 0.05,
                    "t {t}: trips {} and {} overlap on segment {} lane {} ({:.2}, {:.2})",
                    a.4,
                    b.4,
                    a.0,
                    a.2,
                    a.3,
                    b.3
                );
            }
        }
        // B2: the askers answered per lane at this frame (a vehicle answers one at most: its
        // one `answer`); no asker has two answering vehicles; frames where some lane has two
        // or more askers answered at once.
        {
            let mut per: std::collections::BTreeMap<u32, u32> = Default::default();
            let mut askers: std::collections::BTreeMap<u32, u32> = Default::default();
            for w in &core.veh {
                if w.phase == traffic_core::state::Phase::Driving
                    && w.answer != traffic_core::rules::NONE
                {
                    *per.entry(w.lane).or_default() += 1;
                    *askers.entry(w.answer).or_default() += 1;
                }
            }
            assert!(
                askers.values().all(|&n| n == 1),
                "t {t}: an asker with two answering vehicles: {askers:?}"
            );
            if per.values().any(|&n| n >= 2) {
                lanes_two_answered += 1;
            }
        }
        remove_ended(&mut core);
        if let Err(e) = core.check_invariants() {
            panic!("t {t}: {e}");
        }
        if out.iter().all(|w| w.delivered.is_some()) {
            break;
        }
    }
    let lets = core.let_stats.iter().fold([0u32; 3], |mut a, c| {
        for k in 0..3 {
            a[k] += c[k];
        }
        a
    });
    Run {
        out,
        replans: core.head_replans.iter().map(|c| c[0] + c[1]).sum(),
        lets,
        order,
        lanes_two_answered,
    }
}

/// The queue: `n` vehicles from upstream, bound for `dest`, 4 s apart from time 0.
fn queue(n: u32, dest: u32) -> Vec<Trip> {
    (0..n)
        .map(|q| Trip {
            id: q,
            origin: UPSTREAM,
            dest,
            at_s: f64::from(q) * 4.0,
        })
        .collect()
}

const LOT_TRIP: u32 = 100;

fn case_27_8(exit_m: f32, head_goes: bool, let_over: bool) -> Case {
    let mut trips = queue(8, LEFT);
    trips.push(Trip {
        id: LOT_TRIP,
        origin: LOT_BUILDING,
        dest: LEFT,
        at_s: 40.0,
    });
    Case {
        lanes: 2,
        exit_m,
        trips,
        watch: vec![LOT_TRIP],
        head_goes,
        let_over,
        hold_to_place: true,
        let_many: true,
    }
}

#[test]
fn head_of_a_wrong_lane_goes_where_its_lane_goes() {
    // 27.8 alone (no asking), and without it.
    let on = run(&case_27_8(15.0, true, false));
    let off = run(&case_27_8(15.0, false, false));
    let (o, f) = (on.out[0], off.out[0]);
    println!("27.8 on: {o:?}, re-plans at once {}", on.replans);
    println!("27.8 off: {f:?}, re-plans at once {}", off.replans);
    let (at, lane) = o.at_line.expect("the lot's vehicle reached the line");
    assert_eq!(lane, 1, "it reached the line in the kerb lane");
    let (left, onto) = o.left.expect("it left the approach");
    assert!(
        left - at <= f64::from(CYCLE_S),
        "it stood {} s at the line",
        left - at
    );
    // By its own lane's movement: straight on, segment 5, and not before the green.
    assert_eq!(onto, 5, "it left by a movement its lane does not have");
    assert!(left >= f64::from(G0_FROM_S), "it crossed in the red");
    assert!(o.delivered.is_some(), "it never reached its stop");
    assert!(on.replans >= 1);
    assert_eq!(off.replans, 0);
    // Without 27.8 it holds its lane at the line for the step's wait before it plans again.
    let (off_at, _) = f.at_line.unwrap();
    let (off_left, _) = f.left.unwrap();
    assert!(
        off_left - off_at >= 180.0,
        "without 27.8 it left after {} s",
        off_left - off_at
    );
    // With 27.10 on as well.
    let r = run(&case_27_8(15.0, true, true));
    println!(
        "with 27.10: {:?}, re-plans at once {}, asks/in/lapsed {:?}",
        r.out[0], r.replans, r.lets
    );
    assert!(r.out[0].delivered.is_some());
}

#[test]
fn a_queue_lets_a_vehicle_over() {
    // (i) The exit beside the queue's fourth vehicle (8 cars stand about 62 m deep).
    for (let_over, name) in [(true, "27.10 on"), (false, "27.10 off")] {
        let r = run(&case_27_8(28.0, true, let_over));
        let o = r.out[0];
        let let_in = o.changes[0].is_some_and(|c| c.1 == 0);
        println!(
            "(i) {name}: {o:?}, re-plans at once {}, asks/in/lapsed {:?}: {}",
            r.replans,
            r.lets,
            if let_in {
                "let over before the line"
            } else {
                "27.8's detour at the line"
            }
        );
        assert!(
            o.delivered.is_some(),
            "(i) {name}: it never reached its stop"
        );
        let (left, onto) = o.left.expect("it left the approach");
        assert!(
            left <= f64::from(G0_FROM_S + 60.0),
            "(i) {name}: not in the first green"
        );
        if let_in {
            assert_eq!(onto, 15, "(i) let over, it turns left");
            // The lane cut into is not starved: the asker took one place among its vehicles.
            let lefts: Vec<u32> = r.order.iter().filter(|x| x.2 == 0).map(|x| x.1).collect();
            println!("(i) {name}: the inner lane's order out: {lefts:?}");
        }
    }
    // (ii) Three lanes, a queue of 8 going straight in the middle lane; one asker from the
    // inner lane bound right, one from the kerb lane (the lot, beside the queue) bound left.
    let mut trips = queue(8, STRAIGHT);
    trips.push(Trip {
        id: 200,
        origin: NORTH,
        dest: RIGHT,
        at_s: 40.0,
    });
    trips.push(Trip {
        id: LOT_TRIP,
        origin: LOT_BUILDING,
        dest: LEFT,
        at_s: 40.0,
    });
    let case = Case {
        lanes: 3,
        exit_m: 28.0,
        trips,
        watch: vec![200, LOT_TRIP],
        head_goes: true,
        let_over: true,
        hold_to_place: true,
        let_many: true,
    };
    let r = run(&case);
    for (k, w) in r.out.iter().enumerate() {
        println!("(ii) trip {}: {w:?}", case.watch[k]);
        assert!(
            w.delivered.is_some(),
            "(ii) trip {} never reached its stop",
            case.watch[k]
        );
    }
    println!(
        "(ii) re-plans at once {}, asks/in/lapsed {:?}",
        r.replans, r.lets
    );
    let mids: Vec<u32> = r.order.iter().filter(|x| x.2 == 1).map(|x| x.1).collect();
    println!("(ii) the middle lane's order out: {mids:?}");
}

#[test]
fn an_answered_asker_holds_to_the_place() {
    // B1: the lot's exit 45 m before the line, beside the queue standing at the red; on the
    // green the queue creeps on. With `hold_to_place` an answered asker keeps level with its
    // place and moves over when it fits; the run without it is printed beside.
    let mut runs = Vec::new();
    for hold in [true, false] {
        let mut case = case_27_8(45.0, true, true);
        // Leave at 50 s so the queue in lane 0 is already standing at the red when the lot
        // vehicle joins and it can brake for its place within its own `b_max`.
        case.trips.last_mut().unwrap().at_s = 50.0;
        case.hold_to_place = hold;
        let r = run(&case);
        let lefts: Vec<u32> = r.order.iter().filter(|x| x.2 == 0).map(|x| x.1).collect();
        println!(
            "B1 hold_to_place {hold}: {:?}, asks/in/lapsed {:?}, the inner lane's order out {lefts:?}",
            r.out[0], r.lets
        );
        assert!(
            r.out[0].delivered.is_some(),
            "hold {hold}: it never reached its stop"
        );
        runs.push(r);
    }
    let (on, off) = (&runs[0], &runs[1]);
    let o = on.out[0];
    let change = o.changes[0].expect("B1: it changed lanes on the approach");
    assert_eq!(change.1, 0, "B1: it moved into the inner lane");
    assert!(
        o.at_line.is_none_or(|(at, _)| change.0 <= at),
        "B1: it reached the line first"
    );
    assert_eq!(o.left.map(|l| l.1), Some(15), "B1: let over, it turns left");
    assert_eq!(on.lets[2], 0, "B1: no ask lapsed");
    assert!(
        on.lets[1] > off.lets[1],
        "B1: more asks ended in the lane than without it ({:?} vs {:?})",
        on.lets,
        off.lets
    );
}

#[test]
fn a_queue_lets_two_from_the_lot_in_at_once() {
    // B2 (1) (`let_many`) with B1 (`hold_to_place`): two vehicles leave the lot 6 s apart
    // onto the kerb lane, both bound left, beside a standing queue of 8 in the inner lane.
    let case = |exit_m: f32, let_many: bool| {
        let mut c = case_27_8(exit_m, true, true);
        c.trips.push(Trip {
            id: LOT_TRIP + 1,
            origin: LOT_BUILDING,
            dest: LEFT,
            at_s: 46.0,
        });
        c.watch.push(LOT_TRIP + 1);
        c.let_many = let_many;
        c
    };
    for exit_m in [45.0, 60.0] {
        for let_many in [false, true] {
            let r = run(&case(exit_m, let_many));
            let inner: Vec<u32> = r.order.iter().filter(|x| x.2 == 0).map(|x| x.1).collect();
            let into: Vec<Option<f64>> = r
                .out
                .iter()
                .map(|w| w.changes.iter().flatten().find(|c| c.1 == 0).map(|c| c.0))
                .collect();
            println!(
                "exit {exit_m} let_many {let_many}: let into the inner lane at {into:?}; left {:?}; asks/in/lapsed {:?}; the inner lane's order out {inner:?}",
                r.out.iter().map(|w| w.left).collect::<Vec<_>>(),
                r.lets
            );
            println!(
                "  frames with two askers answered at once in one lane: {}",
                r.lanes_two_answered
            );
            assert!(
                r.out.iter().all(|w| w.delivered.is_some()),
                "exit {exit_m} let_many {let_many}: a lot vehicle never arrived"
            );
            if let_many {
                assert!(
                    r.lanes_two_answered > 0,
                    "exit {exit_m}: with let_many the lane never answered two at once"
                );
            } else {
                assert_eq!(
                    r.lanes_two_answered, 0,
                    "exit {exit_m}: one let-in per lane without let_many"
                );
            }
        }
    }
}
