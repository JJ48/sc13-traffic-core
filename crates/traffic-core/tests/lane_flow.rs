//! The lane-flow rules (`traffic_core::lane_flow`: cars do not stop dead at green lights when they
//! cannot merge over), on the small grid (4 x 3 junctions, a signal at
//! (2, 1)) at the live tick of 2 s with the flow pack on. The approach is segment 4 eastbound:
//! its left is segment 15, straight on segment 5, its right segment 11.
mod common;

use common::*;
use std::collections::BTreeMap;
use traffic_contract::*;
use traffic_core::rules::{
    Rules, SignalController, SignalInputs, SignalKind, SignalPhase, SignalState,
};
use traffic_core::{lane_flow, Config, Core};

/// Group 0 (the approach) green for `green_s` of each 120 s, from `from_s` on; group 1 the rest.
#[derive(Debug)]
struct Fixed {
    from_s: f32,
    green_s: f32,
}

impl Fixed {
    fn set(&self, s: &mut SignalState) {
        let t = (s.aux[0] - self.from_s).rem_euclid(120.0);
        let (phase, lights) = if t < self.green_s {
            (SignalPhase::Green0, [Light::Green, Light::Red])
        } else if t < self.green_s + 4.0 {
            (SignalPhase::Yellow0, [Light::Yellow, Light::Red])
        } else if t < self.green_s + 6.0 {
            (SignalPhase::AllRed { next: 1 }, [Light::Red, Light::Red])
        } else if t < 114.0 {
            (SignalPhase::Green1, [Light::Red, Light::Green])
        } else if t < 118.0 {
            (SignalPhase::Yellow1, [Light::Red, Light::Yellow])
        } else {
            (SignalPhase::AllRed { next: 0 }, [Light::Red, Light::Red])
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
        self.set(s);
    }
    fn update(&self, s: &mut SignalState, i: &SignalInputs) {
        s.aux[0] = (s.aux[0] + i.dt_s) % 120.0;
        s.in_phase_s += i.dt_s;
        self.set(s);
    }
}

const APPROACH: u32 = 4;
const LEFT: u32 = 30;
const STRAIGHT: u32 = 10;
/// Buildings upstream on segment 3 a to b, and beside segment 4 a to b (with a lot).
const UPSTREAM: u32 = 6;
const LOT_BUILDING: u32 = 8;

fn network(exit_m: f32) -> Network {
    let g = grid(4, 3, 150.0, 2, &[(2, 1)], false);
    let len = g.net.segments[APPROACH as usize].length_m;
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
        param: 1.0 - exit_m / len,
    });
    add_lots(&mut with, 2);
    let mut lot = with.lots[with.buildings[b].lot.unwrap() as usize].clone();
    lot.connectors.truncate(1);
    lot.curves.truncate(1);
    one.buildings[b].lot = Some(0);
    one.lots = vec![lot];
    one
}

struct Case {
    rules: u8,
    flow_pack: u8,
    threads: usize,
    signal: Fixed,
    exit_m: f32,
    /// (id, origin, dest, at s).
    trips: Vec<(u32, u32, u32, f64)>,
    frames: u64,
    /// Every vehicle of the approach's kerb lane asks for the inner lane, each tick.
    all_ask: bool,
    /// Every trip has given up `MISS_MAX` turns already.
    spent: bool,
}

impl Case {
    fn new(rules: u8, trips: Vec<(u32, u32, u32, f64)>) -> Self {
        Self {
            rules,
            flow_pack: 1,
            threads: 2,
            // Green all the while the cases last but for a short red.
            signal: Fixed {
                from_s: 0.0,
                green_s: 90.0,
            },
            exit_m: 60.0,
            trips,
            frames: 600,
            all_ask: false,
            spent: false,
        }
    }
}

#[derive(Default, Debug)]
struct Seen {
    /// Ticks stood on the approach's green, by a vehicle in a lane without its next movement.
    wrong_stood_on_green: BTreeMap<u32, u32>,
    /// Answers to an asker begun on the approach's green, the vehicle having driven at
    /// `ANSWER_BELOW_M_S` or more the tick before.
    answered_moving: u32,
    /// The segment each trip was on after the approach.
    onto: BTreeMap<u32, u32>,
    delivered: Vec<u32>,
    missed: BTreeMap<u32, u8>,
    hash: u64,
}

fn run(c: Case) -> Seen {
    let net = network(c.exit_m);
    let mut cfg = Config {
        tick_s: 2.0,
        threads: c.threads,
        max_vehicles: 256,
        ..Config::default()
    };
    cfg.net.lots = true;
    let mut rules = Rules::lane3(SignalKind::Actuated);
    rules.signals = Box::new(c.signal);
    let mut core = Core::new(cfg, rules);
    core.p.flow_pack = c.flow_pack;
    core.lane_flow = c.rules;
    core.rebuild(&net);
    for g in 0..net.seat_groups.len() as u32 {
        core.set_free_seats(SimTime(0), g, 60).unwrap();
    }
    for &(id, from, to, at) in &c.trips {
        let mut t = trip(id, from, &[to], 10.0);
        // The live braking (three times the dataset's).
        t.vehicle.braking_m_s2 = 0.36;
        core.add_trip(SimTime((at * 1e6) as u64), &t).unwrap();
    }
    let mut seen = Seen::default();
    // Per trip: its speed and whether its lane had green, a tick ago; whether it answered.
    let mut was: BTreeMap<u32, (f32, bool, bool)> = BTreeMap::new();
    let mut on_approach: Vec<u32> = Vec::new();
    for _ in 0..c.frames {
        if c.spent {
            for v in &mut core.veh {
                v.missed = lane_flow::MISS_MAX;
            }
        }
        if c.all_ask {
            for (i, v) in core.veh.iter_mut().enumerate() {
                let Some(ln) = core.net.lanes.get(v.lane as usize) else {
                    continue;
                };
                if v.phase == traffic_core::state::Phase::Driving
                    && !ln.is_box()
                    && !ln.is_lot()
                    && core.net.node_segment[ln.node as usize] == APPROACH
                    && ln.lane_no == 1
                {
                    v.ask_lane = core.net.lane_of(ln.node, 0);
                    core.lists.let_in[v.ask_lane as usize] = traffic_core::state::LetIn {
                        slot: i as u32,
                        to_end: core.net.abreast_to_end(v.lane, v.ask_lane, ln.length - v.s),
                        len: v.trip.vehicle.length_m,
                    };
                }
            }
        }
        core.step(SimDuration::from_secs_f64(2.0), &mut AcceptAll);
        let o = core.output();
        for e in o.events {
            if let Event::Delivered { trip, .. } = e.event {
                seen.delivered.push(trip.0);
            }
        }
        let mut now = Vec::new();
        for v in o.vehicles {
            if let Place::Road {
                segment, direction, ..
            } = v.place
            {
                if segment == APPROACH && direction == Direction::AToB {
                    now.push(v.trip.0);
                } else if on_approach.contains(&v.trip.0) {
                    seen.onto.insert(v.trip.0, segment);
                }
            }
        }
        on_approach.retain(|t| !seen.onto.contains_key(t) && !now.contains(t));
        on_approach.extend(now);
        for (i, v) in core.veh.iter().enumerate() {
            if v.phase != traffic_core::state::Phase::Driving {
                continue;
            }
            let id = v.trip.trip.0;
            let m = seen.missed.entry(id).or_default();
            *m = (*m).max(v.missed);
            let ln = &core.net.lanes[v.lane as usize];
            let green = !ln.is_box()
                && traffic_core::junction::approach_light(&core.net, &core.sig, v.lane)
                    == Some(Light::Green);
            let none = traffic_core::rules::NONE;
            let answers = v.answer != none;
            if let Some((v0, green0, answered)) = was.insert(id, (v.v, green, answers)) {
                seen.answered_moving +=
                    u32::from(answers && !answered && green0 && v0 >= lane_flow::ANSWER_BELOW_M_S);
            }
            let ix = v.route_pos as usize;
            if green && v.ncommit == 0 && ix + 1 < v.route_len as usize {
                let next = core.route_nodes(i)[ix + 1];
                let net = &core.net;
                let reaches = net
                    .movements_of_lane(v.lane)
                    .iter()
                    .any(|&m| net.edge_to[net.movements[m as usize].edge as usize] == next);
                if !reaches && v.v < core.p.standing_speed {
                    *seen.wrong_stood_on_green.entry(id).or_default() += 1;
                }
            }
        }
        remove_ended(&mut core);
        core.check_invariants().unwrap();
    }
    seen.hash = core.state_hash();
    seen
}

/// A dense stream to the left (the inner lane) and `n` vehicles out of the lot into the kerb
/// lane that want the left too.
fn crowd(n: u32) -> Vec<(u32, u32, u32, f64)> {
    let mut t: Vec<_> = (0..40)
        .map(|k| (k, UPSTREAM, LEFT, f64::from(k) * 5.0))
        .collect();
    t.extend((0..n).map(|k| (100 + k, LOT_BUILDING, LEFT, 40.0 + f64::from(k) * 17.0)));
    t.extend((0..n).map(|k| (200 + k, UPSTREAM, STRAIGHT, 30.0 + f64::from(k) * 9.0)));
    t
}

#[test]
fn a_wrong_lane_does_not_stand_on_its_green() {
    let before = run(Case::new(0, crowd(12)));
    let after = run(Case::new(lane_flow::ALL, crowd(12)));
    let sum = |s: &Seen| s.wrong_stood_on_green.values().sum::<u32>();
    println!("before: {:?}", before.wrong_stood_on_green);
    println!(
        "after: {:?}, missed {:?}",
        after.wrong_stood_on_green, after.missed
    );
    assert!(sum(&before) > 0, "the case does not show the fault");
    assert!(
        sum(&after) * 4 <= sum(&before),
        "stood on green in a wrong lane: {} ticks, {} before",
        sum(&after),
        sum(&before)
    );
    // Whoever gave its turn up went straight on by its lane and got there all the same.
    let gave_up: Vec<u32> = after
        .missed
        .iter()
        .filter(|m| *m.1 > 0)
        .map(|m| *m.0)
        .collect();
    assert!(!gave_up.is_empty(), "no turn was given up while driving");
    assert!(gave_up.iter().any(|t| after.onto.get(t) == Some(&5)));
    assert_eq!(after.delivered.len(), 64, "every trip arrives");
}

#[test]
fn a_moving_lane_does_not_brake_on_its_green_for_an_asker() {
    let of = |rules| {
        // A stream to the left 9 s apart, and one straight on 7 s apart, that asks all along.
        let mut trips: Vec<_> = (0..40)
            .map(|k| (k, UPSTREAM, LEFT, f64::from(k) * 9.0))
            .collect();
        trips.extend((0..50).map(|k| (200 + k, UPSTREAM, STRAIGHT, f64::from(k) * 7.0)));
        run(Case {
            all_ask: true,
            ..Case::new(rules, trips)
        })
        .answered_moving
    };
    let (before, without) = (of(0), of(lane_flow::ALL & !lane_flow::ANSWER));
    println!("answers from a moving lane: {before} in v1.0, {without} without ANSWER");
    assert!(
        before > 0 && without > 0,
        "the case does not show the fault"
    );
    assert_eq!(of(lane_flow::ALL), 0);
}

#[test]
fn giving_a_turn_up_is_bounded() {
    let s = run(Case {
        frames: 1200,
        ..Case::new(lane_flow::ALL, crowd(40))
    });
    println!("turns given up: {:?}", s.missed);
    assert!(s.missed.values().all(|&m| m <= lane_flow::MISS_MAX));
    assert_eq!(s.delivered.len(), 120, "every trip arrives, none loops");
    // A trip that has used them up gives no other up while driving, and arrives too.
    let s = run(Case {
        frames: 1200,
        spent: true,
        ..Case::new(lane_flow::ALL, crowd(40))
    });
    assert!(s.missed.values().all(|&m| m == lane_flow::MISS_MAX));
    assert_eq!(s.delivered.len(), 120);
}

/// CONTRACT 27.14 (j), as the host drives it: a lone vehicle in the lane that does not reach
/// its next segment, anywhere on a green approach. Where its place in the other lane is found in
/// the very tick it is planned on from its own, it does one of the two. (It did both, and then
/// stood at its line planning and changing lanes every tick, for good.)
#[test]
fn a_plan_from_its_lane_and_the_change_out_of_it_are_not_both_made() {
    use traffic_contract::embedded::*;
    let net = grid(4, 3, 150.0, 2, &[(2, 1)], false).net;
    let turns: Vec<_> = net
        .junctions
        .iter()
        .flat_map(|j| &j.turns)
        .filter(|t| t.from_segment.0 == APPROACH && t.from_direction == Direction::AToB)
        .collect();
    let (mut runs, mut direct, mut lost) = (0, 0, Vec::new());
    for lane in [0u8, 1] {
        // An exit only the other lane reaches.
        let exit = turns
            .iter()
            .find(|t| {
                !turns
                    .iter()
                    .any(|o| o.to_segment == t.to_segment && o.from_lane == lane)
            })
            .expect("a turn of the other lane alone");
        for k in 0..100u32 {
            let (at, speed) = (
                40.0 + (k / 4) as f32 * 4.0,
                [2.0, 5.0, 8.0, 11.0][k as usize % 4],
            );
            let mut c = Core::host_default(1, 64, 1);
            let all: Vec<u32> = (0..net.junctions.len() as u32).collect();
            c.set_own_signals(&all);
            c.set_hold_arrivals(false);
            c.p.flow_pack = 1;
            c.build_embedded(&net, &LaneLengths::default());
            let mut route = Route::default();
            route.next[0] = exit.to_segment.0;
            route.len = 1;
            route.stop = Some(Stop {
                segment: exit.to_segment.0,
                direction: exit.to_direction,
                offset_m: 60.0,
                road_types: u64::MAX,
                reach_before_m: STOP_REACH_PRESENT,
                either_direction: false,
            });
            let car = VehicleImport {
                key: VehicleKey { slot: 1, stamp: 1 },
                trip: TripId(1),
                vehicle: VehicleType {
                    braking_m_s2: 0.36,
                    ..trip(1, UPSTREAM, &[STRAIGHT], 13.0).vehicle
                },
                place: Place::Road {
                    segment: APPROACH,
                    direction: Direction::AToB,
                    lane,
                    offset_m: at,
                },
                speed_m_s: speed,
                route,
                entering: false,
            };
            c.take_over(c.clock(), &[car]);
            let (mut there, mut hb, mut path) = (false, Vec::new(), Vec::new());
            for _ in 0..600 {
                c.begin_frame(&[], &[]);
                c.advance(SimDuration(2_000_000));
                c.check_invariants().unwrap();
                there |= c
                    .reports()
                    .iter()
                    .any(|r| r.kind == ReportKind::ReachedStop);
                hb.clear();
                c.handback(&mut hb);
                if let Some(Place::Road { segment, .. }) = hb.first().map(|h| h.place) {
                    if path.last() != Some(&segment) {
                        path.push(segment);
                    }
                }
            }
            runs += 1;
            direct += u32::from(path == [APPROACH, exit.to_segment.0]);
            if !there {
                lost.push((lane, at, speed, path));
            }
        }
    }
    println!("{runs} vehicles, {direct} made the turn at once, never there: {lost:?}");
    assert!(lost.is_empty());
    assert!(direct < runs, "none was planned on from its lane");
}

/// On a road of five blocks: the first segment (5 to 8) a lone vehicle bound left at the end
/// of the fourth drives in the inner lane on.
fn inner_from(rules: u8) -> u32 {
    let g = grid(6, 3, 150.0, 2, &[(4, 1)], false);
    let mut core = Core::new(
        Config {
            tick_s: 2.0,
            threads: 1,
            max_vehicles: 16,
            ..Config::default()
        },
        Rules::lane3(SignalKind::Actuated),
    );
    core.p.flow_pack = 1;
    core.lane_flow = rules;
    core.rebuild(&g.net);
    for k in 0..g.net.seat_groups.len() as u32 {
        core.set_free_seats(SimTime(0), k, 5).unwrap();
    }
    core.add_trip(SimTime(0), &trip(1, 10, &[50], 10.0))
        .unwrap();
    let mut first = None;
    for _ in 0..400 {
        core.step(SimDuration::from_secs_f64(2.0), &mut AcceptAll);
        for v in core.output().vehicles {
            if let Place::Road { segment, lane, .. } = v.place {
                if (5..=8).contains(&segment) && lane == 0 {
                    first.get_or_insert(segment);
                }
            }
        }
    }
    first.expect("it turned left from the inner lane")
}

#[test]
fn it_gets_over_roads_ahead_of_its_turn() {
    let (before, after) = (inner_from(0), inner_from(lane_flow::ALL));
    println!("in the inner lane from segment {after}, {before} in v1.0 (the turn: after 8)");
    assert!(after < before);
}

#[test]
fn without_the_flow_pack_the_rules_change_nothing() {
    let off = |rules| {
        run(Case {
            flow_pack: 2,
            ..Case::new(rules, crowd(12))
        })
        .hash
    };
    assert_eq!(off(0), off(lane_flow::ALL));
}

#[test]
fn the_rules_do_not_depend_on_the_threads() {
    let of = |threads| {
        run(Case {
            threads,
            ..Case::new(lane_flow::ALL, crowd(12))
        })
        .hash
    };
    assert_eq!(of(1), of(4));
}
