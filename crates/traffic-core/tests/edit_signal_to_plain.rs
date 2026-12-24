//! The player deleted the two cross streets of a
//! 4-way signalled junction, leaving a plain 2-way node (no signal, no approach records), and
//! cars still stopped where the junction had been. The step's side of it: a mid-session
//! `build_embedded` that turns a signalled 4-way into a 2-way node while vehicles are queued at
//! its red line, approaching it and in its box must leave no vehicle waiting for the removed
//! signal, an old box conflict, a stale request, grant or stop: every vehicle on the through
//! road drives on to its stop.
use traffic_contract::embedded::{self, EmbeddedStep, Handback};
use traffic_contract::*;
use traffic_core::rules::{Rules, SignalKind};
use traffic_core::{Config, Core};

const W: u32 = 100;
const E: u32 = 200;
const N: u32 = 300;
const S: u32 = 400;
const J: u32 = 10;
const DEAD: u32 = u32::MAX;

fn p(x: f32, y: f32) -> Vec3 {
    Vec3 { x, y, z: 0.0 }
}

fn line(x0: f32, y0: f32, x1: f32, y1: f32) -> Curve {
    Curve {
        points: [
            p(x0, y0),
            p(x0 + (x1 - x0) / 3.0, y0 + (y1 - y0) / 3.0),
            p(x0 + 2.0 * (x1 - x0) / 3.0, y0 + 2.0 * (y1 - y0) / 3.0),
            p(x1, y1),
        ],
    }
}

fn lanes(n: u8) -> Vec<LaneSpec> {
    (0..n)
        .map(|lane| LaneSpec {
            lane,
            start_param: 0.0,
            stop_param: 1.0,
        })
        .collect()
}

fn seg(id: u32, a: u32, b: u32, c: Curve, n: u8) -> Segment {
    Segment {
        id: SegmentId(id),
        junction_a: JunctionId(a),
        junction_b: JunctionId(b),
        curve: c,
        length_m: 0.0,
        arc_length_at_param: [0.0; 11],
        road_type: RoadTypeId(0),
        lanes_a_to_b: lanes(n),
        lanes_b_to_a: Vec::new(),
    }
}

fn turn(from: u32, fl: u8, to: u32, tl: u8, c: Curve) -> Turn {
    Turn {
        from_segment: SegmentId(from),
        from_direction: Direction::AToB,
        from_lane: fl,
        to_segment: SegmentId(to),
        to_direction: Direction::AToB,
        to_lane: tl,
        curve: c,
        length_m: 0.0,
    }
}

fn leg(s: u32, end: SegmentEnd, h: f32) -> Leg {
    Leg {
        segment: SegmentId(s),
        end,
        heading_deg: h,
    }
}

/// One-way roads through junction `J` at (105, 0): W (two lanes, eastbound into `J`), E (two
/// lanes, eastbound out of `J`); with `four`, also N (southbound into `J`) and S (southbound out
/// of `J`), the junction signalled (W group 0, N group 1). Without, the 2-way node the edit
/// leaves: no signal, no approach record, the through turns only. W and E keep indices 0 and 1.
/// `drop`: W has three lanes, its third merging into E's second at the node (live: s128 with
/// three lanes into s355 with two at J131).
fn network(four: bool, drop: bool) -> Network {
    let mut segments = vec![
        seg(
            W,
            DEAD,
            J,
            line(0.0, 0.0, 100.0, 0.0),
            if drop { 3 } else { 2 },
        ),
        seg(E, J, DEAD, line(110.0, 0.0, 300.0, 0.0), 2),
    ];
    let mut legs = vec![leg(W, SegmentEnd::B, 0.0), leg(E, SegmentEnd::A, 0.0)];
    let mut turns = vec![
        turn(W, 0, E, 0, line(100.0, -1.75, 110.0, -1.75)),
        turn(W, 1, E, 1, line(100.0, -5.25, 110.0, -5.25)),
    ];
    if drop {
        turns.push(turn(W, 2, E, 1, line(100.0, -8.75, 110.0, -5.25)));
    }
    let (mut approaches, mut signal) = (Vec::new(), None);
    if four {
        segments.push(seg(N, DEAD, J, line(105.0, 110.0, 105.0, 10.0), 1));
        segments.push(seg(S, J, DEAD, line(105.0, -10.0, 105.0, -110.0), 1));
        legs.push(leg(N, SegmentEnd::B, -90.0));
        legs.push(leg(S, SegmentEnd::A, -90.0));
        turns.push(turn(N, 0, S, 0, line(103.25, 10.0, 103.25, -10.0)));
        turns.push(turn(W, 1, S, 0, line(100.0, -5.25, 103.25, -10.0)));
        approaches = vec![
            Approach {
                segment: SegmentId(W),
                end: SegmentEnd::B,
                control: Control::Signal,
                signal_group: Some(0),
            },
            Approach {
                segment: SegmentId(N),
                end: SegmentEnd::B,
                control: Control::Signal,
                signal_group: Some(1),
            },
        ];
        signal = Some([SignalTimingHint::default(); 2]);
    }
    Network {
        road_types: Vec::new(),
        segments,
        junctions: vec![Junction {
            id: JunctionId(J),
            position: p(105.0, 0.0),
            legs,
            approaches,
            signal,
            turns,
        }],
        lots: Vec::new(),
        buildings: Vec::new(),
        seat_groups: Vec::new(),
        destinations: Vec::new(),
    }
}

fn lengths(net: &Network) -> embedded::LaneLengths {
    let mut roads = Vec::new();
    for (k, s) in net.segments.iter().enumerate() {
        let a = s.curve.points[0];
        let b = s.curve.points[3];
        let (dx, dy) = (b.x - a.x, b.y - a.y);
        let len = (dx * dx + dy * dy).sqrt();
        for l in &s.lanes_a_to_b {
            roads.push(embedded::RoadLaneLength {
                segment: k as u32,
                direction: Direction::AToB,
                lane: l.lane,
                length_m: len,
            });
        }
    }
    let turns = (0..net.junctions[0].turns.len() as u32)
        .map(|turn| embedded::TurnLength {
            junction: 0,
            turn,
            length_m: 10.0,
        })
        .collect();
    embedded::LaneLengths { roads, turns }
}

fn car(
    slot: u32,
    place: Place,
    speed: f32,
    next: &[u32],
    stop_seg: u32,
    stop_off: f32,
) -> embedded::VehicleImport {
    let mut route = embedded::Route::default();
    for (k, &s) in next.iter().enumerate() {
        route.next[k] = s;
    }
    route.len = next.len() as u8;
    route.stop = Some(embedded::Stop {
        segment: stop_seg,
        direction: Direction::AToB,
        offset_m: stop_off,
        road_types: u64::MAX,
        reach_before_m: embedded::STOP_REACH_PRESENT,
        either_direction: false,
    });
    embedded::VehicleImport {
        key: embedded::VehicleKey { slot, stamp: 1 },
        trip: TripId(1000 + slot),
        vehicle: VehicleType {
            id: VehicleTypeId(1),
            length_m: 4.5,
            front_m: 2.25,
            acceleration_m_s2: 1.5,
            braking_m_s2: 3.0,
            top_speed_m_s: 12.0,
        },
        place,
        speed_m_s: speed,
        route,
        entering: false,
    }
}

fn road(segment: u32, lane: u8, offset_m: f32) -> Place {
    Place::Road {
        segment,
        direction: Direction::AToB,
        lane,
        offset_m,
    }
}

/// The W-bound cars: queued at the red line in both lanes, one approaching at speed, all bound
/// for a stop on E. N-bound: one queued on N for S (removed by the edit).
fn cars(in_box: bool, drop: bool) -> Vec<embedded::VehicleImport> {
    let mut v = vec![
        car(1, road(0, 0, 97.0), 0.0, &[1], 1, 150.0),
        car(2, road(0, 0, 90.0), 0.0, &[1], 1, 140.0),
        car(3, road(0, 0, 83.0), 0.0, &[1], 1, 130.0),
        car(4, road(0, 1, 97.0), 0.0, &[1], 1, 120.0),
        car(5, road(0, 1, 90.0), 0.0, &[1], 1, 110.0),
        car(6, road(0, 0, 30.0), 11.0, &[1], 1, 100.0),
        car(7, road(2, 0, 60.0), 8.0, &[3], 3, 50.0),
    ];
    if drop {
        v.push(car(9, road(0, 2, 97.0), 0.0, &[1], 1, 180.0));
        v.push(car(10, road(0, 2, 90.0), 0.0, &[1], 1, 190.0));
    }
    if in_box {
        // Its rear still on W: a box vehicle the edit keeps (W lane 0 to E lane 0).
        v.push(car(
            8,
            Place::Box {
                junction: 0,
                turn: 0,
                offset_m: 3.0,
            },
            4.0,
            &[],
            1,
            170.0,
        ));
    }
    v
}

fn lights(red_w: bool) -> [embedded::ApproachLight; 2] {
    let (w, n) = if red_w {
        (Light::Red, Light::Green)
    } else {
        (Light::Green, Light::Red)
    };
    [
        embedded::ApproachLight {
            junction: 0,
            approach: 0,
            light: w,
            timer_s: 60.0,
        },
        embedded::ApproachLight {
            junction: 0,
            approach: 1,
            light: n,
            timer_s: 60.0,
        },
    ]
}

#[derive(Clone, Copy, PartialEq, Debug)]
enum Signals {
    /// The host's lights (`begin_frame`).
    Host,
    /// E18: the junction is the step's own.
    Own,
}

/// Runs the edit (`edit`), or the same cars on the 2-way node built fresh (the edit's control:
/// the N-bound car left out); returns the trips that reached their stop after the edit, and the
/// frame each lane's head (W lanes 0, 1, 2: slots 1, 4, 9) first left W.
fn run(
    signals: Signals,
    in_box: bool,
    flow_pack: bool,
    drop: bool,
    edit: bool,
) -> (Vec<u32>, [Option<u32>; 3]) {
    const DT: u64 = 250_000;
    let four = network(true, drop);
    let two = network(false, drop);
    let mut c = Core::new(
        Config {
            tick_s: 0.25,
            threads: 1,
            max_vehicles: 32,
            ..Config::default()
        },
        Rules::lane3(SignalKind::Pressure),
    );
    c.set_hold_arrivals(false);
    if flow_pack {
        c.p.flow_pack = 1;
    }
    if signals == Signals::Own {
        c.set_own_signals(&[0]);
    }
    if !edit {
        c.build_embedded(&two, &lengths(&two));
        let mut v = cars(in_box, drop);
        v.retain(|v| v.key.slot != 7);
        c.take_over(c.clock(), &v);
        assert!(c.reports().is_empty(), "{:?}", c.reports());
        return after(&mut c, signals, in_box, flow_pack);
    }
    c.build_embedded(&four, &lengths(&four));
    c.take_over(c.clock(), &cars(in_box, drop));
    assert!(c.reports().is_empty(), "{:?}", c.reports());
    let host_red = lights(true);
    let mut hb: Vec<Handback> = Vec::new();
    // Before the edit: W stands at its red line (host lights), or wherever the step's own
    // signal holds it.
    for _ in 0..12 {
        match signals {
            Signals::Host => c.begin_frame(&host_red, &[]),
            Signals::Own => c.begin_frame(&[], &[]),
        }
        c.advance(SimDuration(DT));
        c.check_invariants().unwrap();
    }
    if signals == Signals::Host {
        hb.clear();
        c.handback(&mut hb);
        let w_past_line = hb
            .iter()
            .any(|h| h.key.slot <= 6 && matches!(h.place, Place::Road { segment: 1, .. }));
        assert!(
            !w_past_line,
            "W crossed its red line before the edit: {hb:?}"
        );
        let head = hb.iter().find(|h| h.key.slot == 1).unwrap();
        assert!(
            head.speed_m_s < 0.1 && matches!(head.place, Place::Road { segment: 0, .. }),
            "the head stands at the red line before the edit: {head:?}"
        );
    }

    // The edit: N and S deleted; J a plain 2-way node.
    if signals == Signals::Own {
        c.set_own_signals(&[0]);
    }
    c.build_embedded(&two, &lengths(&two));
    after(&mut c, signals, in_box, flow_pack)
}

/// Drives the 2-way node until every vehicle has left the step.
fn after(
    c: &mut Core,
    signals: Signals,
    in_box: bool,
    flow_pack: bool,
) -> (Vec<u32>, [Option<u32>; 3]) {
    const DT: u64 = 250_000;
    let mut reached = Vec::new();
    let mut last_hb: Vec<Handback> = Vec::new();
    let mut left = [None::<u32>; 3];
    for f in 0..240u32 {
        c.begin_frame(&[], &[]);
        c.advance(SimDuration(DT));
        c.check_invariants().unwrap();
        for r in c.reports() {
            if r.kind == embedded::ReportKind::ReachedStop {
                reached.push(r.trip.0 - 1000);
            }
        }
        last_hb.clear();
        c.handback(&mut last_hb);
        for (k, slot) in [1u32, 4, 9].into_iter().enumerate() {
            let on_w = last_hb
                .iter()
                .any(|h| h.key.slot == slot && matches!(h.place, Place::Road { segment: 0, .. }));
            if !on_w && left[k].is_none() {
                left[k] = Some(f);
            }
        }
        if last_hb.is_empty() {
            break;
        }
    }
    assert!(
        last_hb.is_empty(),
        "{signals:?} in_box={in_box} flow={flow_pack}: vehicles still held after the edit \
         (reached {reached:?}): {last_hb:?}"
    );
    assert_eq!(c.output().stats.red_crossings, 0);
    reached.sort_unstable();
    (reached, left)
}

/// The edit leaves no vehicle waiting: every W-bound vehicle reaches its stop, and each lane's
/// head (standing at the old red line) leaves W no later than on the 2-way node built fresh
/// (a lane drop's third lane waits its turn into the merge on both).
fn check(signals: Signals, in_box: bool, flow_pack: bool, drop: bool) {
    let (reached, left) = run(signals, in_box, flow_pack, drop, true);
    assert_eq!(reached, want(in_box, drop));
    let (_, fresh) = run(signals, in_box, flow_pack, drop, false);
    let heads = if drop { 3 } else { 2 };
    for k in 0..heads {
        let (f, f0) = (
            left[k].expect("head left W"),
            fresh[k].expect("head left W"),
        );
        assert!(
            f <= f0 + 4 && f <= 48,
            "{signals:?} in_box={in_box} flow={flow_pack} drop={drop}: the head of W lane {k}              left at frame {f} after the edit, at frame {f0} on the node built fresh"
        );
    }
}

fn want(in_box: bool, drop: bool) -> Vec<u32> {
    let mut v = vec![1, 2, 3, 4, 5, 6];
    if in_box {
        v.push(8);
    }
    if drop {
        v.extend([9, 10]);
    }
    v
}

#[test]
fn signalled_four_way_edited_to_a_two_way_node_host_lights() {
    for in_box in [false, true] {
        for drop in [false, true] {
            check(Signals::Host, in_box, false, drop);
        }
    }
}

#[test]
fn signalled_four_way_edited_to_a_two_way_node_own_signals() {
    for in_box in [false, true] {
        for drop in [false, true] {
            check(Signals::Own, in_box, false, drop);
        }
    }
}

#[test]
fn signalled_four_way_edited_to_a_two_way_node_flow_pack() {
    for signals in [Signals::Host, Signals::Own] {
        for in_box in [false, true] {
            for drop in [false, true] {
                check(signals, in_box, true, drop);
            }
        }
    }
}
