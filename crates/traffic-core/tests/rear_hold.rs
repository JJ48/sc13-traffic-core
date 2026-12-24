//! A vehicle longer than a short road lane and the box after it (a 14 m
//! bus across a 4 m link and a 5 m second box) has its rear still in the first box when its
//! front leaves the second. Under the flow pack the first box stays held (`Veh::rear_up`, the
//! upstream rear hold) until the rear has left it; before the fix, leaving the second box let
//! the first go at once. The same for a rear not known (18.10): a bus taken over on the link
//! with its rear behind the link's start keeps the link's movements in held after its front
//! goes on into the second box. With the flow pack off the step is unchanged bit for bit (the
//! classic runs have the case: `Core::upstream_rear_hold`).
//!
//! The 3–4 box chain: a 14 m bus across two 4 m links and three 0.5 m
//! boxes has its rear still behind the first box's end with its front out of the third. Each
//! upstream rear hold has a slot of its own (`Veh::rear_up`, `REAR_UP_MAX`, no heap): all three
//! boxes stay held until the rear has left each; taken off mid-chain (take-off, a take-over
//! without its record, a rebuild then take-off) every hold is given back; put back along its
//! lane by the host (a kept relocation, E12) behind a box's end it had cleared, that box holds
//! again.
mod common;

use common::*;
use traffic_contract::embedded::{
    EmbeddedStep, LaneLengths, Relocated, Route, TurnLength, VehicleImport, VehicleKey,
};
use traffic_contract::*;
use traffic_core::net::Net;
use traffic_core::rules::{Rules, SignalKind};
use traffic_core::{Config, Core};

const BUS_LEN: f32 = 14.0;
const LINK_LEN: f32 = 4.0;
const BOX2_LEN: f32 = 5.0;
const NONE: u32 = u32::MAX;

/// Two rows of four junctions: the top row's segments are 176 m, 4 m (the link between J1 and
/// J2) and 176 m; J1 and J2 are T junctions (a segment down to the second row each).
fn city() -> Network {
    grid_at(&[0.0, 200.0, 228.0, 428.0], &[0.0, 200.0], 1, &[], false).net
}

fn bus() -> VehicleType {
    VehicleType {
        id: VehicleTypeId(40),
        length_m: BUS_LEN,
        front_m: 10.0,
        acceleration_m_s2: 0.5,
        braking_m_s2: 1.0,
        top_speed_m_s: 6.0,
    }
}

struct Way {
    /// The road lanes before J1, the link, after J2; the boxes through J1 and J2.
    l0: u32,
    link: u32,
    l2: u32,
    m1: u32,
    m2: u32,
}

fn way(c: &Core) -> Way {
    let n = &c.net;
    let lane = |seg: usize| n.lane_of(Net::node_of(seg, Direction::AToB), 0);
    let (l0, link, l2) = (lane(0), lane(1), lane(2));
    let mov = |from: u32, to: u32| {
        (0..n.movements.len() as u32)
            .find(|&m| {
                let mv = &n.movements[m as usize];
                mv.from_lane == from && mv.to_lane == to
            })
            .expect("the straight movement")
    };
    Way {
        l0,
        link,
        l2,
        m1: mov(l0, link),
        m2: mov(link, l2),
    }
}

/// The embedded core, flow pack `flow_pack`, with J2's straight box `BOX2_LEN` long.
fn core(net: &Network, flow_pack: u8) -> (Core, Way) {
    let cfg = Config {
        tick_s: 1.0,
        threads: 1,
        max_vehicles: 64,
        ..Config::default()
    };
    let mut c = Core::new(cfg, Rules::lane3(SignalKind::default()));
    c.build_embedded(net, &LaneLengths::default());
    let w = way(&c);
    let m2 = c.net.movements[w.m2 as usize];
    let lengths = LaneLengths {
        roads: Vec::new(),
        turns: vec![TurnLength {
            junction: m2.junction,
            turn: m2.turn,
            length_m: BOX2_LEN,
        }],
    };
    let mut c = Core::new(cfg, Rules::lane3(SignalKind::default()));
    c.p.flow_pack = flow_pack;
    c.build_embedded(net, &lengths);
    let w = way(&c);
    assert!((c.net.lanes[w.link as usize].length - LINK_LEN).abs() < 0.01);
    assert!(
        (c.net.lanes[c.net.movements[w.m2 as usize].lane as usize].length - BOX2_LEN).abs() < 0.01
    );
    (c, w)
}

/// The segments after the one it is on: the link (1), then the one after J2 (2).
fn route(from_seg: u32) -> Route {
    let mut r = Route::default();
    let mut n = 0;
    for seg in from_seg + 1..=2 {
        r.next[n] = seg;
        n += 1;
    }
    r.len = n as u8;
    r
}

/// Drives the bus (taken over on segment `seg` at `offset_m`) through J1, the link and J2, one
/// tick at a time. At every tick the invariants hold. The case of the finding: the bus's rear
/// still in J1's box (its front less than its length past that box's end) with its front out
/// of J2's box, or, taken over on the link (its rear not known), with its front in J2's box.
/// Outside the case J1's movement is always held while the rear is in its box (by `rear_mov`
/// or the rear not known). Returns the ticks of the case seen, and those of them J1's movement
/// was held in. Under the flow pack the hold is the upstream rear hold (`Veh::rear_up`, or
/// `Veh::rear_up_lane` for a rear not known), and the bus holds nothing once its rear is out.
fn drive(flow_pack: u8, seg: u32, offset_m: f32, speed: f32) -> (u32, u32) {
    let net = city();
    let (mut c, w) = core(&net, flow_pack);
    let flow = c.flow_on();
    let box1 = c.net.movements[w.m1 as usize].lane;
    let box2 = c.net.movements[w.m2 as usize].lane;
    let (len1, len_link, len2) = (
        c.net.lanes[box1 as usize].length,
        c.net.lanes[w.link as usize].length,
        c.net.lanes[box2 as usize].length,
    );
    let x = VehicleImport {
        key: VehicleKey { slot: 1, stamp: 1 },
        trip: TripId(1),
        vehicle: bus(),
        place: road(seg, offset_m),
        speed_m_s: speed,
        route: route(seg),
        entering: false,
    };
    let clock = c.clock();
    c.take_over(clock, &[x]);
    let unknown = seg == 1;
    let (mut seen, mut held) = (0u32, 0u32);
    let mut done = false;
    for frame in 0..40 {
        c.begin_frame(&[], &[]);
        for t in 0..8 {
            c.advance(SimDuration(1_000_000));
            if let Err(e) = c.check_invariants() {
                panic!("frame {frame} tick {t}: {e}");
            }
            let Some(v) = c
                .veh
                .iter()
                .find(|v| v.trip.trip.0 == 1 && v.phase == traffic_core::state::Phase::Driving)
            else {
                done = true;
                break;
            };
            // The front's distance past the end of J1's box (`None`: not yet past it).
            let past1 = if v.lane == w.link {
                Some(v.s)
            } else if v.lane == box2 {
                Some(len_link + v.s)
            } else if v.lane == w.l2 {
                Some(len_link + len2 + v.s)
            } else {
                None
            };
            let occ1 = c.lists.occupants[w.m1 as usize];
            if let Some(p) = past1 {
                let what = format!(
                    "flow_pack {flow_pack} frame {frame} tick {t}: rear {:.2} m into J1's box \
                     ({len1:.2} m), front on lane {} s {:.2}; J1 held {occ1} (rear_mov {}, \
                     rear_up {:?}, rear_up_lane {:?})",
                    BUS_LEN - p,
                    v.lane,
                    v.s,
                    v.rear_mov,
                    v.rear_up_movs().collect::<Vec<_>>(),
                    v.rear_ups().map(|r| r.lane).collect::<Vec<_>>()
                );
                if p < BUS_LEN - 0.01 {
                    let case = v.lane == w.l2 || (unknown && v.lane == box2);
                    if case {
                        seen += 1;
                        held += u32::from(occ1 >= 1);
                        if flow {
                            assert!(occ1 >= 1, "{what}: J1 let go");
                            assert!(
                                v.holds_rear_up(w.m1) || v.rear_ups().any(|r| r.lane == w.link),
                                "{what}: the upstream rear hold"
                            );
                        }
                    } else {
                        assert!(occ1 >= 1, "{what}: J1 let go");
                    }
                }
                if p >= BUS_LEN + 0.01 && v.lane == w.l2 {
                    // Its rear has left J1's box: nothing holds it.
                    assert_eq!(occ1, 0, "{what}: J1 still held, rear out");
                    assert!(!v.has_rear_up(), "{what}");
                }
            }
            if v.lane == w.l2 && v.s >= BUS_LEN + 1.0 {
                done = true;
                break;
            }
        }
        if done {
            break;
        }
    }
    assert!(done, "the bus drove through J1 and J2");
    assert_eq!(c.lists.occupants[w.m1 as usize], 0);
    assert_eq!(c.lists.occupants[w.m2 as usize], 0);
    let _ = w.l0;
    (seen, held)
}

fn road(seg: u32, offset_m: f32) -> Place {
    Place::Road {
        segment: seg,
        direction: Direction::AToB,
        lane: 0,
        offset_m,
    }
}

/// Flow pack on (1): J1 held until the bus's rear has left it. Off (0: the embedded mode's
/// auto, 2): the default-off path is unchanged bit for bit, J1 let go as the front leaves J2
/// (the classic digests must not move; `Core::upstream_rear_hold`).
fn check(seg: u32, offset_m: f32, speed: f32) {
    for flow_pack in [0u8, 1, 2] {
        let (seen, held) = drive(flow_pack, seg, offset_m, speed);
        println!("flow_pack {flow_pack}: the case seen {seen} ticks, J1 held in {held}");
        assert!(seen >= 1, "flow_pack {flow_pack}: the case was seen");
        if flow_pack == 1 {
            assert_eq!(held, seen, "flow pack: J1 held through the case");
        } else {
            assert_eq!(held, 0, "flow pack off: unchanged, J1 let go");
        }
    }
}

#[test]
fn a_bus_out_of_a_second_box_holds_the_first_until_its_rear_has_left_it() {
    // On the approach to J1, its front 20 m before the line, driving at 3 m/s.
    check(0, 150.0, 3.0);
}

#[test]
fn a_rear_not_known_on_the_link_stays_held_after_the_front_enters_the_second_box() {
    // Taken over on the link alone, its front 3 m along (the host's offset is 10 m behind the
    // front): its rear, 11 m back into J1's box, is not known (18.10).
    check(1, -7.0, 2.0);
}

// ---- The 3–4 box chain: a 14 m bus across two 4 m links and three 0.5 m boxes.
// Its front out of the third box, its rear is still behind the first box's end: the first,
// second and third boxes are held at once (two upstream rear holds and `rear_mov`). With one
// upstream rear hold slot, leaving the third box let the first go with 5 m of its rear still
// to clear it.

const SHORT_BOX: f32 = 0.5;
/// A quarter-second tick: the windows of the chain are short (a metre or so a tick).
const TICK_US: u64 = 250_000;

/// Two rows of five junctions: the top row's segments are 176 m, 4 m (J1 to J2), 4 m (J2 to
/// J3) and 176 m.
fn city3() -> Network {
    grid_at(
        &[0.0, 200.0, 228.0, 256.0, 456.0],
        &[0.0, 200.0],
        1,
        &[],
        false,
    )
    .net
}

struct Way3 {
    /// The road lanes along the top row: before J1, the two links, after J3.
    roads: [u32; 4],
    /// The straight movements through J1, J2 and J3.
    movs: [u32; 3],
}

fn way3(c: &Core) -> Way3 {
    let n = &c.net;
    let lane = |seg: usize| n.lane_of(Net::node_of(seg, Direction::AToB), 0);
    let roads = [lane(0), lane(1), lane(2), lane(3)];
    let mov = |from: u32, to: u32| {
        (0..n.movements.len() as u32)
            .find(|&m| {
                let mv = &n.movements[m as usize];
                mv.from_lane == from && mv.to_lane == to
            })
            .expect("the straight movement")
    };
    Way3 {
        roads,
        movs: [
            mov(roads[0], roads[1]),
            mov(roads[1], roads[2]),
            mov(roads[2], roads[3]),
        ],
    }
}

/// The embedded core, flow pack `flow_pack`, 0.25 s ticks, J1's, J2's and J3's straight boxes
/// 0.5 m long.
fn core3(net: &Network, flow_pack: u8) -> (Core, Way3) {
    let cfg = Config {
        tick_s: TICK_US as f64 / 1e6,
        threads: 1,
        max_vehicles: 64,
        ..Config::default()
    };
    let mut c = Core::new(cfg, Rules::lane3(SignalKind::default()));
    c.build_embedded(net, &LaneLengths::default());
    let w = way3(&c);
    let turns = w
        .movs
        .iter()
        .map(|&m| {
            let mv = c.net.movements[m as usize];
            TurnLength {
                junction: mv.junction,
                turn: mv.turn,
                length_m: SHORT_BOX,
            }
        })
        .collect();
    let lengths = LaneLengths {
        roads: Vec::new(),
        turns,
    };
    let mut c = Core::new(cfg, Rules::lane3(SignalKind::default()));
    c.p.flow_pack = flow_pack;
    c.build_embedded(net, &lengths);
    let w = way3(&c);
    for &l in &w.roads[1..3] {
        assert!((c.net.lanes[l as usize].length - LINK_LEN).abs() < 0.01);
    }
    for &m in &w.movs {
        let b = c.net.movements[m as usize].lane;
        assert!((c.net.lanes[b as usize].length - SHORT_BOX).abs() < 0.01);
    }
    (c, w)
}

/// The bus's import, its host offset `offset_m` on segment `seg` (its front 10 m ahead).
fn bus_on(seg: u32, offset_m: f32, speed: f32) -> VehicleImport {
    let mut r = Route::default();
    let mut n = 0;
    for s in seg + 1..=3 {
        r.next[n] = s;
        n += 1;
    }
    r.len = n as u8;
    VehicleImport {
        key: VehicleKey { slot: 1, stamp: 1 },
        trip: TripId(1),
        vehicle: bus(),
        place: road(seg, offset_m),
        speed_m_s: speed,
        route: r,
        entering: false,
    }
}

/// The lanes of the way in order (road, box, road, box, road, box, road), with where each
/// starts along it.
fn path3(c: &Core, w: &Way3) -> [(u32, f32); 7] {
    let boxes = w.movs.map(|m| c.net.movements[m as usize].lane);
    let lanes = [
        w.roads[0], boxes[0], w.roads[1], boxes[1], w.roads[2], boxes[2], w.roads[3],
    ];
    let mut out = [(NONE, 0.0f32); 7];
    let mut at = 0.0;
    for (k, &l) in lanes.iter().enumerate() {
        out[k] = (l, at);
        at += c.net.lanes[l as usize].length;
    }
    out
}

/// The bus (trip 1) driving, if it is.
fn bus_of(c: &Core) -> Option<traffic_core::state::Veh> {
    c.veh
        .iter()
        .find(|v| v.trip.trip.0 == 1 && v.phase == traffic_core::state::Phase::Driving)
        .copied()
}

/// What one tick saw: whether the case was on (front out of J3's box, rear not yet out of J1's),
/// and in it, whether all three boxes were held.
struct Seen3 {
    case: bool,
    all_held: bool,
}

/// Checks the holds of the bus at its place now: a box its body still spans (its front past
/// the box's start, its rear short of its end) is held under the flow pack; a box its rear has
/// left is not held (it is the only vehicle).
fn check3(c: &Core, w: &Way3, what: &str) -> Option<Seen3> {
    let v = bus_of(c)?;
    let path = path3(c, w);
    let k = path.iter().position(|&(l, _)| l == v.lane)?;
    let front = path[k].1 + v.s;
    let rear = front - BUS_LEN;
    let flow = c.flow_on();
    let occ = w.movs.map(|m| c.lists.occupants[m as usize]);
    let what = format!(
        "{what}: front on lane {} s {:.2} ({front:.2} along), rear {rear:.2}; held {occ:?} \
         (rear_mov {}, rear_up {:?})",
        v.lane,
        v.s,
        v.rear_mov,
        v.rear_up_movs().collect::<Vec<_>>()
    );
    let mut all_held = true;
    for b in 0..3 {
        let (_, start) = path[2 * b + 1];
        let end = start + SHORT_BOX;
        if front > start + 0.01 && rear < end - 0.01 {
            all_held &= occ[b] >= 1;
            if flow {
                assert!(
                    occ[b] >= 1,
                    "{what}: box {} let go, body still in it",
                    b + 1
                );
            }
        }
        if rear > end + 0.01 {
            assert_eq!(occ[b], 0, "{what}: box {} still held, rear out", b + 1);
        }
    }
    let case = v.lane == w.roads[3] && rear < path[1].1 + SHORT_BOX - 0.01;
    if case && flow {
        assert!(
            v.holds_rear_up(w.movs[0]) && v.holds_rear_up(w.movs[1]) && v.rear_mov == w.movs[2],
            "{what}: the upstream rear holds"
        );
    }
    Some(Seen3 { case, all_held })
}

/// Drives the bus from 20 m before J1 through the chain, a frame of one tick at a time, the
/// invariants and the holds checked at every tick, until `stop` says so or it is through.
/// Returns the core, the way, and the ticks of the case seen and of them those all three boxes
/// were held in.
fn drive3(
    flow_pack: u8,
    mut stop: impl FnMut(&Core, &Way3) -> bool,
) -> (Core, Way3, u32, u32, bool) {
    let net = city3();
    let (mut c, w) = core3(&net, flow_pack);
    let clock = c.clock();
    c.take_over(clock, &[bus_on(0, 150.0, 3.0)]);
    let (mut seen, mut held) = (0u32, 0u32);
    for tick in 0..800 {
        c.begin_frame(&[], &[]);
        c.advance(SimDuration(TICK_US));
        if let Err(e) = c.check_invariants() {
            panic!("flow_pack {flow_pack} tick {tick}: {e}");
        }
        let Some(s) = check3(&c, &w, &format!("flow_pack {flow_pack} tick {tick}")) else {
            return (c, w, seen, held, true);
        };
        if s.case {
            seen += 1;
            held += u32::from(s.all_held);
        }
        let v = bus_of(&c).expect("driving");
        if v.lane == w.roads[3] && v.s >= BUS_LEN + 1.0 {
            return (c, w, seen, held, true);
        }
        if stop(&c, &w) {
            return (c, w, seen, held, false);
        }
    }
    panic!("flow_pack {flow_pack}: the bus did not get through the chain");
}

fn assert_nothing_held(c: &Core, w: &Way3, what: &str) {
    for (b, &m) in w.movs.iter().enumerate() {
        assert_eq!(
            c.lists.occupants[m as usize],
            0,
            "{what}: box {} still held",
            b + 1
        );
    }
    assert!(
        c.lists.occupants.iter().all(|&o| o == 0),
        "{what}: a movement still held"
    );
    if let Err(e) = c.check_invariants() {
        panic!("{what}: {e}");
    }
}

#[test]
fn a_bus_across_three_short_boxes_holds_each_until_its_rear_has_left_it() {
    for flow_pack in [0u8, 1, 2] {
        let (c, w, seen, held, through) = drive3(flow_pack, |_, _| false);
        println!("flow_pack {flow_pack}: the case seen {seen} ticks, all three held in {held}");
        assert!(through);
        assert!(seen >= 2, "flow_pack {flow_pack}: the case was seen");
        if flow_pack == 1 {
            assert_eq!(
                held, seen,
                "flow pack: all three boxes held through the case"
            );
        } else {
            // Off: unchanged bit for bit, the first box let go as the front left the second.
            assert_eq!(held, 0, "flow pack off: unchanged, J1 let go");
        }
        assert_nothing_held(&c, &w, &format!("flow_pack {flow_pack}: through"));
        let v = bus_of(&c).expect("driving");
        assert!(!v.has_rear_up());
    }
}

/// Stops in the case with all three boxes held (two upstream rear holds and `rear_mov`).
fn in_case(c: &Core, w: &Way3) -> bool {
    bus_of(c).is_some_and(|v| {
        v.lane == w.roads[3]
            && v.s < 3.0
            && v.rear_up_movs().count() == 2
            && w.movs.iter().all(|&m| c.lists.occupants[m as usize] >= 1)
    })
}

#[test]
fn taking_the_bus_off_mid_chain_lets_every_box_go() {
    // Taken off (E11), dropped by a take-over without its record, and taken off after a
    // network rebuild: every hold of the chain is given back, none leaks.
    for how in 0..3 {
        let (mut c, w, seen, _, through) = drive3(1, in_case);
        assert!(!through && seen >= 1, "{how}: stopped in the case");
        match how {
            0 => c.take_off(TripId(1)),
            1 => {
                // Dropped by the take-over; the frame's settle derives the counts again.
                let clock = c.clock();
                c.take_over(clock, &[]);
                c.begin_frame(&[], &[]);
            }
            _ => {
                let net = city3();
                c.rebuild(&net);
                if let Err(e) = c.check_invariants() {
                    panic!("rebuilt: {e}");
                }
                c.begin_frame(&[], &[]);
                c.take_off(TripId(1));
            }
        }
        assert!(bus_of(&c).is_none(), "{how}: off");
        assert_nothing_held(&c, &w, &format!("{how}: taken off mid-chain"));
        // And through the next frames.
        for _ in 0..4 {
            c.begin_frame(&[], &[]);
            c.advance(SimDuration(TICK_US));
        }
        assert_nothing_held(&c, &w, &format!("{how}: after"));
    }
}

#[test]
fn a_kept_relocation_back_holds_the_boxes_its_rear_is_back_in() {
    // In the case at a frame's start; driven on inside that frame until its rear has left J1's
    // box (that hold let go); then the host puts it back along its lane to just ahead of where
    // the frame began (E12, kept): its rear is back behind J1's box end, and J1 holds again.
    let (mut c, w, _, _, through) = drive3(1, in_case);
    assert!(!through);
    let v0 = bus_of(&c).expect("driving");
    let s0 = v0.s;
    // A frame begins here; inside it, ticks until J1 is let go.
    c.begin_frame(&[], &[]);
    let mut let_go = false;
    for t in 0..40 {
        c.advance(SimDuration(TICK_US));
        if let Err(e) = c.check_invariants() {
            panic!("tick {t}: {e}");
        }
        check3(&c, &w, &format!("on, tick {t}")).expect("driving");
        let v = bus_of(&c).expect("driving");
        if c.lists.occupants[w.movs[0] as usize] == 0 {
            assert!(v.lane == w.roads[3] && v.s >= 5.0 - 0.01, "J1 let go early");
            let_go = true;
            break;
        }
    }
    assert!(let_go, "J1 let go as its rear left it");
    let v = bus_of(&c).expect("driving");
    // Back to 0.5 m ahead of the frame's start (the front 10 m ahead of the host's offset).
    let front = s0 + 0.5;
    assert!(front < v.s && front < 4.5);
    let mut rec = bus_on(3, front - 10.0, 1.0);
    rec.route = Route::default();
    let got = c.relocate(&rec).expect("relocated");
    assert_eq!(got, Relocated::Kept);
    let v = bus_of(&c).expect("driving");
    assert!((v.s - front).abs() < 0.05, "front at {} not {front}", v.s);
    assert!(
        v.holds_rear_up(w.movs[0]),
        "J1 held again, rear back behind its end"
    );
    check3(&c, &w, "relocated back").expect("driving");
    if let Err(e) = c.check_invariants() {
        panic!("relocated back: {e}");
    }
    assert!(c.emb_stats().rear_up_held_again >= 1);
    // On through: every hold let go as its rear leaves it, nothing left.
    for t in 0..400 {
        c.advance(SimDuration(TICK_US));
        if let Err(e) = c.check_invariants() {
            panic!("after, tick {t}: {e}");
        }
        check3(&c, &w, &format!("after, tick {t}")).expect("driving");
        let v = bus_of(&c).expect("driving");
        if v.lane == w.roads[3] && v.s >= BUS_LEN + 1.0 {
            assert_nothing_held(&c, &w, "relocated back, through");
            assert!(!v.has_rear_up());
            return;
        }
        if t % 8 == 7 {
            c.begin_frame(&[], &[]);
        }
    }
    panic!("the bus did not get through after the relocation");
}

// ---- A lane-only upstream rear hold (a rear not known, `RearUp::lane`) held
// again on a kept relocation back. The duplicate test compared the record's `mov` with
// `rear_mov`; for a lane record both are `NONE` with the front still in the next box, so the
// record was skipped and the link's movements in stayed let go with the rear back in J1's box.

const CAR_LEN: f32 = 7.0;
/// The host's position, this far behind the front.
const CAR_BACK: f32 = 0.5;

fn car() -> VehicleType {
    VehicleType {
        id: VehicleTypeId(41),
        length_m: CAR_LEN,
        front_m: CAR_BACK,
        acceleration_m_s2: 0.5,
        braking_m_s2: 1.0,
        top_speed_m_s: 6.0,
    }
}

#[test]
fn a_kept_relocation_back_holds_a_rear_not_known_again_with_the_front_in_the_next_box() {
    let net = city();
    let (mut c, w) = core(&net, 1);
    assert!(c.flow_on());
    let m2 = c.net.movements[w.m2 as usize];
    let box2 = m2.lane;
    // Taken over on the link, its front 3 m along: its rear, 4 m back into J1's box, is not
    // known (18.10). The link's movements in (J1's) are held by the rear not known.
    let x = VehicleImport {
        key: VehicleKey { slot: 1, stamp: 1 },
        trip: TripId(1),
        vehicle: car(),
        place: road(1, 3.0 - CAR_BACK),
        speed_m_s: 2.0,
        route: route(1),
        entering: false,
    };
    let clock = c.clock();
    c.take_over(clock, &[x]);
    let held_lane = |v: &traffic_core::state::Veh| v.rear_ups().any(|r| r.lane == w.link);
    // A frame of a tick at a time until its front is in J2's box with the link's lane-only
    // upstream rear hold held (its rear still behind the link's start).
    let mut s0 = None;
    for t in 0..20 {
        c.begin_frame(&[], &[]);
        c.advance(SimDuration(1_000_000));
        if let Err(e) = c.check_invariants() {
            panic!("tick {t}: {e}");
        }
        let v = bus_of(&c).expect("driving");
        if v.lane == box2 && held_lane(&v) {
            assert_eq!(v.rear_mov, NONE, "the rear is not known");
            assert!(c.lists.occupants[w.m1 as usize] >= 1, "J1 held by the lane");
            s0 = Some(v.s);
            break;
        }
    }
    let s0 = s0.expect("front in J2's box, the lane-only hold held");
    // A frame begins here; inside it, ticks until the rear has left J1's box (the lane-only
    // hold let go) with the front still in J2's box.
    c.begin_frame(&[], &[]);
    let mut let_go = false;
    for t in 0..10 {
        c.advance(SimDuration(1_000_000));
        if let Err(e) = c.check_invariants() {
            panic!("on, tick {t}: {e}");
        }
        let v = bus_of(&c).expect("driving");
        assert_eq!(v.lane, box2, "front still in J2's box");
        if !held_lane(&v) {
            assert_eq!(c.lists.occupants[w.m1 as usize], 0, "J1 let go");
            let_go = true;
            break;
        }
    }
    assert!(
        let_go,
        "the lane-only hold let go as the rear cleared J1's box"
    );
    let v = bus_of(&c).expect("driving");
    assert_eq!(v.rear_mov, NONE);
    // Put back on J2's box to just ahead of where the frame began (E12, kept): its rear is
    // back behind the link's start, in J1's box.
    let front = s0 + 0.1;
    assert!(front < v.s && front >= CAR_BACK && LINK_LEN + front < CAR_LEN);
    let again0 = c.emb_stats().rear_up_held_again;
    let rec = VehicleImport {
        key: VehicleKey { slot: 1, stamp: 1 },
        trip: TripId(1),
        vehicle: car(),
        place: Place::Box {
            junction: m2.junction,
            turn: m2.turn,
            offset_m: front - CAR_BACK,
        },
        speed_m_s: 1.0,
        route: route(1),
        entering: false,
    };
    let got = c.relocate(&rec).expect("relocated");
    assert_eq!(got, Relocated::Kept);
    let v = bus_of(&c).expect("driving");
    assert_eq!(v.lane, box2);
    assert!((v.s - front).abs() < 0.05, "front at {} not {front}", v.s);
    assert_eq!(v.rear_mov, NONE);
    assert_eq!(
        c.emb_stats().rear_up_held_again,
        again0 + 1,
        "the lane-only hold held again"
    );
    assert!(held_lane(&v), "the link's lane-only hold held again");
    assert!(
        c.lists.occupants[w.m1 as usize] >= 1,
        "J1 held again, rear back in its box"
    );
    if let Err(e) = c.check_invariants() {
        panic!("relocated back: {e}");
    }
    // On through: let go again as its rear leaves, nothing left.
    for t in 0..60 {
        c.advance(SimDuration(1_000_000));
        if let Err(e) = c.check_invariants() {
            panic!("after, tick {t}: {e}");
        }
        let v = bus_of(&c).expect("driving");
        if v.lane == w.l2 && v.s >= CAR_LEN + 1.0 {
            assert!(!v.has_rear_up());
            assert_eq!(c.lists.occupants[w.m1 as usize], 0);
            assert_eq!(c.lists.occupants[w.m2 as usize], 0);
            return;
        }
        if t % 4 == 3 {
            c.begin_frame(&[], &[]);
        }
    }
    panic!("the car did not get through after the relocation");
}
