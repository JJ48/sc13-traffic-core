//! Dead chains of short lanes, with the step's own state
//! (the embedded mode's puts place each car exactly, on a route the host gives and keeps).
//!
//! - #6: a car whose lane leads into a dead chain, standing at its line beside an occupied
//!   lane, asked for its dead movement on the ticks its lane change was refused or not its
//!   side's turn (`nx.lc` 0). Into an exit lane it stands in clear of the box but cannot
//!   change lanes in (`vehicle_length + stand_clear_m <= length < .. + s_min`) the grant needs
//!   no chain (`through_grant`): it was granted and stood at the chain's end in the wrong
//!   lane for good. Now it asks for nothing until it has changed lanes.
//! - #7: lane 0's chain dead, lane 1 without a movement to the next node, lane 2's chain
//!   alive: the dead chain's change took the car 0 -> 1, and `lane_want` in lane 1 (lanes 0
//!   and 2 equally near) took it back to 0, for good. Now both pick the same viable target.
//! - #8: at a mixed stop (side road stop, main road yield), an older stopped side head with an
//!   empty short exit but no way on beyond it stood first (16.5) and held an equal-class
//!   conflicting yield head for good. Now a head stands first only if its short exit's chain
//!   could go (its light and the room beyond).
//!
//! The flow pack is on in every run (the fixes are the flow pack's); `check_invariants` runs
//! every tick.
use traffic_contract::embedded::{
    ApproachLight, EmbeddedStep, LaneLengths, Route, TurnLength, VehicleImport, VehicleKey,
};
use traffic_contract::*;

use crate::follow;
use crate::junction;
use crate::net::Net;
use crate::rear_hold_tests::common;
use crate::rules::{Rules, NONE};
use crate::state::Phase;
use crate::{Config, Core};

const ON: u8 = 1;
const TICK_S: u64 = 1;

fn vehicle() -> VehicleType {
    VehicleType {
        acceleration_m_s2: 1.0,
        braking_m_s2: 1.5,
        ..common::car(8.0)
    }
}

fn lengths(net: &Network) -> LaneLengths {
    let mut lengths = LaneLengths::default();
    for j in &net.junctions {
        for (k, t) in j.turns.iter().enumerate() {
            lengths.turns.push(TurnLength {
                junction: j.id.0,
                turn: k as u32,
                length_m: t.length_m,
            });
        }
    }
    lengths
}

/// The embedded core (host routes kept: no own routes), flow pack on.
fn core() -> Core {
    let mut c = Core::new(Config::host_default(1, 64, 1), Rules::host_default());
    c.p.flow_pack = ON;
    c
}

fn build(c: &mut Core, net: &Network) {
    c.build_embedded(net, &lengths(net));
    assert!(c.flow_on() && c.net.flow_chains);
    c.take_over(c.clock(), &[]);
}

fn put(c: &mut Core, id: u32, seg: u32, dir: Direction, lane: u8, offset_m: f32, next: &[u32]) {
    let mut route = Route {
        len: next.len() as u8,
        ..Default::default()
    };
    route.next[..next.len()].copy_from_slice(next);
    c.put(&VehicleImport {
        key: VehicleKey { slot: id, stamp: 1 },
        trip: TripId(id),
        vehicle: vehicle(),
        place: Place::Road {
            segment: seg,
            direction: dir,
            lane,
            offset_m,
        },
        speed_m_s: 0.0,
        route,
        entering: false,
    })
    .unwrap();
}

fn slot(c: &Core, id: u32) -> Option<usize> {
    c.veh
        .iter()
        .position(|v| v.trip.trip.0 == id && v.phase == Phase::Driving)
}

/// One tick, then the invariants; the next frame begun with `lights`.
fn tick(c: &mut Core, t: u32, lights: &[ApproachLight]) {
    c.advance(SimDuration(TICK_S * 1_000_000));
    if let Err(e) = c.check_invariants() {
        panic!("t {t}: {e}");
    }
    let mut hb = Vec::new();
    c.handback(&mut hb);
    let mut rc = Vec::new();
    c.route_changes(&mut rc);
    c.begin_frame(lights, &[]);
}

/// Row 1 of `grid_at(xs, [0, 150], lanes)`, eastbound: segment 3 (the 176 m approach), J5
/// (a T), segment 4 (`short_m`), J6 (a T, its leg south: segment 8, `BToA`, a right turn from
/// the kerb lane only), segment 5. Every junction uncontrolled.
fn row(lanes: u8, short_m: f32) -> Network {
    let xs = [0.0, 200.0, 224.0 + short_m, 424.0 + short_m];
    let net = common::grid_at(&xs, &[0.0, 150.0], lanes, &[], false).net;
    assert!((net.segments[4].length_m - short_m).abs() < 0.01);
    net
}

const APPROACH: u32 = 3;
const SHORT: u32 = 4;
const LEG: u32 = 8;

/// #6. The car (trip 1) stands at its line in lane 0 of the approach, its route turning right
/// at J6 (from the short lane's kerb lane only): lane 0's chain is dead. Car 2 stands abreast
/// in lane 1. The short lane is one the car stands in clear of the box (no chain is asked)
/// but cannot change lanes in.
#[test]
fn a_car_in_a_dead_chains_lane_asks_nothing_while_it_must_change_lanes() {
    // The step's parameters as built (the build sets the stand's law).
    let mut probe = core();
    build(&mut probe, &row(2, 10.0));
    let len = vehicle().length_m;
    let (sc, s_min) = (probe.p.stand_clear_m, probe.p.s_min);
    assert!(s_min > 0.1 && probe.p.lane_changes);
    let short_m = len + sc + 0.5 * s_min;
    let mut c = core();
    let net = row(2, short_m);
    build(&mut c, &net);
    assert_eq!((c.p.stand_clear_m, c.p.s_min), (sc, s_min));
    let node = |seg: u32, dir| Net::node_of(seg as usize, dir);
    let (app0, app1) = (
        c.net.lane_of(node(APPROACH, Direction::AToB), 0),
        c.net.lane_of(node(APPROACH, Direction::AToB), 1),
    );
    let dead = c.net.lane_of(node(SHORT, Direction::AToB), 0);
    let live = c.net.lane_of(node(SHORT, Direction::AToB), 1);
    let leg = node(LEG, Direction::BToA);
    // The boundary: stands clear (no `through_grant`), cannot change lanes in.
    let dl = c.net.lanes[dead as usize].length;
    assert!(dl >= len + sc && dl < len + sc + s_min, "short lane {dl} m");
    assert!(!follow::lane_reaches(&c.net, dead, leg));
    assert!(follow::lane_reaches(&c.net, live, leg));
    let app_len = c.net.lanes[app0 as usize].length;

    c.begin_frame(&[], &[]);
    put(
        &mut c,
        1,
        APPROACH,
        Direction::AToB,
        0,
        app_len - 4.5,
        &[SHORT, LEG],
    );
    put(
        &mut c,
        2,
        APPROACH,
        Direction::AToB,
        1,
        app_len - 4.5,
        &[SHORT, 5],
    );
    c.emb_flush_puts();
    let a = slot(&c, 1).unwrap();
    assert_eq!(c.veh[a].lane, app0);
    assert!(junction::stands_clear(&c.net, &c.p, &c.veh[a], dead));
    // Both sides' ticks, car 2 abreast: it wants lane 1 (+1), cannot take it (refused on its
    // side's tick, not its side's on the other), and asks for nothing.
    let t0 = c.ticks;
    for t in [t0, t0 + 1] {
        c.ticks = t;
        let nx = follow::drive(&c.ctx(), a);
        println!(
            "tick {t}: want {} lc {} req_mov {}",
            nx.want, nx.lc, nx.req_mov
        );
        assert_eq!((nx.want, nx.lc), (1, 0), "tick {t}");
        assert_eq!(nx.req_mov, NONE, "tick {t}: the dead movement is asked");
    }
    c.ticks = t0;

    // On: it never holds a grant into the dead lane, waits for car 2 to go, changes lanes and
    // leaves by the short lane's kerb lane.
    let mut lanes_seen = Vec::new();
    let mut out = None;
    for t in 0..300 {
        tick(&mut c, t, &[]);
        let Some(a) = slot(&c, 1) else { break };
        let v = &c.veh[a];
        for k in 0..v.ncommit as usize {
            assert_ne!(
                c.net.movements[v.commits[k] as usize].to_lane, dead,
                "t {t}: granted into the dead lane"
            );
        }
        assert_ne!(v.lane, dead, "t {t}");
        if lanes_seen.last() != Some(&v.lane) && !c.net.lanes[v.lane as usize].is_box() {
            lanes_seen.push(v.lane);
        }
        if c.net.lanes[v.lane as usize].node == leg {
            out = Some(t);
            break;
        }
    }
    println!("lanes {lanes_seen:?}, on the leg at {out:?}");
    assert!(
        lanes_seen.starts_with(&[app0, app1, live]),
        "lane 0, lane 1, the live short lane: {lanes_seen:?}"
    );
    assert!(out.is_some(), "the car left by the live lane");
}

/// #7. Three lanes: lane 0's chain is dead (no right turn from the short lane's lane 0), lane
/// 1 has no movement into the short lane (its turn at J5 left out), lane 2's chain lives. The
/// car starts in lane 0 far up the approach.
#[test]
fn a_car_crosses_a_lane_without_the_movement_to_the_live_chain_without_going_back() {
    let mut c = core();
    let len = vehicle().length_m;
    let short_m = 3.0;
    let mut net = row(3, short_m);
    // J5 = (1, 1): no turn from the approach's lane 1.
    let j5 = &mut net.junctions[5];
    let before = j5.turns.len();
    j5.turns.retain(|t| {
        !(t.from_segment.0 == APPROACH && t.from_direction == Direction::AToB && t.from_lane == 1)
    });
    assert_eq!(j5.turns.len() + 1, before);
    build(&mut c, &net);
    // A short lane the car can neither stand in nor change lanes in.
    assert!(short_m < len + c.p.stand_clear_m);
    let node = |seg: u32, dir| Net::node_of(seg as usize, dir);
    let n_app = node(APPROACH, Direction::AToB);
    let n_short = node(SHORT, Direction::AToB);
    let leg = node(LEG, Direction::BToA);
    let app = |k: u8| c.net.lane_of(n_app, k);
    assert!(follow::lane_reaches(&c.net, app(0), n_short));
    assert!(!follow::lane_reaches(&c.net, app(1), n_short));
    assert!(follow::lane_reaches(&c.net, app(2), n_short));
    assert!(!follow::lane_reaches(
        &c.net,
        c.net.lane_of(n_short, 0),
        leg
    ));
    assert!(follow::lane_reaches(&c.net, c.net.lane_of(n_short, 2), leg));

    c.begin_frame(&[], &[]);
    put(&mut c, 1, APPROACH, Direction::AToB, 0, 30.0, &[SHORT, LEG]);
    c.emb_flush_puts();
    let mut seen: Vec<u8> = Vec::new();
    let mut out = None;
    for t in 0..400 {
        tick(&mut c, t, &[]);
        let a = slot(&c, 1).expect("driving");
        let l = &c.net.lanes[c.veh[a].lane as usize];
        if l.node == n_app && seen.last() != Some(&l.lane_no) {
            seen.push(l.lane_no);
        }
        if l.node == leg {
            out = Some(t);
            break;
        }
    }
    println!("approach lanes {seen:?}, on the leg at {out:?}");
    assert_eq!(seen, [0, 1, 2], "no oscillation");
    assert!(out.is_some(), "the car left by the live chain");
}

/// #8. `grid_at([0, 200, 227], [0, 200, 400])`, junction J4 = (1, 1): the side road from the
/// north (segment 10, `BToA`) stops, the others yield. The side head turns left (east) into
/// segment 3, 3 m (too short to stand in), and its route goes on north at J5 (segment 11), a
/// signal the host keeps red for segment 3: its chain cannot go. The yield head comes from
/// the south (segment 7, `AToB`) straight on north (segment 10, `AToB`), across the side
/// head's turn, and stops at its line after it.
#[test]
fn a_mixed_stop_head_with_no_way_on_does_not_hold_a_yield_head() {
    let mut c = core();
    let short_m = 3.0;
    let xs = [0.0, 200.0, 224.0 + short_m];
    let mut net = common::grid_at(&xs, &[0.0, 200.0, 400.0], 1, &[(2, 1)], false).net;
    assert!((net.segments[3].length_m - short_m).abs() < 0.01);
    for a in &mut net.junctions[4].approaches {
        a.control = if a.segment.0 == 10 {
            Control::AllWayStop
        } else {
            Control::Yield
        };
    }
    // J5's lights: red for segment 3 (for good), green for the others.
    let lights: Vec<ApproachLight> = net.junctions[5]
        .approaches
        .iter()
        .enumerate()
        .map(|(k, a)| ApproachLight {
            junction: 5,
            approach: k as u32,
            light: if a.segment.0 == 3 {
                Light::Red
            } else {
                Light::Green
            },
            timer_s: 1.0e6,
        })
        .collect();
    assert_eq!(lights.iter().filter(|l| l.light == Light::Red).count(), 1);
    build(&mut c, &net);
    let node = |seg: u32, dir| Net::node_of(seg as usize, dir);
    let north = node(10, Direction::AToB);
    let side_lane = c.net.lane_of(node(10, Direction::BToA), 0);
    let side_len = c.net.lanes[side_lane as usize].length;
    let yield_len = c.net.lanes[c.net.lane_of(node(7, Direction::AToB), 0) as usize].length;
    const SIDE: u32 = 1;
    const YIELD: u32 = 2;

    c.begin_frame(&lights, &[]);
    put(
        &mut c,
        SIDE,
        10,
        Direction::BToA,
        0,
        side_len - 4.5,
        &[3, 11],
    );
    let mut gone = None;
    let mut side_left = false;
    for t in 0..300u32 {
        if t == 10 {
            put(&mut c, YIELD, 7, Direction::AToB, 0, yield_len - 4.5, &[10]);
        }
        tick(&mut c, t, &lights);
        if let Some(s) = slot(&c, SIDE) {
            let v = &c.veh[s];
            side_left |= v.ncommit > 0;
        }
        if t > 10 {
            let y = slot(&c, YIELD).expect("driving");
            if c.net.lanes[c.veh[y].lane as usize].node == north {
                gone = Some(t);
                break;
            }
        }
    }
    println!("yield head on the north road at {gone:?}; side head granted {side_left}");
    assert!(!side_left, "the side head's chain has no way on");
    let gone = gone.expect("the yield head is not held by a head that cannot go");
    assert!(gone < 60, "yield head waited {gone} s");
}
