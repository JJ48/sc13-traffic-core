//! Regressions that need the step's own state (the grants, the frame's marks,
//! the stopping envelope):
//!
//! - A vehicle that had cleared a conflict point and is then moved back by the
//!   host inside its box, behind that point, has the grant given meanwhile across its path
//!   tested again and given back; one moved back but still past the point keeps it.
//! - A grant given because every holder of the conflict had gone by its clear point is
//!   not exempt from the overlap checker (it is not a grant past vehicles behind it).
//! - The stopping envelope reads a malformed acceleration as the floor.
use std::cell::RefCell;

use traffic_contract::embedded::{
    EmbeddedStep, LaneLengths, Relocated, Route, VehicleImport, VehicleKey,
};
use traffic_contract::*;

#[path = "../tests/common/mod.rs"]
pub(crate) mod common;

use crate::junction;
use crate::net::Net;
use crate::rules::{Rules, SignalKind, NONE};
use crate::state::{flag, Phase, Veh};
use crate::{Config, Core, MIN_ACCEL};

const LEN: f32 = 4.0;

fn vehicle() -> VehicleType {
    VehicleType {
        id: VehicleTypeId(12),
        length_m: LEN,
        front_m: 3.0,
        acceleration_m_s2: 0.3,
        braking_m_s2: 1.0,
        top_speed_m_s: 10.0,
    }
}

/// The embedded core on a 3 x 3 grid of uncontrolled junctions (one lane each way).
fn core(flow_pack: u8) -> (Network, Core) {
    let g = common::grid(3, 3, 150.0, 1, &[], false);
    let mut c = Core::new(
        Config {
            tick_s: 1.0,
            threads: 1,
            max_vehicles: 64,
            ..Config::default()
        },
        Rules::lane3(SignalKind::default()),
    );
    c.p.flow_pack = flow_pack;
    c.build_embedded(&g.net, &LaneLengths::default());
    assert_eq!(c.flow_on(), flow_pack == 1);
    (g.net, c)
}

/// Two crossing movements of one junction, `a` and `b` (not a merge), and `a`'s clear point
/// against `b` (metres along `a`'s box its rear must be past for `b` to be entered: the entry
/// of `b`'s conflicts that is `a`), with room in `a`'s box for a vehicle past it.
fn pair(n: &Net) -> (u32, u32, f32) {
    for b in 0..n.movements.len() as u32 {
        let mb = &n.movements[b as usize];
        for e in mb.conf_off as usize..(mb.conf_off + mb.conf_len) as usize {
            let a = n.conflicts[e];
            let ma = &n.movements[a as usize];
            let x = n.conflict_clear[e];
            let box_a = n.lanes[ma.lane as usize].length;
            if ma.to_lane != mb.to_lane
                && ma.from_lane != mb.from_lane
                && x.is_finite()
                && x > 1.0
                && x + LEN + 2.0 < box_a
                && n.lanes[mb.from_lane as usize].length > 60.0
            {
                return (a, b, x);
            }
        }
    }
    panic!("no crossing pair with room past its clear point");
}

fn road_place(n: &Net, lane: u32, offset_m: f32) -> Place {
    let node = n.lanes[lane as usize].node;
    Place::Road {
        segment: n.node_segment[node as usize],
        direction: if node.is_multiple_of(2) {
            Direction::AToB
        } else {
            Direction::BToA
        },
        lane: (lane - n.node_lane0[node as usize]) as u8,
        offset_m,
    }
}

fn route_to(n: &Net, lane: u32) -> Route {
    let mut r = Route::default();
    r.next[0] = n.node_segment[n.lanes[lane as usize].node as usize];
    r.len = 1;
    r
}

fn slot(c: &Core, trip: u32) -> usize {
    c.veh
        .iter()
        .position(|v| v.trip.trip.0 == trip && v.phase == Phase::Driving)
        .expect("driving")
}

/// A (trip 1) in `a`'s box at `a_off`, B (trip 2) on `b`'s entry lane, its front `b_back` m
/// before the line, both at rest; a frame begun.
fn scene(flow_pack: u8, a_off: f32, b_back: f32) -> (Core, u32, u32, f32, [VehicleImport; 2]) {
    let (_net, mut c) = core(flow_pack);
    let (a, b, x) = pair(&c.net);
    let (ma, mb) = (c.net.movements[a as usize], c.net.movements[b as usize]);
    let lb = c.net.lanes[mb.from_lane as usize].length;
    let ia = VehicleImport {
        key: VehicleKey { slot: 1, stamp: 1 },
        trip: TripId(1),
        vehicle: vehicle(),
        place: Place::Box {
            junction: ma.junction,
            turn: ma.turn,
            offset_m: a_off,
        },
        speed_m_s: 0.0,
        route: route_to(&c.net, ma.to_lane),
        entering: false,
    };
    let ib = VehicleImport {
        key: VehicleKey { slot: 2, stamp: 1 },
        trip: TripId(2),
        place: road_place(&c.net, mb.from_lane, lb - b_back - 1.0),
        route: route_to(&c.net, mb.to_lane),
        ..ia
    };
    let clock = c.clock();
    c.take_over(clock, &[ia, ib]);
    c.begin_frame(&[], &[]);
    (c, a, b, x, [ia, ib])
}

/// A past its clear point, B granted `b` on it (as the request pass grants it under
/// the flow pack); the host moves A back inside its box to `back` metres of rear past the
/// point (negative: short of it). Returns whether B still holds `b`, and the grants S11 gave
/// back.
fn relocate_back(flow_pack: u8, back: f32) -> (bool, u64) {
    let (mut c, a, b, x, imps) = scene(flow_pack, 1.0, 40.0);
    let (ia, ib) = (slot(&c, 1), slot(&c, 2));
    // The host offset of A against the step's front.
    let delta = c.veh[ia].s - 1.0;
    // A's rear 1 m past the clear point, as if it had driven there in this frame.
    let s_past = x + LEN + 1.0;
    {
        let w = &mut c.veh[ia];
        w.odo += f64::from(s_past - w.s);
        w.s = s_past;
    }
    c.emb.odo_mark[ia] = c.veh[ia].odo - 50.0;
    // B: nothing but `b`, granted.
    c.give_back_commits(ib, 0);
    {
        let w = &mut c.veh[ib];
        w.commits[0] = b;
        w.ncommit = 1;
    }
    c.lists.occupants[b as usize] += 1;
    c.rebuild_lists();
    assert_eq!(c.lists.occupants[a as usize], 1, "A in its box");
    assert!(
        junction::conflicts_cleared(&c.net, &c.lists, &c.veh, b),
        "A's rear past the clear point: `b` clear of it (the clear-point grant)"
    );
    c.check_invariants().unwrap();
    let before = c.emb.stats.host_conflict_gave_back;
    // The host moves A back inside its box, its rear `back` m past the point.
    let r = VehicleImport {
        place: Place::Box {
            junction: c.net.movements[a as usize].junction,
            turn: c.net.movements[a as usize].turn,
            offset_m: x + LEN + back - delta,
        },
        ..imps[0]
    };
    assert_eq!(c.relocate(&r), Ok(Relocated::Kept));
    let rear = c.veh[ia].s - LEN;
    assert!(
        (rear - (x + back)).abs() < 1e-3,
        "rear {rear} vs {}",
        x + back
    );
    c.emb_flush_puts();
    let _ = imps[1];
    let v = c.veh[ib];
    let holds = v.commits[..v.ncommit as usize].contains(&b);
    (holds, c.emb.stats.host_conflict_gave_back - before)
}

#[test]
fn p1_2_a_vehicle_moved_back_behind_its_clear_point_has_the_crossing_grant_given_back() {
    // Flow pack: behind the point, B's grant is tested again and given back (B can stop).
    let (holds, gave) = relocate_back(1, -1.5);
    assert!(!holds, "B's grant across A's path given back");
    assert_eq!(gave, 1);
    // Moved back but still past the point: the grant still stands (the clear point's own test).
    let (holds, gave) = relocate_back(1, 0.5);
    assert!(holds, "B keeps its grant: A still past the point");
    assert_eq!(gave, 0);
    // Flow pack off: unchanged (a backward move inside a box tests no grants).
    let (holds, gave) = relocate_back(2, -1.5);
    assert!(holds);
    assert_eq!(gave, 0);
}

/// A stands in its box with its rear past the clear point; B, at its line, is granted
/// `b` by the request pass. The grant is a clean one: never exempt from the overlap
/// checker, nor counted as one past vehicles behind it; then B drives into its box beside A
/// and the checker (which counts B) holds.
#[test]
fn p2_9_a_pass_11_grant_is_not_exempt_from_the_overlap_checker() {
    let (mut c, a, b, x, _) = scene(1, 1.0, 0.5);
    let (ia, ib) = (slot(&c, 1), slot(&c, 2));
    let s_past = x + LEN + 1.0;
    {
        let w = &mut c.veh[ia];
        w.odo += f64::from(s_past - w.s);
        w.s = s_past;
        // A stays where it is: its route ends nowhere it can reach in these ticks.
        w.v = 0.0;
    }
    c.give_back_commits(ib, 0);
    c.rebuild_lists();
    let behind0 = c.behind_grants[0];
    let mut granted = false;
    for t in 0..12 {
        // Hold A in place (a host holding it there), past the point.
        {
            let w = &mut c.veh[ia];
            w.v = 0.0;
        }
        c.advance(SimDuration(1_000_000));
        let v = c.veh[ib];
        let has = v.commits[..v.ncommit as usize].contains(&b)
            || (c.net.lanes[v.lane as usize].is_box()
                && c.net.lanes[v.lane as usize].movement == b);
        let a_in = c.veh[ia].phase == Phase::Driving
            && c.net.lanes[c.veh[ia].lane as usize].is_box()
            && c.net.lanes[c.veh[ia].lane as usize].movement == a;
        if has && a_in {
            granted = true;
            assert_eq!(
                v.flags & (flag::EMB_BEHIND_GRANT | flag::EMB_HOST_OVERLAP),
                0,
                "tick {t}: B's clear-point grant exempt from the overlap checker"
            );
            assert_eq!(
                c.behind_grants[0], behind0,
                "tick {t}: counted as past vehicles behind"
            );
        }
        if let Err(e) = c.check_invariants() {
            panic!("tick {t}: {e}");
        }
    }
    assert!(
        granted,
        "B was granted `b` with A in its box past the clear point"
    );
}

/// The stopping envelope of a vehicle whose type's acceleration is malformed is the
/// one at the floor (`MIN_ACCEL`), finite; a well-formed one is its own.
#[test]
fn p1_8_the_stopping_envelope_floors_a_malformed_acceleration() {
    for flow_pack in [1u8, 2] {
        let (_net, c) = core(flow_pack);
        let m = (0..c.net.movements.len())
            .find(|&m| c.net.lanes[c.net.movements[m].lane as usize].length > 5.0)
            .unwrap();
        let mv = c.net.movements[m];
        let need = |a: f32| -> f32 {
            let mut v = Veh {
                phase: Phase::Driving,
                lane: mv.lane,
                s: 0.0,
                v: 5.0,
                ..Veh::default()
            };
            v.trip.vehicle = vehicle();
            v.trip.vehicle.acceleration_m_s2 = a;
            let got = RefCell::new(Vec::new());
            c.envelope(&v, &|l, x| got.borrow_mut().push((l, x)));
            let got = got.into_inner();
            let x = got
                .iter()
                .find(|&&(l, _)| l == mv.to_lane as usize)
                .map(|&(_, x)| x)
                .expect("the exit lane raised");
            x + c.net.lanes[mv.lane as usize].length
        };
        let floor = need(MIN_ACCEL);
        assert!(floor.is_finite() && floor > 0.0);
        for a in [
            0.0f32,
            -0.5,
            f32::NAN,
            f32::INFINITY,
            f32::NEG_INFINITY,
            1e-9,
        ] {
            let n = need(a);
            assert_eq!(
                n.to_bits(),
                floor.to_bits(),
                "flow_pack {flow_pack}: {a}: {n} vs {floor}"
            );
        }
        let mut prev = floor;
        for a in [0.001f32, 0.069, 0.50] {
            let n = need(a);
            assert!(
                n.is_finite() && n >= prev,
                "flow_pack {flow_pack}: {a}: {n} (prev {prev})"
            );
            prev = n;
        }
    }
    let _ = NONE;
}
