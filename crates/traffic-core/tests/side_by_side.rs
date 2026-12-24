//! `lane_flow::AGAIN` (CONTRACT 27.14 (h)): two vehicles side by side at the line, each in the
//! lane the other needs.
//!
//! On a recorded city's day two such vehicles stood for up to 3.4 hours (v1.0, twelve and more
//! vehicles behind them): a plain node before a road of 9 m, then the junction whose turns
//! each lane has its own of. The 9 m are long enough to stand in and too short to change lanes
//! in, so each needed the lane beside it before the plain node. An ask is made once per road:
//! both had lapsed, neither could back up, and every new plan gave the same route, since 27.8
//! takes a road it can stand in for a way on.
//!
//! The bench: a 176 m approach, a plain node, a road of 6.5 m, a signal with a leg on each side
//! (the left from the inner lane only, the right from the kerb lane only), and streets round it.
mod common;

use common::*;
use traffic_contract::{embedded::*, *};
use traffic_core::rules::following::{Idm, IdmParams};
use traffic_core::rules::Rules;
use traffic_core::{lane_flow, Config, Core};

/// The middle row's segments: the approach, the short road, the road on; the legs.
const APPROACH: u32 = 3;
const SHORT: u32 = 4;
const SOUTH: u32 = 11;
const NORTH: u32 = 15;
/// The plain node's other two legs, closed.
const PLAIN: [u32; 2] = [10, 14];

fn veh(id: u32, lane: u8, x: f32, to: u32, dir: Direction) -> VehicleImport {
    let mut route = Route {
        len: 2,
        stop: Some(Stop {
            segment: to,
            direction: dir,
            offset_m: 100.0,
            road_types: 1,
            reach_before_m: 4.0,
            either_direction: false,
        }),
        ..Default::default()
    };
    route.next[0] = SHORT;
    route.next[1] = to;
    VehicleImport {
        key: VehicleKey { slot: id, stamp: 1 },
        trip: TripId(id),
        vehicle: VehicleType {
            braking_m_s2: 0.36,
            ..car(5.0)
        },
        place: Place::Road {
            segment: APPROACH,
            direction: Direction::AToB,
            lane,
            offset_m: x,
        },
        speed_m_s: 0.0,
        route,
        entering: false,
    }
}

/// The two heads and one behind each, all four in the lane they cannot turn from. Returns how
/// many have left the approach after `secs`, and how many stand at their stop.
fn run(rules: u8, secs: u32) -> (usize, usize) {
    let xs = [0.0, 200.0, 230.5, 430.5];
    let mut net = grid_at(&xs, &[0.0, 150.0, 300.0], 2, &[(2, 1)], false).net;
    net.road_types.push(RoadType {
        id: RoadTypeId(1),
        lane_width_m: 3.5,
        first_lane_offset_m: 0.0,
        free_speed_m_s: None,
        vehicles: false,
    });
    for (k, s) in net.segments.iter_mut().enumerate() {
        if PLAIN.contains(&(k as u32)) {
            s.road_type = RoadTypeId(1);
        }
    }
    assert!((net.segments[SHORT as usize].length_m - 6.5).abs() < 0.01);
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
    let mut c = Core::new(
        Config::host_default(1, 64, 1),
        Rules {
            following: Box::new(Idm {
                params: IdmParams {
                    jam_spacing_m: 2.0,
                    ..Default::default()
                },
            }),
            ..Rules::host_default()
        },
    );
    c.p.flow_pack = 1;
    c.p.s_queue = 2.0;
    c.p.own_plan_budget = 64;
    c.lane_flow = rules;
    c.set_own_routes(12);
    c.set_hold_arrivals(true);
    c.set_own_signals(&[6]);
    c.build_embedded(&net, &lengths);
    c.take_over(c.clock(), &[]);
    let mut hb: Vec<Handback> = Vec::new();
    let mut rc = Vec::new();
    for t in 0..secs / 2 {
        c.begin_frame(&[], &[]);
        if t == 0 {
            for (id, lane, x) in [(1, 0, 171.5), (2, 1, 171.5), (3, 0, 163.0), (4, 1, 163.0)] {
                let (to, dir) = if lane == 0 {
                    (SOUTH, Direction::BToA)
                } else {
                    (NORTH, Direction::AToB)
                };
                c.put(&veh(id, lane, x, to, dir)).unwrap();
            }
        }
        c.advance(SimDuration(2_000_000));
        c.check_invariants().unwrap();
        hb.clear();
        c.handback(&mut hb);
        rc.clear();
        c.route_changes(&mut rc);
    }
    let on = |h: &Handback, s: u32| matches!(h.place, Place::Road { segment, .. } if segment == s);
    let left = hb.iter().filter(|h| !on(h, APPROACH)).count();
    let there = hb.iter().filter(|h| on(h, SOUTH) || on(h, NORTH)).count();
    (left + 4 - hb.len(), there)
}

#[test]
fn two_side_by_side_in_each_others_lane_go_on() {
    // v1.0's rules: an hour later both stand where they stood, the two behind them too.
    let before = run(
        lane_flow::ALL & !(lane_flow::AGAIN | lane_flow::ROLL),
        3_600,
    );
    // Either rule for a lane with a dead chain gets them away: 27.14 (h) after the ask that
    // lapsed, (i) at once.
    let again = run(lane_flow::ALL & !lane_flow::ROLL, 3_600);
    let roll = run(lane_flow::ALL & !lane_flow::AGAIN, 1_800);
    let after = run(lane_flow::ALL, 1_800);
    println!("before {before:?} again {again:?} roll {roll:?} after {after:?}");
    assert_eq!(before, (0, 0));
    assert_eq!(again, (4, 4));
    assert_eq!(roll, (4, 4));
    assert_eq!(after, (4, 4));
}
