//! CONTRACT 27.14 (g): two heads at a yield junction, each waiting for the other for good.
//!
//! In a live-like replay of a recorded city a junction froze for the rest of the day: the first
//! vehicle of one lane stood over its line without a grant (the host had put it there), the one
//! behind it held one. A head of the other road, lifted above its peers after `yield_lift_s`
//! (17.3), waited for that grant to be used, and closed the gap the first vehicle needed. The
//! lift assumes that those who hold a conflict finish; this one stood behind a vehicle without a
//! grant.
//!
//! The bench: `grid(3, 2, 200)`, junction 1 (a T, every approach yielding). `HEAD` and `BEHIND`
//! stand on segment 0 bound east, `SIDE` at segment 5's line turning left onto segment 1.
mod common;

use common::*;
use traffic_contract::{embedded::*, *};
use traffic_core::rules::following::{Idm, IdmParams};
use traffic_core::rules::Rules;
use traffic_core::{lane_flow, Config, Core};

const SIDE: u32 = 1;
const HEAD: u32 = 2;
const BEHIND: u32 = 3;

fn veh(id: u32, seg: u32, dir: Direction, x: f32) -> VehicleImport {
    let mut route = Route {
        len: 1,
        stop: Some(Stop {
            segment: 1,
            direction: Direction::AToB,
            offset_m: 100.0,
            road_types: u64::MAX,
            reach_before_m: 4.0,
            either_direction: false,
        }),
        ..Default::default()
    };
    route.next[0] = 1;
    VehicleImport {
        key: VehicleKey { slot: id, stamp: 1 },
        trip: TripId(id),
        vehicle: VehicleType {
            braking_m_s2: 0.36,
            ..car(5.0)
        },
        place: Place::Road {
            segment: seg,
            direction: dir,
            lane: 0,
            offset_m: x,
        },
        speed_m_s: 0.0,
        route,
        entering: false,
    }
}

/// How many of the three have left the junction's approaches after `ticks` of 2 s.
fn left(rules: u8, stood_s: f32, ticks: u32) -> usize {
    let mut net = grid(3, 2, 200.0, 2, &[], false).net;
    for a in &mut net.junctions[1].approaches {
        a.control = Control::Yield;
    }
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
        Config::host_default(1, 256, 1),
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
    c.p.own_plan_budget = 256;
    c.lane_flow = rules;
    c.set_own_routes(12);
    c.set_hold_arrivals(true);
    c.build_embedded(&net, &lengths);
    c.take_over(c.clock(), &[]);
    let mut hb: Vec<Handback> = Vec::new();
    let mut rc = Vec::new();
    for t in 0..ticks {
        c.begin_frame(&[], &[]);
        if t == 0 {
            c.put(&veh(SIDE, 5, Direction::BToA, 175.95)).unwrap();
            c.put(&veh(HEAD, 0, Direction::AToB, 175.95)).unwrap();
            c.put(&veh(BEHIND, 0, Direction::AToB, 168.0)).unwrap();
            // As the replay had them: the two heads have stood past the lift, the vehicle
            // behind holds the grant of the lane's movement east.
            let slot = |c: &Core, id: u32| {
                let of = |v: &traffic_core::state::Veh| v.trip.trip.0 == id;
                c.veh.iter().position(of).unwrap()
            };
            for id in [SIDE, HEAD] {
                let i = slot(&c, id);
                c.veh[i].stand_s = stood_s;
                c.veh[i].flags |= traffic_core::state::flag::STOPPED_AT_LINE;
            }
            let i = slot(&c, BEHIND);
            let lane = c.veh[i].lane;
            assert_eq!(lane, c.veh[slot(&c, HEAD)].lane);
            let east = c.net.movements_of_lane(lane).iter().copied().find(|&m| {
                let to = c.net.movements[m as usize].to_lane;
                c.net.node_segment[c.net.lanes[to as usize].node as usize] == 1
            });
            let m = east.unwrap();
            c.veh[i].commits[0] = m;
            c.veh[i].ncommit = 1;
            c.lists.occupants[m as usize] += 1;
            let to = c.net.movements[m as usize].to_lane as usize;
            c.lists.reserved[to] += traffic_core::junction::promise_m(&c.p, &c.veh[i]);
        }
        c.advance(SimDuration(2_000_000));
        c.check_invariants().unwrap();
        hb.clear();
        c.handback(&mut hb);
        rc.clear();
        c.route_changes(&mut rc);
    }
    assert_eq!(hb.len(), 3);
    hb.iter()
        .filter(|h| matches!(h.place, Place::Road { segment: 1, .. }))
        .count()
}

#[test]
fn a_standing_head_waits_for_the_one_its_holder_stands_behind() {
    // Both past the lift (300 s) and both short of it. Ten minutes: v1.0's rules hold all three
    // where they stand (the first of the lane goes by neither 16.5 nor 17.3).
    for stood_s in [400.0, 20.0] {
        assert_eq!(left(lane_flow::ALL & !lane_flow::BEHIND, stood_s, 300), 0);
        assert_eq!(left(lane_flow::ALL, stood_s, 60), 3);
    }
}
