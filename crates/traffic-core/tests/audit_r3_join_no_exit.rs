//! A lot vehicle joining a short road lane whose lane plan permits **no**
//! movement out of it at all. The first fix (`Core::join_plan_lane`) plans it again from that
//! lane over the lane's own movements; with none, the plan job's first-edge list was empty, and
//! an empty `first_edges` reads as unrestricted (`rules/route.rs`). The search found the way the
//! other lane allows, the join found no movement again, and the vehicle planned again every
//! `JOIN_NO_MOVE_RETRY_S` (30 s) for good, its seat held. Under the flow pack a plan from a lane
//! with no movement is now no route: the seat is given up and the trip, with no other seat, is
//! cancelled. With the flow pack off the step is unchanged bit for bit.
//!
//! The city is that of `audit_r2_join_no_move.rs`: three rows of five junctions, the middle
//! row's second link (segment 5, J1 to J2) 4 m with two lanes a direction and a lot at its
//! middle. Here segment 5 AToB is governed with only its inner lane (0) permitted (straight on
//! and left); the kerb lane (1, the lot's join lane) has no movement.
mod common;

use common::*;
use traffic_contract::*;
use traffic_core::rules::lane_use::LanePlan;
use traffic_core::rules::Rules;
use traffic_core::{Config, Core};

const LINK: u32 = 5;
const SOUTH_OF_J2: u32 = 19;
const LOT_TRIP: u32 = 1;

fn city() -> Network {
    let mut g = grid_at(
        &[0.0, 200.0, 228.0, 428.0, 628.0],
        &[0.0, 200.0, 400.0],
        2,
        &[],
        false,
    );
    add_lots(&mut g.net, 2);
    let link = &g.net.segments[LINK as usize];
    assert!((link.length_m - 4.0).abs() < 0.01, "the 4 m link");
    g.net
}

/// Segment 5 AToB governed: lane 0 straight on and left; lane 1 (the join lane): nothing.
fn plan() -> LanePlan {
    let mut p = LanePlan::default();
    let a = Direction::AToB;
    p.allow((LINK, a, 0), (6, a, 0));
    p.allow((LINK, a, 0), (SOUTH_OF_J2, a, 0));
    p
}

fn building(net: &Network, seg: u32) -> u32 {
    net.buildings
        .iter()
        .position(|b| {
            b.curb
                .is_some_and(|c| c.segment.0 == seg && c.direction == Direction::AToB)
        })
        .expect("the segment's building") as u32
}

struct Run {
    lot_delivered: bool,
    lot_cancelled_at: Option<u32>,
    no_move: u64,
    no_move_plans: u64,
    taken: u32,
    vehicles_left: usize,
}

fn run(flow_pack: u8, ticks: u32) -> Run {
    let net = city();
    let mut core = Core::new(
        Config {
            tick_s: 1.0,
            threads: 1,
            max_vehicles: 16,
            ..Config::default()
        },
        Rules::standin(),
    );
    core.p.flow_pack = flow_pack;
    core.lane_plan = Some(plan());
    core.rebuild(&net);
    for gi in 0..net.seat_groups.len() as u32 {
        core.set_free_seats(SimTime(0), gi, 100).unwrap();
    }
    let origin = building(&net, LINK);
    assert!(net.buildings[origin as usize].lot.is_some());
    let dest = building(&net, SOUTH_OF_J2);
    core.add_trip(SimTime(0), &trip(LOT_TRIP, origin, &[dest], 12.0))
        .unwrap();
    let mut r = Run {
        lot_delivered: false,
        lot_cancelled_at: None,
        no_move: 0,
        no_move_plans: 0,
        taken: 0,
        vehicles_left: 0,
    };
    for t in 0..ticks {
        core.step(SimDuration::from_secs_f64(1.0), &mut AcceptAll);
        for e in core.output().events {
            match e.event {
                Event::Delivered { trip, .. } if trip.0 == LOT_TRIP => r.lot_delivered = true,
                Event::Cancelled { trip, .. } if trip.0 == LOT_TRIP => {
                    r.lot_cancelled_at.get_or_insert(t);
                }
                _ => {}
            }
        }
        if let Err(e) = core.check_invariants() {
            panic!("flow_pack {flow_pack} tick {t}: {e}");
        }
        remove_ended(&mut core);
    }
    r.no_move = core.join_tally[traffic_core::join_why::NO_MOVE];
    r.no_move_plans = core.join_no_move_plans;
    r.taken = core.taken.iter().sum();
    r.vehicles_left = core
        .output()
        .vehicles
        .iter()
        .filter(|v| !matches!(v.state, VehicleState::Free | VehicleState::Ended))
        .count();
    println!(
        "flow_pack {flow_pack}: lot trip delivered {} cancelled at {:?}, joins with no movement \
         {} (plans from the lane {}), seats taken {}, vehicles left {}",
        r.lot_delivered, r.lot_cancelled_at, r.no_move, r.no_move_plans, r.taken, r.vehicles_left
    );
    r
}

#[test]
fn a_join_lane_with_no_movement_at_all_gives_its_seat_up_instead_of_planning_for_good() {
    let r = run(1, 1_200);
    assert!(r.no_move >= 1, "the case: the join found no movement");
    assert!(r.no_move_plans >= 1, "it planned again from its lane");
    assert!(
        r.no_move_plans <= 2,
        "no plan again every {} s with the seat held",
        30
    );
    assert!(!r.lot_delivered, "no way out of the join lane");
    assert!(
        r.lot_cancelled_at.is_some_and(|t| t < 120),
        "cancelled at once (no route), not held"
    );
    assert_eq!(r.taken, 0, "the seat given back");
    assert_eq!(r.vehicles_left, 0, "nothing left standing in the lot");
}

#[test]
fn with_the_flow_pack_off_the_join_still_waits_as_before() {
    // The negative control: with the flow pack off, no plan from the lane at all.
    let r = run(2, 600);
    assert!(r.no_move >= 1, "the case");
    assert_eq!(
        r.no_move_plans, 0,
        "no plan from the lane with the flow pack off"
    );
    assert!(
        r.lot_cancelled_at.is_none(),
        "flow pack off: the join still waits"
    );
}
