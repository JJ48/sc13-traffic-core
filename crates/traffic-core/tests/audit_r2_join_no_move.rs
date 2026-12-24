//! A lot vehicle joining a road lane too short to stand in (CONTRACT 22.1),
//! whose lane plan does not let that lane make its planned turn. `join_test` finds no movement
//! (`join_why::NO_MOVE`), so the join can never go; before the fix `join_through` still marked
//! a waiting join, and on the join's turn (CONTRACT 22.9, `join_turn_blocks`) every road
//! request into the lane was refused for good (LV seed 1: J118 and J638, 83,364 refusals,
//! heads standing 17.5 h). Under the flow pack the join marks no wait, and the lot vehicle
//! plans again from that lane over its own movements (`Core::join_plan_lane`): it takes the
//! way the lane allows and is delivered. With the flow pack off the step is unchanged bit for
//! bit (the stand and the refusals stay, as the negative control shows).
//!
//! The city: three rows of five junctions; the middle row's second link (segment 5, J1 to J2)
//! is 4 m with two lanes a direction and a lot at its middle (building 10). The lane plan lets
//! its kerb lane (lane 1, the lot's join lane) go only straight on at J2; the inner lane also
//! turns left. The lot trip's seat is on the segment south of J2 (segment 19): its shortest
//! route is that left. Road trips from segment 4 to segment 7 go straight through both lanes
//! of segment 5 meanwhile.
mod common;

use common::*;
use traffic_contract::*;
use traffic_core::rules::lane_use::LanePlan;
use traffic_core::rules::Rules;
use traffic_core::{Config, Core};

const LINK: u32 = 5;
const SOUTH_OF_J2: u32 = 19;
const LOT_TRIP: u32 = 1;
const ROAD_TRIPS: u32 = 40;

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

/// Segment 5 AToB governed: lane 0 straight on (segment 6) and left (segment 19), lane 1
/// straight on only.
fn plan() -> LanePlan {
    let mut p = LanePlan::default();
    let a = Direction::AToB;
    p.allow((LINK, a, 0), (6, a, 0));
    p.allow((LINK, a, 0), (SOUTH_OF_J2, a, 0));
    p.allow((LINK, a, 1), (6, a, 1));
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
    lot_cancelled: bool,
    road_delivered: u32,
    join_turn_refusals: u64,
    no_move: u64,
    no_move_plans: u64,
}

fn run(flow_pack: u8, ticks: u32) -> Run {
    let net = city();
    let mut core = Core::new(
        Config {
            tick_s: 1.0,
            threads: 1,
            max_vehicles: 128,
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
    let (from, to) = (building(&net, 4), building(&net, 7));
    for k in 0..ROAD_TRIPS {
        let at = SimTime(u64::from(k) * 6_000_000);
        core.add_trip(at, &trip(100 + k, from, &[to], 12.0))
            .unwrap();
    }
    let mut r = Run {
        lot_delivered: false,
        lot_cancelled: false,
        road_delivered: 0,
        join_turn_refusals: 0,
        no_move: 0,
        no_move_plans: 0,
    };
    for t in 0..ticks {
        core.step(SimDuration::from_secs_f64(1.0), &mut AcceptAll);
        for e in core.output().events {
            match e.event {
                Event::Delivered { trip, .. } if trip.0 == LOT_TRIP => r.lot_delivered = true,
                Event::Delivered { .. } => r.road_delivered += 1,
                Event::Cancelled { trip, .. } if trip.0 == LOT_TRIP => r.lot_cancelled = true,
                _ => {}
            }
        }
        if let Err(e) = core.check_invariants() {
            panic!("flow_pack {flow_pack} tick {t}: {e}");
        }
        remove_ended(&mut core);
        if r.lot_delivered && r.road_delivered == ROAD_TRIPS {
            break;
        }
    }
    r.join_turn_refusals = core.join_turn_refusals;
    r.no_move = core.join_tally[traffic_core::join_why::NO_MOVE];
    r.no_move_plans = core.join_no_move_plans;
    println!(
        "flow_pack {flow_pack}: lot trip delivered {} cancelled {}, road trips delivered {}/{}, \
         road requests refused for a join's turn {}, joins with no movement {} (plans from the \
         lane {})",
        r.lot_delivered,
        r.lot_cancelled,
        r.road_delivered,
        ROAD_TRIPS,
        r.join_turn_refusals,
        r.no_move,
        r.no_move_plans
    );
    r
}

#[test]
fn a_join_with_no_movement_from_its_lane_blocks_no_road_vehicle_and_plans_from_that_lane() {
    let r = run(1, 4_000);
    assert!(r.no_move >= 1, "the case: the join found no movement");
    assert!(r.no_move_plans >= 1, "it planned again from its lane");
    assert_eq!(
        r.join_turn_refusals, 0,
        "no road request refused for a join that cannot go"
    );
    assert_eq!(r.road_delivered, ROAD_TRIPS, "every road trip delivered");
    assert!(!r.lot_cancelled, "the lot trip kept a way");
    assert!(r.lot_delivered, "the lot trip went the way its lane allows");
}

#[test]
fn with_the_flow_pack_off_the_join_still_waits_as_before() {
    // The negative control (`flow_pack` 2: off; 0 is on in the full mode): unchanged bit for
    // bit with the flow pack off, the join waits for good and the road requests into its lane
    // are refused on its turn.
    let r = run(2, 1_500);
    assert!(r.no_move >= 1, "the case");
    assert_eq!(
        r.no_move_plans, 0,
        "no plan from the lane with the flow pack off"
    );
    assert!(!r.lot_delivered, "flow pack off: the join still waits");
    assert!(
        r.join_turn_refusals > 0,
        "flow pack off: road requests refused on the join's turn"
    );
}
