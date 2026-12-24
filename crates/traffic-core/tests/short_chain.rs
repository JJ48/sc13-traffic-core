//! The two strandings at a chain of short lanes:
//!
//! - a route through four lanes in a row too short to stand in (LV J368: a 12.09 m bus
//!   over 11.31, 9.52, 6.06 and 4.95 m connectors) needs five grants at once to reach a lane it
//!   can stand in. The way on (27.6) took it with five while the grant took four at most: the
//!   bus waited at its line for good (89,464 s in LV). Under the flow pack a vehicle may hold
//!   `state::MAX_COMMITS` grants and the way on looks within that same budget
//!   (`Net::commit_budget`, `Net::way_depth`): it goes through. With the flow pack off the
//!   step is as before, bit for bit (it still waits there: the negative check).
//! - the end of a cut route (`flag::ROUTE_CUT`, a plan longer than `ROUTE_MAX` nodes) on
//!   a ~0 m link (LV J744, trip 11561, 27 h) was taken as its stop: the grant into it was given,
//!   the vehicle could not stop on the link and held that grant at its line for good, and a
//!   plan on needs no grant held. Under the flow pack a chain into a cut route's end is not
//!   granted, and the vehicle standing at its line within the budget of that end plans on.
mod common;

use common::*;
use traffic_contract::*;
use traffic_core::rules::Rules;
use traffic_core::{Config, Core};

const BUS_LEN: f32 = 12.09;
/// LV J368's connectors, in order.
const LINKS: [f32; 4] = [11.31, 9.52, 6.06, 4.95];
const SETBACK2: f32 = 24.0;

fn bus() -> VehicleType {
    VehicleType {
        id: VehicleTypeId(158),
        length_m: BUS_LEN,
        front_m: 8.5,
        acceleration_m_s2: 0.3,
        braking_m_s2: 1.0,
        top_speed_m_s: 8.0,
    }
}

fn core(net: &Network, flow_pack: u8) -> Core {
    let mut c = Core::new(
        Config {
            tick_s: 1.0,
            threads: 1,
            max_vehicles: 64,
            ..Config::default()
        },
        Rules::lane3(rules_signals()),
    );
    c.p.flow_pack = flow_pack;
    c.rebuild(net);
    for g in 0..net.seat_groups.len() as u32 {
        c.set_free_seats(SimTime(0), g, 10).unwrap();
    }
    c
}

fn rules_signals() -> traffic_core::rules::SignalKind {
    traffic_core::rules::SignalKind::default()
}

/// Steps one-second ticks until trip `id` ends (its stop reached) or `ticks` pass; the tick
/// it ended at, if it did. The invariants hold at every tick.
fn run_until_ended(c: &mut Core, id: u32, ticks: u32) -> Option<u32> {
    for t in 0..ticks {
        c.step(SimDuration::from_secs_f64(1.0), &mut AcceptAll);
        if let Err(e) = c.check_invariants() {
            panic!("tick {t}: {e}");
        }
        let ended = c
            .output()
            .vehicles
            .iter()
            .any(|v| v.trip == TripId(id) && v.state == VehicleState::Ended);
        remove_ended(c);
        if ended {
            return Some(t);
        }
    }
    None
}

/// One row: a 176 m segment, the four LV J368 links, a 176 m segment (segments 0 to 5).
fn chain_city() -> Network {
    let mut xs = vec![0.0f32, 200.0];
    for l in LINKS {
        xs.push(xs[xs.len() - 1] + SETBACK2 + l);
    }
    xs.push(xs[xs.len() - 1] + 200.0);
    grid_at(&xs, &[0.0], 1, &[], false).net
}

/// The bus from segment 0's kerb (eastbound) to segment 5's (eastbound); `None` if it never
/// got there, with the step's view of it.
fn bus_through(flow_pack: u8) -> (Option<u32>, String) {
    let net = chain_city();
    for (k, &l) in LINKS.iter().enumerate() {
        let len = net.segments[k + 1].length_m;
        assert!((len - l).abs() < 0.01, "link {k}: {len} m");
        assert!(len < BUS_LEN, "no link holds the bus");
    }
    let mut c = core(&net, flow_pack);
    assert_eq!(c.flow_on(), flow_pack == 1);
    let mut t = trip(1, 0, &[10], 8.0);
    t.vehicle = bus();
    c.add_trip(SimTime(0), &t).unwrap();
    let ended = run_until_ended(&mut c, 1, 600);
    (ended, c.debug_trip(1))
}

#[test]
fn a_bus_through_four_short_links_in_a_row_goes_through_under_the_flow_pack() {
    let (ended, view) = bus_through(1);
    println!("flow pack on: ended at {ended:?}");
    assert!(
        ended.is_some(),
        "the bus stranded before the chain (LV J368):\n{view}"
    );
}

#[test]
fn with_the_flow_pack_off_the_chain_is_as_before() {
    // The classic budget (four grants, a way on of five lanes) is kept bit for bit: the bus
    // still waits at the chain's line. This is the stranding the flow pack's budget fixes.
    let (ended, view) = bus_through(2);
    println!("flow pack off: ended at {ended:?}");
    assert!(ended.is_none(), "classic unchanged: it still waits\n{view}");
    assert!(view.contains("ncommit: 0"), "{view}");
}

/// One row of 40 junctions, 40 m apart (16 m links), but for segment `CUT_SEG`, ~0.5 m: a
/// plan from segment 0 is cut at `ROUTE_MAX` nodes, its end that short link. As at LV J744
/// (box 10816 into s853), the box into it is short (`CUT_BOX_M`): a car neither stands in
/// it nor in the link after it, so it waits at the line.
const CUT_SEG: usize = 31;
const CUT_BOX_M: f32 = 2.0;
fn cut_city() -> Network {
    let mut xs = vec![0.0f32];
    for k in 0..39 {
        let gap = if k == CUT_SEG { SETBACK2 + 0.5 } else { 40.0 };
        xs.push(xs[xs.len() - 1] + gap);
    }
    let mut net = grid_at(&xs, &[0.0], 1, &[], false).net;
    let j = &mut net.junctions[CUT_SEG];
    let t = j
        .turns
        .iter_mut()
        .find(|t| {
            t.from_segment.0 as usize == CUT_SEG - 1
                && t.to_segment.0 as usize == CUT_SEG
                && t.from_direction == Direction::AToB
        })
        .expect("the straight turn into the short link");
    let p0 = t.curve.points[0];
    let q = |d: f32| Vec3 {
        x: p0.x + d,
        y: p0.y,
        z: p0.z,
    };
    t.curve.points = [
        p0,
        q(CUT_BOX_M / 3.0),
        q(2.0 * CUT_BOX_M / 3.0),
        q(CUT_BOX_M),
    ];
    t.length_m = CUT_BOX_M;
    net
}

/// The car from segment 0's kerb to segment 38's (eastbound): the tick it ended at (if it
/// did), whether its route was seen cut at `ROUTE_MAX` nodes, the longest it stood without a
/// break (s), and the step's view of it if it did not end.
fn cut_route(flow_pack: u8) -> (Option<u32>, bool, f32, String) {
    let net = cut_city();
    assert!((net.segments[CUT_SEG].length_m - 0.5).abs() < 0.01);
    let mut c = core(&net, flow_pack);
    // From segment 0 eastbound to segment 38 eastbound: 39 nodes, cut at 32.
    c.add_trip(SimTime(0), &trip(1, 0, &[76], 10.0)).unwrap();
    let (mut cut_seen, mut stood) = (false, 0.0f32);
    for t in 0..900u32 {
        c.step(SimDuration::from_secs_f64(1.0), &mut AcceptAll);
        if let Err(e) = c.check_invariants() {
            panic!("tick {t}: {e}");
        }
        if let Some(v) = c
            .veh
            .iter()
            .find(|v| v.trip.trip.0 == 1 && v.phase == traffic_core::state::Phase::Driving)
        {
            cut_seen |= v.flags & traffic_core::state::flag::ROUTE_CUT != 0
                && v.route_len as usize == traffic_core::state::ROUTE_MAX;
            stood = stood.max(v.stand_s);
        }
        let ended = c
            .output()
            .vehicles
            .iter()
            .any(|v| v.trip == TripId(1) && v.state == VehicleState::Ended);
        remove_ended(&mut c);
        if ended {
            return (Some(t), cut_seen, stood, String::new());
        }
    }
    (None, cut_seen, stood, c.debug_trip(1))
}

/// Nothing but the cut route's end stops the car on the way (one lane each way, no other
/// vehicle, no signal): a stand this long is the stranding.
const STRAND_S: f32 = 60.0;

#[test]
fn a_cut_route_ending_on_a_short_link_plans_on_under_the_flow_pack() {
    let (ended, cut_seen, stood, view) = cut_route(1);
    println!("flow pack on: ended at {ended:?}, cut seen {cut_seen}, longest stand {stood} s");
    assert!(cut_seen, "the route was cut on the short link");
    assert!(
        ended.is_some(),
        "stranded at the cut route's end (LV J744):
{view}"
    );
    // Before the fix (flow pack on) the car took the grant into the short link as its stop
    // and stood at the cut route's end until a stand rule let it plan (261 s here; for good
    // at LV J744, where it held that grant at its line).
    assert!(
        stood < STRAND_S,
        "it stood {stood} s at the cut route's end (LV J744)"
    );
}

#[test]
fn with_the_flow_pack_off_a_cut_route_is_as_before() {
    // Classic, bit for bit: the end of the cut route is taken as its stop and the car stands
    // there until a stand rule lets it plan on (the stand the flow pack's fix takes away).
    let (ended, cut_seen, stood, view) = cut_route(2);
    println!("flow pack off: ended at {ended:?}, cut seen {cut_seen}, longest stand {stood} s");
    assert!(cut_seen);
    assert!(ended.is_some(), "{view}");
    assert!(
        stood >= STRAND_S,
        "classic unchanged: it still stands there"
    );
}
