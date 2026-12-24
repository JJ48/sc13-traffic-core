//! CONTRACT 23.39 (a): a stop given later is a stop like any other. With the step's own routes
//! (23.32, a record of 12 segments) and the arrivals held (23.34), a vehicle the host puts with
//! no stop and a route of 12 segments, then gives its stop 15 segments away (`set_route`),
//! is from then on one the step plans: planned, its route handed back, and it arrives.
//!
//! On a grid of 19 by 2 junctions 300 m apart (segments of 276 m, two lanes per direction,
//! no signals), ticks of 1 s, frames of 8 s.
//! Would prove 23.39 (a) wrong: after the stop is given, no plan is made; a route is handed
//! back that is shorter than the record and does not end at the stop; the vehicle is
//! reported `RouteEnded`, or does not reach its stop within 400 frames.
mod common;
#[path = "../../traffic-bench/examples/e1/host.rs"]
mod host;

use common::*;
use host::*;
use traffic_contract::embedded::{
    EmbeddedStep, Handback, ReportKind, Route, RouteHandback, Stop, VehicleImport, VehicleKey,
};
use traffic_contract::*;
use traffic_core::rules::{Rules, SignalKind};
use traffic_core::{Config, Core};

const FRAME_US: u64 = 8_000_000;
const RECORD: u8 = 12;

fn net() -> Network {
    let xs: Vec<f32> = (0..19).map(|i| i as f32 * 300.0).collect();
    grid_at(&xs, &[0.0, 300.0], 2, &[], false).net
}

fn core(net: &Network) -> Core {
    let host = EmbHost::new(
        net,
        HostDay {
            trips: Vec::new(),
            created_s: Vec::new(),
            initial_free: vec![0; net.seat_groups.len()],
            seat_events: Vec::new(),
        },
    );
    let mut c = Core::new(
        Config {
            tick_s: 1.0,
            threads: 1,
            max_vehicles: 64,
            ..Config::default()
        },
        Rules::lane3(SignalKind::Pressure),
    );
    c.set_hold_arrivals(true);
    c.set_own_routes(RECORD);
    c.build_embedded(net, &host.lane_lengths());
    c
}

/// The host's stub: segments `first..first + 12` of the bottom row (all A to B).
fn stub(first: u32, stop: Option<Stop>) -> Route {
    let mut r = Route {
        stop,
        ..Route::default()
    };
    for (k, s) in (first..first + 12).enumerate() {
        r.next[k] = s;
    }
    r.len = 12;
    r
}

/// A vehicle put with no stop, given its stop on segment 15 one frame later: it is planned,
/// hands back routes that are the record's length or end at its stop, never ends its route
/// short of the stop, and arrives there.
#[test]
fn a_stop_given_later_is_planned_to() {
    let n = net();
    let mut c = core(&n);
    let imp = VehicleImport {
        key: VehicleKey { slot: 1, stamp: 1 },
        trip: TripId(1),
        vehicle: car(5.0),
        place: Place::Road {
            segment: 0,
            direction: Direction::AToB,
            lane: 1,
            offset_m: 20.0,
        },
        speed_m_s: 8.0,
        route: stub(1, None),
        entering: false,
    };
    c.take_over(c.clock(), &[imp]);
    let st = Stop {
        segment: 15,
        direction: Direction::AToB,
        offset_m: 100.0,
        road_types: u64::MAX,
        reach_before_m: 10.0,
        either_direction: false,
    };
    let mut hb: Vec<Handback> = Vec::new();
    let mut rh: Vec<RouteHandback> = Vec::new();
    let (mut ended, mut reached, mut short) = (0u32, None, 0u32);
    let mut places: Vec<Place> = Vec::new();
    let mut planned_when_given = false;
    for f in 0..400 {
        if f == 1 {
            // The host gives the stop with its stub from the vehicle's segment on.
            let Place::Road { segment, .. } = places[0] else {
                panic!("not on a road: {:?}", places[0]);
            };
            assert!(c.set_route(TripId(1), &stub(segment + 1, Some(st))));
        }
        let plans = c.emb_stats().own_plans;
        c.begin_frame(&[], &[]);
        c.advance(SimDuration(FRAME_US));
        c.check_invariants().unwrap();
        hb.clear();
        c.handback(&mut hb);
        rh.clear();
        c.route_changes(&mut rh);
        let h = hb.iter().find(|h| h.trip == TripId(1)).expect("held");
        places.push(h.place);
        if f == 1 {
            planned_when_given = c.emb_stats().own_plans > plans;
        }
        for r in rh.iter().filter(|r| r.trip == TripId(1)) {
            if f >= 1 && r.len < RECORD && r.segments().last() != Some(&15) {
                short += 1;
            }
        }
        for r in c.reports().iter().filter(|r| r.trip == TripId(1)) {
            match r.kind {
                ReportKind::RouteEnded => ended += 1,
                ReportKind::ReachedStop => reached = reached.or(Some((f, r.place))),
                _ => {}
            }
        }
        if reached.is_some() {
            break;
        }
    }
    let s = c.emb_stats();
    println!(
        "planned in the frame given {planned_when_given}; plans {}; RouteEnded {ended}; short hand-backs {short} (the step's count {}); reached {reached:?}",
        s.own_plans, s.own_out_short_not_at_stop
    );
    assert!(
        planned_when_given,
        "no plan in the frame its stop was given"
    );
    assert_eq!(ended, 0, "it ended its route short of its stop");
    assert_eq!(
        short, 0,
        "hand-backs shorter than the record not ending at the stop"
    );
    assert_eq!(s.own_out_short_not_at_stop, 0);
    let (f, place) = reached.unwrap_or_else(|| {
        panic!(
            "never reached its stop; last places {:?}",
            &places[places.len().saturating_sub(5)..]
        )
    });
    assert!(
        matches!(
            place,
            Place::Road {
                segment: 15,
                direction: Direction::AToB,
                ..
            }
        ),
        "reported at {place:?} (frame {f})"
    );
}
