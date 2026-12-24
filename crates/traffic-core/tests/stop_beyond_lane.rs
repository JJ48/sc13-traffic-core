//! CONTRACT 23.41: a stop whose point lies beyond its lane's end (in the box's part of the
//! segment) is reached at the lane's end, and the step says so.
//!
//! On one straight segment of two lanes per direction (lanes 276 m, nodes 300 m apart; lane 1
//! the kerb lane), ticks of 1 s, frames of 8 s; the stop at 284 m, 8 m beyond the lanes' end;
//! with the host's routes, the step's own routes, and an either-direction stop. Under the live
//! host's old condition (only within 6 m of the stop's point) it is never taken and stands at
//! its line (with nothing to say why). Would prove 23.41 wrong: under that
//! host, `why`'s `stop_beyond_lane_m` 0 or the count 0; under the host of 23.41 (b) (reported,
//! at rest, its front at its lane's stop value), not taken in the frame after that report.
mod common;
#[path = "../../traffic-bench/examples/e1/host.rs"]
mod host;

use common::*;
use host::*;
use traffic_contract::embedded::{
    EmbeddedStep, Handback, ReportKind, Route, Stop, VehicleImport, VehicleKey,
};
use traffic_contract::*;
use traffic_core::rules::{Rules, SignalKind};
use traffic_core::{Config, Core};

const FRAME_US: u64 = 8_000_000;
/// The stop's point (the host's position at its stop), m along segment 0, direction A to B.
const POINT_M: f32 = 284.0;
/// The old host takes an arrival within this of the point.
const TAKE_M: f32 = 6.0;
/// The lanes' stop value (their length), m, and the car's front length (`common::car`).
const LANE_M: f32 = 276.0;
const FRONT_M: f32 = 3.96;

fn core(net: &Network, own: u8) -> Core {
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
    c.set_own_routes(own);
    c.build_embedded(net, &host.lane_lengths());
    c
}

fn stop(either_direction: bool) -> Stop {
    Stop {
        segment: 0,
        direction: Direction::AToB,
        offset_m: POINT_M,
        road_types: u64::MAX,
        reach_before_m: 10.0,
        either_direction,
    }
}

fn veh(st: Stop) -> VehicleImport {
    VehicleImport {
        key: VehicleKey { slot: 1, stamp: 1 },
        trip: TripId(1),
        vehicle: car(12.0),
        place: Place::Road {
            segment: 0,
            direction: Direction::AToB,
            lane: 1,
            offset_m: 200.0,
        },
        speed_m_s: 8.0,
        route: Route {
            stop: Some(st),
            ..Route::default()
        },
        entering: false,
    }
}

/// The old host's condition: reported as arrived, on the stop's segment and direction, its
/// position within `TAKE_M` of the point.
fn takes_near(h: &Handback, reported: bool) -> bool {
    reported
        && matches!(h.place, Place::Road { segment: 0, direction: Direction::AToB, offset_m, .. }
            if (offset_m - POINT_M).abs() <= TAKE_M)
}

/// 23.41 (b): reported as arrived, at rest, its front at its lane's stop value (to 0.1 m).
fn takes_at_lane_end(h: &Handback, reported: bool) -> bool {
    reported
        && h.speed_m_s == 0.0
        && matches!(h.place, Place::Road { offset_m, .. }
            if (offset_m + FRONT_M - LANE_M).abs() <= 0.1)
}

struct Run {
    /// The frame in which the host took it (`None`: never in 40), and the first frame whose
    /// report found it at rest at its lane's end.
    taken: Option<usize>,
    at_end: Option<usize>,
    last: Option<Handback>,
    beyond_m: f32,
    count: u64,
}

fn drive(own: u8, either_direction: bool, host: fn(&Handback, bool) -> bool) -> Run {
    let n = grid_at(&[0.0, 300.0, 600.0], &[0.0], 2, &[], false).net;
    let mut c = core(&n, own);
    c.take_over(c.clock(), &[veh(stop(either_direction))]);
    let mut hb = Vec::new();
    let mut take = false;
    let mut run = Run {
        taken: None,
        at_end: None,
        last: None,
        beyond_m: 0.0,
        count: 0,
    };
    for f in 0..40 {
        c.begin_frame(&[], &[]);
        if take {
            assert!(c.arrival_taken(TripId(1)));
            c.advance(SimDuration(FRAME_US));
            c.check_invariants().unwrap();
            run.taken = Some(f);
            break;
        }
        c.advance(SimDuration(FRAME_US));
        c.check_invariants().unwrap();
        hb.clear();
        c.handback(&mut hb);
        let reported = c
            .reports()
            .iter()
            .any(|r| r.trip == TripId(1) && r.kind == ReportKind::ReachedStop);
        let h = hb
            .iter()
            .find(|h| h.trip == TripId(1))
            .copied()
            .expect("held until taken");
        if run.at_end.is_none() && takes_at_lane_end(&h, reported) {
            run.at_end = Some(f);
        }
        take = host(&h, reported);
        run.last = Some(h);
        run.beyond_m = c.why(TripId(1)).unwrap().stop_beyond_lane_m;
    }
    run.count = c.emb_stats().at_stop_beyond_lane;
    run
}

/// 23.41 (d), the old host: never taken, standing at its line; the step says why.
fn old_host(own: u8, either_direction: bool) {
    let r = drive(own, either_direction, takes_near);
    assert!(r.taken.is_none(), "taken: {:?}", r.last);
    assert!(r.at_end.is_some(), "not at its lane's end: {:?}", r.last);
    // The point (284 m plus the front) lies 12.01 m beyond the front at 275.95 m.
    let want = POINT_M + FRONT_M - (LANE_M - 0.05);
    assert!(
        (r.beyond_m - want).abs() < 0.1,
        "stop_beyond_lane_m {} (want {want}); {:?}",
        r.beyond_m,
        r.last
    );
    assert!(r.count >= 30, "at_stop_beyond_lane {}", r.count);
}

/// 23.41 (d), the host of (b): taken in the frame after the report that finds it at rest at
/// its lane's end.
fn new_host(own: u8, either_direction: bool) {
    let r = drive(own, either_direction, takes_at_lane_end);
    let a = r.at_end.expect("never reported at rest at its lane's end");
    assert_eq!(r.taken, Some(a + 1), "{:?}", r.last);
    assert!(a <= 8, "at its lane's end only at frame {a}");
}

#[test]
fn beyond_the_lane_end_with_the_hosts_routes() {
    old_host(0, false);
    new_host(0, false);
}

#[test]
fn beyond_the_lane_end_with_the_steps_routes() {
    old_host(12, false);
    new_host(12, false);
}

#[test]
fn beyond_the_lane_end_from_either_direction() {
    old_host(12, true);
    new_host(12, true);
}
