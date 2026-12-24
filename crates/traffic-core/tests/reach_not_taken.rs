//! CONTRACT 23.40: the reach is where a vehicle may be reported as arrived, not where it must
//! stand. A vehicle reported within its reach and not taken by the host goes on by the ordinary
//! rules to its stop's point (following its leader, to the kerb lane when an ordinary lane
//! change is free) and stands there, held (23.34); it is reported in every frame.
//!
//! On one straight segment of two lanes per direction (276 m; lane 1 the kerb lane), ticks of
//! 1 s, frames of 8 s. Would prove 23.40 wrong: a vehicle reported within its reach, not taken,
//! left standing short of its point after the vehicle ahead of it has gone, or left in the
//! inner lane while the kerb lane beside it is free; a held vehicle not reported in a frame.
mod common;
#[path = "../../traffic-bench/examples/e1/host.rs"]
mod host;

use common::*;
use host::*;
use traffic_contract::embedded::{
    EmbeddedStep, Handback, ReportKind, Route, RouteUpdate, Stop, VehicleImport, VehicleKey,
};
use traffic_contract::*;
use traffic_core::rules::{Rules, SignalKind};
use traffic_core::{Config, Core};

const FRAME_US: u64 = 8_000_000;

fn net() -> Network {
    grid_at(&[0.0, 300.0, 600.0], &[0.0], 2, &[], false).net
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
    c.build_embedded(net, &host.lane_lengths());
    c
}

fn stop_on(segment: u32, offset_m: f32, reach_before_m: f32) -> Stop {
    Stop {
        segment,
        direction: Direction::AToB,
        offset_m,
        road_types: u64::MAX,
        reach_before_m,
        either_direction: false,
    }
}

fn route(st: Stop) -> Route {
    let mut r = Route {
        stop: Some(st),
        ..Route::default()
    };
    // On to segment 1 when the stop is there.
    if st.segment == 1 {
        r.next[0] = 1;
        r.len = 1;
    }
    r
}

fn veh(trip: u32, lane: u8, offset_m: f32, speed_m_s: f32, st: Stop) -> VehicleImport {
    VehicleImport {
        key: VehicleKey {
            slot: trip,
            stamp: 1,
        },
        trip: TripId(trip),
        vehicle: car(5.0),
        place: Place::Road {
            segment: 0,
            direction: Direction::AToB,
            lane,
            offset_m,
        },
        speed_m_s,
        route: route(st),
        entering: false,
    }
}

/// One frame (`taken` after `begin_frame`); the reports, and the hand-back into `hb`.
fn frame(
    c: &mut Core,
    routes: &[RouteUpdate],
    taken: &[TripId],
    hb: &mut Vec<Handback>,
) -> Vec<(TripId, ReportKind)> {
    c.begin_frame(&[], routes);
    for &t in taken {
        c.arrival_taken(t);
    }
    c.advance(SimDuration(FRAME_US));
    c.check_invariants().unwrap();
    hb.clear();
    c.handback(hb);
    c.reports().iter().map(|r| (r.trip, r.kind)).collect()
}

fn of(hb: &[Handback], t: u32) -> Option<Handback> {
    hb.iter().find(|h| h.trip == TripId(t)).copied()
}

fn offset(h: &Handback) -> f32 {
    match h.place {
        Place::Road { offset_m, .. } => offset_m,
        _ => f32::NAN,
    }
}

fn lane(h: &Handback) -> u8 {
    match h.place {
        Place::Road { lane, .. } => lane,
        _ => u8::MAX,
    }
}

fn reached(r: &[(TripId, ReportKind)], t: u32) -> bool {
    r.iter()
        .any(|x| x.0 == TripId(t) && x.1 == ReportKind::ReachedStop)
}

/// 23.40 (d): a reach of 10 m; a leader standing (held at its own stop) between the vehicle
/// and its stop; the host takes nothing while the leader stands and for three frames after it
/// has left. Before 23.40 the vehicle stood where it was reported, short of its point, for
/// good; now it goes on to its point and stands there, reported in every frame.
#[test]
fn not_taken_it_goes_on_to_its_point_after_its_leader_leaves() {
    let n = net();
    let mut c = core(&n);
    c.take_over(
        c.clock(),
        &[
            // The leader: held at its stop at 148 m (its rear at 143 m).
            veh(1, 1, 148.0, 0.0, stop_on(0, 148.0, 10.0)),
            // The vehicle: its stop at 150 m, reported from 140 m on.
            veh(2, 1, 100.0, 4.0, stop_on(0, 150.0, 10.0)),
        ],
    );
    let mut hb = Vec::new();
    let mut first: Option<usize> = None;
    let mut left: Option<usize> = None;
    let mut short: Option<Handback> = None;
    for f in 0..40 {
        // The leader is given a stop further on 4 frames after the vehicle's first report.
        let routes: Vec<RouteUpdate> = match (first, left) {
            (Some(f0), None) if f == f0 + 4 => {
                left = Some(f);
                vec![RouteUpdate {
                    trip: TripId(1),
                    route: route(stop_on(1, 100.0, 10.0)),
                }]
            }
            _ => Vec::new(),
        };
        let r = frame(&mut c, &routes, &[], &mut hb);
        let h = of(&hb, 2).expect("never taken: held");
        if first.is_none() && reached(&r, 2) {
            first = Some(f);
            assert!(offset(&h) >= 140.0 - 1.0, "reported out of reach: {h:?}");
        }
        let Some(f0) = first else { continue };
        if f > f0 {
            assert!(
                reached(&r, 2),
                "frame {f}: within reach, untaken, not reported"
            );
        }
        if left.is_none() && f == f0 + 3 {
            // Behind the standing leader, short of its point, at rest.
            assert_eq!(h.speed_m_s, 0.0, "{h:?}");
            assert!(offset(&h) < 150.0 - 2.0, "not short of its point: {h:?}");
            short = Some(h);
            let w = c.why(TripId(2)).unwrap();
            assert!(w.at_stop_since.is_some() && w.driving_on_to_stop, "{w:?}");
            // 23.40 (c): counted at the start of each frame after its report.
            assert_eq!(c.emb_stats().reach_not_taken, 3);
        }
        if let Some(l) = left {
            if f == l + 3 {
                // Three frames after the leader left: at its point, at rest, in its lane.
                assert_eq!(h.speed_m_s, 0.0, "frame {f}: {h:?}");
                assert!(
                    (offset(&h) - 150.0).abs() < 0.6,
                    "frame {f}: parked short of its point after its leader left: {h:?} (it stood at {short:?})"
                );
                break;
            }
        }
    }
    assert!(left.is_some(), "{first:?}");
    let w = c.why(TripId(2)).unwrap();
    assert!(w.at_stop_since.is_some() && !w.driving_on_to_stop, "{w:?}");
    let r = frame(&mut c, &[], &[TripId(2)], &mut hb);
    assert!(
        of(&hb, 2).is_none() && !reached(&r, 2),
        "taken and still held"
    );
}

/// 23.40 (b): reported within its reach in the inner lane behind a held leader, with the kerb
/// lane beside it taken by another held vehicle; not taken. When that vehicle leaves and the
/// kerb lane is free, it changes to the kerb lane by an ordinary lane change and stands at its
/// point there.
#[test]
fn not_taken_in_the_inner_lane_it_goes_to_the_kerb_lane_when_free() {
    let n = net();
    let mut c = core(&n);
    c.take_over(
        c.clock(),
        &[
            // A leader held in the inner lane at 147 m; the vehicle behind it within its reach,
            // abreast of a vehicle held in the kerb lane at 143 m.
            veh(1, 0, 147.0, 0.0, stop_on(0, 147.0, 10.0)),
            veh(2, 0, 141.0, 0.0, stop_on(0, 150.0, 10.0)),
            veh(3, 1, 143.0, 0.0, stop_on(0, 143.0, 10.0)),
        ],
    );
    let mut hb = Vec::new();
    const LEAVE: usize = 3;
    for f in 0..LEAVE + 7 {
        // The vehicle in the kerb lane is given a stop further on.
        let routes: Vec<RouteUpdate> = if f == LEAVE {
            vec![RouteUpdate {
                trip: TripId(3),
                route: route(stop_on(1, 100.0, 10.0)),
            }]
        } else {
            Vec::new()
        };
        let r = frame(&mut c, &routes, &[], &mut hb);
        let h = of(&hb, 2).expect("never taken: held");
        assert!(
            reached(&r, 2),
            "frame {f}: within reach, untaken, not reported"
        );
        if f == LEAVE - 1 {
            assert_eq!((lane(&h), h.speed_m_s), (0, 0.0), "{h:?}");
            assert!(offset(&h) < 150.0 - 2.0, "{h:?}");
        }
        if f == LEAVE + 6 {
            assert_eq!(
                lane(&h),
                1,
                "frame {f}: left in the inner lane beside a free kerb lane: {h:?}"
            );
            assert_eq!(h.speed_m_s, 0.0, "{h:?}");
            assert!((offset(&h) - 150.0).abs() < 0.6, "{h:?}");
        }
    }
}
