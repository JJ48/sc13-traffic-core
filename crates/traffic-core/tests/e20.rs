//! E20 (CONTRACT 23.34): a vehicle that reached its stop stays the step's, standing at its
//! stop and handed back at rest in every frame, until the host takes the arrival; with the
//! reach the host gives per stop (`Stop::reach_before_m`).
//!
//! On one straight segment of two lanes per direction (276 m), ticks of 1 s, frames of 8 s.
//! Would prove E20 wrong: a vehicle handed back with a speed above zero after it stood at its
//! point; a vehicle held at its stop not reported in a frame, or reported after it was taken;
//! a taken one still handed back; a vehicle past its stop reported; a follower over the held
//! vehicle's rear.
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

fn core(net: &Network, hold: bool) -> Core {
    core_with(net, hold, 0)
}

/// `own`: the step's own routes with a record of that many segments (0: the host's).
fn core_with(net: &Network, hold: bool, own: u8) -> Core {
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
    c.set_hold_arrivals(hold);
    c.set_own_routes(own);
    c.build_embedded(net, &host.lane_lengths());
    c
}

fn stop(offset_m: f32, reach_before_m: f32) -> Stop {
    stop_on(0, offset_m, reach_before_m)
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

/// A reach of 10 m: reported once its front is within 10 m of the point, it brakes to the
/// point and stands there; handed back at rest in every later frame, reported in each, until
/// taken; then gone, and taken only once.
#[test]
fn an_arrival_is_held_at_rest_until_taken() {
    let n = net();
    let mut c = core(&n, true);
    c.take_over(c.clock(), &[veh(1, 1, 40.0, 4.0, stop(150.0, 10.0))]);
    let mut hb = Vec::new();
    let mut first = None;
    let mut rest: Option<Handback> = None;
    for f in 0..40 {
        let r = frame(&mut c, &[], &[], &mut hb);
        let h = of(&hb, 1).expect("held until taken");
        if first.is_none() && reached(&r, 1) {
            first = Some(f);
            // Reported within its reach before the point (the hand-back offset is the
            // host's, as the stop's).
            assert!(offset(&h) >= 140.0 - 1.0, "{h:?}");
            let w = c.why(TripId(1)).unwrap();
            assert!(w.at_stop_since.is_some(), "{w:?}");
        }
        let Some(f0) = first else { continue };
        if f > f0 {
            assert!(reached(&r, 1), "frame {f}: held and not reported again");
            assert_eq!(c.emb_stats().at_stop_now, 1);
        }
        if let Some(p) = rest {
            assert_eq!(p, h, "frame {f}: it stood and was moved");
        } else if h.speed_m_s == 0.0 {
            assert!((offset(&h) - 150.0).abs() < 0.6, "stood short: {h:?}");
            rest = Some(h);
        }
        assert!(
            f <= f0 + 2 || rest.is_some(),
            "not at rest 2 frames after its report"
        );
        if f == f0 + 6 {
            break;
        }
    }
    assert!(rest.is_some());
    let r = frame(&mut c, &[], &[TripId(1)], &mut hb);
    assert!(of(&hb, 1).is_none(), "taken and still handed back");
    assert!(!reached(&r, 1), "taken and reported");
    assert_eq!(c.emb_stats().arrivals_taken, 1);
    assert!(!c.arrival_taken(TripId(1)), "taken twice");
}

/// A reach of 0: reported in the tick before its move would reach the point; it moves no
/// further in that frame (handed back short of the point with its speed above zero); not
/// taken by the next frame, the step completes the stop: at the point, at rest, reported.
#[test]
fn reach_0_is_handed_back_moving_once_then_at_its_point() {
    let n = net();
    let mut c = core(&n, true);
    c.take_over(c.clock(), &[veh(1, 1, 40.0, 4.0, stop(150.0, 0.0))]);
    let mut hb = Vec::new();
    let mut seen = 0;
    for f in 0..40 {
        let r = frame(&mut c, &[], &[], &mut hb);
        let h = of(&hb, 1).expect("held");
        if seen == 0 && reached(&r, 1) {
            seen = 1;
            assert!(offset(&h) < 150.0, "frame {f}: {h:?}");
            continue;
        }
        if seen >= 1 {
            assert!(reached(&r, 1));
            assert_eq!(h.speed_m_s, 0.0, "frame {f}: {h:?}");
            assert!((offset(&h) - 150.0).abs() < 1e-3, "frame {f}: {h:?}");
            seen += 1;
            if seen == 4 {
                break;
            }
        }
    }
    assert_eq!(seen, 4, "never reported");
    assert!(c.emb_stats().stops_completed >= 1);
}

/// 23.34 (c): held at its stop, given a new stop further on: it drives on and is reported
/// there.
#[test]
fn a_new_stop_drives_it_on() {
    let n = net();
    let mut c = core(&n, true);
    c.take_over(c.clock(), &[veh(1, 1, 40.0, 4.0, stop(100.0, 10.0))]);
    let mut hb = Vec::new();
    let mut f = 0;
    while !(of(&hb, 1).is_some_and(|h| h.speed_m_s == 0.0) && f > 2) {
        frame(&mut c, &[], &[], &mut hb);
        f += 1;
        assert!(f < 40);
    }
    let at = offset(&of(&hb, 1).unwrap());
    let new = [RouteUpdate {
        trip: TripId(1),
        route: route(stop(220.0, 10.0)),
    }];
    let r = frame(&mut c, &new, &[], &mut hb);
    assert!(!reached(&r, 1), "reported at its old stop after a new one");
    assert!(c.why(TripId(1)).unwrap().at_stop_since.is_none());
    let mut moved = false;
    let mut again = false;
    for _ in 0..40 {
        let r = frame(&mut c, &[], &[], &mut hb);
        let h = of(&hb, 1).unwrap();
        moved |= offset(&h) > at + 1.0;
        if reached(&r, 1) {
            again = true;
            assert!(offset(&h) >= 210.0 - 1.0, "{h:?}");
            break;
        }
    }
    assert!(moved && again);
}

/// Never taken: it stands, counted; the vehicle behind in its lane, going on through the
/// junction ahead, stops behind it without overlap and changes lane to pass it (27.3: a lane
/// beside that leads on; one whose own stop lies further on this stretch has no next node,
/// and waits); a vehicle given past its stop by more than a tick's move is never reported,
/// and counted.
#[test]
fn never_taken_it_stands_and_the_others_go_round() {
    let n = net();
    let mut c = core(&n, true);
    c.take_over(
        c.clock(),
        &[
            veh(1, 1, 120.0, 0.0, stop(130.0, 10.0)),
            veh(2, 1, 60.0, 3.0, stop_on(1, 100.0, 10.0)),
            veh(3, 0, 140.0, 2.0, stop(100.0, 10.0)),
        ],
    );
    let mut hb = Vec::new();
    let mut passed = false;
    let len = car(5.0).length_m;
    for f in 0..60 {
        let r = frame(&mut c, &[], &[], &mut hb);
        assert!(!reached(&r, 3), "reported past its stop");
        let a = of(&hb, 1).expect("never taken: held");
        if let Some(b) = of(&hb, 2) {
            if lane(&b) == lane(&a) && offset(&b) < offset(&a) {
                assert!(
                    offset(&a) - len - offset(&b) >= -1e-3,
                    "frame {f}: over its rear: {a:?} {b:?}"
                );
            }
            passed |= offset(&b) > offset(&a) + len;
        } else {
            passed = true;
        }
        if f > 3 {
            assert_eq!(a.speed_m_s, 0.0, "frame {f}: {a:?}");
        }
    }
    assert!(passed, "the follower never went round");
    let st = c.emb_stats();
    assert!(
        st.at_stop_now >= 1 && st.at_stop_longest_us >= 400_000_000,
        "{st:?}"
    );
    assert_eq!(st.past_stop, 1, "{st:?}");
}

/// The switch off: the arrival leaves the step at its report (as before E20).
#[test]
fn without_the_switch_the_arrival_leaves_at_once() {
    let n = net();
    let mut c = core(&n, false);
    c.take_over(c.clock(), &[veh(1, 1, 40.0, 4.0, stop(150.0, 10.0))]);
    let mut hb = Vec::new();
    for _ in 0..40 {
        let r = frame(&mut c, &[], &[], &mut hb);
        if reached(&r, 1) {
            assert!(of(&hb, 1).is_none());
            return;
        }
    }
    panic!("never reached");
}

/// The host moved a held arrival's record (as its writer puts a vehicle back): the take-over
/// misses the cache and the arrival, history, is not inferred again so far back. The host's
/// `arrival_taken` still ends the trip in the step (23.34 (b)), counted as taken unheld; a
/// trip without a stop is not taken.
#[test]
fn a_take_ends_the_trip_after_the_host_moved_its_record() {
    let n = net();
    let mut c = core(&n, true);
    let st = stop(150.0, 10.0);
    c.take_over(c.clock(), &[veh(1, 1, 40.0, 4.0, st)]);
    let mut hb = Vec::new();
    let mut held = false;
    for _ in 0..40 {
        let r = frame(&mut c, &[], &[], &mut hb);
        if reached(&r, 1) {
            held = true;
            break;
        }
    }
    assert!(held, "never reported");
    // The host writes it back 30 m short of its point, out of its reach.
    let h = of(&hb, 1).unwrap();
    c.take_over(c.clock(), &[veh(1, lane(&h), 120.0, 0.0, st)]);
    assert!(c.why(TripId(1)).unwrap().at_stop_since.is_none());
    let r = frame(&mut c, &[], &[TripId(1)], &mut hb);
    assert!(of(&hb, 1).is_none(), "taken and still handed back");
    assert!(!reached(&r, 1), "taken and reported");
    let s = c.emb_stats();
    assert_eq!((s.arrivals_taken, s.arrivals_taken_unheld), (1, 1));
    // Without a stop: the host's to take off.
    let mut v = veh(2, 0, 40.0, 4.0, st);
    v.route.stop = None;
    c.take_over(c.clock(), &[v]);
    assert!(!c.arrival_taken(TripId(2)));
    assert!(c.why(TripId(2)).unwrap().held);
}

/// Reported behind another held vehicle (its way to its point blocked): at rest behind it,
/// reported in every frame; once the one ahead is taken and its way is clear, it drives on to
/// its point and stands there (23.40: the reach is where it may be reported, not where it must
/// stand; 23.34 (a)'s rest short of the point withdrawn).
#[test]
fn blocked_short_of_its_point_it_goes_on_when_free() {
    let n = net();
    let mut c = core(&n, true);
    c.take_over(
        c.clock(),
        &[
            veh(1, 1, 120.0, 2.0, stop(130.0, 10.0)),
            veh(2, 1, 100.0, 3.0, stop(134.0, 14.0)),
        ],
    );
    let mut hb = Vec::new();
    let mut first2 = None;
    let mut taken1 = None;
    for f in 0..30 {
        // Vehicle 1 is taken 6 frames after vehicle 2's report.
        let take: Vec<TripId> = match first2 {
            Some(f0) if f == f0 + 6 => {
                taken1 = Some(f);
                vec![TripId(1)]
            }
            _ => Vec::new(),
        };
        let r = frame(&mut c, &[], &take, &mut hb);
        let b = of(&hb, 2).expect("never taken: held");
        if first2.is_none() && reached(&r, 2) {
            first2 = Some(f);
            if let Some(a) = of(&hb, 1) {
                assert!(offset(&b) < offset(&a), "not behind: {a:?} {b:?}");
            }
        }
        if let Some(f0) = first2 {
            if f > f0 {
                assert!(reached(&r, 2), "frame {f}: held and not reported");
            }
            if f > f0 + 1 && taken1.is_none() {
                assert_eq!(b.speed_m_s, 0.0, "frame {f}: blocked and moving: {b:?}");
                assert!(offset(&b) < 134.0 - 2.0, "frame {f}: {b:?}");
            }
        }
        if taken1.is_some_and(|t| f >= t + 2) {
            assert_eq!(b.speed_m_s, 0.0, "frame {f}: {b:?}");
            assert!((offset(&b) - 134.0).abs() < 0.6, "frame {f}: short: {b:?}");
        }
    }
    assert!(first2.is_some() && taken1.is_some(), "{first2:?}");
}

/// The take at other points of the host's order: after `advance` in the frame of the first
/// report (the report stands, counted once, nothing counted again), and before `begin_frame`
/// (the vehicle leaves; the next frame reports nothing of it). A trip not held: `false`.
#[test]
fn a_take_anywhere_in_the_frame_order() {
    let n = net();
    let mut c = core(&n, true);
    c.take_over(
        c.clock(),
        &[
            veh(1, 1, 40.0, 4.0, stop(150.0, 10.0)),
            veh(2, 0, 40.0, 4.0, stop(150.0, 10.0)),
        ],
    );
    let mut hb = Vec::new();
    let mut done = (false, false);
    for _ in 0..40 {
        c.begin_frame(&[], &[]);
        c.advance(SimDuration(FRAME_US));
        let first: Vec<TripId> = c
            .reports()
            .iter()
            .filter(|r| r.kind == ReportKind::ReachedStop)
            .map(|r| r.trip)
            .collect();
        if first.contains(&TripId(1)) && !done.0 {
            // After `advance`, in the frame of its first report.
            assert!(c.arrival_taken(TripId(1)));
            assert!(
                c.reports().iter().any(|r| r.trip == TripId(1)),
                "its report stands"
            );
            done.0 = true;
        }
        hb.clear();
        c.handback(&mut hb);
        assert!(done.0 == of(&hb, 1).is_none() || !done.0);
        if first.contains(&TripId(2)) && !done.1 {
            // Before the next `begin_frame`.
            assert!(c.arrival_taken(TripId(2)));
            done.1 = true;
            c.begin_frame(&[], &[]);
            assert!(
                c.reports().iter().all(|r| r.trip != TripId(2)),
                "reported once taken"
            );
            c.advance(SimDuration(FRAME_US));
            hb.clear();
            c.handback(&mut hb);
            assert!(of(&hb, 2).is_none());
        }
        if done.0 && done.1 {
            break;
        }
    }
    assert!(done.0 && done.1);
    let s = c.emb_stats();
    assert_eq!((s.arrivals_taken, s.reached_again), (2, 0), "{s:?}");
    assert!(!c.arrival_taken(TripId(9)), "a trip not held");
}

/// The host cleared a held vehicle's stop without taking it (its stop queue empty: the vehicle
/// stays on the road): a route update with no stop releases the hold. It is no longer
/// reported, drives on by the route given, stays in the step with its history, and
/// `arrival_taken` then returns `false` for it. With the host's routes and with the step's
/// own (a vehicle without a stop keeps the host's routes, 23.32 (h)).
#[test]
fn a_stop_cleared_releases_the_hold_and_keeps_the_vehicle() {
    for own in [0u8, 12] {
        let n = net();
        let mut c = core_with(&n, true, own);
        c.take_over(c.clock(), &[veh(1, 1, 120.0, 3.0, stop(150.0, 10.0))]);
        let mut hb = Vec::new();
        let mut held = 0;
        for _ in 0..40 {
            let r = frame(&mut c, &[], &[], &mut hb);
            if reached(&r, 1) {
                held += 1;
                if held == 3 {
                    break;
                }
            }
        }
        assert_eq!(held, 3, "own {own}: not held");
        let at = offset(&of(&hb, 1).unwrap());
        // On to segment 1 and beyond: the host's route, no stop.
        let mut route = Route::default();
        route.next[0] = 1;
        route.len = 1;
        let cleared = [RouteUpdate {
            trip: TripId(1),
            route,
        }];
        let mut moved = false;
        for f in 0..20 {
            let r = frame(&mut c, if f == 0 { &cleared } else { &[] }, &[], &mut hb);
            assert!(!reached(&r, 1), "own {own}, frame {f}: still reported");
            match of(&hb, 1) {
                Some(h) => {
                    let w = c.why(TripId(1)).unwrap();
                    assert!(w.at_stop_since.is_none(), "own {own}: {w:?}");
                    // Its history kept: the last event is still its report at the stop.
                    assert!(w.last_event.is_some(), "own {own}: {w:?}");
                    moved |= offset(&h) > at + 1.0 || h.speed_m_s > 0.0;
                }
                // Gone from the step only by driving off the end of its route (reported so).
                None => {
                    moved = true;
                    break;
                }
            }
        }
        assert!(moved, "own {own}: never drove on");
        assert!(
            !c.arrival_taken(TripId(1)),
            "own {own}: a vehicle without a stop taken"
        );
        let s = c.emb_stats();
        assert_eq!(s.arrivals_taken, 0, "own {own}: {s:?}");
    }
}
