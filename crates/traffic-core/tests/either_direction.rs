//! CONTRACT 23.38: a stop that may be reached from either direction of its segment
//! (`Stop::either_direction`), with the step's own routes (23.32) and the arrivals held
//! (23.34).
//!
//! On a grid of 3 by 2 junctions 300 m apart (segments of 276 m, two lanes per direction,
//! no U-turns), ticks of 1 s, frames of 8 s. A vehicle drives segment 0 from A to B; its stop
//! is given in the other direction, at the point abreast of 150 m ahead of it.
//! Would prove 23.38 wrong: with the flag on, the vehicle leaves segment 0 before it is
//! reported at its stop (it went round the block), or it is reported anywhere but abreast of
//! the host's point in its own direction; with the flag off, anything changes.
//! 23.38 (f): `route_again` gives the trip's whole route in the next `route_changes`, once,
//! without allocating.
mod common;
#[path = "../../traffic-bench/examples/e1/host.rs"]
mod host;

use common::*;
use host::*;
use traffic_contract::embedded::{
    EmbeddedStep, Handback, ReportKind, Route, RouteHandback, RouteUpdate, Stop, VehicleImport,
    VehicleKey,
};
use traffic_contract::*;
use traffic_core::rules::{Rules, SignalKind};
use traffic_core::{Config, Core, EmbStats};

/// Counts the allocations of the thread that switched it on (`COUNT_HERE`).
struct Counting;
thread_local! {
    static COUNT_HERE: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    static COUNTED: std::cell::Cell<u64> = const { std::cell::Cell::new(0) };
}
fn counted_here() -> bool {
    COUNT_HERE.try_with(|c| c.get()).unwrap_or(false)
}
unsafe impl std::alloc::GlobalAlloc for Counting {
    unsafe fn alloc(&self, l: std::alloc::Layout) -> *mut u8 {
        if counted_here() {
            let _ = COUNTED.try_with(|c| c.set(c.get() + 1));
        }
        std::alloc::System.alloc(l)
    }
    unsafe fn dealloc(&self, p: *mut u8, l: std::alloc::Layout) {
        std::alloc::System.dealloc(p, l)
    }
    unsafe fn realloc(&self, p: *mut u8, l: std::alloc::Layout, n: usize) -> *mut u8 {
        if counted_here() {
            let _ = COUNTED.try_with(|c| c.set(c.get() + 1));
        }
        std::alloc::System.realloc(p, l, n)
    }
}
#[global_allocator]
static ALLOC: Counting = Counting;

const FRAME_US: u64 = 8_000_000;
const RECORD: u8 = 12;
/// Segment 0's length (300 m less the two set-backs of 12 m).
const LEN: f32 = 276.0;

fn net() -> Network {
    grid_at(&[0.0, 300.0, 600.0], &[0.0, 300.0], 2, &[], false).net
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

/// The stop on segment 0 in direction B to A, abreast of `abreast_m` in A to B.
fn across(abreast_m: f32, either: bool) -> Stop {
    Stop {
        segment: 0,
        direction: Direction::BToA,
        offset_m: LEN - abreast_m,
        road_types: u64::MAX,
        reach_before_m: 10.0,
        either_direction: either,
    }
}

fn veh(trip: u32, offset_m: f32, st: Stop) -> VehicleImport {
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
            lane: 1,
            offset_m,
        },
        speed_m_s: 8.0,
        route: Route {
            stop: Some(st),
            ..Route::default()
        },
        entering: false,
    }
}

/// Where the vehicle was handed back in each frame until its first report at its stop (at
/// most 150 frames), and the frame of that report.
struct Drive {
    places: Vec<Place>,
    reached: Option<usize>,
    stats: EmbStats,
}

fn drive(st: Stop) -> Drive {
    let n = net();
    let mut c = core(&n);
    c.take_over(c.clock(), &[veh(1, 20.0, st)]);
    let mut hb: Vec<Handback> = Vec::new();
    let mut d = Drive {
        places: Vec::new(),
        reached: None,
        stats: EmbStats::default(),
    };
    for f in 0..150 {
        c.begin_frame(&[], &[]);
        c.advance(SimDuration(FRAME_US));
        c.check_invariants().unwrap();
        hb.clear();
        c.handback(&mut hb);
        let h = hb
            .iter()
            .find(|h| h.trip == TripId(1))
            .expect("held until taken");
        d.places.push(h.place);
        if c.reports()
            .iter()
            .any(|r| r.trip == TripId(1) && r.kind == ReportKind::ReachedStop)
        {
            d.reached = Some(f);
            break;
        }
    }
    d.stats = c.emb_stats();
    d
}

fn on_segment_0(p: &Place, dir: Direction) -> bool {
    matches!(p, Place::Road { segment: 0, direction, .. } if *direction == dir)
}

/// 23.38 (a): the stop abreast on the other side of a marked segment is driven to directly
/// and the vehicle is delivered there, in its own direction, not round the block.
#[test]
fn a_stop_abreast_across_the_road_is_reached_directly() {
    let d = drive(across(150.0, true));
    let f = d
        .reached
        .unwrap_or_else(|| panic!("never reached its stop: {:?}", d.places));
    assert!(
        d.places.iter().all(|p| on_segment_0(p, Direction::AToB)),
        "it left segment 0 A to B before its stop: {:?}",
        d.places
    );
    // Reported within its reach of the point abreast (150 m in A to B).
    let Place::Road { offset_m, .. } = d.places[f] else {
        unreachable!()
    };
    assert!(
        (140.0 - 1.0..=150.5).contains(&offset_m),
        "reported at {offset_m} m, not at the point abreast"
    );
    assert!(d.stats.own_plans_across >= 1, "{:?}", d.stats);
    assert_eq!(d.stats.own_pass_back + d.stats.own_pass_back_start, 0);
}

/// The flag off: the stop is only in the direction the host named; the vehicle goes round
/// the block and arrives in direction B to A (the behaviour before 23.38, unchanged).
#[test]
fn the_flag_off_keeps_the_named_direction() {
    let d = drive(across(150.0, false));
    let f = d
        .reached
        .unwrap_or_else(|| panic!("never reached its stop: {:?}", d.places));
    assert!(
        on_segment_0(&d.places[f], Direction::BToA),
        "reported at {:?}",
        d.places[f]
    );
    assert!(d.places.iter().any(|p| !on_segment_0(p, Direction::AToB)));
    // 23.38 (c): it drove its stop's segment in the other direction and came back; it was
    // there when the stop was given (counted apart).
    assert_eq!(d.stats.own_pass_back_start, 1, "{:?}", d.stats);
    assert_eq!(d.stats.own_pass_back, 0);
    assert_eq!(d.stats.own_plans_across, 0);
}

/// 23.38 (f): asked for again, the trip's whole route comes in the next `route_changes`
/// (the same segments as last handed back), once; a trip the step does not plan for is not
/// taken; neither call allocates.
#[test]
fn a_route_asked_for_again_is_given_once() {
    let n = net();
    let mut c = core(&n);
    let st = across(150.0, false);
    let mut plain = veh(2, 20.0, st);
    plain.key.slot = 2;
    plain.place = Place::Road {
        segment: 2,
        direction: Direction::AToB,
        lane: 1,
        offset_m: 20.0,
    };
    plain.route.stop = None;
    c.take_over(c.clock(), &[veh(1, 20.0, st), plain]);
    let mut hb: Vec<Handback> = Vec::with_capacity(16);
    let mut rh: Vec<RouteHandback> = Vec::with_capacity(16);
    let mut last: Option<RouteHandback> = None;
    let mut asked = 0;
    for f in 0..6 {
        c.begin_frame(&[], &[]);
        c.advance(SimDuration(FRAME_US));
        hb.clear();
        c.handback(&mut hb);
        COUNTED.with(|x| x.set(0));
        COUNT_HERE.with(|x| x.set(f >= 1));
        if f == 3 {
            assert!(c.route_again(TripId(1)));
            assert!(!c.route_again(TripId(2)), "a trip with the host's routes");
            assert!(!c.route_again(TripId(9)), "a trip the step does not hold");
        }
        rh.clear();
        c.route_changes(&mut rh);
        COUNT_HERE.with(|x| x.set(false));
        assert_eq!(COUNTED.with(|x| x.get()), 0, "frame {f}: allocated");
        let mine: Vec<&RouteHandback> = rh.iter().filter(|r| r.trip == TripId(1)).collect();
        assert!(rh.iter().all(|r| r.trip == TripId(1)));
        if f == 3 {
            let r = mine.first().expect("not given again");
            let l = last.expect("never given");
            assert_eq!(r.segments(), l.segments());
            asked += 1;
        } else if f == 4 {
            // Given again once only (its place still on the same segment, nothing changed).
            assert!(mine.is_empty(), "given again twice: {mine:?}");
        }
        if let Some(r) = mine.first() {
            last = Some(**r);
        }
    }
    assert_eq!(asked, 1);
    assert_eq!(c.emb_stats().own_routes_again, 1);
}

/// 23.39 (c): a stop reachable from either direction is the same stop whichever point the
/// host names. The vehicle is held at the point abreast (A to B) of the stop the host named in
/// B to A; the host then names A to B with the offset abreast, by a frame's route and by
/// `set_route`: the arrival stays held, at rest and reported each frame; no new stop, no plan.
#[test]
fn a_held_arrival_survives_the_host_naming_the_other_direction() {
    let n = net();
    let mut c = core(&n);
    let st = across(150.0, true);
    c.take_over(c.clock(), &[veh(1, 20.0, st)]);
    let other = Stop {
        direction: Direction::AToB,
        offset_m: 150.0,
        ..st
    };
    let mut hb: Vec<Handback> = Vec::new();
    let mut rest: Option<Handback> = None;
    let mut given = None;
    for f in 0..80 {
        let mut routes = Vec::new();
        if given.is_none() && rest.is_some() {
            given = Some((f, c.emb_stats()));
            routes.push(RouteUpdate {
                trip: TripId(1),
                route: Route {
                    stop: Some(other),
                    ..Route::default()
                },
            });
        }
        c.begin_frame(&[], &routes);
        if given.is_some_and(|(g, _)| g + 2 == f) {
            c.set_route(
                TripId(1),
                &Route {
                    stop: Some(other),
                    ..Route::default()
                },
            );
        }
        c.advance(SimDuration(FRAME_US));
        c.check_invariants().unwrap();
        hb.clear();
        c.handback(&mut hb);
        let h = *hb.iter().find(|h| h.trip == TripId(1)).expect("held");
        let reported = c
            .reports()
            .iter()
            .any(|r| r.trip == TripId(1) && r.kind == ReportKind::ReachedStop);
        match rest {
            None => {
                if h.speed_m_s == 0.0 && reported {
                    assert!(on_segment_0(&h.place, Direction::AToB), "{h:?}");
                    rest = Some(h);
                }
            }
            Some(p) => {
                assert!(reported, "frame {f}: held and not reported");
                assert_eq!(p, h, "frame {f}: it stood and was moved");
                assert_eq!(c.emb_stats().at_stop_now, 1, "frame {f}");
            }
        }
        if given.is_some_and(|(g, _)| f >= g + 5) {
            break;
        }
    }
    let (_, before) = given.expect("never at rest at its stop");
    let s = c.emb_stats();
    assert_eq!(s.own_new_stops, before.own_new_stops, "taken as a new stop");
    assert_eq!(s.own_plans, before.own_plans, "planned again");
}
