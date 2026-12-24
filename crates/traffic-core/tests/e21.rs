//! E21 (CONTRACT 23.35): a speed above zero in a hand-back means the step moved the vehicle
//! in that frame. A vehicle whose place no tick of the frame changed is handed back at rest;
//! the step keeps its own speed and drives on from it at the next tick.
//!
//! On one straight segment of two lanes per direction, ticks of 1 s.
//! Would prove E21 wrong: a vehicle handed back with a speed above zero at a place no tick of
//! the frame gave it; a vehicle handed back at rest that then starts from rest instead of from
//! its own speed; a moving vehicle handed back at rest.
mod common;
#[path = "../../traffic-bench/examples/e1/host.rs"]
mod host;

use common::*;
use host::*;
use traffic_contract::embedded::{
    EmbeddedStep, Handback, HandbackRest, Route, VehicleImport, VehicleKey,
};
use traffic_contract::*;
use traffic_core::rules::{Rules, SignalKind};
use traffic_core::{Config, Core};

const TICK_US: u64 = 1_000_000;
const FRAME_US: u64 = 8 * TICK_US;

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
    c.build_embedded(net, &host.lane_lengths());
    c
}

fn veh(trip: u32, lane: u8, offset_m: f32, speed_m_s: f32) -> VehicleImport {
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
        route: Route::default(),
        entering: false,
    }
}

fn hand_back(c: &Core, t: u32) -> Handback {
    let mut hb = Vec::new();
    c.handback(&mut hb);
    hb.into_iter()
        .find(|h| h.trip == TripId(t))
        .expect("handed back")
}

fn offset(h: &Handback) -> f32 {
    match h.place {
        Place::Road { offset_m, .. } => offset_m,
        _ => f32::NAN,
    }
}

/// (a), given after the last tick: a vehicle the host puts after the frame's last tick is
/// handed back where it was given and at rest, though the step holds its speed; at the next
/// tick it drives on from that speed, not from rest. Counted at the next boundary.
#[test]
fn given_after_the_last_tick_is_handed_back_at_rest_and_drives_on_from_its_speed() {
    let n = net();
    let mut c = core(&n);
    c.take_over(c.clock(), &[veh(1, 1, 40.0, 10.0)]);
    c.begin_frame(&[], &[]);
    c.advance(SimDuration(FRAME_US));
    c.check_invariants().unwrap();
    let h1 = hand_back(&c, 1);
    assert!(h1.speed_m_s > 0.0, "moved and handed back at rest: {h1:?}");
    assert_eq!(c.why(TripId(1)).unwrap().rest, HandbackRest::Moved);

    // After the frame's last tick (12.12 allows it).
    c.put(&veh(2, 0, 30.0, 8.0)).unwrap();
    let h2 = hand_back(&c, 2);
    assert_eq!(
        h2.speed_m_s, 0.0,
        "given and not driven, handed back moving: {h2:?}"
    );
    assert!((offset(&h2) - 30.0).abs() < 1e-3, "{h2:?}");
    let w = c.why(TripId(2)).unwrap();
    assert_eq!(w.rest, HandbackRest::GivenAfterLastTick, "{w:?}");
    assert_eq!(w.speed_m_s, 0.0);
    assert_eq!(w.own_speed_m_s, 8.0, "the step lost the given speed");
    // The moving vehicle is untouched by it.
    assert_eq!(hand_back(&c, 1), h1);

    // One tick: from 8 m/s it covers about 8 m; from rest it would cover at most a few.
    c.begin_frame(&[], &[]);
    c.advance(SimDuration(TICK_US));
    c.check_invariants().unwrap();
    let h2b = hand_back(&c, 2);
    assert!(
        offset(&h2b) - offset(&h2) > 5.0,
        "drove on from rest, not from its own speed: {h2:?} then {h2b:?}"
    );
    assert!(h2b.speed_m_s > 0.0, "{h2b:?}");
    assert_eq!(c.why(TripId(2)).unwrap().rest, HandbackRest::Moved);
    let s = c.emb_stats();
    assert_eq!(s.handback_rest_given, 1, "{s:?}");
    assert_eq!(s.handback_rest_unmoved, 0, "{s:?}");
}

/// (a), no tick moved it: a frame that runs no tick hands every vehicle back at rest, where
/// the last frame left it; the step keeps its speed and the next tick goes on from it.
#[test]
fn a_frame_without_a_tick_hands_back_at_rest_and_the_next_tick_goes_on() {
    let n = net();
    let mut c = core(&n);
    c.take_over(c.clock(), &[veh(1, 1, 40.0, 10.0)]);
    c.begin_frame(&[], &[]);
    c.advance(SimDuration(FRAME_US));
    let h1 = hand_back(&c, 1);
    assert!(h1.speed_m_s > 0.0, "{h1:?}");

    c.begin_frame(&[], &[]);
    let h = hand_back(&c, 1);
    assert_eq!(
        h.speed_m_s, 0.0,
        "no tick moved it, handed back moving: {h:?}"
    );
    assert_eq!(h.place, h1.place);
    let w = c.why(TripId(1)).unwrap();
    assert_eq!(w.rest, HandbackRest::NotMoved, "{w:?}");
    assert_eq!(w.own_speed_m_s, h1.speed_m_s, "the step lost its own speed");

    c.advance(SimDuration(TICK_US));
    c.check_invariants().unwrap();
    let h3 = hand_back(&c, 1);
    assert!(
        offset(&h3) - offset(&h1) > 0.5 * h1.speed_m_s,
        "started from rest: {h1:?} then {h3:?}"
    );
    assert!(h3.speed_m_s > 0.0);
}

/// A day on the grid: a speed above zero in a hand-back always comes with a place a tick of
/// that frame gave, i.e. never the bit-same place as the frame before when the host did not
/// give it again; and no vehicle the step holds keeps a speed whose tick's move cannot change
/// its place (b).
#[test]
fn a_moving_hand_back_always_moved() {
    let n = net();
    let mut c = core(&n);
    // Two lanes of vehicles behind each other, so that queues form at the far end.
    let mut given = Vec::new();
    for k in 0..12u32 {
        given.push(veh(1 + k, (k % 2) as u8, 10.0 + 12.0 * (k / 2) as f32, 6.0));
    }
    c.take_over(c.clock(), &given);
    let mut prev: Vec<Handback> = Vec::new();
    let mut hb = Vec::new();
    let mut moving = 0;
    for f in 0..60 {
        c.begin_frame(&[], &[]);
        c.advance(SimDuration(FRAME_US));
        c.check_invariants().unwrap();
        hb.clear();
        c.handback(&mut hb);
        for h in &hb {
            if h.speed_m_s > 0.0 {
                moving += 1;
                if let Some(p) = prev.iter().find(|p| p.trip == h.trip) {
                    assert!(
                        p.place != h.place,
                        "frame {f}: handed back moving at the place of the frame before: \
                         {p:?} then {h:?}"
                    );
                }
            }
            let w = c.why(h.trip).unwrap();
            if let Place::Road { offset_m, .. } = h.place {
                assert!(
                    w.own_speed_m_s == 0.0 || offset_m + w.own_speed_m_s != offset_m,
                    "frame {f}: a speed too small to move it kept: {w:?}"
                );
            }
        }
        std::mem::swap(&mut prev, &mut hb);
    }
    assert!(moving > 0, "nothing moved: the test tests nothing");
    assert_eq!(c.emb_stats().handback_rest_given, 0);
}
