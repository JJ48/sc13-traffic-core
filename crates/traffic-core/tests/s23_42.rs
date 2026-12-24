//! CONTRACT 23.42 (b) and (d) on the grid city under the bench's mock host.
//!
//! Would prove it wrong:
//! - (b) an output row (hand-back, speed, report) whose key is not the one the host gave
//!   that trip at its placement, or whose stamp is 0; or no slot reused in the run (the test
//!   would not test the reuse).
//! - (d) a capped call whose excess is carried, then an uncapped one, that does not give the
//!   bits of one uncapped call; with no carry, a capped call then an uncapped one that does
//!   not give the bits of the uncapped calls without the dropped ticks; `carried_ticks` or
//!   `dropped` not exact; a carry above its bound.
mod common;
#[path = "../../traffic-bench/examples/e1/host.rs"]
mod host;

use std::collections::{HashMap, HashSet};

use common::*;
use host::*;
use traffic_contract::embedded::{
    Advanced, EmbeddedStep, Handback, Report, VehicleKey, VehicleSpeed,
};
use traffic_contract::*;
use traffic_core::rules::{Rules, SignalKind};
use traffic_core::{Config, Core};

const FRAME_S: f64 = 8.0;
const TICK_US: u64 = 1_000_000;

fn city() -> (Network, HostDay) {
    let mut g = grid(5, 4, 150.0, 2, &[(1, 1), (3, 2)], false);
    add_lots(&mut g.net, 2);
    let groups = g.net.seat_groups.len() as u32;
    let trips: Vec<TripSpec> = (0..1200u32)
        .map(|k| {
            trip(
                k,
                (k * 7919) % groups,
                &[(k * 104_729 + 13) % groups, (k * 31) % groups],
                5.0,
            )
        })
        .collect();
    let created_s = (0..trips.len()).map(|k| k as f64 * 2.0).collect();
    let seat_events = (0..40u32)
        .map(|k| (k as f64 * 60.0, (k * 7) % groups, k % 4))
        .collect();
    let day = HostDay {
        trips,
        created_s,
        initial_free: vec![3; groups as usize],
        seat_events,
    };
    (g.net, day)
}

fn core(net: &Network, host: &EmbHost, threads: usize) -> Core {
    let cfg = Config {
        tick_s: 1.0,
        threads,
        max_vehicles: 4096,
        ..Config::default()
    };
    let mut c = Core::new(cfg, Rules::lane3(SignalKind::Pressure));
    c.build_embedded(net, &host.lane_lengths());
    c
}

/// The mock host and its frame's buffers.
struct Drive1 {
    host: EmbHost,
    fin: FrameIn,
    out: FrameOut,
    hb_prev: Vec<Handback>,
    frame: u64,
}

impl Drive1 {
    fn new(net: &Network, day: HostDay) -> Self {
        Self {
            host: EmbHost::new(net, day),
            fin: FrameIn::default(),
            out: FrameOut::default(),
            hb_prev: Vec::new(),
            frame: 0,
        }
    }
    fn frame(&mut self, c: &mut Core) {
        let t = self.frame as f64 * FRAME_S;
        self.host
            .frame_input(t, FRAME_S, &self.hb_prev, &mut self.fin);
        run_frame(
            c,
            &self.fin,
            Drive::Ticks,
            TICK_US,
            &mut self.host,
            &mut self.out,
            &mut |_| {},
        );
        self.host.on_reports(&self.out.reports);
        std::mem::swap(&mut self.hb_prev, &mut self.out.hb);
        self.frame += 1;
    }
}

/// 23.42 (b): every output row carries the key its trip was given at its placement; no
/// stamp is 0; a slot the host gives to another vehicle comes back with the new stamp.
#[test]
fn every_output_carries_the_key_given_at_placement() {
    let (net, day) = city();
    let mut d = Drive1::new(&net, day);
    let mut c = core(&net, &d.host, 2);
    let mut given: HashMap<TripId, VehicleKey> = HashMap::new();
    let mut stamps_of_slot: HashMap<u32, HashSet<u32>> = HashMap::new();
    let mut speeds: Vec<VehicleSpeed> = Vec::new();
    let (mut rows, mut reports) = (0u64, 0u64);
    for f in 0..300 {
        d.frame(&mut c);
        for (_, imports) in &d.out.put_log {
            for v in imports {
                assert_ne!(v.key.stamp, 0, "the host gave stamp 0");
                given.insert(v.trip, v.key);
            }
        }
        let check = |what: &str, trip: TripId, key: VehicleKey| {
            assert_ne!(key.stamp, 0, "frame {f}: {what} of {trip:?} with stamp 0");
            assert_eq!(
                Some(&key),
                given.get(&trip),
                "frame {f}: {what} of {trip:?}: not the key given"
            );
        };
        let mut slots = HashSet::new();
        for h in &d.hb_prev {
            check("hand-back", h.trip, h.key);
            assert!(
                slots.insert(h.key.slot),
                "frame {f}: slot {} twice",
                h.key.slot
            );
            stamps_of_slot
                .entry(h.key.slot)
                .or_default()
                .insert(h.key.stamp);
            rows += 1;
        }
        for r in &d.out.reports {
            check("report", r.trip, r.key);
            reports += 1;
        }
        speeds.clear();
        c.speeds(&mut speeds);
        for s in &speeds {
            check("speed", s.trip, s.key);
        }
    }
    let reused = stamps_of_slot.values().filter(|s| s.len() > 1).count();
    eprintln!(
        "S23_42 keys: {rows} hand-back rows, {reports} reports, {} slots, {reused} reused",
        stamps_of_slot.len()
    );
    assert!(
        reports > 100 && rows > 10_000,
        "{reports} reports, {rows} rows"
    );
    assert!(reused > 10, "{reused} slots reused");
}

/// Two cores in the same state: the city after `frames` frames, each under its own host.
fn two_cores(frames: u64) -> (Core, Core) {
    let (net, day_a) = city();
    let (_, day_b) = city();
    let mut a = Drive1::new(&net, day_a);
    let mut b = Drive1::new(&net, day_b);
    let mut ca = core(&net, &a.host, 2);
    let mut cb = core(&net, &b.host, 2);
    for _ in 0..frames {
        a.frame(&mut ca);
        b.frame(&mut cb);
    }
    assert!(a.hb_prev.len() > 50, "{} vehicles", a.hb_prev.len());
    (ca, cb)
}

fn state(
    c: &Core,
) -> (
    Vec<Handback>,
    Vec<Report>,
    traffic_contract::embedded::Clock,
) {
    let mut hb = Vec::new();
    c.handback(&mut hb);
    (hb, c.reports().to_vec(), c.clock())
}

fn s(us: u64) -> SimDuration {
    SimDuration(us)
}

fn adv(ticks: u32, carried: u32, dropped_us: u64) -> (u32, u32, SimDuration) {
    (ticks, carried, SimDuration(dropped_us))
}

fn got(a: Advanced) -> (u32, u32, SimDuration) {
    (a.ticks, a.carried_ticks, a.dropped)
}

/// 23.42 (d): the excess carried, then served, gives the bits of one uncapped call.
#[test]
fn a_capped_call_carried_then_served_equals_one_uncapped_call() {
    let (mut x, mut y) = two_cores(40);
    // 16.4 s: 16 whole ticks and 0.4 s.
    let dx = x.advance(s(16_400_000));
    assert_eq!(got(dx), adv(16, 0, 0));
    assert_eq!(
        got(y.advance_at_most(s(16_400_000), 3, u32::MAX)),
        adv(3, 13, 0)
    );
    // Within its bound: 13 carried, bound 20; two more calls under the cap.
    assert_eq!(got(y.advance_at_most(s(0), 4, 20)), adv(4, 9, 0));
    assert_eq!(got(y.advance_at_most(s(0), 4, 9)), adv(4, 5, 0));
    let last = y.advance(s(0));
    assert_eq!(got(last), adv(5, 0, 0));
    assert_eq!(last.now, dx.now);
    assert!(
        state(&x) == state(&y),
        "the bits differ after the carried ticks were served"
    );
    assert_eq!(x.clock().carry, SimDuration(400_000));
}

/// 23.42 (d): with no carry, the excess is dropped; the rest under one tick is carried; the
/// bits are those of uncapped calls without the dropped ticks.
#[test]
fn a_capped_call_without_carry_drops_the_excess() {
    let (mut x, mut y) = two_cores(40);
    assert_eq!(
        got(y.advance_at_most(s(16_400_000), 3, 0)),
        adv(3, 0, 13_000_000)
    );
    assert_eq!(got(y.advance(s(8_000_000))), adv(8, 0, 0));
    assert_eq!(got(x.advance(s(3_400_000))), adv(3, 0, 0));
    assert_eq!(got(x.advance(s(8_000_000))), adv(8, 0, 0));
    assert!(
        state(&x) == state(&y),
        "the bits differ without the dropped ticks"
    );
    assert_eq!(y.clock(), x.clock());
}

/// 23.42 (d): the bound is on all the whole ticks carried, earlier ones included; what is
/// dropped is never served.
#[test]
fn the_carry_bound_holds_across_calls() {
    let (mut x, mut y) = two_cores(40);
    assert_eq!(
        got(y.advance_at_most(s(8_000_000), 2, u32::MAX)),
        adv(2, 6, 0)
    );
    assert_eq!(
        got(y.advance_at_most(s(8_000_000), 2, 10)),
        adv(2, 10, 2_000_000)
    );
    assert_eq!(got(y.advance_at_most(s(0), 0, 4)), adv(0, 4, 6_000_000));
    assert_eq!(got(y.advance(s(0))), adv(4, 0, 0));
    assert_eq!(got(y.advance(s(0))), adv(0, 0, 0));
    // Served: 2 + 2 + 4 = 8 ticks.
    assert_eq!(got(x.advance(s(2_000_000))), adv(2, 0, 0));
    assert_eq!(got(x.advance(s(2_000_000))), adv(2, 0, 0));
    assert_eq!(got(x.advance(s(4_000_000))), adv(4, 0, 0));
    assert!(state(&x) == state(&y), "the bits differ");
}
