//! CONTRACT 23.43 (b) to (d) on the grid city under the bench's mock host: a panic inside
//! the step fails it closed, whichever thread's part had it, and `stop_workers` keeps the
//! bits.
//!
//! Would prove it wrong: the frame never returns; `failure()` is `None` after the panic, names
//! another entry point, or says the wrong thread's part; after it a tick is served, a `put`
//! or `relocate` is taken, or a hand-back or report row is given; the failure outlives
//! `build_embedded`; the hand-backs of a 4-thread core whose workers were stopped twice
//! mid-run differ from those of a 1-thread core.
mod common;
#[path = "../../traffic-bench/examples/e1/host.rs"]
mod host;

use std::sync::atomic::{AtomicU8, Ordering};
use std::sync::Arc;

use common::*;
use host::*;
use traffic_contract::embedded::{
    EmbeddedStep, FailedCall, Handback, PlaceError, StepFailure, FAILURE_MESSAGE_BYTES,
};
use traffic_contract::*;
use traffic_core::rules::following::Idm;
use traffic_core::rules::{FollowInput, FollowingLaw, Rules, SignalKind};
use traffic_core::{Config, Core};

const FRAME_S: f64 = 8.0;
const TICK_US: u64 = 1_000_000;

/// Off; panic on a worker's thread only; panic on any other thread only.
const OFF: u8 = 0;
const ON_WORKER: u8 = 1;
const ON_CALLER: u8 = 2;

/// The standard law, with a trap.
#[derive(Debug)]
struct Trap {
    law: Idm,
    armed: Arc<AtomicU8>,
}

impl Trap {
    fn check(&self) {
        let armed = self.armed.load(Ordering::Relaxed);
        if armed == OFF {
            return;
        }
        let on_worker = std::thread::current()
            .name()
            .is_some_and(|n| n.starts_with("traffic-worker-"));
        if (armed == ON_WORKER) == on_worker {
            // Longer than the record's buffer, with a character across its end.
            let pad = "x".repeat(FAILURE_MESSAGE_BYTES - 1);
            panic!(
                "trap: {} part {pad}é",
                if on_worker {
                    "a worker's"
                } else {
                    "the caller's"
                }
            );
        }
    }
}

impl FollowingLaw for Trap {
    fn next_speed(&self, input: &FollowInput) -> f32 {
        self.check();
        self.law.next_speed(input)
    }
    fn obstacle_speed(&self, input: &FollowInput) -> f32 {
        self.check();
        self.law.obstacle_speed(input)
    }
}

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

fn core(net: &Network, host: &EmbHost, threads: usize, armed: &Arc<AtomicU8>) -> Core {
    let cfg = Config {
        tick_s: 1.0,
        threads,
        max_vehicles: 4096,
        ..Config::default()
    };
    let mut rules = Rules::lane3(SignalKind::Pressure);
    rules.following = Box::new(Trap {
        law: Idm::default(),
        armed: armed.clone(),
    });
    let mut c = Core::new(cfg, rules);
    // Small chunks: every pass spreads over the workers.
    c.p.chunk = 4;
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

/// Runs the armed core until it fails (at most 20 frames); checks the record and every call
/// after it; then rebuilds and checks that the step runs again.
fn fails_closed(threads: usize, armed_as: u8) -> StepFailure {
    let (net, day) = city();
    let armed = Arc::new(AtomicU8::new(OFF));
    let mut d = Drive1::new(&net, day);
    let mut c = core(&net, &d.host, threads, &armed);
    for _ in 0..30 {
        d.frame(&mut c);
    }
    assert!(c.failure().is_none());
    let alive = d.hb_prev.len();
    assert!(alive > 50, "{alive} vehicles");
    let last_good = d.hb_prev.clone();
    let clock_good = c.clock();
    let ticks_before = c.ticks;
    armed.store(armed_as, Ordering::Relaxed);
    let mut frames = 0;
    while c.failure().is_none() {
        assert!(frames < 20, "no failure in 20 frames");
        d.frame(&mut c);
        frames += 1;
    }
    armed.store(OFF, Ordering::Relaxed);
    let f = c.failure().unwrap();
    assert_eq!(f.call, FailedCall::Advance);
    assert_eq!(f.in_worker, armed_as == ON_WORKER, "{f:?}");
    let want = if armed_as == ON_WORKER {
        "trap: a worker's part x"
    } else {
        "trap: the caller's part x"
    };
    assert!(f.message().starts_with(want), "{:?}", f.message());
    // Cut at the character boundary: 'é' is two bytes past byte 95.
    assert!(
        f.message().len() <= FAILURE_MESSAGE_BYTES
            && f.message().is_char_boundary(f.message().len())
    );
    assert!(
        f.tick >= ticks_before && f.tick < ticks_before + 20 * 8,
        "{}",
        f.tick
    );
    // The frame that failed gave nothing.
    assert!(d.hb_prev.is_empty(), "{} hand-back rows", d.hb_prev.len());
    assert!(d.out.reports.is_empty() && d.out.demands.is_empty());

    // A second call after the failure.
    let now = c.clock().now;
    let a = c.advance(SimDuration(8 * TICK_US));
    assert_eq!((a.ticks, a.time, a.now), (0, SimDuration(0), now));
    let v = last_good[0];
    let import = d.host.import_of(&v);
    assert_eq!(c.put(&import), Err(PlaceError::Failed));
    assert_eq!(c.relocate(&import), Err(PlaceError::Failed));
    let mut hb = vec![v];
    c.handback(&mut hb);
    assert_eq!(hb.len(), 1, "the hand-back gave rows");
    c.tick_decide();
    c.tick_move();
    assert_eq!(c.tick_commit(), c.ticks);
    assert!(c.reports().is_empty() && c.demands().is_empty());
    assert_eq!(c.failure(), Some(f), "the first failure is kept");
    // A whole frame: nothing.
    d.frame(&mut c);
    assert!(d.hb_prev.is_empty() && d.out.reports.is_empty());
    assert_eq!(c.failure(), Some(f));

    // `build_embedded` builds it again; the host gives back its vehicles of the last frame
    // that ran, at that frame's clock (the failed frames' time did not happen).
    c.build_embedded(&net, &d.host.lane_lengths());
    assert!(c.failure().is_none());
    let imports: Vec<_> = last_good.iter().map(|h| d.host.import_of(h)).collect();
    c.take_over(clock_good, &imports);
    assert!(c.failure().is_none());
    d.hb_prev = last_good;
    let mut served = 0;
    for _ in 0..10 {
        d.frame(&mut c);
        served += d.out.advanced.iter().map(|a| a.ticks).sum::<u32>();
    }
    assert_eq!(served, 80);
    assert!(c.failure().is_none());
    assert!(
        !d.hb_prev.is_empty(),
        "nothing on the road after the rebuild"
    );
    f
}

#[test]
fn a_panic_in_a_workers_part_fails_the_step_closed() {
    let f = fails_closed(4, ON_WORKER);
    eprintln!(
        "FAIL_CLOSED worker: {:?} tick {} {:?}",
        f.call,
        f.tick,
        f.message()
    );
}

#[test]
fn a_panic_in_the_callers_part_fails_the_step_closed() {
    let f = fails_closed(4, ON_CALLER);
    eprintln!(
        "FAIL_CLOSED caller: {:?} tick {} {:?}",
        f.call,
        f.tick,
        f.message()
    );
}

/// A step without workers fails closed the same way; its failure is always the caller's.
#[test]
fn a_panic_in_a_one_thread_step_fails_the_step_closed() {
    let f = fails_closed(1, ON_CALLER);
    eprintln!(
        "FAIL_CLOSED one thread: {:?} tick {} {:?}",
        f.call,
        f.tick,
        f.message()
    );
}

/// 23.43 (d): workers stopped twice mid-run, then the step on the calling thread alone: the
/// same hand-backs, frame by frame, as a 1-thread step's.
#[test]
fn stop_workers_twice_keeps_the_bits() {
    let (net, day) = city();
    let (_, day4) = city();
    let off = Arc::new(AtomicU8::new(OFF));
    let mut d1 = Drive1::new(&net, day);
    let mut d4 = Drive1::new(&net, day4);
    let mut c1 = core(&net, &d1.host, 1, &off);
    let mut c4 = core(&net, &d4.host, 4, &off);
    for f in 0..60 {
        if f == 30 {
            c4.stop_workers();
            c4.stop_workers();
        }
        d1.frame(&mut c1);
        d4.frame(&mut c4);
        assert!(d1.hb_prev == d4.hb_prev, "frame {f}: the hand-backs differ");
        assert!(
            d1.out.reports == d4.out.reports,
            "frame {f}: the reports differ"
        );
    }
    assert!(d1.hb_prev.len() > 50);
    assert!(c4.failure().is_none());
}
