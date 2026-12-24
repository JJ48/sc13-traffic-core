//! The frame driver: feeds a step simulated deltas per frame, plays the host's script, makes
//! the road edit, and lets observers look at what the step leaves after every frame.

use crate::digest::Digester;
use crate::frames::{FrameClock, Schedule};
use crate::hash::{
    compare_common, compare_vehicles, differing_parts, CommonDiff, TickTrace, VehicleDiff,
    VehicleDigests,
};
use crate::host::{AllocGate, HostChecks, MockHost};
use crate::stats::FrameTimer;
use crate::trips::Script;
use traffic_contract as tc;

/// What a run is played on.
pub struct Scenario {
    pub network: tc::Network,
    /// A road edit: at this simulated time (a frame is cut to end there), rebuild with this
    /// network.
    pub edit: Option<(f64, tc::Network)>,
    pub script: Script,
    pub end_s: f64,
    /// Probability that the host refuses a hand-over.
    pub refuse_p: f64,
    pub host_seed: u64,
}

#[derive(Clone, Debug)]
pub struct RunOpts {
    pub schedule: Schedule,
    pub clock_seed: u64,
    /// Allocation counting and timing start after this many simulated seconds.
    pub warmup_s: f64,
    /// Count allocations inside the step's calls after warm-up (needs the counting allocator
    /// installed as the global allocator of the binary).
    pub gate_allocs: bool,
    pub log_capacity: usize,
}

impl RunOpts {
    pub fn new(schedule: Schedule) -> Self {
        RunOpts {
            schedule,
            clock_seed: 1,
            warmup_s: 0.0,
            gate_allocs: false,
            log_capacity: 1 << 20,
        }
    }
}

/// One frame as observers see it.
pub struct Frame<'a> {
    pub index: u64,
    pub delta_s: f64,
    pub now: tc::SimTime,
    pub network: &'a tc::Network,
    pub script: &'a Script,
    /// Wall time of the step call, µs.
    pub step_us: f64,
    pub after_warmup: bool,
}

pub trait Observer {
    fn frame(&mut self, f: &Frame, out: &tc::StepOutput);
    /// The network changed (first build and the road edit).
    fn rebuilt(&mut self, _network: &tc::Network) {}
    /// True if it wants [`Observer::tick`]: the run then calls `step_observed`.
    fn wants_ticks(&self) -> bool {
        false
    }
    /// The state at a tick boundary inside a call (`CONTRACT.md` 3.6). Allocation counting
    /// is paused while observers run.
    fn tick(&mut self, _t: &TickCtx, _out: &tc::StepOutput) {}
}

/// What a tick observer knows besides the step's output.
pub struct TickCtx<'a> {
    /// The frame (call) the tick belongs to.
    pub frame: u64,
    pub network: &'a tc::Network,
    pub script: &'a Script,
    /// The step's tick, simulated seconds.
    pub tick_s: f64,
    /// The first tick of its call.
    pub first_in_frame: bool,
    /// The first tick after a rebuild (the road edit).
    pub after_edit: bool,
    /// Trips the host removed before this call (they take effect at its first tick).
    pub removed: &'a [tc::TripId],
}

/// Passes every tick boundary of a call to the observers that want it.
struct Fan<'a, 'o> {
    observers: &'a mut [&'o mut dyn Observer],
    ctx: TickCtx<'a>,
}

impl tc::TickObserver for Fan<'_, '_> {
    fn tick(&mut self, out: &tc::StepOutput<'_>) {
        let armed = crate::alloc::is_armed();
        if armed {
            crate::alloc::pause();
        }
        for o in self.observers.iter_mut() {
            if o.wants_ticks() {
                o.tick(&self.ctx, out);
            }
        }
        if armed {
            crate::alloc::resume();
        }
        self.ctx.first_in_frame = false;
        self.ctx.after_edit = false;
    }
}

pub struct RunResult {
    pub frames: u64,
    pub sim_s: f64,
    pub timer: FrameTimer,
    pub gate: AllocGate,
    pub checks: HostChecks,
    pub host_errors: u64,
    pub removed_by_host: u64,
    pub add_rejected: u64,
    pub asked: u64,
    pub refused: u64,
    pub calls: u64,
    pub call_log_digest: u64,
    pub stats: tc::StepStats,
}

/// Play `sc` into `step` with the frames of `opts`.
pub fn run(
    step: &mut dyn tc::TrafficStep,
    sc: &Scenario,
    opts: &RunOpts,
    observers: &mut [&mut dyn Observer],
) -> RunResult {
    let mut host = MockHost::new(
        &sc.script,
        &sc.network,
        sc.refuse_p,
        sc.host_seed,
        opts.log_capacity,
    );
    let mut clock = FrameClock::new(opts.schedule, opts.clock_seed);
    let est_frames = (sc.end_s / 1.0).ceil() as usize + 16;
    let mut timer = FrameTimer::with_capacity(est_frames.max(1024));
    let mut network = &sc.network;
    host.start(step, network);
    for o in observers.iter_mut() {
        o.rebuilt(network);
    }
    let mut edit_pending = sc.edit.as_ref();
    let mut frame = 0u64;
    let by_tick = observers.iter().any(|o| o.wants_ticks());
    let tick_s = step.config().tick_s;
    let mut removed: Vec<tc::TripId> = Vec::with_capacity(1024);
    let mut after_edit = false;
    loop {
        let barrier = edit_pending.map_or(sc.end_s, |(t, _)| t.min(sc.end_s));
        let now_s = clock.elapsed_s();
        let Some(delta_s) = clock.next_delta_until(barrier) else {
            if let Some((t, net)) = edit_pending.take() {
                if (now_s - t).abs() < 1e-9 && now_s < sc.end_s {
                    host.edit(step, tc::SimTime((t * 1e6).round() as u64), net);
                    network = net;
                    after_edit = true;
                    for o in observers.iter_mut() {
                        o.rebuilt(network);
                    }
                    continue;
                }
            }
            break;
        };
        let delta = tc::SimDuration::from_secs_f64(delta_s);
        let after_warmup = now_s >= opts.warmup_s;
        host.gate.on = opts.gate_allocs && after_warmup;
        let until = tc::SimTime(((now_s + delta_s) * 1e6).round() as u64);
        host.deliver(step, &sc.script, until);
        let t0 = std::time::Instant::now();
        if after_warmup {
            timer.begin_frame();
        }
        if by_tick {
            removed.clear();
            removed.extend_from_slice(&host.removed_now);
            let mut fan = Fan {
                observers: &mut *observers,
                ctx: TickCtx {
                    frame,
                    network,
                    script: &sc.script,
                    tick_s,
                    first_in_frame: true,
                    after_edit,
                    removed: &removed,
                },
            };
            host.step_observed(step, delta, &mut fan);
        } else {
            host.step(step, delta);
        }
        after_edit = false;
        if after_warmup {
            timer.end_frame();
        }
        let step_us = t0.elapsed().as_secs_f64() * 1e6;
        host.after_step(step);
        let out = step.output();
        let f = Frame {
            index: frame,
            delta_s,
            now: out.now,
            network,
            script: &sc.script,
            step_us,
            after_warmup,
        };
        for o in observers.iter_mut() {
            o.frame(&f, &out);
        }
        frame += 1;
    }
    host.gate.on = false;
    let stats = step.output().stats;
    RunResult {
        frames: frame,
        sim_s: clock.elapsed_s(),
        timer,
        gate: host.gate,
        checks: host.checks,
        host_errors: host.errors,
        removed_by_host: host.removed,
        add_rejected: host.add_rejected,
        asked: host.answers.asked,
        refused: host.answers.refused,
        calls: host.answers.log.count,
        call_log_digest: host.log_digest(),
        stats,
    }
}

/// Records the digest at every tick boundary a run shows (the first frame that ends at or
/// after each tick), and optionally the per-vehicle digests at one tick.
pub struct TraceRecorder {
    pub trace: TickTrace,
    digester: Digester,
    last_tick: Option<u64>,
    pub capture_tick: Option<u64>,
    pub captured: Option<VehicleDigests>,
    /// With `capture_tick`: every event up to that tick, in order.
    pub events: Vec<tc::TimedEvent>,
}

impl TraceRecorder {
    pub fn new(vehicles: usize, ticks: usize) -> Self {
        TraceRecorder {
            trace: TickTrace::with_capacity(ticks),
            digester: Digester::with_capacity(vehicles),
            last_tick: None,
            capture_tick: None,
            captured: None,
            events: Vec::new(),
        }
    }
}

impl Observer for TraceRecorder {
    fn frame(&mut self, _f: &Frame, out: &tc::StepOutput) {
        self.digester.absorb_events(out);
        let tick = out.stats.ticks;
        if self.capture_tick.is_some_and(|t| tick <= t) {
            self.events.extend_from_slice(out.events);
        }
        if self.last_tick == Some(tick) {
            return;
        }
        self.last_tick = Some(tick);
        let parts = self.digester.digest(out);
        self.trace.push_parts(tick, parts);
        if self.capture_tick == Some(tick) {
            self.captured = Some(self.digester.vehicles(out));
        }
    }
}

/// The comparison of two runs of the same scenario.
#[derive(Debug)]
pub struct Comparison {
    pub diff: CommonDiff,
    /// The parts that differ at the first differing tick.
    pub parts: Vec<&'static str>,
    /// The first vehicle (by trip id) that differs at that tick.
    pub vehicle: Option<VehicleDiff>,
    /// The first event (index in the run's event sequence) that differs, with both runs'
    /// event there.
    pub event: Option<(usize, Option<tc::TimedEvent>, Option<tc::TimedEvent>)>,
    pub ticks: (usize, usize),
    pub frames: (u64, u64),
}

impl Comparison {
    pub fn is_same(&self) -> bool {
        self.diff.is_same()
    }

    pub fn describe(&self) -> String {
        match self.diff.first_diff {
            None if self.diff.is_same() => {
                format!("identical at all {} common ticks", self.diff.common)
            }
            None => format!(
                "no common difference, but the runs end at ticks {:?}",
                self.diff.last
            ),
            Some(t) => format!(
                "first difference at tick {t} in {:?}; first event: {}; first vehicle: {}",
                self.parts,
                match self.event {
                    Some((i, a, b)) => format!("#{i} {a:?} vs {b:?}"),
                    None => "none".to_string(),
                },
                match self.vehicle {
                    Some(VehicleDiff::Differs { vehicle }) => format!("trip {vehicle}"),
                    Some(VehicleDiff::OnlyIn { vehicle, run }) =>
                        format!("trip {vehicle} (only in run {run})"),
                    Some(VehicleDiff::Same) => "none (vehicles agree)".to_string(),
                    None => "not captured".to_string(),
                }
            ),
        }
    }
}

/// Run `sc` twice, with steps from `make_a` / `make_b` and frames from `opts_a` / `opts_b`;
/// compare the digests at every tick both runs show. On a difference, run both again and
/// name the first vehicle that differs at the first tick that differs.
pub fn compare_runs(
    sc: &Scenario,
    make_a: &mut dyn FnMut() -> Box<dyn tc::TrafficStep>,
    opts_a: &RunOpts,
    make_b: &mut dyn FnMut() -> Box<dyn tc::TrafficStep>,
    opts_b: &RunOpts,
) -> Comparison {
    let cap = sc.script.trips.len() + 16;
    let ticks = (sc.end_s as usize + 16) * 4;
    let run_one = |make: &mut dyn FnMut() -> Box<dyn tc::TrafficStep>,
                   opts: &RunOpts,
                   capture: Option<u64>| {
        let mut rec = TraceRecorder::new(cap, ticks);
        rec.capture_tick = capture;
        let mut step = make();
        let r = run(step.as_mut(), sc, opts, &mut [&mut rec]);
        (rec, r.frames)
    };
    let (ra, fa) = run_one(make_a, opts_a, None);
    let (rb, fb) = run_one(make_b, opts_b, None);
    let diff = compare_common(&ra.trace, &rb.trace);
    let mut c = Comparison {
        diff,
        parts: Vec::new(),
        vehicle: None,
        event: None,
        ticks: (ra.trace.len(), rb.trace.len()),
        frames: (fa, fb),
    };
    if let Some(t) = diff.first_diff {
        c.parts = differing_parts(&ra.trace, &rb.trace, t);
        let (ca, _) = run_one(make_a, opts_a, Some(t));
        let (cb, _) = run_one(make_b, opts_b, Some(t));
        if let (Some(va), Some(vb)) = (&ca.captured, &cb.captured) {
            c.vehicle = Some(compare_vehicles(va, vb));
        }
        let n = ca.events.len().max(cb.events.len());
        c.event = (0..n)
            .find(|&i| ca.events.get(i) != cb.events.get(i))
            .map(|i| (i, ca.events.get(i).copied(), cb.events.get(i).copied()));
    }
    c
}
