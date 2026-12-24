//! E10 step 1 (diagnostics, off by default; measure only): the class of each vehicle-tick, how
//! long a vehicle stays in its class, and what one vehicle-tick of each
//! class costs. A vehicle's class depends on its state only. Nothing here changes the state:
//! the following writes the class to a tap, the step times its own calls, and the counting
//! runs after the decide and after the motion.

use std::fmt::Write as _;
use std::time::Instant;

/// The classes.
pub const STANDING: u8 = 0;
pub const FREE_AT: u8 = 1;
pub const FREE_GAIN: u8 = 2;
pub const OTHER: u8 = 3;
/// A tap code, not a class: class a, skipped by the step's own sleep (standing behind a
/// leader, nothing it reads changed: `DriveKey`).
pub const SLEPT: u8 = 4;

/// E10 (the "why" counters): the tap's class is in its low 8 bits, the reason in the next 8.
/// Why a vehicle of class a that is not asleep stands (the first that holds it, in this order).
pub mod why_a {
    /// Behind a leader on its lane (the sleep's key changed: its first standing tick, or the
    /// leader moved and it still cannot).
    pub const BEHIND: u8 = 1;
    /// Head of its lane, held by a vehicle beyond (in the box, on the lane beyond, the last
    /// one out, one on a sibling movement's shared start).
    pub const HEAD_LEADER: u8 = 2;
    /// Head of its lane at its line, the light red or yellow (set in the count, from the light).
    pub const LINE_RED: u8 = 3;
    /// At its line, the light green (no grant, or no request: room, conflict, chain).
    pub const LINE_GREEN: u8 = 4;
    /// At its line, no signal (priority, all-way stop).
    pub const LINE_UNSIGNALLED: u8 = 5;
    /// At its route's end (no next node).
    pub const ROUTE_END: u8 = 6;
    /// A lot or kerb stop, or the yield to a vehicle joining from a lot.
    pub const STOP: u8 = 7;
    /// On a lot curve.
    pub const LOT: u8 = 8;
    /// Moved by the host.
    pub const HOST: u8 = 9;
    pub const OTHER: u8 = 10;
    pub const NAMES: [&str; 11] = [
        "-",
        "behind a leader on its lane (the key changed)",
        "head of its lane, a vehicle beyond",
        "at its line, red or yellow",
        "at its line, green",
        "at its line, no signal",
        "at its route's end",
        "a lot or kerb stop, or a yield to a join",
        "on a lot curve",
        "moved by the host",
        "other",
    ];
}
/// Why a vehicle-tick is in class d: the first that holds, in this order.
pub mod why_d {
    /// Standing, with a request or a lane change.
    pub const STAND_REQUEST: u8 = 1;
    /// Its leader on its lane holds it (the law's term under the free speed).
    pub const LEAD_LANE: u8 = 2;
    /// A vehicle beyond its lane holds it.
    pub const LEAD_BEYOND: u8 = 3;
    /// Its line in sight (within the request distance, refused, an all-way stop), or a request.
    pub const LINE: u8 = 4;
    /// A lot or kerb stop ahead, or a yield to a join.
    pub const STOP: u8 = 5;
    /// Changing lane, or wanting to.
    pub const LANE_CHANGE: u8 = 6;
    /// The safety cap or the clamp.
    pub const CAP: u8 = 7;
    /// A box or a turn lowers its target.
    pub const TARGET: u8 = 8;
    /// Free, but its next speed neither kept nor `v + a·τ` (reaching its target, or above it).
    pub const FREE_OTHER: u8 = 9;
    /// On a lot curve.
    pub const LOT: u8 = 10;
    pub const NAMES: [&str; 11] = [
        "-",
        "standing, with a request or a lane change",
        "its leader on its lane holds it",
        "a vehicle beyond its lane holds it",
        "its line in sight, or a request",
        "a lot or kerb stop ahead, or a yield",
        "changing lane, or wanting to",
        "the safety cap or the clamp",
        "a box or a turn lowers its target",
        "free, reaching its target (or above it)",
        "on a lot curve",
    ];
}
/// Reasons counted per group (0: class a not asleep, 1: class d).
const WHY: usize = 16;

/// The tap's word for class `class` and reason `why`.
pub const fn tap_word(class: u8, why: u8) -> u32 {
    class as u32 | (why as u32) << 8
}
/// Not on the road nor on a lot curve at this tick.
pub const NOT_SEEN: u8 = u8::MAX;
pub const N: usize = 4;
pub const NAMES: [&str; N] = [
    "a. standing, nothing changes",
    "b. free at its target",
    "c. free and gaining",
    "d. everything else",
];

/// Run lengths counted to the tick up to this; longer ones in the last bin.
const RUN_MAX: usize = 1 << 16;
/// Costs: bins of 10 ns up to 50 µs; longer ones in the last bin.
const NS_BIN: u64 = 10;
const NS_BINS: usize = 5_000;

#[derive(Clone, Debug, Default)]
pub struct ClassCount {
    pub on: bool,
    /// Per slot, this tick: the class (written by the following) and the decide's ns.
    pub(crate) tap: Vec<[u32; 2]>,
    /// Per slot, this tick: the motion's ns.
    pub(crate) move_ns: Vec<u32>,
    /// Per slot: the class of its current run, its trip, the run's first tick and the last tick
    /// seen.
    run: Vec<(u8, u32, u64, u64)>,
    /// Vehicle-ticks per class, and per tick.
    pub ticks_n: [u64; N],
    /// Of class a, the vehicle-ticks the step's own sleep skipped.
    pub slept: u64,
    /// The reasons: per group (0: a not asleep, 1: d), vehicle-ticks per reason, and the
    /// decide's ns per reason.
    pub why_n: [[u64; WHY]; 2],
    why_hist: Vec<u64>,
    per_tick: Vec<[u32; N]>,
    run_hist: Vec<u64>,
    runs_open: [u64; N],
    dec_hist: Vec<u64>,
    mov_hist: Vec<u64>,
    /// One empty timing (`Instant::now` and `elapsed`), measured at `enable`.
    timer_hist: Vec<u64>,
    /// Per tick: the ns of decide, move and commit (the whole phases).
    pub(crate) phase_now: [u64; 3],
    phases: Vec<[u64; 3]>,
    vehicles_per_tick: Vec<u32>,
}

fn bin_ns(ns: u64) -> usize {
    ((ns / NS_BIN) as usize).min(NS_BINS)
}

/// The value at quantile `q` of a histogram whose bin `k` stands for `k * scale`.
fn quantile(h: &[u64], q: f64, scale: f64) -> f64 {
    let n: u64 = h.iter().sum();
    if n == 0 {
        return f64::NAN;
    }
    let want = (q * n as f64).ceil().max(1.0) as u64;
    let mut acc = 0;
    for (k, &c) in h.iter().enumerate() {
        acc += c;
        if acc >= want {
            return k as f64 * scale;
        }
    }
    (h.len() - 1) as f64 * scale
}

fn pct(v: &mut [f64], q: f64) -> f64 {
    if v.is_empty() {
        return f64::NAN;
    }
    v.sort_by(f64::total_cmp);
    v[((q * v.len() as f64).ceil() as usize).clamp(1, v.len()) - 1]
}

impl ClassCount {
    /// Switches it on for `slots` vehicle slots (allocates once; the per-tick rows grow).
    pub fn enable(&mut self, slots: usize) {
        self.on = true;
        self.tap = vec![[NOT_SEEN as u32, 0]; slots];
        self.move_ns = vec![0; slots];
        self.run = vec![(NOT_SEEN, u32::MAX, 0, 0); slots];
        self.run_hist = vec![0; N * (RUN_MAX + 1)];
        // A row per class, and one for the slept vehicle-ticks of class a.
        self.dec_hist = vec![0; (N + 1) * (NS_BINS + 1)];
        self.mov_hist = vec![0; N * (NS_BINS + 1)];
        self.why_hist = vec![0; 2 * WHY * (NS_BINS + 1)];
        self.timer_hist = vec![0; NS_BINS + 1];
        for _ in 0..20_000 {
            let t = Instant::now();
            let ns = t.elapsed().as_nanos() as u64;
            self.timer_hist[bin_ns(ns)] += 1;
        }
        self.per_tick.reserve(80_000);
        self.phases.reserve(80_000);
        self.vehicles_per_tick.reserve(80_000);
    }

    fn close(&mut self, i: usize) {
        let (c, _, first, last) = self.run[i];
        if c != NOT_SEEN {
            let len = ((last - first + 1) as usize).min(RUN_MAX);
            self.run_hist[c as usize * (RUN_MAX + 1) + len] += 1;
        }
        self.run[i].0 = NOT_SEEN;
    }

    /// After the decide: vehicle `i` of trip `trip` (on the road or a lot curve) at `tick`.
    pub(crate) fn seen(&mut self, i: usize, trip: u32, tick: u64, row: &mut [u32; N]) {
        let [word, ns] = self.tap[i];
        let raw = word & 0xff;
        let why = ((word >> 8) & 0xff) as usize;
        if raw == SLEPT as u32 {
            self.slept += 1;
            self.dec_hist[N * (NS_BINS + 1) + bin_ns(ns as u64)] += 1;
        }
        let c = if raw == SLEPT as u32 {
            STANDING
        } else {
            raw.min(OTHER as u32) as u8
        };
        let group = match c {
            STANDING if raw != SLEPT as u32 => Some(0),
            OTHER => Some(1),
            _ => None,
        };
        if let Some(g) = group {
            let w = why.min(WHY - 1);
            self.why_n[g][w] += 1;
            self.why_hist[(g * WHY + w) * (NS_BINS + 1) + bin_ns(ns as u64)] += 1;
        }
        self.ticks_n[c as usize] += 1;
        row[c as usize] += 1;
        self.dec_hist[c as usize * (NS_BINS + 1) + bin_ns(ns as u64)] += 1;
        let r = self.run[i];
        if r.0 != c || r.1 != trip || r.3 + 1 != tick {
            self.close(i);
            self.run[i] = (c, trip, tick, tick);
        } else {
            self.run[i].3 = tick;
        }
    }

    /// After the decide: slot `i` is not on the road (its run, if any, ends).
    pub(crate) fn not_seen(&mut self, i: usize) {
        self.tap[i] = [NOT_SEEN as u32, 0];
        if self.run[i].0 != NOT_SEEN {
            self.close(i);
        }
    }

    pub(crate) fn end_tick(&mut self, row: [u32; N]) {
        self.per_tick.push(row);
        self.vehicles_per_tick.push(row.iter().sum());
    }

    /// After the motion: vehicle `i`'s motion took `move_ns[i]`.
    pub(crate) fn moved(&mut self, i: usize) {
        let c = match self.tap[i][0] & 0xff {
            x if x == SLEPT as u32 => STANDING as u32,
            x => x,
        };
        if c < N as u32 {
            self.mov_hist[c as usize * (NS_BINS + 1) + bin_ns(self.move_ns[i] as u64)] += 1;
        }
        self.move_ns[i] = 0;
    }

    pub(crate) fn end_phases(&mut self) {
        self.phases.push(self.phase_now);
        self.phase_now = [0; 3];
    }

    /// The report (markdown).
    pub fn report(&self, title: &str) -> String {
        let mut o = String::new();
        let total: u64 = self.ticks_n.iter().sum();
        let ticks = self.per_tick.len();
        let mut veh: Vec<f64> = self.vehicles_per_tick.iter().map(|&x| x as f64).collect();
        let _ = writeln!(
            o,
            "### {title}\n\n{total} vehicle-ticks over {ticks} ticks; vehicles a tick p10 / p50 / p90 {:.0} / {:.0} / {:.0}.\n",
            pct(&mut veh, 0.1),
            pct(&mut veh, 0.5),
            pct(&mut veh, 0.9)
        );
        let _ = writeln!(
            o,
            "| class | vehicle-ticks | share | share a tick p10 / p50 / p90 | run p50 / p90 (ticks) | runs closed (open at the end) | decide ns p50 / p95 / p99 | motion ns p50 / p95 / p99 |\n|---|---|---|---|---|---|---|---|"
        );
        // Ticks with vehicles only, for the per-tick shares.
        for c in 0..N {
            let mut sh: Vec<f64> = self
                .per_tick
                .iter()
                .filter(|r| r.iter().sum::<u32>() > 0)
                .map(|r| r[c] as f64 / r.iter().sum::<u32>() as f64)
                .collect();
            let rh = &self.run_hist[c * (RUN_MAX + 1)..(c + 1) * (RUN_MAX + 1)];
            let dh = &self.dec_hist[c * (NS_BINS + 1)..(c + 1) * (NS_BINS + 1)];
            let mh = &self.mov_hist[c * (NS_BINS + 1)..(c + 1) * (NS_BINS + 1)];
            let s = NS_BIN as f64;
            let _ = writeln!(
                o,
                "| {} | {} | {:.1} % | {:.1} / {:.1} / {:.1} % | {:.0} / {:.0} | {} ({}) | {:.0} / {:.0} / {:.0} | {:.0} / {:.0} / {:.0} |",
                NAMES[c],
                self.ticks_n[c],
                100.0 * self.ticks_n[c] as f64 / total.max(1) as f64,
                100.0 * pct(&mut sh, 0.1),
                100.0 * pct(&mut sh, 0.5),
                100.0 * pct(&mut sh, 0.9),
                quantile(rh, 0.5, 1.0),
                quantile(rh, 0.9, 1.0),
                rh.iter().sum::<u64>(),
                self.runs_open[c],
                quantile(dh, 0.5, s),
                quantile(dh, 0.95, s),
                quantile(dh, 0.99, s),
                quantile(mh, 0.5, s),
                quantile(mh, 0.95, s),
                quantile(mh, 0.99, s),
            );
        }
        let s = NS_BIN as f64;
        let a_row = &self.dec_hist[..NS_BINS + 1];
        let slept_row = &self.dec_hist[N * (NS_BINS + 1)..];
        let woke: Vec<u64> = a_row.iter().zip(slept_row).map(|(x, y)| x - y).collect();
        let a_n = self.ticks_n[STANDING as usize];
        let _ = writeln!(
            o,
            "\nOf class a, skipped already by the step's own sleep (standing behind a leader on its lane, nothing it reads changed: `DriveKey`): {} ({:.1} % of a), decide ns p50 / p95 / p99 {:.0} / {:.0} / {:.0}; the rest of a, a full `drive` (or a lot curve, or moved by the host): {} ({:.1} %), {:.0} / {:.0} / {:.0}.",
            self.slept,
            100.0 * self.slept as f64 / a_n.max(1) as f64,
            quantile(slept_row, 0.5, s),
            quantile(slept_row, 0.95, s),
            quantile(slept_row, 0.99, s),
            a_n - self.slept,
            100.0 * (a_n - self.slept) as f64 / a_n.max(1) as f64,
            quantile(&woke, 0.5, s),
            quantile(&woke, 0.95, s),
            quantile(&woke, 0.99, s),
        );
        for (g, (head, names)) in [
            (
                "Why the rest of class a stands (not asleep; the first that holds, in this order)",
                &why_a::NAMES,
            ),
            (
                "Why class d is not free (the first that holds, in this order)",
                &why_d::NAMES,
            ),
        ]
        .iter()
        .enumerate()
        {
            let n: u64 = self.why_n[g].iter().sum();
            let _ = writeln!(
                o,
                "\n| {head} | vehicle-ticks | share of the group | share of all | decide ns p50 / p95 / p99 |\n|---|---|---|---|---|"
            );
            for (w, name) in names.iter().enumerate() {
                let k = self.why_n[g][w];
                if k == 0 {
                    continue;
                }
                let h = &self.why_hist
                    [(g * WHY + w) * (NS_BINS + 1)..(g * WHY + w + 1) * (NS_BINS + 1)];
                let _ = writeln!(
                    o,
                    "| {name} | {k} | {:.1} % | {:.1} % | {:.0} / {:.0} / {:.0} |",
                    100.0 * k as f64 / n.max(1) as f64,
                    100.0 * k as f64 / total.max(1) as f64,
                    quantile(h, 0.5, s),
                    quantile(h, 0.95, s),
                    quantile(h, 0.99, s),
                );
            }
        }
        let _ = writeln!(
            o,
            "\nThe timer's own cost (an empty `Instant::now` and `elapsed`, in the counts above): p50 / p99 {:.0} / {:.0} ns. Costs in bins of {} ns.",
            quantile(&self.timer_hist, 0.5, s),
            quantile(&self.timer_hist, 0.99, s),
            NS_BIN
        );
        let mut ph: [Vec<f64>; 3] = Default::default();
        let mut per_v: [Vec<f64>; 3] = Default::default();
        for (k, p) in self.phases.iter().enumerate() {
            let n = self.vehicles_per_tick.get(k).copied().unwrap_or(0).max(1) as f64;
            for j in 0..3 {
                ph[j].push(p[j] as f64 / 1e3);
                per_v[j].push(p[j] as f64 / n);
            }
        }
        let _ = writeln!(
            o,
            "\n| phase, a tick (all vehicles; timed with the counters on) | µs p50 / p95 / p99 | ns per vehicle-tick p50 / p95 / p99 |\n|---|---|---|"
        );
        for (j, name) in ["decide", "move", "commit"].iter().enumerate() {
            let _ = writeln!(
                o,
                "| {name} | {:.0} / {:.0} / {:.0} | {:.0} / {:.0} / {:.0} |",
                pct(&mut ph[j], 0.5),
                pct(&mut ph[j], 0.95),
                pct(&mut ph[j], 0.99),
                pct(&mut per_v[j], 0.5),
                pct(&mut per_v[j], 0.95),
                pct(&mut per_v[j], 0.99)
            );
        }
        o
    }

    /// Ends the open runs (at the run's end, before `report`).
    pub fn finish(&mut self) {
        for i in 0..self.run.len() {
            let c = self.run[i].0;
            if c != NOT_SEEN {
                self.runs_open[c as usize] += 1;
                self.run[i].0 = NOT_SEEN;
            }
        }
    }
}
