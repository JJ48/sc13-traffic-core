//! Milestone 2a's runs: the planner by tables toward targets and the turn choice, on the
//! same bench run as milestone 1 (lane 2's synthetic city of about 7,000 segments, trips
//! for about 10,000 vehicles at once, 30 fps at 8 simulated seconds per frame, a road edit
//! at 75 % of the run).
//!
//! usage: cargo run --release -p traffic-core --example m2a -- [--quick]
//!        [--runs VARIANT:TICK:THREADS,...] [--out docs/m2a_runs.md]
//!
//! Variants: `m1` (milestone 1's planner, a full search per vehicle), `random` (tables,
//! the turn choice with per-trip margin and dwell), `fixed` (the same margin and dwell for
//! every vehicle), `minimum` (take the minimum, nothing else), `astar` (no target tables:
//! landmarks on the current costs and A* for every job).
//!
//! Per run: routing's cost per frame (plan jobs + table rebuilds + turn choices), its worst
//! tick, the rebuild work, the traffic measures of milestone 1, and from the route trace:
//! loops (a junction passed three times or more in one trip), changes of mind per trip and
//! their reversals, and the stream's split over the busiest pairs of alternative turns.

use std::collections::HashMap;
use std::fmt::Write as _;
use std::path::PathBuf;
use std::time::Instant;

use traffic_bench::alloc::CountingAlloc;
use traffic_bench::checks::Checker;
use traffic_bench::driver::{run, Frame, Observer, RunOpts};
use traffic_bench::frames::Schedule;
use traffic_bench::measures::Measures;
use traffic_bench::scenario::{build, ScenarioParams};
use traffic_bench::stats::percentile_sorted;
use traffic_bench::trips::{self, TripParams};
use traffic_contract as tc;
use traffic_core::rules::route_table::Tabled;
use traffic_core::rules::turn::Hysteresis;
use traffic_core::rules::{Rules, SignalKind};
use traffic_core::{trace_kind, Config, Core, RouteRecord};

#[global_allocator]
static A: CountingAlloc = CountingAlloc;

#[derive(Default)]
struct CostObs {
    /// ms per frame after warm-up.
    routing: Vec<f64>,
    jobs: Vec<f64>,
    refresh: Vec<f64>,
    turns: Vec<f64>,
    worst_tick: Vec<f64>,
    step: Vec<f64>,
    served: Vec<f64>,
    last_served: u64,
    on_network: Vec<f64>,
}

impl Observer for CostObs {
    fn frame(&mut self, f: &Frame, out: &tc::StepOutput) {
        let served = out.stats.plans_served - self.last_served;
        self.last_served = out.stats.plans_served;
        if !f.after_warmup {
            return;
        }
        let get = |n: &str| {
            out.phase_ns
                .iter()
                .find(|p| p.0 == n)
                .map_or(0.0, |p| p.1 as f64 / 1e6)
        };
        let (j, r, t) = (get("routing"), get("refresh"), get("turns"));
        self.jobs.push(j);
        self.refresh.push(r);
        self.turns.push(t);
        self.routing.push(j + r + t);
        self.worst_tick.push(get("route worst tick"));
        self.step.push(f.step_us / 1000.0);
        self.served.push(served as f64);
        self.on_network.push(out.stats.vehicles_on_network as f64);
    }
}

fn pcts(v: &[f64]) -> [f64; 4] {
    let mut s = v.to_vec();
    s.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let p = |q| percentile_sorted(&s, q).unwrap_or(f64::NAN);
    [
        p(50.0),
        p(95.0),
        p(99.0),
        s.last().copied().unwrap_or(f64::NAN),
    ]
}

/// The table planner with the run's overrides (`--kappa`, `--landmarks`, `--work`,
/// `--tables`, `--parts`, `--quiet`, `--tau`, `--empty`, `--habit`, `--habit-n`).
fn tabled(tables: Option<u16>) -> Tabled {
    let args: Vec<String> = std::env::args().collect();
    let num = |k: &str| {
        args.iter()
            .position(|a| a == k)
            .and_then(|i| args.get(i + 1))
            .and_then(|x| x.parse::<f64>().ok())
    };
    let mut t = Tabled::default();
    if let Some(x) = num("--kappa") {
        t.params.kappa = x as f32;
    }
    if let Some(x) = num("--landmarks") {
        t.base.params.landmarks = x as u8;
    }
    if let Some(x) = num("--work") {
        t.params.work_per_part_s = x as u32;
    }
    if let Some(x) = num("--tables") {
        t.params.tables = x as u16;
    }
    if let Some(x) = num("--parts") {
        t.params.parts = x as u8;
    }
    if let Some(x) = num("--quiet") {
        t.base.costs.params.quiet_s = x as f32;
    }
    if let Some(x) = num("--tau") {
        t.base.costs.params.relax_tau_s = x as f32;
    }
    if args.iter().any(|a| a == "--empty") {
        t.base.costs.params.relax_only_empty = true;
    }
    if args.iter().any(|a| a == "--habit") {
        t.base.costs.params.relax_to_habit = true;
    }
    if let Some(x) = num("--blend") {
        t.base.costs.params.relax_to_habit = true;
        t.base.costs.params.habit_blend = x as f32;
    }
    if let Some(x) = num("--habit-n") {
        t.base.costs.params.habit_samples = x as f32;
    }
    if let Some(k) = tables {
        t.params.tables = k;
    }
    t
}

fn rules_for(name: &str) -> Rules {
    let s = SignalKind::Actuated;
    match name {
        "m1" => Rules::lane3(s),
        "random" => Rules::lane3_with(s, Box::new(tabled(None)), Box::new(Hysteresis::default())),
        "fixed" => Rules::lane3_with(s, Box::new(tabled(None)), Box::new(Hysteresis::fixed())),
        "minimum" => Rules::lane3_with(
            s,
            Box::new(tabled(None)),
            Box::new(Hysteresis::plain_minimum()),
        ),
        "astar" => Rules::lane3_with(
            s,
            Box::new(tabled(Some(0))),
            Box::new(Hysteresis::default()),
        ),
        // Any turn-rule spec (`Hysteresis::from_spec`), e.g. `earlier` or `random+abs=40`.
        spec => Rules::lane3_with(
            s,
            Box::new(tabled(None)),
            Box::new(Hysteresis::from_spec(spec).unwrap_or_else(|e| panic!("{e}"))),
        ),
    }
}

/// What the trace says about route choice.
struct Choice {
    trips: usize,
    tabled_trips: usize,
    passes: usize,
    tabled_passes: usize,
    /// Trips with a junction passed 3 times or more between two kerb events (a refused
    /// hand-over, a passed kerb): all, and those driven by a table.
    loops: usize,
    tabled_loops: usize,
    /// Trips that circled: a junction passed 3 times or more over the whole trip, with a
    /// refusal or a passed kerb in between (the hand-over's retry, not a route).
    circled: usize,
    refusals: usize,
    passed: usize,
    loop_cases: Vec<String>,
    /// Changes of mind per trip driven by a table: 0, 1, 2, 3, 4-5, 6+.
    changes_hist: [usize; 6],
    changes: usize,
    reversals: usize,
    flaps: Vec<String>,
    /// Mean swing of the dominant turn's share over the top pairs, and pairs called unstable.
    mean_swing: f64,
    unstable: usize,
}

fn analyse(trace: &[RouteRecord], edit_tick: u32, tick_s: f64, edge_to: &[u32]) -> Choice {
    let tr: Vec<&RouteRecord> = trace.iter().filter(|r| r.tick < edit_tick).collect();
    let mut by_trip: HashMap<u32, Vec<&RouteRecord>> = HashMap::new();
    for r in &tr {
        by_trip.entry(r.trip).or_default().push(r);
    }
    let mut trips: Vec<u32> = by_trip.keys().copied().collect();
    trips.sort_unstable();
    let mut c = Choice {
        trips: 0,
        tabled_trips: 0,
        passes: 0,
        tabled_passes: 0,
        loops: 0,
        tabled_loops: 0,
        circled: 0,
        refusals: 0,
        passed: 0,
        loop_cases: Vec::new(),
        changes_hist: [0; 6],
        changes: 0,
        reversals: 0,
        flaps: Vec::new(),
        mean_swing: 0.0,
        unstable: 0,
    };
    for t in &trips {
        let rs = &by_trip[t];
        let mut count: HashMap<u32, u32> = HashMap::new();
        let mut whole: HashMap<u32, u32> = HashMap::new();
        let mut looped = false;
        let mut tabled = false;
        let mut changes = 0;
        let mut any_pass = false;
        for r in rs {
            match r.kind {
                trace_kind::PASS_ROUTE | trace_kind::PASS_TABLE => {
                    any_pass = true;
                    c.passes += 1;
                    if r.kind == trace_kind::PASS_TABLE {
                        c.tabled_passes += 1;
                        tabled = true;
                    }
                    let n = count.entry(r.junction).or_default();
                    *n += 1;
                    looped |= *n >= 3;
                    *whole.entry(r.junction).or_default() += 1;
                }
                trace_kind::REFUSED | trace_kind::PASSED => {
                    if r.kind == trace_kind::REFUSED {
                        c.refusals += 1;
                    } else {
                        c.passed += 1;
                    }
                    count.clear();
                }
                trace_kind::CHANGE => {
                    changes += 1;
                    c.changes += 1;
                }
                trace_kind::REVERSAL => c.reversals += 1,
                _ => {}
            }
        }
        if !any_pass {
            continue;
        }
        c.trips += 1;
        if tabled {
            c.tabled_trips += 1;
            let b = match changes {
                0..=3 => changes,
                4 | 5 => 4,
                _ => 5,
            };
            c.changes_hist[b] += 1;
        }
        let circled = !looped && whole.values().any(|&n| n >= 3);
        if circled {
            c.circled += 1;
        }
        if looped {
            c.loops += 1;
            if tabled {
                c.tabled_loops += 1;
            }
        }
        if (looped || (circled && c.loop_cases.len() < 6)) && c.loop_cases.len() < 12 {
            {
                let mut s = format!("trip {t}:");
                for r in rs {
                    let k = match r.kind {
                        trace_kind::PASS_ROUTE => "R",
                        trace_kind::PASS_TABLE => "T",
                        trace_kind::CHANGE => "change",
                        trace_kind::REVERSAL => "reversal",
                        trace_kind::REFUSED => "REFUSED",
                        _ => "PASSED-KERB",
                    };
                    let to = edge_to.get(r.edge as usize).copied().unwrap_or(u32::MAX);
                    let _ = write!(
                        s,
                        " [{:.0}s {k} j{} {}->{} tgt {}]",
                        r.tick as f64 * tick_s,
                        r.junction,
                        r.node,
                        to,
                        r.target
                    );
                }
                c.loop_cases.push(s);
            }
        }
    }
    // Flapping: pairs (decision node, target) driven by a table, with two or more turns
    // each taking at least 10 % of the passes; the share of the dominant turn per 600 s.
    let bin = (600.0 / tick_s) as u32;
    let mut keys: HashMap<(u32, u32), HashMap<u32, Vec<u32>>> = HashMap::new();
    for r in &tr {
        if r.kind == trace_kind::PASS_TABLE {
            keys.entry((r.node, r.target))
                .or_default()
                .entry(r.edge)
                .or_default()
                .push(r.tick);
        }
    }
    let mut ranked: Vec<((u32, u32), usize)> = keys
        .iter()
        .filter(|(_, m)| {
            let tot: usize = m.values().map(|v| v.len()).sum();
            m.values().filter(|v| v.len() * 10 >= tot).count() >= 2
        })
        .map(|(k, m)| (*k, m.values().map(|v| v.len()).sum()))
        .collect();
    ranked.sort_by(|a, b| b.1.cmp(&a.1).then(a.0.cmp(&b.0)));
    let mut swings = Vec::new();
    for (key, tot) in ranked.iter().take(10) {
        let m = &keys[key];
        let mut edges: Vec<(&u32, &Vec<u32>)> = m.iter().collect();
        edges.sort_by(|a, b| b.1.len().cmp(&a.1.len()).then(a.0.cmp(b.0)));
        let dom = *edges[0].0;
        let end = tr
            .iter()
            .map(|r| r.tick + 1)
            .max()
            .unwrap_or(0)
            .min(edit_tick);
        let last_bin = (end / bin) as usize + 1;
        let mut per = vec![(0u32, 0u32); last_bin];
        for (e, ticks) in m {
            for &t in ticks {
                let b = (t / bin) as usize;
                per[b].1 += 1;
                if *e == dom {
                    per[b].0 += 1;
                }
            }
        }
        let shares: Vec<f64> = per
            .iter()
            .filter(|x| x.1 >= 5)
            .map(|x| x.0 as f64 / x.1 as f64)
            .collect();
        let (lo, hi) = shares
            .iter()
            .fold((1.0f64, 0.0f64), |a, &s| (a.0.min(s), a.1.max(s)));
        let swing = if shares.is_empty() { 0.0 } else { hi - lo };
        let flips = shares
            .windows(2)
            .filter(|w| (w[0] >= 0.5) != (w[1] >= 0.5))
            .count();
        // Unstable: the majority changes sides at least twice and the share swings by
        // more than half the stream.
        if flips >= 2 && swing > 0.5 {
            c.unstable += 1;
        }
        swings.push(swing);
        let series: Vec<String> = per
            .iter()
            .map(|x| {
                if x.1 >= 5 {
                    format!("{:.0}", 100.0 * x.0 as f64 / x.1 as f64)
                } else {
                    "-".into()
                }
            })
            .collect();
        c.flaps.push(format!(
            "| node {} to {} | {} | {} | {:.0} % | {:.2} | {} | {} |",
            key.0,
            key.1,
            tot,
            edges.len(),
            100.0 * edges[0].1.len() as f64 / *tot as f64,
            swing,
            flips,
            series.join(" ")
        ));
    }
    c.mean_swing = if swings.is_empty() {
        0.0
    } else {
        swings.iter().sum::<f64>() / swings.len() as f64
    };
    c
}

/// Entries into an edge that was empty and whose last traversal was slow, by how long
/// the edge had gone without a traversal ending (its cost's quiet time). One traversal is a
/// trip's pass at one junction to its next pass (the route trace before the edit). "Slow":
/// at least twice the edge's fastest traversal in the run and 60 s more. Returns the
/// summary line and, for `case` (an edge, or the one with most such entries), its story.
fn stale(
    trace: &[RouteRecord],
    edit_tick: u32,
    tick_s: f64,
    case: Option<u32>,
) -> (String, String) {
    let mut by_trip: HashMap<u32, Vec<&RouteRecord>> = HashMap::new();
    for r in trace.iter().filter(|r| r.tick < edit_tick) {
        by_trip.entry(r.trip).or_default().push(r);
    }
    // (edge) -> traversals (entry tick, exit tick, trip)
    let mut tv: HashMap<u32, Vec<(u32, u32, u32)>> = HashMap::new();
    for (trip, rs) in &by_trip {
        let mut prev: Option<&RouteRecord> = None;
        for r in rs {
            match r.kind {
                trace_kind::PASS_ROUTE | trace_kind::PASS_TABLE => {
                    if let Some(p) = prev {
                        tv.entry(p.edge).or_default().push((p.tick, r.tick, *trip));
                    }
                    prev = Some(r);
                }
                trace_kind::REFUSED | trace_kind::PASSED => prev = None,
                _ => {}
            }
        }
    }
    let buckets = [120.0, 300.0, 900.0, 1800.0, f64::INFINITY];
    let mut n = [0usize; 4];
    let mut still = [0usize; 4];
    let mut extra = [0.0f64; 4];
    let mut per_edge: Vec<(usize, u32)> = Vec::new();
    let mut edges: Vec<u32> = tv.keys().copied().collect();
    edges.sort_unstable();
    for &e in &edges {
        let v = tv.get_mut(&e).unwrap();
        if v.len() < 3 {
            continue;
        }
        v.sort_unstable();
        let dur = |x: &(u32, u32, u32)| (x.1 - x.0) as f64 * tick_s;
        let fast = v.iter().map(dur).fold(f64::INFINITY, f64::min);
        let slow = |d: f64| d >= (2.0 * fast).max(fast + 60.0);
        let mut exits: Vec<(u32, f64)> = v.iter().map(|x| (x.1, dur(x))).collect();
        exits.sort_by(|a, b| a.0.cmp(&b.0).then(a.1.total_cmp(&b.1)));
        let mut count = 0;
        for x in v.iter() {
            let t = x.0;
            let on = v.iter().filter(|y| y.0 < t && y.1 > t).count();
            let k = exits.partition_point(|y| y.0 <= t);
            if on > 0 || k == 0 {
                continue;
            }
            let (te, dl) = exits[k - 1];
            let gap = (t - te) as f64 * tick_s;
            if !slow(dl) || gap < buckets[0] {
                continue;
            }
            let b = (0..4).find(|&i| gap < buckets[i + 1]).unwrap();
            n[b] += 1;
            let d = dur(x);
            if slow(d) {
                still[b] += 1;
            }
            extra[b] += d - fast;
            count += 1;
        }
        per_edge.push((count, e));
    }
    let mut line = String::from("entries into an empty edge whose last traversal was slow, by the time since it (120-300 / 300-900 / 900-1800 / 1800+ s): ");
    for b in 0..4 {
        let _ = write!(
            line,
            "{}{} ({:.0} % again slow, {:.0} vehicle-h over its fastest)",
            if b > 0 { " / " } else { "" },
            n[b],
            100.0 * still[b] as f64 / n[b].max(1) as f64,
            extra[b] / 3600.0
        );
    }
    // Per trip: junction passes, the sum of its edges' fastest traversals, its time on them.
    let fastest: HashMap<u32, f64> = tv
        .iter()
        .map(|(e, v)| {
            let f = v
                .iter()
                .map(|x| (x.1 - x.0) as f64 * tick_s)
                .fold(f64::INFINITY, f64::min);
            (*e, f)
        })
        .collect();
    let mut per_trip: HashMap<u32, (u32, f64, f64)> = HashMap::new();
    for (e, v) in &tv {
        for x in v {
            let a = per_trip.entry(x.2).or_default();
            a.0 += 1;
            a.1 += fastest[e];
            a.2 += (x.1 - x.0) as f64 * tick_s;
        }
    }
    let nt = per_trip.len().max(1) as f64;
    let (sp, sf, sa) = per_trip.values().fold((0.0, 0.0, 0.0), |a, x| {
        (a.0 + x.0 as f64, a.1 + x.1, a.2 + x.2)
    });
    let _ = write!(
        line,
        "; routes: {} trips, passes per trip {:.2}, fastest route s {:.1}, time on edges s {:.1}, edges used {}",
        per_trip.len(),
        sp / nt,
        sf / nt,
        sa / nt,
        tv.len()
    );
    // How much one edge's traversals vary (coefficient of variation, edges with 10
    // or more), and how often an edge is traversed (per hour, before the edit).
    let mut cvs: Vec<f64> = Vec::new();
    let mut rates: Vec<f64> = Vec::new();
    let span_h = edit_tick.min(trace.last().map_or(0, |r| r.tick)) as f64 * tick_s / 3600.0;
    for v in tv.values() {
        rates.push(v.len() as f64 / span_h.max(1e-9));
        if v.len() < 10 {
            continue;
        }
        let d: Vec<f64> = v.iter().map(|x| (x.1 - x.0) as f64 * tick_s).collect();
        let m = d.iter().sum::<f64>() / d.len() as f64;
        let sd = (d.iter().map(|x| (x - m) * (x - m)).sum::<f64>() / (d.len() - 1) as f64).sqrt();
        cvs.push(sd / m);
    }
    cvs.sort_by(f64::total_cmp);
    rates.sort_by(f64::total_cmp);
    let q = |v: &[f64], p: f64| {
        v.get(((v.len() as f64 - 1.0) * p) as usize)
            .copied()
            .unwrap_or(f64::NAN)
    };
    let _ = write!(
        line,
        "; traversal time CV p25 / p50 / p75 {:.2} / {:.2} / {:.2} ({} edges); traversals per edge-hour p25 / p50 / p75 / p90 {:.1} / {:.1} / {:.1} / {:.1} ({} edges)",
        q(&cvs, 0.25), q(&cvs, 0.5), q(&cvs, 0.75), cvs.len(),
        q(&rates, 0.25), q(&rates, 0.5), q(&rates, 0.75), q(&rates, 0.9), rates.len()
    );
    per_edge.sort_unstable_by(|a, b| b.cmp(a));
    let ce = case.or(per_edge.first().map(|x| x.1));
    let mut story = String::new();
    if let Some(e) = ce {
        if let Some(v) = tv.get(&e) {
            let dur = |x: &(u32, u32, u32)| (x.1 - x.0) as f64 * tick_s;
            let fast = v.iter().map(dur).fold(f64::INFINITY, f64::min);
            let _ = writeln!(story, "edge {e}: {} traversals before the edit, fastest {fast:.0} s; entry time s -> traversal s (trip):", v.len());
            for x in v {
                let _ = write!(
                    story,
                    "{:.0}->{:.0} ({}), ",
                    x.0 as f64 * tick_s,
                    dur(x),
                    x.2
                );
            }
            story.push('\n');
        }
    }
    (line, story)
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let quick = args.iter().any(|a| a == "--quick");
    let arg = |k: &str| {
        args.iter()
            .position(|a| a == k)
            .and_then(|i| args.get(i + 1).cloned())
    };
    let out = PathBuf::from(arg("--out").unwrap_or_else(|| "docs/m2a_runs.md".into()));
    let runs: Vec<(String, f64, usize)> = arg("--runs")
        .unwrap_or_else(|| {
            "random:2:4,random:2:1,random:1:4,fixed:2:4,minimum:2:4,astar:2:4,m1:2:4".into()
        })
        .split(',')
        .map(|r| {
            let x: Vec<&str> = r.split(':').collect();
            (
                x[0].to_string(),
                x[1].parse().unwrap(),
                x[2].parse().unwrap(),
            )
        })
        .collect();

    let real = args.iter().any(|a| a == "--real");
    let (segments, vehicles, mut end_s, mut warm) = if quick {
        (1700, 2500, 2400.0, 900.0)
    } else {
        (7000, 10_000, 5400.0, 2400.0)
    };
    let mean_trip_s = 1800.0;
    let t0 = Instant::now();
    let mut big = build(&ScenarioParams {
        target_segments: if real { 100 } else { segments },
        vehicles: if real { 100 } else { vehicles },
        mean_trip_s,
        end_s,
        edit_at_s: Some(end_s * 0.75),
        refuse_p: 0.1,
        seed: 1,
        signal_requests: true,
    });
    if real {
        // The test city of `data/` and its first recorded day (lane 2's loader), no edit.
        let d = traffic_bench::loader::load(std::path::Path::new("data")).expect("load data/");
        let first = d.days.into_iter().next().expect("a day");
        let (day, script) = (first.name, first.script);
        let last = script
            .created_at
            .iter()
            .map(|t| t.0 as f64 / 1e6)
            .fold(0.0, f64::max);
        end_s = last + 3600.0;
        warm = 3600.0;
        eprintln!(
            "real city, day {day}: {} trips to {last:.0} s",
            script.trips.len()
        );
        big.scenario.network = d.network;
        big.scenario.script = script;
        big.scenario.edit = None;
        big.scenario.end_s = end_s;
    }
    // `--seed N`: the same city and edit, a different trip stream, host, frame clock and
    // core seed (N = 1 is the city's own run).
    let seed = arg("--seed").map_or(1, |x| x.parse::<u64>().expect("--seed N"));
    if seed != 1 && !real {
        let tp = TripParams::holding(vehicles, mean_trip_s, end_s);
        big.scenario.script = trips::generate(&big.city, &tp, seed);
        big.scenario.host_seed = seed ^ 0xA5A5;
    }
    if args.iter().any(|a| a == "--no-edit") {
        big.scenario.edit = None;
    }
    eprintln!("city and script in {:.1} s", t0.elapsed().as_secs_f64());

    let mut md = String::new();
    let _ = writeln!(md, "# Milestone 2a: runs of the planner by tables\n");
    let _ = writeln!(
        md,
        "Generated by `cargo run --release -p traffic-core --example m2a`{}. The same city, trips and frames as milestone 1 (`docs/m1_runs.md`): {} segments, {} trips over {end_s:.0} s, 30 fps at 8 simulated s per frame, a road edit at {:.0} s; times after {warm:.0} s of warm-up. Signals: actuated. Route measures are over the trace before the edit (edge and junction numbers change there).\n",
        if quick { " (--quick)" } else { "" },
        big.scenario.network.segments.len(),
        big.scenario.script.trips.len(),
        end_s * 0.75
    );
    let mut cost = String::from("| variant | tick s | threads | routing ms per frame p50 / p95 / p99 / max | jobs / rebuilds / turns ms p50 | jobs / rebuilds / turns ms p95 | worst tick ms | step ms p50 / p95 | rebuild work per tick mean / max | tables built per min, cycle s | jobs per frame p50 / p95 | vehicles on net p50 |\n|---|---|---|---|---|---|---|---|---|---|---|---|\n");
    let mut traffic = String::from("| variant | tick | threads | finished / cancelled / waiting at end / never on net | duration on net p25 / p50 / p75 / p90 / p99 s | stood > 5 min / longest s | jam re-routes / wrong-lane re-plans | safety checks |\n|---|---|---|---|---|---|---|---|\n");
    let mut choice = String::from("| variant | tick | threads | trips on net (before the edit) / driven by a table | junction passes by table % | loops per 1,000 trips: all / table / stored route | circling after a refusal or a passed kerb per 1,000 trips (refusals, kerbs passed) | changes of mind: total, per table trip 0 / 1 / 2 / 3 / 4-5 / 6+ | reversals | top-10 pairs: mean swing, unstable |\n|---|---|---|---|---|---|---|---|---|---|\n");
    let mut details = String::new();

    for (variant, tick, threads) in &runs {
        let key = format!("{variant}:{tick}:{threads}");
        let mut step = Core::new(
            Config {
                tick_s: *tick,
                threads: *threads,
                max_vehicles: (vehicles as usize * 4).max(16_384),
                seed,
                ..Config::default()
            },
            rules_for(variant),
        );
        step.enable_route_trace(8_000_000);
        let mut checker = Checker::default();
        let mut m = Measures::new(big.scenario.script.trips.len());
        let mut co = CostObs::default();
        let opts = RunOpts {
            warmup_s: warm,
            gate_allocs: true,
            clock_seed: seed,
            ..RunOpts::new(Schedule::FastestAt { fps: 30.0 })
        };
        let t1 = Instant::now();
        let r = run(
            &mut step,
            &big.scenario,
            &opts,
            &mut [&mut checker, &mut m, &mut co],
        );
        let wall = t1.elapsed().as_secs_f64();
        let allocs: u64 = r.gate.per_call.iter().sum();
        let tpf = 8.0 / tick;
        let rs = step.route_stats();
        let ticks = r.stats.ticks.max(1) as f64;
        let sim_min = ticks * tick / 60.0;
        let tp = tabled(if variant == "astar" { Some(0) } else { None });
        let tasks = if variant == "m1" {
            0.0
        } else {
            2.0 * tp.base.params.landmarks as f64 + tp.params.tables as f64
        };
        let per_min = rs.tables_built as f64 / sim_min;
        let cycle = if per_min > 0.0 {
            tasks / per_min * 60.0
        } else {
            f64::NAN
        };
        let (rp, j, rf, tu, wt, sp, sv, on) = (
            pcts(&co.routing),
            pcts(&co.jobs),
            pcts(&co.refresh),
            pcts(&co.turns),
            pcts(&co.worst_tick),
            pcts(&co.step),
            pcts(&co.served),
            pcts(&co.on_network),
        );
        let _ = writeln!(
            cost,
            "| {variant} | {tick} | {threads} | {:.2} / {:.2} / {:.2} / {:.2} | {:.2} / {:.2} / {:.2} | {:.2} / {:.2} / {:.2} | {:.2} | {:.1} / {:.1} | {:.0} / {} | {per_min:.1}, {cycle:.0} | {:.0} / {:.0} | {:.0} |",
            rp[0], rp[1], rp[2], rp[3], j[0], rf[0], tu[0], j[1], rf[1], tu[1], wt[3], sp[0], sp[1],
            rs.refresh_work as f64 / ticks, rs.refresh_work_max, sv[0], sv[1], on[0]
        );
        let (_, road) = m.durations(&big.scenario.script.created_at);
        // Deliveries per 600 s of simulated time (when are trips lost?).
        let mut bins = vec![0u32; (end_s / 600.0).ceil() as usize + 1];
        for t in 0..big.scenario.script.trips.len() {
            if let Some(at) = m.finished_at(t) {
                bins[((at.0 as f64 / 1e6) / 600.0) as usize] += 1;
            }
        }
        eprintln!("{key}: delivered per 600 s {bins:?}");
        // Passes per edge, for comparing runs on the same edge numbers (no edit).
        if let Some(path) = arg("--dump-edges") {
            let mut count: HashMap<u32, u32> = HashMap::new();
            for r in step.route_trace() {
                if r.kind == trace_kind::PASS_ROUTE || r.kind == trace_kind::PASS_TABLE {
                    *count.entry(r.edge).or_default() += 1;
                }
            }
            let mut v: Vec<(u32, u32)> = count.into_iter().collect();
            v.sort_unstable();
            let txt: String = v
                .iter()
                .map(|(e, n)| {
                    format!(
                        "{e} {n}
"
                    )
                })
                .collect();
            std::fs::write(&path, txt).expect("write --dump-edges");
        }
        // A finished trip's time on the network in three parts: to its first junction
        // pass, between its first and last pass, after its last pass (to the kerb).
        {
            let mut span: HashMap<u32, (u32, u32, u32, u32)> = HashMap::new();
            for r in step.route_trace() {
                match r.kind {
                    trace_kind::PASS_ROUTE | trace_kind::PASS_TABLE => {
                        let e = span.entry(r.trip).or_insert((r.tick, r.tick, 0, 0));
                        e.0 = e.0.min(r.tick);
                        e.1 = e.1.max(r.tick);
                        e.2 += 1;
                    }
                    trace_kind::REFUSED | trace_kind::PASSED => {
                        span.entry(r.trip).or_insert((u32::MAX, 0, 0, 0)).3 += 1;
                    }
                    _ => {}
                }
            }
            let (mut n, mut a, mut b, mut c, mut k, mut p) = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
            for t in 0..big.scenario.script.trips.len() {
                let (Some(on), Some(end)) = (m.first_on_at(t), m.finished_at(t)) else {
                    continue;
                };
                let (on, end) = (on.as_secs_f64(), end.as_secs_f64());
                if end < warm {
                    continue;
                }
                let Some(&(f, l, np, kerb)) = span.get(&(t as u32)) else {
                    continue;
                };
                if np == 0 {
                    continue;
                }
                n += 1.0;
                a += f as f64 * tick - on;
                b += (l - f) as f64 * tick;
                c += end - l as f64 * tick;
                p += np as f64;
                k += kerb as f64;
            }
            eprintln!(
                "{key}: finished trips {n}: to first pass s {:.1}, between passes s {:.1}, after last pass s {:.1}, passes {:.2}, kerb retries {:.3}",
                a / n,
                b / n,
                c / n,
                p / n,
                k / n
            );
        }
        let pc = |v: &[f64], q| percentile_sorted(v, q).map_or("-".into(), |x| format!("{x:.0}"));
        let _ = writeln!(
            traffic,
            "| {variant} | {tick} | {threads} | {} / {} / {} / {} | {} / {} / {} / {} / {} | {} / {:.0} | {} / {} | {} |",
            m.delivered,
            m.cancelled_total(),
            m.last_waiting,
            m.never_on_network(),
            pc(&road, 25.0),
            pc(&road, 50.0),
            pc(&road, 75.0),
            pc(&road, 90.0),
            pc(&road, 99.0),
            m.standing_over_limit,
            m.max_standing_s,
            r.stats.reroutes,
            r.stats.replans_wrong_lane,
            checker.total()
        );
        let edit_tick = if real {
            u32::MAX
        } else {
            (end_s * 0.75 / tick) as u32
        };
        let g = step.graph();
        let c = analyse(step.route_trace(), edit_tick, *tick, g.edge_to);
        let case = arg("--case-edge").map(|x| x.parse::<u32>().expect("--case-edge E"));
        let (sl, story) = stale(step.route_trace(), edit_tick, *tick, case);
        eprintln!("{key}: {sl}");
        let _ = writeln!(
            details,
            "
{key}: {sl}

{story}"
        );
        let per_k = |n: usize, d: usize| 1000.0 * n as f64 / d.max(1) as f64;
        let h = c.changes_hist;
        let _ = writeln!(
            choice,
            "| {variant} | {tick} | {threads} | {} / {} | {:.1} | {:.2} / {:.2} / {:.2} | {:.2} ({}, {}) | {}, {} / {} / {} / {} / {} / {} | {} | {:.2}, {} |",
            c.trips,
            c.tabled_trips,
            100.0 * c.tabled_passes as f64 / c.passes.max(1) as f64,
            per_k(c.loops, c.trips),
            per_k(c.tabled_loops, c.tabled_trips),
            per_k(c.loops - c.tabled_loops, c.trips - c.tabled_trips),
            per_k(c.circled, c.trips),
            c.refusals,
            c.passed,
            c.changes,
            h[0], h[1], h[2], h[3], h[4], h[5],
            c.reversals,
            c.mean_swing,
            c.unstable
        );
        let _ = writeln!(details, "\n### {key}\n");
        let _ = writeln!(
            details,
            "Trace records {} (capacity 8,000,000); route stats {rs:?}; allocations after warm-up {allocs}; wall {wall:.0} s.\n",
            step.route_trace().len()
        );
        if !c.flaps.is_empty() {
            let _ = writeln!(details, "Busiest pairs of alternative turns (decision node, seat node), the dominant turn's share in % per 600 s (`-`: fewer than 5 passes):\n\n| pair | passes | turns used | dominant share | swing | majority changes | share per 600 s |\n|---|---|---|---|---|---|---|");
            for f in &c.flaps {
                let _ = writeln!(details, "{f}");
            }
        }
        if !c.loop_cases.is_empty() {
            let _ = writeln!(details, "\nLoops (first {}): `R` a pass on a stored route, `T` a pass driven by a table; `jJ a->b` junction J from node a to node b.\n", c.loop_cases.len());
            for l in &c.loop_cases {
                let _ = writeln!(details, "- {l}");
            }
        }
        eprintln!(
            "{key}: routing ms p50 {:.2} p95 {:.2} p99 {:.2} (jobs {:.2} / rebuilds {:.2} / turns {:.2} at p50); worst tick {:.2}; step p95 {:.1}; delivered {}; loops {}/{} trips; changes {}; reversals {}; swing {:.2}; job work mean {:.0} max {}; decisions {}; allocs {allocs}; wall {wall:.0} s",
            rp[0], rp[1], rp[2], j[0], rf[0], tu[0], wt[3], sp[1], m.delivered, c.loops, c.trips, c.changes, c.reversals, c.mean_swing,
            rs.job_work as f64 / rs.jobs.max(1) as f64, rs.job_work_max, rs.decisions
        );
        let _ = tpf;
    }
    let _ = writeln!(md, "## Cost of routing per frame\n\nRouting = the plan jobs (seat choice and route, parallel) + the table rebuilds (parallel parts, and their commit) + the turn choices (serial), wall ms per frame. `worst tick` is the most any one tick of the run spent on the three.\n\n{cost}");
    let _ = writeln!(md, "## Traffic\n\n{traffic}");
    let _ = writeln!(md, "## Route choice\n\nA loop: a trip that passes one junction three times or more between two kerb events (a refused hand-over, a kerb passed in the wrong lane: after either the vehicle plans again from where it is and may come round the block to the same kerb, which is the hand-over's retry, not a route; those trips are counted apart as circling). A change of mind: a turn other than the committed one. A reversal: a change back to the turn the previous change left, at the same junction. Swing: the largest minus the smallest share of the dominant turn over the 600 s bins with 5 passes or more; unstable: the majority changes sides at least twice and the swing exceeds 0.5.\n\n{choice}");
    let _ = writeln!(md, "## Details\n{details}");
    std::fs::write(&out, md).expect("write the report");
    println!("wrote {}", out.display());
}
