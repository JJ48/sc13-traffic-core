//! Milestone 2a: the real test city (`data-v0.2/`) through the core, at the kerb only.
//!
//! usage: cargo run --release -p traffic-bench --example m2_city -- [--days a,b,...]
//!        [--rules actuated,pressure] [--ticks 1,2] [--threads 1,4] [--hours H]
//!        [--flip-side] [--drop-seatless] [--no-timing] [--no-instruments] [--no-lots]
//!        [--replay-seats] [--out FILE]
//!
//! For each day, rule set and tick: one run with every instrument (tick observers on, so
//! its times are not costs), then timing runs with frame observers only, at each thread
//! count. Frames: the fastest setting, 30 fps (8 simulated s per frame). The host accepts
//! every hand-over (the dataset says nothing of refusals). A day runs from 00:00 to the end
//! of its window; trips arrive at their recorded creation times.

use std::fmt::Write as _;
use std::path::PathBuf;
use std::time::Instant;

use traffic_bench::alloc::CountingAlloc;
use traffic_bench::checks::{Checker, KINDS};
use traffic_bench::driver::{run, Frame, Observer, RunOpts, Scenario};
use traffic_bench::frames::Schedule;
use traffic_bench::host::CALL_KINDS;
use traffic_bench::loader::{load_with, Day, LoadOpts};
use traffic_bench::measures::Measures;
use traffic_bench::stats::{pcts, Pcts};
use traffic_bench::ticks::{HardBrakes, RedCrossings, CAUSES};
use traffic_contract as tc;
use traffic_core::rules::{Rules, SignalKind};
use traffic_core::{Config, Core};

#[global_allocator]
static A: CountingAlloc = CountingAlloc;

fn arg(args: &[String], k: &str) -> Option<String> {
    args.iter()
        .position(|a| a == k)
        .and_then(|i| args.get(i + 1).cloned())
}

fn list(args: &[String], k: &str, default: &str) -> Vec<String> {
    arg(args, k)
        .unwrap_or_else(|| default.to_string())
        .split(',')
        .map(|s| s.to_string())
        .collect()
}

/// Percentile by linear interpolation between order statistics (the baseline's method).
fn lin(sorted: &[f64], p: f64) -> f64 {
    if sorted.is_empty() {
        return f64::NAN;
    }
    let x = p / 100.0 * (sorted.len() - 1) as f64;
    let (i, f) = (x.floor() as usize, x - x.floor());
    let j = (i + 1).min(sorted.len() - 1);
    sorted[i] + (sorted[j] - sorted[i]) * f
}

/// Per frame: time, step µs, on the network, phase ns.
#[derive(Default)]
struct CostObs {
    names: Vec<&'static str>,
    rows: Vec<(f64, f64, u32)>,
    phase_ns: Vec<Vec<u64>>,
}

impl Observer for CostObs {
    fn frame(&mut self, f: &Frame, out: &tc::StepOutput) {
        if !f.after_warmup {
            return;
        }
        if self.names.is_empty() {
            self.names = out.phase_ns.iter().map(|p| p.0).collect();
            self.phase_ns = vec![Vec::new(); self.names.len()];
        }
        self.rows
            .push((f.now.as_secs_f64(), f.step_us, out.census.vehicles));
        for (k, p) in out.phase_ns.iter().enumerate().take(self.names.len()) {
            self.phase_ns[k].push(p.1);
        }
    }
}

/// The traffic numbers of one run, over all trips or over the recorded-list trips.
#[derive(Clone, Debug, Default)]
struct Traffic {
    trips: usize,
    reached_road: usize,
    finished: usize,
    /// Delivered without ever being seen at a frame end (a trip shorter than a frame).
    finished_unseen: usize,
    dur: [f64; 4],
    waiting_at_end: usize,
    /// From creation to the first frame on the network, s: p50 / p90 / max.
    origin_wait: [f64; 3],
    cancelled: usize,
    cancelled_by: [usize; 5],
    standing_5min: usize,
}

/// Which trips [`traffic`] counts.
#[derive(Clone, Copy, PartialEq)]
enum Sel {
    All,
    Recorded,
    /// Without the trips whose first candidate is on their origin's segment (dataset v0.2).
    NoSameSegment,
}

fn traffic(day: &Day, m: &Measures, end: &tc::StepOutput, sel: Sel) -> Traffic {
    let n = day.script.trips.len();
    let keep = |t: usize| match sel {
        Sel::All => true,
        Sel::Recorded => day.recorded[t],
        Sel::NoSameSegment => !day.same_segment.get(t).copied().unwrap_or(false),
    };
    let mut t = Traffic::default();
    let mut d = Vec::new();
    let mut w = Vec::new();
    for i in (0..n).filter(|&i| keep(i)) {
        t.trips += 1;
        t.reached_road += m.first_on[i].is_some() as usize;
        if let Some(a) = m.first_on[i] {
            w.push(a.as_secs_f64() - day.script.created_at[i].as_secs_f64());
        }
        if let (Some(a), Some(b)) = (m.first_on[i], m.finished[i]) {
            t.finished += 1;
            d.push(b.as_secs_f64() - a.as_secs_f64());
        }
        if m.ended[i] >= 2 {
            t.cancelled += 1;
            t.cancelled_by[(m.ended[i] - 2) as usize] += 1;
        }
        t.standing_5min += m.over_limit_trips[i] as usize;
        t.finished_unseen += (m.ended[i] == 1 && m.first_on[i].is_none()) as usize;
    }
    d.sort_by(|a, b| a.total_cmp(b));
    t.dur = [25.0, 50.0, 75.0, 90.0].map(|p| lin(&d, p));
    w.sort_by(|a, b| a.total_cmp(b));
    t.origin_wait = [
        lin(&w, 50.0),
        lin(&w, 90.0),
        w.last().copied().unwrap_or(f64::NAN),
    ];
    t.waiting_at_end = end
        .vehicles
        .iter()
        .filter(|v| {
            v.state == tc::VehicleState::WaitingAtOrigin
                && (v.trip.0 as usize) < n
                && keep(v.trip.0 as usize)
        })
        .count();
    t
}

struct Run {
    day: String,
    rules: &'static str,
    tick: f64,
    all: Traffic,
    rec: Traffic,
    nss: Traffic,
    /// Hourly mean of vehicles on the network and waiting at origin (frame ends), from the
    /// window start.
    hourly: Vec<f64>,
    hourly_waiting: Vec<f64>,
    vehicle_hours: f64,
    per_green_all: f64,
    per_green_nonzero: f64,
    greens: usize,
    checks: [u64; traffic_bench::checks::N_KINDS],
    check_examples: Vec<String>,
    red: (u64, u64, u64, u64, u64, u64, u64),
    red_examples: Vec<String>,
    brakes: [u64; 6],
    brake_examples: Vec<String>,
    stats: tc::StepStats,
    host_errors: u64,
    host_checks: u64,
    wall_s: f64,
    frames: u64,
    peak: u32,
    /// The vehicle standing longest at the end: trip, since when, where.
    longest: String,
}

struct Cost {
    day: String,
    rules: &'static str,
    tick: f64,
    threads: usize,
    /// Over the window; over the peak hour (its start, s).
    day_ms: Pcts,
    peak_hour: f64,
    peak_ms: Pcts,
    peak_vehicles: (f64, u32),
    phases: Vec<(&'static str, Pcts)>,
    allocs: [u64; 6],
    same_traffic: bool,
    wall_s: f64,
}

fn make_core(tick: f64, threads: usize, rules: &str, lots: bool, replay: bool) -> Core {
    let r = match rules {
        "pressure" => Rules::lane3(SignalKind::Pressure),
        _ => Rules::lane3(SignalKind::Actuated),
    };
    let mut cfg = Config {
        tick_s: tick,
        threads,
        max_vehicles: 40_000,
        seed: 1,
        record_tick_hashes: false,
        ..Default::default()
    };
    cfg.net.lots = lots;
    let mut core = Core::new(cfg, r);
    // CONTRACT 15.4: in a replay a drop of the recorded seats takes none from a vehicle on
    // its way.
    core.p.replay_seats = replay;
    core
}

fn scenario(net: &tc::Network, day: &Day, hours: Option<f64>) -> Scenario {
    let end_s = hours.map_or(day.window_s.1, |h| day.window_s.0 + h * 3600.0);
    let mut script = day.script.clone();
    script.inputs.retain(|(at, _)| at.as_secs_f64() < end_s);
    Scenario {
        network: net.clone(),
        edit: None,
        script,
        end_s,
        refuse_p: 0.0,
        host_seed: 1,
    }
}

fn hourly(m: &Measures, start: f64, end: f64) -> Vec<f64> {
    hourly_of(m, start, end, false)
}

fn hourly_of(m: &Measures, start: f64, end: f64, waiting: bool) -> Vec<f64> {
    let hours = ((end - start) / 3600.0).ceil() as usize;
    let mut sum = vec![(0.0, 0usize); hours];
    for &(t, on, wait) in &m.series {
        if t >= start && t < end {
            let h = ((t - start) / 3600.0) as usize;
            sum[h].0 += if waiting { wait } else { on } as f64;
            sum[h].1 += 1;
        }
    }
    sum.iter()
        .map(|&(s, n)| if n > 0 { s / n as f64 } else { f64::NAN })
        .collect()
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let dir = PathBuf::from(arg(&args, "--dir").unwrap_or_else(|| "data-v0.2".into()));
    let opts = LoadOpts {
        flip_side: args.iter().any(|a| a == "--flip-side"),
        drop_seatless: args.iter().any(|a| a == "--drop-seatless"),
        type_seed: arg(&args, "--type-seed").map_or(0, |x| x.parse().unwrap()),
        type_by_counts: args.iter().any(|a| a == "--type-by-counts"),
        ..LoadOpts::default()
    };
    let days = list(&args, "--days", "baseline_a,baseline_b,poll_a");
    let rules_l = list(&args, "--rules", "actuated,pressure");
    let ticks: Vec<f64> = list(&args, "--ticks", "1,2")
        .iter()
        .map(|t| t.parse().unwrap())
        .collect();
    let threads_l: Vec<usize> = list(&args, "--threads", "1,4")
        .iter()
        .map(|t| t.parse().unwrap())
        .collect();
    let hours: Option<f64> = arg(&args, "--hours").map(|h| h.parse().unwrap());
    let timing = !args.iter().any(|a| a == "--no-timing");
    // CONTRACT 14: buildings with a lot launch and receive by it; `--no-lots`: all at the kerb.
    let lots = !args.iter().any(|a| a == "--no-lots");
    let replay = args.iter().any(|a| a == "--replay-seats");
    let instruments = !args.iter().any(|a| a == "--no-instruments");
    let out = PathBuf::from(arg(&args, "--out").unwrap_or_else(|| "docs/m2_city_runs.md".into()));

    let t0 = Instant::now();
    let data = load_with(&dir, &opts).expect("load the dataset");
    eprintln!("loaded in {:.1} s", t0.elapsed().as_secs_f64());
    let net = &data.network;
    let mut runs: Vec<Run> = Vec::new();
    let mut costs: Vec<Cost> = Vec::new();
    for day in data.days.iter().filter(|d| days.contains(&d.name)) {
        let sc = scenario(net, day, hours);
        let start = day.window_s.0;
        for rules in rules_l.iter().map(|r| {
            if r == "pressure" {
                "pressure"
            } else {
                "actuated"
            }
        }) {
            for &tick in &ticks {
                let mut traffic_ref: Option<(usize, usize)> = None;
                if instruments {
                    let w = Instant::now();
                    let mut step = make_core(tick, 4, rules, lots, replay);
                    let mut checker = Checker::new(traffic_bench::checks::CheckParams {
                        lane_ends: true,
                        ..Default::default()
                    });
                    let mut m = Measures::new(sc.script.trips.len());
                    let mut red = RedCrossings::default();
                    let mut hb = HardBrakes::default();
                    let r = run(
                        &mut step,
                        &sc,
                        &RunOpts::new(Schedule::FastestAt { fps: 30.0 }),
                        &mut [&mut checker, &mut m, &mut red, &mut hb],
                    );
                    let end = tc::TrafficStep::output(&step);
                    let all = traffic(day, &m, &end, Sel::All);
                    let rec = traffic(day, &m, &end, Sel::Recorded);
                    let nss = traffic(day, &m, &end, Sel::NoSameSegment);
                    if args.iter().any(|a| a == "--diag") {
                        diag(day, &sc, &end, &r.stats);
                    }
                    traffic_ref = Some((all.finished, all.reached_road));
                    let hrs = hourly(&m, start, sc.end_s);
                    let vh = hrs.iter().filter(|x| x.is_finite()).sum::<f64>();
                    let g = &m.approach_greens;
                    let nz: Vec<u32> = g.iter().copied().filter(|&x| x > 0).collect();
                    let mean = |v: &[u32]| {
                        v.iter().map(|&x| x as f64).sum::<f64>() / v.len().max(1) as f64
                    };
                    let run = Run {
                        day: day.name.clone(),
                        rules,
                        tick,
                        all,
                        rec,
                        nss,
                        hourly: hrs,
                        hourly_waiting: hourly_of(&m, start, sc.end_s, true),
                        vehicle_hours: vh,
                        per_green_all: mean(g),
                        per_green_nonzero: mean(&nz),
                        greens: g.len(),
                        checks: checker.counts,
                        check_examples: checker
                            .examples
                            .iter()
                            .take(6)
                            .map(|v| format!("{v:?}"))
                            .collect(),
                        red: (
                            red.crossings,
                            red.on_green,
                            red.on_yellow,
                            red.on_red,
                            red.on_red_committed,
                            red.on_red_could_stop(),
                            red.on_red_turning_green,
                        ),
                        red_examples: red
                            .examples
                            .iter()
                            .take(6)
                            .map(|c| format!("{c:?}"))
                            .collect(),
                        brakes: hb.counts,
                        brake_examples: hb
                            .examples
                            .iter()
                            .take(12)
                            .map(|b| format!("{b:?}"))
                            .collect(),
                        stats: r.stats,
                        host_errors: r.host_errors,
                        host_checks: r.checks.total(),
                        wall_s: w.elapsed().as_secs_f64(),
                        frames: r.frames,
                        peak: m.peak_on_network,
                        longest: m.longest_standing().map_or(String::new(), |(trip, since)| {
                            let v = end.vehicles.iter().find(|v| v.trip.0 == trip);
                            format!(
                                "trip {trip} (origin building {}), standing since {:.0} s at {:?}",
                                sc.script.trips[trip as usize].origin.0,
                                since.as_secs_f64(),
                                v.map(|v| v.place)
                            )
                        }),
                    };
                    eprintln!(
                        "{} {} {} s: reached {} finished {} (p50 {:.0} s) waiting {} cancelled {} \
                         standing>5min {}; checks {:?}; red {:?}; brakes {:?}; core hard brakes {}; \
                         {:.0} s wall",
                        run.day,
                        rules,
                        tick,
                        run.all.reached_road,
                        run.all.finished,
                        run.all.dur[1],
                        run.all.waiting_at_end,
                        run.all.cancelled,
                        run.all.standing_5min,
                        run.checks,
                        run.red,
                        run.brakes,
                        run.stats.hard_brakes,
                        run.wall_s
                    );
                    runs.push(run);
                }
                if !timing {
                    continue;
                }
                for &threads in &threads_l {
                    let w = Instant::now();
                    let mut step = make_core(tick, threads, rules, lots, replay);
                    let mut m = Measures::new(sc.script.trips.len());
                    let mut cost = CostObs::default();
                    let mut o = RunOpts::new(Schedule::FastestAt { fps: 30.0 });
                    o.warmup_s = start;
                    o.gate_allocs = true;
                    let r = run(&mut step, &sc, &o, &mut [&mut m, &mut cost]);
                    let end = tc::TrafficStep::output(&step);
                    let all = traffic(day, &m, &end, Sel::All);
                    let same = traffic_ref.is_none_or(|x| x == (all.finished, all.reached_road));
                    // The peak hour: the hour of the window with most vehicles on the network.
                    let hrs = hourly(&m, start, sc.end_s);
                    let (ph, pv) = hrs.iter().enumerate().filter(|x| x.1.is_finite()).fold(
                        (0usize, 0.0f64),
                        |b, (i, &v)| if v > b.1 { (i, v) } else { b },
                    );
                    let peak_start = start + ph as f64 * 3600.0;
                    let in_peak = |t: f64| t > peak_start && t <= peak_start + 3600.0;
                    let mut day_ms: Vec<f64> = cost.rows.iter().map(|r| r.1 / 1000.0).collect();
                    let mut peak_ms: Vec<f64> = cost
                        .rows
                        .iter()
                        .filter(|r| in_peak(r.0))
                        .map(|r| r.1 / 1000.0)
                        .collect();
                    let peak_max_v = cost
                        .rows
                        .iter()
                        .filter(|r| in_peak(r.0))
                        .map(|r| r.2)
                        .max()
                        .unwrap_or(0);
                    let phases = cost
                        .names
                        .iter()
                        .enumerate()
                        .map(|(k, &name)| {
                            let mut v: Vec<f64> = cost
                                .rows
                                .iter()
                                .zip(&cost.phase_ns[k])
                                .filter(|(r, _)| in_peak(r.0))
                                .map(|(_, &ns)| ns as f64 / 1e6)
                                .collect();
                            (name, pcts(&mut v))
                        })
                        .collect();
                    let c = Cost {
                        day: day.name.clone(),
                        rules,
                        tick,
                        threads,
                        day_ms: pcts(&mut day_ms),
                        peak_hour: peak_start,
                        peak_ms: pcts(&mut peak_ms),
                        peak_vehicles: (pv, peak_max_v),
                        phases,
                        allocs: r.gate.per_call,
                        same_traffic: same,
                        wall_s: w.elapsed().as_secs_f64(),
                    };
                    eprintln!(
                        "  timing {} threads: day p50/p95/p99 {:.2}/{:.2}/{:.2} ms; peak hour \
                         {:.0} ({:.0} vehicles): {:.2}/{:.2}/{:.2} max {:.2} ms; allocs {:?}; same \
                         traffic {}; {:.0} s wall",
                        threads,
                        c.day_ms.p50,
                        c.day_ms.p95,
                        c.day_ms.p99,
                        c.peak_hour,
                        pv,
                        c.peak_ms.p50,
                        c.peak_ms.p95,
                        c.peak_ms.p99,
                        c.peak_ms.max,
                        c.allocs,
                        same,
                        c.wall_s
                    );
                    costs.push(c);
                }
            }
        }
    }
    let text = report(&args, &data, &runs, &costs, &opts, hours);
    std::fs::write(&out, &text).expect("write the report");
    println!("wrote {}", out.display());
}

/// Where the trips still waiting at the end come from, and the core's counters.
fn diag(day: &Day, sc: &Scenario, end: &tc::StepOutput, stats: &tc::StepStats) {
    eprintln!("stats {stats:?}");
    let mut by_origin: std::collections::HashMap<u32, (usize, f64)> = Default::default();
    let now = end.now.as_secs_f64();
    for v in end
        .vehicles
        .iter()
        .filter(|v| v.state == tc::VehicleState::WaitingAtOrigin)
    {
        let t = &sc.script.trips[v.trip.0 as usize];
        let e = by_origin.entry(t.origin.0).or_default();
        e.0 += 1;
        e.1 =
            e.1.max(now - sc.script.created_at[v.trip.0 as usize].as_secs_f64());
    }
    let mut v: Vec<_> = by_origin.into_iter().collect();
    v.sort_by_key(|x| std::cmp::Reverse(x.1 .0));
    eprintln!(
        "{}: waiting at the end by origin building (count, longest wait s), {} buildings: {:?}",
        day.name,
        v.len(),
        &v[..v.len().min(15)]
    );
    let mut states = [0usize; 8];
    for v in end.vehicles {
        states[v.state as usize] += 1;
    }
    eprintln!("vehicle records by state: {states:?}");
    // Standing vehicles by road or box.
    let mut standing: std::collections::HashMap<String, usize> = Default::default();
    for v in end.vehicles.iter().filter(|v| {
        matches!(v.state, tc::VehicleState::OnRoad | tc::VehicleState::InBox) && v.speed_m_s < 0.05
    }) {
        let k = match v.place {
            tc::Place::Road {
                segment, direction, ..
            } => {
                let s = &sc.network.segments[segment as usize];
                let j = match direction {
                    tc::Direction::AToB => s.junction_b,
                    tc::Direction::BToA => s.junction_a,
                };
                let jn = sc.network.junctions.iter().find(|x| x.id == j);
                let ctl = jn.and_then(|x| {
                    x.approaches
                        .iter()
                        .find(|a| a.segment == s.id)
                        .map(|a| format!("{:?}", a.control))
                });
                format!(
                    "seg {} {:?} -> junction {} ({})",
                    s.id.0,
                    direction,
                    j.0,
                    ctl.unwrap_or("none".into())
                )
            }
            tc::Place::Box { junction, .. } => {
                format!("box {}", sc.network.junctions[junction as usize].id.0)
            }
            _ => "other".into(),
        };
        *standing.entry(k).or_default() += 1;
    }
    let mut v: Vec<_> = standing.into_iter().collect();
    v.sort_by_key(|x| std::cmp::Reverse(x.1));
    eprintln!(
        "standing at the end, {} places: {:?}",
        v.len(),
        &v[..v.len().min(12)]
    );
}

fn f0(x: f64) -> String {
    if x.is_finite() {
        format!("{x:.0}")
    } else {
        "-".into()
    }
}

fn report(
    args: &[String],
    data: &traffic_bench::loader::Dataset,
    runs: &[Run],
    costs: &[Cost],
    opts: &LoadOpts,
    hours: Option<f64>,
) -> String {
    let mut s = String::new();
    let cpu = std::fs::read_to_string("/proc/cpuinfo")
        .ok()
        .and_then(|c| {
            c.lines()
                .find(|l| l.starts_with("model name"))
                .map(|l| l.split(':').nth(1).unwrap_or("").trim().to_string())
        })
        .unwrap_or_else(|| "unknown".into());
    let threads = std::thread::available_parallelism().map_or(0, |n| n.get());
    let _ = writeln!(
        s,
        "# Milestone 2a: the test city through the core, at the kerb\n"
    );
    let _ = writeln!(
        s,
        "Generated by `cargo run --release -p traffic-bench --example m2_city --{}`. Machine: \
         {cpu}, {threads} hardware threads; release build. Core: this \
         checkout. Frames: the fastest setting, 30 fps, 8 simulated s per frame. The host \
         accepts every hand-over. Loader options: {opts:?}{}.\n",
        args[1..].iter().fold(String::new(), |a, b| a + " " + b),
        hours.map_or(String::new(), |h| format!(
            "; only the first {h} h of each window"
        ))
    );
    let base = |day: &str, k: &str| -> f64 {
        data.days
            .iter()
            .find(|d| d.name == day)
            .and_then(|d| d.baseline.as_ref())
            .map_or(f64::NAN, |b| {
                let mut v = b;
                for part in k.split('.') {
                    v = &v[part];
                }
                v.as_f64().unwrap_or(f64::NAN)
            })
    };
    let _ = writeln!(s, "## Traffic beside the baseline\n");
    let _ = writeln!(
        s,
        "`all` is every loaded trip; `rec` only the trips whose list was recorded at creation \
         (`CONTRACT.md` 10.1). The baseline counts all the day's trips (its 1679 / 1473 trips \
         with no list never reached a road and are not loaded here). Durations run from the \
         first frame a trip is seen on the network to its delivery, finished trips only; \
         percentiles by linear interpolation as the baseline's. Vehicles per green: vehicles \
         through one approach per ended green of its group (with the greens that let none \
         through / without them). The baseline's per-green number comes from separate live \
         runs, not from these days.\n"
    );
    let _ = writeln!(
        s,
        "| day | run | trips | reached a road (+ finished unseen) | finished (+ unseen) | duration p25 / p50 / p75 / p90 s | \
         vehicle-hours | per green (greens) | waiting at origin at the end | wait at origin \
         p50 / p90 / max s | cancelled (no seat / no route / refused / no origin / jam) | \
         standing > 5 min |"
    );
    let _ = writeln!(s, "|---|---|---|---|---|---|---|---|---|---|---|---|");
    let mut last_day = String::new();
    for r in runs {
        if r.day != last_day && r.day.starts_with("baseline") {
            let _ = writeln!(
                s,
                "| {} | **baseline** | {} | {} | {} | {} / {} / {} / {} | {} | {:.2} | - | - | - | - |",
                r.day,
                data.days
                    .iter()
                    .find(|d| d.name == r.day)
                    .map_or(0, |d| d.row.len()
                        + data
                            .counts
                            .days
                            .iter()
                            .find(|c| c.name == r.day)
                            .map_or(0, |c| c.empty)),
                f0(base(&r.day, "trips_reached_a_road")),
                f0(base(&r.day, "trips_finished")),
                f0(base(&r.day, "trip_duration_s.p25")),
                f0(base(&r.day, "trip_duration_s.p50")),
                f0(base(&r.day, "trip_duration_s.p75")),
                f0(base(&r.day, "trip_duration_s.p90")),
                f0(base(&r.day, "vehicle_hours")),
                base(&r.day, "vehicles_per_green"),
            );
        }
        if r.day != last_day && r.day.starts_with("baseline") {
            let k = "without_first_candidate_on_origin_segment";
            let _ = writeln!(
                s,
                "| {} | **baseline, no same-segment** | - | {} | {} | {} / {} / {} / {} | {} | - | - | - | - | - |",
                r.day,
                f0(base(&r.day, &format!("{k}.trips_reached_a_road"))),
                f0(base(&r.day, &format!("{k}.trips_finished"))),
                f0(base(&r.day, &format!("{k}.trip_duration_s.p25"))),
                f0(base(&r.day, &format!("{k}.trip_duration_s.p50"))),
                f0(base(&r.day, &format!("{k}.trip_duration_s.p75"))),
                f0(base(&r.day, &format!("{k}.trip_duration_s.p90"))),
                f0(base(&r.day, &format!("{k}.vehicle_hours"))),
            );
        }
        last_day = r.day.clone();
        for (label, t) in [("all", &r.all), ("rec", &r.rec), ("no same-seg", &r.nss)] {
            let _ = writeln!(
                s,
                "| {} | {} {} s, {} | {} | {} (+{}) | {} (+{}) | {} / {} / {} / {} | {} | {} | {} | {} / {} / {} | {} ({}) | {} |",
                r.day,
                r.rules,
                r.tick,
                label,
                t.trips,
                t.reached_road,
                t.finished_unseen,
                t.finished,
                t.finished_unseen,
                f0(t.dur[0]),
                f0(t.dur[1]),
                f0(t.dur[2]),
                f0(t.dur[3]),
                if label == "all" { f0(r.vehicle_hours) } else { "-".into() },
                if label == "all" {
                    format!(
                        "{:.2} / {:.2} ({})",
                        r.per_green_all, r.per_green_nonzero, r.greens
                    )
                } else {
                    "-".into()
                },
                t.waiting_at_end,
                f0(t.origin_wait[0]),
                f0(t.origin_wait[1]),
                f0(t.origin_wait[2]),
                t.cancelled,
                t.cancelled_by
                    .iter()
                    .map(|x| x.to_string())
                    .collect::<Vec<_>>()
                    .join(" / "),
                t.standing_5min
            );
        }
    }
    let _ = writeln!(s, "\n## Vehicles on the network per hour\n");
    let _ = writeln!(
        s,
        "Hourly mean of the vehicles on the network at frame ends (the core's census), from the \
         window's start; the baseline's hourly mean of trips on the roads.\n"
    );
    let mut hdr = String::from("| hour from window start |");
    let mut sep = String::from("|---|");
    let mut cols: Vec<(String, Vec<f64>)> = Vec::new();
    for day in ["baseline_a", "baseline_b", "poll_a"] {
        if !runs.iter().any(|r| r.day == day) {
            continue;
        }
        if let Some(b) = data
            .days
            .iter()
            .find(|d| d.name == day)
            .and_then(|d| d.baseline.as_ref())
        {
            let v: Vec<f64> = b["vehicles_on_roads_mean_per_hour"]
                .as_array()
                .map(|a| {
                    a.iter()
                        .map(|h| h["vehicles"].as_f64().unwrap_or(f64::NAN))
                        .collect()
                })
                .unwrap_or_default();
            cols.push((format!("{day} baseline"), v));
        }
        for r in runs.iter().filter(|r| r.day == day) {
            cols.push((
                format!("{} {} {} s", day, r.rules, r.tick),
                r.hourly.clone(),
            ));
        }
        if let Some(r) = runs.iter().find(|r| r.day == day) {
            cols.push((
                format!("{} {} {} s: waiting at origin", day, r.rules, r.tick),
                r.hourly_waiting.clone(),
            ));
        }
    }
    for (name, _) in &cols {
        hdr += &format!(" {name} |");
        sep += "---|";
    }
    let _ = writeln!(s, "{hdr}\n{sep}");
    let nh = cols.iter().map(|c| c.1.len()).max().unwrap_or(0);
    for h in 0..nh {
        let mut row = format!("| {h} |");
        for (_, v) in &cols {
            row += &format!(" {} |", v.get(h).map_or("-".into(), |&x| f0(x)));
        }
        let _ = writeln!(s, "{row}");
    }
    let _ = writeln!(s, "\n## Instruments\n");
    let _ = writeln!(
        s,
        "Box overlaps by `CONTRACT.md` 11.9 at frame ends; crossings and brakes at every tick \
         (`crates/traffic-bench/src/ticks.rs`): a crossing is held to its group's light at the \
         tick boundary before it; \"could not stop\" means it was on the approach, unable to \
         stop at its type's braking, when the green ended. The core's own counters beside them.\n"
    );
    let _ = writeln!(
        s,
        "| day | run | {} | crossings at signals: green / yellow / red | red: could not stop / could stop / as it turned green | hard brakes: {} | core: hard brakes / box stands / grants given back / longest stand s | host errors / host checks | peak on network | frames | wall s |",
        KINDS[..4].join(" | "),
        CAUSES.join(" / ")
    );
    let _ = writeln!(
        s,
        "|---|---|---|---|---|---|---|---|---|---|---|---|---|---|"
    );
    for r in runs {
        let _ = writeln!(
            s,
            "| {} | {} {} s | {} | {} / {} / {} | {} / {} / {} | {} | {} / {} / {} / {:.0} | {} / {} | {} | {} | {:.0} |",
            r.day,
            r.rules,
            r.tick,
            r.checks[..4]
                .iter()
                .map(|x| x.to_string())
                .collect::<Vec<_>>()
                .join(" | "),
            r.red.1,
            r.red.2,
            r.red.3,
            r.red.4,
            r.red.5,
            r.red.6,
            r.brakes
                .iter()
                .map(|x| x.to_string())
                .collect::<Vec<_>>()
                .join(" / "),
            r.stats.hard_brakes,
            r.stats.box_stands,
            r.stats.grants_given_back,
            r.stats.max_standing_s,
            r.host_errors,
            r.host_checks,
            r.peak,
            r.frames,
            r.wall_s
        );
    }
    let _ = writeln!(s, "\n### First examples\n");
    for r in runs {
        let _ = writeln!(s, "**{} {} {} s**\n", r.day, r.rules, r.tick);
        let _ = writeln!(s, "- longest standing at the end: {}", r.longest);
        for e in r
            .check_examples
            .iter()
            .chain(&r.red_examples)
            .chain(&r.brake_examples)
        {
            let _ = writeln!(s, "- `{e}`");
        }
        let _ = writeln!(s);
    }
    let _ = writeln!(s, "## Cost per frame\n");
    let _ = writeln!(
        s,
        "Wall-clock time of the step call per frame, ms, after the window's start; the peak hour \
         is the hour of the window with the most vehicles on the network. Allocations are counted \
         inside the step's calls after the window's start ({}).\n",
        CALL_KINDS.join(", ")
    );
    let _ = writeln!(
        s,
        "| day | rules | tick s | threads | day p50 / p95 / p99 / max | peak hour (from window start) | vehicles in it: mean / max | peak p50 / p95 / p99 / max | allocations per call kind | same traffic as the instrument run | wall s |"
    );
    let _ = writeln!(s, "|---|---|---|---|---|---|---|---|---|---|---|");
    for c in costs {
        let start = data
            .days
            .iter()
            .find(|d| d.name == c.day)
            .map_or(0.0, |d| d.window_s.0);
        let _ = writeln!(
            s,
            "| {} | {} | {} | {} | {:.2} / {:.2} / {:.2} / {:.2} | {} | {:.0} / {} | {:.2} / {:.2} / {:.2} / {:.2} | {:?} | {} | {:.0} |",
            c.day,
            c.rules,
            c.tick,
            c.threads,
            c.day_ms.p50,
            c.day_ms.p95,
            c.day_ms.p99,
            c.day_ms.max,
            ((c.peak_hour - start) / 3600.0) as u32,
            c.peak_vehicles.0,
            c.peak_vehicles.1,
            c.peak_ms.p50,
            c.peak_ms.p95,
            c.peak_ms.p99,
            c.peak_ms.max,
            c.allocs,
            c.same_traffic,
            c.wall_s
        );
    }
    if let Some(c0) = costs.first() {
        let _ = writeln!(
            s,
            "\n### Phases in the peak hour, ms per frame (p50 / p95 / p99)\n"
        );
        let names: Vec<&str> = c0.phases.iter().map(|p| p.0).collect();
        let _ = writeln!(
            s,
            "| day | rules | tick s | threads | {} |",
            names.join(" | ")
        );
        let _ = writeln!(s, "|---|---|---|---|{}", "---|".repeat(names.len()));
        for c in costs {
            let _ = writeln!(
                s,
                "| {} | {} | {} | {} | {} |",
                c.day,
                c.rules,
                c.tick,
                c.threads,
                c.phases
                    .iter()
                    .map(|(_, p)| format!("{:.2} / {:.2} / {:.2}", p.p50, p.p95, p.p99))
                    .collect::<Vec<_>>()
                    .join(" | ")
            );
        }
    }
    s
}
