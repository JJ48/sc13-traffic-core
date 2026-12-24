//! Milestone 1's cost and traffic run of the core on lane 2's bench: a synthetic city of
//! about 7,000 segments, trips for about 10,000 vehicles at once, the fastest setting
//! (30 fps, 8 simulated seconds per frame), a road edit at 75 % of the run.
//!
//! usage: cargo run --release -p traffic-core --example m1 -- [--quick] [--out docs/m1_runs.md]
//!        [--only RULES:TICK:THREADS] [--signal maxg=450,yclear=10]
//!
//! For each rule set (lane 3 actuated, lane 3 pressure), tick (0.5, 1, 2 s) and thread
//! count (1, 4): the step's time per frame (p50, p95, p99, max) after warm-up, its phase
//! breakdown, the routing work (jobs asked, served, longest wait), the safety checks, the
//! allocation gate and the traffic measures.

use std::fmt::Write as _;
use std::path::PathBuf;
use std::time::Instant;

use traffic_bench::alloc::CountingAlloc;
use traffic_bench::checks::{Checker, KINDS};
use traffic_bench::driver::{run, Frame, Observer, RunOpts};
use traffic_bench::frames::Schedule;
use traffic_bench::host::CALL_KINDS;
use traffic_bench::measures::{Measures, PocketTrace};
use traffic_bench::network::dir;
use traffic_bench::scenario::{build, ScenarioParams};
use traffic_bench::stats::percentile_sorted;
use traffic_contract as tc;
use traffic_core::rules::actuated::{Actuated, ActuatedParams};
use traffic_core::rules::pressure::{Pressure, PressureParams};
use traffic_core::rules::signal_core::SignalTiming;
use traffic_core::rules::{Rules, SignalKind};
use traffic_core::{Config, Core, StepParams};

#[global_allocator]
static A: CountingAlloc = CountingAlloc;

/// Per frame after warm-up: the phase times, the routing counters.
#[derive(Default)]
struct CostObs {
    names: Vec<&'static str>,
    /// Per phase: µs per frame.
    phase_us: Vec<Vec<f64>>,
    plans_waiting: Vec<u32>,
    served_per_tick: Vec<f64>,
    wait_max_s: f32,
    last_served: u64,
    on_network: Vec<u32>,
    /// The call without the plan jobs, µs per frame.
    no_routing_us: Vec<f64>,
    hard_brakes: u64,
    box_stands_max: u32,
    jam_removals: u64,
}

impl Observer for CostObs {
    fn frame(&mut self, f: &Frame, out: &tc::StepOutput) {
        // WATCH=frame:trip:trip prints both vehicles at that frame (diagnosis).
        if let Ok(w) = std::env::var("WATCH") {
            let x: Vec<u64> = w.split(':').filter_map(|t| t.parse().ok()).collect();
            if x.len() == 3 && f.index + 1 >= x[0] && f.index <= x[0] + 1 {
                for v in out
                    .vehicles
                    .iter()
                    .filter(|v| v.trip.0 as u64 == x[1] || v.trip.0 as u64 == x[2])
                {
                    let turn = if let tc::Place::Box { junction, turn, .. } = v.place {
                        let t = &f.network.junctions[junction as usize].turns[turn as usize];
                        format!(
                            "from seg {} {:?} lane {} to seg {} {:?} lane {} len {:.1}",
                            t.from_segment.0,
                            t.from_direction,
                            t.from_lane,
                            t.to_segment.0,
                            t.to_direction,
                            t.to_lane,
                            t.length_m
                        )
                    } else {
                        String::new()
                    };
                    eprintln!(
                        "WATCH frame {} trip {} {:?} v {:.2} len {:.1} {turn}",
                        f.index, v.trip.0, v.place, v.speed_m_s, v.length_m
                    );
                }
            }
        }
        let served = out.stats.plans_served - self.last_served;
        self.last_served = out.stats.plans_served;
        self.box_stands_max = self.box_stands_max.max(out.stats.box_stands);
        self.hard_brakes = out.stats.hard_brakes;
        self.jam_removals = out.stats.jam_removals;
        if !f.after_warmup {
            return;
        }
        if self.names.is_empty() {
            self.names = out.phase_ns.iter().map(|p| p.0).collect();
            self.phase_us = vec![Vec::new(); self.names.len()];
        }
        for (k, p) in out.phase_ns.iter().enumerate() {
            self.phase_us[k].push(p.1 as f64 / 1000.0);
        }
        let no_routing: u64 = out
            .phase_ns
            .iter()
            // Routing: the plan jobs, the planner's refresh, the turn choices; and the worst
            // tick is not a phase.
            .filter(|p| !matches!(p.0, "routing" | "refresh" | "turns" | "route worst tick"))
            .map(|p| p.1)
            .sum();
        self.no_routing_us.push(no_routing as f64 / 1000.0);
        self.plans_waiting.push(out.stats.plans_waiting);
        self.served_per_tick.push(served as f64);
        self.wait_max_s = self.wait_max_s.max(out.stats.plan_wait_max_s);
        self.on_network.push(out.stats.vehicles_on_network);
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

fn machine() -> String {
    let cpu = std::fs::read_to_string("/proc/cpuinfo")
        .ok()
        .and_then(|s| {
            s.lines()
                .find(|l| l.starts_with("model name"))
                .map(|l| l.split(':').nth(1).unwrap_or("").trim().to_string())
        })
        .unwrap_or_else(|| "unknown CPU".to_string());
    let profile = if cfg!(debug_assertions) {
        "debug"
    } else {
        "release"
    };
    format!(
        "{cpu}, {} hardware threads; {profile} build; {}",
        std::thread::available_parallelism().map_or(0, |n| n.get()),
        std::env::consts::ARCH
    )
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let quick = args.iter().any(|a| a == "--quick");
    let out = PathBuf::from(
        args.iter()
            .position(|a| a == "--out")
            .and_then(|i| args.get(i + 1).cloned())
            .unwrap_or_else(|| "docs/m1_runs.md".into()),
    );
    let only = args
        .iter()
        .position(|a| a == "--only")
        .and_then(|i| args.get(i + 1).cloned());

    let (segments, vehicles, end_s, warm) = if quick {
        (1700, 2500, 2400.0, 900.0)
    } else {
        (7000, 10_000, 5400.0, 2400.0)
    };
    // The trip rate assumes this duration (Little's law): about the median recorded trip.
    let mean_trip_s = 1800.0;
    let t0 = Instant::now();
    let big = build(&ScenarioParams {
        target_segments: segments,
        vehicles,
        mean_trip_s,
        end_s,
        edit_at_s: Some(end_s * 0.75),
        refuse_p: 0.1,
        seed: 1,
        signal_requests: true,
    });
    let pocket = big.city.pocket.as_ref().unwrap();
    eprintln!("city and script in {:.1} s", t0.elapsed().as_secs_f64());

    let mut md = String::new();
    let _ = writeln!(md, "# Milestone 1: cost and traffic runs of the core\n");
    let _ = writeln!(
        md,
        "Generated by `cargo run --release -p traffic-core --example m1{}`. Machine: {}.\n",
        if quick { " -- --quick" } else { "" },
        machine()
    );
    let _ = writeln!(
        md,
        "City (lane 2's generator, seed 1): {} segments, {} junctions ({} signalled), {} turns, {} buildings. \
         Trips: {} over {:.0} s (Little's law for {vehicles} vehicles at {mean_trip_s:.0} s each), \
         10 % of hand-overs refused, pedestrian calls, seat changes, a road edit at {:.0} s. \
         Frames: fastest setting, 30 fps, 8 simulated s per frame. Times are after {warm:.0} s of warm-up.\n",
        big.scenario.network.segments.len(),
        big.scenario.network.junctions.len(),
        big.scenario.network.junctions.iter().filter(|j| j.signal.is_some()).count(),
        big.scenario.network.junctions.iter().map(|j| j.turns.len()).sum::<usize>(),
        big.scenario.network.buildings.len(),
        big.scenario.script.trips.len(),
        end_s,
        end_s * 0.75,
    );

    let mut cost = String::from(
        "| rules | tick s | threads | ticks/frame | vehicles on net p50 / max | step ms per frame p50 / p95 / p99 / max | allocations after warm-up | wall s |\n|---|---|---|---|---|---|---|---|\n",
    );
    let mut phases = String::new();
    let mut routing = String::from(
        "| rules | tick s | threads | routing µs per tick p50 / p95 / p99 | jobs served per frame p50 / p95 / max | jobs waiting at frame end p50 / p95 / max | longest wait of a job s |\n|---|---|---|---|---|---|---|\n",
    );
    let mut traffic = String::new();

    let list = |name: &str, default: &str| -> Vec<String> {
        args.iter()
            .position(|a| a == name)
            .and_then(|i| args.get(i + 1).cloned())
            .unwrap_or_else(|| default.to_string())
            .split(',')
            .map(str::to_string)
            .collect()
    };
    let rule_sets = list("--rules", "actuated,pressure");
    let signal = args
        .iter()
        .position(|a| a == "--signal")
        .and_then(|i| args.get(i + 1).cloned());
    let ticks: Vec<f64> = list("--ticks", "0.5,1,2")
        .iter()
        .map(|t| t.parse().unwrap())
        .collect();
    let thread_counts: Vec<usize> = list("--threads", "1,4")
        .iter()
        .map(|t| t.parse().unwrap())
        .collect();
    for rules_name in rule_sets.iter().map(String::as_str) {
        for &tick in &ticks {
            for &threads in &thread_counts {
                let key = format!("{rules_name}:{tick}:{threads}");
                if only.as_ref().is_some_and(|o| *o != key) {
                    continue;
                }
                let mut rules = match rules_name {
                    "standin" => Rules::standin(),
                    "actuated" => Rules::lane3(SignalKind::Actuated),
                    "tables" => Rules::lane3_tables(SignalKind::Actuated),
                    _ => Rules::lane3(SignalKind::Pressure),
                };
                // `--signal maxg=450,allred=0,gap=10,ming=32,yellow=30,yclear=10` (lane 3's S1).
                let mut timing = SignalTiming::default();
                let mut p = StepParams::default();
                if let Some(sw) = signal.as_deref() {
                    for kv in sw.split(',').filter(|x| !x.is_empty()) {
                        let (k, v) = kv.split_once('=').expect("--signal k=v,...");
                        let v: f32 = v.parse().expect("--signal value");
                        match k {
                            "maxg" => timing.max_green_s = v,
                            "ming" => timing.min_green_s = v,
                            "allred" => timing.all_red_s = v,
                            "yellow" => timing.yellow_s = v,
                            "gap" => timing.gap_s = v,
                            "yclear" => {
                                p.yellow_entry = true;
                                p.yellow_clear_s = v;
                            }
                            _ => panic!("--signal: unknown {k}"),
                        }
                    }
                    rules.signals = if rules_name == "pressure" {
                        Box::new(Pressure {
                            params: PressureParams {
                                timing,
                                ..PressureParams::default()
                            },
                        })
                    } else {
                        Box::new(Actuated {
                            params: ActuatedParams { timing },
                        })
                    };
                }
                let mut step = Core::with_params(
                    Config {
                        tick_s: tick,
                        threads,
                        max_vehicles: (vehicles as usize * 4).max(16_384),
                        seed: 1,
                        ..Config::default()
                    },
                    p,
                    rules,
                );
                let mut checker = Checker::default();
                let mut m = Measures::new(big.scenario.script.trips.len());
                let mut pt = PocketTrace::new(
                    pocket.upstream_segment,
                    pocket.pocket_segment,
                    dir(pocket.dir),
                    pocket.signal_junction,
                );
                let mut co = CostObs::default();
                let opts = RunOpts {
                    warmup_s: warm,
                    gate_allocs: true,
                    ..RunOpts::new(Schedule::FastestAt { fps: 30.0 })
                };
                let t1 = Instant::now();
                let r = run(
                    &mut step,
                    &big.scenario,
                    &opts,
                    &mut [&mut checker, &mut m, &mut pt, &mut co],
                );
                let wall = t1.elapsed().as_secs_f64();
                let fp = r.timer.frame_pcts();
                let tpf = (8.0 / tick).round();
                let allocs: u64 = r.gate.per_call.iter().sum();
                let allocs_s = if allocs == 0 {
                    "0".to_string()
                } else {
                    CALL_KINDS
                        .iter()
                        .zip(r.gate.per_call)
                        .filter(|x| x.1 > 0)
                        .map(|(k, n)| format!("{k} {n}"))
                        .collect::<Vec<_>>()
                        .join(", ")
                };
                let onv: Vec<f64> = co.on_network.iter().map(|&x| x as f64).collect();
                let on = pcts(&onv);
                let _ = writeln!(
                    cost,
                    "| {rules_name} | {tick} | {threads} | {tpf} | {:.0} / {:.0} | {:.2} / {:.2} / {:.2} / {:.2} | {allocs_s} | {wall:.0} |",
                    on[0],
                    on[3],
                    fp.p50 / 1000.0,
                    fp.p95 / 1000.0,
                    fp.p99 / 1000.0,
                    fp.max / 1000.0
                );
                // Phases: ms per frame p50 / p95 / p99.
                if phases.is_empty() {
                    phases.push_str("| rules | tick s | threads | without routing |");
                    for n in &co.names {
                        let _ = write!(phases, " {n} |");
                    }
                    phases.push_str("\n|---|---|---|---|");
                    for _ in &co.names {
                        phases.push_str("---|");
                    }
                    phases.push('\n');
                }
                let nr = pcts(&co.no_routing_us);
                let _ = write!(
                    phases,
                    "| {rules_name} | {tick} | {threads} | {:.2} / {:.2} / {:.2} |",
                    nr[0] / 1000.0,
                    nr[1] / 1000.0,
                    nr[2] / 1000.0
                );
                for v in &co.phase_us {
                    let p = pcts(v);
                    let _ = write!(
                        phases,
                        " {:.2} / {:.2} / {:.2} |",
                        p[0] / 1000.0,
                        p[1] / 1000.0,
                        p[2] / 1000.0
                    );
                }
                phases.push('\n');
                let ri = co.names.iter().position(|&n| n == "routing").unwrap_or(0);
                let per_tick: Vec<f64> = co.phase_us[ri].iter().map(|x| x / tpf).collect();
                let rp = pcts(&per_tick);
                let sp = pcts(&co.served_per_tick);
                let wv: Vec<f64> = co.plans_waiting.iter().map(|&x| x as f64).collect();
                let wp = pcts(&wv);
                let _ = writeln!(
                    routing,
                    "| {rules_name} | {tick} | {threads} | {:.0} / {:.0} / {:.0} | {:.0} / {:.0} / {:.0} | {:.0} / {:.0} / {:.0} | {:.0} |",
                    rp[0], rp[1], rp[2], sp[0], sp[1], sp[3], wp[0], wp[1], wp[3], co.wait_max_s
                );
                // Traffic.
                let (created, road) = m.durations(&big.scenario.script.created_at);
                let pc = |v: &[f64], q| {
                    percentile_sorted(v, q).map_or("-".into(), |x| format!("{x:.0}"))
                };
                let _ = writeln!(
                    traffic,
                    "\n### {rules_name}, tick {tick} s, {threads} thread(s)\n"
                );
                let _ = writeln!(traffic, "| measure | value |\n|---|---|");
                let n_trips = big.scenario.script.trips.len();
                let _ = writeln!(
                    traffic,
                    "| trips created / finished ({:.1} %) / cancelled {:?} (no route, no seat, no origin, edit, refused) | {} / {} / {} |",
                    100.0 * m.delivered as f64 / n_trips as f64,
                    m.cancelled,
                    n_trips,
                    m.delivered,
                    m.cancelled_total()
                );
                let _ = writeln!(traffic, "| hand-overs refused | {} |", m.refused);
                let _ = writeln!(
                    traffic,
                    "| waiting at origin at the end / never on the network | {} / {} |",
                    m.last_waiting,
                    m.never_on_network()
                );
                let _ = writeln!(
                    traffic,
                    "| duration on the network, s: p25 / p50 / p75 / p90 / p99 | {} / {} / {} / {} / {} |",
                    pc(&road, 25.0),
                    pc(&road, 50.0),
                    pc(&road, 75.0),
                    pc(&road, 90.0),
                    pc(&road, 99.0)
                );
                let _ = writeln!(
                    traffic,
                    "| duration from creation, s: p50 / p90 | {} / {} |",
                    pc(&created, 50.0),
                    pc(&created, 90.0)
                );
                let _ = writeln!(
                    traffic,
                    "| vehicles that stood > 5 min / longest stand | {} / {:.0} s |",
                    m.standing_over_limit, m.max_standing_s
                );
                let _ = writeln!(
                    traffic,
                    "| jam re-routes / wrong-lane re-plans / relaunched by the edit / jam removals | {} / {} / {} / {} |",
                    r.stats.reroutes, r.stats.replans_wrong_lane, m.relaunched_by_edit, co.jam_removals
                );
                let _ = writeln!(
                    traffic,
                    "| safety: overlap and list checks / most vehicles standing in a box > 5 min at once / ticks with a brake harder than the type allows | {} / {} / {} |",
                    if checker.total() == 0 {
                        format!("none in {} frames", checker.frames)
                    } else {
                        KINDS
                            .iter()
                            .zip(checker.counts)
                            .filter(|x| x.1 > 0)
                            .map(|(k, n)| format!("{k}: {n}"))
                            .collect::<Vec<_>>()
                            .join(", ")
                    },
                    co.box_stands_max,
                    co.hard_brakes
                );
                let _ = writeln!(
                    traffic,
                    "| host checks (book, seats over free, double ends, seat order) | {:?} |",
                    r.checks
                );
                let _ = writeln!(
                    traffic,
                    "| pocket corridor: green lost with the last car before the pocket standing / pocket full | {:.0} s / {:.0} s |",
                    pt.blocked_green_s, pt.pocket_full_s
                );
                // Whether the corridor carries traffic at all (frames with a vehicle on it;
                // the pocket lane's vehicles at a frame, most).
                let used = pt.rows.iter().filter(|r| !r.vehicles.is_empty()).count();
                let in_pocket = pt
                    .rows
                    .iter()
                    .map(|r| r.vehicles.iter().filter(|v| v.1 == 'P' && v.2 == 0).count())
                    .max()
                    .unwrap_or(0);
                let _ = writeln!(
                    traffic,
                    "| pocket corridor: frames with a vehicle on it / of all; most in the pocket lane at once | {used} / {} ; {in_pocket} |",
                    pt.rows.len()
                );
                let _ = writeln!(traffic, "\n| busiest signal | crossings | greens | vehicles per green mean | p50 | crossings on red |\n|---|---|---|---|---|---|");
                for (j, n, g, mean, p50, red) in m.busiest_signals(5) {
                    let _ = writeln!(traffic, "| {j} | {n} | {g} | {mean:.2} | {p50} | {red} |");
                }
                let st = r.stats;
                eprintln!(
                    "SAFETY {key}: red {} (by edit {}) yellow {} box_blocked_ticks {} hard {} (after edit {}) line_clamps {} given_back {} slept {:.1} % checker {:?}",
                    st.red_crossings, st.red_crossings_by_edit, st.yellow_crossings, st.box_blocked_ticks, st.hard_brakes, st.hard_brakes_after_edit,
                    st.line_clamps, st.grants_given_back, 100.0 * st.slept as f64 / st.driven.max(1) as f64,
                    KINDS.iter().zip(checker.counts).filter(|x| x.1 > 0).collect::<Vec<_>>()
                );
                for v in checker.examples.iter().take(5) {
                    eprintln!("{key}: violation {v:?}");
                }
                eprintln!(
                    "{key}: frame ms p50 {:.2} p95 {:.2} p99 {:.2}; without routing p50 {:.2} p95 {:.2} p99 {:.2}; on net {:.0}; delivered {}; checks {}; allocs {allocs}; wall {wall:.0} s; given back {}; hard brakes {}; red {}",
                    fp.p50 / 1000.0,
                    fp.p95 / 1000.0,
                    fp.p99 / 1000.0,
                    pcts(&co.no_routing_us)[0] / 1000.0,
                    pcts(&co.no_routing_us)[1] / 1000.0,
                    pcts(&co.no_routing_us)[2] / 1000.0,
                    on[0],
                    m.delivered,
                    checker.total(),
                    r.stats.grants_given_back,
                    r.stats.hard_brakes,
                    m.busiest_signals(1000).iter().map(|x| x.5).sum::<u64>()
                );
            }
        }
    }
    let _ = writeln!(md, "## Cost per frame\n\n{cost}");
    let _ = writeln!(
        md,
        "## Phases, ms per frame (p50 / p95 / p99)\n\nWall-clock time per phase of the step inside the call; `routing` is the plan jobs (seat choice and route search, parallel), `following` the compute phase of the vehicles (parallel), `commit` the serial commit, `junctions` the grants, `signals` the controllers and the cost refresh, `lists` the per-lane lists, `poses` the poses and the output.\n\n{phases}"
    );
    let _ = writeln!(
        md,
        "## Routing\n\nA job is one seat choice and route search. The budget is {} jobs per tick, first come first served; `jobs waiting` is what the budget left for later ticks.\n\n{routing}",
        traffic_core::StepParams::default().plan_budget
    );
    let _ = writeln!(md, "## Traffic\n{traffic}");
    std::fs::write(&out, md).expect("write the report");
    println!("wrote {}", out.display());
}
