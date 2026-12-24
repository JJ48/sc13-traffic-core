//! The bench's frame-independence and determinism comparisons (lane 2's instruments) on the
//! core, on a synthetic city with a road edit. CONTRACT 8.1: the state at every tick
//! boundary must be bit-identical whatever the frames. The reference's 0.25 s frames show
//! every tick boundary.
//!
//! What would prove the core wrong: any difference named by `compare_runs`.

use traffic_bench::driver::{compare_runs, RunOpts};
use traffic_bench::frames::{Schedule, MAX_HITCH_S};
use traffic_bench::scenario::{build, ScenarioParams};
use traffic_contract as tc;
use traffic_core::rules::{Rules, SignalKind};
use traffic_core::{Config, Core};

const RULES: [&str; 4] = ["standin", "actuated", "pressure", "tables"];

fn rules(name: &str) -> Rules {
    match name {
        "standin" => Rules::standin(),
        "actuated" => Rules::lane3(SignalKind::Actuated),
        "tables" => Rules::lane3_tables(SignalKind::Actuated),
        _ => Rules::lane3(SignalKind::Pressure),
    }
}

fn maker(r: &'static str, tick_s: f64, threads: usize) -> impl FnMut() -> Box<dyn tc::TrafficStep> {
    move || {
        Box::new(Core::new(
            Config {
                tick_s,
                threads,
                max_vehicles: 4096,
                seed: 7,
                ..Config::default()
            },
            rules(r),
        )) as Box<dyn tc::TrafficStep>
    }
}

fn schedules() -> Vec<Schedule> {
    let mut v = Schedule::STANDARD.to_vec();
    v.push(Schedule::Hitchy {
        base: 8.0,
        p: 0.1,
        max: MAX_HITCH_S,
    });
    v.push(Schedule::Jitter {
        lo: 0.3,
        hi: MAX_HITCH_S,
    });
    v
}

#[test]
fn bench_frame_independence() {
    let b = build(&ScenarioParams {
        signal_requests: false,
        ..ScenarioParams::small(3)
    });
    for (r, tick) in RULES.iter().flat_map(|r| [0.5, 1.0, 2.0].map(|t| (*r, t))) {
        for s in schedules() {
            let c = compare_runs(
                &b.scenario,
                &mut maker(r, tick, 1),
                &RunOpts::new(Schedule::Fixed(0.25)),
                &mut maker(r, tick, 1),
                &RunOpts::new(s),
            );
            println!("{r} tick {tick} {:<40} {}", s.name(), c.describe());
            assert!(
                c.is_same(),
                "{r} tick {tick}, {}: {}",
                s.name(),
                c.describe()
            );
            assert!(c.diff.common >= 50, "too few common ticks: {:?}", c.diff);
        }
    }
}

#[test]
fn bench_determinism_runs_and_threads() {
    let b = build(&ScenarioParams::small(5));
    let o = RunOpts::new(Schedule::Hitchy {
        base: 8.0,
        p: 0.1,
        max: MAX_HITCH_S,
    });
    for (r, tick) in RULES.iter().flat_map(|r| [1.0, 2.0].map(|t| (*r, t))) {
        let c = compare_runs(
            &b.scenario,
            &mut maker(r, tick, 1),
            &o,
            &mut maker(r, tick, 1),
            &o,
        );
        assert!(c.is_same(), "{r} tick {tick} twice: {}", c.describe());
        let c = compare_runs(
            &b.scenario,
            &mut maker(r, tick, 1),
            &o,
            &mut maker(r, tick, 4),
            &o,
        );
        assert!(
            c.is_same(),
            "{r} tick {tick} 1 vs 4 threads: {}",
            c.describe()
        );
        println!("{r} tick {tick}: {}", c.describe());
    }
}
