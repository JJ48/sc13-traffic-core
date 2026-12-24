//! Replays a day of the test city and prints one trip's state inside the core at chosen
//! times (the vehicle that stood all day in lane 2's runs: trip 18 on baseline_a).
//!
//! usage: cargo run --release -p traffic-core --example stander -- [--day baseline_a]
//!        [--trip 18] [--rules actuated] [--tick 2] [--at 21700,22000,25000]
//!        [--dir data-v0.1] [--segment 192] [--buildings 40,110]

use std::path::Path;

use traffic_bench::driver::{run, Frame, Observer, RunOpts, Scenario};
use traffic_bench::frames::Schedule;
use traffic_bench::loader::{load_with, LoadOpts};
use traffic_contract as tc;
use traffic_core::rules::{Rules, SignalKind};
use traffic_core::{Config, Core};

fn arg(args: &[String], k: &str, d: &str) -> String {
    args.iter()
        .position(|a| a == k)
        .and_then(|i| args.get(i + 1).cloned())
        .unwrap_or_else(|| d.to_string())
}

struct Nothing;
impl Observer for Nothing {
    fn frame(&mut self, _f: &Frame, _out: &tc::StepOutput) {}
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let day_name = arg(&args, "--day", "baseline_a");
    let trip: u32 = arg(&args, "--trip", "18").parse().unwrap();
    let rules = arg(&args, "--rules", "actuated");
    let tick: f64 = arg(&args, "--tick", "2").parse().unwrap();
    let at: Vec<f64> = arg(&args, "--at", "21700,22000,25000")
        .split(',')
        .map(|x| x.parse().unwrap())
        .collect();
    let opts = LoadOpts {
        type_seed: arg(&args, "--type-seed", "0").parse().unwrap(),
        ..LoadOpts::default()
    };
    let dir = arg(&args, "--dir", "data-v0.1");
    let data = load_with(Path::new(&dir), &opts).expect("load");
    let day = data.days.iter().find(|d| d.name == day_name).expect("day");
    let make = || {
        Core::new(
            Config {
                tick_s: tick,
                threads: 4,
                max_vehicles: 40_000,
                seed: 1,
                ..Default::default()
            },
            if rules == "pressure" {
                Rules::lane3(SignalKind::Pressure)
            } else {
                Rules::lane3(SignalKind::Actuated)
            },
        )
    };
    // Each stop is a run of the same day from the start to that time (the runs are
    // deterministic, so each reaches the same state as one long run would).
    for &end_s in &at {
        let mut script = day.script.clone();
        script.inputs.retain(|(t, _)| t.as_secs_f64() < end_s);
        let sc = Scenario {
            network: data.network.clone(),
            edit: None,
            script,
            end_s,
            refuse_p: 0.0,
            host_seed: 1,
        };
        let mut step = make();
        run(
            &mut step,
            &sc,
            &RunOpts::new(Schedule::FastestAt { fps: 30.0 }),
            &mut [&mut Nothing],
        );
        let seg = arg(&args, "--segment", "");
        let bld = arg(&args, "--buildings", "");
        let text = if !bld.is_empty() {
            bld.split(',')
                .map(|b| step.debug_building(b.parse().unwrap()))
                .collect::<String>()
        } else if seg.is_empty() {
            step.debug_trip(trip)
        } else {
            step.debug_segment(seg.parse().unwrap())
        };
        println!("==== {day_name} {rules} {tick} s, at {end_s} s\n{text}");
    }
}
