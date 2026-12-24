//! E6: replays a vector (`traffic_contract::vectors`) on this core alone and times each
//! phase per frame. Every frame's hand-back digest and the checks must equal the vector's
//! (exit 1 if not): a cost change that changes behaviour fails here.
//!
//! usage: cargo run --release -p traffic-core --example e6_replay -- FILE [--threads N]
//!        [--whole] [--frames N]
//!
//! By default the frame is driven in three phases (`frame_ticks_left`, then per tick
//! `tick_decide`, `tick_move`, `tick_commit`), as `e1_embedded --driver phases`; `--whole`
//! drives it with `advance`. `--frames N` stops after N frames (with `--frames 1`, a run's
//! instructions are the network's build and the take-over: the rest is the frames').
//! Frames from the second on are timed (the first holds the take-over from the record).
use std::time::Instant;

use traffic_contract::embedded::{EmbeddedStep, Handback, VehicleSpeed};
use traffic_contract::vectors::{self, Vector};
use traffic_contract::SimDuration;
use traffic_core::rules::{Rules, SignalKind};
use traffic_core::{Config, Core, StepParams};

fn arg(args: &[String], k: &str) -> Option<String> {
    args.iter()
        .position(|a| a == k)
        .and_then(|i| args.get(i + 1).cloned())
}

fn pct(v: &mut [f64]) -> String {
    if v.is_empty() {
        return "-".into();
    }
    v.sort_by(|a, b| a.total_cmp(b));
    let q = |p: f64| v[((v.len() - 1) as f64 * p).round() as usize];
    format!("{:.2} / {:.2} / {:.2}", q(0.5), q(0.95), q(0.99))
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let path = args.get(1).expect("a vector file");
    let threads: usize = arg(&args, "--threads").map_or(1, |x| x.parse().unwrap());
    let whole = args.iter().any(|a| a == "--whole");
    let v: Vector = vectors::read(&std::fs::read(path).unwrap()).unwrap();
    let nframes: usize = arg(&args, "--frames").map_or(v.frames.len(), |x| x.parse().unwrap());
    assert_eq!(v.rules, "lane3-pressure");
    let mut c = Core::with_params(
        Config {
            tick_s: v.tick_us as f64 / 1e6,
            threads,
            max_vehicles: v.max_vehicles as usize,
            seed: v.seed,
            ..Config::default()
        },
        StepParams::default(),
        Rules::lane3(SignalKind::Pressure),
    );
    c.set_hold_arrivals(v.hold_arrivals != 0);
    c.build_embedded(&v.network, &v.lengths);
    // `--classes PATH` (E10 step 1): the classes of the vehicle-ticks, to PATH.
    let classes_path = arg(&args, "--classes");
    if classes_path.is_some() {
        c.enable_classes();
    }
    let tick_us = v.tick_us;
    let mut hb: Vec<Handback> = Vec::with_capacity(v.max_vehicles as usize);
    // Per timed frame, ms: all, begin_frame, puts, decide, move, commit.
    let mut t: [Vec<f64>; 8] = Default::default();
    let mut speeds: Vec<VehicleSpeed> = Vec::with_capacity(v.max_vehicles as usize);
    let mut veh = Vec::new();
    let mut checks = v.checks.iter().peekable();
    let ms = |i: Instant| i.elapsed().as_nanos() as f64 / 1e6;
    let mut acc = 0u64;
    for (k, f) in v.frames.iter().take(nframes).enumerate() {
        let t0 = Instant::now();
        if let Some(to) = &f.take_over {
            c.take_over(to.clock, &to.vehicles);
        }
        c.begin_frame(&f.lights, &f.routes);
        for &trip in &f.arrivals_taken {
            c.arrival_taken(trip);
        }
        let b = ms(t0);
        let tp = Instant::now();
        for p in &f.puts {
            let _ = c.put(p);
        }
        let pu = ms(tp);
        let (mut d, mut m, mut co) = (0.0, 0.0, 0.0);
        if whole {
            let ta = Instant::now();
            c.advance(SimDuration(f.advance_us));
            co = ms(ta);
        } else {
            acc += f.advance_us;
            let n = acc / tick_us;
            acc -= n * tick_us;
            c.frame_ticks_left(n as u32);
            for _ in 0..n {
                let ti = Instant::now();
                c.tick_decide();
                d += ms(ti);
                let ti = Instant::now();
                c.tick_move();
                m += ms(ti);
                let ti = Instant::now();
                c.tick_commit();
                co += ms(ti);
            }
        }
        let all = ms(t0);
        // E8 part 2's cost: the speeds alone at a piece's end, then the whole hand-back.
        let ts = Instant::now();
        speeds.clear();
        c.speeds(&mut speeds);
        let sp = ms(ts);
        let th = Instant::now();
        hb.clear();
        c.handback(&mut hb);
        let hbt = ms(th);
        let dg = vectors::handback_digest(&hb);
        if dg != f.handback_digest {
            eprintln!(
                "{}: frame {} (1-based): digest {dg:016x}, expected {:016x}",
                v.name,
                k + 1,
                f.handback_digest
            );
            std::process::exit(1);
        }
        while let Some(ch) = checks.next_if(|ch| ch.after_frame as usize == k + 1) {
            if ch.handback != hb || ch.reports.as_slice() != c.reports() {
                eprintln!("{}: the check after frame {} differs", v.name, k + 1);
                std::process::exit(1);
            }
        }
        if k > 0 {
            for (x, y) in t.iter_mut().zip([all, b, pu, d, m, co, sp, hbt]) {
                x.push(y);
            }
            veh.push(hb.len() as f64);
        }
    }
    let n = veh.len();
    println!(
        "{}: {} frames replayed, every digest equal; {} timed, {} threads, {}; vehicles p50 {}",
        v.name,
        nframes.min(v.frames.len()),
        n,
        threads,
        if whole { "advance" } else { "three phases" },
        pct(&mut veh.clone()).split(" / ").next().unwrap_or("-")
    );
    for (name, x) in [
        "all",
        "begin_frame",
        "puts",
        "decide",
        "move",
        "commit",
        "speeds only",
        "handback",
    ]
    .iter()
    .zip(t.iter_mut())
    {
        println!("  {name:12} ms p50 / p95 / p99: {}", pct(x));
    }
    if let Some(p) = &classes_path {
        c.classes.finish();
        let title = format!("{}, {} threads", v.name, threads);
        std::fs::write(p, c.classes.report(&title)).expect("write --classes");
    }
    // The per-lane passes' size: lanes, and those with a vehicle at the end.
    let off = &c.lists.lane_off;
    let used = off.windows(2).filter(|w| w[1] > w[0]).count();
    println!(
        "  lanes {}, with a vehicle at the end {used}",
        off.len().saturating_sub(1)
    );
}
