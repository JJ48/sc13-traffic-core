//! E1: one day of the test city in the embedded mode (CONTRACT 12), driven by the mock host
//! of `e1/host.rs`.
//!
//! usage: cargo run --release -p traffic-bench --example e1_embedded -- [--dir data-v0.4]
//!        [--day baseline_a] [--threads 4]
//!        [--driver ticks|split|phases|phases-start|phases-between] [--split 4] [--hours H]
//!        [--rt-every 1] [--rt-mode cache|record|fresh] [--green S] [--frame 8] [--out FILE]
//!
//! Frames of 8 s (the fastest setting at 30 fps), ticks of 2 s, the pressure rules. With
//! `--rt-every N` (0: off), at every N-th frame boundary the round trip of 12.3 and 18.2:
//!
//! - `cache` (the contract's mode): core A takes over its own hand-back records (the cache
//!   hits); core B never takes over. Export, import, export must be bit-identical, and A's
//!   frames must equal B's at every frame.
//! - `record` (both cores without the cache, every frame from the record alone): B takes the
//!   vehicles over from A's records; export, import, export and the next frame must be
//!   identical.
//! - `fresh`: A keeps its cache; B, emptied, takes the vehicles from A's records alone (18.10's
//!   conservative rear). Export, import, export must be identical; the next frame is expected
//!   to differ: by how much, and the overlaps in it.

use std::collections::HashMap;
use std::fmt::Write as _;
use std::time::Instant;

use traffic_bench::loader::{load_with, LoadOpts};
use traffic_bench::scenario::{build, ScenarioParams};
use traffic_bench::trips::Input;
use traffic_contract::embedded::{Clock, EmbeddedStep, Handback, Relocated, VehicleImport};
use traffic_contract::{Place, TrafficStep};
use traffic_core::rules::actuated::{Actuated, ActuatedParams};
use traffic_core::rules::signal_core::SignalTiming;
use traffic_core::rules::{Rules, SignalKind};
use traffic_core::{Config, Core, StepParams};

#[path = "e1/host.rs"]
mod host;
use host::{hb_digest, run_frame, Drive, EmbHost, FrameIn, FrameOut, HostDay, Replay};

fn arg(args: &[String], k: &str) -> Option<String> {
    args.iter()
        .position(|a| a == k)
        .and_then(|i| args.get(i + 1).cloned())
}

fn lin(sorted: &[f64], p: f64) -> f64 {
    if sorted.is_empty() {
        return f64::NAN;
    }
    let x = p / 100.0 * (sorted.len() - 1) as f64;
    let (i, f) = (x.floor() as usize, x - x.floor());
    let j = (i + 1).min(sorted.len() - 1);
    sorted[i] + (sorted[j] - sorted[i]) * f
}

/// A road lane (0, segment, direction, lane) or a box (1, junction, turn, 0).
type LaneKey = (u8, u32, u32, u8);

/// Pairs on one lane (or box) closer than a length (front of the one behind past the rear
/// of the one ahead by more than 1 mm), from the hand-back records alone; without the
/// vehicles the step exempts (18.12: the host put them overlapping, not clear since).
fn overlaps(
    hb: &[Handback],
    len_of: &dyn Fn(&Handback) -> f32,
    exempt: &dyn Fn(&Handback) -> bool,
) -> usize {
    let mut by: HashMap<LaneKey, Vec<(f32, f32)>> = HashMap::new();
    for h in hb.iter().filter(|h| !exempt(h)) {
        let (key, s) = match h.place {
            Place::Road {
                segment,
                direction,
                lane,
                offset_m,
            } => ((0, segment, direction.index() as u32, lane), offset_m),
            Place::Box {
                junction,
                turn,
                offset_m,
            } => ((1, junction, turn, 0), offset_m),
            _ => continue,
        };
        by.entry(key).or_default().push((s, len_of(h)));
    }
    let mut n = 0;
    for v in by.values_mut() {
        v.sort_by(|a, b| b.0.total_cmp(&a.0));
        for w in v.windows(2) {
            if w[0].0 - w[0].1 - w[1].0 < -1e-3 {
                n += 1;
            }
        }
    }
    n
}

fn same_hb(a: &[Handback], b: &[Handback]) -> bool {
    a.len() == b.len() && hb_digest(a) == hb_digest(b) && a == b
}

/// `--off a,b,...`: I2's defaults turned off (CONTRACT 22, 19.9), to see which act here.
static PARAMS: std::sync::OnceLock<StepParams> = std::sync::OnceLock::new();
/// `--seed N`: the core's seed and the salt of `--replace`'s choice (default 1).
static SEED: std::sync::OnceLock<u64> = std::sync::OnceLock::new();
/// `--own-signals` (E18, CONTRACT 23.31): the junctions whose lights are the step's own (every
/// junction the host may give, `host::own_signal_junctions`), with the full mode's default
/// rule; the host reads the two groups after every frame. Off: the host's lights, as before.
static OWN: std::sync::OnceLock<Vec<u32>> = std::sync::OnceLock::new();
/// `--signal maxg=..,yellow=..,allred=..,gap=..,ming=..` (with `--own-signals` only): the
/// actuated controller's timing against its defaults, as in m3_lots (a bench switch).
static TIMING: std::sync::OnceLock<SignalTiming> = std::sync::OnceLock::new();
// `--tick-times` (the step's speed): the wall time of each tick inside `advance`, from
// the call's start (the gate) or the last tick's end to this tick's end (the tick hook).
static TICK_MARK: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
static TICK_ON: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

fn params_off(list: &str) -> StepParams {
    let mut p = StepParams::default();
    for x in list.split(',').filter(|x| !x.is_empty()) {
        match x {
            "merge_exact" => p.merge_exact = false,
            "free_accel" => p.free_accel = false,
            "join_chain" => p.join_chain = false,
            "start_as_given" => p.start_as_given = false,
            "chain_calls_all" => p.chain_calls_all = false,
            "join_room" => p.join_room = false,
            "stand_law" => p.stand_law = false,
            "join_turn" => p.join_turn = false,
            "stop_short_lane" => p.stop_short_lane = false,
            "held_back_give_back" => p.held_back_give_back = false,
            "signal_coupling" => p.signal_coupling = false,
            "right_turn_on_red" => p.right_turn_on_red = false,
            _ => panic!("--off: unknown {x}"),
        }
    }
    p
}

fn new_core(net: &traffic_contract::Network, host: &EmbHost, threads: usize) -> Core {
    let p = PARAMS.get().cloned().unwrap_or_default();
    let mut cfg = Config {
        tick_s: 2.0,
        threads,
        max_vehicles: 40_000,
        seed: SEED.get().copied().unwrap_or(1),
        ..Default::default()
    };
    // As in m3_lots: 22.1's lot joins of any length go with `join_chain`.
    cfg.net.lot_min_lane_m = if p.join_chain { 0.0 } else { 15.0 };
    let own = OWN.get().map_or(&[][..], |v| &v[..]);
    let kind = if own.is_empty() {
        SignalKind::Pressure
    } else {
        SignalKind::default()
    };
    let mut r = Rules::lane3(kind);
    if let Some(&timing) = TIMING.get() {
        r.signals = Box::new(Actuated {
            params: ActuatedParams { timing },
        });
    }
    let mut c = Core::with_params(cfg, p, r);
    c.set_own_signals(own);
    // E19 (`--own-routes`, CONTRACT 23.32 (h)): the step's own routes, a record of 12.
    c.set_own_routes(if host.own_routes { 12 } else { 0 });
    // E20 (`--no-hold`, CONTRACT 23.34): the arrivals held until the host takes them.
    // `HOST_OVERLAP_REAR=0`: the follower behind a host-made overlap keeps its gap to its
    // leader's rear alone, as before 2026-12-08 (for the count before the fix).
    if std::env::var("HOST_OVERLAP_REAR").is_ok_and(|x| x == "0") {
        c.p.host_overlap_rear = false;
    }
    c.set_hold_arrivals(host.hold_arrivals);
    c.build_embedded(net, &host.lane_lengths());
    c
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    if let Some(x) = arg(&args, "--off") {
        let _ = PARAMS.set(params_off(&x));
    }
    let seed: u64 = arg(&args, "--seed").map_or(1, |x| x.parse().unwrap());
    let _ = SEED.set(seed);
    if let Some(sw) = arg(&args, "--signal") {
        assert!(
            args.iter().any(|x| x == "--own-signals"),
            "--signal needs --own-signals"
        );
        let mut timing = ActuatedParams::default().timing;
        for kv in sw.split(',').filter(|x| !x.is_empty()) {
            let (k, v) = kv.split_once('=').expect("--signal k=v,...");
            let v: f32 = v.parse().expect("--signal value");
            match k {
                "maxg" => timing.max_green_s = v,
                "ming" => timing.min_green_s = v,
                "allred" => timing.all_red_s = v,
                "yellow" => timing.yellow_s = v,
                "gap" => timing.gap_s = v,
                _ => panic!("--signal: unknown {k}"),
            }
        }
        let _ = TIMING.set(timing);
    }
    let dir = std::path::PathBuf::from(arg(&args, "--dir").unwrap_or_else(|| "data-v0.4".into()));
    let day_name = arg(&args, "--day").unwrap_or_else(|| "baseline_a".into());
    let threads: usize = arg(&args, "--threads").map_or(4, |x| x.parse().unwrap());
    let split: u32 = arg(&args, "--split").map_or(4, |x| x.parse().unwrap());
    let drive = match arg(&args, "--driver").as_deref() {
        Some("split") => Drive::Split(split),
        Some("phases") => Drive::Phases {
            each_tick: true,
            between: false,
        },
        Some("phases-start") => Drive::Phases {
            each_tick: false,
            between: false,
        },
        Some("phases-between") => Drive::Phases {
            each_tick: true,
            between: true,
        },
        _ => Drive::Ticks,
    };
    let rt_every: u64 = arg(&args, "--rt-every").map_or(1, |x| x.parse().unwrap());
    let rt_mode = arg(&args, "--rt-mode").unwrap_or_else(|| "cache".into());
    // `miss`: the driven core itself takes over every frame with its cache off, so that every
    // record misses (the host's warm-up: records from its own program, not from the step's).
    assert!(matches!(
        rt_mode.as_str(),
        "cache" | "record" | "fresh" | "miss"
    ));
    let hours: Option<f64> = arg(&args, "--hours").map(|x| x.parse().unwrap());
    let out_path = arg(&args, "--out").unwrap_or_else(|| "e1_embedded.md".into());

    // The dataset's day, or (`--city synth`) lane 2's synthetic city of milestone 1: about
    // 7,000 segments, trips for about 10,000 vehicles at once (12,500 in the full mode), 5,400 s.
    let synth = arg(&args, "--city").as_deref() == Some("synth");
    let (network, script, window, day_name) = if synth {
        let b = build(&ScenarioParams {
            target_segments: 7000,
            vehicles: 10_000,
            mean_trip_s: 1800.0,
            end_s: 5400.0,
            edit_at_s: None,
            refuse_p: 0.0,
            seed: 1,
            signal_requests: false,
        });
        (
            b.scenario.network,
            b.scenario.script,
            (0.0, 5400.0),
            "synthetic city (milestone 1, seed 1)".to_string(),
        )
    } else {
        let mut data = load_with(&dir, &LoadOpts::default()).expect("load the dataset");
        let k = data
            .days
            .iter()
            .position(|d| d.name == day_name)
            .expect("the day");
        let day = data.days.swap_remove(k);
        (data.network, day.script, day.window_s, day_name)
    };
    let net = &network;
    let (w0, w1) = window;
    let end_s = hours.map_or(w1, |h| w0 + h * 3600.0);
    let w1 = w1.min(end_s);
    // Frames from this simulated time on are timed (E2d).
    let warm_s: f64 =
        arg(&args, "--warm").map_or(if synth { 2400.0 } else { 0.0 }, |x| x.parse().unwrap());
    // `--brake-scale K` (a bench switch, as in m3_lots): every trip's braking times K.
    let mut script = script;
    if let Some(kb) = arg(&args, "--brake-scale").map(|x| x.parse::<f32>().unwrap()) {
        for t in script.trips.iter_mut() {
            t.vehicle.braking_m_s2 *= kb;
        }
        eprintln!("SCALES braking x{kb}");
    }
    let sc = &script;
    let hd = HostDay {
        trips: sc.trips.clone(),
        created_s: sc.created_at.iter().map(|x| x.as_secs_f64()).collect(),
        initial_free: sc.initial_free.clone(),
        seat_events: sc
            .inputs
            .iter()
            .filter_map(|(at, i)| match *i {
                Input::SetFreeSeats { seat_group, free } => {
                    Some((at.as_secs_f64(), seat_group, free))
                }
                _ => None,
            })
            .collect(),
    };
    let mut host = EmbHost::new(net, hd);
    if args.iter().any(|x| x == "--own-signals") {
        let _ = OWN.set(host::own_signal_junctions(net));
    }
    let mut own_sv: Vec<traffic_contract::SignalView> = Vec::new();
    let green: Option<f64> = arg(&args, "--green").map(|x| x.parse().unwrap());
    if let Some(g) = green {
        host.set_green(g);
    }
    // E3a: the host stops launching above this many vehicles on the roads (the synthetic
    // city's target of 12,500 by default, so that its cost is measured in a steady state).
    let road_cap: Option<usize> = arg(&args, "--road-cap")
        .map(|x| x.parse().unwrap())
        .or(synth.then_some(12_500))
        .filter(|&c| c > 0);
    if let Some(c) = road_cap {
        host.road_cap = c;
    }
    host.own_routes = args.iter().any(|x| x == "--own-routes");
    // E20: `--no-hold`: the arrivals leave at their report (as before E20); `--never-take P`:
    // the host never takes P % of the arrivals (by trip).
    host.hold_arrivals = !args.iter().any(|x| x == "--no-hold");
    host.never_take_pct = arg(&args, "--never-take").map_or(0, |x| x.parse().unwrap());
    // E20 `--e20-audit`: the per-frame checks of the hand-back (every vehicle's `why`); off by
    // default, so that the 23.29 cost drive counts the same bench work as before E20.
    let e20_audit = args.iter().any(|x| x == "--e20-audit");
    // `--reach X`: every stop's reach X m (-1: the step's own), a measure.
    host.reach_all = arg(&args, "--reach").map(|x| x.parse().unwrap());
    let mut a = new_core(net, &host, threads);
    let mut b = (rt_every > 0).then(|| new_core(net, &host, threads));
    if let Some(x) = arg(&args, "--own-plan-budget").map(|x| x.parse::<usize>().unwrap()) {
        a.p.own_plan_budget = x;
        if let Some(b) = b.as_mut() {
            b.p.own_plan_budget = x;
        }
    }
    // `--speed-audit` (F1, CONTRACT 24.2): the drops beyond the type's braking by cause, on the
    // driven core and on the round trip's (taken over).
    let tick_times = args.iter().any(|x| x == "--tick-times");
    let tick_base = Instant::now();
    let tick_log = std::sync::Arc::new(std::sync::Mutex::new(Vec::<u32>::with_capacity(1 << 20)));
    if tick_times {
        use std::sync::atomic::Ordering::Relaxed;
        let log = tick_log.clone();
        a.tick_hook = Some(Box::new(move |_c: &Core| {
            let now = tick_base.elapsed().as_nanos() as u64;
            let prev = TICK_MARK.swap(now, Relaxed);
            if TICK_ON.load(Relaxed) {
                log.lock().unwrap().push((now - prev) as u32);
            }
        }));
    }
    // The core's phase timers summed over the timed frames, its ticks, and the sleep counts
    // (slept, driven) at the first timed frame and at the end.
    let mut ph_sum = [0u64; 10];
    let mut ph_ticks = 0u64;
    let mut sleep0: Option<(u64, u64)> = None;
    let audit = args.iter().any(|x| x == "--speed-audit");
    if audit {
        a.enable_speed_audit();
        if let Some(b) = b.as_mut() {
            b.enable_speed_audit();
        }
    }
    if rt_mode == "record" || rt_mode == "miss" {
        a.emb_set_cache(false);
        if let Some(b) = b.as_mut() {
            b.emb_set_cache(false);
        }
    }
    let tick_us = 2_000_000u64;
    let dt: f64 = arg(&args, "--frame").map_or(8.0, |x| x.parse().unwrap());
    let frames = (end_s / dt).ceil() as u64;

    let mut fin = FrameIn::default();
    let (mut oa, mut ob) = (FrameOut::default(), FrameOut::default());
    let mut hb_prev: Vec<Handback> = Vec::new();
    let mut hb_b: Vec<Handback> = Vec::new();
    let mut imports = Vec::new();
    // Verdict counters.
    let (mut eie_frames, mut eie_bad, mut eie_first_bad) = (0u64, 0u64, None);
    let (mut rt_frames, mut rt_bad, mut rt_first_bad) = (0u64, 0u64, None);
    let mut rt_bad_what = String::new();
    // `fresh`: vehicles whose next-frame record differs from A's, and the overlaps in B's.
    let (mut fr_veh, mut fr_tot, mut fr_max, mut fr_ovl) = (0u64, 0u64, 0usize, 0u64);
    // ... of them: on another lane or box; |offset| and |speed| differences when on the same.
    let mut fr_other = 0u64;
    let (mut fr_ds, mut fr_dv): (Vec<f64>, Vec<f64>) = (Vec::new(), Vec::new());
    let (mut inv_bad, mut inv_first) = (0u64, String::new());
    let (mut ovl_frames, mut ovl_pairs) = (0u64, 0u64);
    // The host's own standing clocks (the step's are derived again at every frame start):
    // per trip, seconds standing at the same place at consecutive frame boundaries.
    let mut stand: HashMap<u32, (Place, f64)> = HashMap::new();
    // E20: per trip, its last hand-back; vehicles handed back with a speed above zero exactly
    // as in the frame before (place and speed to the bit), held at their stop and not.
    let mut hb_last: HashMap<u32, Handback> = HashMap::new();
    let (mut echo_held, mut echo_other) = (0u64, 0u64);
    // E20: vehicles held at their stop handed back moving in a frame after the one of their
    // first report (a reach above 0: still braking to the point), and at their point.
    let (mut held_moving, mut held_moving_max_s) = (0u64, 0.0f64);
    let (mut box_stand_max, mut box_stand_over, mut box_stand_frames) = (0.0f64, 0u64, 0u64);
    // The longest stand in a box: the trip, its place and the frame it was last seen standing.
    let mut box_stand_who = (u32::MAX, None::<Place>, 0u64);
    // Every box stand over 300 s: trip -> (junction, its longest, s, the frame last seen).
    let mut box_stands_long: std::collections::BTreeMap<u32, (u32, f64, u64)> = Default::default();
    // E3c: the exemptions of 18.12, per vehicle from the first boundary it is exempt at to the
    // first it is not (frames): those cleared; those that left the step exempt; and the exempt
    // vehicle-frames by state (standing on a road, moving on a road, in a box).
    let mut ex_start: HashMap<u32, u64> = HashMap::new();
    let (mut ex_cleared, mut ex_left): (Vec<f64>, Vec<f64>) = (Vec::new(), Vec::new());
    let mut ex_state = [0u64; 3];
    let mut digest = 0xcbf2_9ce4_8422_2325u64;
    let mut tick_red = [0u64; 8];
    let mut tick_hard = [0u64; 8];
    let mut tick_puts = [0u64; 8];
    let (mut puts, mut puts_ok) = (0u64, 0u64);
    let mut on_road_max = 0usize;
    let mut step_ns: Vec<u64> = Vec::with_capacity(frames as usize);
    // E2d: per timed frame (from `--warm`), the step's own calls, ns: begin_frame, the puts,
    // the hand-back, decide / move / commit summed over the frame's ticks, each tick of the
    // frame (decide + move + commit); the vehicles on the roads.
    let mut c_begin: Vec<u64> = Vec::new();
    let mut c_put: Vec<u64> = Vec::new();
    let mut c_hb: Vec<u64> = Vec::new();
    let mut c_phase: [Vec<u64>; 3] = Default::default();
    let mut c_tick: [Vec<u64>; 4] = Default::default();
    let mut c_veh: Vec<usize> = Vec::new();
    let load = || {
        std::fs::read_to_string("/proc/loadavg")
            .ok()
            .and_then(|x| {
                x.split_whitespace()
                    .next()
                    .and_then(|v| v.parse::<f64>().ok())
            })
            .unwrap_or(f64::NAN)
    };
    let load_start = load();
    let (mut load_min, mut load_max) = (load_start, load_start);
    let lens: HashMap<u32, f32> = host
        .trips()
        .iter()
        .map(|t| (t.trip.0, t.vehicle.length_m))
        .collect();
    let len_of = |h: &Handback| lens[&h.trip.0];
    // E12 (`--replace N`, `--replace-mode pair|call`): at each frame boundary the host holds
    // up to N vehicles (a third of those handed back, by trip and frame) at their place at the
    // last frame's start, by `take_off` and `put` (pair) or by `relocate` (call); the calls'
    // wall time per frame, ns, and the vehicles re-placed.
    let replace: usize = arg(&args, "--replace").map_or(0, |x| x.parse().unwrap());
    let pair = arg(&args, "--replace-mode").as_deref() == Some("pair");
    // `same`: the same vehicles each frame (a host holding them back frame after frame).
    let same = arg(&args, "--replace-mode").as_deref() == Some("same");
    let mut hb_start: Vec<Handback> = Vec::new();
    let mut recs: Vec<VehicleImport> = Vec::new();
    let (mut rp_ns, mut rp_n): (Vec<u64>, Vec<u64>) = (Vec::new(), Vec::new());
    let (mut rp_kept, mut rp_rebuilt) = (0u64, 0u64);
    // CONTRACT 23.29: per timed frame, the step's calls with the host's relocations in them.
    let mut tot_ns: Vec<u64> = Vec::new();
    let mut rp_this = 0u64;
    let wall = Instant::now();
    // `E1_TRIPS=a,b,..` and `E1_FRAMES=f0-f1`: those trips' places and the step's view of them
    // around each relocation of those frames (diagnostics).
    let tr_trips: Vec<u32> = std::env::var("E1_TRIPS")
        .map(|x| x.split(',').filter_map(|t| t.parse().ok()).collect())
        .unwrap_or_default();
    let tr_frames: (u64, u64) = std::env::var("E1_FRAMES")
        .ok()
        .and_then(|x| {
            let (a, b) = x.split_once('-')?;
            Some((a.parse().ok()?, b.parse().ok()?))
        })
        .unwrap_or((0, 0));
    let tr_on = |f: u64| f >= tr_frames.0 && f <= tr_frames.1;
    let tr_view = |a: &Core, trip: u32| -> String {
        let d = a.debug_trip(trip);
        let l0 = d.lines().next().unwrap_or("").to_string();
        let pick = |k: &str| {
            l0.find(k).map_or(String::new(), |i| {
                let r = &l0[i..];
                r[..r.find(", ").unwrap_or(r.len())].to_string()
            })
        };
        let commits = l0.find("commits: ").map_or(String::new(), |i| {
            let r = &l0[i..];
            r[..r.find(']').map_or(r.len(), |j| j + 1)].to_string()
        });
        format!(
            "{} {} {} {} {} {} {} {}",
            pick("lane: "),
            pick(" s: "),
            pick(" v: "),
            pick("flags: "),
            pick("ncommit: "),
            commits,
            pick("rear_mov: "),
            pick("stand_s: ")
        )
    };
    for f in 0..frames {
        let t = f as f64 * dt;
        if replace > 0 && f > 0 {
            recs.clear();
            for h in &hb_prev {
                if recs.len() >= replace {
                    break;
                }
                if !(u64::from(h.trip.0.wrapping_mul(2_654_435_761))
                    + if same { 0 } else { f }
                    + seed
                    - 1)
                .is_multiple_of(3)
                {
                    continue;
                }
                if let Ok(k) = hb_start.binary_search_by_key(&h.trip.0, |x| x.trip.0) {
                    let r = host.import_of(&hb_start[k]);
                    if r.key.stamp != 0 {
                        recs.push(r);
                    }
                }
            }
            let t0 = Instant::now();
            for r in &recs {
                if tr_on(f) && tr_trips.contains(&r.trip.0) {
                    eprintln!(
                        "TR f {f} relocate trip {} place {:?} route {:?} before: {}",
                        r.trip.0,
                        r.place,
                        r.route.next_segments(),
                        tr_view(&a, r.trip.0)
                    );
                }
                if pair {
                    a.take_off(r.trip);
                    let _ = a.put(r);
                } else {
                    match a.relocate(r) {
                        Ok(Relocated::Kept) => rp_kept += 1,
                        Ok(Relocated::Rebuilt) => rp_rebuilt += 1,
                        Err(_) => {}
                    }
                }
            }
            rp_this = t0.elapsed().as_nanos() as u64;
            if tr_on(f) {
                for &k in &tr_trips {
                    let rl = recs.iter().any(|r| r.trip.0 == k);
                    eprintln!("TR f {f} trip {k} relocated {rl} after: {}", tr_view(&a, k));
                }
            }
            if t >= warm_s {
                rp_ns.push(t0.elapsed().as_nanos() as u64);
                rp_n.push(recs.len() as u64);
            }
            hb_prev.clear();
            a.handback(&mut hb_prev);
        }
        if replace > 0 {
            hb_start.clear();
            a.handback(&mut hb_start);
            if tr_on(f) {
                for h in hb_start.iter().filter(|h| tr_trips.contains(&h.trip.0)) {
                    eprintln!(
                        "TR f {f} handed back trip {} {:?} v {:.2} released {}",
                        h.trip.0, h.place, h.speed_m_s, h.released
                    );
                }
            }
        }
        // The round trip at this boundary (see the module docs).
        let rt = b.is_some() && f > 0 && f % rt_every.max(1) == 0;
        if rt {
            imports.clear();
            for h in &hb_prev {
                imports.push(host.import_of(h));
            }
            let c = a.clock();
            let target: &mut Core = if rt_mode == "cache" || rt_mode == "miss" {
                &mut a
            } else {
                let bc = b.as_mut().unwrap();
                if rt_mode == "fresh" {
                    bc.take_over(Clock::default(), &[]);
                }
                bc
            };
            target.take_over(c, &imports);
            hb_b.clear();
            target.handback(&mut hb_b);
            eie_frames += 1;
            if !same_hb(&hb_b, &hb_prev) {
                eie_bad += 1;
                eie_first_bad.get_or_insert(f);
            }
        }
        host.frame_input(t, dt, &hb_prev, &mut fin);
        TICK_ON.store(t >= warm_s, std::sync::atomic::Ordering::Relaxed);
        run_frame(
            &mut a,
            &fin,
            drive,
            tick_us,
            &mut host,
            &mut oa,
            &mut |on| {
                if on {
                    TICK_MARK.store(
                        tick_base.elapsed().as_nanos() as u64,
                        std::sync::atomic::Ordering::Relaxed,
                    );
                }
            },
        );
        if OWN.get().is_some() {
            // What the host reads at the frame's end (23.31 (c)).
            own_sv.clear();
            a.own_signals(&mut own_sv);
        }
        if t >= warm_s {
            let pt = a.times;
            for (s, x) in ph_sum.iter_mut().zip([
                pt.routing_ns,
                pt.following_ns,
                pt.commit_ns,
                pt.junctions_ns,
                pt.signals_ns,
                pt.lists_ns,
                pt.poses_ns,
                pt.refresh_ns,
                pt.turns_ns,
                pt.total_ns,
            ]) {
                *s += x;
            }
            ph_ticks += u64::from(pt.ticks);
            let st = a.output().stats;
            sleep0.get_or_insert((st.slept, st.driven));
            step_ns.push(oa.step_ns);
            tot_ns.push(oa.step_ns + std::mem::take(&mut rp_this));
            c_begin.push(oa.begin_ns);
            c_put.push(oa.put_ns);
            c_hb.push(oa.handback_ns);
            for (j, c) in c_phase.iter_mut().enumerate() {
                c.push(oa.phase_ns.iter().map(|x| x[j]).sum());
            }
            for (k, x) in oa.phase_ns.iter().enumerate().take(4) {
                c_tick[k].push(x.iter().sum());
            }
            c_veh.push(oa.hb.len());
        }
        if f % 225 == 0 {
            let l = load();
            load_min = load_min.min(l);
            load_max = load_max.max(l);
        }
        // B runs: every frame in `cache` (the uninterrupted run), else after a round trip.
        if let Some(bc) = b.as_mut().filter(|_| rt || rt_mode == "cache") {
            run_frame(
                bc,
                &fin,
                drive,
                tick_us,
                &mut Replay(&oa.put_log),
                &mut ob,
                &mut |_| {},
            );
            rt_frames += 1;
            let ok_hb = same_hb(&oa.hb, &ob.hb);
            if rt_mode == "fresh" {
                let by: HashMap<u32, &Handback> = oa.hb.iter().map(|h| (h.trip.0, h)).collect();
                let mut nd = 0usize;
                let off = |p: Place| match p {
                    Place::Road { offset_m, .. } | Place::Box { offset_m, .. } => offset_m,
                    _ => f32::NAN,
                };
                let lane_of = |p: Place| -> LaneKey {
                    match p {
                        Place::Road {
                            segment,
                            direction,
                            lane,
                            ..
                        } => (0, segment, direction.index() as u32, lane),
                        Place::Box { junction, turn, .. } => (1, junction, turn, 0),
                        _ => (2, 0, 0, 0),
                    }
                };
                for h in &ob.hb {
                    match by.get(&h.trip.0) {
                        Some(x) if *x == h => {}
                        Some(x) => {
                            nd += 1;
                            if lane_of(x.place) == lane_of(h.place) {
                                fr_ds.push((off(x.place) - off(h.place)).abs() as f64);
                                fr_dv.push((x.speed_m_s - h.speed_m_s).abs() as f64);
                            } else {
                                fr_other += 1;
                            }
                        }
                        None => nd += 1,
                    }
                }
                nd += oa.hb.len().saturating_sub(ob.hb.len());
                fr_veh += nd as u64;
                fr_tot += oa.hb.len() as u64;
                fr_max = fr_max.max(nd);
                fr_ovl += overlaps(&ob.hb, &len_of, &|h| bc.emb_overlap_exempt(h.trip)) as u64;
            }
            if !(ok_hb
                && oa.reports == ob.reports
                && oa.demands == ob.demands
                && oa.put_ok == ob.put_ok
                && oa.advanced == ob.advanced)
            {
                rt_bad += 1;
                if rt_first_bad.is_none() {
                    rt_first_bad = Some(f);
                    let diff = oa
                        .hb
                        .iter()
                        .zip(&ob.hb)
                        .find(|(x, y)| x != y)
                        .map(|(x, y)| format!("{x:?} / {y:?}"));
                    rt_bad_what = format!(
                        "hb {} ({} / {} vehicles; first {:?}), reports {}, demands {}, puts {}",
                        ok_hb,
                        oa.hb.len(),
                        ob.hb.len(),
                        diff,
                        oa.reports == ob.reports,
                        oa.demands == ob.demands,
                        oa.put_ok == ob.put_ok
                    );
                }
            }
        }
        let t_end = t + dt;
        host.on_reports(&oa.reports);
        if std::env::var("E1_DUMP_AT")
            .ok()
            .and_then(|x| x.parse::<u64>().ok())
            == Some(f)
        {
            for &k in &tr_trips {
                eprintln!(
                    "DUMP f {f}
{}",
                    a.debug_trip(k)
                );
            }
            if let Ok(x) = std::env::var("E1_DUMP_SEG") {
                for g in x.split(',').filter_map(|t| t.parse::<u32>().ok()) {
                    eprintln!(
                        "DUMPSEG f {f}
{}",
                        a.debug_segment(g)
                    );
                }
            }
        }
        if tr_on(f) {
            for x in oa.route_hb.iter().filter(|x| tr_trips.contains(&x.trip.0)) {
                eprintln!("TR f {f} routes back trip {} {:?}", x.trip.0, x.segments());
            }
        }
        host.own_frame_end(&oa.hb, &oa.route_hb);
        puts += oa.put_ok.len() as u64;
        puts_ok += oa.put_ok.iter().filter(|&&x| x).count() as u64;
        if let Err(e) = a.check_invariants() {
            inv_bad += 1;
            if inv_first.is_empty() {
                inv_first = format!("frame {f}: {e}");
            }
        }
        if e20_audit {
            let mut next = HashMap::with_capacity(oa.hb.len());
            for h in &oa.hb {
                if let Some(p) = hb_last.get(&h.trip.0) {
                    if h.speed_m_s > 0.0
                        && p.place == h.place
                        && p.speed_m_s.to_bits() == h.speed_m_s.to_bits()
                    {
                        if a.why(h.trip).is_some_and(|w| w.at_stop_since.is_some()) {
                            echo_held += 1;
                        } else {
                            echo_other += 1;
                        }
                    }
                }
                if h.speed_m_s > 0.0 {
                    if let Some(since) = a.why(h.trip).and_then(|w| w.at_stop_since) {
                        let start = (t * 1e6) as u64;
                        if since.0 < start {
                            held_moving += 1;
                            held_moving_max_s =
                                held_moving_max_s.max((start - since.0) as f64 / 1e6);
                        }
                    }
                }
                next.insert(h.trip.0, *h);
            }
            hb_last = next;
        }
        let o = overlaps(&oa.hb, &len_of, &|h| a.emb_overlap_exempt(h.trip));
        if o > 0 {
            ovl_frames += 1;
            ovl_pairs += o as u64;
        }
        {
            let mut over = 0;
            let mut next: HashMap<u32, (Place, f64)> = HashMap::with_capacity(oa.hb.len());
            for h in &oa.hb {
                let still = h.speed_m_s < 0.1;
                let s0 = match stand.get(&h.trip.0) {
                    Some(&(p, s)) if still && p == h.place => s + dt,
                    _ => 0.0,
                };
                if matches!(h.place, Place::Box { .. }) {
                    if s0 >= box_stand_max && s0 > 0.0 {
                        box_stand_who = (h.trip.0, Some(h.place), f);
                    }
                    box_stand_max = box_stand_max.max(s0);
                    if s0 > 300.0 {
                        over += 1;
                        if let Place::Box { junction, .. } = h.place {
                            let e = box_stands_long
                                .entry(h.trip.0)
                                .or_insert((junction, 0.0, f));
                            if s0 > e.1 {
                                *e = (junction, s0, f);
                            }
                        }
                    }
                }
                next.insert(h.trip.0, (h.place, s0));
            }
            stand = next;
            if over > 0 {
                box_stand_frames += 1;
                box_stand_over = box_stand_over.max(over);
            }
        }
        on_road_max = on_road_max.max(oa.hb.len());
        {
            let mut seen: HashMap<u32, bool> = HashMap::with_capacity(ex_start.len());
            for h in &oa.hb {
                let ex = a.emb_overlap_exempt(h.trip);
                if ex {
                    let st = match h.place {
                        Place::Box { .. } => 2,
                        _ if h.speed_m_s < 0.1 => 0,
                        _ => 1,
                    };
                    ex_state[st] += 1;
                    ex_start.entry(h.trip.0).or_insert(f);
                }
                seen.insert(h.trip.0, ex);
            }
            ex_start.retain(|trip, start| match seen.get(trip) {
                Some(true) => true,
                Some(false) => {
                    ex_cleared.push((f - *start) as f64);
                    false
                }
                None => {
                    ex_left.push((f - *start) as f64);
                    false
                }
            });
        }
        for (k, (&r, &h)) in oa.tick_red.iter().zip(&oa.tick_hard).enumerate() {
            tick_red[k.min(7)] += r;
            tick_hard[k.min(7)] += h;
        }
        for (round, p) in &oa.put_log {
            tick_puts[(*round).min(7)] += p.len() as u64;
        }
        for x in [
            hb_digest(&oa.hb),
            oa.reports.len() as u64,
            oa.demands.len() as u64,
        ] {
            digest ^= x;
            digest = digest.wrapping_mul(0x0100_0000_01b3);
        }
        std::mem::swap(&mut hb_prev, &mut oa.hb);
        if f % 900 == 0 {
            eprintln!(
                "t {:>6.0} s: on road {}, waiting {}, delivered {}, wall {:.0} s",
                t_end,
                hb_prev.len(),
                host.waiting(),
                host.end_s.iter().filter(|x| !x.is_nan()).count(),
                wall.elapsed().as_secs_f64()
            );
        }
    }
    let wall_s = wall.elapsed().as_secs_f64();
    if std::env::var("E1_STUCK").is_ok() {
        for q in host.queue_report(12) {
            eprintln!("queue {q:?}");
        }
        // Diagnostics: the vehicles on the roads longest, with their place and route.
        let mut v: Vec<(f64, &Handback)> = hb_prev
            .iter()
            .map(|h| (host.put_s[host.index_of(h.trip)], h))
            .collect();
        v.sort_by(|x, y| x.0.total_cmp(&y.0));
        for (p, h) in v.iter().take(15) {
            let k = host.index_of(h.trip);
            let (node, s, inb) = host.node_of_place(h.place);
            let r = host.route_from(k as u32, node, s, inb);
            eprintln!(
                "put {p:.0}: {:?} v {:.2}; route {:?} stop {:?}",
                h.place,
                h.speed_m_s,
                r.next_segments(),
                r.stop
            );
        }
        // The longest stand in a box, and its story if it is still on the roads.
        eprintln!("box stand {box_stand_max:.0} s: {box_stand_who:?}");
        for (t, (j, s, f)) in &box_stands_long {
            eprintln!("box stand over 300 s: trip {t} junction {j} {s:.0} s, last frame {f}");
        }
        if hb_prev.iter().any(|h| h.trip.0 == box_stand_who.0) {
            eprintln!("{}", a.debug_trip(box_stand_who.0));
        }
        if let Ok(x) = std::env::var("E1_SEG") {
            for g in x.split(',').filter_map(|t| t.parse::<u32>().ok()) {
                eprintln!("{}", a.debug_segment(g));
            }
        }
        // The vehicles on the stop's segment of the oldest one, and its own story.
        if let Some((_, h0)) = v.first() {
            eprintln!("{}", a.debug_trip(h0.trip.0));
            let k = host.index_of(h0.trip);
            let (node, s, inb) = host.node_of_place(h0.place);
            if let Some(st) = host.route_from(k as u32, node, s, inb).stop {
                eprintln!("{}", a.debug_segment(st.segment));
            }
        }
    }
    let st = a.output().stats;
    let es = a.emb_stats();
    println!(
        "S11 held conflicts: refusals {} holders in the box moving {} standing {}, rear in the box {}, before the line moving {} standing {} (re-placed this frame {}), elsewhere {}; frames held before the line 1 / 2-4 / 5-16 / 17+: all {:?} standing {:?}",
        es.conflict_refusals,
        es.holder_box[0],
        es.holder_box[1],
        es.holder_rear,
        es.holder_line[0],
        es.holder_line[1],
        es.holder_line_replaced,
        es.holder_elsewhere,
        es.holder_line_frames,
        es.holder_line_standing_frames
    );
    println!(
        "E14 held back: relocated_gave_back {} (of them held back {}, granted again within 1 / 2-4 / 5-16 / 17+ frames {:?}), relocated_behind_gave_back {}",
        es.relocated_gave_back,
        es.held_back_gave_back,
        es.held_back_regranted,
        es.relocated_behind_gave_back
    );

    // The day's row, read as the full mode's exact reading: from the first time on a road
    // to the delivery (the end of the entry curve), every trip.
    let n = host.trips().len();
    let (mut reached, mut finished, mut vh) = (0usize, 0usize, 0.0f64);
    let mut d = Vec::new();
    for k in 0..n {
        let a0 = host.put_s[k];
        if a0.is_nan() {
            continue;
        }
        reached += 1;
        let e = host.end_s[k];
        let b0 = if !e.is_nan() && e <= w1 {
            finished += 1;
            d.push(e - a0);
            e
        } else {
            w1
        };
        let (x, y) = (a0.max(w0), b0.min(w1));
        if y > x {
            vh += (y - x) / 3600.0;
        }
    }
    d.sort_by(|x, y| x.total_cmp(y));
    println!(
        "E20 arrivals: hold {} (never take {} %): finished {finished}, trip p50 {:.0} s; taken {} (unheld {}), untaken {}; at the stop now {} most {} longest {:.0} s; reports again {}, stops completed {}, past the stop {}; audit {e20_audit}: handed back moving as the frame before: held at the stop {echo_held}, others {echo_other}; held handed back moving after the frame of their report {held_moving} (the longest since the report {held_moving_max_s:.0} s)",
        host.hold_arrivals,
        host.never_take_pct,
        d.get(d.len() / 2).copied().unwrap_or(f64::NAN),
        es.arrivals_taken,
        es.arrivals_taken_unheld,
        host.arrivals_untaken,
        es.at_stop_now,
        es.at_stop_max,
        es.at_stop_longest_us as f64 / 1e6,
        es.reached_again,
        es.stops_completed,
        es.past_stop
    );
    println!(
        "E21 hand-backs at rest though the step held a speed (23.35, counted at each boundary): given after the frame's last tick {}, no tick of the frame moved it {}",
        es.handback_rest_given, es.handback_rest_unmoved
    );
    println!(
        "E23.40 reported within reach, not taken, driving on to the point (summed over frame starts) {}; held short of the point, driven on once free {}",
        es.reach_not_taken, es.stand_short_freed
    );
    println!(
        "E23.41 held at the stop with its point beyond the lane's end (summed over frame starts) {}",
        es.at_stop_beyond_lane
    );
    let load_end = load();
    if replace > 0 {
        let q = |v: &mut Vec<u64>, p: f64| -> f64 {
            v.sort_unstable();
            v.get(((p / 100.0) * (v.len().max(1) - 1) as f64) as usize)
                .map_or(f64::NAN, |&x| x as f64 / 1e6)
        };
        let mut st = step_ns.clone();
        let n_mean = rp_n.iter().sum::<u64>() as f64 / rp_n.len().max(1) as f64;
        println!(
            "23.29: a frame with the host's relocations: mean {:.3} ms, max {:.3} ms ({} frames)",
            tot_ns.iter().sum::<u64>() as f64 / tot_ns.len().max(1) as f64 / 1e6,
            tot_ns.iter().max().copied().unwrap_or(0) as f64 / 1e6,
            tot_ns.len()
        );
        println!(
            "E12 re-placings ({}): {} frames, {:.0} a frame (max {}); the calls p50 {:.2} ms, p95 {:.2} ms; the frame's step p50 {:.1} ms, p95 {:.1} ms; kept {}, rebuilt {}",
            if pair { "take_off + put" } else { "relocate" },
            rp_n.len(),
            n_mean,
            rp_n.iter().max().copied().unwrap_or(0),
            q(&mut rp_ns, 50.0),
            q(&mut rp_ns, 95.0),
            q(&mut st, 50.0),
            q(&mut st, 95.0),
            rp_kept,
            rp_rebuilt
        );
    }
    step_ns.sort_unstable();
    let pc = |p: f64| {
        if step_ns.is_empty() {
            return f64::NAN;
        }
        step_ns[((p / 100.0) * (step_ns.len() - 1) as f64) as usize] as f64 / 1e6
    };
    let cost_row = |name: &str, v: &mut Vec<u64>| -> String {
        v.sort_unstable();
        let q = |p: f64| {
            if v.is_empty() {
                f64::NAN
            } else {
                v[((p / 100.0) * (v.len() - 1) as f64) as usize] as f64 / 1e6
            }
        };
        let mean = v.iter().sum::<u64>() as f64 / v.len().max(1) as f64 / 1e6;
        format!(
            "| {name} | {:.2} | {:.2} | {:.2} | {:.2} | {mean:.2} |\n",
            q(50.0),
            q(95.0),
            q(99.0),
            q(100.0)
        )
    };

    let mut md = String::new();
    let _ = writeln!(
        md,
        "## {day_name}, embedded, driver {drive:?}, {threads} threads, round trip ({rt_mode}) every {rt_every} frames, greens {}\n",
        green.map_or("as recorded".to_string(), |g| format!("{g} s"))
    );
    let _ = writeln!(
        md,
        "Frames of {dt} s, ticks of 2 s, {frames} frames to {end_s:.0} s; wall {wall_s:.0} s \
         (with the round trip's second core). Digest {digest:016x}.\n"
    );
    let _ = writeln!(md, "| test | result |\n|---|---|");
    let _ = writeln!(
        md,
        "| export, import, export bit-identical | {} of {} frame boundaries differ{} |",
        eie_bad,
        eie_frames,
        eie_first_bad.map_or(String::new(), |f| format!(" (first: frame {f})"))
    );
    let _ = writeln!(
        md,
        "| cache: hits / misses / dropped; routes changed, grants given back for them; conservative rears (18.10) | {} / {} / {} ; {} , {} ; {} |",
        es.cache_hits, es.cache_misses, es.cache_dropped, es.routes_changed, es.grants_trimmed, es.rear_unknown
    );
    if host.own_routes {
        let _ = writeln!(
            md,
            "| E19 own routes: plans (dropped as stale at apply); new stops; plans a tick at most (`own_plan_budget`); plans round a loop on a segment shorter than the vehicle | {} ({}); {}; {}; {} |",
            es.own_plans, es.own_plan_stale, es.own_new_stops, a.p.own_plan_budget, es.own_short_loops
        );
        let per = |x: u64| x as f64 / es.take_overs.max(1) as f64;
        let _ = writeln!(
            md,
            "| steady cost: take-overs; plans kept from a take-over's misses (a take-over); plans made (a take-over) | {} ; {} ({:.1}) ; {} ({:.1}) |",
            es.take_overs, es.own_plans_kept, per(es.own_plans_kept), es.own_plans, per(es.own_plans)
        );
    }
    let _ = writeln!(
        md,
        "| 23.33: grants over the line past conflicts held only by rears behind (the host's conflict); vehicle-ticks such a vehicle stayed in a conflict or overlap after | {} ; {} |",
        es.behind_grants, es.behind_left
    );
    let _ = writeln!(
        md,
        "| 23.33 (corrected): vehicles put or moved where they could not stop behind what stands ahead, brought to rest at once | {} |",
        es.put_rested
    );
    let _ = writeln!(
        md,
        "| 23.33 (completed, 0.95): grants past a conflict held only by vehicles behind the asker in its lane's order; grants on room promised to them | {} ; {} |",
        a.behind_grants[0], a.behind_grants[1]
    );
    if rt_mode == "fresh" {
        fr_ds.sort_by(|x, y| x.total_cmp(y));
        fr_dv.sort_by(|x, y| x.total_cmp(y));
        let _ = writeln!(
            md,
            "| `fresh`, the vehicles that differ: on another lane or box; on the same, the offset's difference p50 / p90 / p99 / max, m; the speed's, m/s | {fr_other} ; {:.2} / {:.2} / {:.2} / {:.2} ; {:.2} / {:.2} / {:.2} / {:.2} |",
            lin(&fr_ds, 50.0), lin(&fr_ds, 90.0), lin(&fr_ds, 99.0), lin(&fr_ds, 100.0),
            lin(&fr_dv, 50.0), lin(&fr_dv, 90.0), lin(&fr_dv, 99.0), lin(&fr_dv, 100.0)
        );
        let _ = writeln!(
            md,
            "| `fresh`: vehicles whose next-frame record differs from the run with the cache: total of vehicle-frames ({:.2} %), most in one frame; overlaps in the next frames | {fr_veh} of {fr_tot} ({:.2} %), {fr_max} ; {fr_ovl} |",
            100.0 * fr_veh as f64 / fr_tot.max(1) as f64,
            100.0 * fr_veh as f64 / fr_tot.max(1) as f64
        );
    }
    let _ = writeln!(
        md,
        "| the next frame ({}) | {} of {} frames differ{} |",
        match rt_mode.as_str() {
            "cache" => "A taking over its own records against B never taking over, every frame",
            "record" => "B from A's records, both without the cache",
            "miss" => "A taking over its own records every frame without the cache, against B never taking over",
            _ => "B emptied, from A's records alone: expected to differ",
        },
        rt_bad,
        rt_frames,
        rt_first_bad.map_or(String::new(), |f| format!(
            " (first: frame {f}: {rt_bad_what})"
        ))
    );
    let _ = writeln!(
        md,
        "| invariants (`check_invariants`) | {inv_bad} frames fail {inv_first} |"
    );
    let _ = writeln!(
        md,
        "| overlaps in the hand-back | {ovl_pairs} pairs in {ovl_frames} frames |"
    );
    let _ = writeln!(
        md,
        "| crossings on red / hard brakes / line clamps / box-blocked ticks | {} / {} / {} / {} |",
        st.red_crossings, st.hard_brakes, st.line_clamps, st.box_blocked_ticks
    );
    let _ = writeln!(
        md,
        "| standing in a box over 300 s (the host's clock): most at once; frames with any; the longest stand, s | {box_stand_over} ; {box_stand_frames} ; {box_stand_max:.0} |"
    );
    let still: Vec<f64> = ex_start.values().map(|&s0| (frames - s0) as f64).collect();
    if std::env::var("E3C_PROBE").is_ok() {
        // E3c (with E3C_PROBE set): what holds the vehicles still exempt at the end, to the
        // log: the first one's lane front first with the step's own view of its front vehicle
        // and segment, then a sample of them with the vehicles within 10 m on their lane.
        let mut ids: Vec<(u32, u64)> = ex_start.iter().map(|(&t, &s0)| (t, s0)).collect();
        ids.sort_unstable();
        let lane_key = |p: Place| match p {
            Place::Road {
                segment,
                direction,
                lane,
                ..
            } => Some((segment, direction as u8, lane)),
            _ => None,
        };
        let off = |p: Place| match p {
            Place::Road { offset_m, .. } => offset_m,
            _ => f32::NAN,
        };
        {
            if let Some(h) = ids
                .first()
                .and_then(|&(t, _)| hb_prev.iter().find(|h| h.trip.0 == t))
            {
                let mut on: Vec<&Handback> = hb_prev
                    .iter()
                    .filter(|o| lane_key(o.place) == lane_key(h.place))
                    .collect();
                on.sort_by(|x, y| off(y.place).total_cmp(&off(x.place)));
                println!("PROBE lane {:?}: {} vehicles", lane_key(h.place), on.len());
                if let (Some(f0), Some((seg, _, _))) = (on.first(), lane_key(h.place)) {
                    println!("PROBE front: {}", a.debug_trip(f0.trip.0));
                    println!("PROBE segment: {}", a.debug_segment(seg));
                }
                // E7e: who on this lane holds a grant, and the order the step keeps.
                if let Some(f0) = on.first() {
                    let lane = a
                        .veh
                        .iter()
                        .find(|v| v.trip.trip == f0.trip)
                        .map_or(u32::MAX, |v| v.lane);
                    let mut vs: Vec<_> = a
                        .veh
                        .iter()
                        .filter(|v| {
                            v.lane == lane && v.phase == traffic_core::state::Phase::Driving
                        })
                        .collect();
                    vs.sort_by(|x, y| y.s.total_cmp(&x.s).then(x.given.cmp(&y.given)));
                    for (k, v) in vs.iter().enumerate() {
                        if v.ncommit > 0 || k < 4 {
                            println!(
                                "PROBE E7 #{k} trip {} s {:.4} v {:.3} given {} ncommit {} commits {:?} flags {:#x} at {:?}",
                                v.trip.trip.0, v.s, v.v, v.given, v.ncommit, v.commits, v.flags, v.at
                            );
                        }
                    }
                }
                for o in on.iter().take(6) {
                    println!(
                        "PROBE   trip {} at {:.3} m, {:.2} m/s, exempt {}, put at {:?}",
                        o.trip.0,
                        off(o.place),
                        o.speed_m_s,
                        a.emb_overlap_exempt(o.trip),
                        host.put_s.get(host.index_of(o.trip))
                    );
                }
            }
        }
        for &(t, s0) in ids.iter().step_by((ids.len() / 12).max(1)).take(12) {
            let Some(h) = hb_prev.iter().find(|h| h.trip.0 == t) else {
                continue;
            };
            let near: Vec<String> = hb_prev
                .iter()
                .filter(|o| {
                    o.trip != h.trip
                        && lane_key(o.place).is_some()
                        && lane_key(o.place) == lane_key(h.place)
                        && (off(o.place) - off(h.place)).abs() < 10.0
                })
                .map(|o| {
                    format!(
                        "trip {} at {:+.2} m, {:.2} m/s, exempt {}",
                        o.trip.0,
                        off(o.place) - off(h.place),
                        o.speed_m_s,
                        a.emb_overlap_exempt(o.trip)
                    )
                })
                .collect();
            println!(
                "STILL trip {t} exempt from frame {s0}: {:?} {:.2} m/s, length {:.2}; near: {near:?}",
                h.place,
                h.speed_m_s,
                len_of(h)
            );
        }
    }
    for v in [&mut ex_cleared, &mut ex_left] {
        v.sort_by(f64::total_cmp);
    }
    let q = |v: &[f64]| {
        if v.is_empty() {
            "-".to_string()
        } else {
            format!(
                "{:.0} / {:.0} / {:.0}",
                lin(v, 50.0),
                lin(v, 90.0),
                v[v.len() - 1]
            )
        }
    };
    let _ = writeln!(
        md,
        "| exemptions (18.12), frames of {dt} s from the first boundary exempt: cleared, how many and p50 / p90 / max; left the step still exempt (never cleared), how many and p50 / p90 / max; still exempt at the end | {} ; {} ; {} ; {} ; {} |",
        ex_cleared.len(),
        q(&ex_cleared),
        ex_left.len(),
        q(&ex_left),
        still.len()
    );
    let _ = writeln!(
        md,
        "| exempt vehicle-frames: standing on a road / moving on a road / in a box | {} / {} / {} |",
        ex_state[0], ex_state[1], ex_state[2]
    );
    {
        // The vehicles standing over 10 minutes at the end, by what holds them.
        a.emb_build_output();
        let views = a.output().vehicles;
        let mut by: HashMap<String, usize> = HashMap::new();
        let mut n10 = 0;
        for v in views {
            if let Some(&(_, s0)) = stand.get(&v.trip.0) {
                if s0 >= 600.0 && v.state != traffic_contract::VehicleState::Ended {
                    n10 += 1;
                    *by.entry(format!("{:?}", v.hold)).or_default() += 1;
                    if v.hold == traffic_contract::Hold::Red && std::env::var("E1_STUCK").is_ok() {
                        if let Place::Road {
                            segment, direction, ..
                        } = v.place
                        {
                            let node = traffic_core::net::Net::node_of(segment as usize, direction);
                            let j = host.net.node_end_junction[node as usize];
                            let jn = &net.junctions[j as usize];
                            eprintln!(
                                "red > 10 min: trip {} seg {segment} {direction:?} junction {j} signal {:?} core group {}; approaches {:?}",
                                v.trip.0,
                                jn.signal,
                                host.net.node_group[node as usize],
                                jn.approaches
                                    .iter()
                                    .map(|ap| (ap.segment.0, ap.end, ap.control, ap.signal_group))
                                    .collect::<Vec<_>>()
                            );
                            eprintln!("{}", a.debug_segment(segment));
                        }
                    }
                }
            }
        }
        let mut by: Vec<_> = by.into_iter().collect();
        by.sort();
        let _ = writeln!(
            md,
            "| standing over 10 min at the end; by what holds them | {n10}; {by:?} |"
        );
    }
    let _ = writeln!(
        md,
        "| in a lane change at a frame boundary | {} |",
        es.lat_at_boundary
    );
    let _ = writeln!(
        md,
        "| lane changes; of them squeezed into the call's ticks (faster than the normal sideways speed); refused | {} ; {} ; 0 |",
        es.lane_changes, es.lane_changes_fast
    );
    let _ = writeln!(
        md,
        "| grants changed / lost by the frame-start settle; committed refused | {} / {} ; {} |",
        es.grants_changed, es.grants_lost, es.committed_refused
    );
    let _ = writeln!(
        md,
        "| reports: reached / route ended / not from its segment / not placed / dropped | {} / {} / {} / {} / {} |",
        es.reached, es.route_ended, es.not_from_segment, es.not_placed, es.reports_dropped
    );
    let _ = writeln!(
        md,
        "| puts offered / taken; light disagreements | {puts} / {puts_ok}; {} |",
        es.light_disagreements
    );
    let _ = writeln!(
        md,
        "| puts the full mode's insertion rule would hold (all accepted, 18.12): one per lane and tick / room promised / a vehicle at the point / one approaching | {} / {} / {} / {} |",
        es.no_room_launch_limit, es.no_room_promised, es.no_room_occupied, es.no_room_approaching
    );
    let _ = writeln!(
        md,
        "| puts / take-over records overlapping another (the host's); vehicles exempt at frame boundaries; cannot continue (18.7) | {} / {} ; {} ; {} |",
        es.puts_overlapping, es.takeover_overlapping, es.exempt_at_boundary, es.cannot_continue
    );
    let _ = writeln!(
        md,
        "| lights carried on by their timers inside a frame | {} |",
        es.lights_projected
    );
    let _ = writeln!(
        md,
        "| hard brakes planned at a frame's first tick: holding a grant / line ahead, refused at the settle / line ahead, no request / no line ahead | {:?} |",
        es.first_tick_hard
    );
    {
        // E3b (18.19): every hard brake by tick of the frame and by what changed at the boundary.
        let names = [
            "its route",
            "its light at the boundary",
            "a put, placed or exempt vehicle (itself or ahead)",
            "its light carried on inside the frame",
            "**nothing**",
        ];
        let ticks = es
            .hard_cause
            .iter()
            .rposition(|r| r.iter().any(|&x| x > 0))
            .map_or(0, |k| k + 1);
        let _ = writeln!(
            md,
            "
**Hard brakes by what changed at the frame's boundary (E3b, 18.19)**, per tick of the frame:
"
        );
        let head: Vec<String> = (1..=ticks).map(|k| format!("tick {k}")).collect();
        let _ = writeln!(md, "| cause | {} | all |", head.join(" | "));
        let _ = writeln!(md, "|---|{}---|", "---|".repeat(ticks));
        for (c, name) in names.iter().enumerate() {
            let row: Vec<String> = (0..ticks)
                .map(|t| es.hard_cause[t][c].to_string())
                .collect();
            let all: u64 = (0..8).map(|t| es.hard_cause[t][c]).sum();
            let _ = writeln!(md, "| {name} | {} | {all} |", row.join(" | "));
        }
        let tot: Vec<String> = (0..ticks)
            .map(|t| es.hard_cause[t].iter().sum::<u64>().to_string())
            .collect();
        let _ = writeln!(md, "| all | {} | |", tot.join(" | "));
        let n = es.hard_nothing_n as usize;
        let _ = writeln!(
            md,
            "
The first \"nothing\" hard brakes at a first tick (trip, tick): {:?}
",
            &es.hard_nothing[..n]
        );
    }
    let _ = writeln!(
        md,
        "| requests refused by light / conflict / gap / room beyond / short exit lane: others; committed at a settle | {:?}; {:?} |",
        &es.refused_why[..5],
        &es.refused_why[5..]
    );
    if !matches!(drive, Drive::Ticks | Drive::Split(_)) {
        let _ = writeln!(
            md,
            "| crossings on red per tick of the frame (1st, 2nd, ...) | {:?} |",
            &tick_red[..4]
        );
        let _ = writeln!(
            md,
            "| hard brakes per tick of the frame | {:?} |",
            &tick_hard[..4]
        );
        let _ = writeln!(
            md,
            "| puts per tick of the frame (made before that tick) | {:?} |",
            &tick_puts[..4]
        );
    }
    let _ = writeln!(
        md,
        "| step time per frame p50 / p95 / p99 / max, ms (not quiet) | {:.1} / {:.1} / {:.1} / {:.1} |",
        pc(50.0),
        pc(95.0),
        pc(99.0),
        pc(100.0)
    );
    {
        // E2d: the cost.
        c_veh.sort_unstable();
        let cpu = std::fs::read_to_string("/proc/cpuinfo")
            .ok()
            .and_then(|x| {
                x.lines()
                    .find(|l| l.starts_with("model name"))
                    .map(|l| l.split(':').nth(1).unwrap_or("").trim().to_string())
            })
            .unwrap_or_else(|| "unknown".to_string());
        let ncpu = std::thread::available_parallelism().map_or(0, |n| n.get());
        let _ = writeln!(
            md,
            "\n**The cost** (E2d): the step's own calls per frame, wall ms, release build, {threads} threads; {} frames timed (simulated {warm_s:.0} s on); vehicles on the roads in them p50 {} / max {}; load average (1 min, the whole machine) at the start {load_start:.2}, during {load_min:.2} to {load_max:.2}, at the end {load_end:.2}. Machine: {cpu}, {ncpu} logical CPUs visible to the process.\n",
            step_ns.len(),
            c_veh.get(c_veh.len() / 2).copied().unwrap_or(0),
            c_veh.last().copied().unwrap_or(0),
        );
        let _ = writeln!(
            md,
            "| per frame | p50 | p95 | p99 | max | mean |\n|---|---|---|---|---|---|"
        );
        let mut all = step_ns.clone();
        md.push_str(&cost_row("the step's calls, all", &mut all));
        md.push_str(&cost_row(
            "begin_frame (lights, routes, decided again)",
            &mut c_begin,
        ));
        md.push_str(&cost_row("puts", &mut c_put));
        md.push_str(&cost_row("hand-back", &mut c_hb));
        if !matches!(drive, Drive::Ticks | Drive::Split(_)) {
            for (j, name) in ["decide", "move", "commit"].iter().enumerate() {
                md.push_str(&cost_row(
                    &format!("{name}, the frame's ticks summed"),
                    &mut c_phase[j],
                ));
            }
            for (k, c) in c_tick.iter_mut().enumerate() {
                md.push_str(&cost_row(
                    &format!("tick {} of the frame (decide + move + commit)", k + 1),
                    c,
                ));
            }
        }
    }
    if tick_times {
        let mut tv: Vec<u64> = tick_log
            .lock()
            .unwrap()
            .iter()
            .map(|&x| u64::from(x))
            .collect();
        let _ = writeln!(
            md,
            "\n**Ticks** (`--tick-times`): {} ticks timed inside `advance` (the core's own count {ph_ticks}).\n\n| per tick | p50 | p95 | p99 | max | mean |\n|---|---|---|---|---|---|",
            tv.len()
        );
        md.push_str(&cost_row("a tick, wall", &mut tv));
        let names = [
            "routing (plan jobs: route search, choice)",
            "following (decide: following, cap, lane change)",
            "commit (moves, arrivals, launches, plan results)",
            "junctions (requests, grants)",
            "signals (controllers, cost refresh)",
            "lists (lane lists, node counts)",
            "poses (output, views, census)",
            "refresh (planner background, commit)",
            "turns (table turn choices)",
            "total",
        ];
        let pt = ph_ticks.max(1) as f64;
        let _ = writeln!(
            md,
            "\n| the core's phase timers, summed over the timed calls | us a tick | share of total |\n|---|---|---|"
        );
        for (k, name) in names.iter().enumerate() {
            let _ = writeln!(
                md,
                "| {name} | {:.1} | {:.1} % |",
                ph_sum[k] as f64 / pt / 1e3,
                100.0 * ph_sum[k] as f64 / ph_sum[9].max(1) as f64
            );
        }
        let st = a.output().stats;
        let (s0, d0) = sleep0.unwrap_or((0, 0));
        let (sl, dr) = (st.slept - s0, st.driven - d0);
        let _ = writeln!(
            md,
            "\nVehicle-ticks on the network in the timed ticks {dr}; slept (the same result, not evaluated) {sl} ({:.1} %); the rest {}.",
            100.0 * sl as f64 / dr.max(1) as f64,
            dr - sl
        );
    }
    let _ = writeln!(md, "\n| the day | value |\n|---|---|");
    let _ = writeln!(md, "| trips | {} created of {n} |", host.created());
    let _ = writeln!(
        md,
        "| reached a road / finished in the window | {reached} / {finished} |"
    );
    let _ = writeln!(
        md,
        "| duration p25 / p50 / p75 / p90 / p99, s | {:.0} / {:.0} / {:.0} / {:.0} / {:.0} |",
        lin(&d, 25.0),
        lin(&d, 50.0),
        lin(&d, 75.0),
        lin(&d, 90.0),
        lin(&d, 99.0)
    );
    let _ = writeln!(md, "| vehicle-hours in the window | {vh:.0} |");
    let _ = writeln!(
        md,
        "| waiting at the origin at the end; cancelled no seat / no route; puts refused; lot launches held by the host's own test (18.12) | {} ; {} / {} ; {} ; {} |",
        host.waiting(),
        host.cancelled_no_seat,
        host.cancelled_no_route,
        host.refused_puts,
        host.lot_held
    );
    let _ = writeln!(
        md,
        "| the host's cap on vehicles on the roads (E3a); launches held by it (per put round) | {} ; {} |",
        road_cap.map_or("none".to_string(), |c| c.to_string()),
        host.cap_held
    );
    {
        let mut by: HashMap<String, usize> = HashMap::new();
        for p in &host.phase {
            *by.entry(format!("{p:?}")).or_default() += 1;
        }
        let mut by: Vec<_> = by.into_iter().collect();
        by.sort();
        let _ = writeln!(md, "| the trips at the end, by the host's phase | {by:?} |");
    }
    let _ = writeln!(
        md,
        "| on the roads at the end; most at once | {} ; {on_road_max} |",
        hb_prev.len()
    );
    {
        // The stacks: the road lanes with the most vehicles at the end (E3c found 933 on one).
        let mut by: HashMap<(u32, u8, u8), usize> = HashMap::new();
        for h in &hb_prev {
            if let Place::Road {
                segment,
                direction,
                lane,
                ..
            } = h.place
            {
                *by.entry((segment, direction.index() as u8, lane))
                    .or_default() += 1;
            }
        }
        let mut by: Vec<_> = by.into_iter().collect();
        by.sort_by(|a, b| b.1.cmp(&a.1).then(a.0.cmp(&b.0)));
        let top: Vec<String> = by
            .iter()
            .take(3)
            .map(|((sg, d, l), n)| format!("segment {sg} direction {d} lane {l}: {n}"))
            .collect();
        let _ = writeln!(
            md,
            "| the road lanes with the most vehicles at the end | {} |",
            top.join("; ")
        );
    }
    // E7 (with E7_PROBE_SEGMENT=N): the vehicles on segment N at the end, by lane, in the
    // step's order, with their grants, and the step's own view of the segment's front ones.
    if let Some(seg) = std::env::var("E7_PROBE_SEGMENT")
        .ok()
        .and_then(|x| x.parse::<u32>().ok())
    {
        println!("PROBE7 segment: {}", a.debug_segment(seg));
        let mut vs: Vec<_> = a
            .veh
            .iter()
            .filter(|v| v.phase == traffic_core::state::Phase::Driving)
            .filter(|v| {
                hb_prev.iter().any(|h| {
                    h.trip == v.trip.trip
                        && matches!(h.place, Place::Road { segment, .. } if segment == seg)
                })
            })
            .collect();
        vs.sort_by(|x, y| {
            x.lane
                .cmp(&y.lane)
                .then(y.s.total_cmp(&x.s))
                .then(x.given.cmp(&y.given))
        });
        for (k, v) in vs.iter().enumerate() {
            if k < 8 || v.ncommit > 0 {
                println!(
                    "PROBE7 #{k} lane {} trip {} s {:.4} v {:.3} given {} ncommit {} commits {:?} flags {:#x} at {:?} stand {:.0}",
                    v.lane, v.trip.trip.0, v.s, v.v, v.given, v.ncommit, v.commits, v.flags, v.at, v.stand_s
                );
            }
        }
    }
    if audit {
        println!(
            "F1 the driven core:
{}",
            a.audit.report()
        );
        if let Some(b) = b.as_ref() {
            println!(
                "F1 the round trip's core:
{}",
                b.audit.report()
            );
        }
    }
    print!("{md}");
    println!("DIGEST {digest:016x}");
    std::fs::write(&out_path, md).expect("write the report");
}
