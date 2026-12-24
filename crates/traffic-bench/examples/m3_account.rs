//! Milestone 3, step 1: the account of the trips that do not finish.
//!
//! usage: cargo run --release -p traffic-bench --example m3_account -- [--days a,b]
//!        [--rules pressure] [--tick 2] [--hours H] [--out FILE]
//!
//! One run per day with the core as it stands, frames at 30 fps (8 simulated s), the host
//! accepting every hand-over, threads 4. Observed:
//! - every trip's end state at the window's end, by the hour it was created;
//! - at every tick, why each trip waiting at its origin was not launched (`VehicleView.hold`),
//!   per building; the trips created and launched per 10 minutes;
//! - at every frame end, the vehicles that have stood over 5 minutes: where, behind what (their
//!   own hold and the hold of the head of their queue), and whether they are part of a sealed
//!   jam (a cycle of lanes whose front vehicles each wait for room in the next, all standing
//!   over 5 minutes).

use std::collections::{BTreeMap, HashMap};
use std::fmt::Write as _;
use std::path::PathBuf;
use std::time::Instant;

use traffic_bench::driver::{run, Frame, Observer, RunOpts, Scenario, TickCtx};
use traffic_bench::frames::Schedule;
use traffic_bench::loader::{load_with, Day, LoadOpts};
use traffic_contract as tc;
use traffic_core::rules::{Rules, SignalKind};
use traffic_core::{Config, Core};

fn arg(args: &[String], k: &str) -> Option<String> {
    args.iter()
        .position(|a| a == k)
        .and_then(|i| args.get(i + 1).cloned())
}

const HOLDS: [(tc::Hold, &str); 23] = [
    (tc::Hold::None, "moving"),
    (tc::Hold::Planning, "planning (seat and route)"),
    (tc::Hold::NoSeat, "no seat yet"),
    (
        tc::Hold::LaunchLimit,
        "launch limit (one per lane per tick)",
    ),
    (tc::Hold::Promised, "room promised to granted vehicles"),
    (
        tc::Hold::StartOccupied,
        "a vehicle standing at the start point",
    ),
    (
        tc::Hold::Approaching,
        "a vehicle approaching could not stop",
    ),
    (tc::Hold::Release, "the lot's release rule"),
    (tc::Hold::ExitFull, "every exit curve full"),
    (tc::Hold::None, "-"),
    (tc::Hold::None, "-"),
    (tc::Hold::None, "-"),
    (tc::Hold::None, "-"),
    (tc::Hold::None, "-"),
    (tc::Hold::None, "-"),
    (tc::Hold::None, "-"),
    (tc::Hold::Leader, "a leader"),
    (tc::Hold::Red, "a red light"),
    (tc::Hold::NoGrant, "a line without a grant"),
    (tc::Hold::BoxExit, "in a box, no room beyond"),
    (tc::Hold::Merge, "a lot exit, no room on the road"),
    (tc::Hold::Arrival, "its arrival"),
    (tc::Hold::Other, "other"),
];

fn hold_name(h: u8) -> &'static str {
    HOLDS.get(h as usize).map_or("?", |x| x.1)
}

const WAIT_HOLDS: [u8; 8] = [1, 2, 3, 4, 5, 6, 7, 8];
const STAND_HOLDS: [u8; 7] = [16, 17, 18, 19, 20, 21, 22];

/// End states of a trip at the window's end.
const ENDS: [&str; 8] = [
    "finished",
    "waiting at its origin",
    "cancelled: no seat",
    "cancelled: no route",
    "cancelled: other",
    "on a road or in a box",
    "in a lot",
    "not created in the window",
];

type LaneKey = (u32, u8, u8);

#[derive(Default)]
struct Account {
    start: f64,
    end: f64,
    created: Vec<f64>,
    origin: Vec<u32>,
    launched: Vec<Option<f64>>,
    /// 0 none, 1 delivered, 2 + CancelReason index.
    ended: Vec<u8>,
    /// Per trip: vehicle-ticks per hold while waiting.
    wait_holds: Vec<[u32; 9]>,
    /// Per building: vehicle-ticks per hold.
    by_building: HashMap<u32, [u64; 9]>,
    hold_total: [u64; 9],
    /// Per trip: the last state seen.
    state: Vec<tc::VehicleState>,
    /// Per trip: since when it stands (s), if it stands.
    stand_since: Vec<Option<f64>>,
    /// Standing over 5 min, vehicle-seconds: per segment (or box junction + 1e6), per hold.
    stand_seg: HashMap<u32, (f64, [f64; 23])>,
    stand_own: [f64; 23],
    stand_head: [f64; 23],
    stand_frame_s: f64,
    /// Sealed jams: at each frame end, (vehicles in cycles, cycles); the max; at the end.
    sealed_max: (usize, usize, f64),
    sealed_end: (usize, usize),
    sealed_examples: Vec<String>,
    over5_end: usize,
    over5_max: (usize, f64),
}

impl Account {
    fn new(day: &Day, start: f64, end: f64) -> Self {
        let n = day.script.trips.len();
        Account {
            start,
            end,
            created: day
                .script
                .created_at
                .iter()
                .map(|t| t.as_secs_f64())
                .collect(),
            origin: day.script.trips.iter().map(|t| t.origin.0).collect(),
            launched: vec![None; n],
            ended: vec![0; n],
            wait_holds: vec![[0; 9]; n],
            state: vec![tc::VehicleState::Free; n],
            stand_since: vec![None; n],
            ..Default::default()
        }
    }
}

fn lane_key(p: &tc::Place) -> Option<LaneKey> {
    match *p {
        tc::Place::Road {
            segment,
            direction,
            lane,
            ..
        } => Some((segment, direction.index() as u8, lane)),
        _ => None,
    }
}

impl Observer for Account {
    fn wants_ticks(&self) -> bool {
        true
    }

    fn tick(&mut self, _t: &TickCtx, out: &tc::StepOutput) {
        let now = out.now.as_secs_f64();
        for v in out.vehicles {
            let i = v.trip.0 as usize;
            if i >= self.launched.len() {
                continue;
            }
            match v.state {
                tc::VehicleState::WaitingAtOrigin => {
                    let h = v.hold as usize;
                    if h < 9 {
                        self.wait_holds[i][h] += 1;
                        self.by_building.entry(self.origin[i]).or_default()[h] += 1;
                        self.hold_total[h] += 1;
                    }
                }
                tc::VehicleState::OnRoad | tc::VehicleState::InBox | tc::VehicleState::InLot
                    if self.launched[i].is_none() =>
                {
                    self.launched[i] = Some(now);
                }
                _ => {}
            }
        }
    }

    fn frame(&mut self, f: &Frame, out: &tc::StepOutput) {
        let now = f.now.as_secs_f64();
        for e in out.events {
            match e.event {
                tc::Event::Delivered { trip, .. } => {
                    if let Some(x) = self.ended.get_mut(trip.0 as usize) {
                        *x = 1;
                    }
                }
                tc::Event::Cancelled { trip, reason } => {
                    if let Some(x) = self.ended.get_mut(trip.0 as usize) {
                        *x = 2 + reason as u8;
                    }
                }
                _ => {}
            }
        }
        // Standing: at frame ends, weighted by the frame's length.
        let w = f.delta_s;
        let mut lane_front: HashMap<LaneKey, (f32, usize)> = HashMap::new();
        let mut lane_back: HashMap<LaneKey, (f32, usize)> = HashMap::new();
        for (slot, v) in out.vehicles.iter().enumerate() {
            let i = v.trip.0 as usize;
            if i >= self.state.len() {
                continue;
            }
            self.state[i] = v.state;
            let on = matches!(
                v.state,
                tc::VehicleState::OnRoad | tc::VehicleState::InBox | tc::VehicleState::InLot
            );
            if !on {
                self.stand_since[i] = None;
                continue;
            }
            if v.speed_m_s < 0.05 {
                if self.stand_since[i].is_none() {
                    self.stand_since[i] = Some(now);
                }
            } else {
                self.stand_since[i] = None;
            }
            if let tc::Place::Road { offset_m, .. } = v.place {
                let k = lane_key(&v.place).unwrap();
                let f = lane_front.entry(k).or_insert((f32::MIN, slot));
                if offset_m > f.0 {
                    *f = (offset_m, slot);
                }
                let b = lane_back.entry(k).or_insert((f32::MAX, slot));
                if offset_m < b.0 {
                    *b = (offset_m, slot);
                }
            }
        }
        if now <= self.start || now > self.end {
            return;
        }
        self.stand_frame_s += w;
        let over = |me: &Self, v: &tc::VehicleView| {
            me.stand_since
                .get(v.trip.0 as usize)
                .copied()
                .flatten()
                .is_some_and(|s| now - s > 300.0)
        };
        let mut n_over = 0usize;
        for v in out.vehicles.iter() {
            if (v.trip.0 as usize) >= self.state.len() || !over(self, v) {
                continue;
            }
            n_over += 1;
            let h = v.hold as usize;
            let seg = match v.place {
                tc::Place::Road { segment, .. } => segment,
                tc::Place::Box { junction, .. } => 1_000_000 + junction,
                tc::Place::Lot { lot, .. } => 2_000_000 + lot,
                tc::Place::Crossing { crossing, .. } => 3_000_000 + crossing,
                tc::Place::Nowhere => u32::MAX,
            };
            if h < 23 {
                self.stand_own[h] += w;
            }
            // The head of its queue: the front vehicle of its lane.
            let head = lane_key(&v.place)
                .and_then(|k| lane_front.get(&k))
                .map(|&(_, s)| out.vehicles[s].hold as usize)
                .unwrap_or(h);
            let e = self.stand_seg.entry(seg).or_default();
            e.0 += w;
            if head < 23 {
                e.1[head] += w;
                self.stand_head[head] += w;
            }
        }
        if n_over > self.over5_max.0 {
            self.over5_max = (n_over, now);
        }
        self.over5_end = n_over;
        // Sealed jams: lane -> the lane its front vehicle waits for (no grant or in a box),
        // when that lane's last vehicle stands near its start. A cycle of such lanes whose
        // front vehicles all stood over 5 minutes is sealed.
        let mut next: HashMap<LaneKey, LaneKey> = HashMap::new();
        let from_of_box = |j: u32, t: u32| -> Option<LaneKey> {
            let tn = f.network.junctions.get(j as usize)?.turns.get(t as usize)?;
            let si = f
                .network
                .segments
                .iter()
                .position(|s| s.id == tn.from_segment)?;
            Some((si as u32, tn.from_direction.index() as u8, tn.from_lane))
        };
        for v in out.vehicles.iter() {
            if (v.trip.0 as usize) >= self.state.len() || !over(self, v) {
                continue;
            }
            let Some(want) = lane_key(&v.wants) else {
                continue;
            };
            let from = match v.place {
                tc::Place::Road { .. } if matches!(v.hold, tc::Hold::NoGrant) => lane_key(&v.place),
                tc::Place::Box { junction, turn, .. } if matches!(v.hold, tc::Hold::BoxExit) => {
                    from_of_box(junction, turn)
                }
                _ => None,
            };
            let Some(from) = from else { continue };
            let full = lane_back.get(&want).is_some_and(|&(off, s)| {
                let b = &out.vehicles[s];
                off - b.length_m < 3.0 * b.length_m.max(4.0) && over(self, b)
            });
            if full {
                next.insert(from, want);
            }
        }
        let mut color: HashMap<LaneKey, u8> = HashMap::new();
        let mut cycles = 0usize;
        let mut in_cycles = 0usize;
        let keys: Vec<LaneKey> = {
            let mut k: Vec<_> = next.keys().copied().collect();
            k.sort();
            k
        };
        for &k0 in &keys {
            if color.contains_key(&k0) {
                continue;
            }
            let mut path = Vec::new();
            let mut k = k0;
            loop {
                match color.get(&k) {
                    Some(1) => {
                        // A cycle from k.
                        let at = path.iter().position(|&x| x == k).unwrap();
                        let cyc = &path[at..];
                        cycles += 1;
                        in_cycles += cyc.len();
                        if self.sealed_examples.len() < 6 && now > self.end - 1.0 {
                            self.sealed_examples.push(format!(
                                "at {now:.0} s: lanes (segment index, direction, lane) {cyc:?}"
                            ));
                        }
                        break;
                    }
                    Some(_) => break,
                    None => {}
                }
                color.insert(k, 1);
                path.push(k);
                match next.get(&k) {
                    Some(&n) => k = n,
                    None => break,
                }
            }
            for p in path {
                color.insert(p, 2);
            }
        }
        if in_cycles > self.sealed_max.0 {
            self.sealed_max = (in_cycles, cycles, now);
            if self.sealed_examples.len() < 6 && cycles > 0 {
                self.sealed_examples.push(format!(
                    "max so far at {now:.0} s: {cycles} cycles, {in_cycles} lanes"
                ));
            }
        }
        self.sealed_end = (in_cycles, cycles);
    }
}

/// The baseline's counting (data-v0.2 `counting`): a trip is on the roads from its first
/// sighting on a segment or in a box (here a frame end, 8 s; the baseline polled every
/// minute) to the end of its record or the window's end; finished if it reached a road and
/// ended inside the window.
#[derive(Default)]
pub struct TripTimes {
    first_road: Vec<Option<f64>>,
    end: Vec<Option<f64>>,
}

impl TripTimes {
    pub fn new(n: usize) -> Self {
        TripTimes {
            first_road: vec![None; n],
            end: vec![None; n],
        }
    }
}

impl Observer for TripTimes {
    fn frame(&mut self, f: &Frame, out: &tc::StepOutput) {
        for e in out.events {
            let t = match e.event {
                tc::Event::Delivered { trip, .. } | tc::Event::Cancelled { trip, .. } => trip,
                _ => continue,
            };
            if let Some(x) = self.end.get_mut(t.0 as usize) {
                x.get_or_insert(e.at.as_secs_f64());
            }
        }
        let _ = f;
    }

    fn wants_ticks(&self) -> bool {
        true
    }

    /// The first tick a trip's vehicle is on a road or in a box (every tick, not only at
    /// frame ends, so a short trip is not missed).
    fn tick(&mut self, _t: &TickCtx, out: &tc::StepOutput) {
        let now = out.now.as_secs_f64();
        for v in out.vehicles {
            if matches!(v.state, tc::VehicleState::OnRoad | tc::VehicleState::InBox) {
                if let Some(x) = self.first_road.get_mut(v.trip.0 as usize) {
                    x.get_or_insert(now);
                }
            }
        }
    }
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

/// (reached, finished, [p25, p50, p75, p90], vehicle-hours, hourly means, finished within
/// 2 s of reaching a road).
pub type TimesRow = (usize, usize, [f64; 4], f64, Vec<f64>, usize);

/// `polled`: read the trips as the baseline did, at a poll every minute from the window's
/// start: reached if seen on a road at a poll, the duration from the first poll it was seen
/// at to the first poll it was gone at.
pub fn trip_times(
    t: &TripTimes,
    window: (f64, f64),
    keep: &dyn Fn(usize) -> bool,
    polled: bool,
) -> TimesRow {
    let (w0, w1) = window;
    let hours = ((w1 - w0) / 3600.0).round() as usize;
    let mut hourly = vec![0.0; hours];
    let (mut reached, mut finished, mut vh, mut quick) = (0usize, 0usize, 0.0f64, 0usize);
    let poll = |x: f64| w0 + ((x - w0) / 60.0 - 1e-9).ceil().max(0.0) * 60.0;
    let mut d = Vec::new();
    for i in 0..t.first_road.len() {
        if !keep(i) {
            continue;
        }
        let Some(mut a) = t.first_road[i] else {
            continue;
        };
        let mut end = t.end[i];
        if polled {
            a = poll(a);
            if end.is_some_and(|b| b <= a) {
                continue;
            }
            end = end.map(poll);
        }
        reached += 1;
        let b = match end {
            Some(b) if b <= w1 => {
                finished += 1;
                d.push(b - a);
                if b - a <= 2.0 {
                    quick += 1;
                }
                b
            }
            _ => w1,
        };
        let (a, b) = (a.max(w0), b.min(w1));
        if b <= a {
            continue;
        }
        vh += (b - a) / 3600.0;
        let mut x = a;
        while x < b {
            let h = (((x - w0) / 3600.0) as usize).min(hours - 1);
            let he = (w0 + (h + 1) as f64 * 3600.0).min(b);
            hourly[h] += (he - x) / 3600.0;
            x = he;
        }
    }
    d.sort_by(|x, y| x.total_cmp(y));
    (
        reached,
        finished,
        [25.0, 50.0, 75.0, 90.0].map(|p| lin(&d, p)),
        vh,
        hourly,
        quick,
    )
}

fn end_state(a: &Account, i: usize) -> usize {
    if a.created[i] >= a.end || a.created[i] < a.start {
        return 7;
    }
    match a.ended[i] {
        1 => 0,
        x if x >= 2 => match x - 2 {
            1 => 2, // NoSeat
            0 => 3, // NoRoute
            _ => 4,
        },
        _ => match a.state[i] {
            tc::VehicleState::WaitingAtOrigin | tc::VehicleState::Scheduled => 1,
            tc::VehicleState::InLot => 6,
            tc::VehicleState::OnRoad | tc::VehicleState::InBox => 5,
            _ => 1,
        },
    }
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let dir = PathBuf::from(arg(&args, "--dir").unwrap_or_else(|| "data-v0.2".into()));
    let days: Vec<String> = arg(&args, "--days")
        .unwrap_or_else(|| "baseline_a,baseline_b".into())
        .split(',')
        .map(|s| s.to_string())
        .collect();
    let rules = arg(&args, "--rules").unwrap_or_else(|| "pressure".into());
    let tick: f64 = arg(&args, "--tick").map_or(2.0, |x| x.parse().unwrap());
    let hours: Option<f64> = arg(&args, "--hours").map(|h| h.parse().unwrap());
    let out_path =
        PathBuf::from(arg(&args, "--out").unwrap_or_else(|| "docs/m3_account.md".into()));
    let times_only = args.iter().any(|a| a == "--trip-times");
    let data = load_with(&dir, &LoadOpts::default()).expect("load the dataset");
    let net = &data.network;
    let mut md = String::new();
    let _ = writeln!(
        md,
        "# Milestone 3, step 1: why trips do not finish (the core at the kerb)\n\n\
         Generated by `cargo run --release -p traffic-bench --example m3_account`. The core \
         with the counters of `interface change: why a vehicle is held`; \
         {rules} signals, a {tick} s tick, 4 threads, frames at 30 fps (8 simulated s), the host \
         accepting every hand-over, `data-v0.2/` (vehicle types of the baseline days drawn by \
         the origin building's shares). Every trip starts at its building's kerb (no lots yet). \
         Release build, AMD Ryzen 7 7700X.\n"
    );
    for day in data.days.iter().filter(|d| days.contains(&d.name)) {
        let (start, wend) = day.window_s;
        let end_s = hours.map_or(wend, |h| start + h * 3600.0);
        let mut script = day.script.clone();
        script.inputs.retain(|(at, _)| at.as_secs_f64() < end_s);
        let sc = Scenario {
            network: net.clone(),
            edit: None,
            script,
            end_s,
            refuse_p: 0.0,
            host_seed: 1,
        };
        let r = match rules.as_str() {
            "actuated" => Rules::lane3(SignalKind::Actuated),
            _ => Rules::lane3(SignalKind::Pressure),
        };
        let mut core = Core::new(
            Config {
                tick_s: tick,
                threads: 4,
                max_vehicles: 40_000,
                seed: 1,
                record_tick_hashes: false,
                ..Default::default()
            },
            r,
        );
        let w = Instant::now();
        if times_only {
            let mut tt = TripTimes::new(day.script.trips.len());
            run(
                &mut core,
                &sc,
                &RunOpts::new(Schedule::FastestAt { fps: 30.0 }),
                &mut [&mut tt],
            );
            eprintln!("{}: {:.0} s wall", day.name, w.elapsed().as_secs_f64());
            times_report(&mut md, day, &tt, (start, end_s));
            continue;
        }
        let mut acc = Account::new(day, start, end_s);
        let res = run(
            &mut core,
            &sc,
            &RunOpts::new(Schedule::FastestAt { fps: 30.0 }),
            &mut [&mut acc],
        );
        eprintln!(
            "{}: {:.0} s wall, delivered {}, host errors {}",
            day.name,
            w.elapsed().as_secs_f64(),
            res.stats.delivered,
            res.host_errors
        );
        report(&mut md, net, day, &acc);
    }
    std::fs::write(&out_path, md).expect("write the account");
    eprintln!("wrote {}", out_path.display());
}

fn times_report(md: &mut String, day: &Day, t: &TripTimes, window: (f64, f64)) {
    let rows = |keep: &dyn Fn(usize) -> bool| {
        [
            trip_times(t, window, keep, true),
            trip_times(t, window, keep, false),
        ]
    };
    let all = rows(&|_| true);
    let ns = rows(&|i| !day.same_segment[i]);
    let b = day.baseline.as_ref();
    let base_row = |v: Option<&serde_json::Value>| -> String {
        let Some(v) = v else { return "-".into() };
        let d = &v["trip_duration_s"];
        let h: Vec<f64> = v["vehicles_on_roads_mean_per_hour"]
            .as_array()
            .map(|a| a.iter().filter_map(|x| x["vehicles"].as_f64()).collect())
            .unwrap_or_default();
        format!(
            "{} | {} | {} / {} / {} / {} | {:.0} | {:.0} ({:.0}) |",
            v["trips_reached_a_road"],
            v["trips_finished"],
            d["p25"],
            d["p50"],
            d["p75"],
            d["p90"],
            v["vehicle_hours"].as_f64().unwrap_or(f64::NAN),
            h.iter().sum::<f64>() / h.len().max(1) as f64,
            h.iter().cloned().fold(f64::NAN, f64::max)
        )
    };
    let ours = |r: &TimesRow| {
        format!(
            "{} | {} | {:.0} / {:.0} / {:.0} / {:.0} | {:.0} | {:.0} ({:.0}) | {}",
            r.0,
            r.1,
            r.2[0],
            r.2[1],
            r.2[2],
            r.2[3],
            r.3,
            r.4.iter().sum::<f64>() / r.4.len().max(1) as f64,
            r.4.iter().cloned().fold(f64::NAN, f64::max),
            r.5
        )
    };
    let _ = writeln!(
        md,
        "| {d} | all trips | **baseline** | {} |\n| {d} | all trips | the core, polled as the baseline | {} |\n| {d} | all trips | the core, every tick | {} |\n| {d} | without same-segment trips | **baseline** | {} |\n| {d} | without same-segment trips | the core, polled as the baseline | {} |\n| {d} | without same-segment trips | the core, every tick | {} |",
        base_row(b),
        ours(&all[0]),
        ours(&all[1]),
        base_row(b.map(|x| &x["without_first_candidate_on_origin_segment"])),
        ours(&ns[0]),
        ours(&ns[1]),
        d = day.name,
    );
}

fn report(md: &mut String, net: &tc::Network, day: &Day, a: &Account) {
    let n = a.created.len();
    let _ = writeln!(md, "## {}\n", day.name);
    // ---- 1. end states, all and by creation hour.
    let mut tot = [0usize; 8];
    let mut tot_ns = [0usize; 8];
    let hours = ((a.end - a.start) / 3600.0).ceil() as usize;
    let mut by_hour = vec![[0usize; 8]; hours + 1];
    for i in 0..n {
        let e = end_state(a, i);
        tot[e] += 1;
        if !day.same_segment[i] {
            tot_ns[e] += 1;
        }
        let h = ((a.created[i] - a.start) / 3600.0).floor();
        let h = if h < 0.0 {
            hours
        } else {
            (h as usize).min(hours)
        };
        by_hour[h][e] += 1;
    }
    let _ = writeln!(
        md,
        "### 1. Every loaded trip by its state at the window's end\n\n{} trips loaded (the \
         dataset's trips with a candidate list); window {:.0} to {:.0} s.\n",
        n, a.start, a.end
    );
    let _ = writeln!(
        md,
        "| end state | all trips | without same-segment trips |\n|---|---|---|"
    );
    for k in 0..8 {
        let _ = writeln!(md, "| {} | {} | {} |", ENDS[k], tot[k], tot_ns[k]);
    }
    let _ = writeln!(
        md,
        "\nBy the hour the trip was created (hour 0 starts at the window's start):\n\n| hour | {} |\n|{}",
        ENDS.join(" | "),
        "---|".repeat(9)
    );
    for (h, row) in by_hour.iter().enumerate().take(hours) {
        let cells: Vec<String> = row.iter().map(|x| x.to_string()).collect();
        let _ = writeln!(md, "| {h} | {} |", cells.join(" | "));
    }
    // ---- 2. waiting trips: why not launched.
    let _ = writeln!(
        md,
        "\n### 2. Trips waiting at their origin: why the launch did not happen, at every tick\n\n\
         Vehicle-ticks a trip spent waiting, by the reason the core gave (`VehicleView.hold`), \
         over all trips that waited:\n\n| reason | vehicle-ticks | share |\n|---|---|---|"
    );
    let all: u64 = a.hold_total.iter().sum();
    for &h in &WAIT_HOLDS {
        let x = a.hold_total[h as usize];
        if x > 0 {
            let _ = writeln!(
                md,
                "| {} | {} | {:.1} % |",
                hold_name(h),
                x,
                100.0 * x as f64 / all.max(1) as f64
            );
        }
    }
    // Over the trips still waiting at the end only.
    let mut end_wait = [0u64; 9];
    for i in 0..n {
        if end_state(a, i) == 1 {
            for h in 0..9 {
                end_wait[h] += a.wait_holds[i][h] as u64;
            }
        }
    }
    let ew: u64 = end_wait.iter().sum();
    let _ = writeln!(
        md,
        "\nThe same over the trips still waiting at the end only ({} vehicle-ticks): {}.\n",
        ew,
        WAIT_HOLDS
            .iter()
            .filter(|&&h| end_wait[h as usize] > 0)
            .map(|&h| format!(
                "{} {:.1} %",
                hold_name(h),
                100.0 * end_wait[h as usize] as f64 / ew.max(1) as f64
            ))
            .collect::<Vec<_>>()
            .join(", ")
    );
    // Per building: the 20 with the most trips waiting at the end.
    let mut per_b: BTreeMap<u32, (usize, usize, usize)> = BTreeMap::new(); // created, launched, waiting
    let slots = ((a.end - a.start) / 600.0).ceil() as usize;
    let mut created10: HashMap<u32, Vec<u32>> = HashMap::new();
    let mut launched10: HashMap<u32, Vec<u32>> = HashMap::new();
    for i in 0..n {
        let b = a.origin[i];
        let e = per_b.entry(b).or_default();
        e.0 += 1;
        if a.launched[i].is_some() {
            e.1 += 1;
        }
        if end_state(a, i) == 1 {
            e.2 += 1;
        }
        let slot = |t: f64| (((t - a.start) / 600.0).floor().max(0.0) as usize).min(slots - 1);
        created10.entry(b).or_insert_with(|| vec![0; slots])[slot(a.created[i])] += 1;
        if let Some(t) = a.launched[i] {
            launched10.entry(b).or_insert_with(|| vec![0; slots])[slot(t)] += 1;
        }
    }
    let never: Vec<(u32, usize)> = per_b
        .iter()
        .filter(|(_, x)| x.1 == 0 && x.0 > 0)
        .map(|(b, x)| (*b, x.0))
        .collect();
    let _ = writeln!(
        md,
        "Buildings that launched no trip in the window: {} (their trips: {}): {}.\n\n",
        never.len(),
        never.iter().map(|x| x.1).sum::<usize>(),
        never
            .iter()
            .take(40)
            .map(|x| format!("{} ({})", x.0, x.1))
            .collect::<Vec<_>>()
            .join(", ")
    );
    let mut worst: Vec<(u32, (usize, usize, usize))> = per_b.into_iter().collect();
    worst.sort_by_key(|x| (std::cmp::Reverse(x.1 .2), x.0));
    let total_wait: usize = worst.iter().map(|x| x.1 .2).sum();
    let top: usize = worst.iter().take(20).map(|x| x.1 .2).sum();
    let _ = writeln!(
        md,
        "The 20 buildings with the most trips still waiting at the end ({top} of {total_wait}). \
         Per 10 minutes: the most trips created, the most launched, and the median launched in \
         the 10-minute slots in which its queue was not empty. Reasons: share of its waiting \
         vehicle-ticks.\n\n| building | trips | launched | waiting at the end | created per 10 min, most | launched per 10 min, most | launched per 10 min with a queue, median | reasons |\n|---|---|---|---|---|---|---|---|"
    );
    for (b, (c, l, wt)) in worst.iter().take(20) {
        let cr = &created10[b];
        let la = launched10.get(b).cloned().unwrap_or_else(|| vec![0; slots]);
        // Queue at each slot's start: created before minus launched before.
        let mut q = 0i64;
        let mut busy = Vec::new();
        for s in 0..slots {
            q += cr[s] as i64;
            if q > 0 {
                busy.push(la[s]);
            }
            q -= la[s] as i64;
        }
        busy.sort();
        let med = busy.get(busy.len() / 2).copied().unwrap_or(0);
        let hb = a.by_building.get(b).copied().unwrap_or_default();
        let ht: u64 = hb.iter().sum();
        let reasons: Vec<String> = WAIT_HOLDS
            .iter()
            .filter(|&&h| hb[h as usize] * 20 > ht)
            .map(|&h| {
                format!(
                    "{} {:.0} %",
                    hold_name(h),
                    100.0 * hb[h as usize] as f64 / ht.max(1) as f64
                )
            })
            .collect();
        let _ = writeln!(
            md,
            "| {b} | {c} | {l} | {wt} | {} | {} | {med} | {} |",
            cr.iter().max().unwrap(),
            la.iter().max().unwrap(),
            reasons.join(", ")
        );
    }
    // ---- 3. standing over 5 minutes.
    let tot_stand: f64 = a.stand_seg.values().map(|x| x.0).sum();
    let _ = writeln!(
        md,
        "\n### 3. Vehicles standing over 5 minutes\n\nSampled at frame ends, weighted by the \
         frame's length: {:.0} vehicle-hours stood beyond 5 minutes in the window. At the end \
         {} vehicles had stood over 5 minutes; the most at once {} (at {:.0} s).\n\nBehind what, \
         by the vehicle's own hold and by the hold of the front vehicle of its lane (the head of \
         its queue), share of the vehicle-time:\n\n| hold | own | head of its queue |\n|---|---|---|",
        tot_stand / 3600.0,
        a.over5_end,
        a.over5_max.0,
        a.over5_max.1
    );
    let so: f64 = a.stand_own.iter().sum();
    let sh: f64 = a.stand_head.iter().sum();
    for h in STAND_HOLDS.iter().map(|&h| h as usize).chain([0usize]) {
        if a.stand_own[h] > 0.0 || a.stand_head[h] > 0.0 {
            let _ = writeln!(
                md,
                "| {} | {:.1} % | {:.1} % |",
                hold_name(h as u8),
                100.0 * a.stand_own[h] / so.max(1e-9),
                100.0 * a.stand_head[h] / sh.max(1e-9)
            );
        }
    }
    let mut segs: Vec<(u32, (f64, [f64; 23]))> =
        a.stand_seg.iter().map(|(k, v)| (*k, *v)).collect();
    segs.sort_by(|x, y| y.1 .0.total_cmp(&x.1 .0).then(x.0.cmp(&y.0)));
    let top20: f64 = segs.iter().take(20).map(|x| x.1 .0).sum();
    let _ = writeln!(
        md,
        "\nThe 20 places with the most vehicle-time standing beyond 5 minutes ({:.0} % of it); a \
         segment is its index in `segments.json` order (its id in brackets), a box its junction \
         index. The holds are those of the head of each standing vehicle's queue:\n\n| place | vehicle-hours | head's hold (share) |\n|---|---|---|",
        100.0 * top20 / tot_stand.max(1e-9)
    );
    for (k, (t, hs)) in segs.iter().take(20) {
        let place = if *k >= 2_000_000 {
            format!("lot {}", k - 2_000_000)
        } else if *k >= 1_000_000 {
            format!("box of junction {}", k - 1_000_000)
        } else {
            format!("segment {} (id {})", k, net.segments[*k as usize].id.0)
        };
        let hs_s: Vec<String> = STAND_HOLDS
            .iter()
            .filter(|&&h| hs[h as usize] * 10.0 > *t)
            .map(|&h| format!("{} {:.0} %", hold_name(h), 100.0 * hs[h as usize] / t))
            .collect();
        let _ = writeln!(md, "| {place} | {:.1} | {} |", t / 3600.0, hs_s.join(", "));
    }
    let _ = writeln!(
        md,
        "\nSealed jams (a cycle of lanes, each front vehicle waiting for room in the next lane, \
         whose last vehicle stands at its start, all over 5 minutes): at the end {} lanes in {} \
         cycles; the most at once {} lanes in {} cycles (at {:.0} s).\n",
        a.sealed_end.0, a.sealed_end.1, a.sealed_max.0, a.sealed_max.1, a.sealed_max.2
    );
    for e in &a.sealed_examples {
        let _ = writeln!(md, "- {e}");
    }
    let _ = writeln!(md);
}
