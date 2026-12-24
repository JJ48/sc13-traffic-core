//! Milestone 3, step 2: the day with the lots against the kerb.
//!
//! usage: cargo run --release -p traffic-bench --example m3_lots -- --mode kerb|lots
//!        [--days baseline_a,baseline_b | baseline_c,baseline_d] [--dir DIR] [--rules actuated|pressure] [--tick 2] [--threads 2]
//!        [--hours H] [--out FILE] [--share P] [--signal maxg=450,allred=0,yclear=10] [--seed 1]
//!        [--room171] [--yield-lift S] [--left-release] [--chains]
//!        [--k3 l|m|l0|m0] [--off left_release,merge_exact,...]
//!
//! Since I1 row m's switches are the defaults; `--k3` sets a kept row's as it was measured,
//! and `--off` turns named defaults off (see the switch block in `main`). I2 removed seven
//! switches (their rules always on) and the rows that had them off.
//!
//! Modes: `kerb`, every trip at its building's kerb (its point at least a length plus the
//! spacing into its lane, or lane 1); `lots`, buildings with a lot launch and receive by their lot
//! curves (CONTRACT 14), the others at the kerb. Frames at 30 fps, the host accepting every
//! hand-over, the bench's checker on every frame. Observed every tick: when each trip leaves
//! its origin and first reaches a road; from the events, when it ends, and its seats.

use std::collections::HashMap;
use std::fmt::Write as _;
use std::path::PathBuf;
use std::time::Instant;

use tc::TrafficStep as _;
use traffic_bench::checks::{Checker, KINDS};
use traffic_bench::driver::{run, Frame, Observer, RunOpts, Scenario, TickCtx};
use traffic_bench::frames::Schedule;
use traffic_bench::loader::{self, load_with, Day, LoadOpts};
use traffic_bench::ticks::{HardBrakes, RedCrossings, CAUSES};
use traffic_bench::trips::Input;
use traffic_bench::viz;
use traffic_contract as tc;
use traffic_core::rules::actuated::{Actuated, ActuatedParams};
use traffic_core::rules::destination::{CandidateOrder, ChooserParams, TimeAndSeats};
use traffic_core::rules::pressure::{Pressure, PressureParams};
use traffic_core::rules::route::{MeasuredTimes, RouteParams};
use traffic_core::rules::signal_core::SignalTiming;
use traffic_core::rules::{Rules, SignalKind};
use traffic_core::{Config, Core, StepParams};

#[path = "e1/three_hours.rs"]
mod three_hours;

#[path = "viz/capture.rs"]
mod capture;

/// L1 (CONTRACT 27.5): `docs/lanes/plan.json` (`tools/lanes_plan.py`) as the core's lane table:
/// every approach in it is governed, and each lane may make the exits it lists; one with
/// `"first": true` is the lane's first choice (`LanePlan::prefer`).
fn load_lane_plan(path: &str) -> traffic_core::rules::lane_use::LanePlan {
    let dir = |s: &str| match s {
        "a_to_b" => tc::Direction::AToB,
        "b_to_a" => tc::Direction::BToA,
        _ => panic!("--lane-plan: direction {s}"),
    };
    let text = std::fs::read_to_string(path).expect("--lane-plan: read");
    let j: serde_json::Value = serde_json::from_str(&text).expect("--lane-plan: JSON");
    let mut plan = traffic_core::rules::lane_use::LanePlan::default();
    for a in j["approaches"].as_array().expect("--lane-plan: approaches") {
        let seg = a["segment"].as_u64().unwrap() as u32;
        let d = dir(a["direction"].as_str().unwrap());
        plan.govern(seg, d);
        for l in a["lanes"].as_array().unwrap() {
            let lane = l["lane"].as_u64().unwrap() as u8;
            for (_, e) in l["exits"].as_object().unwrap() {
                let to = (
                    e["exit_seg"].as_u64().unwrap() as u32,
                    dir(e["exit_dir"].as_str().unwrap()),
                );
                if e["first"].as_bool() == Some(true) {
                    plan.prefer((seg, d, lane), to);
                }
                plan.allow(
                    (seg, d, lane),
                    (to.0, to.1, e["exit_lane"].as_u64().unwrap() as u8),
                );
            }
        }
    }
    plan
}

fn arg(args: &[String], k: &str) -> Option<String> {
    args.iter()
        .position(|a| a == k)
        .and_then(|i| args.get(i + 1).cloned())
}

/// Per trip: when it left its origin, when it first stood on a road or in a box, when and
/// how it ended, its seats taken and given back; and the longest stand on a lot curve.
struct Trips {
    left: Vec<Option<f64>>,
    first_road: Vec<Option<f64>>,
    /// The recorder's reading: one look at the end of each frame (8 simulated s at the
    /// fastest setting): the first frame end at which the trip is on a road or in a box,
    /// and the frame end after its record ended (delivered or cancelled).
    seen_frame: Vec<Option<f64>>,
    gone_frame: Vec<Option<f64>>,
    end: Vec<Option<(f64, u8)>>,
    /// The seat group (id) a delivered trip was handed over at.
    delivered_at: Vec<Option<u32>>,
    taken: Vec<u32>,
    returned: Vec<u32>,
    held: Vec<bool>,
    waiting: Vec<bool>,
    /// At the last frame, why each waiting trip is held.
    wait_hold: Vec<tc::Hold>,
    lot_stand_max: f32,
    on_lots_max: u32,
    /// Standing on a lot curve since (diagnostics).
    lot_since: Vec<Option<f64>>,
}

impl Trips {
    fn new(n: usize) -> Self {
        Trips {
            left: vec![None; n],
            first_road: vec![None; n],
            seen_frame: vec![None; n],
            gone_frame: vec![None; n],
            end: vec![None; n],
            delivered_at: vec![None; n],
            taken: vec![0; n],
            returned: vec![0; n],
            held: vec![false; n],
            waiting: vec![false; n],
            wait_hold: vec![tc::Hold::None; n],
            lot_stand_max: 0.0,
            on_lots_max: 0,
            lot_since: vec![None; n],
        }
    }
}

impl Observer for Trips {
    fn wants_ticks(&self) -> bool {
        true
    }

    fn tick(&mut self, _t: &TickCtx, out: &tc::StepOutput) {
        let now = out.now.as_secs_f64();
        for v in out.vehicles {
            let i = v.trip.0 as usize;
            if i >= self.left.len() {
                continue;
            }
            match v.state {
                tc::VehicleState::OnRoad | tc::VehicleState::InBox => {
                    self.left[i].get_or_insert(now);
                    self.first_road[i].get_or_insert(now);
                }
                tc::VehicleState::InLot => {
                    self.left[i].get_or_insert(now);
                }
                _ => {}
            }
            if v.state == tc::VehicleState::InLot && v.speed_m_s < 0.05 {
                self.lot_since[i].get_or_insert(now);
            } else {
                self.lot_since[i] = None;
            }
        }
    }

    fn frame(&mut self, _f: &Frame, out: &tc::StepOutput) {
        let now = out.now.as_secs_f64();
        for v in out.vehicles {
            let i = v.trip.0 as usize;
            if i < self.seen_frame.len()
                && matches!(v.state, tc::VehicleState::OnRoad | tc::VehicleState::InBox)
            {
                self.seen_frame[i].get_or_insert(now);
            }
        }
        for e in out.events {
            if let tc::Event::Delivered { trip, .. } | tc::Event::Cancelled { trip, .. } = e.event {
                if let Some(g) = self.gone_frame.get_mut(trip.0 as usize) {
                    g.get_or_insert(now);
                }
            }
        }
        for e in out.events {
            let at = e.at.as_secs_f64();
            match e.event {
                tc::Event::SeatTaken { trip, .. } => self.taken[trip.0 as usize] += 1,
                tc::Event::SeatReturned { trip, .. } => self.returned[trip.0 as usize] += 1,
                tc::Event::Delivered { trip, seat_group } => {
                    self.delivered_at[trip.0 as usize].get_or_insert(seat_group.0);
                    self.end[trip.0 as usize].get_or_insert((at, 0));
                }
                tc::Event::Cancelled { trip, reason } => {
                    self.end[trip.0 as usize].get_or_insert((at, 1 + reason as u8));
                }
                _ => {}
            }
        }
        self.lot_stand_max = self.lot_stand_max.max(out.stats.lot_max_standing_s);
        self.on_lots_max = self.on_lots_max.max(out.stats.on_lot_curves);
        // The last frame's views say who still holds a seat and who still waits.
        self.held.fill(false);
        self.waiting.fill(false);
        for v in out.vehicles {
            let i = v.trip.0 as usize;
            if i < self.held.len() && v.state != tc::VehicleState::Free {
                self.held[i] = v.seat.is_some() && v.state != tc::VehicleState::Ended;
                self.waiting[i] = v.state == tc::VehicleState::WaitingAtOrigin;
                self.wait_hold[i] = v.hold;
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

/// How a trip's time on the roads is read.
#[derive(Clone, Copy)]
enum Reading {
    /// Every tick: first on a road or in a box, to its end event.
    Exact,
    /// The recorder's: one look per frame (8 s), the first-seen and gone times floored to
    /// whole minutes, the duration their difference.
    Framed,
}

/// The trips that reached a road (by the reading), those of them that finished in the
/// window, the finished trips' durations sorted, vehicle-hours and the hourly means.
fn trip_times(
    t: &Trips,
    window: (f64, f64),
    keep: &dyn Fn(usize) -> bool,
    how: Reading,
) -> (usize, usize, Vec<f64>, f64, Vec<f64>) {
    let (w0, w1) = window;
    let hours = ((w1 - w0) / 3600.0).round() as usize;
    let mut hourly = vec![0.0; hours];
    let (mut reached, mut finished, mut vh) = (0usize, 0usize, 0.0f64);
    let minute = |x: f64| (x / 60.0).floor() * 60.0;
    let mut d = Vec::new();
    for i in 0..t.first_road.len() {
        if !keep(i) {
            continue;
        }
        let (a, end) = match how {
            Reading::Exact => (t.first_road[i], t.end[i].map(|e| e.0)),
            Reading::Framed => (t.seen_frame[i].map(minute), t.gone_frame[i].map(minute)),
        };
        let Some(a) = a else {
            continue;
        };
        reached += 1;
        let b = match end {
            Some(b) if b <= w1 => {
                finished += 1;
                d.push(b - a);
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
    (reached, finished, d, vh, hourly)
}

/// K18: the turns back beyond a far-side stop on a divided segment.
fn k18_report(md: &mut String, core: &Core) {
    let st = core.turn_stats();
    let g = core.net.turn_groups;
    let _ = writeln!(
        md,
        "## K18: the turn back beyond a far-side stop on a divided road
"
    );
    let _ = writeln!(
        md,
        "- seat groups on divided segments: {} with a turn back beyond; without: {} one-way, {} no turn back from the far direction's innermost lane at its end, {} the far side reached otherwise",
        g[0], g[1], g[2], g[3]
    );
    let total: u64 = st.time_hist.iter().map(|&k| k as u64).sum();
    let q = |p: f64| -> String {
        if total == 0 {
            return "–".into();
        }
        let want = (p * total as f64).ceil().max(1.0) as u64;
        let mut acc = 0u64;
        for (b, &k) in st.time_hist.iter().enumerate() {
            acc += k as u64;
            if acc >= want {
                return if b == 63 {
                    "630+".into()
                } else {
                    format!("{}–{}", b * 10, b * 10 + 10)
                };
            }
        }
        "–".into()
    };
    let _ = writeln!(
        md,
        "- plans that chose the turn back: {}; deliveries after it: {}; seconds from the far direction's stop line to the delivery (10 s buckets): p50 {}, p90 {}, p99 {}",
        st.planned,
        st.made,
        q(0.5),
        q(0.9),
        q(0.99)
    );
    let mut js: Vec<(u32, usize)> = st
        .per_junction
        .iter()
        .enumerate()
        .filter(|(_, &k)| k > 0)
        .map(|(j, &k)| (k, j))
        .collect();
    js.sort_by(|a, b| b.0.cmp(&a.0).then(a.1.cmp(&b.1)));
    let tops: Vec<String> = js
        .iter()
        .take(10)
        .map(|&(k, j)| format!("{} {k}", core.net.junction_ids[j]))
        .collect();
    let _ = writeln!(
        md,
        "- deliveries after a turn back, by junction (junction id, count): {}
",
        tops.join(", ")
    );
}

/// K17 (CONTRACT 22.14): the crossings' counts, and the lot exits placed into the far
/// direction per road type (22.11, the question of 0.59).
fn k17_report(md: &mut String, core: &Core, net: &tc::Network, tick_s: f64) {
    let st = core.cross_stats();
    let e = core.net.cross_entries;
    let _ = writeln!(
        md,
        "## K17: the left across the road into a lot
"
    );
    let _ = writeln!(
        md,
        "- lot entries of either-direction seat groups: {} with a crossing; without: {} flipped, {} one-way, {} kerb on another segment, {} a strip between the directions, {} too near a junction (the turn's start within 12 m of the far lane's start, or a near zone at a lane's start), {} not a left turn of 60 to 120 degrees",
        e[0], e[1], e[2], e[3], e[4], e[5], e[6]
    );
    let reached = st.made + st.bound + st.not_inner;
    let pct = |k: u64| {
        if reached == 0 {
            0.0
        } else {
            100.0 * k as f64 / reached as f64
        }
    };
    let _ = writeln!(
        md,
        "- reached the point: {reached}; crossed {} ({:.1} %); the 17.3 bound fired {} ({:.1} %); not in the innermost lane {} ({:.1} %); near-side entries refused for a crosser {}; vehicle-ticks slowing for a crossing in use: on a lane it crosses {}, behind the crosser on its own lane {}",
        st.made,
        pct(st.made),
        st.bound,
        pct(st.bound),
        st.not_inner,
        pct(st.not_inner),
        st.near_refused,
        st.braked_for,
        st.braked_own
    );
    let total: u64 = st.wait_hist.iter().map(|&k| k as u64).sum();
    let q = |p: f64| -> String {
        if total == 0 {
            return "–".into();
        }
        let want = (p * total as f64).ceil().max(1.0) as u64;
        let mut acc = 0u64;
        for (b, &k) in st.wait_hist.iter().enumerate() {
            acc += k as u64;
            if acc >= want {
                return if b == 63 {
                    "315+".into()
                } else {
                    format!("{}–{}", b * 5, b * 5 + 5)
                };
            }
        }
        "–".into()
    };
    let _ = writeln!(
        md,
        "- wait to cross of those that crossed, s (5 s buckets): p50 {}, p90 {}, p99 {}",
        q(0.5),
        q(0.9),
        q(0.99)
    );
    let mins: Vec<(f64, usize)> = st
        .wait_ticks
        .iter()
        .enumerate()
        .filter(|(_, &t)| t > 0)
        .map(|(i, &t)| (t as f64 * tick_s / 60.0, i))
        .collect();
    let lane_min: f64 = mins.iter().map(|x| x.0).sum();
    let mut top = mins.clone();
    top.sort_by(|a, b| b.0.total_cmp(&a.0).then(a.1.cmp(&b.1)));
    let tops: Vec<String> = top
        .iter()
        .take(8)
        .map(|&(m, i)| format!("{} {:.0}", net.segments[i].id.0, m))
        .collect();
    let _ = writeln!(
        md,
        "- lane-minutes held by vehicles waiting to cross: {lane_min:.0} on {} segments; the most (segment id, lane-minutes): {}",
        mins.len(),
        tops.join(", ")
    );
    let mut by_type: std::collections::BTreeMap<u32, (u64, u32)> = Default::default();
    for (i, &k) in st.far_join.iter().enumerate() {
        if let Some(s) = net.segments.get(i) {
            let x = by_type.entry(s.road_type.0).or_default();
            x.0 += k as u64;
            x.1 += (k > 0) as u32;
        }
    }
    let rows: Vec<String> = by_type
        .iter()
        .filter(|(_, x)| x.0 > 0)
        .map(|(t, x)| format!("type {t}: {} on {} segments", x.0, x.1))
        .collect();
    let _ = writeln!(
        md,
        "- lot exits placed into the far direction (22.11), per road type: {}
",
        rows.join("; ")
    );
}

fn report(
    md: &mut String,
    mode: &str,
    day: &Day,
    net: &tc::Network,
    t: &Trips,
    c: &Checker,
    window: (f64, f64),
) {
    let (w0, w1) = window;
    let n = t.left.len();
    let created: Vec<f64> = day
        .script
        .created_at
        .iter()
        .map(|x| x.as_secs_f64())
        .collect();
    let in_window = |i: usize| created[i] >= w0 && created[i] < w1;
    let _ = writeln!(md, "## {} with {mode}\n", day.name);
    // ---- the origin
    let waiting: Vec<usize> = (0..n)
        .filter(|&i| in_window(i) && t.left[i].is_none() && t.end[i].is_none())
        .collect();
    let mut waits: Vec<f64> = (0..n)
        .filter(|&i| in_window(i))
        .filter_map(|i| t.left[i].map(|l| l - created[i]))
        .collect();
    waits.sort_by(|a, b| a.total_cmp(b));
    let mut cens: Vec<f64> = waits.clone();
    cens.extend(waiting.iter().map(|&i| w1 - created[i]));
    cens.sort_by(|a, b| a.total_cmp(b));
    let pc = |v: &[f64]| {
        format!(
            "{:.0} / {:.0} / {:.0} / {:.0}",
            lin(v, 50.0),
            lin(v, 90.0),
            lin(v, 99.0),
            v.last().copied().unwrap_or(f64::NAN)
        )
    };
    let mut by_end = [0usize; 8];
    for i in (0..n).filter(|&i| in_window(i)) {
        match t.end[i] {
            Some((at, k)) if at <= w1 => by_end[k as usize] += 1,
            _ => {}
        }
    }
    let _ = writeln!(
        md,
        "| measure | value |\n|---|---|\n\
         | trips created in the window | {} |\n\
         | **waiting at their origin at the window's end** | **{}** |\n\
         | origin wait of the trips that left, p50 / p90 / p99 / max, s | {} |\n\
         | origin wait counting the trips still waiting at the end, p50 / p90 / p99 / max, s | {} |\n\
         | delivered in the window | {} |\n\
         | cancelled: no route / no seat / no origin / edit / refused | {} / {} / {} / {} / {} |\n\
         | on a road, in a box or on a lot curve at the end | {} |\n\
         | most vehicles on lot curves at once; the longest stand on a lot curve, s | {} ; {:.0} |",
        (0..n).filter(|&i| in_window(i)).count(),
        waiting.len(),
        pc(&waits),
        pc(&cens),
        by_end[0],
        by_end[1],
        by_end[2],
        by_end[3],
        by_end[4],
        by_end[5],
        (0..n)
            .filter(|&i| in_window(i) && t.left[i].is_some() && t.end[i].is_none_or(|e| e.0 > w1))
            .count(),
        t.on_lots_max,
        t.lot_stand_max
    );
    // ---- why the trips still waiting are held
    let mut why: Vec<(String, usize)> = Vec::new();
    for &i in &waiting {
        let h = format!("{:?}", t.wait_hold[i]);
        match why.iter_mut().find(|x| x.0 == h) {
            Some(x) => x.1 += 1,
            None => why.push((h, 1)),
        }
    }
    why.sort_by(|a, b| b.1.cmp(&a.1).then(a.0.cmp(&b.0)));
    let why: Vec<String> = why.iter().map(|(h, k)| format!("{h} {k}")).collect();
    let _ = writeln!(
        md,
        "| the trips waiting at the end, by why held | {} |",
        why.join(", ")
    );
    // ---- the share delivered at a seat group of the trip's first id (CONTRACT 2.3)
    let gix: HashMap<u32, usize> = net
        .seat_groups
        .iter()
        .enumerate()
        .map(|(k, g)| (g.id.0, k))
        .collect();
    let dix: HashMap<u32, usize> = net
        .destinations
        .iter()
        .enumerate()
        .map(|(k, d)| (d.id.0, k))
        .collect();
    let (mut deliv, mut first) = (0usize, 0usize);
    for i in (0..n).filter(|&i| in_window(i)) {
        let Some(g) = t.delivered_at[i] else { continue };
        deliv += 1;
        let d0 = day.script.trips[i].candidates[0].0;
        let at = gix.get(&g).copied();
        if let (Some(at), Some(&d)) = (at, dix.get(&d0)) {
            if net.destinations[d].seat_groups.contains(&(at as u32)) {
                first += 1;
            }
        }
    }
    let _ = writeln!(
        md,
        "| delivered at a seat group of the trip's first id | {first} of {deliv} ({:.1} %) |",
        100.0 * first as f64 / deliv.max(1) as f64
    );
    // ---- seats: taken = given back + held, per trip
    let bad = (0..n)
        .filter(|&i| t.taken[i] != t.returned[i] + t.held[i] as u32)
        .count();
    let taken: u32 = t.taken.iter().sum();
    let _ = writeln!(
        md,
        "| seats taken; trips whose seats taken are not given back exactly once (or held) | {taken} ; {bad} |"
    );
    // ---- the checker
    let checks: Vec<String> = KINDS
        .iter()
        .zip(c.counts.iter())
        // CONTRACT 27.13 (d): lane overlaps and past_lane_end are always named, 0 included.
        .filter(|(n, &k)| k > 0 || **n == "lane overlap" || **n == "past_lane_end")
        .map(|(n, k)| format!("{n}: {k}"))
        .collect();
    let _ = writeln!(
        md,
        "| the checker (every frame) | {} |\n",
        if checks.is_empty() {
            "nothing flagged".to_string()
        } else {
            checks.join(", ")
        }
    );
    // ---- the worst buildings: the five with the highest 10-minute creation peak
    let bins = ((w1 - w0) / 600.0).ceil() as usize;
    let mut per: HashMap<u32, (Vec<u32>, Vec<u32>, usize)> = HashMap::new();
    for i in (0..n).filter(|&i| in_window(i)) {
        let b = day.script.trips[i].origin.0;
        let e = per
            .entry(b)
            .or_insert_with(|| (vec![0; bins], vec![0; bins], 0));
        e.0[((created[i] - w0) / 600.0) as usize] += 1;
        if let Some(l) = t.left[i] {
            if l < w1 {
                e.1[((l - w0) / 600.0) as usize] += 1;
            }
        } else if t.end[i].is_none() {
            e.2 += 1;
        }
    }
    let mut worst: Vec<(u32, u32, usize)> = per
        .iter()
        .map(|(&b, (c, _, _))| {
            let (k, m) = c
                .iter()
                .enumerate()
                .max_by_key(|&(k, &x)| (x, std::cmp::Reverse(k)))
                .map(|(k, &x)| (k, x))
                .unwrap_or((0, 0));
            (b, m, k)
        })
        .collect();
    worst.sort_by_key(|&(b, m, _)| (std::cmp::Reverse(m), b));
    worst.truncate(5);
    let _ = writeln!(
        md,
        "The five buildings with the highest 10-minute creation peak: trips created / launched \
         per 10 minutes, from the peak's 10 minutes on (hour 0 is the window's start), and those \
         still waiting at the end.\n\n\
         | building | peak at | +0 | +10 | +20 | +30 | +40 | +50 min | +60 | +90 | +120 | still waiting |\n\
         |---|---|---|---|---|---|---|---|---|---|---|---|"
    );
    for &(b, _, k) in &worst {
        let (c, l, w) = &per[&b];
        let cell = |j: usize| {
            if j < bins {
                format!("{} / {}", c[j], l[j])
            } else {
                "-".into()
            }
        };
        let _ = writeln!(
            md,
            "| {b} | {:.1} h | {} | {} | {} | {} | {} | {} | {} | {} | {} | {w} |",
            k as f64 / 6.0,
            cell(k),
            cell(k + 1),
            cell(k + 2),
            cell(k + 3),
            cell(k + 4),
            cell(k + 5),
            cell(k + 6),
            cell(k + 9),
            cell(k + 12)
        );
    }
    // ---- the day against the baseline
    let b = day.baseline.as_ref();
    let base = |v: Option<&serde_json::Value>| -> String {
        let Some(v) = v else { return "-".into() };
        let d = &v["trip_duration_s"];
        let h: Vec<f64> = v["vehicles_on_roads_mean_per_hour"]
            .as_array()
            .map(|a| a.iter().filter_map(|x| x["vehicles"].as_f64()).collect())
            .unwrap_or_default();
        format!(
            "{} | {} | {} / {} / {} / {} | {:.0} | {:.0} ({:.0})",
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
    let ours = |keep: &dyn Fn(usize) -> bool, how: Reading| {
        let r = trip_times(t, window, keep, how);
        let q = [25.0, 50.0, 75.0, 90.0].map(|p| lin(&r.2, p));
        format!(
            "{} | {} | {:.0} / {:.0} / {:.0} / {:.0} | {:.0} | {:.0} ({:.0})",
            r.0,
            r.1,
            q[0],
            q[1],
            q[2],
            q[3],
            r.3,
            r.4.iter().sum::<f64>() / r.4.len().max(1) as f64,
            r.4.iter().cloned().fold(f64::NAN, f64::max)
        )
    };
    let ns = |i: usize| !day.same_segment[i];
    let _ = writeln!(
        md,
        "\nThe day against the baseline. *Framed*: the recorder's reading, one look per frame \
         (8 simulated s), the first-seen and gone times floored to whole minutes, the duration \
         their difference; *exact*: every tick, first on a road to the end event.\n\n\
         | trips | source | reached a road | finished | duration p25 / p50 / p75 / p90, s | vehicle-hours | vehicles on the roads: mean (highest hour) |\n\
         |---|---|---|---|---|---|---|\n\
         | without same-segment trips | **baseline** | {} |\n\
         | without same-segment trips | {mode}, framed | {} |\n\
         | without same-segment trips | {mode}, exact | {} |\n\
         | all trips | **baseline** | {} |\n\
         | all trips | {mode}, framed | {} |\n\
         | all trips | {mode}, exact | {} |\n",
        base(b.map(|x| &x["without_first_candidate_on_origin_segment"])),
        ours(&ns, Reading::Framed),
        ours(&ns, Reading::Exact),
        base(b),
        ours(&|_| true, Reading::Framed),
        ours(&|_| true, Reading::Exact),
    );
    // The mean trip of the finished trips (read by the table of results). The recording's mean is not derivable: the dataset gives percentiles only.
    let mean = |how: Reading| {
        let r = trip_times(t, window, &|_| true, how);
        r.2.iter().sum::<f64>() / r.2.len().max(1) as f64
    };
    {
        let mut d = trip_times(t, window, &|_| true, Reading::Exact).2;
        d.sort_by(f64::total_cmp);
        let at = (d.len() * 95 / 100).min(d.len().max(1) - 1);
        eprintln!(
            "trip p95 exact {:.0} s",
            d.get(at).copied().unwrap_or(f64::NAN)
        );
    }
    let _ = writeln!(
        md,
        "\nThe mean trip of the finished trips, all trips: framed {:.0} s, exact {:.0} s (the \
         recording's mean is not derivable: the dataset gives its percentiles only).",
        mean(Reading::Framed),
        mean(Reading::Exact)
    );
    {
        let r = trip_times(t, window, &|_| true, Reading::Exact);
        let _ = writeln!(
            md,
            "Exact trip p95 / p99 / longest, all trips: {:.0} / {:.0} / {:.0} s.",
            lin(&r.2, 95.0),
            lin(&r.2, 99.0),
            lin(&r.2, 100.0)
        );
    }
    // ---- the short drives, framed, all trips seen on a road and ended (the recorded days'
    // figures of 2026-12-06)
    let (_, fin, d, _, _) = trip_times(t, window, &|_| true, Reading::Framed);
    let share =
        |m: f64| d.iter().filter(|&&x| x <= m * 60.0 + 0.5).count() as f64 / fin.max(1) as f64;
    let rec = match day.name.as_str() {
        "baseline_a" => "32938 | 30 | 1.9 % | 4.6 % | 16.1 % | 37",
        "baseline_b" => "36267 | 103 | 2.8 % | 5.0 % | 19.4 % | 26",
        _ => "- | - | - | - | - | -",
    };
    let (_, fin_ns, d_ns, _, _) = trip_times(t, window, &ns, Reading::Framed);
    let share_ns = |m: f64| {
        d_ns.iter().filter(|&&x| x <= m * 60.0 + 0.5).count() as f64 / fin_ns.max(1) as f64
    };
    let ss = |i: usize| day.same_segment[i];
    let (_, fin_ss, d_ss, _, _) = trip_times(t, window, &ss, Reading::Framed);
    let share_ss = |m: f64| {
        d_ss.iter().filter(|&&x| x <= m * 60.0 + 0.5).count() as f64 / fin_ss.max(1) as f64
    };
    let short_ns = format!(
        "| {mode}, without same-segment trips | {fin_ns} | {} | {:.1} % | {:.1} % | {:.1} % | {:.0} |\n| {mode}, same-segment trips only | {fin_ss} | {} | {:.1} % | {:.1} % | {:.1} % | {:.0} |",
        d_ns.iter().filter(|&&x| x < 0.5).count(),
        100.0 * share_ns(1.0),
        100.0 * share_ns(2.0),
        100.0 * share_ns(10.0),
        lin(&d_ns, 50.0) / 60.0,
        d_ss.iter().filter(|&&x| x < 0.5).count(),
        100.0 * share_ss(1.0),
        100.0 * share_ss(2.0),
        100.0 * share_ss(10.0),
        lin(&d_ss, 50.0) / 60.0
    );
    let ended_unseen = (0..n)
        .filter(|&i| t.seen_frame[i].is_none() && t.gone_frame[i].is_some_and(|g| g <= w1))
        .count();
    let _ = writeln!(
        md,
        "The short drives, framed (all trips seen on a road and ended in the window).\n\n\
         | source | seen and ended | 0 min | at most 1 min | at most 2 | at most 10 | median, min |\n\
         |---|---|---|---|---|---|---|\n\
         | **recorded** | {rec} |\n\
         | {mode} | {fin} | {} | {:.1} % | {:.1} % | {:.1} % | {:.0} |\n\
         {short_ns}\n\n\
         Ended in the window without ever being seen on a road at a frame end: {ended_unseen}.\n",
        d.iter().filter(|&&x| x < 0.5).count(),
        100.0 * share(1.0),
        100.0 * share(2.0),
        100.0 * share(10.0),
        lin(&d, 50.0) / 60.0
    );
}

/// The step wrapped so that after every call (one frame) the core's own state can be read:
/// the gridlock's anatomy. It changes nothing in the step.
struct Spy<'a> {
    /// Trips to print the core's view of, before a time (`--trace`).
    trace: Vec<(f64, Vec<u32>)>,
    core: &'a mut Core,
    a: Anatomy,
    /// With `Config::record_tick_hashes`: every tick's state hash folded in tick order
    /// (ticks, digest): equal digests mean the state was bit-identical at every tick.
    hashes: (u64, u64),
    /// The digest at every 1800th tick (an hour at 2 s): runs whose last ticks differ still
    /// compare on these.
    checkpoints: Vec<(u64, u64)>,
    /// `--watch TRIP,FROM_S,TO_S`.
    watch: Option<(u32, f64, f64)>,
    /// `--watch-full`: the whole `Core::debug_trip` at each frame of the watch.
    watch_full: bool,
    /// `--sig-watch J1,J2,FROM,TO` (K5): two junctions' signals and approaches at each frame
    /// from FROM to TO (seconds of the day).
    sig_watch: Option<(u32, u32, f64, f64)>,
    /// `--timing`: the wall time of each call of the core's own step, ns (reserved ahead,
    /// so the bench allocates nothing inside the timed calls).
    step_ns: Vec<u64>,
    /// `--timing`: the core's own phase times of each timed call (reserved with `step_ns`).
    phases: Vec<traffic_core::PhaseTimes>,
    /// `--timing`: plan jobs run in each timed call (reserved with `step_ns`).
    frame_jobs: Vec<u32>,
    /// E10 (the per-tick constants at another tick): frames whose last tick left plan jobs
    /// waiting (`StepParams::plan_budget`), the most left, and the frames seen.
    plans_wait: (u64, u32, u64),
    /// `--sigstats` (K6): the day's vehicle lengths (shortest, median, longest), then the
    /// counts (built at the first frame, once the core has its network).
    sigs: Option<(f32, f32, f32)>,
    sigstats: Option<SigStats>,
    /// `--lane-census L` (K7): per frame, why a join into lane L would find it taken.
    census: Option<LaneCensus>,
    /// `--left-heads` (CONTRACT 25.2).
    left_heads: Option<LeftHeads>,
    /// `--lane-probe SEG:DIR:FROM:TO` (L1, case 4): why vehicles on one road direction stay in
    /// their lane.
    probe: Option<LaneProbe>,
    /// `--follow B1,B2,...` (K11): what these buildings' launches wait for, to the end.
    follow: Option<Follow>,
    /// `--sigshare J` (K12): the signals' light shares, and junction J's greens.
    sigshare: Option<SigShare>,
    /// `--flows PREFIX` (K9): the step's entries per trip, its first routes and hourly
    /// snapshots, written to files for the comparison with data-v0.5's `flows/`.
    flows: Option<Flows>,
    /// `--viz FILE` (V1): the replay file.
    viz: Option<VizRun>,
    /// The lane overlaps from the core's own lists, each with both vehicles' recent events.
    ovl: OvTrace,
    /// `--cycle-origin S` (the embedded day's rung 2, `--rules recorded` only): at the first
    /// step's end at or past S s, every signal is set up anew with group 0 green, the
    /// seconds past S already in it (as the host sets its signals up when its state loads).
    cycle_origin: Option<f64>,
}

/// The overlap trace: at every frame, the core's own lane lists are checked as the bench's
/// checker checks the step's output (a front more than 5 cm past the hindmost rear ahead of
/// it on its lane). Each pair is printed when it first overlaps (an `OVL` line), with both
/// vehicles' state and recent events, and counted at every frame it overlaps: the count is
/// comparable with the checker's lane overlaps. Boxes and lot curves are not looked at.
#[derive(Default)]
struct OvTrace {
    /// Per slot: (trip, lane, s, node) at the last frame.
    last: Vec<(u32, u32, f32, u32)>,
    /// The pairs overlapping at the last frame (trip ahead, trip behind).
    open: Vec<(u32, u32)>,
    /// Pair-frames overlapping (as the checker counts) and distinct pairs.
    pair_frames: u64,
    pairs: u64,
}

impl OvTrace {
    fn frame(&mut self, c: &Core) {
        use traffic_core::state::Phase;
        let net = &c.net;
        let mut now_open = Vec::new();
        for l in 0..net.lanes.len() as u32 {
            let ln = &net.lanes[l as usize];
            if ln.is_box() || ln.is_lot() {
                continue;
            }
            let mut hind: Option<(f32, usize)> = None;
            for &x in c.lists.lane(l) {
                let x = x as usize;
                let v = &c.veh[x];
                if v.phase != Phase::Driving {
                    continue;
                }
                if let Some((rear, a)) = hind {
                    if v.s > rear + 0.05 {
                        let key = (c.veh[a].trip.trip.0, v.trip.trip.0);
                        self.pair_frames += 1;
                        now_open.push(key);
                        if !self.open.contains(&key) {
                            self.pairs += 1;
                            self.print(c, l, a, x, v.s - rear);
                        }
                    }
                }
                let r = v.s - v.trip.vehicle.length_m;
                hind = match hind {
                    Some((hr, ha)) if hr < r => Some((hr, ha)),
                    _ => Some((r, x)),
                };
            }
        }
        self.open = now_open;
        if self.last.len() < c.veh.len() {
            self.last
                .resize(c.veh.len(), (u32::MAX, u32::MAX, 0.0, u32::MAX));
        }
        for (i, v) in c.veh.iter().enumerate() {
            self.last[i] = if v.phase == Phase::Driving {
                (v.trip.trip.0, v.lane, v.s, net.lanes[v.lane as usize].node)
            } else {
                (u32::MAX, u32::MAX, 0.0, u32::MAX)
            };
        }
    }

    fn print(&self, c: &Core, l: u32, a: usize, b: usize, amount: f32) {
        let net = &c.net;
        let ln = &net.lanes[l as usize];
        let seg = net.node_segment[ln.node as usize];
        let ago = |t: u64| {
            if t == u64::MAX || t > c.ticks {
                -1
            } else {
                (c.ticks - t) as i64
            }
        };
        let one = |i: usize| {
            let v = &c.veh[i];
            let (lt, ll, ls, ln_) = self.last.get(i).copied().unwrap_or((u32::MAX, 0, 0.0, 0));
            let before = if lt == v.trip.trip.0 {
                let same_node = ln_ == ln.node;
                format!(
                    "lane {} s {:.1}{}",
                    if ll == l {
                        "same".to_string()
                    } else {
                        format!("{ll}")
                    },
                    ls,
                    if ll != l && same_node {
                        " (changed lanes)"
                    } else if !same_node {
                        " (other node)"
                    } else {
                        ""
                    }
                )
            } else {
                "not driving".to_string()
            };
            format!(
                "trip {} slot {} s {:.2} len {:.2} v {:.2} lat {:.2} | last frame: {} | ago (ticks): cross {} launch {} plan {} head_plan {} created {} | ask_lane {} answer {} let_node {} prev_lane {} ncommit {} flags {:#x} start {:?}",
                v.trip.trip.0,
                i,
                v.s,
                v.trip.vehicle.length_m,
                v.v,
                v.lat,
                before,
                ago(v.cross_tick),
                ago(v.launch_tick),
                ago(v.plan_tick),
                ago(v.head_plan_tick),
                ago(v.created_tick),
                v.ask_lane as i64,
                v.answer as i64,
                v.let_node as i64,
                v.prev_lane as i64,
                v.ncommit,
                v.flags,
                v.trip.start
            )
        };
        eprintln!(
            "OVL tick {} t {:.0} lane {l} seg {seg} dir {} lane_no {} len {:.1} overlap {amount:.2} m\n  ahead:  {}\n  behind: {}",
            c.ticks,
            c.ticks as f64 * c.cfg.tick_s,
            ln.node & 1,
            ln.lane_no,
            ln.length,
            one(a),
            one(b)
        );
    }
}

/// `--ov-ticks` (the overlap trace by kind): the core's own lane lists checked at every tick,
/// as the checker checks frames (a Driving vehicle's front past the hindmost rear ahead of it
/// on a road lane). A pair is classed at its first tick by what the vehicle that came onto the
/// lane last did since the tick before: the listed kinds.
#[derive(Default)]
struct OvTick {
    /// Per slot, the last two ticks: (trip, lane, s, driving).
    hist: Vec<[(u32, u32, f32, bool); 2]>,
    open: Vec<(u32, u32, u8)>,
    /// Per kind: pairs, pair-ticks.
    kinds: [(u64, u64); OV_KINDS.len()],
    /// CONTRACT 27.13 (c) by tick: vehicle-ticks past their lane's end, the trips that ever
    /// were, and how each got there (0 a lane change, 1 on its own lane, 2 came on otherwise).
    past_ticks: u64,
    past_trips: Vec<u32>,
    past_how: [u64; 3],
}

const OV_KINDS: [&str; 9] = [
    "lane change into an occupied place",
    "let-in (a lane change answered)",
    "pairing's exit lane (two entry lanes, one exit lane)",
    "exit from a box onto a vehicle (one entry lane)",
    "join from a lot",
    "re-plan at the line",
    "carried past a lane's end (s beyond the lane it was on)",
    "on the lane, nobody came in (following)",
    "other",
];

impl OvTick {
    fn tick(&mut self, c: &Core) {
        use traffic_core::state::Phase;
        let net = &c.net;
        if self.hist.len() < c.veh.len() {
            self.hist
                .resize(c.veh.len(), [(u32::MAX, u32::MAX, 0.0, false); 2]);
        }
        let mut now_open = Vec::new();
        for l in 0..net.lanes.len() as u32 {
            let ln = &net.lanes[l as usize];
            if ln.is_box() || ln.is_lot() {
                continue;
            }
            let mut hind: Option<(f32, usize)> = None;
            for &x in c.lists.lane(l) {
                let x = x as usize;
                let v = &c.veh[x];
                if v.phase != Phase::Driving {
                    continue;
                }
                if let Some((rear, a)) = hind {
                    if v.s > rear + 0.05 {
                        let key = (c.veh[a].trip.trip.0, v.trip.trip.0);
                        let k = match self.open.iter().find(|o| (o.0, o.1) == key) {
                            Some(o) => o.2,
                            None => {
                                let k = self.class(c, l, a, x);
                                self.kinds[k as usize].0 += 1;
                                self.print(c, l, a, x, v.s - rear, k);
                                k
                            }
                        };
                        self.kinds[k as usize].1 += 1;
                        now_open.push((key.0, key.1, k));
                    }
                }
                let r = v.s - v.trip.vehicle.length_m;
                hind = match hind {
                    Some((hr, ha)) if hr < r => Some((hr, ha)),
                    _ => Some((r, x)),
                };
            }
        }
        self.open = now_open;
        for (i, v) in c.veh.iter().enumerate() {
            if v.phase != Phase::Driving || v.lane == u32::MAX {
                continue;
            }
            let ln = &net.lanes[v.lane as usize];
            if ln.is_box() || ln.is_lot() || v.s <= ln.length + 0.01 {
                continue;
            }
            self.past_ticks += 1;
            if !self.past_trips.contains(&v.trip.trip.0) {
                self.past_trips.push(v.trip.trip.0);
                let how = match self.before(c, i, 0) {
                    Some((pl, _)) if pl != v.lane && net.lanes[pl as usize].node == ln.node => 0,
                    Some((pl, _)) if pl == v.lane => 1,
                    _ => 2,
                };
                self.past_how[how] += 1;
                if self.past_trips.len() <= 40 {
                    let hist = |back: usize| match self.before(c, i, back) {
                        Some((pl, ps)) => format!(
                            "lane {pl} (len {:.2}, node {}) s {ps:.2}",
                            net.lanes[pl as usize].length, net.lanes[pl as usize].node as i64
                        ),
                        None => "not driving".to_string(),
                    };
                    eprintln!(
                        "PASTT tick {} t {:.0} trip {} lane {} seg {} dir {} lane_no {} len {:.2} s {:.2} past {:.2} v {:.2} how {how} | t-1: {} | t-2: {}",
                        c.ticks,
                        c.ticks as f64 * c.cfg.tick_s,
                        v.trip.trip.0,
                        v.lane,
                        net.node_segment[ln.node as usize],
                        ln.node & 1,
                        ln.lane_no,
                        ln.length,
                        v.s,
                        v.s - ln.length,
                        v.v,
                        hist(0),
                        hist(1)
                    );
                }
            }
        }
        for (i, v) in c.veh.iter().enumerate() {
            let h = &mut self.hist[i];
            h[1] = h[0];
            h[0] = (v.trip.trip.0, v.lane, v.s, v.phase == Phase::Driving);
        }
    }

    /// The state of slot `i` at the tick before (the history is shifted after the check).
    fn before(&self, c: &Core, i: usize, back: usize) -> Option<(u32, f32)> {
        let h = self.hist.get(i)?[back];
        (h.0 == c.veh[i].trip.trip.0 && h.3).then_some((h.1, h.2))
    }

    fn class(&self, c: &Core, l: u32, a: usize, b: usize) -> u8 {
        let net = &c.net;
        let node = net.lanes[l as usize].node;
        let came = |i: usize| self.before(c, i, 0).is_none_or(|(pl, _)| pl != l);
        let kind_of = |m: usize, o: usize| -> u8 {
            let v = &c.veh[m];
            let recent = |t: u64| t != u64::MAX && t <= c.ticks && c.ticks - t <= 1;
            let Some((pl, ps)) = self.before(c, m, 0) else {
                return 4;
            };
            let pln = &net.lanes[pl as usize];
            if pln.is_lot() {
                return 4;
            }
            if !pln.is_box() && ps > pln.length + 0.01 {
                return 6;
            }
            if recent(v.plan_tick) || recent(v.head_plan_tick) {
                return 5;
            }
            if !pln.is_box() && pln.node == node {
                let ov = &c.veh[o];
                return if ov.answer == m as u32 || v.ask_lane == l {
                    1
                } else {
                    0
                };
            }
            if pln.is_box() {
                let from = net.movements[pln.movement as usize].from_lane;
                let ov = &c.veh[o];
                let o_from =
                    if ov.prev_lane != u32::MAX && net.lanes[ov.prev_lane as usize].is_box() {
                        net.movements[net.lanes[ov.prev_lane as usize].movement as usize].from_lane
                    } else {
                        u32::MAX
                    };
                return if o_from != u32::MAX && o_from != from {
                    2
                } else {
                    3
                };
            }
            // A road lane of another node the tick before: through a whole box in one tick.
            6
        };
        match (came(a), came(b)) {
            (_, true) => kind_of(b, a),
            (true, false) => kind_of(a, b),
            (false, false) => 7,
        }
    }

    fn print(&self, c: &Core, l: u32, a: usize, b: usize, amount: f32, k: u8) {
        let net = &c.net;
        let ln = &net.lanes[l as usize];
        let seg = net.node_segment[ln.node as usize];
        let one = |i: usize| {
            let v = &c.veh[i];
            let hist = |back: usize| match self.before(c, i, back) {
                Some((pl, ps)) => {
                    let p = &net.lanes[pl as usize];
                    format!(
                        "lane {pl} ({}, node {}, len {:.2}) s {ps:.2}",
                        if p.is_box() {
                            "box"
                        } else if p.is_lot() {
                            "lot"
                        } else {
                            "road"
                        },
                        p.node as i64,
                        p.length
                    )
                }
                None => "not driving".to_string(),
            };
            format!(
                "trip {} slot {i} s {:.2} len {:.2} v {:.2} lat {:.2} prev_lane {} | t-1: {} | t-2: {} | plan {} head_plan {} cross {} launch {} | ask_lane {} answer {}",
                v.trip.trip.0,
                v.s,
                v.trip.vehicle.length_m,
                v.v,
                v.lat,
                v.prev_lane as i64,
                hist(0),
                hist(1),
                v.plan_tick as i64 - c.ticks as i64,
                v.head_plan_tick as i64 - c.ticks as i64,
                v.cross_tick as i64 - c.ticks as i64,
                v.launch_tick as i64 - c.ticks as i64,
                v.ask_lane as i64,
                v.answer as i64
            )
        };
        eprintln!(
            "OVT tick {} t {:.0} kind {k} ({}) lane {l} seg {seg} dir {} lane_no {} len {:.2} overlap {amount:.2} m\n  ahead:  {}\n  behind: {}",
            c.ticks,
            c.ticks as f64 * c.cfg.tick_s,
            OV_KINDS[k as usize],
            ln.node & 1,
            ln.lane_no,
            ln.length,
            one(a),
            one(b)
        );
    }

    fn finish(&self, day: &str) {
        for (k, (p, t)) in self.kinds.iter().enumerate() {
            if *p > 0 {
                eprintln!(
                    "OVK {day} kind {k} ({}): {p} pairs, {t} pair-ticks",
                    OV_KINDS[k]
                );
            }
        }
        eprintln!(
            "PASTK {day} past_lane_end by tick: {} vehicle-ticks, {} vehicles (by a lane change {}, on their own lane {}, came on otherwise {})",
            self.past_ticks,
            self.past_trips.len(),
            self.past_how[0],
            self.past_how[1],
            self.past_how[2]
        );
    }
}

impl Spy<'_> {
    fn after(&mut self) {
        if let Some(o) = self.cycle_origin {
            let now = self.core.now().as_secs_f64();
            if now >= o {
                for s in self.core.sig.iter_mut() {
                    s.phase = traffic_core::rules::SignalPhase::Green0;
                    s.in_phase_s = (now - o) as f32;
                }
                eprintln!(
                    "CYCLE_ORIGIN set at {now:.0} s ({} signals)",
                    self.core.sig.len()
                );
                self.cycle_origin = None;
            }
        }
        self.ovl.frame(self.core);
        let w = self.core.plans_waiting();
        self.plans_wait.2 += 1;
        if w > 0 {
            self.plans_wait.0 += 1;
            self.plans_wait.1 = self.plans_wait.1.max(w);
        }
        if let Some((a, b, c)) = self.sigs {
            if self.sigstats.is_none() {
                self.sigstats = Some(SigStats::new(self.core, a, b, c));
            }
        }
        if let Some(s) = &mut self.sigstats {
            s.frame(self.core);
        }
        if let Some(s) = &mut self.census {
            s.frame(self.core);
            s.beyond(self.core);
        }
        if let Some(s) = &mut self.left_heads {
            s.frame(self.core);
        }
        if let Some(p) = &mut self.probe {
            p.frame(self.core);
        }
        if let Some(s) = &mut self.sigshare {
            s.frame(self.core);
        }
        if let Some(f) = &mut self.follow {
            f.frame(self.core, &self.a.chains.green_why);
        }
        if let Some(f) = &mut self.flows {
            f.frame(self.core);
        }
        for &(t, h) in self.core.tick_hashes() {
            self.hashes.0 += 1;
            self.hashes.1 = (self.hashes.1 ^ h ^ t.rotate_left(17))
                .wrapping_mul(0x100_0000_01b3)
                .rotate_left(29);
            if t % 1800 == 0 {
                self.checkpoints.push((t, self.hashes.1));
            }
        }
        self.a.look(self.core);
        if let Some(z) = &mut self.viz {
            z.frame(self.core, &self.a.chains.green_why);
        }
        if !self.trace.is_empty() {
            use tc::TrafficStep;
            let now = self.core.output().now.as_secs_f64();
            for (t, trips) in &self.trace {
                if now <= *t + 0.01 && now > *t - 24.0 {
                    for &tr in trips {
                        eprintln!("TRACE t {now:.1} {}", self.core.debug_trip(tr));
                    }
                }
            }
        }
        // `--road-cut-trips`: the 27.8 re-plans in the trace, read before the chains drain it.
        if self.a.cut.on && self.a.cut.per_trip {
            self.a.cut.heads(self.core);
            if !self.a.chains.on {
                self.core.clear_route_trace();
            }
        }
        if self.a.chains.on {
            self.a.chains.kerb_tally(self.core);
            self.a.chains.lane_waits(self.core);
            self.core.clear_route_trace();
            for slot in self.a.chains.frame(self.core) {
                self.core.force_room(slot);
            }
        }
        if let Some((trip, from, to)) = self.watch {
            self.watch_trip(trip, from, to);
        }
        if let Some((a, b, from, to)) = self.sig_watch {
            self.watch_signals(&[a, b], from, to);
        }
    }

    /// K5's trace: per junction (by id) its signal and, per approach, the light and the
    /// vehicles on it (the head's hold, stand and wanted segment).
    fn watch_signals(&self, ids: &[u32], from: f64, to: f64) {
        let c = &*self.core;
        let now = c.output().now.as_secs_f64();
        if now < from || now > to {
            return;
        }
        let net = &c.net;
        for &id in ids {
            let Some(jx) = net.junction_ids.iter().position(|&x| x == id) else {
                continue;
            };
            let j = &net.junctions[jx];
            let mut line = String::new();
            if j.signal != u32::MAX {
                let sg = &c.sig[j.signal as usize];
                let _ = write!(
                    line,
                    "phase {:?} {:.1} s lights {:?} timers {:?} latched {:?} since presence {:?}",
                    sg.phase, sg.in_phase_s, sg.lights, sg.timers, sg.latched, sg.since_presence_s
                );
            }
            eprintln!("SIGW {now:.1} junction {id}: {line}");
            for node in 0..net.node_end_junction.len() {
                if net.node_end_junction[node] as usize != jx {
                    continue;
                }
                let g = net.node_group[node] as usize;
                let light = (j.signal != u32::MAX).then(|| c.sig[j.signal as usize].lights[g]);
                let mut n = 0;
                let mut standing = 0;
                let mut head: Option<usize> = None;
                for k in 0..net.node_lanes[node] {
                    let l = net.lane_of(node as u32, k);
                    for (i, v) in c.veh.iter().enumerate() {
                        if v.lane == l && v.phase == traffic_core::state::Phase::Driving {
                            n += 1;
                            if v.v <= 0.0 {
                                standing += 1;
                            }
                            if head.is_none_or(|h| c.veh[h].s < v.s) {
                                head = Some(i);
                            }
                        }
                    }
                }
                let mut hs = String::new();
                if let Some(h) = head {
                    let v = &c.veh[h];
                    let ov = &c.output().vehicles[h];
                    let _ = write!(
                        hs,
                        "head trip {} s {:.1}/{:.1} v {:.2} stand {:.0} hold {:?} wants {:?} ncommit {}",
                        v.trip.trip.0,
                        v.s,
                        net.lanes[v.lane as usize].length,
                        v.v,
                        v.stand_s,
                        ov.hold,
                        ov.wants,
                        v.ncommit
                    );
                }
                eprintln!(
                    "SIGW   node {node} seg {} group {g} {:?} light {light:?}: {n} on it, {standing} standing; {hs}",
                    net.node_segment[node], net.node_control[node]
                );
            }
        }
    }

    /// `--watch TRIP,FROM_S,TO_S`: one line per frame for that trip and its node's light.
    fn watch_trip(&self, trip: u32, from: f64, to: f64) {
        let c = &*self.core;
        let out = c.output();
        let now = out.now.as_secs_f64();
        if now < from || now > to {
            return;
        }
        let Some(i) = out.vehicles.iter().position(|v| v.trip.0 == trip) else {
            return;
        };
        let v = &c.veh[i];
        let ov = &out.vehicles[i];
        let net = &c.net;
        if v.lane == u32::MAX {
            eprintln!(
                "WATCH {now:.0} trip {trip} {:?} hold {:?} (not on a lane)",
                ov.state, ov.hold
            );
            return;
        }
        let lane = &net.lanes[v.lane as usize];
        let mut light = String::new();
        if lane.node != u32::MAX && lane.junction != u32::MAX {
            let j = &net.junctions[lane.junction as usize];
            if j.signal != u32::MAX {
                let sg = &c.sig[j.signal as usize];
                let _ = write!(
                    light,
                    "group {} phase {:?} {:.0} s lights {:?} latched {:?} since presence {:?}",
                    net.node_group[lane.node as usize],
                    sg.phase,
                    sg.in_phase_s,
                    sg.lights,
                    sg.latched,
                    sg.since_presence_s
                );
            }
        }
        let dbg = c.debug_trip(trip);
        if self.watch_full {
            eprintln!("WATCHFULL {now:.0}: {dbg}");
        }
        let next = dbg
            .lines()
            .filter(|l| {
                let t = l.trim_start();
                t.starts_with("next:") || t.starts_with("route nodes")
            })
            .collect::<Vec<_>>()
            .join(" | ");
        let next =
            format!(
            "{next} | seat {} dest node {} off {:.1} refusals {} node {} lane {}/{} lane id {} ",
            v.seat as i64,
            v.dest_node as i64,
            v.dest_off,
            v.refusals,
            lane.node as i64,
            lane.lane_no,
            if lane.node == u32::MAX { 0 } else { c.net.node_lanes[lane.node as usize] },
            v.lane
        );
        eprintln!(
            "WATCH {now:.0} trip {trip} {:?} hold {:?} v {:.2} s {:.1}/{:.1} ncommit {} stand {:.0} | {light} | {}",
            ov.state,
            ov.hold,
            v.v,
            v.s,
            lane.length,
            v.ncommit,
            v.stand_s,
            next.trim()
        );
    }
}

/// One hour of the window, as seen at its frames.
#[derive(Clone, Copy, Default)]
struct HourRow {
    frames: u32,
    on_net_sum: u64,
    on_net_max: u32,
    /// At the hour's last frame: vehicles on a road or in a box standing over 10 minutes,
    /// and lane heads among them; vehicles standing in a box over the step's limit (max).
    standing10: u32,
    heads10: u32,
    /// Of those heads, the ones that yield without a light or a stop: at a yield line, or a
    /// left from a priority road (`junction::at_yield`; CONTRACT 17.3, lane 3's S4).
    heads10_yield: u32,
    /// What those yielding heads wait for (`WAITS`).
    waits_yield: [u32; 6],
    box_stands_max: u32,
    delivered: u64,
    /// Wait-for cycles among heads standing over 10 minutes, at the hour's last frame, and the
    /// heads in them.
    cycles: u32,
    in_cycles: u32,
    /// The heads standing over 10 minutes by what they wait for (`WAITS`).
    waits: [u32; 6],
}

/// `--walker2` (K5): the chain walker with K4's three gaps closed.
/// K9 (`--flows PREFIX`): writes `PREFIX_net.csv` (per node: segment, direction, the junction
/// it arrives at, its control and lanes), `PREFIX_entries.csv` (every entry onto a road lane
/// that changes the trip's segment direction: trip, segment, direction, time), `PREFIX_route.csv`
/// (each trip's planned route when first seen on a road, as segment:direction) and
/// `PREFIX_snap.csv` (at each hour, every trip not ended: its state, place and hold).
/// With `--route-probe FILE` (rows `trip,created_s,from_segment,from_direction,to_segment,
/// to_direction`) it also writes `PREFIX_probe.csv`: at the first frame at or after each row's
/// time, the planner's path from the start of the first segment direction to the middle of the
/// last, with the step's costs of that moment. A measure only: it reads the costs, its scratch
/// is its own.
struct Flows {
    entries: std::io::BufWriter<std::fs::File>,
    routes: std::io::BufWriter<std::fs::File>,
    snaps: std::io::BufWriter<std::fs::File>,
    net_path: String,
    net_done: bool,
    /// Per trip id: the last segment direction it entered (node), and whether its route was
    /// written.
    last_node: Vec<u32>,
    routed: Vec<bool>,
    hour: i64,
    /// `--route-probe`: (time, trip, from node, to node), by time; the next row; the output.
    /// (time, trip, from node, to node, the trip's first candidate id or `u32::MAX`).
    probe: Vec<(f64, u32, u32, u32, u32)>,
    probe_at: usize,
    probe_out: Option<std::io::BufWriter<std::fs::File>>,
    probe_scratch: Option<traffic_core::rules::PlanScratch>,
}

impl Flows {
    fn new(prefix: &str, probe_file: Option<String>) -> Self {
        use std::io::Write;
        let mut probe = Vec::new();
        let probe_out = probe_file.map(|pf| {
            let text = std::fs::read_to_string(&pf).expect("--route-probe: read");
            let node = |seg: &str, dir: &str| -> u32 {
                seg.parse::<u32>().expect("--route-probe: segment") * 2 + u32::from(dir == "ba")
            };
            for line in text.lines().skip(1) {
                let c: Vec<&str> = line.trim().split(',').collect();
                if c.len() < 6 {
                    continue;
                }
                probe.push((
                    c[1].parse::<f64>().expect("--route-probe: time"),
                    c[0].parse::<u32>().expect("--route-probe: trip"),
                    node(c[2], c[3]),
                    node(c[4], c[5]),
                    // K14 (CONTRACT 26.4): an optional 7th column, the trip's first candidate
                    // id: the search keeps to that id's road types.
                    c.get(6)
                        .and_then(|x| x.trim().parse().ok())
                        .unwrap_or(u32::MAX),
                ));
            }
            probe.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
            let mut w = std::io::BufWriter::new(
                std::fs::File::create(format!("{prefix}_probe.csv"))
                    .expect("--route-probe: create"),
            );
            writeln!(w, "trip,time_s,cost_s,path").unwrap();
            w
        });
        let f = |s: &str| {
            std::io::BufWriter::new(
                std::fs::File::create(format!("{prefix}_{s}.csv")).expect("--flows: create"),
            )
        };
        let mut entries = f("entries");
        let mut routes = f("route");
        let mut snaps = f("snap");
        writeln!(entries, "trip,segment,direction,time_s").unwrap();
        writeln!(routes, "trip,time_s,cut,route").unwrap();
        writeln!(
            snaps,
            "hour_start_s,trip,state,segment,direction,lane,offset_m,speed,stand_s,hold"
        )
        .unwrap();
        Self {
            entries,
            routes,
            snaps,
            net_path: format!("{prefix}_net.csv"),
            net_done: false,
            last_node: Vec::new(),
            routed: Vec::new(),
            hour: -1,
            probe,
            probe_at: 0,
            probe_out,
            probe_scratch: None,
        }
    }

    fn seg_dir(net: &traffic_core::net::Net, node: u32) -> (u32, &'static str) {
        (
            net.node_segment[node as usize],
            if node.is_multiple_of(2) { "ab" } else { "ba" },
        )
    }

    fn frame(&mut self, c: &mut Core) {
        use std::io::Write;
        let net = &c.net;
        if !self.net_done {
            self.net_done = true;
            let mut w = std::io::BufWriter::new(
                std::fs::File::create(&self.net_path).expect("--flows: create net"),
            );
            writeln!(
                w,
                "node,segment,direction,junction,control,signal,lanes,length_m"
            )
            .unwrap();
            for node in 0..net.node_segment.len() as u32 {
                let l = net.lane_of(node, 0);
                if l == u32::MAX || net.node_segment[node as usize] == u32::MAX {
                    continue;
                }
                let ln = &net.lanes[l as usize];
                let (j, sig) = if ln.junction == u32::MAX {
                    (u32::MAX, false)
                } else {
                    (
                        net.junction_ids[ln.junction as usize],
                        net.junctions[ln.junction as usize].signal != u32::MAX,
                    )
                };
                let (s, d) = Self::seg_dir(net, node);
                writeln!(
                    w,
                    "{node},{s},{d},{},{:?},{sig},{},{:.2}",
                    j as i64,
                    net.node_control[node as usize],
                    net.node_lanes[node as usize],
                    ln.length
                )
                .unwrap();
            }
        }
        let tick_s = c.tick_s() as f64;
        for e in &c.entry_log {
            let node = net.lanes[e.lane as usize].node;
            if node == u32::MAX {
                continue;
            }
            let t = e.trip as usize;
            if self.last_node.len() <= t {
                self.last_node.resize(t + 1, u32::MAX);
            }
            if self.last_node[t] == node {
                continue;
            }
            self.last_node[t] = node;
            let (s, d) = Self::seg_dir(net, node);
            writeln!(
                self.entries,
                "{},{s},{d},{:.0}",
                e.trip,
                e.tick as f64 * tick_s
            )
            .unwrap();
        }
        let now = c.output().now.as_secs_f64();
        if let Some(w) = self.probe_out.as_mut() {
            let g = c.graph();
            let planner = &*c.rules.planner;
            while self.probe_at < self.probe.len() && self.probe[self.probe_at].0 <= now {
                let (_, trip, from, to, first_id) = self.probe[self.probe_at];
                self.probe_at += 1;
                let s = self.probe_scratch.get_or_insert_with(|| {
                    traffic_core::rules::PlanScratch::new(g.node_count(), g.edge_count())
                });
                let src = traffic_core::rules::PlanSource {
                    node: from,
                    offset_m: 0.0,
                    cost_s: 0.0,
                    first_edges: &[],
                    mask: if first_id == u32::MAX {
                        u64::MAX
                    } else {
                        c.net
                            .dest_mask
                            .get(c.net.dest_index(first_id) as usize)
                            .copied()
                            .unwrap_or(u64::MAX)
                    },
                };
                planner.search(&g, &c.costs, s, &src);
                let off = g.node_length_m[to as usize] * 0.5;
                let cost = planner.arrival(&g, &c.costs, s, to, off);
                let mut buf = [0u32; 512];
                let n = planner
                    .path(&g, &c.costs, s, to, off, &mut buf)
                    .min(buf.len());
                let path: Vec<String> = buf[..n]
                    .iter()
                    .map(|&x| {
                        let (sg, d) = Self::seg_dir(net, x);
                        format!("{sg}:{d}")
                    })
                    .collect();
                writeln!(w, "{trip},{now:.0},{cost:.1},{}", path.join(" ")).unwrap();
                // K15: every edge out of each node on the path, with the costs it is priced
                // by now (`edge_s`, the entered node's `node_s`, and the cost the search
                // reads, the measured-times cache where there is one), `*` on the path.
                let ec = g.edge_count();
                for (k, &x) in buf[..n].iter().enumerate() {
                    for e in g.out_edges(x) {
                        let y = g.edge_to[e];
                        let (sx, dx) = Self::seg_dir(net, x);
                        let (sy, dy) = Self::seg_dir(net, y);
                        let read = c
                            .costs
                            .aux
                            .get(ec + e)
                            .copied()
                            .unwrap_or(c.costs.edge_s[e]);
                        let on = if buf.get(k + 1) == Some(&y) { "*" } else { "" };
                        writeln!(
                            w,
                            "#{trip},{sx}:{dx}->{sy}:{dy}{on},edge_s {:.1},node_s {:.1},read {:.1}",
                            c.costs.edge_s[e], c.costs.node_s[y as usize], read
                        )
                        .unwrap();
                    }
                }
            }
        }
        let out = c.output();
        for (i, v) in c.veh.iter().enumerate() {
            if v.phase != traffic_core::state::Phase::Driving {
                continue;
            }
            let t = v.trip.trip.0 as usize;
            if self.routed.len() <= t {
                self.routed.resize(t + 1, false);
            }
            if self.routed[t] {
                continue;
            }
            self.routed[t] = true;
            let r = c
                .route_nodes(i)
                .iter()
                .filter(|&&n| n != u32::MAX && net.node_segment[n as usize] != u32::MAX)
                .map(|&n| {
                    let (s, d) = Self::seg_dir(net, n);
                    format!("{s}:{d}")
                })
                .collect::<Vec<_>>()
                .join(" ");
            let cut = v.flags & traffic_core::state::flag::ROUTE_CUT != 0;
            writeln!(self.routes, "{t},{now:.0},{},{r}", u8::from(cut)).unwrap();
        }
        let hour = (now / 3600.0).floor() as i64;
        if hour != self.hour {
            self.hour = hour;
            for (i, ov) in out.vehicles.iter().enumerate() {
                if matches!(
                    ov.state,
                    tc::VehicleState::Free | tc::VehicleState::Ended | tc::VehicleState::Scheduled
                ) {
                    continue;
                }
                let v = &c.veh[i];
                let (s, d, ln, off) = match ov.place {
                    tc::Place::Road {
                        segment,
                        direction,
                        lane,
                        offset_m,
                    } => (
                        segment as i64,
                        if direction == tc::Direction::AToB {
                            "ab"
                        } else {
                            "ba"
                        },
                        lane as i64,
                        offset_m,
                    ),
                    _ => (-1, "", -1, 0.0),
                };
                writeln!(
                    self.snaps,
                    "{},{},{:?},{s},{d},{ln},{off:.1},{:.2},{:.0},{:?}",
                    hour * 3600,
                    ov.trip.0,
                    ov.state,
                    ov.speed_m_s,
                    v.stand_s,
                    ov.hold
                )
                .unwrap();
            }
        }
        c.entry_log.clear();
    }
}

/// K11 (`--follow B1,B2,...`, building ids; with `--chains --walker2`): every 10 simulated
/// minutes, each trip of these buildings still waiting (at its origin or on its lot's exit
/// curve): why its launch waits, the vehicle on the road that refuses it, and that vehicle's
/// chain of waits followed to its end ([`Chains::next`]). Measures only.
#[derive(Default)]
struct Follow {
    ids: Vec<u32>,
    bucket: i64,
    samples: HashMap<u32, u32>,
    first: HashMap<(u32, String), u32>,
    ends: HashMap<(u32, String), u32>,
    examples: HashMap<u32, Vec<String>>,
}

const R_NAMES: [&str; 9] = [
    "cycle", "red", "conflict", "gap", "arrival", "moving", "nothing", "long", "join",
];

impl Follow {
    fn new(ids: &str) -> Self {
        Follow {
            ids: ids.split(',').map(|x| x.parse().unwrap()).collect(),
            bucket: -1,
            ..Follow::default()
        }
    }

    /// Where a lane is: junction id and segment direction (`-`: none).
    fn place(c: &Core, lane: u32) -> String {
        let net = &c.net;
        let ln = &net.lanes[lane as usize];
        let j = if ln.junction == u32::MAX {
            "-".to_string()
        } else {
            net.junction_ids[ln.junction as usize].to_string()
        };
        if ln.is_box() || ln.node == u32::MAX {
            format!("box at J{j}")
        } else {
            let seg = net.segment_ids[ln.node as usize / 2];
            let d = if ln.node.is_multiple_of(2) {
                "ab"
            } else {
                "ba"
            };
            format!("{seg} {d} (to J{j})")
        }
    }

    /// The road vehicle that refuses a join at `off` on `lane`, by `road_room`'s test.
    fn refuser(c: &Core, lane: u32, off: f32, why: usize) -> Option<usize> {
        use traffic_core::launch_why as w;
        let on = |x: usize| {
            c.veh[x].lane == lane && c.veh[x].phase == traffic_core::state::Phase::Driving
        };
        let items = c.lists.lane(lane);
        let ahead = || {
            items
                .iter()
                .map(|&x| x as usize)
                .filter(|&x| on(x) && c.veh[x].s >= off)
                .min_by(|&a, &b| c.veh[a].s.total_cmp(&c.veh[b].s))
        };
        let behind = || {
            items
                .iter()
                .map(|&x| x as usize)
                .filter(|&x| on(x) && c.veh[x].s < off)
                .max_by(|&a, &b| c.veh[a].s.total_cmp(&c.veh[b].s))
        };
        match why {
            w::AHEAD => ahead(),
            w::AHEAD_EXIT => c.lists.exit_leader(&c.veh, lane).map(|(l, _)| l as usize),
            w::APPROACHING => behind(),
            w::PROMISES | w::INCOMING => (0..c.veh.len())
                .find(|&x| {
                    let v = &c.veh[x];
                    v.phase == traffic_core::state::Phase::Driving
                        && v.lane != lane
                        && (v.commits[..v.ncommit as usize]
                            .iter()
                            .any(|&m| c.net.movements[m as usize].to_lane == lane)
                            || {
                                let wl = &c.net.lanes[v.lane as usize];
                                wl.is_box() && c.net.movements[wl.movement as usize].to_lane == lane
                            })
                })
                .or_else(behind),
            _ => None,
        }
    }

    fn frame(&mut self, c: &Core, gw: &[(u32, u8)]) {
        use tc::TrafficStep;
        let out = c.output();
        let now = out.now.as_secs_f64();
        if !(21600.0..118800.0).contains(&now) {
            return;
        }
        let b = (now / 600.0).floor() as i64;
        if b == self.bucket {
            return;
        }
        self.bucket = b;
        let net = &c.net;
        let names = [
            "ok",
            "limit",
            "promises",
            "incoming",
            "ahead",
            "ahead_exit",
            "approaching",
        ];
        for i in 0..c.veh.len() {
            let v = &c.veh[i];
            // The trip's own origin (`TripSpec::origin`); it may start at another building's
            // lot or kerb (the start place as given, 22.4), the core's `origin`.
            let Some(k) = self.ids.iter().position(|&x| x == v.trip.origin.0) else {
                continue;
            };
            let start = net
                .building_ids
                .iter()
                .find(|&&(_, ix)| ix == v.origin)
                .map_or(u32::MAX, |&(id, _)| id);
            let waiting = v.phase == traffic_core::state::Phase::Waiting;
            let in_exit = v.phase == traffic_core::state::Phase::InLot
                && v.lane != u32::MAX
                && net.lanes[v.lane as usize].lot != u32::MAX
                && net.lot_lanes[net.lanes[v.lane as usize].lot as usize].exit;
            if !waiting && !in_exit {
                continue;
            }
            let bid = self.ids[k];
            *self.samples.entry(bid).or_default() += 1;
            let mut path = vec![format!(
                "{} start B{start} trip {} {:?}",
                if waiting {
                    "at its origin"
                } else {
                    "on its exit curve"
                },
                v.trip.trip.0,
                out.vehicles[i].hold
            )];
            // The subject that tests the road: the trip itself (a kerb start, or the head
            // of an exit curve), or, for a lot whose curves are full or a vehicle behind on
            // its curve, the head of the curve.
            let mut subj = i;
            if waiting && out.vehicles[i].hold == tc::Hold::ExitFull
                || in_exit && c.lists.lane(v.lane).first() != Some(&(i as u32))
            {
                let lanes: Vec<u32> = if in_exit {
                    vec![v.lane]
                } else {
                    net.exits_of(v.origin)
                        .iter()
                        .map(|&e| net.lot_lanes[e as usize].lane)
                        .collect()
                };
                let head = lanes
                    .iter()
                    .filter_map(|&l| c.lists.lane(l).first().map(|&h| h as usize))
                    .max_by(|&a, &b| c.veh[a].stand_s.total_cmp(&c.veh[b].stand_s));
                match head {
                    Some(h) => {
                        path.push(format!(
                            "exit curve head trip {} {:?} stand {:.0}",
                            c.veh[h].trip.trip.0, out.vehicles[h].hold, c.veh[h].stand_s
                        ));
                        subj = h;
                    }
                    None => path.push("exit curves empty".into()),
                }
            }
            let first = path.last().unwrap().clone();
            let first_key = first
                .split_whitespace()
                .filter(|w| !w.chars().all(|ch| ch.is_ascii_digit()))
                .filter(|&w| w != "trip" && w != "stand")
                .collect::<Vec<_>>()
                .join(" ");
            let mut end = String::new();
            match c.debug_join_spot(subj) {
                None => end = "no join spot (planning, or a lot trip not yet released)".into(),
                Some((_, _, Ok(()))) => end = "the join spot is free now".into(),
                Some((lane, off, Err(why))) => {
                    path.push(format!(
                        "join at {} off {off:.1}: refused, {}",
                        Self::place(c, lane),
                        names[why]
                    ));
                    match Self::refuser(c, lane, off, why) {
                        None => end = format!("refused ({}), no vehicle found", names[why]),
                        Some(mut x) => {
                            let mut seen = vec![subj];
                            for _ in 0..60 {
                                let xv = &c.veh[x];
                                let (nx, why) = Chains::next(c, &out, gw, x);
                                path.push(format!(
                                    "trip {} on {} s {:.0} v {:.1} stand {:.0} {:?}: {why}",
                                    xv.trip.trip.0,
                                    Self::place(c, xv.lane),
                                    xv.s,
                                    xv.v,
                                    xv.stand_s,
                                    out.vehicles[x].hold
                                ));
                                match nx {
                                    Err(kind) => {
                                        end = format!(
                                            "{} ({why}) on {}",
                                            R_NAMES[kind as usize],
                                            Self::place(c, xv.lane)
                                        );
                                        break;
                                    }
                                    Ok(n) if seen.contains(&n) => {
                                        end =
                                            format!("cycle back to trip {}", c.veh[n].trip.trip.0);
                                        break;
                                    }
                                    Ok(n) => {
                                        seen.push(x);
                                        x = n;
                                    }
                                }
                            }
                            if end.is_empty() {
                                end = "longer than 60".into();
                            }
                        }
                    }
                }
            }
            let end_key = if end.starts_with("cycle back") {
                "cycle".to_string()
            } else {
                end.clone()
            };
            *self.first.entry((bid, first_key)).or_default() += 1;
            *self.ends.entry((bid, end_key)).or_default() += 1;
            let ex = self.examples.entry(bid).or_default();
            let tag = format!("t {now:.0}:");
            if now >= 25200.0
                && b % 18 == 0
                && ex.len() < 10
                && !ex.iter().any(|e| e.starts_with(&tag))
            {
                ex.push(format!("t {now:.0}: {} => END {end}", path.join(" -> ")));
            }
        }
    }

    fn finish(&self) {
        for &bid in &self.ids {
            let n = self.samples.get(&bid).copied().unwrap_or(0);
            eprintln!("K11F building {bid}: {n} waiting samples (one per trip per 10 min)");
            let mut f: Vec<_> = self.first.iter().filter(|((b, _), _)| *b == bid).collect();
            f.sort_by(|a, b| b.1.cmp(a.1).then(a.0 .1.cmp(&b.0 .1)));
            for ((_, k), v) in f.iter().take(8) {
                eprintln!("K11F   first {v}: {k}");
            }
            let mut e: Vec<_> = self.ends.iter().filter(|((b, _), _)| *b == bid).collect();
            e.sort_by(|a, b| b.1.cmp(a.1).then(a.0 .1.cmp(&b.0 .1)));
            for ((_, k), v) in e.iter().take(15) {
                eprintln!("K11F   end {v}: {k}");
            }
            for x in self.examples.get(&bid).into_iter().flatten() {
                eprintln!("K11F   example {x}");
            }
        }
    }
}

/// K12 (`--sigshare J`): over the window (06:00 d1 to 09:00 d2), every signal's frames by
/// light state (a green, a yellow, all red); the longest wait of a group that is not green
/// while it holds a request (from the frame its request is first seen to its green: what a
/// pedestrian's call, which asks the green group to end, waits at most, plus the all-red);
/// and at junction J each group's share of green and its greens' lengths. Lines K12S in the
/// log. Measures only.
#[derive(Default)]
struct SigShare {
    j: u32,
    sig_junction: Vec<u32>,
    last: Vec<(Option<usize>, f32)>,
    last_now: f64,
    frames: u64,
    green: u64,
    yellow: u64,
    all_red: u64,
    longest: (f32, u32, usize),
    wait: Vec<[f32; 2]>,
    longest_wait: (f32, u32, usize),
    j_frames: u64,
    j_green: [u64; 2],
    j_spells: [Vec<f32>; 2],
}

impl SigShare {
    fn new(j: u32) -> Self {
        SigShare {
            j,
            ..SigShare::default()
        }
    }

    fn frame(&mut self, c: &Core) {
        use tc::TrafficStep;
        use traffic_core::rules::SignalPhase as P;
        let now = c.output().now.as_secs_f64();
        if self.sig_junction.is_empty() {
            self.sig_junction = vec![u32::MAX; c.sig.len()];
            for (jx, jc) in c.net.junctions.iter().enumerate() {
                if jc.signal != u32::MAX {
                    self.sig_junction[jc.signal as usize] = c.net.junction_ids[jx];
                }
            }
            self.last = vec![(None, 0.0); c.sig.len()];
            self.wait = vec![[0.0; 2]; c.sig.len()];
        }
        let dt = (now - self.last_now) as f32;
        self.last_now = now;
        let inside = (21600.0..118800.0).contains(&now);
        for (s, sg) in c.sig.iter().enumerate() {
            let g = match sg.phase {
                P::Green0 => Some(0),
                P::Green1 => Some(1),
                _ => None,
            };
            let at_j = self.sig_junction[s] == self.j;
            if inside {
                self.frames += 1;
                match sg.phase {
                    P::Green0 | P::Green1 => self.green += 1,
                    P::Yellow0 | P::Yellow1 => self.yellow += 1,
                    P::AllRed { .. } => self.all_red += 1,
                }
                if at_j {
                    self.j_frames += 1;
                    if let Some(g) = g {
                        self.j_green[g] += 1;
                    }
                }
            }
            // A green that ended since the last frame: its length is the last time seen in
            // it plus the part of this frame before the phase that follows began.
            let (lg, lt) = self.last[s];
            if let Some(lg) = lg {
                if g != Some(lg) && inside {
                    let len = lt + (dt - sg.in_phase_s).max(0.0);
                    if len > self.longest.0 {
                        self.longest = (len, self.sig_junction[s], lg);
                    }
                    if at_j {
                        self.j_spells[lg].push(len);
                    }
                }
            }
            self.last[s] = (g, sg.in_phase_s);
            for q in 0..2 {
                if g == Some(q) || sg.latched[q].0 == 0 {
                    let w = self.wait[s][q];
                    if inside && w > self.longest_wait.0 {
                        self.longest_wait = (w, self.sig_junction[s], q);
                    }
                    self.wait[s][q] = 0.0;
                } else {
                    self.wait[s][q] += dt;
                }
            }
        }
    }

    fn finish(&self) {
        let f = self.frames.max(1) as f64;
        eprintln!(
            "K12S all signals, frames by light: green {:.1} %, yellow {:.1} %, all red {:.1} % ({} signal-frames)",
            100.0 * self.green as f64 / f,
            100.0 * self.yellow as f64 / f,
            100.0 * self.all_red as f64 / f,
            self.frames
        );
        eprintln!(
            "K12S longest green of any signal: {:.0} s (junction {} group {}); longest wait of a group with a request: {:.0} s (junction {} group {})",
            self.longest.0,
            self.longest.1,
            self.longest.2,
            self.longest_wait.0,
            self.longest_wait.1,
            self.longest_wait.2
        );
        let jf = self.j_frames.max(1) as f64;
        for g in 0..2 {
            let mut v = self.j_spells[g].clone();
            v.sort_by(f32::total_cmp);
            let med = v.get(v.len() / 2).copied().unwrap_or(0.0);
            eprintln!(
                "K12S junction {} group {g}: green {:.1} % of frames, {} greens, median {med:.0} s, longest {:.0} s",
                self.j,
                100.0 * self.j_green[g] as f64 / jf,
                v.len(),
                v.last().copied().unwrap_or(0.0)
            );
        }
    }
}

/// `--trip-audit PATH` (L2): one row per trip that went on the network (the lane where 27.8 gave
/// up last, `gave_up_lane`, as segment:direction:lane, or `-`): its trip id, the
/// second it was created, the second it ended (the day's end if it had not: `ended` 0), and
/// the second of its first plan as a head under 27.8 (-1: none). Read once a second from the
/// core's `tick_hook`; a measure only.
struct TripAudit {
    path: String,
    /// Per slot, while the trip is on: (trip, created s, first 27.8 plan s or -1, the lane
    /// where 27.8 gave up or `u32::MAX`).
    open: Vec<Option<(u32, f64, f64, u32)>>,
    rows: String,
    next_s: f64,
}

impl TripAudit {
    fn lane_name(c: &Core, l: u32) -> String {
        if l == u32::MAX {
            return "-".into();
        }
        let ln = &c.net.lanes[l as usize];
        let node = ln.node as usize;
        format!(
            "{}:{}:{}",
            c.net.segment_ids[node / 2],
            if node.is_multiple_of(2) { "ab" } else { "ba" },
            ln.lane_no
        )
    }

    fn tick(&mut self, c: &Core) {
        use traffic_core::state::Phase;
        let t = c.now().as_secs_f64();
        if t + 1e-6 < self.next_s {
            return;
        }
        self.next_s = t.floor() + 1.0;
        let dt = c.tick_s() as f64;
        if self.open.len() < c.veh.len() {
            self.open.resize(c.veh.len(), None);
        }
        for (i, v) in c.veh.iter().enumerate() {
            let on = matches!(v.phase, Phase::Waiting | Phase::Driving | Phase::InLot);
            if let Some((trip, t0, h, g)) = self.open[i] {
                if !on || v.trip.trip.0 != trip {
                    let _ = writeln!(
                        self.rows,
                        "{trip},{t0:.0},{t:.0},1,{h:.0},{}",
                        Self::lane_name(c, g)
                    );
                    self.open[i] = None;
                }
            }
            if on {
                let h = if v.head_plan_tick == u64::MAX {
                    -1.0
                } else {
                    v.head_plan_tick as f64 * dt
                };
                // 27.8's "gave up" mark (bit 30 of its memory).
                let g = if v.head_skip & (1 << 30) != 0 {
                    v.head_skip_lane
                } else {
                    u32::MAX
                };
                match &mut self.open[i] {
                    Some(r) => {
                        r.2 = h;
                        if g != u32::MAX {
                            r.3 = g;
                        }
                    }
                    None => self.open[i] = Some((v.trip.trip.0, v.created_tick as f64 * dt, h, g)),
                }
            }
        }
    }

    fn finish(&self, c: &Core, end_s: f64) {
        let mut out = String::from(
            "trip,created_s,end_s,ended,h278_s,gave_up_lane
",
        );
        out.push_str(&self.rows);
        for &(trip, t0, h, g) in self.open.iter().flatten() {
            let _ = writeln!(
                out,
                "{trip},{t0:.0},{end_s:.0},0,{h:.0},{}",
                Self::lane_name(c, g)
            );
        }
        std::fs::write(&self.path, out).expect("--trip-audit: write");
    }
}

/// `--ask-audit PREFIX` (L2, CONTRACT 0.62 item 2): every ask of 27.10 followed tick by tick
/// (the core's `tick_hook`), one row per ask in `PREFIX_asks.csv`; with `--ask-trace
/// T1,T2,...` also every tick of those trips' asks in `PREFIX_trace.csv`. The wanted lane
/// beside the asker: `a`, the last vehicle there whose front is ahead of the asker's rear (level
/// with it or ahead), and `b`, the first behind it (the one that can answer).
struct AskAudit {
    prefix: String,
    trace: Vec<u32>,
    /// Per slot: the vehicle's last entry onto a road direction (Part A's count, 27.12).
    entry: Vec<Entry>,
    open: Vec<Option<AskRec>>,
    open_slots: Vec<usize>,
    rows: String,
    trace_rows: String,
    /// 27.12's "every second place": per slot, the (trip, node) of its last let-in; the
    /// let-ins, and those that landed directly behind a vehicle let in on the same road
    /// direction.
    let_in: Vec<(u32, u32)>,
    ins: u64,
    ins_behind_in: u64,
}

/// L2 (CONTRACT 27.12, Part A's count): a vehicle's entry onto a road direction.
#[derive(Clone, Copy)]
struct Entry {
    trip: u32,
    node: u32,
    t: f64,
    tick: u64,
    lane_no: u8,
    s: f32,
    /// 0 from a junction's box, 1 launched (from a lot, a kerb or its start).
    kind: u8,
    /// The first second it wanted a lane change on this direction (-1: not yet).
    want_t: f64,
    /// Per lane number (0..4): the room behind the rearmost vehicle there at the entry (from
    /// the segment's start to its rear; the lane's length if empty), and whether it stood.
    room: [f32; 4],
    back_stood: [bool; 4],
    /// Asks begun since the entry.
    asks: u16,
    /// The phase seen last (to tell a launch from a box).
    last_on_road: bool,
}

impl Default for Entry {
    fn default() -> Self {
        Self {
            trip: u32::MAX,
            node: u32::MAX,
            t: 0.0,
            tick: 0,
            lane_no: 0,
            s: 0.0,
            kind: 0,
            want_t: -1.0,
            room: [0.0; 4],
            back_stood: [false; 4],
            asks: 0,
            last_on_road: false,
        }
    }
}

#[derive(Clone, Copy)]
struct AskRec {
    trip: u32,
    t0: f64,
    lane: u32,
    ask_lane: u32,
    len: f32,
    d0: f32,
    s0: f32,
    s_last: f32,
    d_last: f32,
    light0: u8,
    /// Seconds with `a` standing at a light not green, standing on a green (or no light),
    /// moving, and with no `a`.
    secs: [f64; 4],
    /// Seconds from the ask to the first tick `a` moved or was gone (-1: never), the asker's
    /// creep and its distance to the line then.
    open_s: f64,
    creep_open: f32,
    d_open: f32,
    /// The first answering vehicle's trip (`u32::MAX`: none), the seconds answered, whether its
    /// leader moved while it answered.
    answerer: u32,
    answered_s: f64,
    ans_lead_moved: bool,
    /// Part A: the entry onto this direction (time, lane, offset, kind), whether it planned
    /// again since, the first want of a change, the ask's number since the entry, the changes
    /// its route's next node needs from the entry lane, and the room of the nearest lane that
    /// serves the next node at the entry (and whether its rearmost stood).
    entry: Entry,
    /// B1's fault table: while answered, the asker's front went past the place's front (the
    /// rear of the answerer's leader, less the standing gap); the answer ended with the last
    /// answerer level with or ahead of the asker's rear (it closed the place); the last
    /// answerer's slot.
    passed: bool,
    closed: bool,
    last_ans: u32,
    replanned: bool,
    ask_no: u16,
    need: u8,
    use_room: f32,
    use_stood: bool,
}

const ASK_NONE: u32 = u32::MAX;

impl AskAudit {
    fn tick(&mut self, c: &Core) {
        use traffic_core::state::Phase;
        let dt = c.tick_s() as f64;
        let t = c.now().as_secs_f64();
        if self.open.len() < c.veh.len() {
            self.open.resize(c.veh.len(), None);
        }
        if self.entry.len() < c.veh.len() {
            self.entry.resize(c.veh.len(), Entry::default());
        }
        self.track_entries(c, t);
        // Close the asks that ended.
        let mut k = 0;
        while k < self.open_slots.len() {
            let i = self.open_slots[k];
            let r = self.open[i].unwrap();
            let v = &c.veh[i];
            let still =
                v.phase == Phase::Driving && v.trip.trip.0 == r.trip && v.ask_lane == r.ask_lane;
            if still {
                k += 1;
                continue;
            }
            let lane_node = c.net.lanes[r.lane as usize].node;
            let gone = v.trip.trip.0 != r.trip || v.phase != Phase::Driving;
            let outcome = if gone {
                "gone"
            } else if v.lane == r.ask_lane {
                "in"
            } else if v.ask_done_node == lane_node {
                "lapsed"
            } else if v.lane != r.lane {
                "went_on"
            } else {
                "ended_on_lane"
            };
            if outcome == "in" {
                if self.let_in.len() < c.veh.len() {
                    self.let_in.resize(c.veh.len(), (u32::MAX, u32::MAX));
                }
                // Its leader in the lane it entered: let in on this road direction too?
                let mut lead: Option<(f32, usize)> = None;
                for (x, xv) in c.veh.iter().enumerate() {
                    if x != i
                        && xv.phase == Phase::Driving
                        && xv.lane == v.lane
                        && xv.s > v.s
                        && lead.is_none_or(|(ls, _)| xv.s < ls)
                    {
                        lead = Some((xv.s, x));
                    }
                }
                self.ins += 1;
                if let Some((_, x)) = lead {
                    if self.let_in[x] == (c.veh[x].trip.trip.0, lane_node) {
                        self.ins_behind_in += 1;
                    }
                }
                self.let_in[i] = (r.trip, lane_node);
            }
            let h278 = !gone && v.head_skip_lane == r.lane;
            let node = lane_node as usize;
            let (seg, dir) = (
                c.net.segment_ids[node / 2],
                if node.is_multiple_of(2) { "ab" } else { "ba" },
            );
            let _ = writeln!(
                self.rows,
                "{},{:.0},{},{},{},{},{:.1},{:.1},{},{:.0},{:.0},{:.0},{:.0},{:.0},{:.0},{:.1},{:.1},{},{:.0},{},{},{:.1},{},{:.1},{},{},{}",
                r.trip,
                r.t0,
                seg,
                dir,
                c.net.lanes[r.lane as usize].lane_no,
                c.net.lanes[r.ask_lane as usize].lane_no,
                r.len,
                r.d0,
                r.light0,
                r.secs[0],
                r.secs[1],
                r.secs[2],
                r.secs[3],
                t - r.t0,
                r.open_s,
                r.creep_open,
                r.d_open,
                if r.answerer == ASK_NONE { -1 } else { r.answerer as i64 },
                r.answered_s,
                u8::from(r.ans_lead_moved),
                outcome,
                r.d_last,
                u8::from(h278),
                r.s_last - r.s0,
                if r.entry.trip == r.trip && r.entry.node == lane_node {
                    let e = &r.entry;
                    format!(
                        "{:.0},{},{:.1},{:.1},{},{},{:.0},{},{},{:.1},{}",
                        e.t,
                        e.lane_no,
                        e.s,
                        c.net.lanes[r.lane as usize].length,
                        e.kind,
                        u8::from(r.replanned),
                        e.want_t,
                        r.ask_no,
                        r.need,
                        r.use_room,
                        u8::from(r.use_stood)
                    )
                } else {
                    "-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1".to_string()
                },
                u8::from(r.passed),
                u8::from(r.closed),
            );
            self.open[i] = None;
            self.open_slots.swap_remove(k);
        }
        // Open and follow the asks.
        for &i in &c.lists.order {
            let i = i as usize;
            let v = &c.veh[i];
            if v.phase != Phase::Driving || v.ask_lane == traffic_core::rules::NONE {
                continue;
            }
            let lane = &c.net.lanes[v.lane as usize];
            let wl = v.ask_lane;
            let d = lane.length - v.s;
            let len = v.trip.vehicle.length_m;
            let light = traffic_core::junction::approach_light(&c.net, &c.sig, wl);
            if self.open[i].is_none() {
                self.open[i] = Some(AskRec {
                    trip: v.trip.trip.0,
                    t0: t,
                    lane: v.lane,
                    ask_lane: wl,
                    len,
                    d0: d,
                    s0: v.s,
                    s_last: v.s,
                    d_last: d,
                    light0: match light {
                        None => 0,
                        Some(tc::Light::Green) => 1,
                        Some(_) => 2,
                    },
                    secs: [0.0; 4],
                    open_s: -1.0,
                    creep_open: -1.0,
                    d_open: -1.0,
                    answerer: ASK_NONE,
                    answered_s: 0.0,
                    ans_lead_moved: false,
                    entry: self.entry[i],
                    passed: false,
                    closed: false,
                    last_ans: ASK_NONE,
                    replanned: false,
                    ask_no: 0,
                    need: 0,
                    use_room: -1.0,
                    use_stood: false,
                });
                self.open_slots.push(i);
                let e = &mut self.entry[i];
                let same = e.trip == v.trip.trip.0 && e.node == lane.node;
                if same {
                    e.asks += 1;
                }
                let (need, nearest) = Self::need(c, i, e.lane_no);
                let r = self.open[i].as_mut().unwrap();
                r.ask_no = if same { e.asks } else { 0 };
                r.replanned = same && v.plan_tick > e.tick;
                r.need = need;
                if let Some(k) = nearest.filter(|&k| k < 4 && same) {
                    r.use_room = e.room[k as usize];
                    r.use_stood = e.back_stood[k as usize];
                }
            }
            let wlen = c.net.lanes[wl as usize].length;
            let d_wl = c.net.abreast_to_end(v.lane, wl, d);
            let rear = (d_wl + len).max(c.net.abreast_to_end(v.lane, wl, d + len));
            let items = c.lists.lane(wl);
            let (mut a, mut b) = (None, None);
            let mut answerer = None;
            for (k, &x) in items.iter().enumerate() {
                let xv = &c.veh[x as usize];
                if xv.answer == i as u32 {
                    answerer = Some((x, if k > 0 { Some(items[k - 1]) } else { None }));
                }
                if b.is_some() {
                    continue;
                }
                if wlen - xv.s <= rear {
                    a = Some(x);
                } else {
                    b = Some(x);
                }
            }
            let r = self.open[i].as_mut().unwrap();
            let state = match a {
                None => 3,
                Some(x) if c.veh[x as usize].v >= 0.5 => 2,
                Some(_) if matches!(light, Some(l) if l != tc::Light::Green) => 0,
                Some(_) => 1,
            };
            r.secs[state] += dt;
            if r.open_s < 0.0 && state >= 2 {
                r.open_s = t - r.t0;
                r.creep_open = v.s - r.s0;
                r.d_open = d;
            }
            if let Some((x, lead)) = answerer {
                if r.answerer == ASK_NONE {
                    r.answerer = c.veh[x as usize].trip.trip.0;
                }
                r.answered_s += dt;
                if lead.is_some_and(|l| c.veh[l as usize].v >= 0.5) {
                    r.ans_lead_moved = true;
                }
                if let Some(l) = lead {
                    let lv = &c.veh[l as usize];
                    let lead_rear = wlen - lv.s + lv.trip.vehicle.length_m;
                    if d_wl < lead_rear + c.p.s_min - 0.5 {
                        r.passed = true;
                    }
                }
                r.last_ans = x;
            } else if r.last_ans != ASK_NONE {
                let xv = &c.veh[r.last_ans as usize];
                if xv.lane == wl && wlen - xv.s <= rear {
                    r.closed = true;
                }
                r.last_ans = ASK_NONE;
            }
            r.s_last = v.s;
            r.d_last = d;
            if self.trace.contains(&r.trip) {
                let tv = |x: Option<u32>| {
                    x.map_or((-1i64, -1.0f32, -1.0f32), |x| {
                        let xv = &c.veh[x as usize];
                        (xv.trip.trip.0 as i64, xv.v, wlen - xv.s)
                    })
                };
                let (at, av, ad) = tv(a);
                let (bt, bv, bd) = tv(b);
                let _ = writeln!(
                    self.trace_rows,
                    "{},{:.0},{:.1},{:.2},{},{:?},{},{:.2},{:.1},{},{:.2},{:.1},{}",
                    r.trip,
                    t,
                    d,
                    v.v,
                    state,
                    light,
                    at,
                    av,
                    ad,
                    bt,
                    bv,
                    bd,
                    answerer.map_or(-1, |(x, _)| c.veh[x as usize].trip.trip.0 as i64),
                );
            }
        }
    }

    /// Part A: each vehicle's entry onto a road direction, the room of its lanes then, and its
    /// first want of a lane change there.
    fn track_entries(&mut self, c: &Core, t: f64) {
        use traffic_core::state::Phase;
        for (i, v) in c.veh.iter().enumerate() {
            let e = &mut self.entry[i];
            let road = v.phase == Phase::Driving && {
                let l = &c.net.lanes[v.lane as usize];
                !l.is_box() && !l.is_lot()
            };
            if !road {
                if e.trip != v.trip.trip.0 || v.phase != Phase::Driving {
                    e.last_on_road = false;
                }
                continue;
            }
            let lane = &c.net.lanes[v.lane as usize];
            if e.trip != v.trip.trip.0 || e.node != lane.node {
                let launched = e.trip != v.trip.trip.0 || !e.last_on_road;
                let mut room = [0.0f32; 4];
                let mut stood = [false; 4];
                for k in 0..4u8 {
                    let l = c.net.lane_of(lane.node, k);
                    if l == u32::MAX {
                        break;
                    }
                    let ll = &c.net.lanes[l as usize];
                    let back = c
                        .lists
                        .lane(l)
                        .iter()
                        .copied()
                        .rev()
                        .find(|&x| x as usize != i && c.veh[x as usize].lane == l);
                    match back {
                        Some(x) => {
                            let xv = &c.veh[x as usize];
                            room[k as usize] = xv.s - xv.trip.vehicle.length_m;
                            stood[k as usize] = xv.v < 0.5;
                        }
                        None => room[k as usize] = ll.length,
                    }
                }
                *e = Entry {
                    trip: v.trip.trip.0,
                    node: lane.node,
                    t,
                    tick: c.ticks,
                    lane_no: lane.lane_no,
                    s: v.s,
                    kind: u8::from(launched && !e.last_on_road),
                    want_t: -1.0,
                    room,
                    back_stood: stood,
                    asks: 0,
                    last_on_road: true,
                };
            }
            e.last_on_road = true;
            if e.want_t < 0.0 && c.debug_want(i).0 != 0 {
                e.want_t = t;
            }
        }
    }

    /// Part A: the lane changes vehicle `i`'s route's next node needs from lane number `from`
    /// of its road direction (the nearest lane with a movement toward it), and that lane.
    fn need(c: &Core, i: usize, from: u8) -> (u8, Option<u8>) {
        let v = &c.veh[i];
        let node = c.net.lanes[v.lane as usize].node;
        let route = c.route_nodes(i);
        let Some(&next) = route.get(v.route_pos as usize + 1) else {
            return (0, None);
        };
        let mut best: Option<u8> = None;
        for k in 0..8u8 {
            let l = c.net.lane_of(node, k);
            if l == u32::MAX {
                break;
            }
            let reaches = c
                .net
                .movements_of_lane(l)
                .iter()
                .any(|&m| c.net.edge_to[c.net.movements[m as usize].edge as usize] == next);
            if reaches && best.is_none_or(|b| k.abs_diff(from) < b.abs_diff(from)) {
                best = Some(k);
            }
        }
        (best.map_or(0, |b| b.abs_diff(from)), best)
    }

    fn finish(&self) {
        let head = "trip,t0,seg,dir,lane_no,ask_lane_no,len,d0,light0,red_stand_s,green_stand_s,moving_s,clear_s,dur_s,open_after_s,creep_to_open,d_open,answerer,answered_s,ans_lead_moved,outcome,d_end,h278,creep_total,entry_t,entry_lane_no,entry_s,lane_len,entry_kind,replanned,want_t,ask_no,need,use_room,use_stood,passed,closed\n";
        std::fs::write(
            format!("{}_asks.csv", self.prefix),
            format!("{head}{}", self.rows),
        )
        .expect("--ask-audit: write");
        std::fs::write(
            format!("{}_lets.txt", self.prefix),
            format!(
                "let-ins {}; directly behind a vehicle let in on the same road direction {} ({:.1} %)
",
                self.ins,
                self.ins_behind_in,
                100.0 * self.ins_behind_in as f64 / self.ins.max(1) as f64
            ),
        )
        .expect("--ask-audit: write");
        if !self.trace.is_empty() {
            let h = "trip,t,d,v,state,light,a_trip,a_v,a_d,b_trip,b_v,b_d,answerer\n";
            std::fs::write(
                format!("{}_trace.csv", self.prefix),
                format!("{h}{}", self.trace_rows),
            )
            .expect("--ask-trace: write");
        }
    }
}

/// L1 (case 4): per frame within a window, the vehicles on one road direction, per lane, in the
/// classes of CONTRACT 27.3's test: moving (1 m/s or more); its own leader not holding (none,
/// moving, or over 30 m ahead); held with no lane beside that has 15 m more room; held with
/// room beside, by its lane wish and why the change is refused. Vehicle-frames.
struct LaneProbe {
    node: u32,
    from_s: f64,
    to_s: f64,
    /// [lane][class]: 0 moving, 1 not held, 2 held without room beside, 3 held with room and
    /// no wish, 4 held with room and a wish allowed, 5.. held with room, refused for reason k
    /// (`lane_change_refusal` 1..7) at 4 + k, 12 no such lane.
    n: [[u64; 13]; 3],
    frames: u64,
}

impl LaneProbe {
    fn parse(s: &str) -> LaneProbe {
        let p: Vec<&str> = s.split(':').collect();
        let dir = if p[1] == "ab" {
            tc::Direction::AToB
        } else {
            tc::Direction::BToA
        };
        LaneProbe {
            node: p[0].parse::<u32>().unwrap() * 2 + dir.index() as u32,
            from_s: p[2].parse().unwrap(),
            to_s: p[3].parse().unwrap(),
            n: [[0; 13]; 3],
            frames: 0,
        }
    }

    fn frame(&mut self, core: &Core) {
        let t = core.now().as_secs_f64();
        if t < self.from_s || t >= self.to_s {
            return;
        }
        self.frames += 1;
        let net = &core.net;
        // The segment id in the switch is the dataset's: find its index.
        let node = {
            let seg = self.node / 2;
            match net.segment_ids.iter().position(|&id| id == seg) {
                Some(ix) => ix as u32 * 2 + self.node % 2,
                None => return,
            }
        };
        let nl = net.node_lanes[node as usize].min(3);
        // Per lane: the vehicles front first, (s, rear, v, slot).
        let mut rows: Vec<Vec<(f32, f32, f32, usize)>> = Vec::new();
        for k in 0..nl {
            let l = net.lane_of(node, k);
            let mut xs: Vec<(f32, f32, f32, usize)> = core
                .lists
                .lane(l)
                .iter()
                .map(|&x| {
                    let v = &core.veh[x as usize];
                    (v.s, v.s - v.trip.vehicle.length_m, v.v, x as usize)
                })
                .filter(|&(_, _, _, x)| core.veh[x].lane == l)
                .collect();
            xs.sort_by(|a, b| b.0.total_cmp(&a.0));
            rows.push(xs);
        }
        let len = |k: usize| net.lanes[net.lane_of(node, k as u8) as usize].length;
        // The room ahead of `s` on lane k.
        let room = |k: usize, s: f32| -> f32 {
            rows[k]
                .iter()
                .filter(|r| r.0 >= s)
                .map(|r| r.1 - s)
                .fold(len(k) - s, f32::min)
        };
        for k in 0..nl as usize {
            for (i, &(s, _, v, slot)) in rows[k].iter().enumerate() {
                let class = if v >= 1.0 {
                    0
                } else if i == 0 || rows[k][i - 1].2 >= 1.0 || rows[k][i - 1].1 - s > 30.0 {
                    1
                } else {
                    let gap = rows[k][i - 1].1 - s;
                    let beside = |d: i32| {
                        let j = k as i32 + d;
                        (j >= 0 && j < nl as i32) && room(j as usize, s) >= gap.max(0.0) + 15.0
                    };
                    if !beside(-1) && !beside(1) {
                        2
                    } else {
                        let (want, why, _) = core.lane_want(slot);
                        if want == 0 {
                            3
                        } else if why == 0 {
                            4
                        } else if why == u8::MAX {
                            12
                        } else {
                            4 + why as usize
                        }
                    }
                };
                self.n[k][class] += 1;
            }
        }
    }

    fn report(&self) -> String {
        let mut o = format!(
            "LANEPROBE {} frames. Per lane, vehicle-frames: moving / not held / held, no room beside / held, room, no wish / held, room, wish allowed / refused: put this tick, promises, start reserved, follower, leader, crossing, holder behind that cannot stop / no lane
",
            self.frames
        );
        for (k, r) in self.n.iter().enumerate() {
            o.push_str(&format!(
                "LANEPROBE lane {k}: {r:?}
"
            ));
        }
        o
    }
}

/// `--left-heads` (CONTRACT 25.2): left heads (the first vehicle of a road lane, standing
/// within 3 m of its end, whose next movement is a left or a turn back at a signalled
/// junction): each stand from its start to its end, against the junction's cycle (the
/// recorded green and yellow of both groups, 450 and 30 s where none is recorded). Measures
/// only; read every frame.
#[derive(Default)]
struct LeftHeads {
    /// Per junction index: its cycle, s (0: not signalled).
    cycle: Vec<f32>,
    /// Open stands: slot -> (trip, start s, junction).
    open: HashMap<u32, (u32, f64, u32)>,
    /// Closed stands: (wait s, cycle s, junction).
    done: Vec<(f64, f32, u32)>,
}

impl LeftHeads {
    fn frame(&mut self, c: &Core) {
        use traffic_core::net::TurnKind;
        if self.cycle.is_empty() {
            let nj = c
                .net
                .movements
                .iter()
                .map(|m| m.junction + 1)
                .max()
                .unwrap_or(0);
            self.cycle = vec![0.0; nj as usize];
            for (s, &j) in c.net.signals.iter().enumerate() {
                let g = c.net.signal_green_s[s];
                let y = c.net.signal_yellow_s[s];
                let cyc: f32 = (0..2)
                    .map(|k| g[k].unwrap_or(450.0) + y[k].unwrap_or(30.0))
                    .sum();
                if (j as usize) < self.cycle.len() {
                    self.cycle[j as usize] = cyc;
                }
            }
        }
        let now = c.now().0 as f64 / 1e6;
        let mut seen: Vec<u32> = Vec::new();
        for (i, v) in c.veh.iter().enumerate() {
            if v.phase != traffic_core::state::Phase::Driving || v.v > 0.05 {
                continue;
            }
            let lane = &c.net.lanes[v.lane as usize];
            if lane.node == traffic_core::rules::NONE || lane.is_lot() || lane.length - v.s > 3.0 {
                continue;
            }
            if c.lists.lane(v.lane).iter().any(|&x| {
                x as usize != i
                    && c.veh[x as usize].lane == v.lane
                    && c.veh[x as usize].phase == traffic_core::state::Phase::Driving
                    && c.veh[x as usize].s > v.s
            }) {
                continue;
            }
            let route = c.route_nodes(i);
            let pos = v.route_pos as usize;
            let Some(&next) = route.get(pos + 1) else {
                continue;
            };
            let Some(m) = c
                .net
                .movements_of_lane(v.lane)
                .iter()
                .map(|&m| &c.net.movements[m as usize])
                .find(|m| c.net.lanes[m.to_lane as usize].node == next)
            else {
                continue;
            };
            if !matches!(m.kind, TurnKind::Left | TurnKind::UTurn) {
                continue;
            }
            let cyc = self.cycle.get(m.junction as usize).copied().unwrap_or(0.0);
            if cyc <= 0.0 {
                continue;
            }
            seen.push(i as u32);
            let e = self
                .open
                .entry(i as u32)
                .or_insert((v.trip.trip.0, now, m.junction));
            if e.0 != v.trip.trip.0 {
                *e = (v.trip.trip.0, now, m.junction);
            }
        }
        seen.sort_unstable();
        let ended: Vec<u32> = self
            .open
            .keys()
            .copied()
            .filter(|k| seen.binary_search(k).is_err())
            .collect();
        for k in ended {
            let (_, t0, j) = self.open.remove(&k).unwrap();
            self.done.push((now - t0, self.cycle[j as usize], j));
        }
    }

    fn finish(&mut self, c: &Core, day: &str) {
        let now = c.now().0 as f64 / 1e6;
        let mut open: Vec<_> = self.open.drain().collect();
        open.sort_unstable_by_key(|x| x.0);
        for (_, (_, t0, j)) in open {
            self.done.push((now - t0, self.cycle[j as usize], j));
        }
        let over2: Vec<_> = self
            .done
            .iter()
            .filter(|d| d.0 > 2.0 * d.1 as f64)
            .collect();
        let mut w: Vec<f64> = self.done.iter().map(|d| d.0).collect();
        w.sort_by(f64::total_cmp);
        let q = |p: f64| {
            w.get(((w.len() as f64 - 1.0) * p).round() as usize)
                .copied()
                .unwrap_or(0.0)
        };
        let mut by_j: std::collections::BTreeMap<u32, u32> = Default::default();
        for d in &over2 {
            *by_j.entry(d.2).or_default() += 1;
        }
        let mut top: Vec<_> = by_j.into_iter().collect();
        top.sort_by(|a, b| b.1.cmp(&a.1).then(a.0.cmp(&b.0)));
        eprintln!(
            "LEFTHEADS {day}: stands {}, standing more than two cycles {} (at {} junctions; most: {}); wait p50 {:.0} p90 {:.0} p99 {:.0} max {:.0} s",
            self.done.len(),
            over2.len(),
            top.len(),
            top.iter().take(5).map(|(j, n)| format!("junction {}: {n}", c.net.junction_ids.get(*j as usize).copied().unwrap_or(*j))).collect::<Vec<_>>().join(", "),
            q(0.5),
            q(0.9),
            q(0.99),
            w.last().copied().unwrap_or(0.0)
        );
    }
}

/// K7 (`--lane-census L`): per frame, the first reason the join's room count (CONTRACT 22.4,
/// `join_room`) would find lane L taken, the frames a join waits for it apart; for a vehicle
/// on the lane that does not hold its way out, its state and hold. Measures only.
#[derive(Default)]
struct LaneCensus {
    lane: u32,
    /// [all frames, frames a join waits], each by reason: free, promised, incoming, standing
    /// without its way out, moving out but stopping in the lane, the last out too close, no
    /// place.
    why: [[u64; 7]; 2],
    /// The vehicles without their way out, by (join waits, state and hold).
    held: std::collections::BTreeMap<(bool, String), u64>,
    /// The frames a join waits, by whose turn (road, join).
    turn: [u64; 2],
    /// Traces printed (every 200th frame with a join waiting behind an arrival, 25 at most).
    traced: u32,
    seen: u32,
    /// Network-wide: per trip, the frames it stood on its last lane with its stop (19.2) past
    /// the lane's end, the lane, and the visits (separate stands).
    beyond: std::collections::BTreeMap<u32, (u32, u32, u32, bool)>,
}

impl LaneCensus {
    fn frame(&mut self, c: &Core) {
        let l = self.lane as usize;
        let ll = c.net.lanes[l].length;
        let w = c.lists.join_wait[l];
        let waits = usize::from(w != u64::MAX && w + 1 >= c.ticks);
        if waits == 1 {
            self.turn[usize::from(c.lists.join_turn[l] == 1)] += 1;
        }
        let stop = |x: &traffic_core::state::Veh| {
            let b = x.trip.vehicle.braking_m_s2.max(1e-4);
            x.v * x.v / (2.0 * b)
        };
        let s_min = c.p.s_min;
        let mut k = 0;
        if c.lists.reserved[l] > 0.0 {
            k = 1;
        } else if c.lists.incoming[l] > 0.0 {
            k = 2;
        }
        let mut place = ll;
        let out = c.output();
        for &x in c.lists.lane(self.lane) {
            let xv = &c.veh[x as usize];
            if xv.lane != self.lane || xv.phase != traffic_core::state::Phase::Driving {
                continue;
            }
            let rear = xv.s - xv.trip.vehicle.length_m;
            if xv.ncommit == 0 {
                let ov = &out.vehicles[x as usize];
                let key = format!(
                    "{:?} {:?}{}",
                    ov.state,
                    ov.hold,
                    if xv.flags & traffic_core::state::flag::KERB_START != 0 {
                        " (kerb start)"
                    } else {
                        ""
                    }
                );
                *self.held.entry((waits == 1, key)).or_default() += 1;
                if waits == 1 && ov.hold == tc::Hold::Arrival && self.traced < 25 {
                    self.seen += 1;
                    if self.seen % 200 == 1 {
                        self.traced += 1;
                        let d = c.debug_trip(xv.trip.trip.0);
                        eprintln!(
                            "K7A {:.0} lane {} ({ll:.2} m) trip {} s {:.2} v {:.3} len {:.2} flags {} stand {:.0} s | {}",
                            out.now.as_secs_f64(),
                            self.lane,
                            xv.trip.trip.0,
                            xv.s,
                            xv.v,
                            xv.trip.vehicle.length_m,
                            xv.flags,
                            xv.stand_s,
                            d.lines().take(4).collect::<Vec<_>>().join(" / ")
                        );
                    }
                }
                if k == 0 {
                    k = 3;
                }
            } else if rear + stop(xv) < ll + s_min && k == 0 {
                k = 4;
            }
            place = place.min(rear - s_min);
        }
        if k == 0 {
            if let Some((x, driven)) = c.lists.exit_leader(&c.veh, self.lane) {
                let lv = &c.veh[x as usize];
                let rear = ll + driven - lv.trip.vehicle.length_m;
                if rear + stop(lv) < ll + s_min {
                    k = 5;
                }
                place = place.min(rear - s_min);
            }
        }
        if k == 0 && place < 0.5 {
            k = 6;
        }
        self.why[0][k] += 1;
        if waits == 1 {
            self.why[1][k] += 1;
        }
    }

    /// Every vehicle standing on its last lane whose stop, moved by 19.2, lies past the lane's
    /// end (it can never reach it).
    fn beyond(&mut self, c: &Core) {
        for e in self.beyond.values_mut() {
            e.3 = false;
        }
        let out = c.output();
        for (i, v) in c.veh.iter().enumerate() {
            if v.phase != traffic_core::state::Phase::Driving
                || v.lane == u32::MAX
                || v.seat == u32::MAX
                || out.vehicles[i].hold != tc::Hold::Arrival
            {
                continue;
            }
            let ln = &c.net.lanes[v.lane as usize];
            if ln.node != v.dest_node
                || traffic_core::junction::stop_off(&c.net, v, v.lane) <= ln.length
            {
                continue;
            }
            let e = self
                .beyond
                .entry(v.trip.trip.0)
                .or_insert((0, v.lane, 0, false));
            e.0 += 1;
            e.1 = v.lane;
            e.3 = true;
        }
        for e in self.beyond.values_mut() {
            if e.3 && e.0 == 1 {
                e.2 = 1;
            }
        }
    }

    fn finish(&self) {
        let frames: u64 = self.beyond.values().map(|e| u64::from(e.0)).sum();
        let mut lanes: std::collections::BTreeMap<u32, (u32, u64)> = Default::default();
        for e in self.beyond.values() {
            let x = lanes.entry(e.1).or_default();
            x.0 += 1;
            x.1 += u64::from(e.0);
        }
        eprintln!(
            "K7B vehicles standing on their last lane with their stop past its end: {} trips, {} frames (frames of 8 s: {:.0} vehicle-hours), on {} lanes",
            self.beyond.len(),
            frames,
            frames as f64 * 8.0 / 3600.0,
            lanes.len()
        );
        let mut by: Vec<_> = lanes.into_iter().collect();
        by.sort_by_key(|x| std::cmp::Reverse(x.1 .1));
        for (l, (n, f)) in by.iter().take(15) {
            eprintln!("K7B lane {l}: {n} trips, {f} frames");
        }
        for (n, w) in ["all frames", "frames a join waits"].iter().zip(self.why) {
            eprintln!(
                "K7L lane {} {n}: {} | free {} promised {} incoming {} standing without its way out {} moving out but stopping in it {} last out too close {} no place {}",
                self.lane,
                w.iter().sum::<u64>(),
                w[0], w[1], w[2], w[3], w[4], w[5], w[6]
            );
        }
        eprintln!(
            "K7L lane {} frames a join waits, the road's turn {} the join's {}",
            self.lane, self.turn[0], self.turn[1]
        );
        for ((waits, k), n) in &self.held {
            eprintln!(
                "K7L lane {} without its way out{}: {k}: {n}",
                self.lane,
                if *waits { ", a join waiting" } else { "" }
            );
        }
    }
}

/// K6 (`--sigstats`): per signal and hour, the frames green and the greens started per
/// group; and the pairs of signals joined by a short lane (shorter than the day's longest
/// vehicle), with the frames each pair's two groups were green together.
struct SigStats {
    hour: i64,
    frames: u32,
    sig_junction: Vec<u32>,
    green: Vec<[u32; 2]>,
    starts: Vec<[u32; 2]>,
    last: Vec<[bool; 2]>,
    pairs: Vec<SigPair>,
}

struct SigPair {
    lane: u32,
    seg: u32,
    len: f32,
    ja: u32,
    jb: u32,
    sa: u32,
    ga: usize,
    sb: u32,
    gb: usize,
    short_for: &'static str,
    frames: u64,
    a: u64,
    b: u64,
    both: u64,
}

impl SigStats {
    fn new(c: &Core, shortest: f32, median: f32, longest: f32) -> Self {
        let net = &c.net;
        let n = c.sig.len();
        let mut sig_junction = vec![u32::MAX; n];
        for (j, jc) in net.junctions.iter().enumerate() {
            if jc.signal != u32::MAX {
                sig_junction[jc.signal as usize] = net.junction_ids[j];
            }
        }
        // The exit lanes (a movement's `to_lane`), short under today's test and under 22.6.
        let mut exit = vec![false; net.lanes.len()];
        for m in &net.movements {
            exit[m.to_lane as usize] = true;
        }
        let lens: Vec<f32> = (0..net.lanes.len())
            .filter(|&l| exit[l])
            .map(|l| net.lanes[l].length)
            .collect();
        let count = |lim: f32| lens.iter().filter(|&&x| x < lim).count();
        let sc = c.p.stand_clear_m;
        eprintln!(
            "K6L exit lanes {}; vehicle length shortest {shortest:.2} median {median:.2} longest {longest:.2}; stand_clear_m {sc}",
            lens.len()
        );
        eprintln!(
            "K6L short today (lane < vehicle + {sc}): median {} longest {} shortest {} | short under 22.6 (lane < vehicle): median {} longest {} shortest {}",
            count(median + sc),
            count(longest + sc),
            count(shortest + sc),
            count(median),
            count(longest),
            count(shortest)
        );
        for seg in [259u32, 418] {
            for (l, ln) in net.lanes.iter().enumerate() {
                if ln.is_box() || ln.is_lot() || ln.node == u32::MAX {
                    continue;
                }
                if net.node_segment[ln.node as usize] == seg {
                    eprintln!(
                        "K6L segment {seg} lane {l} node {} lane_no {} length {:.3} (exit lane {}) control {:?}",
                        ln.node, ln.lane_no, ln.length, exit[l], net.node_control[ln.node as usize]
                    );
                }
            }
        }
        let mut pairs: Vec<SigPair> = Vec::new();
        for (l, ln) in net.lanes.iter().enumerate() {
            if !exit[l] || ln.is_box() || ln.is_lot() || ln.length >= longest || ln.node == u32::MAX
            {
                continue;
            }
            let nb = ln.node as usize;
            if ln.junction == u32::MAX || net.node_control[nb] != tc::Control::Signal {
                continue;
            }
            let sb = net.junctions[ln.junction as usize].signal;
            if sb == u32::MAX {
                continue;
            }
            for m in net.movements.iter().filter(|m| m.to_lane as usize == l) {
                let fl = &net.lanes[m.from_lane as usize];
                let na = fl.node as usize;
                if fl.junction == u32::MAX || net.node_control[na] != tc::Control::Signal {
                    continue;
                }
                let sa = net.junctions[fl.junction as usize].signal;
                if sa == u32::MAX {
                    continue;
                }
                let ga = net.node_group[na] as usize;
                if pairs
                    .iter()
                    .any(|p| p.lane as usize == l && p.sa == sa && p.ga == ga)
                {
                    continue;
                }
                pairs.push(SigPair {
                    lane: l as u32,
                    seg: net.node_segment[nb],
                    len: ln.length,
                    ja: net.junction_ids[fl.junction as usize],
                    jb: net.junction_ids[ln.junction as usize],
                    sa,
                    ga,
                    sb,
                    gb: net.node_group[nb] as usize,
                    short_for: if ln.length < shortest {
                        "everyone"
                    } else if ln.length < median {
                        "the median and longer"
                    } else {
                        "longer than the median"
                    },
                    frames: 0,
                    a: 0,
                    b: 0,
                    both: 0,
                });
            }
        }
        SigStats {
            hour: i64::MIN,
            frames: 0,
            sig_junction,
            green: vec![[0; 2]; n],
            starts: vec![[0; 2]; n],
            last: vec![[false; 2]; n],
            pairs,
        }
    }

    fn frame(&mut self, c: &Core) {
        let now = c.output().now.as_secs_f64();
        let h = ((now - 21600.0) / 3600.0).floor() as i64;
        if h != self.hour {
            self.flush();
            self.hour = h;
        }
        self.frames += 1;
        for (s, sg) in c.sig.iter().enumerate() {
            for g in 0..2 {
                let on = sg.lights[g] == tc::Light::Green;
                if on {
                    self.green[s][g] += 1;
                    if !self.last[s][g] {
                        self.starts[s][g] += 1;
                    }
                }
                self.last[s][g] = on;
            }
        }
        for p in &mut self.pairs {
            let a = c.sig[p.sa as usize].lights[p.ga] == tc::Light::Green;
            let b = c.sig[p.sb as usize].lights[p.gb] == tc::Light::Green;
            p.frames += 1;
            p.a += a as u64;
            p.b += b as u64;
            p.both += (a && b) as u64;
        }
    }

    fn flush(&mut self) {
        if self.frames == 0 {
            return;
        }
        for s in 0..self.green.len() {
            let f = self.frames as f64;
            let st = self.starts[s];
            eprintln!(
                "K6S h{} junction {} frames {} green g0 {:.3} g1 {:.3} greens started g0 {} g1 {} cycle_s {:.0}",
                self.hour,
                self.sig_junction[s],
                self.frames,
                self.green[s][0] as f64 / f,
                self.green[s][1] as f64 / f,
                st[0],
                st[1],
                if st[0].max(st[1]) > 0 { 3600.0 / st[0].max(st[1]) as f64 } else { f64::INFINITY }
            );
        }
        self.frames = 0;
        self.green.iter_mut().for_each(|x| *x = [0; 2]);
        self.starts.iter_mut().for_each(|x| *x = [0; 2]);
    }

    fn finish(&mut self, _c: &Core) {
        self.flush();
        for p in &self.pairs {
            eprintln!(
                "K6P segment {} lane {} ({:.2} m, short for {}) junction {} group {} -> junction {} group {}: frames {} A green {} B green {} both {}",
                p.seg, p.lane, p.len, p.short_for, p.ja, p.ga, p.jb, p.gb, p.frames, p.a, p.b, p.both
            );
        }
    }
}

/// How many junctions the K4E and K4J lists give per look (30 with `--sigstats`, K6).
static K4TOP: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(10);

fn k4_top() -> usize {
    K4TOP.load(std::sync::atomic::Ordering::Relaxed)
}

static WALKER2: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

fn walker2() -> bool {
    WALKER2.load(std::sync::atomic::Ordering::Relaxed)
}

const WAITS: [&str; 6] = [
    "red",
    "no room beyond (the lane it wants)",
    "room, a conflicting movement held",
    "room, no conflict held (priority, gap)",
    "at its kerb (arrival)",
    "other",
];

struct HeadRec {
    at: f64,
    trip: u32,
    place: tc::Place,
    hold: tc::Hold,
    wants: tc::Place,
    debug: String,
}

/// S12 / CONTRACT 16.8 (d): `(junction_id, distinct_trips, max_stand_s)` for one lane.
type FrozenPlace = (i64, std::collections::HashSet<u32>, f32);

#[derive(Default)]
struct Anatomy {
    start: f64,
    /// `--road-cut PREFIX` (lane 2): tables by hour and by road. Off by default.
    cut: RoadCut,
    hours: Vec<HourRow>,
    heads: Vec<HeadRec>,
    seen: std::collections::HashSet<u32>,
    last_delivered: u64,
    /// Scratch: per road lane key, the head (offset, slot).
    head_of: HashMap<(u32, u8, u8), (f32, usize)>,
    /// J5b's chains (`--chains`), off by default.
    chains: Chains,
    /// K18: per hour, at its last frame, each wait-for cycle's lanes
    /// (`segment:direction:lane@junction`, the junction the head stands before).
    rings: Vec<Vec<String>>,
    /// S12 / CONTRACT 16.8 (d): lane heads that stood an hour or more (`>= 3600 s`), by place
    /// `(segment, direction, lane)`.
    frozen_hour: std::collections::BTreeMap<(u32, u8, u8), FrozenPlace>,
}

/// Where a chain of standing vehicles ends (J5b, J6).
const ROOTS: [&str; 9] = [
    "a cycle",
    "a red light",
    "a conflict held (its holder moving or not found)",
    "a gap or priority",
    "a kerb, a lot curve or a seat",
    "a moving vehicle",
    "nothing found ahead",
    "a chain longer than 5,000",
    "the road clear at the lot's join",
];
const R_CYCLE: u8 = 0;
const R_RED: u8 = 1;
const R_CONFLICT: u8 = 2;
const R_GAP: u8 = 3;
const R_ARRIVAL: u8 = 4;
const R_MOVING: u8 = 5;
const R_NOTHING: u8 = 6;
const R_LONG: u8 = 7;
const R_JOIN: u8 = 8;

/// J5b and J6: every vehicle on a road or in a box standing over 10 minutes is followed to
/// the end of its chain: the vehicle ahead on its lane (or the one that left it last, its
/// rear still over the line); at its line, refused: the lane it wants when the room test
/// refuses (and the lane beyond a short exit lane with the chaining), the vehicle holding a
/// conflict when that one stands; in a box, its exit lane's last vehicle. Hourly looks give
/// the counts (`--chains`); every frame the cycles are found, with the frame each closes,
/// and (`--breaker`) one head of a cycle that has stood 60 s may enter without room.
/// K10: one chain end at a look: vehicles behind, root kind, the core's view.
type ChainEnd = (u32, usize, String);

/// K20: one head's record (looks, longest stand s, junction, segment, direction, lane, the
/// holder's trip at the first look).
type K20Head = (u32, f32, u32, u32, u8, u8, u32);

#[derive(Default)]
struct Chains {
    on: bool,
    /// K20: per trip, its longest stand on a road or in a box when 30 minutes or more, s.
    k20_long: HashMap<u32, f32>,
    /// K20: heads of a road lane waiting for room promised to a vehicle behind them on
    /// their own lane (CONTRACT 19.11 for a lane change), looked at once a simulated
    /// minute: per trip (looks, longest stand s, junction, segment, direction, lane).
    k20_heads: HashMap<u32, K20Head>,
    k20_next: f64,
    breaker: bool,
    /// How many heads the last look lists (`--chains-top N`, default 15).
    top_n: usize,
    next_h: usize,
    rows: Vec<ChainRow>,
    /// At the last look: (vehicles behind, root trip, root kind, the core's view).
    top: Vec<(u32, u32, usize, String)>,
    /// K10: at each look, its hour and the 3 ends with the most vehicles behind them.
    hour_tops: Vec<(String, Vec<ChainEnd>)>,
    /// Scratch, per slot: the walk that reached it, and its root (slot, kind).
    stamp: Vec<u32>,
    memo: Vec<(u32, u8)>,
    walk: u32,
    /// The cycles found by the current walk (their vehicles, in chain order).
    found: Vec<Vec<usize>>,
    /// Every cycle seen, by its heads' trips.
    cycles: HashMap<Vec<u32>, CycleRec>,
    last_frame_s: f64,
    /// Breaker: heads forced.
    fired: u64,
    /// Per slot: (trip, the end kind) of its last refusal at its line on green (or with no
    /// light), from the frames; a head now at red is classified by it.
    green_why: Vec<(u32, u8)>,
    /// Per trip: (passed its kerb, refused at its kerb), from the route trace; and totals.
    kerb: HashMap<u32, (u32, u32)>,
    kerb_total: (u64, u64),
    /// Trip -> slot, rebuilt on a miss.
    slot_of: HashMap<u32, usize>,
    /// The kerbs passed by where the vehicle was: [not in the kerb lane, in it with the
    /// kerb point < 2 m, 2-10 m, 10-30 m, >= 30 m into the lane]; first passes of a trip,
    /// then all passes; and of the first passes, the ones bound for a lot.
    pass_where: [[u64; 5]; 2],
    pass_lot: u64,
    /// The first few first passes of each kind: (s, trip, node, lane_no / lanes, kerb point, s).
    pass_ex: [Vec<String>; 5],
    /// CONTRACT 19.1's waits (K1): per slot, (trip, since when) while it waits short of its
    /// kerb point for the kerb lane; the finished waits, s; the waits still on at the end.
    /// K2: per slot, the trip waiting for a lane, since when, and whether on its last segment.
    kwait: Vec<(u32, f64, bool)>,
    /// K2: the finished waits for a lane on the last segment (its kerb's).
    kwait_last: Vec<f64>,
    kwait_done: Vec<f64>,
    kwait_open: Vec<f64>,
    kwait_list: Vec<String>,
    /// K2: deliveries from the road, and of them out of the kerb lane.
    deliv: (u64, u64),
    /// K1, at the last look: the heads at a kerb, a lot curve or a seat by what they wait
    /// for (the wait, vehicles behind, heads).
    arr_sub: Vec<(String, u32, u32)>,
    /// K4 (`--k4`): at each hourly look, the heads with nothing found ahead (their state,
    /// in full the first time a trip is seen) and the junctions the chains end at.
    k4: bool,
    k4_seen: std::collections::HashSet<u32>,
    /// `--k4-stop H`: end the process after the look at hour H (traces).
    k4_stop: Option<usize>,
}

#[derive(Clone, Default)]
struct ChainRow {
    /// The end of this hour of the window.
    hour: usize,
    standing: u32,
    by: [u32; 9],
    roots: [u32; 9],
    /// Of the standing: those that passed their kerb at least once.
    passed: u32,
    /// Trips waiting at their origin by `Hold`, and the `ExitFull` ones by their root.
    origin: Vec<(tc::Hold, u32)>,
    exit_full_by: [u32; 9],
}

#[derive(Clone, Default)]
struct CycleRec {
    first_s: f64,
    last_s: f64,
    /// Since when it has been seen at every frame.
    run_from_s: f64,
    fired_s: f64,
    vehicles: usize,
    /// Its vehicles that had passed their kerb at least once when it closed.
    passed: usize,
    kind: String,
    desc: String,
}

impl Chains {
    /// K20: every frame, the trips standing 30 minutes or more; once a simulated minute, the
    /// heads of road lanes standing 60 s or more that wait for room promised to a granted
    /// vehicle behind them on their own lane.
    fn k20_look(&mut self, c: &Core, out: &tc::StepOutput<'_>, now: f64) {
        for (i, ov) in out.vehicles.iter().enumerate() {
            if matches!(ov.state, tc::VehicleState::OnRoad | tc::VehicleState::InBox)
                && c.veh[i].stand_s >= 1800.0
            {
                let e = self.k20_long.entry(ov.trip.0).or_insert(0.0);
                *e = e.max(c.veh[i].stand_s);
            }
        }
        if now < self.k20_next {
            return;
        }
        self.k20_next = now + 60.0;
        let net = &c.net;
        for (i, ov) in out.vehicles.iter().enumerate() {
            let v = &c.veh[i];
            if ov.state != tc::VehicleState::OnRoad
                || v.stand_s < 60.0
                || v.lane == u32::MAX
                || net.lanes[v.lane as usize].is_box()
                || c.lists.list_pos[i] != 0
                || c.lists.lane(v.lane).first() != Some(&(i as u32))
            {
                continue;
            }
            let (res, why) = Self::next(c, out, &self.green_why, i);
            let Ok(h) = res else { continue };
            if !why.contains("promised to a granted vehicle") || h == i || c.veh[h].lane != v.lane {
                continue;
            }
            let ln = &net.lanes[v.lane as usize];
            let (seg, dir) = (ln.node / 2, (ln.node % 2) as u8);
            let e = self.k20_heads.entry(ov.trip.0).or_insert((
                0,
                0.0,
                ln.junction,
                seg,
                dir,
                ln.lane_no,
                out.vehicles[h].trip.0,
            ));
            e.0 += 1;
            e.1 = e.1.max(v.stand_s);
        }
    }

    fn kerb_tally(&mut self, c: &Core) {
        let rec = c.route_trace();
        if rec.is_empty() {
            return;
        }
        let out = c.output();
        for r in rec {
            if r.kind == traffic_core::trace_kind::PASSED {
                let e = self.kerb.entry(r.trip).or_default();
                let first = e.0 == 0;
                e.0 += 1;
                self.kerb_total.0 += 1;
                let ok = |m: &HashMap<u32, usize>| {
                    m.get(&r.trip).is_some_and(|&i| {
                        i < out.vehicles.len() && out.vehicles[i].trip.0 == r.trip
                    })
                };
                if !ok(&self.slot_of) {
                    self.slot_of.clear();
                    for (i, v) in out.vehicles.iter().enumerate() {
                        self.slot_of.insert(v.trip.0, i);
                    }
                }
                if let Some(&i) = self.slot_of.get(&r.trip) {
                    let v = &c.veh[i];
                    let lane = &c.net.lanes[v.lane as usize];
                    let b = if lane.is_box()
                        || lane.node == u32::MAX
                        || lane.lane_no + 1 != c.net.node_lanes[lane.node as usize]
                    {
                        0
                    } else if v.dest_off < 2.0 {
                        1
                    } else if v.dest_off < 10.0 {
                        2
                    } else if v.dest_off < 30.0 {
                        3
                    } else {
                        4
                    };
                    if first {
                        if self.pass_ex[b].len() < 6 {
                            self.pass_ex[b].push(format!(
                                "{:.0} s trip {} node {} lane {}/{} kerb at {:.1} m, s {:.1} of {:.1} m",
                                out.now.as_secs_f64(),
                                r.trip,
                                lane.node,
                                lane.lane_no,
                                if lane.node == u32::MAX { 0 } else { c.net.node_lanes[lane.node as usize] },
                                v.dest_off,
                                v.s,
                                lane.length
                            ));
                        }
                        self.pass_where[0][b] += 1;
                        if v.seat != u32::MAX && c.net.group_entry[v.seat as usize] != u32::MAX {
                            self.pass_lot += 1;
                        }
                    }
                    self.pass_where[1][b] += 1;
                }
            } else if r.kind == traffic_core::trace_kind::REFUSED {
                self.kerb.entry(r.trip).or_default().1 += 1;
                self.kerb_total.1 += 1;
            }
        }
    }

    /// K2: the waits for a lane (CONTRACT 19.1 forbids them at a kerb), every frame: a
    /// vehicle standing with a lane change wanted, not behind a close leader, at a red light
    /// or in a box, and not at its own stop.
    fn lane_waits(&mut self, c: &Core) {
        let out = c.output();
        let now = out.now.as_secs_f64();
        let n = out.vehicles.len();
        if self.kwait.len() < n {
            self.kwait.resize(n, (u32::MAX, 0.0, false));
        }
        for i in 0..n {
            let ov = &out.vehicles[i];
            let w = Self::lane_waiting(c, ov, i);
            let k = &mut self.kwait[i];
            if k.0 != u32::MAX && (!w || k.0 != ov.trip.0) {
                self.kwait_done.push(now - k.1);
                if k.2 {
                    self.kwait_last.push(now - k.1);
                }
                *k = (u32::MAX, 0.0, false);
            }
            if w && k.0 == u32::MAX {
                let v = &c.veh[i];
                let last = c.net.lanes[v.lane as usize].node == v.dest_node;
                *k = (ov.trip.0, now, last);
            }
        }
    }

    fn lane_waiting(c: &Core, ov: &tc::VehicleView, i: usize) -> bool {
        use tc::Hold;
        let v = &c.veh[i];
        if v.phase != traffic_core::state::Phase::Driving
            || !matches!(ov.hold, Hold::NoGrant | Hold::Arrival | Hold::Other)
            || c.lane_want(i).0 == 0
        {
            return false;
        }
        let lane = &c.net.lanes[v.lane as usize];
        let at_stop = lane.node == v.dest_node && {
            let so = traffic_core::junction::stop_off(&c.net, v, v.lane);
            v.s >= so - 3.0 && v.s <= so + 1.0
        };
        !at_stop
    }

    fn lane_waits_end(&mut self, c: &Core, now: f64) {
        let out = c.output();
        let mut open: Vec<(f64, usize)> = Vec::new();
        for (i, k) in self.kwait.iter().enumerate() {
            if k.0 != u32::MAX {
                self.kwait_open.push(now - k.1);
                if k.2 {
                    self.kwait_last.push(now - k.1);
                }
                open.push((now - k.1, i));
            }
        }
        open.sort_by(|a, b| b.0.total_cmp(&a.0));
        for &(w, i) in open.iter().take(8) {
            let v = &c.veh[i];
            let lane = &c.net.lanes[v.lane as usize];
            let (want, why, who) = c.lane_want(i);
            let last = lane.node == v.dest_node;
            let s = format!(
                "trip {} waiting {:.0} s at node {} lane {}/{} s {:.1} of {:.1}{}, hold {:?}, wants {:+}; refused: {} ({})",
                out.vehicles[i].trip.0,
                w,
                lane.node,
                lane.lane_no,
                c.net.node_lanes[lane.node as usize],
                v.s,
                lane.length,
                if last {
                    format!(
                        " (its last segment, stop {:.1})",
                        traffic_core::junction::stop_off(&c.net, v, v.lane)
                    )
                } else {
                    String::new()
                },
                out.vehicles[i].hold,
                want,
                [
                    "no",
                    "inserted this tick",
                    "promises",
                    "room reserved at the start",
                    "the follower",
                    "the leader"
                ]
                .get(why as usize)
                .unwrap_or(&"no such lane"),
                if who == u32::MAX {
                    -1
                } else {
                    out.vehicles[who as usize].trip.0 as i64
                }
            );
            self.kwait_list.push(s);
        }
    }

    /// K1: what a head at a kerb, a lot curve or a seat waits for.
    fn arrival_sub(c: &Core, out: &tc::StepOutput<'_>, i: usize) -> String {
        let v = &c.veh[i];
        let ov = &out.vehicles[i];
        if v.lane == u32::MAX {
            return format!("off the network ({:?})", ov.state);
        }
        let lane = &c.net.lanes[v.lane as usize];
        if ov.state == tc::VehicleState::InLot {
            let ll = &c.net.lot_lanes[lane.lot as usize];
            let curve = if ll.exit { "exit" } else { "entry" };
            return format!("on a lot {curve} curve, hold {:?}", ov.hold);
        }
        if lane.node == v.dest_node && lane.node != u32::MAX {
            let so = traffic_core::junction::stop_off(&c.net, v, v.lane);
            let kerb = lane.lane_no + 1 == c.net.node_lanes[lane.node as usize];
            let mf = c.lists.merge_front[v.lane as usize];
            let held = if mf.is_finite() && v.s <= mf + 0.5 {
                ", held clear of a lot's merge spot"
            } else {
                ""
            };
            let at = if v.s < so - 3.0 {
                "short of its point"
            } else if v.s <= so + 1.0 {
                "at its point"
            } else {
                "past its point"
            };
            let ln = if kerb {
                "in the kerb lane"
            } else {
                "out of the kerb lane"
            };
            return format!("{ln}, {at}{held}, hold {:?}", ov.hold);
        }
        format!("elsewhere, hold {:?}", ov.hold)
    }

    fn has_passed(&self, trip: u32) -> bool {
        self.kerb.get(&trip).is_some_and(|k| k.0 > 0)
    }

    /// The vehicle ahead that holds `i` (and why), or the kind of end `i` is. With
    /// `--walker2` (K5, [`WALKER2`]) the walker's three gaps of K4 are closed: a granted
    /// vehicle follows its exit lane's last vehicle at any distance, a vehicle mid-lane
    /// follows the leader already in the box, and room counts as promised to a vehicle in a
    /// box toward the lane too.
    fn next(
        c: &Core,
        out: &tc::StepOutput<'_>,
        gw: &[(u32, u8)],
        i: usize,
    ) -> (Result<usize, u8>, &'static str) {
        let ov = &out.vehicles[i];
        match ov.state {
            tc::VehicleState::OnRoad | tc::VehicleState::InBox => {}
            tc::VehicleState::InLot => return (Err(R_ARRIVAL), "on a lot curve"),
            _ => return (Err(R_MOVING), "not on the network"),
        }
        let v = &c.veh[i];
        let net = &c.net;
        let lane = &net.lanes[v.lane as usize];
        let items = c.lists.lane(v.lane);
        let pos = c.lists.list_pos[i] as usize;
        let ahead = (pos > 0 && items.get(pos) == Some(&(i as u32)))
            .then(|| items[pos - 1] as usize)
            .filter(|&a| c.veh[a].lane == v.lane);
        let close = 3.0 * c.p.s_queue + c.p.s_min;
        let tail = |l: u32| {
            c.lists
                .lane(l)
                .iter()
                .rev()
                .map(|&x| x as usize)
                .find(|&x| c.veh[x].lane == l)
        };
        let rear = |x: usize| c.veh[x].s - c.veh[x].trip.vehicle.length_m;
        let standing = |x: usize| c.veh[x].v < c.p.standing_speed;
        if ov.hold == tc::Hold::None {
            // A vehicle creeping in a queue: the one close ahead.
            if v.v < 1.0 {
                if let Some(a) = ahead {
                    if rear(a) - v.s < 2.0 * close {
                        return (Ok(a), "creeping behind its leader");
                    }
                }
                if let Some((l, driven)) = c.lists.exit_leader(&c.veh, v.lane) {
                    let lv = &c.veh[l as usize];
                    if lane.length - v.s + driven - lv.trip.vehicle.length_m < 2.0 * close {
                        return (Ok(l as usize), "creeping behind the vehicle ahead");
                    }
                }
            }
            return (Err(R_MOVING), "moving");
        }
        if ov.hold == tc::Hold::Leader {
            return match ahead
                .or_else(|| c.lists.exit_leader(&c.veh, v.lane).map(|(l, _)| l as usize))
            {
                Some(a) => (Ok(a), "behind its leader"),
                None => (Err(R_NOTHING), "a leader not found"),
            };
        }
        if lane.is_box() {
            if let Some(a) = ahead {
                return (Ok(a), "behind its leader in the box");
            }
            let to = net.movements[lane.movement as usize].to_lane;
            return match tail(to) {
                Some(t) => (Ok(t), "in the box, its exit lane's last vehicle"),
                None => (Err(R_NOTHING), "in the box, its exit lane empty"),
            };
        }
        let at_line = lane.length - v.s < c.p.stop_zone_m;
        if !at_line {
            if ov.hold == tc::Hold::Arrival {
                return (Err(R_ARRIVAL), "at its kerb");
            }
            if ahead.is_none() && walker2() {
                if let Some((l, _)) = c.lists.exit_leader(&c.veh, v.lane) {
                    return (
                        Ok(l as usize),
                        "mid-lane, behind the vehicle ahead past the line",
                    );
                }
            }
            return match ahead {
                Some(a) => (Ok(a), "behind its leader (not close)"),
                None => (Err(R_NOTHING), "mid-lane, nothing ahead"),
            };
        }
        // At its line.
        if let Some((l, driven)) = c.lists.exit_leader(&c.veh, v.lane) {
            let lv = &c.veh[l as usize];
            if lane.length - v.s + driven - lv.trip.vehicle.length_m < close {
                return (Ok(l as usize), "the vehicle ahead still over the line");
            }
        }
        if v.ncommit > 0 {
            let mv = &net.movements[v.commits[0] as usize];
            if let Some(t) = tail(mv.lane) {
                return (Ok(t), "granted, its box occupied");
            }
            return match tail(mv.to_lane) {
                Some(t) if rear(t) < close => (Ok(t), "granted, its exit lane full at the start"),
                Some(t) if walker2() => (Ok(t), "granted, its exit lane's last vehicle further on"),
                _ => (Err(R_NOTHING), "granted, nothing ahead"),
            };
        }
        if ov.hold == tc::Hold::Arrival {
            return (Err(R_ARRIVAL), "at its kerb");
        }
        let red = ov.hold == tc::Hold::Red;
        let to = match ov.wants {
            tc::Place::Road {
                segment,
                direction,
                lane,
                ..
            } => net.lane_of(
                traffic_core::net::Net::node_of(segment as usize, direction),
                lane,
            ),
            _ => return (Err(if red { R_RED } else { R_NOTHING }), "wants nothing"),
        };
        let Some(m) = net
            .movements_of_lane(v.lane)
            .iter()
            .copied()
            .find(|&m| net.movements[m as usize].to_lane == to)
        else {
            return (Err(if red { R_RED } else { R_NOTHING }), "no movement");
        };
        let room = |l: u32| {
            traffic_core::junction::exit_room(net, &c.veh, &c.lists, l)
                >= traffic_core::junction::room_needed(net, &c.p, v, l)
        };
        // A conflict of `m` held by a standing vehicle in its box (or with its rear in it).
        let holder = |m: u32| -> Option<usize> {
            for &x in net.conflicts_of(m) {
                if c.lists.occupants[x as usize] == 0 {
                    continue;
                }
                let mx = &net.movements[x as usize];
                if let Some(&h) = c
                    .lists
                    .lane(mx.lane)
                    .iter()
                    .find(|&&h| c.veh[h as usize].lane == mx.lane && standing(h as usize))
                {
                    return Some(h as usize);
                }
                if let Some(t) = tail(mx.to_lane) {
                    if c.veh[t].rear_mov == x && standing(t) {
                        return Some(t);
                    }
                }
            }
            None
        };
        // A granted vehicle not yet in `l` whose promise of room there is outstanding.
        let promised = |l: u32| -> Option<usize> {
            (0..c.veh.len()).find(|&x| {
                let w = &c.veh[x];
                matches!(
                    out.vehicles[x].state,
                    tc::VehicleState::OnRoad | tc::VehicleState::InBox
                ) && w.lane != l
                    && (w.commits[..w.ncommit as usize]
                        .iter()
                        .any(|&m| net.movements[m as usize].to_lane == l)
                        || (walker2() && {
                            let wl = &net.lanes[w.lane as usize];
                            wl.is_box() && net.movements[wl.movement as usize].to_lane == l
                        }))
            })
        };
        let held = |m: u32| {
            net.conflicts_of(m)
                .iter()
                .any(|&x| c.lists.occupants[x as usize] > 0)
        };
        let green = |node: u32| {
            let l0 = net.lane_of(node, 0);
            let j = net.lanes[l0 as usize].junction;
            if j == u32::MAX {
                return true;
            }
            let jc = &net.junctions[j as usize];
            jc.signal == u32::MAX
                || net.node_control[node as usize] != tc::Control::Signal
                || c.sig[jc.signal as usize].lights[net.node_group[node as usize] as usize]
                    == tc::Light::Green
        };
        if !room(to) {
            if let Some(t) = tail(to) {
                return (Ok(t), "no room in the lane it wants");
            }
            return match promised(to) {
                Some(h) => (Ok(h), "no room: promised to a granted vehicle"),
                None => (
                    Err(R_NOTHING),
                    "no room (promised), the lane it wants empty",
                ),
            };
        }
        if !traffic_core::junction::stands_clear(net, &c.p, v, to) {
            let m2 = c.movement_beyond(i, m);
            if m2 != u32::MAX {
                let mv2 = &net.movements[m2 as usize];
                if !room(mv2.to_lane) {
                    if let Some(t) = tail(mv2.to_lane) {
                        return (Ok(t), "short exit lane: no room in the lane beyond");
                    }
                    return match promised(mv2.to_lane) {
                        Some(h) => (
                            Ok(h),
                            "short exit lane: the lane beyond promised to a granted vehicle",
                        ),
                        None => (Err(R_NOTHING), "short exit lane: no room beyond (promised)"),
                    };
                }
                if !green(net.lanes[mv2.from_lane as usize].node) {
                    return (Err(R_RED), "short exit lane: the light beyond");
                }
                if let Some(h) = holder(m2) {
                    return (
                        Ok(h),
                        "short exit lane: a conflict beyond held by a standing vehicle",
                    );
                }
                if held(m2) {
                    return (Err(R_CONFLICT), "short exit lane: a conflict beyond held");
                }
            }
        }
        if red {
            // Refused on its last green too: that refusal is what it waits for.
            if let Some(&(t, k)) = gw.get(i) {
                if t == ov.trip.0 && k != R_RED {
                    return (Err(k), "red now, and refused on its last green");
                }
            }
            return (Err(R_RED), "a red light");
        }
        if let Some(h) = holder(m) {
            return (Ok(h), "a conflict held by a standing vehicle");
        }
        if held(m) {
            return (Err(R_CONFLICT), "a conflict held");
        }
        (Err(R_GAP), "a gap or priority")
    }

    /// The root (slot, kind) of `i`'s chain, memoised for this walk; cycles go to `found`.
    fn root(&mut self, c: &Core, out: &tc::StepOutput<'_>, i: usize) -> (u32, u8) {
        if self.stamp[i] == self.walk && self.memo[i].1 != u8::MAX {
            return self.memo[i];
        }
        let mut path: Vec<usize> = Vec::new();
        let mut x = i;
        let res = loop {
            if self.stamp[x] == self.walk {
                if self.memo[x].1 != u8::MAX {
                    break self.memo[x];
                }
                let from = path.iter().position(|&y| y == x).unwrap_or(0);
                self.found.push(path[from..].to_vec());
                break (x as u32, R_CYCLE);
            }
            self.stamp[x] = self.walk;
            self.memo[x] = (0, u8::MAX);
            path.push(x);
            if path.len() > 5000 {
                break (x as u32, R_LONG);
            }
            match Self::next(c, out, &self.green_why, x).0 {
                Ok(y) => x = y,
                Err(k) => break (x as u32, k),
            }
        };
        for &y in &path {
            self.memo[y] = res;
        }
        res
    }

    fn begin(&mut self, n: usize) {
        if self.stamp.len() < n {
            self.stamp.resize(n, 0);
            self.memo.resize(n, (0, 0));
            self.green_why.resize(n, (u32::MAX, 0));
        }
        self.walk += 1;
        self.found.clear();
    }

    /// Every frame: the cycles among vehicles standing over 60 s; returns the heads the
    /// breaker forces (a head of each cycle seen at every frame for 60 s, refused for room).
    fn frame(&mut self, c: &Core) -> Vec<usize> {
        let out = c.output();
        let now = out.now.as_secs_f64();
        let n = out.vehicles.len();
        self.begin(n);
        self.k20_look(c, &out, now);
        for i in 0..n {
            let v = &out.vehicles[i];
            if matches!(v.state, tc::VehicleState::OnRoad | tc::VehicleState::InBox)
                && c.veh[i].stand_s >= 60.0
            {
                self.root(c, &out, i);
            }
        }
        // The heads refused at their line on green (or with no light): why, for later reds.
        for i in 0..n {
            let v = &out.vehicles[i];
            if v.state == tc::VehicleState::OnRoad
                && v.hold == tc::Hold::NoGrant
                && c.veh[i].stand_s >= 60.0
            {
                if let (Err(k), _) = Self::next(c, &out, &self.green_why, i) {
                    self.green_why[i] = (v.trip.0, k);
                }
            }
        }
        let mut force = Vec::new();
        let found = std::mem::take(&mut self.found);
        let gw = std::mem::take(&mut self.green_why);
        for cyc in &found {
            // Its heads: the vehicles at a line or in a box.
            let heads: Vec<usize> = cyc
                .iter()
                .copied()
                .filter(|&x| {
                    let l = &c.net.lanes[c.veh[x].lane as usize];
                    l.is_box() || l.length - c.veh[x].s < c.p.stop_zone_m
                })
                .collect();
            let mut key: Vec<u32> = heads.iter().map(|&x| out.vehicles[x].trip.0).collect();
            key.sort_unstable();
            let prev = self.last_frame_s;
            let passed = cyc
                .iter()
                .filter(|&&x| self.has_passed(out.vehicles[x].trip.0))
                .count();
            let rec = self.cycles.entry(key).or_insert_with(|| {
                let (kind, desc) = Self::describe(c, &out, &gw, &heads);
                CycleRec {
                    first_s: now,
                    last_s: now,
                    run_from_s: now,
                    fired_s: f64::NEG_INFINITY,
                    vehicles: cyc.len(),
                    passed,
                    kind,
                    desc,
                }
            });
            if rec.last_s < prev - 1e-6 {
                rec.run_from_s = now;
            }
            rec.last_s = now;
            if self.breaker && now - rec.run_from_s >= 60.0 && now - rec.fired_s >= 60.0 {
                if let Some(&h) = heads.iter().find(|&&x| {
                    let w = Self::next(c, &out, &gw, x).1;
                    w.starts_with("no room") || w.starts_with("short exit lane: no room")
                }) {
                    rec.fired_s = now;
                    force.push(h);
                    self.fired += 1;
                }
            }
        }
        self.found = found;
        self.green_why = gw;
        self.last_frame_s = now;
        force
    }

    /// A cycle's kind and its heads, as they stand when it is first seen.
    fn describe(
        c: &Core,
        out: &tc::StepOutput<'_>,
        gw: &[(u32, u8)],
        heads: &[usize],
    ) -> (String, String) {
        let net = &c.net;
        let mut juncs: Vec<u32> = Vec::new();
        let mut ctl: Vec<String> = Vec::new();
        let (mut short, mut uturn) = (false, false);
        let mut desc = String::new();
        for &x in heads {
            let v = &c.veh[x];
            let ov = &out.vehicles[x];
            let lane = &net.lanes[v.lane as usize];
            let (why_next, why) = Self::next(c, out, gw, x);
            let j = lane.junction;
            if !juncs.contains(&j) {
                juncs.push(j);
            }
            let (legs, control) = if lane.is_box() {
                let mv = &net.movements[lane.movement as usize];
                let node = net.lanes[mv.from_lane as usize].node;
                (
                    net.junctions[j as usize].app_len,
                    format!("{:?}", net.node_control[node as usize]),
                )
            } else {
                (
                    net.junctions[j as usize].app_len,
                    format!("{:?}", net.node_control[lane.node as usize]),
                )
            };
            if !ctl.contains(&control) {
                ctl.push(control.clone());
            }
            let mov = if lane.is_box() {
                lane.movement
            } else if v.ncommit > 0 {
                v.commits[0]
            } else {
                match ov.wants {
                    tc::Place::Road {
                        segment,
                        direction,
                        lane: ln,
                        ..
                    } => {
                        let to = net.lane_of(
                            traffic_core::net::Net::node_of(segment as usize, direction),
                            ln,
                        );
                        net.movements_of_lane(v.lane)
                            .iter()
                            .copied()
                            .find(|&m| net.movements[m as usize].to_lane == to)
                            .unwrap_or(u32::MAX)
                    }
                    _ => u32::MAX,
                }
            };
            let mut mdesc = String::from("no movement");
            // K2, CONTRACT 19.6: the lane it wants, who last entered it, from where, and the
            // room left at its start.
            let mut last_in = String::new();
            if mov != u32::MAX {
                let to = net.movements[mov as usize].to_lane;
                let tail = c
                    .veh
                    .iter()
                    .enumerate()
                    .filter(|(_, w)| w.phase == traffic_core::state::Phase::Driving && w.lane == to)
                    .max_by_key(|(_, w)| w.node_tick);
                let tail_rear = c
                    .veh
                    .iter()
                    .filter(|w| w.phase == traffic_core::state::Phase::Driving && w.lane == to)
                    .map(|w| w.s - w.trip.vehicle.length_m)
                    .fold(f32::INFINITY, f32::min);
                if let Some((y, w)) = tail {
                    let from = if w.cross_edge != u32::MAX {
                        net.edge_from[w.cross_edge as usize] as i64
                    } else {
                        -1
                    };
                    let _ = write!(
                        last_in,
                        "; its lane {} (node {}): last in trip {} {:.0} s before, from node {}{}, room left at its start {:.1} m",
                        to,
                        net.lanes[to as usize].node,
                        out.vehicles[y].trip.0,
                        (c.ticks - w.node_tick) as f64 * f64::from(c.tick_s()),
                        from,
                        if from == lane.node as i64 && !lane.is_box() {
                            " (this head's own lane)"
                        } else {
                            ""
                        },
                        tail_rear
                    );
                }
            }
            if mov != u32::MAX {
                let mv = &net.movements[mov as usize];
                let fnode = net.lanes[mv.from_lane as usize].node;
                let tnode = net.lanes[mv.to_lane as usize].node;
                let ut = net.node_segment[fnode as usize] == net.node_segment[tnode as usize];
                let sh = !traffic_core::junction::stands_clear(net, &c.p, v, mv.to_lane);
                uturn |= ut;
                short |= sh;
                mdesc = format!(
                    "{:?} to segment {}{}{} (exit lane {:.1} m)",
                    mv.kind,
                    net.node_segment[tnode as usize],
                    if ut {
                        ", a turn back into its own segment"
                    } else {
                        ""
                    },
                    if sh {
                        ", a short exit lane (chaining)"
                    } else {
                        ""
                    },
                    net.lanes[mv.to_lane as usize].length
                );
            }
            let _ = writeln!(
                desc,
                "trip {} at {:?}, junction {j} ({legs} legs, {control}), hold {:?}, stood {:.0} s, wants {mdesc}: {why}{}{last_in}",
                ov.trip.0,
                ov.place,
                ov.hold,
                v.stand_s,
                match why_next {
                    Ok(y) => format!(" (trip {})", out.vehicles[y].trip.0),
                    Err(_) => String::new(),
                }
            );
        }
        ctl.sort();
        let kind = format!(
            "{} heads at {} junctions ({}); short exit lane with chaining: {}; turn back into its own segment: {}",
            heads.len(),
            juncs.len(),
            ctl.join(", "),
            if short { "yes" } else { "no" },
            if uturn { "yes" } else { "no" }
        );
        (kind, desc)
    }

    /// K4: the vehicle ahead of `i` at any distance (on its lane, the last one out of it, or
    /// from a box its exit lane's last), or none.
    fn ahead_any(c: &Core, i: usize) -> Option<usize> {
        let v = &c.veh[i];
        if v.lane == u32::MAX {
            return None;
        }
        let items = c.lists.lane(v.lane);
        let pos = c.lists.list_pos[i] as usize;
        if pos > 0 && items.get(pos) == Some(&(i as u32)) {
            let a = items[pos - 1] as usize;
            if c.veh[a].lane == v.lane {
                return Some(a);
            }
        }
        if let Some((l, _)) = c.lists.exit_leader(&c.veh, v.lane) {
            return Some(l as usize);
        }
        let ln = &c.net.lanes[v.lane as usize];
        if ln.is_box() {
            let to = c.net.movements[ln.movement as usize].to_lane;
            return c
                .lists
                .lane(to)
                .iter()
                .rev()
                .map(|&x| x as usize)
                .find(|&x| c.veh[x].lane == to);
        }
        None
    }

    /// K4: a chain that ends at a moving vehicle, followed on through the moving vehicles
    /// ahead to the first one standing: (that vehicle, vehicles passed), or none (a free road
    /// ahead within 300 vehicles).
    fn through_moving(c: &Core, r: usize) -> Option<(usize, u32)> {
        let mut x = r;
        for k in 0..300u32 {
            let a = Self::ahead_any(c, x)?;
            if a == r {
                return None;
            }
            if c.veh[a].v < c.p.standing_speed {
                return Some((a, k + 1));
            }
            x = a;
        }
        None
    }

    /// K4: the heads with nothing found ahead, and the junctions where the chains of the
    /// vehicles standing over 60 s (and over 10 minutes) end, top 10 (to the log).
    fn k4_look(
        &mut self,
        c: &Core,
        out: &tc::StepOutput<'_>,
        hour: usize,
        behind: &HashMap<u32, (u32, u8)>,
    ) {
        let net = &c.net;
        let mut nothing: Vec<(u32, u32)> = behind
            .iter()
            .filter(|&(_, &(_, k))| k == R_NOTHING)
            .map(|(&r, &(m, _))| (m, r))
            .collect();
        nothing.sort_unstable_by_key(|&(m, r)| (std::cmp::Reverse(m), r));
        for &(m, r) in &nothing {
            let r = r as usize;
            let v = &c.veh[r];
            let trip = out.vehicles[r].trip.0;
            let why = Self::next(c, out, &self.green_why, r).1;
            let ln = &net.lanes[v.lane as usize];
            eprintln!(
                "K4N h{hour} trip {trip} behind {m} stand {:.0} why {why} | hold {:?} wants {:?} | lane {} node {} junction {} s {:.1}/{:.1} v {:.2} ncommit {} seat {} dest node {} off {:.1} route {}/{} flags {:#x}",
                v.stand_s,
                out.vehicles[r].hold,
                out.vehicles[r].wants,
                v.lane,
                ln.node as i64,
                ln.junction as i64,
                v.s,
                ln.length,
                v.v,
                v.ncommit,
                v.seat as i64,
                v.dest_node as i64,
                v.dest_off,
                v.route_pos,
                v.route_len,
                v.flags
            );
            if !ln.is_box() {
                eprintln!(
                    "K4N   merge front of lane {}: {:.4} (the head at {:.4})",
                    v.lane, c.lists.merge_front[v.lane as usize], v.s
                );
                // Every vehicle on an exit curve whose join lane is this lane.
                for (x, xv) in c.veh.iter().enumerate() {
                    if out.vehicles[x].state != tc::VehicleState::InLot
                        || xv.lane == u32::MAX
                        || net.lanes[xv.lane as usize].lot == u32::MAX
                    {
                        continue;
                    }
                    let ll = &net.lot_lanes[net.lanes[xv.lane as usize].lot as usize];
                    if !ll.exit
                        || net.lane_of(ll.join_node, net.node_lanes[ll.join_node as usize] - 1)
                            != v.lane
                    {
                        continue;
                    }
                    eprintln!(
                        "K4N   joiner trip {} (building {}) on lot lane {} s {:.2}/{:.2} v {:.2} hold {:?} stand {:.0} len {:.2} join at {:.2}",
                        xv.trip.trip.0,
                        ll.building,
                        xv.lane,
                        xv.s,
                        net.lanes[xv.lane as usize].length,
                        xv.v,
                        out.vehicles[x].hold,
                        xv.stand_s,
                        xv.trip.vehicle.length_m,
                        ll.join_off
                    );
                }
                for (e, ll) in net.lot_lanes.iter().enumerate() {
                    if !ll.exit || ll.join_node != ln.node {
                        continue;
                    }
                    let heads: Vec<String> = c
                        .lists
                        .lane(ll.lane)
                        .iter()
                        .take(2)
                        .map(|&x| {
                            let x = x as usize;
                            format!(
                                "trip {} s {:.1} v {:.2} hold {:?} stand {:.0}",
                                c.veh[x].trip.trip.0,
                                c.veh[x].s,
                                c.veh[x].v,
                                out.vehicles[x].hold,
                                c.veh[x].stand_s
                            )
                        })
                        .collect();
                    eprintln!(
                        "K4N   lot exit {e} (building {}) joins node {} at {:.1}: {}",
                        ll.building,
                        ll.join_node,
                        ll.join_off,
                        heads.join("; ")
                    );
                }
            }
            if self.k4_seen.insert(trip) {
                for l in c.debug_trip(trip).lines() {
                    eprintln!("K4N   {l}");
                }
            }
        }
        // K4M: the merge locks: a lane whose merge spot (kept clear for a vehicle joining
        // from a lot) has a standing vehicle just past it (by at most 0.011 m), which makes
        // the join's spacing test refuse the joiner; with the vehicles standing over 60 s
        // behind it on the lane.
        let mut locks = 0u32;
        let mut locked = 0u32;
        for (lane, &mf) in c.lists.merge_front.iter().enumerate() {
            if !mf.is_finite() {
                continue;
            }
            let items = c.lists.lane(lane as u32);
            let Some(pos) = items.iter().position(|&x| {
                let xv = &c.veh[x as usize];
                xv.lane == lane as u32 && xv.s <= mf + 0.011
            }) else {
                continue;
            };
            let h = items[pos] as usize;
            let hv = &c.veh[h];
            if hv.s <= mf || hv.v >= c.p.standing_speed {
                continue;
            }
            let n = items[pos..]
                .iter()
                .filter(|&&x| {
                    c.veh[x as usize].lane == lane as u32 && c.veh[x as usize].stand_s >= 60.0
                })
                .count() as u32;
            locks += 1;
            locked += n;
            eprintln!(
                "K4M h{hour} lane {lane}: head trip {} at {:.4} past the merge spot {:.4} by {:.4} m, standing {:.0} s, {n} standing > 60 s on the lane from it, behind its chain {}",
                hv.trip.trip.0,
                hv.s,
                mf,
                hv.s - mf,
                hv.stand_s,
                behind.get(&(h as u32)).map_or(0, |b| b.0)
            );
        }
        eprintln!("K4M h{hour} merge locks {locks}, vehicles standing on their lanes {locked}");
        // The five origin buildings with the most trips waiting: their kerb lane as the core
        // sees it.
        let mut wb: HashMap<u32, u32> = HashMap::new();
        for (i, v) in out.vehicles.iter().enumerate() {
            if v.state == tc::VehicleState::WaitingAtOrigin {
                *wb.entry(c.veh[i].trip.origin.0).or_insert(0) += 1;
            }
        }
        let mut wv: Vec<(u32, u32)> = wb.into_iter().map(|(b, k)| (k, b)).collect();
        wv.sort_unstable_by_key(|&(k, b)| (std::cmp::Reverse(k), b));
        for &(k, b) in wv.iter().take(5) {
            eprintln!("K4B h{hour} building {b}: {k} waiting");
            for l in c.debug_building(b).lines().take(14) {
                eprintln!("K4B   {l}");
            }
        }
        // The junctions the chains end at: (vehicles > 10 min, > 60 s, the head with most).
        let mut by_j: HashMap<u32, (u32, u32, HashMap<u32, u32>)> = HashMap::new();
        for i in 0..out.vehicles.len() {
            let v = &out.vehicles[i];
            if !matches!(v.state, tc::VehicleState::OnRoad | tc::VehicleState::InBox)
                || c.veh[i].stand_s < 60.0
            {
                continue;
            }
            let (r, _) = self.root(c, out, i);
            let lane = c.veh[r as usize].lane;
            let j = if lane == u32::MAX {
                u32::MAX
            } else {
                net.lanes[lane as usize].junction
            };
            let e = by_j.entry(j).or_insert((0, 0, HashMap::new()));
            e.1 += 1;
            if c.veh[i].stand_s >= 600.0 {
                e.0 += 1;
            }
            *e.2.entry(r).or_insert(0) += 1;
        }
        // K4E: the same with a chain that ends at a moving vehicle followed on through the
        // moving vehicles ahead to the first standing one, and that one's chain (index 9: a
        // free road ahead).
        let mut ext = [0u32; 10];
        let mut by_e: HashMap<u32, (u32, u32, HashMap<u32, u32>)> = HashMap::new();
        for i in 0..out.vehicles.len() {
            let v = &out.vehicles[i];
            if !matches!(v.state, tc::VehicleState::OnRoad | tc::VehicleState::InBox)
                || c.veh[i].stand_s < 60.0
            {
                continue;
            }
            let (mut r, mut k) = self.root(c, out, i);
            // Through moving queues and the standing ones between them, at most 50 times.
            let mut hops = 0;
            while k == R_MOVING && hops < 50 {
                hops += 1;
                match Self::through_moving(c, r as usize) {
                    Some((y, _)) => {
                        let (ry, ky) = self.root(c, out, y);
                        if ry == r {
                            break;
                        }
                        r = ry;
                        k = ky;
                    }
                    None => k = 9,
                }
            }
            if c.veh[i].stand_s >= 600.0 {
                ext[k as usize] += 1;
            }
            let lane = c.veh[r as usize].lane;
            let j = if lane == u32::MAX {
                u32::MAX
            } else {
                net.lanes[lane as usize].junction
            };
            let e = by_e.entry(j).or_insert((0, 0, HashMap::new()));
            e.1 += 1;
            if c.veh[i].stand_s >= 600.0 {
                e.0 += 1;
            }
            *e.2.entry(r).or_insert(0) += 1;
        }
        eprintln!(
            "K4X h{hour} standing > 10 min by the chain's end through moving vehicles: {} / a free road ahead {}",
            ROOTS
                .iter()
                .zip(ext.iter())
                .map(|(n, k)| format!("{n} {k}"))
                .collect::<Vec<_>>()
                .join(", "),
            ext[9]
        );
        let mut es: Vec<(u32, u32, u32)> = by_e.iter().map(|(&j, e)| (e.0, e.1, j)).collect();
        es.sort_unstable_by_key(|&(a, b, j)| (std::cmp::Reverse(a), std::cmp::Reverse(b), j));
        for &(n10, n1, j) in es.iter().take(k4_top()) {
            let heads = &by_e[&j].2;
            let mut hv: Vec<(u32, u32)> = heads.iter().map(|(&r, &k)| (k, r)).collect();
            hv.sort_unstable_by_key(|&(k, r)| (std::cmp::Reverse(k), r));
            let mut hd = Vec::new();
            for &(k, r) in hv.iter().take(3) {
                let r = r as usize;
                let (res, why) = Self::next(c, out, &self.green_why, r);
                let kind = match res {
                    Err(kk) => ROOTS[kk as usize],
                    Ok(_) => "a cycle",
                };
                hd.push(format!(
                    "{k} behind trip {} at {:?} hold {:?} wants {:?} stand {:.0}: {kind}: {why}",
                    out.vehicles[r].trip.0,
                    out.vehicles[r].place,
                    out.vehicles[r].hold,
                    out.vehicles[r].wants,
                    c.veh[r].stand_s
                ));
            }
            let ctrl = if j == u32::MAX {
                "none".to_string()
            } else {
                let jc = &net.junctions[j as usize];
                let nodes = &net.app_nodes[jc.app_off as usize..(jc.app_off + jc.app_len) as usize];
                format!(
                    "id {} signal {} legs in {}: {}",
                    net.junction_ids[j as usize],
                    jc.signal != u32::MAX,
                    jc.app_len,
                    nodes
                        .iter()
                        .map(|&nd| format!(
                            "seg {} {:?} {} lanes",
                            net.node_segment[nd as usize],
                            net.node_control[nd as usize],
                            net.node_lanes[nd as usize]
                        ))
                        .collect::<Vec<_>>()
                        .join("; ")
                )
            };
            eprintln!(
                "K4E h{hour} junction {j} standing > 10 min {n10}, > 60 s {n1}, heads {} | {ctrl} | {}",
                heads.len(),
                hd.join(" || ")
            );
        }
        let mut js: Vec<(u32, u32, u32)> = by_j.iter().map(|(&j, e)| (e.0, e.1, j)).collect();
        js.sort_unstable_by_key(|&(a, b, j)| (std::cmp::Reverse(a), std::cmp::Reverse(b), j));
        for &(n10, n1, j) in js.iter().take(k4_top()) {
            let (ctrl, apps) = if j == u32::MAX {
                ("none".to_string(), String::new())
            } else {
                let jc = &net.junctions[j as usize];
                let nodes = &net.app_nodes[jc.app_off as usize..(jc.app_off + jc.app_len) as usize];
                let apps: Vec<String> = nodes
                    .iter()
                    .map(|&nd| {
                        format!(
                            "seg {} {:?} {} lanes",
                            net.node_segment[nd as usize],
                            net.node_control[nd as usize],
                            net.node_lanes[nd as usize]
                        )
                    })
                    .collect();
                (
                    format!(
                        "id {} signal {} legs in {}",
                        net.junction_ids[j as usize],
                        jc.signal != u32::MAX,
                        jc.app_len
                    ),
                    apps.join("; "),
                )
            };
            let heads = &by_j[&j].2;
            let mut hv: Vec<(u32, u32)> = heads.iter().map(|(&r, &k)| (k, r)).collect();
            hv.sort_unstable_by_key(|&(k, r)| (std::cmp::Reverse(k), r));
            let hd: Vec<String> = hv
                .iter()
                .take(3)
                .map(|&(k, r)| {
                    let r = r as usize;
                    let (res, why) = Self::next(c, out, &self.green_why, r);
                    let kind = match res {
                        Err(kk) => ROOTS[kk as usize],
                        Ok(_) => "a cycle",
                    };
                    format!(
                        "{k} behind trip {} at {:?} hold {:?} wants {:?} stand {:.0}: {kind}: {why}",
                        out.vehicles[r].trip.0,
                        out.vehicles[r].place,
                        out.vehicles[r].hold,
                        out.vehicles[r].wants,
                        c.veh[r].stand_s
                    )
                })
                .collect();
            eprintln!(
                "K4J h{hour} junction {j} standing > 10 min {n10}, > 60 s {n1}, heads {} | {ctrl} | {apps} | {}",
                heads.len(),
                hd.join(" || ")
            );
        }
    }

    fn look(&mut self, c: &Core, hour: usize) {
        let out = c.output();
        let n = out.vehicles.len();
        self.begin(n);
        let mut row = ChainRow {
            hour,
            ..ChainRow::default()
        };
        let mut behind: HashMap<u32, (u32, u8)> = HashMap::new();
        for i in 0..n {
            let v = &out.vehicles[i];
            if !matches!(v.state, tc::VehicleState::OnRoad | tc::VehicleState::InBox)
                || c.veh[i].stand_s < 600.0
            {
                continue;
            }
            row.standing += 1;
            if self.has_passed(v.trip.0) {
                row.passed += 1;
            }
            let (r, k) = self.root(c, &out, i);
            row.by[k as usize] += 1;
            let e = behind.entry(r).or_insert((0, k));
            e.0 += 1;
        }
        for &(_, k) in behind.values() {
            row.roots[k as usize] += 1;
        }
        if self.k4 {
            self.k4_look(c, &out, hour, &behind);
            if self.k4_stop.is_some_and(|h| hour >= h) {
                eprintln!("K4 stop at hour {hour}");
                std::process::exit(0);
            }
        }
        // K1: the heads at a kerb, a lot curve or a seat, by what they wait for.
        let mut sub: HashMap<String, (u32, u32)> = HashMap::new();
        for (&r, &(m, k)) in &behind {
            if k == R_ARRIVAL {
                let e = sub
                    .entry(Self::arrival_sub(c, &out, r as usize))
                    .or_default();
                e.0 += m;
                e.1 += 1;
            }
        }
        let mut sv: Vec<(String, u32, u32)> =
            sub.into_iter().map(|(a, (m, n))| (a, m, n)).collect();
        sv.sort_by(|a, b| b.1.cmp(&a.1).then(a.0.cmp(&b.0)));
        self.arr_sub = sv;
        // The trips waiting at their origin.
        let mut origin: HashMap<tc::Hold, u32> = HashMap::new();
        let mut full: HashMap<u32, u32> = HashMap::new();
        for i in 0..n {
            let v = &out.vehicles[i];
            if v.state != tc::VehicleState::WaitingAtOrigin {
                continue;
            }
            *origin.entry(v.hold).or_insert(0) += 1;
            if v.hold == tc::Hold::ExitFull {
                *full.entry(c.veh[i].origin).or_insert(0) += 1;
            }
        }
        let net = &c.net;
        let mut fulls: Vec<(u32, u32)> = full.into_iter().collect();
        fulls.sort_unstable();
        for (b, cnt) in fulls {
            let mut kind = R_MOVING;
            for ll in net
                .lot_lanes
                .iter()
                .filter(|ll| ll.exit && ll.building == b)
            {
                let Some(&h) = c.lists.lane(ll.lane).first() else {
                    continue;
                };
                let h = h as usize;
                if out.vehicles[h].hold != tc::Hold::Merge {
                    continue;
                }
                let road = net.lane_of(ll.join_node, net.node_lanes[ll.join_node as usize] - 1);
                let at = c
                    .lists
                    .lane(road)
                    .iter()
                    .rev()
                    .map(|&x| x as usize)
                    .filter(|&x| c.veh[x].lane == road)
                    .find(|&x| c.veh[x].s >= ll.join_off - 15.0);
                kind = match at {
                    Some(x) if c.veh[x].s - c.veh[x].trip.vehicle.length_m < ll.join_off + 15.0 => {
                        if out.vehicles[x].hold == tc::Hold::None {
                            R_MOVING
                        } else {
                            self.root(c, &out, x).1
                        }
                    }
                    _ => R_JOIN,
                };
                break;
            }
            row.exit_full_by[kind as usize] += cnt;
        }
        let mut o: Vec<(tc::Hold, u32)> = origin.into_iter().collect();
        o.sort_by_key(|&(h, k)| (std::cmp::Reverse(k), h as u8));
        row.origin = o;
        let hour_label = format!("{}", row.hour);
        self.rows.push(row);
        let mut top: Vec<(u32, u32, u8)> = behind.iter().map(|(&r, &(m, k))| (m, r, k)).collect();
        top.sort_unstable_by_key(|&(m, r, _)| (std::cmp::Reverse(m), r));
        self.top = top
            .iter()
            .take(self.top_n)
            .map(|&(m, r, k)| {
                let r = r as usize;
                let trip = out.vehicles[r].trip.0;
                let why = Self::next(c, &out, &self.green_why, r).1;
                let head = format!(
                    "trip {trip} at {:?}, hold {:?}, wants {:?}, standing {:.0} s: {why}",
                    out.vehicles[r].place,
                    out.vehicles[r].hold,
                    out.vehicles[r].wants,
                    c.veh[r].stand_s,
                );
                (m, trip, k as usize, head)
            })
            .collect();
        self.hour_tops.push((
            hour_label,
            self.top
                .iter()
                .take(3)
                .map(|(m, _, k, d)| (*m, *k, d.clone()))
                .collect(),
        ));
    }
}

impl Anatomy {
    fn look(&mut self, c: &Core) {
        let out = c.output();
        let now = out.now.as_secs_f64();
        if now <= self.start {
            self.last_delivered = out.stats.delivered;
            return;
        }
        let h = ((now - self.start - 1e-6) / 3600.0) as usize;
        if self.hours.len() <= h {
            self.hours.resize(h + 1, HourRow::default());
        }
        if self.cut.on {
            self.cut.look(c, now, h);
        }
        if self.chains.on && h >= 1 && h > self.chains.next_h {
            self.chains.next_h = h;
            self.chains.look(c, h - 1);
        }
        let key = |p: &tc::Place| match *p {
            tc::Place::Road {
                segment,
                direction,
                lane,
                ..
            } => Some((segment, direction as u8, lane)),
            _ => None,
        };
        self.head_of.clear();
        let mut standing10 = 0u32;
        let mut on_net = 0u32;
        for (i, v) in out.vehicles.iter().enumerate() {
            if !matches!(v.state, tc::VehicleState::OnRoad | tc::VehicleState::InBox) {
                continue;
            }
            on_net += 1;
            if c.veh[i].stand_s >= 600.0 {
                standing10 += 1;
            }
            if let (Some(k), tc::Place::Road { offset_m, .. }) = (key(&v.place), v.place) {
                let e = self.head_of.entry(k).or_insert((f32::NEG_INFINITY, i));
                if offset_m > e.0 {
                    *e = (offset_m, i);
                }
            }
        }
        // Heads standing over 10 minutes; the first ten of the day kept with the core's view.
        let mut stood: Vec<((u32, u8, u8), usize)> = self
            .head_of
            .iter()
            .filter(|(_, &(_, i))| c.veh[i].stand_s >= 600.0)
            .map(|(&k, &(_, i))| (k, i))
            .collect();
        stood.sort_unstable();
        for &(k, i) in &stood {
            let v = &out.vehicles[i];
            if c.veh[i].stand_s >= 3600.0 {
                let j = c.veh[i].frontier;
                let jid = c.net.junction_ids.get(j as usize).map_or(-1, |&x| x as i64);
                let e = self
                    .frozen_hour
                    .entry(k)
                    .or_insert_with(|| (jid, std::collections::HashSet::new(), 0.0));
                e.1.insert(v.trip.0);
                e.2 = e.2.max(c.veh[i].stand_s);
            }
            if self.heads.len() < 10 && self.seen.insert(v.trip.0) {
                let full = c.debug_trip(v.trip.0);
                let debug: Vec<&str> = full
                    .lines()
                    .filter(|l| {
                        let t = l.trim_start();
                        t.starts_with("node")
                            || t.starts_with("movement")
                            || t.starts_with("holds it")
                            || t.starts_with("exit lane tail")
                            || t.starts_with("route nodes")
                            || t.starts_with("next:")
                    })
                    .take(14)
                    .collect();
                self.heads.push(HeadRec {
                    at: now,
                    trip: v.trip.0,
                    place: v.place,
                    hold: v.hold,
                    wants: v.wants,
                    debug: debug.join("\n"),
                });
            }
        }
        let r = &mut self.hours[h];
        r.frames += 1;
        r.on_net_sum += on_net as u64;
        r.on_net_max = r.on_net_max.max(on_net);
        r.standing10 = standing10;
        r.heads10 = stood.len() as u32;
        r.box_stands_max = r.box_stands_max.max(out.stats.box_stands);
        r.delivered += out.stats.delivered - self.last_delivered;
        self.last_delivered = out.stats.delivered;
        // Wait-for cycles: a standing head waits for the lane it wants; an edge when that
        // lane's head stands too.
        let ix: HashMap<(u32, u8, u8), usize> = stood
            .iter()
            .enumerate()
            .map(|(n, &(k, _))| (k, n))
            .collect();
        let adj: Vec<Option<usize>> = stood
            .iter()
            .map(|&(_, i)| key(&out.vehicles[i].wants).and_then(|k| ix.get(&k).copied()))
            .collect();
        // Each node has at most one out-edge: follow it; a cycle is found once per node set.
        let n = stood.len();
        let mut state = vec![0u8; n];
        let (mut cycles, mut in_cycles) = (0u32, 0u32);
        let mut ring_lanes: Vec<String> = Vec::new();
        for s in 0..n {
            if state[s] != 0 {
                continue;
            }
            let mut path: Vec<usize> = Vec::new();
            let mut x = s;
            loop {
                if state[x] == 1 {
                    // On the current path: a cycle from x.
                    let from = path.iter().position(|&y| y == x).unwrap();
                    cycles += 1;
                    in_cycles += (path.len() - from) as u32;
                    // K18: the ring's lanes (segment:direction:lane) and the junction each
                    // head stands at, so that a ring is counted once and placed.
                    let lanes: Vec<String> = path[from..]
                        .iter()
                        .map(|&y| {
                            let ((sg, d, l), vi) = stood[y];
                            let j = c.veh[vi].frontier;
                            let jid = c.net.junction_ids.get(j as usize).map_or(-1, |&x| x as i64);
                            format!("{sg}:{d}:{l}@{jid}")
                        })
                        .collect();
                    ring_lanes.push(lanes.join(" "));
                    break;
                }
                if state[x] == 2 {
                    break;
                }
                state[x] = 1;
                path.push(x);
                match adj[x] {
                    Some(y) => x = y,
                    None => break,
                }
            }
            for y in path {
                state[y] = 2;
            }
        }
        r.cycles = cycles;
        r.in_cycles = in_cycles;
        if self.rings.len() <= h {
            self.rings.resize(h + 1, Vec::new());
        }
        self.rings[h] = ring_lanes;
        // What each standing head waits for: its light, room in the lane it wants, a
        // conflicting movement held, or none of these (priority, a gap).
        let net = &c.net;
        let mut waits = [0u32; 6];
        let mut at_yield = 0u32;
        let mut waits_yield = [0u32; 6];
        for &((seg, dir, lane_no), i) in &stood {
            let v = &out.vehicles[i];
            let yields = {
                let d = if dir == 0 {
                    tc::Direction::AToB
                } else {
                    tc::Direction::BToA
                };
                let from = net.lane_of(traffic_core::net::Net::node_of(seg as usize, d), lane_no);
                // The movement it wants, if known: does it yield without a light or a stop
                // (`junction::at_yield`: a yield line, or a left from a priority road)?
                let mov = key(&v.wants).and_then(|(s2, d2, l2)| {
                    let dir2 = if d2 == 0 {
                        tc::Direction::AToB
                    } else {
                        tc::Direction::BToA
                    };
                    let to = net.lane_of(traffic_core::net::Net::node_of(s2 as usize, dir2), l2);
                    net.movements_of_lane(from)
                        .iter()
                        .copied()
                        .find(|&m| net.movements[m as usize].to_lane == to)
                });
                let yields = match mov {
                    Some(m) => traffic_core::junction::at_yield(net, m),
                    None => {
                        net.node_control[net.lanes[from as usize].node as usize]
                            == tc::Control::Yield
                    }
                };
                if yields {
                    at_yield += 1;
                }
                yields
            };
            let k = match v.hold {
                tc::Hold::Red => 0,
                tc::Hold::Arrival => 4,
                tc::Hold::NoGrant | tc::Hold::Other => {
                    let to = key(&v.wants).map(|(s2, d2, l2)| {
                        let dir2 = if d2 == 0 {
                            tc::Direction::AToB
                        } else {
                            tc::Direction::BToA
                        };
                        net.lane_of(traffic_core::net::Net::node_of(s2 as usize, dir2), l2)
                    });
                    let dir1 = if dir == 0 {
                        tc::Direction::AToB
                    } else {
                        tc::Direction::BToA
                    };
                    let from =
                        net.lane_of(traffic_core::net::Net::node_of(seg as usize, dir1), lane_no);
                    let mov = to.and_then(|to| {
                        net.movements_of_lane(from)
                            .iter()
                            .copied()
                            .find(|&m| net.movements[m as usize].to_lane == to)
                    });
                    match mov {
                        None => 5,
                        Some(m) => {
                            let to = net.movements[m as usize].to_lane;
                            let w = &c.veh[i];
                            if traffic_core::junction::exit_room(net, &c.veh, &c.lists, to)
                                < traffic_core::junction::room_needed(net, &c.p, w, to)
                            {
                                1
                            } else if net
                                .conflicts_of(m)
                                .iter()
                                .any(|&x| c.lists.occupants[x as usize] > 0)
                            {
                                2
                            } else {
                                3
                            }
                        }
                    }
                }
                _ => 5,
            };
            waits[k] += 1;
            if yields {
                waits_yield[k] += 1;
            }
        }
        r.waits = waits;
        r.heads10_yield = at_yield;
        r.waits_yield = waits_yield;
    }
}

impl tc::TrafficStep for Spy<'_> {
    fn rebuild(&mut self, network: &tc::Network) {
        self.core.rebuild(network);
        // CONTRACT 26.4: a planner that does not apply the per-destination sets is not run
        // with them.
        assert!(
            !self.core.sets_unapplied(),
            "CONTRACT 26.4: the planner does not apply the per-destination road types"
        );
        if self.a.chains.k4 {
            self.core.enable_launch_by_building();
        }
    }
    fn add_trip(
        &mut self,
        at: tc::SimTime,
        trip: &tc::TripSpec,
    ) -> Result<tc::VehicleSlot, tc::StepError> {
        self.core.add_trip(at, trip)
    }
    fn remove_trip(&mut self, at: tc::SimTime, slot: tc::VehicleSlot) -> Result<(), tc::StepError> {
        self.core.remove_trip(at, slot)
    }
    fn set_free_seats(&mut self, at: tc::SimTime, g: u32, free: u32) -> Result<(), tc::StepError> {
        self.core.set_free_seats(at, g, free)
    }
    fn signal_request(&mut self, j: u32, g: u8, f: tc::RequestFlags) -> Result<(), tc::StepError> {
        self.core.signal_request(j, g, f)
    }
    fn signal_end_now(&mut self, j: u32, g: u8) -> Result<(), tc::StepError> {
        self.core.signal_end_now(j, g)
    }
    fn set_box_hold(&mut self, j: u32, hold: bool) -> Result<(), tc::StepError> {
        self.core.set_box_hold(j, hold)
    }
    fn step(&mut self, delta: tc::SimDuration, host: &mut dyn tc::Host) {
        let t = Instant::now();
        let jobs0 = self.core.route_stats().jobs;
        self.core.step(delta, host);
        if self.step_ns.len() < self.step_ns.capacity() {
            self.step_ns.push(t.elapsed().as_nanos() as u64);
            if self.phases.len() < self.phases.capacity() {
                self.phases.push(self.core.times);
                self.frame_jobs
                    .push((self.core.route_stats().jobs - jobs0) as u32);
            }
        }
        self.after();
    }
    fn step_observed(
        &mut self,
        delta: tc::SimDuration,
        host: &mut dyn tc::Host,
        observer: &mut dyn tc::TickObserver,
    ) {
        self.core.step_observed(delta, host, observer);
        self.after();
    }
    fn config(&self) -> tc::StepConfig {
        self.core.config()
    }
    fn output(&self) -> tc::StepOutput<'_> {
        self.core.output()
    }
    fn export_records(&self, out: &mut Vec<tc::VehicleRecord>) {
        self.core.export_records(out)
    }
    fn import_records(&mut self, records: &[tc::VehicleRecord]) -> Result<(), tc::StepError> {
        self.core.import_records(records)
    }
}

/// 200 of the drives seen on a road and gone within a minute (framed), evenly by trip id:
/// where the trip joined the road, the seat group, the distance along the road between the
/// two, and whether the arrival went through a lot (CSV).
fn short_sample(path: &str, day: &Day, net: &tc::Network, core: &Core, t: &Trips) {
    let minute = |x: f64| (x / 60.0).floor() * 60.0;
    let by_trip: HashMap<u32, &traffic_core::DeliveryRecord> =
        core.delivery_trace().iter().map(|d| (d.trip, d)).collect();
    let short: Vec<usize> = (0..t.first_road.len())
        .filter(|&i| match (t.seen_frame[i], t.gone_frame[i]) {
            (Some(a), Some(b)) => {
                minute(b) - minute(a) <= 60.0 && by_trip.contains_key(&(i as u32))
            }
            _ => false,
        })
        .collect();
    let step = (short.len() / 200).max(1);
    let seg_dir = |node: u32| -> String {
        if node == u32::MAX {
            return "lot".into();
        }
        let s = &net.segments[(node / 2) as usize];
        format!(
            "{} {}",
            s.id.0,
            if node.is_multiple_of(2) {
                "a_to_b"
            } else {
                "b_to_a"
            }
        )
    };
    let mut csv = String::from(
        "day,trip,origin_building,first_on_origin_segment,minutes_framed,seconds_exact,joined_road_at,join_offset_m,seat_group,seat_group_building,seat_at,seat_offset_m,same_node,metres_along,arrival_through_lot
",
    );
    for &i in short.iter().step_by(step).take(200) {
        let d = by_trip[&(i as u32)];
        let g = &net.seat_groups[d.seat as usize];
        let same = d.launch_node == d.dest_node;
        let _ = writeln!(
            csv,
            "{},{},{},{},{:.0},{:.0},{},{:.1},{},{},{},{:.1},{},{},{}",
            day.name,
            i,
            net.buildings[d.origin as usize].id.0,
            day.same_segment[i],
            (minute(t.gone_frame[i].unwrap()) - minute(t.seen_frame[i].unwrap())) / 60.0,
            t.end[i].map_or(f64::NAN, |e| e.0) - t.first_road[i].unwrap_or(f64::NAN),
            seg_dir(d.launch_node),
            d.launch_off,
            g.id.0,
            g.building.0,
            seg_dir(d.dest_node),
            d.dest_off,
            same,
            if same {
                format!("{:.1}", d.dest_off - d.launch_off)
            } else {
                String::new()
            },
            d.node == u32::MAX
        );
    }
    let path = format!("{path}_{}.csv", day.name);
    std::fs::write(&path, csv).expect("write the sample");
    eprintln!(
        "wrote {path} ({} short drives, {} sampled)",
        short.len(),
        short.len().min(200)
    );
}

/// J5b's chains as markdown.
/// K20's measures (see `Chains::k20_look`).
fn k20_md(md: &mut String, ch: &Chains) {
    let long_s: f64 = ch.k20_long.values().map(|&s| f64::from(s)).sum();
    let looks: u32 = ch.k20_heads.values().map(|h| h.0).sum();
    let _ = writeln!(
        md,
        "## K20: heads waiting for room promised to a vehicle behind them

- trips standing 30 minutes or more at a time (on a road or in a box): {} ({:.0} vehicle-minutes in their longest stands)
- heads of a road lane standing 60 s or more whose wait is room promised to a granted vehicle behind them on their own lane: {} trips, {} head-minutes (one look a minute)
",
        ch.k20_long.len(),
        long_s / 60.0,
        ch.k20_heads.len(),
        looks
    );
    let mut v: Vec<(&u32, &K20Head)> = ch.k20_heads.iter().collect();
    v.sort_unstable_by(|a, b| b.1 .0.cmp(&a.1 .0).then(a.0.cmp(b.0)));
    for (trip, &(k, st, j, seg, dir, ln, holder)) in v.iter().take(10) {
        let _ = writeln!(
            md,
            "- trip {trip}: {k} minutes, longest stand {st:.0} s, junction {j}, segment {seg} {}, lane {ln}, the holder behind it trip {holder}",
            if dir == 0 { "ab" } else { "ba" }
        );
    }
    let _ = writeln!(md);
}

fn chains_md(md: &mut String, ch: &Chains) {
    if ch.rows.is_empty() {
        return;
    }
    k20_md(md, ch);
    let _ = writeln!(
        md,
        "\n### The chains (J5b, J6)\n\nAt the end of each hour: the vehicles on a road or in a box standing over 10 minutes, by where their chain ends (in brackets the distinct ends). Then the trips waiting at their origin by why, and the `ExitFull` ones by where the chain of the road vehicle at their lot's join ends.\n"
    );
    let _ = writeln!(
        md,
        "| hour | standing > 10 min | of them passed their kerb before | {} |\n|---|---|---|{}",
        ROOTS.join(" | "),
        "---|".repeat(ROOTS.len())
    );
    for r in &ch.rows {
        let cells: Vec<String> = (0..ROOTS.len())
            .map(|k| format!("{} ({})", r.by[k], r.roots[k]))
            .collect();
        let _ = writeln!(
            md,
            "| {} | {} | {} | {} |",
            r.hour,
            r.standing,
            r.passed,
            cells.join(" | ")
        );
    }
    let _ = writeln!(
        md,
        "\n| hour | waiting at origin, by why | `ExitFull` by the chain's end at the lot's join: {} |\n|---|---|---|",
        ROOTS.join(" / ")
    );
    for r in &ch.rows {
        let o: Vec<String> = r.origin.iter().map(|(h, k)| format!("{h:?} {k}")).collect();
        let e: Vec<String> = r.exit_full_by.iter().map(|k| k.to_string()).collect();
        let _ = writeln!(md, "| {} | {} | {} |", r.hour, o.join(", "), e.join(" / "));
    }
    let _ = writeln!(
        md,
        "\nThe {} ends with the most vehicles standing over 10 minutes behind them, at the last look:\n",
        ch.top.len()
    );
    for (n, (m, _, k, d)) in ch.top.iter().enumerate() {
        let _ = writeln!(md, "{}. {m} vehicles; {}: {d}", n + 1, ROOTS[*k]);
    }
    let _ = writeln!(
        md,
        "
K10: at each hourly look, the 3 ends with the most vehicles standing over 10 minutes behind them:
"
    );
    for (h, tops) in &ch.hour_tops {
        for (m, k, d) in tops {
            let _ = writeln!(md, "- hour {h}: {m} vehicles; {}: {d}", ROOTS[*k]);
        }
    }
    // The cycles, every frame (vehicles standing over 60 s).
    let mut cyc: Vec<(&Vec<u32>, &CycleRec)> = ch.cycles.iter().collect();
    cyc.sort_by(|a, b| a.1.first_s.total_cmp(&b.1.first_s).then(a.0.cmp(b.0)));
    let end = ch.last_frame_s;
    let long: Vec<&(&Vec<u32>, &CycleRec)> = cyc
        .iter()
        .filter(|(_, r)| r.last_s - r.first_s >= 600.0)
        .collect();
    let alive: Vec<&(&Vec<u32>, &CycleRec)> =
        cyc.iter().filter(|(_, r)| r.last_s >= end - 1e-6).collect();
    let _ = writeln!(
        md,
        "\n### The cycles (every frame, vehicles standing over 60 s)\n\nCycles seen: {}; lasting 10 minutes or more: {}; alive at the end: {}. Breaker fired: {} times. Kerbs passed (the trip plans again from there): {} by {} trips; refused at the kerb: {}.\n",
        cyc.len(),
        long.len(),
        alive.len(),
        ch.fired,
        ch.kerb_total.0,
        ch.kerb.values().filter(|k| k.0 > 0).count(),
        ch.kerb_total.1
    );
    let _ = writeln!(
        md,
        "Kerbs passed, by where the vehicle was (not in the kerb lane / in it, the kerb point < 2 m, 2-10 m, 10-30 m, >= 30 m into the lane): first passes of a trip {:?} ({} of them bound for a lot), all passes {:?}.\n",
        ch.pass_where[0], ch.pass_lot, ch.pass_where[1]
    );
    for (k, ex) in ch.pass_ex.iter().enumerate() {
        let _ = writeln!(md, "- kind {k}: {}", ex.join("; "));
    }
    // K1: the cycles lasting 10 minutes or more by J6's kinds.
    let mut abc = [0u32; 4];
    for (_, r) in &long {
        let heads: u32 = r
            .kind
            .split(' ')
            .next()
            .and_then(|x| x.parse().ok())
            .unwrap_or(0);
        let k = if r.kind.contains("chaining: yes") {
            2
        } else if heads >= 4 {
            1
        } else if r.kind.contains("own segment: yes") {
            0
        } else {
            3
        };
        abc[k] += 1;
    }
    let _ = writeln!(
        md,
        "
K1 cycles lasting 10 minutes or more by kind: A {} / B {} / C {} / other {}.",
        abc[0], abc[1], abc[2], abc[3]
    );
    let q = |v: &[f64], f: f64| -> f64 {
        if v.is_empty() {
            return 0.0;
        }
        let mut s = v.to_vec();
        s.sort_by(f64::total_cmp);
        s[((s.len() - 1) as f64 * f).round() as usize]
    };
    if !ch.arr_sub.is_empty() {
        let _ = writeln!(
            md,
            "
K1 the heads at a kerb, a lot curve or a seat at the last look, by what they wait for (vehicles standing over 10 minutes behind them / heads):
"
        );
        for (a, m, n) in &ch.arr_sub {
            let _ = writeln!(md, "- {a}: {m} / {n}");
        }
    }
    for x in &ch.kwait_list {
        let _ = writeln!(md, "- {x}");
    }
    let mut all = ch.kwait_done.clone();
    all.extend_from_slice(&ch.kwait_open);
    let _ = writeln!(
        md,
        "K2 waits for a lane (standing with a lane change wanted; not behind a close leader, at a red light, in a box or at its own stop): {} finished, p50 / p90 / max {:.0} / {:.0} / {:.0} s; {} still waiting at the end (longest {:.0} s); all {}: p50 / p90 / max {:.0} / {:.0} / {:.0} s.",
        ch.kwait_done.len(),
        q(&ch.kwait_done, 0.5),
        q(&ch.kwait_done, 0.9),
        q(&ch.kwait_done, 1.0),
        ch.kwait_open.len(),
        q(&ch.kwait_open, 1.0),
        all.len(),
        q(&all, 0.5),
        q(&all, 0.9),
        q(&all, 1.0)
    );
    let _ = writeln!(
        md,
        "K2 of them on the vehicle's last segment (its kerb's), finished or open: {}, over 10 minutes {}, p50 / p90 / max {:.0} / {:.0} / {:.0} s.",
        ch.kwait_last.len(),
        ch.kwait_last.iter().filter(|&&w| w > 600.0).count(),
        q(&ch.kwait_last, 0.5),
        q(&ch.kwait_last, 0.9),
        q(&ch.kwait_last, 1.0)
    );
    let _ = writeln!(
        md,
        "K2 deliveries from the road: {}, out of the kerb lane {} ({:.1} %).",
        ch.deliv.0,
        ch.deliv.1,
        100.0 * ch.deliv.1 as f64 / (ch.deliv.0.max(1)) as f64
    );
    let mut kinds: HashMap<&str, (u32, u32, f64, u32, usize, usize)> = HashMap::new();
    for (_, r) in &long {
        let e = kinds
            .entry(r.kind.as_str())
            .or_insert((0, 0, f64::INFINITY, 0, 0, 0));
        e.0 += 1;
        if r.passed > 0 {
            e.3 += 1;
        }
        e.4 += r.passed;
        e.5 += r.vehicles;
        if r.last_s >= end - 1e-6 {
            e.1 += 1;
        }
        e.2 = e.2.min(r.first_s);
    }
    let mut kv: Vec<_> = kinds.iter().collect();
    kv.sort_by(|a, b| b.1 .0.cmp(&a.1 .0).then(a.0.cmp(b.0)));
    let _ = writeln!(md, "| kind (cycles lasting 10 min or more) | cycles | alive at the end | first closed at, s | cycles with a vehicle that had passed its kerb | such vehicles / vehicles in them |\n|---|---|---|---|---|---|");
    for (k, (n, a, f, p, pv, v)) in kv {
        let _ = writeln!(md, "| {k} | {n} | {a} | {f:.0} | {p} | {pv} / {v} |");
    }
    let _ = writeln!(md, "\nEach cycle lasting 10 minutes or more, from the frame it closed (its heads as they stood then):\n");
    for (n, (_, r)) in long.iter().enumerate() {
        let _ = writeln!(
            md,
            "{}. closed at {:.0} s, last seen {:.0} s ({:.0} min), {} vehicles in it ({} had passed their kerb); {}\n```\n{}```",
            n + 1,
            r.first_s,
            r.last_s,
            (r.last_s - r.first_s) / 60.0,
            r.vehicles,
            r.passed,
            r.kind,
            r.desc
        );
    }
}

/// The anatomy as markdown.
fn anatomy_md(md: &mut String, a: &Anatomy) {
    // The first hour from which the vehicles standing over 10 minutes never drain again: at
    // least 50 of them, and never more than 10 % below their highest count since.
    let hs = &a.hours;
    let stop = (0..hs.len()).find(|&h| {
        let mut top = 0u32;
        hs[h].standing10 >= 50
            && hs[h..].iter().all(|r| {
                top = top.max(r.standing10);
                r.standing10 as f64 >= 0.9 * top as f64
            })
    });
    let _ = writeln!(
        md,
        "\n### The gridlock's anatomy\n\nThe first hour from which the vehicles standing over 10 minutes never drain again (\
         at least 50, never more than 10 % below their highest count since): **{}**. Per hour of the window (at its last frame \
         unless said): vehicles on a road or in a box (mean, max over the hour's frames), standing \
         over 10 minutes, lane heads among them, wait-for cycles among those heads (a head waits \
         for the road lane it wants, `VehicleView.wants`, whose own head stands) and the heads in \
         them, vehicles standing in a box over the step's limit (max), delivered in the hour.\n\n\
         | hour | on the network: mean (max) | standing > 10 min | heads > 10 min (yielding: a yield line or a priority left) | cycles (heads in them) | standing in a box (max) | delivered | the heads wait for: {} | the yielding heads wait for (the same) |\n\
         |---|---|---|---|---|---|---|---|---|",
        stop.map_or("none".to_string(), |h| format!("hour {h} (from {:.0} s)", a.start + h as f64 * 3600.0)),
        WAITS.join(" / ")
    );
    for (h, r) in hs.iter().enumerate() {
        let _ = writeln!(
            md,
            "| {h} | {:.0} ({}) | {} | {} ({}) | {} ({}) | {} | {} | {} | {} |",
            r.on_net_sum as f64 / r.frames.max(1) as f64,
            r.on_net_max,
            r.standing10,
            r.heads10,
            r.heads10_yield,
            r.cycles,
            r.in_cycles,
            r.box_stands_max,
            r.delivered,
            r.waits
                .iter()
                .map(|x| x.to_string())
                .collect::<Vec<_>>()
                .join(" / "),
            r.waits_yield
                .iter()
                .map(|x| x.to_string())
                .collect::<Vec<_>>()
                .join(" / ")
        );
    }
    if a.rings.iter().any(|r| !r.is_empty()) {
        let _ = writeln!(
            md,
            "\nThe wait-for cycles at the hours' last frames, each by its lanes (segment:direction:lane@the junction its head stands before):\n"
        );
        for (h, rs) in a.rings.iter().enumerate() {
            for r in rs {
                let _ = writeln!(md, "- hour {h}: {r}");
            }
        }
    }
    if a.frozen_hour.is_empty() {
        let _ = writeln!(
            md,
            "\nHeads standing an hour or more (`>= 3600 s`), by place: none."
        );
    } else {
        let _ = writeln!(
            md,
            "\nHeads standing an hour or more (`>= 3600 s`), by place:\n"
        );
        for (&(seg, dir, lane), (jid, trips, max_s)) in &a.frozen_hour {
            let ds = if dir == 0 { "AToB" } else { "BToA" };
            let _ = writeln!(
                md,
                "- segment {seg} {ds} lane {lane} @ junction {jid}: {} trip(s), max {:.0} s ({:.1} h)",
                trips.len(),
                max_s,
                max_s / 3600.0
            );
        }
    }
    let _ = writeln!(
        md,
        "\nThe first ten lane heads of the window to stand over 10 minutes, with the core's view \
         of their junction at that frame (`Core::debug_trip`: the node's control, its movements, \
         who holds each, the tails of the exit lanes):\n"
    );
    for (k, r) in a.heads.iter().enumerate() {
        let _ = writeln!(
            md,
            "{}. at {:.0} s (hour {:.1}): trip {} at {:?}, held: {:?}, wants {:?}\n\n```\n{}\n```\n",
            k + 1,
            r.at,
            (r.at - a.start) / 3600.0,
            r.trip,
            r.place,
            r.hold,
            r.wants,
            r.debug
        );
    }
}

/// A fixed hash of a trip id (splitmix64's finaliser).
fn splitmix(x: u64) -> u64 {
    let mut z = x.wrapping_add(0x9e37_79b9_7f4a_7c15);
    z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    z ^ (z >> 31)
}

/// V1: the header's notes (what the file's ids and codes are, as this bench writes them).
const VIZ_NOTES: &str = "m3_lots --viz. trip_id: the step's TripId (the day's trip id). Building ids: launched gives the start building (a lot's or the kerb's building, the start place as given), delivered the destination seat group's building, waiting the start building. State codes and waits_for are computed for every vehicle standing this frame (speed below the step's standing speed), by the bench's chain walker (--walker2); a vehicle at or above it is code 0 (7 on a lot curve) with waits_for 0, except one creeping below 1 m/s close behind its leader (the walker's creeping rule), which keeps code 0 with waits_for = Vehicle(that leader), so that a chain runs through a creeping queue to its head. Signal(j) for a red beyond a short exit lane names the junction beyond. Code 6: a vehicle on a lot's exit curve whose join is refused, waits_for the refusing vehicle (or the road direction). launched_total and delivered_total count from the file's first frame (with --viz-window, not from the run's start). Lane width and lot connector offsets: not in this file (the viewer's own).";

/// V1 (`--viz FILE [--viz-stride N] [--viz-window FROM,TO]`): the replay file of
/// `docs/viz/FORMAT.md`. Measures only: it reads the core after each frame and writes a file.
/// The state code and `waits_for` of a standing vehicle come from the chain walker
/// ([`Chains::next`], so `--chains --walker2` are required); a vehicle on a lot's exit curve
/// that waits to join names `road_room`'s refuser ([`Follow::refuser`]).
struct VizRun {
    path: PathBuf,
    header: viz::VizHeader,
    /// Built at the first frame (the core has its network from then).
    cap: Option<capture::Capture>,
    /// Junction id -> its turns' indices in `turns.json`, in the file's order.
    flat: HashMap<u32, Vec<u32>>,
    group_building: HashMap<u32, u32>,
    w: Option<viz::VizWriter<std::io::BufWriter<std::fs::File>>>,
    stride: u64,
    window: (f64, f64),
    prev_now: f64,
    seen: u64,
    /// Core building index -> id (for the walker's map, which cannot borrow `cap`).
    bid: Vec<u32>,
    /// The frames at which the bench prints its own counts (`VIZC`): the first frame at or
    /// after the window's start + 1 h and + 12 h, and the last.
    marks: [f64; 2],
    marked: [bool; 2],
    last: Option<(f64, usize, usize, [usize; 10], usize)>,
    ns: u64,
}

impl VizRun {
    fn new(
        path: &str,
        net: &tc::Network,
        dir: &std::path::Path,
        header: viz::VizHeader,
        stride: u64,
        window: (f64, f64),
    ) -> Self {
        // Core movement -> its index in turns.json: a junction's turns are in the file's order.
        let tv: serde_json::Value = serde_json::from_slice(
            &std::fs::read(loader::file(dir, "network/turns.json")).expect("network/turns.json"),
        )
        .expect("turns.json");
        let mut flat: HashMap<u32, Vec<u32>> = HashMap::new();
        for (k, t) in tv["turns"].as_array().expect("turns").iter().enumerate() {
            flat.entry(t["junction"].as_u64().unwrap() as u32)
                .or_default()
                .push(k as u32);
        }
        VizRun {
            path: PathBuf::from(path),
            header,
            cap: None,
            flat,
            group_building: net
                .seat_groups
                .iter()
                .map(|g| (g.id.0, g.building.0))
                .collect(),
            w: None,
            stride: stride.max(1),
            window,
            prev_now: f64::NAN,
            seen: 0,
            bid: Vec::new(),
            marks: [window.0 + 3600.0, window.0 + 12.0 * 3600.0],
            marked: [false; 2],
            last: None,
            ns: 0,
        }
    }

    fn frame(&mut self, c: &Core, gw: &[(u32, u8)]) {
        let t0 = Instant::now();
        if self.cap.is_none() {
            let n = &c.net;
            let mov: Vec<u32> = n
                .movements
                .iter()
                .map(|m| self.flat[&n.junction_ids[m.junction as usize]][m.turn as usize])
                .collect();
            eprintln!(
                "VIZM movements {}: {} at their own index in turns.json",
                mov.len(),
                mov.iter()
                    .enumerate()
                    .filter(|(k, &m)| *k as u32 == m)
                    .count()
            );
            let cap = capture::Capture::new(c, self.group_building.clone(), Some(mov));
            self.header.signal_junctions = cap.signal_junctions.clone();
            self.bid = cap.building_id.clone();
            self.cap = Some(cap);
        }
        let cap = self.cap.as_mut().unwrap();
        let out = c.output();
        let now = out.now.as_secs_f64();
        let inside = now >= self.window.0 - 1e-6 && now <= self.window.1 + 1e-6;
        if inside {
            cap.observe(c, &out);
        }
        if inside && self.w.is_none() && self.prev_now.is_finite() {
            let h = viz::VizHeader {
                sim_frame_s: now - self.prev_now,
                start_time_s: now,
                crossings: (0..c.crossing_count() as u32)
                    .map(|k| c.crossing_curve(k).iter().map(|p| [p[0], p[1]]).collect())
                    .collect(),
                ..self.header.clone()
            };
            self.w = Some(viz::VizWriter::create(&self.path, &h).expect("--viz: create the file"));
        }
        self.prev_now = now;
        if !inside || self.w.is_none() {
            self.ns += t0.elapsed().as_nanos() as u64;
            return;
        }
        let k = self.seen;
        self.seen += 1;
        if !k.is_multiple_of(self.stride) {
            self.ns += t0.elapsed().as_nanos() as u64;
            return;
        }
        let bid = &self.bid;
        let f = cap.frame(c, &out, &mut |c, out, i| viz_waits(c, out, gw, bid, i));
        self.w.as_mut().unwrap().frame(&f).expect("--viz: write");
        // The bench's own counts at this frame (not from the file): vehicles on the network,
        // those below the standing speed, and the walker's codes.
        let on = out
            .vehicles
            .iter()
            .filter(|v| {
                matches!(
                    v.state,
                    tc::VehicleState::OnRoad | tc::VehicleState::InBox | tc::VehicleState::InLot
                )
            })
            .count();
        let slow = (0..out.vehicles.len())
            .filter(|&i| {
                matches!(
                    out.vehicles[i].state,
                    tc::VehicleState::OnRoad | tc::VehicleState::InBox | tc::VehicleState::InLot
                ) && c.veh[i].v < c.p.standing_speed
            })
            .count();
        let (_, standing, by, creep) = cap.last_counts;
        for m in 0..2 {
            if !self.marked[m] && now >= self.marks[m] - 1e-6 {
                self.marked[m] = true;
                eprintln!("VIZC t {now:.1} on_road {on} standing {standing} below_standing_speed {slow} states {by:?} code0_with_waits_for {creep}");
            }
        }
        self.last = Some((now, on, slow, by, creep));
        self.ns += t0.elapsed().as_nanos() as u64;
    }

    fn finish(mut self) {
        let t0 = Instant::now();
        if let Some((now, on, slow, by, creep)) = self.last {
            let standing = by
                .iter()
                .enumerate()
                .filter(|(s, _)| viz::STATES[*s].2)
                .map(|x| x.1)
                .sum::<usize>();
            eprintln!("VIZC t {now:.1} on_road {on} standing {standing} below_standing_speed {slow} states {by:?} code0_with_waits_for {creep} (last)");
        }
        let frames = self.w.as_ref().map_or(0, |w| w.frames());
        if let Some(w) = self.w.take() {
            use std::io::Write as _;
            w.finish()
                .expect("--viz: finish")
                .flush()
                .expect("--viz: flush");
        }
        self.ns += t0.elapsed().as_nanos() as u64;
        let bytes = std::fs::metadata(&self.path).map_or(0, |m| m.len());
        eprintln!(
            "VIZT {}: {frames} frames, {bytes} bytes, {:.1} s wall in the capture and the writer",
            self.path.display(),
            self.ns as f64 * 1e-9
        );
    }
}

/// A standing vehicle's state code and `waits_for` (FORMAT.md 5.2 and 6), from the walker.
fn viz_waits(
    c: &Core,
    out: &tc::StepOutput<'_>,
    gw: &[(u32, u8)],
    bid: &[u32],
    i: usize,
) -> (u8, u32) {
    use viz::waits as w;
    let net = &c.net;
    let v = &c.veh[i];
    let lane = &net.lanes[v.lane as usize];
    let trip = |x: usize| w::of(w::VEHICLE, out.vehicles[x].trip.0);
    let junc = |kind: u32, j: u32| {
        if j == u32::MAX {
            0
        } else {
            w::of(kind, net.junction_ids[j as usize])
        }
    };
    let building = |b: u32| match bid.get(b as usize) {
        Some(&id) if id != u32::MAX => w::of(w::BUILDING, id),
        _ => 0,
    };
    // L2 (CONTRACT 27.10): an asker that is not standing (12) waits for the vehicle bound to
    // answer it, else the vehicle of the wanted lane nearest behind its rear; an answerer
    // holding back (13), standing or not, waits for its asker.
    let none = traffic_core::rules::NONE;
    if v.ask_lane != none && v.v >= c.p.standing_speed {
        let wl = v.ask_lane;
        let wlen = net.lanes[wl as usize].length;
        let rear = lane.length - v.s + v.trip.vehicle.length_m;
        let on = |x: u32| c.veh[x as usize].lane == wl;
        let items = c.lists.lane(wl);
        let x = items
            .iter()
            .copied()
            .find(|&x| on(x) && c.veh[x as usize].answer == i as u32)
            .or_else(|| {
                items
                    .iter()
                    .copied()
                    .find(|&x| on(x) && wlen - c.veh[x as usize].s > rear)
            });
        // None to name: the wanted lane itself (kind 6, its number).
        let own = w::of(w::OWN_LANE, u32::from(net.lanes[wl as usize].lane_no));
        return (12, x.map_or(own, |x| trip(x as usize)));
    }
    if v.answer != none && c.veh[v.answer as usize].phase == traffic_core::state::Phase::Driving {
        return (13, trip(v.answer as usize));
    }
    if v.v >= c.p.standing_speed {
        // Moving but creeping (the capture asks below its CREEP_M_S): the leader it creeps
        // behind, as the walker follows a chain through it; its code stays 0.
        return match Chains::next(c, out, gw, i) {
            (Ok(a), why) if why.starts_with("creeping") => (0, trip(a)),
            _ => (0, 0),
        };
    }
    // The lane the vehicle wants next (a road), as the walker reads it.
    let wants = match out.vehicles[i].wants {
        tc::Place::Road {
            segment,
            direction,
            lane,
            ..
        } => Some((
            segment,
            direction,
            net.lane_of(
                traffic_core::net::Net::node_of(segment as usize, direction),
                lane,
            ),
        )),
        _ => None,
    };
    let road = |seg: u32, d: tc::Direction| {
        w::of(
            w::ROAD,
            net.segment_ids[seg as usize] * 2 + (d == tc::Direction::BToA) as u32,
        )
    };
    if lane.is_lot() {
        // On a lot's exit curve at its join: what refuses the join.
        if let Some((jl, off, res)) = c.debug_join_spot(i) {
            let r = match res {
                Ok(()) => 0,
                Err(why) => match Follow::refuser(c, jl, off, why) {
                    Some(x) => trip(x),
                    None => {
                        let node = net.lanes[jl as usize].node;
                        w::of(w::ROAD, net.segment_ids[node as usize / 2] * 2 + node % 2)
                    }
                },
            };
            return (6, r);
        }
        // Behind a vehicle on the same curve.
        let items = c.lists.lane(v.lane);
        let pos = c.lists.list_pos[i] as usize;
        if pos > 0 && items.get(pos) == Some(&(i as u32)) {
            let a = items[pos - 1] as usize;
            if c.veh[a].lane == v.lane {
                return (5, trip(a));
            }
        }
        let ll = &net.lot_lanes[lane.lot as usize];
        return (9, building(ll.building));
    }
    let (res, why) = Chains::next(c, out, gw, i);
    // Red now, and its last green's refusal had no name (it was not yet at the line, or had no
    // request): the light is what it waits for (27.9: 10,268 vehicle-frames of state 9 under
    // the plan were this).
    let res = match res {
        Err(R_NOTHING) if why.starts_with("red now") => Err(R_RED),
        r => r,
    };
    let (want, req) = c.debug_want(i);
    // L2: a head with no request whose lane does not lead on, and the lane change it wants is
    // refused (code 10): waits for the vehicle beside, in the lane it wants, nearest to it.
    if want != 0 && req == u32::MAX && matches!(res, Err(k) if k != R_RED && k != R_ARRIVAL) {
        let t = (lane.lane_no as i16 + want as i16) as u8;
        let tl = net.lane_of(lane.node, t);
        let beside = (tl != u32::MAX)
            .then(|| {
                c.lists
                    .lane(tl)
                    .iter()
                    .copied()
                    .filter(|&x| c.veh[x as usize].lane == tl)
                    .min_by(|&a, &b| {
                        let d = |x: u32| (c.veh[x as usize].s - v.s).abs();
                        d(a).total_cmp(&d(b))
                    })
            })
            .flatten();
        return (
            10,
            beside.map_or(w::of(w::OWN_LANE, u32::from(t)), |x| trip(x as usize)),
        );
    }
    // L2: granted all else, its exit lane too short to stand in has no movement to its route's
    // road after it (code 11): waits for the junction beyond that lane.
    if matches!(res, Err(R_GAP)) {
        if let (tc::Place::Road { .. }, Some((_, _, to))) = (out.vehicles[i].place, wants) {
            let m = net
                .movements_of_lane(v.lane)
                .iter()
                .copied()
                .find(|&m| net.movements[m as usize].to_lane == to);
            if let Some(m) = m {
                if !traffic_core::junction::stands_clear(net, &c.p, v, to)
                    && c.movement_beyond(i, m) == u32::MAX
                {
                    return (11, junc(w::JUNCTION, net.lanes[to as usize].junction));
                }
            }
        }
    }
    let walker = match res {
        Ok(x) => {
            let code = if why.contains("conflict") || why.contains("box occupied") {
                3
            } else if why.starts_with("behind")
                || why.starts_with("creeping")
                || why.starts_with("mid-lane")
                || why.contains("still over the line")
            {
                5
            } else {
                2
            };
            (code, trip(x))
        }
        Err(R_RED) => {
            // The light beyond a short exit lane: the junction at the end of the wanted lane.
            let j = match wants {
                Some((_, _, to)) if why.starts_with("short exit lane") => {
                    net.lanes[to as usize].junction
                }
                _ => lane.junction,
            };
            (1, junc(w::SIGNAL, j))
        }
        Err(R_CONFLICT) => (3, junc(w::JUNCTION, lane.junction)),
        Err(R_GAP) => (4, junc(w::JUNCTION, lane.junction)),
        Err(R_ARRIVAL) => {
            let g = v.seat;
            let b = net
                .group_building
                .get(g as usize)
                .copied()
                .unwrap_or(u32::MAX);
            (8, building(b))
        }
        Err(R_MOVING) => (0, 0),
        Err(_) if why.contains("no room") => match wants {
            Some((seg, d, _)) if !why.starts_with("short exit lane") => (2, road(seg, d)),
            _ => (2, 0),
        },
        Err(_) => (9, 0),
    };
    // The head of its lane whose request the step refused at the last tick: the step's own
    // reason (FORMAT.md section 6), the walker's only where the step gave none (and for the
    // movement beyond a short exit lane, which the walker names). `waits_for` stays the
    // walker's when it agrees, else what the step's reason names.
    let head = c.lists.list_pos[i] == 0 && !lane.is_box();
    if !head || !matches!(walker.0, 1..=5 | 9) {
        return walker;
    }
    let keep = |code: u8, other: u32| (code, if walker.0 == code { walker.1 } else { other });
    match c.grant_refusal(i) {
        Some(1) => keep(1, junc(w::SIGNAL, lane.junction)),
        Some(2) => keep(3, junc(w::JUNCTION, lane.junction)),
        Some(3) => keep(4, junc(w::JUNCTION, lane.junction)),
        Some(4) => keep(
            2,
            match wants {
                Some((seg, d, _)) => road(seg, d),
                None => 0,
            },
        ),
        _ => walker,
    }
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let days: Vec<String> = arg(&args, "--days")
        .unwrap_or_else(|| "baseline_a,baseline_b".into())
        .split(',')
        .map(|s| s.to_string())
        .collect();
    // K10: every day from data-v0.5 (days a and b are v0.4's with the first sighting added;
    // every other file of theirs is byte-identical).
    // CONTRACT 26.4 (K14): data-v0.6, read over data-v0.5 (`loader::file`).
    let dir = PathBuf::from(arg(&args, "--dir").unwrap_or_else(|| "data-v0.6".into()));
    let mode = arg(&args, "--mode").unwrap_or_else(|| "lots".into());
    // `--rules actuated|pressure`; without it the core's default signal rule (CONTRACT 25.1:
    // actuated, its own default timing).
    let rules: SignalKind = match arg(&args, "--rules").as_deref() {
        None => SignalKind::default(),
        Some("actuated") => SignalKind::Actuated,
        Some("pressure") => SignalKind::Pressure,
        // CONTRACT 25.2: each junction's recorded cycle (`signal_groups`), no all-red.
        Some("recorded") => SignalKind::Recorded,
        Some(x) => panic!("--rules: unknown {x}"),
    };
    let tick: f64 = arg(&args, "--tick").map_or(2.0, |x| x.parse().unwrap());
    let threads: usize = arg(&args, "--threads").map_or(2, |x| x.parse().unwrap());
    let hours: Option<f64> = arg(&args, "--hours").map(|h| h.parse().unwrap());
    // The planner's horizon, s (none by default since CONTRACT 0.10, 15.2; 21600 the old).
    let horizon: Option<f32> = arg(&args, "--horizon").map(|h| h.parse().unwrap());
    let safety = !args.iter().any(|a| a == "--no-safety");
    // The determinism and frame-independence check on the city: every tick's state hash.
    let hashes = args.iter().any(|a| a == "--hashes");
    let schedule = match arg(&args, "--frames").as_deref() {
        Some("jitter") => Schedule::Jitter { lo: 0.5, hi: 20.0 },
        Some("slow") => Schedule::Slow,
        _ => Schedule::FastestAt { fps: 30.0 },
    };
    let label = match horizon {
        Some(h) => format!("{mode}, horizon {h:.0} s"),
        None => mode.clone(),
    };
    let out_path = PathBuf::from(arg(&args, "--out").unwrap_or_else(|| format!("m3_{mode}.md")));
    let timing_out = arg(&args, "--timing");
    let timing_label = {
        let mut v = vec![mode.clone()];
        if args.iter().any(|a| a == "--room171") {
            v.push("exit_room_ahead".into());
        }
        if let Some(x) = arg(&args, "--yield-lift") {
            v.push(format!("yield_lift_s {x}"));
        }
        if args.iter().any(|a| a == "--left-release") {
            v.push("left_release".into());
        }
        v.join(", ")
    };
    // Days c and d (data-v0.5) have their own seat-group table, so their network is loaded on
    // its own: one run takes days of one pair only.
    let c_d = days.iter().any(|d| loader::DAYS_C_D.contains(&d.as_str()));
    assert!(
        !c_d || days.iter().all(|d| loader::DAYS_C_D.contains(&d.as_str())),
        "--days: days c and d load with their own seat groups, not with a or b in one run"
    );
    // Day e (data-v0.7) has its own seat-group table too; `--start-at-sighting` starts its
    // trips at their first sighting on a road (the trips never seen are left out).
    let e = days.iter().any(|d| loader::DAY_E.contains(&d.as_str()));
    assert!(
        !e || days.len() == 1,
        "--days: day e loads with its own seat groups, alone"
    );
    let opts = LoadOpts {
        days_c_d: c_d,
        day_e: e,
        start_at_sighting: args.iter().any(|a| a == "--start-at-sighting"),
        ..LoadOpts::default()
    };
    let mut data = load_with(&dir, &opts).expect("load the dataset");
    // K14 (CONTRACT 26): `--close-paths` closes to vehicles the road types no recorded
    // vehicle used (26.2: the dataset has no mark yet).
    if args.iter().any(|a| a == "--close-paths") {
        let closed = loader::close_unused_road_types(&dir, &mut data.network)
            .expect("--close-paths: the flows");
        let segs: Vec<&tc::Segment> = data
            .network
            .segments
            .iter()
            .filter(|s| closed.contains(&s.road_type.0))
            .collect();
        eprintln!(
            "K14 closed to vehicles (CONTRACT 26.2, the road types no recorded vehicle used): types {closed:?}, {} segments, {:.1} km",
            segs.len(),
            segs.iter().map(|s| s.length_m as f64).sum::<f64>() / 1000.0
        );
        let n = &data.network;
        let shut = |id: tc::SegmentId| segs.iter().any(|s| s.id == id);
        let kerbs = n
            .buildings
            .iter()
            .filter(|b| b.curb.is_some_and(|c| shut(c.segment)))
            .count();
        let groups = n
            .seat_groups
            .iter()
            .filter(|g| shut(g.curb.segment))
            .count();
        let (mut conn, mut conn_all, mut lots_all) = (0, 0, 0);
        for l in &n.lots {
            let cars: Vec<_> = l.connectors.iter().filter(|c| c.serves_cars).collect();
            let on = cars
                .iter()
                .filter(|c| shut(c.exit_road.segment) || shut(c.entry_road.segment))
                .count();
            conn += on;
            conn_all += cars.len();
            lots_all += (on > 0 && on == cars.len()) as usize;
        }
        eprintln!(
            "K14 given on a closed segment: buildings' kerb points {kerbs} of {}, seat groups' kerb points {groups} of {}, lot car connectors {conn} of {conn_all} (lots with every car connector there: {lots_all})",
            n.buildings.iter().filter(|b| b.curb.is_some()).count(),
            n.seat_groups.len()
        );
    }
    // `--road-types all` (bench only): every road type open to every vehicle, as a live host may
    // ask; `pool` (the default): the dataset's marks and sets (26.4). The
    // types the dataset closes are kept for `--road-watch` either way.
    let shut_types: Vec<u32> = data
        .network
        .road_types
        .iter()
        .filter(|t| !t.vehicles)
        .map(|t| t.id.0)
        .collect();
    match arg(&args, "--road-types").as_deref() {
        None | Some("pool") => {}
        Some("all") => {
            for t in &mut data.network.road_types {
                t.vehicles = true;
            }
            for d in &mut data.network.destinations {
                d.road_types.clear();
            }
        }
        Some(x) => panic!("--road-types {x}: all or pool"),
    }
    let data = data;
    assert!(
        days.iter().all(|d| data.days.iter().any(|x| &x.name == d)),
        "--days: a day is not in {} (days c and d: --dir data-v0.5)",
        dir.display()
    );
    let net = &data.network;
    let mut md = String::new();
    for day in data.days.iter().filter(|d| days.contains(&d.name)) {
        if let Some(dc) = data.counts.days.iter().find(|c| c.name == day.name) {
            eprintln!(
                "K5S {}: start places of the loaded trips: kerb {} own lot {} another building's lot {} not given {}; rows {} left out with no candidates {} never seen on a road (--start-at-sighting) {}",
                day.name, dc.start_kerb, dc.start_own_lot, dc.start_other_lot, dc.start_not_given, dc.rows, dc.empty, dc.no_sighting
            );
        }
        let (start, wend) = day.window_s;
        let end_s = hours.map_or(wend, |h| start + h * 3600.0);
        let mut script = day.script.clone();
        script.inputs.retain(|(at, _)| at.as_secs_f64() < end_s);
        // `--accel-scale A` / `--brake-scale B` (bench only): every
        // vehicle's acceleration / braking multiplied; the dataset's values stay as loaded.
        let scale = |k: &str| arg(&args, k).map_or(1.0, |x| x.parse::<f32>().expect(k));
        let (ka, kb) = (scale("--accel-scale"), scale("--brake-scale"));
        if ka != 1.0 || kb != 1.0 {
            for t in script.trips.iter_mut() {
                t.vehicle.acceleration_m_s2 *= ka;
                t.vehicle.braking_m_s2 *= kb;
            }
            eprintln!("SCALES acceleration x{ka} braking x{kb}");
        }
        // `--share P`: only the trips whose id hashes under P % are offered (the same trips
        // for every seed of the core; J4a, the load staircase).
        if let Some(sh) = arg(&args, "--share") {
            let sh: f64 = sh.parse().expect("--share percent");
            let keep = |i: u32| (splitmix(i as u64) % 10_000) < (sh * 100.0).round() as u64;
            script.inputs.retain(|(_, inp)| match inp {
                Input::AddTrip(i) => keep(*i),
                Input::RemoveTrip(t) => keep(t.0),
                _ => true,
            });
            let offered = script
                .inputs
                .iter()
                .filter(|(_, inp)| matches!(inp, Input::AddTrip(_)))
                .count();
            eprintln!("OFFERED {} share {sh} %: {offered} trips", day.name);
        }
        let sc = Scenario {
            network: net.clone(),
            edit: None,
            script,
            end_s,
            refuse_p: 0.0,
            host_seed: 1,
        };
        let mut r = Rules::lane3(rules);
        // `--vstop-time`: pick the free candidate seat group with minimum live routed
        // travel time (no 30 s seat-count tie override, plus dynamic re-selection on
        // congestion re-route, matching live `VSTOP_COST=time`).
        let vstop_time = args.iter().any(|a| a == "--vstop-time");
        if vstop_time {
            r.chooser = Box::new(TimeAndSeats {
                params: ChooserParams {
                    order: CandidateOrder::Priority,
                    seat_tie_s: 0.0,
                    ..ChooserParams::default()
                },
            });
        }
        // `--signal maxg=450,allred=0,gap=10,ming=32,yellow=30,yclear=10`: the signal timing
        // and the yellow clearance against the chosen controller's defaults (lane 3's S1).
        let mut timing: SignalTiming = match rules {
            SignalKind::Actuated => ActuatedParams::default().timing,
            SignalKind::Pressure => PressureParams::default().timing,
            SignalKind::Recorded => SignalTiming::default(),
        };
        let mut p = StepParams::default();
        if let Some(sw) = arg(&args, "--signal") {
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
            r.signals = match rules {
                SignalKind::Recorded => panic!("--signal does not apply to --rules recorded"),
                SignalKind::Actuated => Box::new(Actuated {
                    params: ActuatedParams { timing },
                }),
                SignalKind::Pressure => Box::new(Pressure {
                    params: PressureParams {
                        timing,
                        ..PressureParams::default()
                    },
                }),
            };
        }
        // `--k3 l|m|l0|m0`: K3's rows (CONTRACT 20) that I2 keeps. l is K2's row i with 20.1
        // and 20.2; m = l + lane 3's `yield_lift_s` 300 and `left_release`; l0 / m0: l / m
        // without 17.1. A row sets those three as it was measured; the rules that were its
        // other seven switches are always on since I2. The rows that had any of them off
        // (`--k1`, K2's `--k2 f|g|h|i`, K3's `--k3 i|j|k`) went with the switches in I2.
        // Without a row the defaults stand. `--room171`, `--yield-lift S` and `--left-release`
        // then add to either; `--off a,b,...` turns named defaults off.
        let k3 = arg(&args, "--k3").unwrap_or_default();
        assert!(
            ["", "l", "m", "l0", "m0"].contains(&k3.as_str()),
            "--k3: unknown {k3} (rows i, j, k and --k1, --k2 went in I2)"
        );
        assert!(
            arg(&args, "--k1").is_none() && arg(&args, "--k2").is_none(),
            "--k1 and --k2 went in I2 with the switches their rows set off"
        );
        if !k3.is_empty() {
            p.exit_room_ahead = !k3.ends_with('0');
            let m = k3.starts_with('m');
            p.yield_lift_s = if m { 300.0 } else { 0.0 };
            p.left_release = m;
        }
        // `--room171`: CONTRACT 17.1 (`StepParams::exit_room_ahead`).
        if args.iter().any(|a| a == "--room171") {
            p.exit_room_ahead = true;
        }
        // `--yield-lift S`: lane 3's S4, CONTRACT 17.3 at a yield (`StepParams::yield_lift_s`).
        if let Some(x) = arg(&args, "--yield-lift") {
            p.yield_lift_s = x.parse().unwrap();
        }
        // `--left-release`: lane 3's S5, CONTRACT 17.3 at a signal (`StepParams::left_release`).
        if args.iter().any(|a| a == "--left-release") {
            p.left_release = true;
        }
        for x in arg(&args, "--off")
            .unwrap_or_default()
            .split(',')
            .filter(|x| !x.is_empty())
        {
            match x {
                "exit_room_ahead" => p.exit_room_ahead = false,
                "yield_lift_s" => p.yield_lift_s = 0.0,
                "left_release" => p.left_release = false,
                // I2's defaults (CONTRACT 22, 19.9), for the row before them.
                "merge_exact" => p.merge_exact = false,
                "free_accel" => p.free_accel = false,
                "lot_join_speed" => p.lot_join_speed = false,
                "shared_on_lane" => p.shared_on_lane = false,
                "join_chain" => p.join_chain = false,
                "start_as_given" => p.start_as_given = false,
                "chain_calls_all" => p.chain_calls_all = false,
                "join_room" => p.join_room = false,
                "stand_law" => p.stand_law = false,
                "join_turn" => p.join_turn = false,
                "stop_short_lane" => p.stop_short_lane = false,
                "start_direction" => p.start_direction = false,
                // S7 (CONTRACT 19.11, 16.5, 19.6): on by default since their landing.
                "join_give_back" => p.join_give_back = false,
                "standing_first" => p.standing_first = false,
                "ring_guard" => p.ring_guard = false,
                // CONTRACT 22.8: on by default since S10's lock.
                "signal_coupling" => p.signal_coupling = false,
                // CONTRACT 16.6 (S8 row c): on by default since RTOR's landing.
                "right_turn_on_red" => p.right_turn_on_red = false,
                // CONTRACT 25.2 (a): on by default (T 20 s, followers off).
                "left_green_end" => p.left_green_end = false,
                // CONTRACT 20.4 (S14): the chain hold (the embedded day's rung 3).
                "chain_hold" => p.chain_hold_max_s = 0.0,
                _ => panic!("--off: unknown {x}"),
            }
        }
        // `--rtor`: CONTRACT 16.6 on (the default; `--off right_turn_on_red` turns it off).
        if args.iter().any(|a| a == "--rtor") {
            p.right_turn_on_red = true;
        }
        // `--ring-guard`: CONTRACT 19.6 on (now the default; `--off ring_guard` turns it off).
        if args.iter().any(|a| a == "--ring-guard") {
            p.ring_guard = true;
        }
        // K11 (CONTRACT 19.10): `--turn-back-penalty S`, the cost added to a turn back at a
        // junction that has another exit (19.4's 100,000 s by default; 0: its real cost only).
        let turn_back: Option<f32> = arg(&args, "--turn-back-penalty").map(|x| x.parse().unwrap());
        if horizon.is_some() || turn_back.is_some() {
            r.planner = Box::new(MeasuredTimes {
                params: RouteParams {
                    horizon_s: horizon.unwrap_or(f32::INFINITY),
                    turn_back_penalty_s: turn_back
                        .unwrap_or(RouteParams::default().turn_back_penalty_s),
                    ..RouteParams::default()
                },
            });
        }
        let mut cfg = Config {
            tick_s: tick,
            threads,
            max_vehicles: 40_000,
            // `--seed`: the core's seed (the spread of a day between seeds; lane 3's S1).
            seed: arg(&args, "--seed").map_or(1, |x| x.parse().unwrap()),
            record_tick_hashes: hashes,
            ..Default::default()
        };
        cfg.net.lots = mode == "lots";
        // `--cross-left` (K17, CONTRACT 22.14): the left across the road into a lot.
        cfg.net.cross_left = args.iter().any(|a| a == "--cross-left");
        // `--turn-beyond` (K18): the turn back beyond a far-side stop on a divided road.
        // K18, on by default: `--no-turn-beyond` turns it off.
        cfg.net.turn_beyond = !args.iter().any(|a| a == "--no-turn-beyond");
        // `--lot-exit-near` (K19's reading): lot exits join their own side only.
        p.lot_exit_near = args.iter().any(|a| a == "--lot-exit-near");
        // K20, on by default: `--no-lc-give-back` turns it off.
        p.lane_change_give_back = !args.iter().any(|a| a == "--no-lc-give-back");
        // `--no-pair-exits` (L1, CONTRACT 27.1, on by default since I7): the network's first
        // movement instead of each turning lane's named exit lane.
        if args.iter().any(|a| a == "--no-pair-exits") {
            cfg.net.lane_use.pair_exits = false;
        }
        // `--no-queue-change` (L1, CONTRACT 27.3, on by default since I7): no lane change
        // round a holding leader.
        if args.iter().any(|a| a == "--no-queue-change") {
            cfg.net.lane_use.queue_change = false;
        }
        // `--no-way-on` (L2, CONTRACT 27.6): the movement chosen without looking along a
        // chain of short exit lanes. `--no-head-goes` (L2, CONTRACT 27.8): the head of a
        // wrong lane waits `wrong_lane_wait_s` before it plans again, as before.
        if args.iter().any(|a| a == "--no-way-on") {
            cfg.net.lane_use.way_on = false;
        }
        if args.iter().any(|a| a == "--no-head-goes") {
            cfg.net.lane_use.head_goes = false;
        }
        // `--no-look-ahead` (L2, CONTRACT 27.12 Part A): no change for the movement after next.
        if args.iter().any(|a| a == "--no-look-ahead") {
            cfg.net.lane_use.look_ahead = false;
        }
        // `--ask-moving` (L2 Part A (2), 27.12; off by default): ask at once, also when the
        // refusing vehicle moves; `--ask-keep-pace`: an unanswered asker keeps pace with the lane
        // beside.
        if args.iter().any(|a| a == "--ask-moving") {
            cfg.net.lane_use.ask_moving = true;
        }
        if args.iter().any(|a| a == "--ask-keep-pace") {
            cfg.net.lane_use.ask_keep_pace = true;
        }
        // `--no-hold-to-place` (L2 B1, 27.10 0.67): an answered asker creeps as one nobody answers.
        if args.iter().any(|a| a == "--no-hold-to-place") {
            cfg.net.lane_use.hold_to_place = false;
        }
        // `--no-let-many` (L2 B2 (1), 27.10): one let-in per lane instead of per asker.
        if args.iter().any(|a| a == "--no-let-many") {
            cfg.net.lane_use.let_many = false;
        }
        // `--no-let-over` (L2, CONTRACT 27.10): no vehicle asks to be let over.
        if args.iter().any(|a| a == "--no-let-over") {
            cfg.net.lane_use.let_over = false;
        }
        // `--walker2`: the chain walker with K4's three gaps closed (measures only).
        WALKER2.store(
            args.iter().any(|a| a == "--walker2"),
            std::sync::atomic::Ordering::Relaxed,
        );
        // `--on a,b,...` (K5, K6): CONTRACT 22's switches on (they default off).
        for x in arg(&args, "--on")
            .unwrap_or_default()
            .split(',')
            .filter(|x| !x.is_empty())
        {
            match x {
                "merge_exact" => p.merge_exact = true,
                "free_accel" => p.free_accel = true,
                "join_chain" => p.join_chain = true,
                "start_as_given" => p.start_as_given = true,
                "chain_calls_all" => p.chain_calls_all = true,
                "join_room" => p.join_room = true,
                "stand_law" => p.stand_law = true,
                "join_turn" => p.join_turn = true,
                "stop_short_lane" => p.stop_short_lane = true,
                "start_direction" => p.start_direction = true,
                "turn_first_tick" => p.turn_first_tick = true,
                // CONTRACT 19.11 (on by default since S7's landing).
                "join_give_back" => p.join_give_back = true,
                // CONTRACT 16.5 (on by default since S7's landing).
                "standing_first" => p.standing_first = true,
                // CONTRACT 16.2 as 25.2 reads it (off by default until benched).
                "release_rear_clear" => p.release_rear_clear = true,
                // CONTRACT 22.8: the two signals joined by a short lane coupled.
                "signal_coupling" => p.signal_coupling = true,
                // CONTRACT 25.2 (a): the green's end for a starved left (and its followers).
                "left_green_end" => p.left_green_end = true,
                "left_green_end_followers" => p.left_green_end_followers = true,
                _ => panic!("--on: unknown {x}"),
            }
        }
        if let Some(t) = arg(&args, "--left-green-end-s") {
            p.left_green_end_s = t.parse().unwrap();
        }
        // N2: NEMA 8-phase dual ring on 4-way multi-lane signals: order a (leading dual
        // left), b (lagging, through first), c (free order, max pressure); scope A (all
        // armed), B (live blocked-left warrant), C (EMA demand warrant); min left queue.
        if let Some(t) = arg(&args, "--nema") {
            p.nema_order = match t.as_str() {
                "off" => 0,
                "a" => 1,
                "b" => 2,
                "c" => 3,
                x => panic!("--nema: unknown {x}"),
            };
        }
        if let Some(t) = arg(&args, "--nema-scope") {
            p.nema_scope = match t.as_str() {
                "A" => 0,
                "B" => 1,
                "C" => 2,
                x => panic!("--nema-scope: unknown {x}"),
            };
        }
        if let Some(t) = arg(&args, "--nema-min-left") {
            p.nema_min_left = t.parse().unwrap();
        }
        // Flow pack: 0 auto (on stand-alone), 1 on, 2 off (`StepParams::flow_pack`).
        if let Some(t) = arg(&args, "--flow-pack") {
            p.flow_pack = t.parse().unwrap();
        }
        // S10: an actuated green does not gap out on a standing queue (1: any; 2: served).
        if let Some(t) = arg(&args, "--gap-queue") {
            p.gap_queue = t.parse().unwrap();
        }
        // S12: standing gap for both the following law (`IdmParams::jam_spacing_m`) and the
        // step's queue spacing (`StepParams::s_queue`), metres.
        if let Some(t) = arg(&args, "--jam") {
            let jam: f32 = t.parse().unwrap();
            p.s_queue = jam;
            r.following = Box::new(traffic_core::rules::following::Idm {
                params: traffic_core::rules::following::IdmParams {
                    jam_spacing_m: jam,
                    ..Default::default()
                },
            });
        }
        // S14 (20.4): bounded green-clearance hold for committed short-lane chains (0: off).
        if let Some(t) = arg(&args, "--chain-hold-max") {
            p.chain_hold_max_s = t.parse().unwrap();
        }
        // CONTRACT 22.1: with `join_chain` (the default since I2) a connector is never dropped
        // for the length of the lane it meets; without it, as before I2.
        cfg.net.lot_min_lane_m = if p.join_chain { 0.0 } else { 15.0 };
        eprintln!(
            "K6 switches: merge_exact {} join_chain {} start_as_given {} chain_calls_all {} join_room {} lot_min_lane_m {}",
            p.merge_exact,
            p.join_chain,
            p.start_as_given,
            p.chain_calls_all,
            p.join_room,
            cfg.net.lot_min_lane_m
        );
        let mut core = Core::with_params(cfg, p, r);
        // Speed C2 (`--pin-workers`): each of the step's workers on a physical core of its own
        // (the bits are the same).
        if args.iter().any(|a| a == "--pin-workers") {
            let held = core.pin_workers();
            let pi = core.pin_info();
            eprintln!(
                "pin-workers: {held} of {} workers held to a core each; l3 {} MB ({} domains), {} cores, domain mask {:#x}, worker mask {:#x}",
                threads - 1,
                pi.l3_bytes >> 20,
                pi.domains,
                pi.domain_cores,
                pi.domain_mask,
                pi.worker_mask
            );
        }
        // The embedded day's rung 5: the least seconds between two releases onto one exit
        // curve (the core's 2 s; the mock host puts at most one vehicle per curve per frame).
        if let Some(h) = arg(&args, "--release-headway") {
            core.release.headway_s = h.parse().unwrap();
        }
        // K17 (`--dump-groups FILE`, no run): per destination id and seat group, the node the
        // step sends its arrivals to (a lot building's: its entry's join), and whether that is
        // a lot entry; then the bench exits.
        // K17 (`--dump-crossings FILE`, no run): per crossing its lane's length and its zones.
        if let Some(f) = arg(&args, "--dump-crossings") {
            use std::io::Write as _;
            let mut cfg2 = core.cfg.net;
            cfg2.cross_left = true;
            let n = traffic_core::net::Net::build(net, &cfg2);
            let mut w =
                std::io::BufWriter::new(std::fs::File::create(&f).expect("--dump-crossings"));
            writeln!(w, "crossing,building,far_segment,far_dir,far_off,length,v_cap,zone_segment,zone_dir,zone_lane,lane_in,lane_out,cross_in,cross_out,right_m,right_at,turn_deg").unwrap();
            for (k, c) in n.crossings.iter().enumerate() {
                let ln = &n.lanes[c.lane as usize];
                // How far the curve swings to the right of its own lane's centre line (m; 0
                // when it never does), and where along the curve.
                let lf = n.lane_of(c.far_node, 0);
                let (mut right, mut right_at) = (0.0f32, 0.0f32);
                let mut s = 0.0f32;
                while s <= ln.length {
                    let (q, _) = n.point_at(c.lane, s);
                    let (qk, hk) = n.point_at(lf, n.nearest_s(lf, q));
                    #[allow(clippy::disallowed_methods)]
                    let (sn, cs) = hk.sin_cos();
                    let lat = cs * (q[1] - qk[1]) - sn * (q[0] - qk[0]);
                    if -lat > right {
                        right = -lat;
                        right_at = s;
                    }
                    s += 0.25;
                }
                // The turn from the curve's start to its end, degrees to the left.
                let h0 = n.point_at(c.lane, 0.0).1;
                let h1 = n.point_at(c.lane, ln.length).1;
                let mut turn = (h1 - h0).to_degrees();
                while turn > 180.0 {
                    turn -= 360.0;
                }
                while turn <= -180.0 {
                    turn += 360.0;
                }
                let b = n.building_id_of[n.lot_lanes[c.entry as usize].building as usize];
                for z in &n.crossed[c.cl_off as usize..(c.cl_off + c.cl_len) as usize] {
                    let zl = &n.lanes[z.lane as usize];
                    writeln!(
                        w,
                        "{k},{b},{},{},{:.2},{:.2},{:.2},{},{},{},{:.2},{:.2},{:.2},{:.2},{right:.2},{right_at:.2},{turn:.0}",
                        n.segment_ids[c.far_node as usize / 2],
                        c.far_node % 2,
                        c.far_off,
                        ln.length,
                        ln.v_cap,
                        n.segment_ids[zl.node as usize / 2],
                        zl.node % 2,
                        zl.lane_no,
                        z.lane_in,
                        z.lane_out,
                        z.cross_in,
                        z.cross_out
                    )
                    .unwrap();
                }
            }
            return;
        }
        if let Some(f) = arg(&args, "--dump-groups") {
            use std::io::Write as _;
            let n = traffic_core::net::Net::build(net, &core.cfg.net);
            let mut w = std::io::BufWriter::new(std::fs::File::create(&f).expect("--dump-groups"));
            writeln!(w, "destination_id,group,building,curb_segment,either,lot_entry,node_segment,node_direction,node2_segment,node2_direction").unwrap();
            let sd = |x: u32| {
                if x == u32::MAX {
                    (String::new(), "")
                } else {
                    let (s, d) = Flows::seg_dir(&n, x);
                    (s.to_string(), d)
                }
            };
            for d in &net.destinations {
                for &g in &d.seat_groups {
                    let sg = &net.seat_groups[g as usize];
                    let (ns, nd) = sd(n.group_node[g as usize]);
                    let (n2s, n2d) = sd(n.group_node2.get(g as usize).copied().unwrap_or(u32::MAX));
                    writeln!(
                        w,
                        "{},{g},{},{},{},{},{ns},{nd},{n2s},{n2d}",
                        d.id.0,
                        sg.building.0,
                        sg.curb.segment.0,
                        u8::from(sg.either_direction),
                        u8::from(n.group_entry[g as usize] != u32::MAX)
                    )
                    .unwrap();
                }
            }
            w.flush().unwrap();
            eprintln!("DUMPGROUPS {f}");
            std::process::exit(0);
        }
        if args.iter().any(|a| a == "--flows") {
            // K9: every entry onto a road lane, read and cleared at each frame.
            core.enable_entry_log(1 << 16);
        }
        eprintln!(
            "K7 switches: stand_law {} join_turn {}; stand_clear_m {:.4}; K8: stop_short_lane {} turn_first_tick {}",
            core.p.stand_law, core.p.join_turn, core.p.stand_clear_m, core.p.stop_short_lane, core.p.turn_first_tick
        );
        // `--tally`: the core's hard-brake causes and released entries (diagnostics).
        core.hard_tally_on = args.iter().any(|a| a == "--tally");
        // S10's measures: greens at the actuated maximum; `--watch-junction ID` logs its greens.
        if rules == SignalKind::Actuated {
            core.sig_tally_max_s = timing.max_green_s;
        }
        if let Some(j) = arg(&args, "--watch-junction") {
            core.watch_junction_id = j.parse().unwrap();
            core.watch_log.reserve(4096);
        }
        // S9 (`--s9-audit FROM,TO`, simulated seconds): the step's refusals of standing heads
        // for a held conflict, printed (`S9` lines).
        if let Some(w) = arg(&args, "--s9-audit") {
            let (a, b) = w.split_once(',').expect("--s9-audit FROM,TO");
            core.s9_window = (a.parse().unwrap(), b.parse().unwrap());
        }
        // `--speed-audit PATH` (F1, CONTRACT 24.2): the drops beyond the type's braking by
        // cause and the free vehicles' gain, as counts to PATH and as tables in the report.
        let audit_path = arg(&args, "--speed-audit");
        if audit_path.is_some() {
            core.enable_speed_audit();
        }
        // `--classes PATH` (E10 step 1): the classes of the vehicle-ticks, to PATH.
        let classes_path = arg(&args, "--classes");
        // `--lanes PATH` (L1 point 1, CONTRACT 27.4): the use of lanes, to PATH.
        let lanes_path = arg(&args, "--lanes");
        if lanes_path.is_some() {
            core.enable_lanes();
        }
        // `--lane-plan PATH` (L1, CONTRACT 27.5 as a table): the movements each approach lane
        // may make, from `tools/lanes_plan.py`'s plan.json.
        if let Some(p) = arg(&args, "--lane-plan") {
            core.lane_plan = Some(load_lane_plan(&p));
        }
        if classes_path.is_some() {
            core.enable_classes();
        }
        // `--ask-audit PREFIX` (L2, CONTRACT 0.62 item 2): every ask of 27.10, tick by tick.
        let ask_audit = arg(&args, "--ask-audit").map(|prefix| {
            let a = std::sync::Arc::new(std::sync::Mutex::new(AskAudit {
                prefix,
                trace: arg(&args, "--ask-trace")
                    .map(|t| t.split(',').map(|x| x.parse().unwrap()).collect())
                    .unwrap_or_default(),
                entry: Vec::new(),
                open: Vec::new(),
                open_slots: Vec::new(),
                rows: String::new(),
                trace_rows: String::new(),
                let_in: Vec::new(),
                ins: 0,
                ins_behind_in: 0,
            }));
            a
        });
        let trip_audit = arg(&args, "--trip-audit").map(|path| {
            std::sync::Arc::new(std::sync::Mutex::new(TripAudit {
                path,
                open: Vec::new(),
                rows: String::new(),
                next_s: 0.0,
            }))
        });
        let ov_ticks = args
            .iter()
            .any(|a| a == "--ov-ticks")
            .then(|| std::sync::Arc::new(std::sync::Mutex::new(OvTick::default())));
        if ask_audit.is_some() || trip_audit.is_some() || ov_ticks.is_some() {
            let (ha, ht, ho) = (ask_audit.clone(), trip_audit.clone(), ov_ticks.clone());
            core.tick_hook = Some(Box::new(move |c: &Core| {
                if let Some(h) = &ho {
                    h.lock().unwrap().tick(c);
                }
                if let Some(h) = &ha {
                    h.lock().unwrap().tick(c);
                }
                if let Some(h) = &ht {
                    h.lock().unwrap().tick(c);
                }
            }));
        }
        // S10's lock (`--serve-watch FROM:DIR:TO,...`, dataset segment ids, DIR a_to_b or
        // b_to_a): per green of FROM's approach, whether a head wanting TO stood at its line
        // at the green's start, and whether a vehicle went from FROM toward TO during it.
        if let Some(w) = arg(&args, "--serve-watch") {
            let mut watches = Vec::new();
            for item in w.split(',').filter(|x| !x.is_empty()) {
                let f: Vec<&str> = item.split(':').collect();
                assert_eq!(f.len(), 3, "--serve-watch FROM:DIR:TO");
                let dir = match f[1] {
                    "a_to_b" => 0u8,
                    "b_to_a" => 1,
                    d => panic!("--serve-watch: direction {d}"),
                };
                watches.push(ServeWatch {
                    name: item.to_string(),
                    ids: (f[0].parse().unwrap(), dir, f[2].parse().unwrap()),
                    node: u32::MAX,
                    ..ServeWatch::default()
                });
            }
            let mut prev = core.tick_hook.take();
            let mut ws = ServeWatches(watches);
            core.tick_hook = Some(Box::new(move |c: &Core| {
                if let Some(h) = prev.as_mut() {
                    h(c);
                }
                for w in &mut ws.0 {
                    w.tick(c);
                }
            }));
        }
        // `--red-watch-out FILE` (a measure): the time a head stood at a red line, and the
        // segment directions of `--full-watch SEG:DIR,...` standing full.
        if let Some(path) = arg(&args, "--red-watch-out") {
            let mut rw = RedWatch::default();
            rw.out = path;
            rw.full_ids = arg(&args, "--full-watch")
                .unwrap_or_default()
                .split(',')
                .filter(|x| !x.is_empty())
                .map(|x| {
                    let (a, b) = x.split_once(':').expect("--full-watch SEG:DIR");
                    (a.parse().unwrap(), b.parse().unwrap())
                })
                .collect();
            let mut prev = core.tick_hook.take();
            core.tick_hook = Some(Box::new(move |c: &Core| {
                if let Some(h) = prev.as_mut() {
                    h(c);
                }
                rw.tick(c);
            }));
        }
        // `--road-watch` (a measure): `RoadWatch`.
        if args.iter().any(|a| a == "--road-watch") {
            let mut w = RoadWatch::new(net, &shut_types);
            let mut prev = core.tick_hook.take();
            core.tick_hook = Some(Box::new(move |c: &Core| {
                if let Some(h) = prev.as_mut() {
                    h(c);
                }
                w.tick(c);
            }));
        }
        // `--box-stuck-out FILE` (a measure): every stand in a box without room beyond.
        if let Some(path) = arg(&args, "--box-stuck-out") {
            let mut bw = BoxWatch::default();
            bw.out = path;
            let mut prev = core.tick_hook.take();
            core.tick_hook = Some(Box::new(move |c: &Core| {
                if let Some(h) = prev.as_mut() {
                    h(c);
                }
                bw.tick(c);
            }));
        }
        // `--green-stop-out FILE` (a measure): who stands on a green and why.
        if let Some(out) = arg(&args, "--green-stop-out") {
            let mut gs = GreenStop::default();
            gs.out = out;
            let mut prev = core.tick_hook.take();
            core.tick_hook = Some(Box::new(move |c: &Core| {
                if let Some(h) = prev.as_mut() {
                    h(c);
                }
                gs.tick(c);
            }));
        }
        // `--green-watch J,...` (a measure): every green of these junctions, written
        // to `--green-watch-out FILE`.
        if let Some(w) = arg(&args, "--green-watch") {
            let mut gw = GreenWatch::default();
            gw.out = arg(&args, "--green-watch-out").unwrap_or_else(|| "green_watch.csv".into());
            gw.ids = w
                .split(',')
                .filter(|x| !x.is_empty())
                .map(|x| x.parse().unwrap())
                .collect();
            let mut prev = core.tick_hook.take();
            core.tick_hook = Some(Box::new(move |c: &Core| {
                if let Some(h) = prev.as_mut() {
                    h(c);
                }
                gw.tick(c);
            }));
        }
        // `--head-watch SEG:DIR,...` (a measure): the heads at green, the greens and
        // the boxes of `--box-watch J,...`, written to `--head-watch-out FILE`.
        if let Some(w) = arg(&args, "--head-watch") {
            let ids = w
                .split(',')
                .filter(|x| !x.is_empty())
                .map(|x| {
                    let (a, b) = x.split_once(':').expect("--head-watch SEG:DIR");
                    (a.parse().unwrap(), b.parse().unwrap())
                })
                .collect();
            let box_ids = arg(&args, "--box-watch")
                .unwrap_or_default()
                .split(',')
                .filter(|x| !x.is_empty())
                .map(|x| x.parse().unwrap())
                .collect();
            let mut hw = HeadWatch {
                out: arg(&args, "--head-watch-out").unwrap_or_else(|| "head_watch.csv".into()),
                tick_s: tick,
                ids,
                box_ids,
                ready: false,
                lanes_n: Vec::new(),
                nodes: Vec::new(),
                box_lanes: Vec::new(),
                green: Vec::new(),
                on: Vec::new(),
                in_box: Vec::new(),
                ap: Vec::new(),
                bx: Vec::new(),
                holders: Vec::new(),
                crun: Vec::new(),
                runs: Vec::new(),
            };
            let mut prev = core.tick_hook.take();
            core.tick_hook = Some(Box::new(move |c: &Core| {
                if let Some(h) = prev.as_mut() {
                    h(c);
                }
                hw.tick(c);
            }));
        }
        // `--trip-ticks TRIP:FROM:TO,...` (diagnostics): `Core::debug_trip` at every tick from
        // FROM to TO (the core's tick count), through the tick hook.
        if let Some(w) = arg(&args, "--trip-ticks") {
            let mut tt: Vec<(u32, u64, u64)> = Vec::new();
            for item in w.split(',').filter(|x| !x.is_empty()) {
                let f: Vec<u64> = item.split(':').map(|x| x.parse().unwrap()).collect();
                assert_eq!(f.len(), 3, "--trip-ticks TRIP:FROM:TO");
                tt.push((f[0] as u32, f[1], f[2]));
            }
            let mut prev = core.tick_hook.take();
            core.tick_hook = Some(Box::new(move |c: &Core| {
                if let Some(h) = prev.as_mut() {
                    h(c);
                }
                for &(trip, from, to) in &tt {
                    if (from..=to).contains(&c.ticks) {
                        for l in c.debug_trip(trip).lines() {
                            eprintln!("TT {trip} {} {l}", c.ticks);
                        }
                    }
                }
            }));
        }
        // `--three-hours`: the first three hours of the window and the whole run, one tally
        // with the mock host's (`e1/three_hours.rs`).
        let three = args.iter().any(|a| a == "--three-hours").then(|| {
            let legs: Vec<usize> = net.junctions.iter().map(|j| j.legs.len()).collect();
            let w0 = day.window_s.0;
            let mut th = three_hours::ThreeHours::new(
                (w0, w0 + 3.0 * 3600.0),
                day.script.trips.len(),
                &legs,
            );
            // The host's scorecard: each trip's creation, by trip id.
            for (i, tr) in day.script.trips.iter().enumerate() {
                if let Some(x) = th.card.created_s.get_mut(tr.trip.0 as usize) {
                    *x = day.script.created_at[i].as_secs_f64();
                }
            }
            // `--trace-at T1,T2,...` (day seconds): the heads on segment 132 inbound, traced.
            th.trace_at = arg(&args, "--trace-at").map_or(Vec::new(), |x| {
                x.split(',').map(|y| y.parse().unwrap()).collect()
            });
            // `--watch-132 FROM,TO` (day seconds): segment 132's lanes watched (`WATCH`).
            if let Some(w) = arg(&args, "--watch-132") {
                let (x, y) = w.split_once(',').expect("--watch-132 FROM,TO");
                th.watch = Some(three_hours::LaneWatch::new((
                    x.parse().unwrap(),
                    y.parse().unwrap(),
                )));
            }
            std::sync::Arc::new(std::sync::Mutex::new(th))
        });
        if let Some(th) = three.clone() {
            let mut prev = core.tick_hook.take();
            core.tick_hook = Some(Box::new(move |c: &Core| {
                if let Some(h) = prev.as_mut() {
                    h(c);
                }
                th.lock().unwrap().tick(c);
            }));
        }
        let sample_path = arg(&args, "--short-sample");
        if sample_path.is_some() {
            core.enable_delivery_trace(day.script.trips.len());
        }
        // CONTRACT 15.4: a replay's seat drops take no seat from a vehicle on its way
        // (`--no-replay-seats` disables this for live-host seat-churn parity).
        core.p.replay_seats = !args.iter().any(|a| a == "--no-replay-seats");
        // Route pacing: plan jobs a tick at most with the flow pack (`Core::plan_pace`,
        // default `FLOW_PLAN_PACE`; 0 off).
        if let Some(t) = arg(&args, "--plan-pace") {
            core.plan_pace = t.parse().unwrap();
        }
        // The lane-flow rules in force (`traffic_core::lane_flow`'s bits; 0: v1.0's behaviour).
        if let Some(t) = arg(&args, "--lane-flow") {
            core.lane_flow = t.parse().unwrap();
        }
        core.p.vstop_time_rechoose = vstop_time;
        // `--loose N` (J4b): 0 the lights and the following law only; 1 + the room test
        // beyond the exit (with the chaining over short exit lanes); 2 + conflicts and gaps
        // at signals; 3 + conflicts and gaps at yields, stops and merges (= every default).
        if let Some(n) = arg(&args, "--loose") {
            let n: u8 = n.parse().expect("--loose 0..3");
            core.p.rule_room = n >= 1;
            core.p.rule_conflicts_signal = n >= 2;
            core.p.rule_conflicts_other = n >= 3;
            eprintln!(
                "LOOSE {} row {n}: room {} conflicts at signals {} conflicts elsewhere {}",
                day.name,
                core.p.rule_room,
                core.p.rule_conflicts_signal,
                core.p.rule_conflicts_other
            );
        }
        // `--short-exit M`: trips that enter a box toward an exit lane shorter than M metres.
        // `--road-cut-trips`: the 27.8 re-plans, drained every frame by the road cut.
        if args.iter().any(|a| a == "--road-cut-trips") {
            core.enable_route_trace(1 << 20);
        }
        if args.iter().any(|a| a == "--chains") {
            // Drained every frame by the chains (the kerbs passed and refused).
            core.enable_route_trace(1 << 20);
        }
        let short_exit: Option<f32> = arg(&args, "--short-exit").map(|m| m.parse().unwrap());
        if let Some(m) = short_exit {
            core.enable_short_exit_trace(day.script.trips.len(), m);
        }
        let w = Instant::now();
        let mut trips = Trips::new(day.script.trips.len());
        // The core's own lane lengths: past_lane_end (CONTRACT 27.13 (c)) is checked.
        let mut checker = Checker::new(traffic_bench::checks::CheckParams {
            lane_ends: true,
            ..Default::default()
        });
        let mut red = RedCrossings::default();
        let mut hb = HardBrakes::default();
        // `--trace T:A,B;T2:C`: the core's view of trips A and B at every frame within 24 s
        // before simulated second T (diagnostics).
        let trace: Vec<(f64, Vec<u32>)> = arg(&args, "--trace").map_or(Vec::new(), |s| {
            s.split(';')
                .filter_map(|x| {
                    let (t, ts) = x.split_once(':')?;
                    Some((
                        t.parse().ok()?,
                        ts.split(',').filter_map(|y| y.parse().ok()).collect(),
                    ))
                })
                .collect()
        });
        // K6: the short exit lanes, and the signals' hourly cycles, splits and coupled pairs.
        if args.iter().any(|a| a == "--sigstats") {
            K4TOP.store(30, std::sync::atomic::Ordering::Relaxed);
        }
        let sigs = args.iter().any(|a| a == "--sigstats").then(|| {
            let mut l: Vec<f32> = day
                .script
                .trips
                .iter()
                .map(|t| t.vehicle.length_m)
                .collect();
            l.sort_by(f32::total_cmp);
            (l[0], l[l.len() / 2], l[l.len() - 1])
        });
        let mut spy = Spy {
            cycle_origin: arg(&args, "--cycle-origin").map(|x| {
                assert!(
                    arg(&args, "--rules").as_deref() == Some("recorded"),
                    "--cycle-origin needs --rules recorded"
                );
                x.parse().unwrap()
            }),
            trace,
            ovl: OvTrace::default(),
            sigs,
            sigstats: None,
            flows: arg(&args, "--flows").map(|p| Flows::new(&p, arg(&args, "--route-probe"))),
            follow: arg(&args, "--follow").map(|b| Follow::new(&b)),
            sigshare: arg(&args, "--sigshare").map(|j| SigShare::new(j.parse().unwrap())),
            viz: arg(&args, "--viz").map(|f| {
                assert!(
                    args.iter().any(|a| a == "--chains") && args.iter().any(|a| a == "--walker2"),
                    "--viz needs --chains --walker2 (the walker names what a vehicle waits for)"
                );
                let window = arg(&args, "--viz-window").map_or((0.0, f64::INFINITY), |w| {
                    let (a, b) = w.split_once(',').expect("--viz-window FROM,TO");
                    (a.parse().unwrap(), b.parse().unwrap())
                });
                let stride: u64 = arg(&args, "--viz-stride").map_or(1, |n| n.parse().unwrap());
                VizRun::new(
                    &f,
                    net,
                    &dir,
                    viz::VizHeader {
                        dataset_version: dir
                            .file_name()
                            .map(|x| x.to_string_lossy().trim_start_matches("data-").to_string())
                            .unwrap_or_default(),
                        day: day.name.clone(),
                        seed: arg(&args, "--seed").map_or(1, |x| x.parse().unwrap()),
                        tick_s: tick,
                        sim_frame_s: 0.0,
                        frame_stride: stride as u32,
                        start_time_s: 0.0,
                        chunk_target_s: 3600.0,
                        gzip: true,
                        signal_junctions: Vec::new(),
                        crossings: Vec::new(),
                        notes: VIZ_NOTES.to_string(),
                    },
                    stride,
                    window,
                )
            }),
            probe: arg(&args, "--lane-probe").map(|s| LaneProbe::parse(&s)),
            left_heads: args
                .iter()
                .any(|a| a == "--left-heads")
                .then(LeftHeads::default),
            census: arg(&args, "--lane-census").map(|l| LaneCensus {
                lane: l.parse().unwrap(),
                ..LaneCensus::default()
            }),
            core: &mut core,
            a: Anatomy {
                start,
                chains: Chains {
                    on: args.iter().any(|a| a == "--chains"),
                    top_n: arg(&args, "--chains-top").map_or(15, |n| n.parse().unwrap()),
                    breaker: args.iter().any(|a| a == "--breaker"),
                    k4: args.iter().any(|a| a == "--k4"),
                    k4_stop: arg(&args, "--k4-stop").map(|h| h.parse().unwrap()),
                    ..Chains::default()
                },
                cut: RoadCut {
                    on: arg(&args, "--road-cut").is_some(),
                    prefix: arg(&args, "--road-cut").unwrap_or_default(),
                    per_trip: args.iter().any(|a| a == "--road-cut-trips"),
                    ..RoadCut::default()
                },
                ..Anatomy::default()
            },
            hashes: (0, 0),
            checkpoints: Vec::new(),
            watch: arg(&args, "--watch").map(|w| {
                let x: Vec<&str> = w.split(',').collect();
                (
                    x[0].parse().unwrap(),
                    x[1].parse().unwrap(),
                    x[2].parse().unwrap(),
                )
            }),
            watch_full: args.iter().any(|a| a == "--watch-full"),
            sig_watch: arg(&args, "--sig-watch").map(|w| {
                let x: Vec<&str> = w.split(',').collect();
                (
                    x[0].parse().unwrap(),
                    x[1].parse().unwrap(),
                    x[2].parse().unwrap(),
                    x[3].parse().unwrap(),
                )
            }),
            step_ns: Vec::with_capacity(if timing_out.is_some() { 200_000 } else { 0 }),
            phases: Vec::with_capacity(if timing_out.is_some() { 200_000 } else { 0 }),
            frame_jobs: Vec::with_capacity(if timing_out.is_some() { 200_000 } else { 0 }),
            plans_wait: (0, 0, 0),
        };
        // `--timing FILE`: the step's own cost only. No tick observer runs (so the driver
        // calls the plain step), the core's call is timed inside `Spy`, and one row per day
        // is appended to FILE.
        if let Some(tp) = &timing_out {
            let mut fc = FrameCensus::default();
            run(&mut spy, &sc, &RunOpts::new(schedule), &mut [&mut fc]);
            let row = timing_row(&day.name, &timing_label, threads, &spy.step_ns, &fc, start);
            eprintln!("{row}");
            use std::io::Write as _;
            let mut f = std::fs::OpenOptions::new()
                .create(true)
                .append(true)
                .open(tp)
                .expect("open the timing file");
            writeln!(f, "{row}").unwrap();
            let table = phase_table(&spy.step_ns, &spy.phases, &fc, start);
            eprintln!("{table}");
            std::fs::write(format!("{tp}.phases.md"), table).expect("write the phase table");
            // Every timed call: the time, vehicles, the call's and its phases' ns, jobs run.
            let mut csv = String::from(
                "now_s,vehicles,jobs,ticks,call_ns,total_ns,routing_ns,refresh_ns,turns_ns,following_ns,commit_ns,lists_ns,junctions_ns,signals_ns,poses_ns,route_worst_tick_ns",
            );
            for name in traffic_core::FINE_NAMES {
                csv.push_str(&format!(",{}", name.replace([':', ' ', '+', ','], "_")));
            }
            csv.push('\n');
            let n = spy.step_ns.len().min(spy.phases.len()).min(fc.now_s.len());
            for k in 0..n {
                let t = &spy.phases[k];
                csv.push_str(&format!(
                    "{:.0},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{}",
                    fc.now_s[k],
                    fc.vehicles[k],
                    spy.frame_jobs[k],
                    t.ticks,
                    spy.step_ns[k],
                    t.total_ns,
                    t.routing_ns,
                    t.refresh_ns,
                    t.turns_ns,
                    t.following_ns,
                    t.commit_ns,
                    t.lists_ns,
                    t.junctions_ns,
                    t.signals_ns,
                    t.poses_ns,
                    t.route_worst_tick_ns
                ));
                for f in t.fine_ns {
                    csv.push_str(&format!(",{f}"));
                }
                csv.push('\n');
            }
            std::fs::write(format!("{tp}.frames.csv"), csv).expect("write the frames");
            let ps = spy.core.pace;
            eprintln!(
                "PACE pace {} lead {} s: ticks capped {}, asks held {}; served (origin / lot / road) {:?}, waited {:?}, wait max ticks {:?}, held in a row max ticks {:?}",
                spy.core.plan_pace,
                traffic_core::PLAN_PACE_LEAD_S,
                ps.ticks_capped,
                ps.held,
                ps.served,
                ps.waited,
                ps.wait_max,
                ps.held_max
            );
            continue;
        }
        let res = if safety {
            run(
                &mut spy,
                &sc,
                &RunOpts::new(schedule),
                &mut [&mut trips, &mut checker, &mut red, &mut hb],
            )
        } else {
            run(
                &mut spy,
                &sc,
                &RunOpts::new(schedule),
                &mut [&mut trips, &mut checker],
            )
        };
        if let Some(s) = &mut spy.sigstats {
            s.finish(spy.core);
        }
        if let Some(a) = &ask_audit {
            a.lock().unwrap().finish();
        }
        if let Some(o) = &ov_ticks {
            o.lock().unwrap().finish(&day.name);
        }
        if let Some(a) = &trip_audit {
            a.lock()
                .unwrap()
                .finish(spy.core, spy.core.now().as_secs_f64());
        }
        if let Some(s) = &spy.census {
            s.finish();
        }
        if let Some(s) = &mut spy.left_heads {
            s.finish(spy.core, day.name.as_str());
        }
        if let Some(p) = &spy.probe {
            eprint!("{}", p.report());
        }
        if let Some(f) = &spy.follow {
            f.finish();
        }
        if let Some(s) = &spy.sigshare {
            s.finish();
        }
        if let Some(z) = spy.viz.take() {
            z.finish();
        }
        {
            // K14 (CONTRACT 26.4): the planner's work, and the jobs searched again under the
            // chosen id's own road types.
            let r = spy.core.route_stats();
            eprintln!(
                "K14R {}: plan jobs {}, work {} (mean {:.0}, most {}); searched again under the chosen id's set {} ({:.2} %), those jobs' work {}; ids left out (fell back) {}",
                day.name,
                r.jobs,
                r.job_work,
                r.job_work as f64 / r.jobs.max(1) as f64,
                r.job_work_max,
                r.remask_jobs,
                100.0 * r.remask_jobs as f64 / r.jobs.max(1) as f64,
                r.remask_work,
                r.fallbacks
            );
            // K14 (CONTRACT 26.1): what the core moved off the segments closed to vehicles.
            let m = &spy.core.net.admit_moves;
            if !m.is_empty() {
                let mut line = String::new();
                for (k, name) in [
                    "seat groups' kerb points moved",
                    "buildings' kerb points moved",
                    "lot connector road points moved",
                    "lot connectors left out (the lot has another)",
                ]
                .iter()
                .enumerate()
                {
                    let mut d: Vec<f32> = m
                        .iter()
                        .filter(|x| x.0 as usize == k)
                        .map(|x| x.2)
                        .collect();
                    d.sort_by(f32::total_cmp);
                    let q = |f: f64| {
                        d.get(((d.len() as f64 - 1.0) * f).round() as usize)
                            .copied()
                    };
                    let _ = write!(line, "; {name} {}", d.len());
                    if k < 3 && !d.is_empty() {
                        let _ = write!(
                            line,
                            " (m: p50 {:.0}, p90 {:.0}, max {:.0})",
                            q(0.5).unwrap_or(0.0),
                            q(0.9).unwrap_or(0.0),
                            q(1.0).unwrap_or(0.0)
                        );
                    }
                }
                eprintln!("K14M {}{line}", day.name);
            }
        }
        eprintln!(
            "OVLSUM {} lane overlaps by the core's lists: {} pair-frames, {} pairs",
            day.name, spy.ovl.pair_frames, spy.ovl.pairs
        );
        if hashes {
            eprintln!(
                "HASHES {} {label} threads {threads} frames {}: {} ticks, digest {:016x}",
                day.name,
                schedule.name(),
                spy.hashes.0,
                spy.hashes.1
            );
            for (t, h) in &spy.checkpoints {
                eprintln!("CHECKPOINT {} tick {t} {h:016x}", day.name);
            }
        }
        {
            // E10: the constants counted per tick, not per second (one insertion per lane per
            // tick; `plan_budget` jobs per tick): how often they bind.
            let lt = spy.core.launch_tally;
            eprintln!(
                "E10T per tick: launches refused by one insertion per lane a tick {} of {} tests; plan jobs left waiting at a frame's last tick: {} of {} frames, at most {} (budget {})",
                lt.why[0][traffic_core::launch_why::LIMIT] + lt.why[1][traffic_core::launch_why::LIMIT],
                lt.why.iter().flatten().sum::<u64>(),
                spy.plans_wait.0,
                spy.plans_wait.2,
                spy.plans_wait.1,
                spy.core.p.plan_budget
            );
            let ps = spy.core.pace;
            eprintln!(
                "PACE pace {} lead {} s: ticks capped {}, asks held {}; served (origin / lot / road) {:?}, waited {:?}, wait max ticks {:?}, held in a row max ticks {:?}",
                spy.core.plan_pace,
                traffic_core::PLAN_PACE_LEAD_S,
                ps.ticks_capped,
                ps.held,
                ps.served,
                ps.waited,
                ps.wait_max,
                ps.held_max
            );
        }
        eprintln!(
            "RING {}: ring_guard {}, refusals {}, refused vehicle-seconds {:.0}, re-plans with a movement left out {}",
            day.name,
            spy.core.p.ring_guard,
            spy.core.ring_refusals,
            spy.core.ring_refused_s,
            spy.core.ring_replan_skips
        );
        // CONTRACT 23.33 (0.95): in the full mode these should stay 0.
        eprintln!(
            "BEHIND {}: grants past a conflict held only by vehicles behind {}, on room promised to them {}",
            day.name, spy.core.behind_grants[0], spy.core.behind_grants[1]
        );
        {
            // CONTRACT 27.8: the heads that planned again at once, per junction and kind, and
            // the lanes where no movement had a way on (faults of the lane plan).
            let hr = &spy.core.head_replans;
            let sum = |k: usize| hr.iter().map(|c| u64::from(c[k])).sum::<u64>();
            let (a, b, r, gave, far) = (sum(0), sum(1), sum(2), sum(3), sum(4));
            let dead: Vec<(usize, u32)> = spy
                .core
                .head_dead
                .iter()
                .enumerate()
                .filter(|(_, &c)| c > 0)
                .map(|(l, &c)| (l, c))
                .collect();
            eprintln!(
                "HEAD278 {}: head_goes {}, way_on {}, re-plans at once {} (wrong lane {}, no way on {}; within 10 s of a plan {}), plans from the lane that reached no candidate {}, from beyond a short lane {}, junctions {}, lanes with no way on {}",
                day.name,
                spy.core.net.lane_use.head_goes,
                spy.core.net.lane_use.way_on,
                a + b,
                a,
                b,
                r,
                gave,
                far,
                hr.iter().filter(|c| c[0] + c[1] > 0).count(),
                dead.len()
            );
            let mut top: Vec<(usize, [u32; 5])> = hr
                .iter()
                .copied()
                .enumerate()
                .filter(|(_, c)| c[0] + c[1] > 0)
                .collect();
            top.sort_by_key(|&(j, c)| (std::cmp::Reverse(c[0] + c[1]), j));
            for (j, c) in top {
                eprintln!(
                    "HEAD278J {} junction {} wrong_lane {} no_way_on {} within_10s {} gave_up {}",
                    day.name, j, c[0], c[1], c[2], c[3]
                );
            }
            for (l, c) in dead {
                let ln = &spy.core.net.lanes[l];
                eprintln!(
                    "HEAD278DEAD {} lane {} junction {} node {} lane_no {} length {:.1} movements {} heads {}",
                    day.name,
                    l,
                    ln.junction,
                    ln.node,
                    ln.lane_no,
                    ln.length,
                    spy.core.net.movements_of_lane(l as u32).len(),
                    c
                );
                // Where the chain beyond ends: each movement's exit lane, and on.
                let net = &spy.core.net;
                let mut stack: Vec<(u32, String)> = vec![(l as u32, String::new())];
                while let Some((x, path)) = stack.pop() {
                    let movs = net.movements_of_lane(x);
                    if movs.is_empty() || path.matches("->").count() >= 4 {
                        if !path.is_empty() {
                            eprintln!("HEAD278CHAIN {} lane {l}{path} (ends)", day.name);
                        }
                        continue;
                    }
                    for &m in movs {
                        let to = net.movements[m as usize].to_lane;
                        let tl = &net.lanes[to as usize];
                        let step = format!(
                            "{path} -> m{m} -> lane {to} (seg {} {}, lane {}, {:.1} m, {} movements)",
                            tl.node / 2,
                            if tl.node.is_multiple_of(2) { "ab" } else { "ba" },
                            tl.lane_no,
                            tl.length,
                            net.movements_of_lane(to).len()
                        );
                        stack.push((to, step));
                    }
                }
            }
        }
        {
            // CONTRACT 27.10: asks begun, askers in, asks lapsed, per junction ahead.
            let ls = &spy.core.let_stats;
            let sum = |k: usize| ls.iter().map(|c| u64::from(c[k])).sum::<u64>();
            eprintln!(
                "LET2710 {}: let_over {}, asks {}, in {}, lapsed {}, junctions {}",
                day.name,
                spy.core.net.lane_use.let_over,
                sum(0),
                sum(1),
                sum(2),
                ls.iter().filter(|c| c[0] > 0).count()
            );
        }
        eprintln!(
            "JOIN1911 {}: join_give_back {}, give-backs behind a join {}, refusals in a join's tick with the join ahead {}",
            day.name,
            spy.core.p.join_give_back,
            spy.core.join_give_backs,
            spy.core.join_head_refusals
        );
        eprintln!(
            "K20 {}: lane_change_give_back {}, give-backs behind a lane change {}, holders behind a join that could not stop {}",
            day.name, spy.core.p.lane_change_give_back, spy.core.lc_give_backs, spy.core.join_kept
        );
        eprintln!(
            "STAND165 {}: standing_first {}, refusals {}, refused vehicle-seconds {:.0}",
            day.name,
            spy.core.p.standing_first,
            spy.core.standing_refusals,
            spy.core.standing_refused_s
        );
        if spy.core.p.join_chain {
            let t = spy.core.join_tally;
            eprintln!(
                "K5J joins into a lane too short to stand in: granted {} | refused: limit {} lane taken {} exit leader {} light {} conflict {} gap {} room {} chain {} no movement {}",
                t[0], t[1], t[2], t[3], t[4], t[5], t[6], t[7], t[8], t[9]
            );
            eprintln!(
                "K7T road requests refused for a join's turn: {}",
                spy.core.join_turn_refusals
            );
            eprintln!(
                "K7N joins with no movement out of their lane: tick-tests {}, plans from the lane {}; upstream rear holds given up {}",
                spy.core.join_no_move,
                spy.core.join_no_move_plans,
                spy.core.emb_stats().rear_up_evicted
            );
            let mut by: Vec<(u32, usize)> = spy
                .core
                .join_turn_lane
                .iter()
                .enumerate()
                .filter(|x| *x.1 > 0)
                .map(|(l, &n)| (n, l))
                .collect();
            by.sort_unstable_by(|a, b| b.cmp(a));
            for (n, l) in by.iter().take(10) {
                let ln = &spy.core.net.lanes[*l];
                eprintln!(
                    "K7T lane {l} ({:.2} m, node {}): refused {n} tick-tests, {:.0} head-seconds",
                    ln.length,
                    ln.node,
                    *n as f64 * spy.core.tick_s() as f64
                );
            }
        }
        if spy.a.chains.on {
            let h = spy.a.hours.len().saturating_sub(1);
            spy.a.chains.look(spy.core, h);
            let now = spy.core.output().now.as_secs_f64();
            spy.a.chains.lane_waits_end(spy.core, now);
            spy.a.chains.deliv = (spy.core.kerb_deliveries, spy.core.kerb_out_deliveries);
            eprintln!(
                "K2 {}: head-first refusals {}, grants given back behind a head {}, deliveries from the road {} (out of the kerb lane {})",
                day.name,
                spy.core.head_first_refusals,
                spy.core.behind_give_backs,
                spy.core.kerb_deliveries,
                spy.core.kerb_out_deliveries
            );
            let q = &spy.core.p;
            eprintln!(
                "K3 {}: exit_room_ahead {}, yield_lift_s {}, left_release {}",
                day.name, q.exit_room_ahead, q.yield_lift_s, q.left_release
            );
        }
        if spy.a.chains.breaker {
            eprintln!(
                "BREAKER {}: fired {}, grants under it {}",
                day.name, spy.a.chains.fired, spy.core.breaker_grants
            );
        }
        let anatomy = std::mem::take(&mut spy.a);
        if anatomy.cut.on {
            anatomy.cut.write(spy.core);
        }
        if let Some(m) = short_exit {
            let n = spy.core.short_exit_trace().iter().filter(|&&x| x).count();
            let mut lens: Vec<f32> = day
                .script
                .trips
                .iter()
                .map(|t| t.vehicle.length_m)
                .collect();
            lens.sort_by(|a, b| a.total_cmp(b));
            let net = &spy.core.net;
            let mut exits: Vec<u32> = net.movements.iter().map(|mv| mv.to_lane).collect();
            exits.sort_unstable();
            exits.dedup();
            let count = |x: f32| {
                exits
                    .iter()
                    .filter(|&&l| net.lanes[l as usize].length < x)
                    .count()
            };
            let med = lens[lens.len() / 2];
            let max = *lens.last().unwrap();
            eprintln!(
                "SHORTEXIT {}: exit lanes {}; shorter than the median vehicle {med:.2} m + s_queue {:.1} m: {}; than the longest {max:.2} m + s_queue: {}; than M = {m} m: {}; trips that entered a box toward one shorter than M: {n}",
                day.name,
                exits.len(),
                spy.core.p.s_queue,
                count(med + spy.core.p.s_queue),
                count(max + spy.core.p.s_queue),
                count(m),
            );
        }
        drop(spy);
        eprintln!(
            "{} {label}: {:.0} s wall, delivered {}, host errors {}",
            day.name,
            w.elapsed().as_secs_f64(),
            res.stats.delivered,
            res.host_errors
        );
        if args.iter().any(|a| a == "--diag") {
            // The vehicles standing on lot curves at the end, with the core's own view.
            let out = core.output();
            let now = out.now.as_secs_f64();
            for v in out.vehicles {
                if let Some(t0) = trips.lot_since.get(v.trip.0 as usize).copied().flatten() {
                    if v.state == tc::VehicleState::InLot && now - t0 > 1800.0 {
                        eprintln!(
                            "LONG {:?} {:?} {:?} {:.0} s",
                            v.trip,
                            v.place,
                            v.hold,
                            now - t0
                        );
                        let slot = out
                            .vehicles
                            .iter()
                            .position(|x| std::ptr::eq(x, v))
                            .unwrap();
                        let w = &core.veh[slot];
                        let n = &core.net;
                        let ll = n.lot_lanes[n.lanes[w.lane as usize].lot as usize];
                        let road = n.lane_of(ll.join_node, n.node_lanes[ll.join_node as usize] - 1);
                        eprintln!(
                            "   lot lane {} len {:.1}; joins node {} lane {} (len {:.1}) at {:.1}; incoming {:.1}; merge_front {:.1}",
                            w.lane, n.lanes[w.lane as usize].length, ll.join_node, road,
                            n.lanes[road as usize].length, ll.join_off,
                            core.lists.incoming[road as usize], core.lists.merge_front[road as usize]
                        );
                        for &x in core.lists.lane(road) {
                            let xv = &core.veh[x as usize];
                            if (xv.s - ll.join_off).abs() < 40.0 {
                                eprintln!(
                                    "     trip {} s {:.1} len {:.1} v {:.2} stand {:.0} hold {:?}",
                                    xv.trip.trip.0,
                                    xv.s,
                                    xv.trip.vehicle.length_m,
                                    xv.v,
                                    xv.stand_s,
                                    out.vehicles[x as usize].hold
                                );
                            }
                        }
                    }
                }
            }
            if let Some(l) = arg(&args, "--lane") {
                let l: u32 = l.parse().unwrap();
                let mut xs: Vec<u32> = core.lists.lane(l).to_vec();
                xs.sort_by(|a, b| core.veh[*b as usize].s.total_cmp(&core.veh[*a as usize].s));
                eprintln!(
                    "LANE {l} len {:.1} merge_front {:.1} incoming {:.1}",
                    core.net.lanes[l as usize].length,
                    core.lists.merge_front[l as usize],
                    core.lists.incoming[l as usize]
                );
                for (k, &x) in xs.iter().enumerate() {
                    let xv = &core.veh[x as usize];
                    eprintln!(
                        "   trip {} s {:.1} v {:.2} stand {:.0} phase {:?} hold {:?}",
                        xv.trip.trip.0,
                        xv.s,
                        xv.v,
                        xv.stand_s,
                        xv.phase,
                        out.vehicles[x as usize].hold
                    );
                    if k < 2 {
                        eprintln!("{}", core.debug_trip(xv.trip.trip.0));
                    }
                }
            }
            // The origins of the trips cancelled for no route, and their exits.
            let mut nr: HashMap<u32, u32> = HashMap::new();
            for (i, e) in trips.end.iter().enumerate() {
                if matches!(e, Some((_, 1))) {
                    *nr.entry(day.script.trips[i].origin.0).or_default() += 1;
                }
            }
            let mut nr: Vec<(u32, u32)> = nr.into_iter().collect();
            nr.sort_by_key(|&(b, k)| (std::cmp::Reverse(k), b));
            let n = &core.net;
            for &(b, k) in nr.iter().take(8) {
                let bi = n.building_index(b) as usize;
                let node = n.building_node[bi];
                let kl = n.lane_of(node, n.node_lanes[node as usize] - 1);
                eprintln!(
                    "NOROUTE building {b}: {k} cancelled; plans from node {node} at {:.1} (kerb lane {kl}, {} movements out)",
                    n.building_offset[bi],
                    n.movements_of_lane(kl).len()
                );
                {
                    let g = n.graph();
                    let mut sc =
                        traffic_core::rules::PlanScratch::new(g.node_count(), g.edge_count());
                    let src = traffic_core::rules::PlanSource {
                        node,
                        offset_m: n.building_offset[bi],
                        cost_s: 0.0,
                        first_edges: &[],
                        mask: u64::MAX,
                    };
                    let pl = &*core.rules.planner;
                    pl.search(&g, &core.costs, &mut sc, &src);
                    let ok = (0..g.node_count() as u32)
                        .filter(|&x| pl.arrival(&g, &core.costs, &mut sc, x, 0.0).is_finite())
                        .count();
                    let outs: Vec<String> = g
                        .out_edges(node)
                        .map(|e| {
                            format!(
                                "edge {e} to node {} cost {:.0}",
                                g.edge_to[e],
                                core.costs.aux[core.costs.edge_s.len() + e]
                            )
                        })
                        .collect();
                    let reached: Vec<bool> = (0..g.node_count() as u32)
                        .map(|x| pl.arrival(&g, &core.costs, &mut sc, x, 0.0).is_finite())
                        .collect();
                    for e in 0..g.edge_count() {
                        let (f, t) = (g.edge_from[e] as usize, g.edge_to[e] as usize);
                        if reached[f] && !reached[t] && g.node_lanes[t] > 0 {
                            let lanes: Vec<String> = (0..n.node_lanes[t])
                                .map(|k| {
                                    let l = n.lane_of(t as u32, k);
                                    format!("{}", core.lists.lane(l).len())
                                })
                                .collect();
                            eprintln!(
                                "   cut: edge {e} node {f} -> {t}: edge cost {:.0}, node cost {:.0}, vehicles per lane [{}]",
                                core.costs.aux[core.costs.edge_s.len() + e],
                                core.costs.node_s[t],
                                lanes.join(", ")
                            );
                        }
                    }
                    eprintln!(
                        "   planner now: {ok} of {} nodes reached; out: {}",
                        g.node_count(),
                        outs.join("; ")
                    );
                }
                for &e in &n.bld_exits[n.bld_exit_off[bi] as usize..n.bld_exit_off[bi + 1] as usize]
                {
                    let ll = n.lot_lanes[e as usize];
                    let road = n.lane_of(ll.join_node, n.node_lanes[ll.join_node as usize] - 1);
                    eprintln!(
                        "   exit lot {} curve {}: joins node {} lane {} (len {:.1}, {} movements out) at {:.1}",
                        ll.lot, ll.curve, ll.join_node, road, n.lanes[road as usize].length,
                        n.movements_of_lane(road).len(), ll.join_off
                    );
                }
            }
            let mut k = 0;
            for v in out.vehicles {
                if v.state == tc::VehicleState::InLot && v.speed_m_s < 0.05 {
                    k += 1;
                    eprintln!("{:?} {:?} {:?}", v.trip, v.place, v.hold);
                    if k <= 2 {
                        eprintln!("{}", core.debug_trip(v.trip.0));
                    }
                }
            }
        }
        report(&mut md, &label, day, net, &trips, &checker, (start, end_s));
        if let Some(th) = &three {
            let mut th = th.lock().unwrap();
            for (i, e) in trips.end.iter().enumerate() {
                if let Some((at, 0)) = *e {
                    th.delivered(at, i, day.same_segment[i]);
                }
            }
            let lines = th.lines();
            eprint!("{lines}");
            let _ = writeln!(
                md,
                "
```
{lines}```"
            );
        }
        k17_report(&mut md, &core, net, tick);
        k18_report(&mut md, &core);
        for x in &checker.cross_examples {
            eprintln!("CROSSOVERLAP {x}");
        }
        // `--k4`: per trip (left, first on a road, end, held at the end) and per origin
        // building (the launch test's outcomes), as CSV beside the report.
        if args.iter().any(|a| a == "--k4") {
            let mut s = String::from(
                "trip,row,origin,created_s,left_s,first_road_s,end_s,end_kind,waiting_hold,never_seen\n",
            );
            let f = |x: Option<f64>| x.map_or(String::new(), |x| format!("{x:.0}"));
            for i in 0..day.script.trips.len() {
                let (ea, ek) = trips.end[i].map_or((String::new(), String::new()), |(a, k)| {
                    (format!("{a:.0}"), k.to_string())
                });
                let wh = if trips.waiting[i] {
                    format!("{:?}", trips.wait_hold[i])
                } else {
                    String::new()
                };
                let _ = writeln!(
                    s,
                    "{i},{},{},{:.0},{},{},{ea},{ek},{wh},{}",
                    day.row[i],
                    day.script.trips[i].origin.0,
                    day.script.created_at[i].as_secs_f64(),
                    f(trips.left[i]),
                    f(trips.first_road[i]),
                    day.never_seen[i] as u8
                );
            }
            let base = out_path.with_extension("");
            std::fs::write(format!("{}.k4trips.csv", base.display()), s).expect("k4 trips");
            let mut ids = vec![u32::MAX; core.net.building_node.len()];
            for &(id, bi) in &core.net.building_ids {
                ids[bi as usize] = id;
            }
            let mut s = String::from("building,caller");
            for w in [
                "ok",
                "limit",
                "promises",
                "incoming",
                "ahead",
                "ahead_exit",
                "approaching",
            ] {
                let _ = write!(s, ",{w}");
            }
            s.push('\n');
            for (bi, t) in core.launch_by_building().iter().enumerate() {
                for (caller, row) in t.iter().enumerate() {
                    if row.iter().all(|&x| x == 0) {
                        continue;
                    }
                    let cells: Vec<String> = row.iter().map(|x| x.to_string()).collect();
                    let _ = writeln!(
                        s,
                        "{},{},{}",
                        ids[bi],
                        ["kerb", "join"][caller],
                        cells.join(",")
                    );
                }
            }
            std::fs::write(format!("{}.k4launch.csv", base.display()), s).expect("k4 launch");
        }
        if let Some(path) = &sample_path {
            short_sample(path, day, net, &core, &trips);
        }
        let out = core.output();
        let cs = core.choice_stats();
        let _ = writeln!(
            md,
            "Fresh seat choices: {} (first id {}, {:.1} %; a later id because the ids before had no \
             free seat by the host's count {}, all taken by this step's vehicles {}, other {}); \
             seats a replayed drop would have taken from vehicles on their way: {}.\n",
            cs.choices,
            cs.first,
            100.0 * cs.first as f64 / cs.choices.max(1) as f64,
            cs.later_host_none,
            cs.later_taken,
            cs.later_other,
            cs.replay_kept
        );
        let st = out.stats;
        if safety {
            let causes: Vec<String> = CAUSES
                .iter()
                .zip(hb.counts.iter())
                .map(|(n, k)| format!("{n} {k}"))
                .collect();
            let _ = writeln!(
                md,
                "Safety, every tick ({} ticks): crossings on red {} (committed before the change \
                 {}, could have stopped {}, turning green {}), on yellow {}; the step's own count of \
                 crossings on red {}; not counted there, released lefts in the all-red {} (the \
                 step's own count {}); right turns on red {} (the step's own count {}); committed entries after the green (20.4) {} (the step's own count {}); hard brakes (the bench) {}: {}; the step's own count {}; \
                 vehicle-ticks standing in a box without room beyond {} (counted only when what is ahead stands: {}); line clamps {}; deliveries from the road {}, out of the kerb lane {}.\n",
                red.ticks,
                red.on_red,
                red.on_red_committed,
                red.on_red_could_stop(),
                red.on_red_turning_green,
                red.on_yellow,
                st.red_crossings,
                red.released_all_red,
                st.released_all_red_entries,
                red.right_turns_on_red,
                st.right_turns_on_red,
                red.committed_after_green,
                st.committed_after_green_entries,
                hb.total(),
                causes.join(", "),
                st.hard_brakes,
                st.box_blocked_ticks,
                st.box_blocked_standing_ticks,
                st.line_clamps,
                core.kerb_deliveries,
                core.kerb_out_deliveries
            );
        }
        // CONTRACT 16.7 (b), (c).
        let _ = writeln!(
            md,
            "Rights at the yellow (16.7): stops needing more than the type's braking {} (above 1.1 times: {}; the largest factor {:.3}, bound {}); kept unable to stop within the bound or be over before the red {}.
",
            core.s13_stops[0],
            core.s13_stops[1],
            core.s13_max_factor,
            core.p.stop_brake_bound,
            core.s13_kept
        );
        for x in &core.s13_samples {
            eprintln!(
                "S13KEPT tick {} trip {} mov {} dist {:.2} v {:.3} factor {:.3}",
                x[0], x[1], x[2], x[3], x[4], x[5]
            );
        }
        {
            let t = core.sig_tally;
            let _ = writeln!(
                md,
                "Greens (S10, gap_queue {}): {} ended, mean {:.1} s, at the maximum {:.1} %, mean red per green {:.1} s.
",
                core.p.gap_queue,
                t[0],
                t[1] / t[0].max(1.0),
                100.0 * t[2] / t[0].max(1.0),
                t[3] / t[0].max(1.0)
            );
        }
        if core.watch_junction_id != u32::MAX {
            let w = &core.watch_log;
            for r in w {
                eprintln!(
                    "WATCH j {} g {} start {:.0} green {:.0} lefts_standing {} lefts_passed {}",
                    core.watch_junction_id, r[1], r[0], r[4], r[3], r[2]
                );
            }
            let four: Vec<_> = w.iter().filter(|r| r[3] >= 4.0).collect();
            let short = four.iter().filter(|r| r[2] < 2.0).count();
            let mean = w.iter().map(|r| r[2]).sum::<f32>() / (w.len().max(1) as f32);
            let _ = writeln!(
                md,
                "Watched junction {} (S10): {} greens, lefts passed per green {:.2}; greens with 4 or more lefts standing at their start {}, of them passing fewer than 2: {}.
",
                core.watch_junction_id,
                w.len(),
                mean,
                four.len(),
                short
            );
        }
        if core.p.nema_order != 0 {
            let (armed, hit) = core.nema_signals();
            let _ = writeln!(
                md,
                "NEMA 8-phase dual ring (N2, order {}, scope {}, min left {}): signals armed {}, signals that entered a protected sub-phase {}; signal-ticks dual left {}, arm 0 alone {}, arm 1 alone {}; sub-phase entries {}, anti-starvation drops {}, overlap grants {} (movement-ticks {}).\n",
                core.p.nema_order,
                core.p.nema_scope,
                core.p.nema_min_left,
                armed,
                hit,
                core.nema_stats[1],
                core.nema_stats[2],
                core.nema_stats[3],
                core.nema_stats[4],
                core.nema_stats[5],
                core.nema_stats[6],
                core.nema_stats[7]
            );
        }
        if core.p.left_green_end {
            let _ = writeln!(
                md,
                "Green's end for a starved left (25.2 a, T {} s, followers {}): head-ticks protected {}, requests refused {}, protected heads granted {}.\n",
                core.p.left_green_end_s,
                core.p.left_green_end_followers,
                core.left_end_stats[0],
                core.left_end_stats[1],
                core.left_end_stats[2]
            );
        }
        if core.p.signal_coupling {
            let pairs: Vec<String> = (0..core.sig_partner.len())
                .filter(|&k| core.sig_partner[k] != u32::MAX && (core.sig_partner[k] as usize) > k)
                .map(|k| {
                    let j = |x: usize| core.net.junction_ids[core.net.signals[x] as usize];
                    let t = core.sig_partner[k] as usize;
                    format!(
                        "junction {} (through group {}) with junction {} (through group {})",
                        j(k),
                        core.sig_through[k],
                        j(t),
                        core.sig_through[t]
                    )
                })
                .collect();
            let _ = writeln!(
                md,
                "Signal coupling (22.8): {} pair(s): {}; green ends held {} signal-ticks.
",
                pairs.len(),
                pairs.join("; "),
                core.couple_holds
            );
        }
        if core.p.chain_hold_max_s > 0.0 {
            let _ = writeln!(
                md,
                "Short-lane chain hold (20.4, max {:.1} s): green ends held {} signal-ticks, cap hits {}.
",
                core.p.chain_hold_max_s,
                core.chain_holds,
                core.chain_hold_cap_hits
            );
        }
        // The checker's lane overlaps (every frame), the first 64: frame, time, the vehicle
        // ahead's trip and the one behind, metres of overlap.
        for e in checker
            .examples
            .iter()
            .filter(|e| e.kind == traffic_bench::checks::Kind::LaneOverlap)
        {
            eprintln!(
                "LANEOVERLAP frame {} t {:.1} ahead {} behind {} overlap {:.2} m",
                e.frame,
                e.now.as_secs_f64(),
                e.trips.0,
                e.trips.1,
                e.amount
            );
        }
        // CONTRACT 27.13 (c): the checker's past_lane_end, the first 64 (frame, time, trip,
        // segment list, metres past the end); and its lane lengths against the core's.
        for e in &checker.past_end_examples {
            eprintln!(
                "PASTEND frame {} t {:.1} trip {} seg {} dir {} past {:.2} m",
                e.frame,
                e.now.as_secs_f64(),
                e.trips.0,
                e.trips.1 / 2,
                e.trips.1 % 2,
                e.amount
            );
        }
        {
            let ll = checker.lane_lengths();
            let (mut n, mut differ, mut worst) = (0u32, 0u32, 0.0f32);
            for r in &core.road_lane_lengths().roads {
                let i = r.segment as usize * 2 + r.direction.index();
                if let Some(x) = ll.get(i).and_then(|a| a.get(r.lane as usize)) {
                    n += 1;
                    if x.to_bits() != r.length_m.to_bits() {
                        differ += 1;
                        worst = worst.max((x - r.length_m).abs());
                    }
                }
            }
            eprintln!(
                "LANELEN {}: the checker's lane lengths against the core's: {n} lanes, {differ} differ, by at most {worst} m",
                day.name
            );
        }
        if core.hard_tally_on {
            for x in &core.red_samples {
                eprintln!("REDSAMPLE {x:?}");
            }
            for c in &red.examples {
                eprintln!("REDEX {c:?}");
            }
            eprintln!("LOTTALLY {:?}", core.lot_tally);
            for x in &core.lot_samples {
                eprintln!("LOTSAMPLE {x:?}");
            }
            for e in checker.box_examples() {
                eprintln!(
                    "OVERLAP frame {} t {:.1} trips {} {} amount {:.2}",
                    e.frame,
                    e.now.as_secs_f64(),
                    e.trips.0,
                    e.trips.1,
                    e.amount
                );
            }
            let _ = writeln!(
                md,
                "Core tallies (diagnostics): hard brakes by cause, rows why + 8 if clamped, 4                  columns each: {:?}; released entries (at the line: yellow, all-red, after,                  green; behind: the same; others on red): {:?}.
",
                &core.hard_tally[..],
                core.release_tally
            );
        }
        let _ = writeln!(
            md,
            "16.9 (a): releases given / released heads that gave their right back (not over before the crossing green): {:?}.\n",
            core.release_counts
        );
        let _ = writeln!(
            md,
            "23.35 (b): vehicle-ticks whose speed was zeroed (its move in one tick could not change its place): {}.\n",
            core.ulp_zeroed
        );
        if let Some(p) = &audit_path {
            md.push_str(&core.audit.report());
            std::fs::write(p, core.audit.dump()).expect("write --speed-audit");
        }
        if let Some(p) = &lanes_path {
            core.lanes_finish();
            let title = format!("{} seed {}", day.name, core.cfg.seed);
            std::fs::write(p, core.lanes_report(&title)).expect("write --lanes");
        }
        if let Some(p) = &classes_path {
            core.classes.finish();
            let title = format!("{} seed {}", day.name, core.cfg.seed);
            std::fs::write(p, core.classes.report(&title)).expect("write --classes");
        }
        anatomy_md(&mut md, &anatomy);
        chains_md(&mut md, &anatomy.chains);
    }
    if timing_out.is_some() {
        return;
    }
    std::fs::write(&out_path, md).expect("write the report");
    eprintln!("wrote {}", out_path.display());
}

/// `--timing`: per frame, the simulated time and the vehicles on the network after the call.
#[derive(Default)]
struct FrameCensus {
    now_s: Vec<f64>,
    vehicles: Vec<u32>,
}

impl Observer for FrameCensus {
    fn frame(&mut self, f: &Frame, out: &tc::StepOutput) {
        self.now_s.push(f.now.as_secs_f64());
        self.vehicles.push(out.census.vehicles);
    }
}

fn pct(ms: &mut [f64]) -> String {
    if ms.is_empty() {
        return "-".into();
    }
    ms.sort_by(|a, b| a.total_cmp(b));
    let q = |p: f64| ms[((ms.len() - 1) as f64 * p).round() as usize];
    format!("{:.2} / {:.2} / {:.2}", q(0.50), q(0.95), q(0.99))
}

/// `--timing`: per phase of the core's call (and per finer part, `PhaseTimes::fine_ns`), ms
/// per frame p50 / p95 / p99 / mean over the day's window, and the share of the call's mean.
fn phase_table(
    ns: &[u64],
    ph: &[traffic_core::PhaseTimes],
    fc: &FrameCensus,
    start: f64,
) -> String {
    type Get = fn(&traffic_core::PhaseTimes) -> u64;
    let parts: [(&str, Get); 9] = [
        ("routing", |t| t.routing_ns),
        ("refresh", |t| t.refresh_ns),
        ("turns", |t| t.turns_ns),
        ("following", |t| t.following_ns),
        ("commit", |t| t.commit_ns),
        ("lists", |t| t.lists_ns),
        ("junctions", |t| t.junctions_ns),
        ("signals", |t| t.signals_ns),
        ("poses", |t| t.poses_ns),
    ];
    let n = ns.len().min(ph.len()).min(fc.now_s.len());
    // `M3_PHASE_MIN_VEH=N` (measures only): only the frames with at least N vehicles on the roads.
    let min_veh: u32 = std::env::var("M3_PHASE_MIN_VEH")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(0);
    let keep: Vec<usize> = (0..n)
        .filter(|&k| fc.now_s[k] >= start && fc.vehicles[k] >= min_veh)
        .collect();
    let ms = |f: &dyn Fn(usize) -> u64| -> Vec<f64> {
        keep.iter().map(|&k| f(k) as f64 / 1e6).collect()
    };
    let mut rows: Vec<(String, Vec<f64>)> = vec![
        ("whole call (bench)".into(), ms(&|k| ns[k])),
        ("total (core)".into(), ms(&|k| ph[k].total_ns)),
    ];
    for (name, g) in parts {
        rows.push((name.into(), ms(&|k| g(&ph[k]))));
    }
    rows.push((
        "other".into(),
        ms(&|k| {
            let s: u64 = parts.iter().map(|p| (p.1)(&ph[k])).sum();
            ph[k].total_ns.saturating_sub(s)
        }),
    ));
    for (j, name) in traffic_core::FINE_NAMES.iter().enumerate() {
        rows.push((format!(". {name}"), ms(&|k| ph[k].fine_ns[j])));
    }
    let ticks = keep.iter().map(|&k| ph[k].ticks as f64).sum::<f64>() / keep.len().max(1) as f64;
    let mean = |v: &[f64]| v.iter().sum::<f64>() / v.len().max(1) as f64;
    let total_mean = mean(&rows[1].1);
    let mut out = format!(
        "frames {}, ticks per frame {ticks:.2}\n\n| phase | p50 | p95 | p99 | mean | share |\n|---|---|---|---|---|---|\n",
        keep.len()
    );
    for (name, mut v) in rows {
        let m = mean(&v);
        v.sort_by(|a, b| a.total_cmp(b));
        let q = |p: f64| {
            if v.is_empty() {
                0.0
            } else {
                v[((v.len() - 1) as f64 * p).round() as usize]
            }
        };
        writeln!(
            out,
            "| {name} | {:.3} | {:.3} | {:.3} | {m:.3} | {:.1}% |",
            q(0.5),
            q(0.95),
            q(0.99),
            100.0 * m / total_mean.max(1e-9)
        )
        .unwrap();
    }
    out
}

/// One row: ms per frame p50 / p95 / p99 over the day's window (from `start` s on) and over
/// its busiest hour (the whole hour of simulated time with the most vehicles on the network,
/// mean over its frames).
fn timing_row(
    day: &str,
    label: &str,
    threads: usize,
    ns: &[u64],
    fc: &FrameCensus,
    start: f64,
) -> String {
    let n = ns.len().min(fc.now_s.len());
    let mut all: Vec<f64> = (0..n)
        .filter(|&k| fc.now_s[k] >= start)
        .map(|k| ns[k] as f64 / 1e6)
        .collect();
    let in_window = all.len();
    let mut hours: HashMap<u64, (f64, u32, u32)> = HashMap::new();
    for k in 0..n {
        let h = hours.entry((fc.now_s[k] / 3600.0) as u64).or_default();
        h.0 += fc.vehicles[k] as f64;
        h.1 += 1;
        h.2 = h.2.max(fc.vehicles[k]);
    }
    // A whole hour only: at least nine tenths of the most frames any hour has.
    let full = hours.values().map(|h| h.1).max().unwrap_or(0) * 9 / 10;
    let (bh, &(sum, cnt, max)) = hours
        .iter()
        .filter(|h| h.1 .1 >= full)
        .max_by(|a, b| {
            (a.1 .0 / a.1 .1 as f64)
                .total_cmp(&(b.1 .0 / b.1 .1 as f64))
                .then(b.0.cmp(a.0))
        })
        .expect("frames");
    let mut busy: Vec<f64> = (0..n)
        .filter(|&k| (fc.now_s[k] / 3600.0) as u64 == *bh)
        .map(|k| ns[k] as f64 / 1e6)
        .collect();
    format!(
        "| {day} | {label} | {threads} | {in_window} | {} | {}:00 to {}:00 | {} | {:.0} / {} |",
        pct(&mut all),
        bh,
        bh + 1,
        pct(&mut busy),
        sum / cnt as f64,
        max
    )
}

/// S10's lock: one approach's service toward one segment, per green (`--serve-watch`).
#[derive(Default)]
struct ServeWatch {
    name: String,
    /// The dataset's ids, resolved on the first tick (the network is built by then).
    ids: (u32, u8, u32),
    node: u32,
    to: [u32; 2],
    green: bool,
    waited: bool,
    served: bool,
    /// Slots on the approach wanting `to` at the last tick.
    on: Vec<u32>,
    greens: u32,
    waiting: u32,
    unserved: u32,
    /// The longest a head wanting `to` stood at its line, ticks.
    stood: std::collections::HashMap<u32, u64>,
    longest: u64,
    ticks: u64,
    /// The green's first tick, and the waiting head's slot then.
    start: u64,
    head: u32,
    /// Unserved greens: first tick, length in ticks, the head's last refusal (`Core::grant_refusal`).
    misses: Vec<(u64, u64, Option<u8>)>,
    /// The waiting head's `Core::debug_trip` half-way through the current green.
    mid: String,
}

struct ServeWatches(Vec<ServeWatch>);

impl Drop for ServeWatches {
    fn drop(&mut self) {
        for w in &self.0 {
            eprintln!(
                "SERVEWATCH {} greens {} with a head waiting {} unserved {} longest head stand {} ticks",
                w.name, w.greens, w.waiting, w.unserved, w.longest
            );
            for m in &w.misses {
                eprintln!(
                    "SERVEMISS {} tick {} green {} ticks refusal {:?}",
                    w.name, m.0, m.1, m.2
                );
            }
        }
    }
}

impl ServeWatch {
    fn tick(&mut self, c: &Core) {
        use traffic_core::rules::NONE;
        self.ticks += 1;
        let net = &c.net;
        if self.node == u32::MAX {
            let seg = |id: u32| net.segment_ids.iter().position(|&x| x == id);
            let (Some(from), Some(to)) = (seg(self.ids.0), seg(self.ids.2)) else {
                panic!("--serve-watch {}: segment not found", self.name);
            };
            let dir = if self.ids.1 == 0 {
                traffic_contract::Direction::AToB
            } else {
                traffic_contract::Direction::BToA
            };
            self.node = traffic_core::net::Net::node_of(from, dir);
            self.to = [
                traffic_core::net::Net::node_of(to, traffic_contract::Direction::AToB),
                traffic_core::net::Net::node_of(to, traffic_contract::Direction::BToA),
            ];
        }
        let lane0 = net.lane_of(self.node, 0);
        if lane0 == NONE {
            return;
        }
        let j = net.lanes[lane0 as usize].junction;
        if j == NONE || net.junctions[j as usize].signal == NONE {
            return;
        }
        let s = net.junctions[j as usize].signal as usize;
        let g = net.node_group[self.node as usize] as usize;
        let green = c.sig[s].lights[g] == traffic_contract::Light::Green;
        // Who is on the approach wanting `to`, and its heads standing at the line.
        let mut now = Vec::new();
        let mut head_waits = false;
        for k in 0..net.node_lanes[self.node as usize] {
            let lane = net.lane_of(self.node, k);
            if lane == NONE {
                continue;
            }
            let (a, b) = (
                c.lists.lane_off[lane as usize] as usize,
                c.lists.lane_off[lane as usize + 1] as usize,
            );
            for (pos, &it) in c.lists.lane_items[a..b].iter().enumerate() {
                let v = &c.veh[it as usize];
                if v.lane != lane {
                    continue;
                }
                let r = c.route_nodes(it as usize);
                let ix = v.route_pos as usize;
                if ix + 1 >= r.len() || !self.to.contains(&r[ix + 1]) {
                    continue;
                }
                now.push(it);
                if pos == 0
                    && v.v < c.p.standing_speed
                    && net.lanes[lane as usize].length - v.s < 10.0
                {
                    head_waits = true;
                    if green && !self.green {
                        self.head = it;
                    }
                    let t0 = *self.stood.entry(it).or_insert(self.ticks);
                    self.longest = self.longest.max(self.ticks - t0);
                }
            }
        }
        // A vehicle that was on the approach wanting `to` and is not now: it went.
        if self.on.iter().any(|x| !now.contains(x)) {
            self.served = true;
        }
        for x in &self.on {
            if !now.contains(x) {
                self.stood.remove(x);
            }
        }
        if green && self.green && head_waits && self.ticks - self.start == 45 {
            self.mid = c.debug_trip(c.veh[self.head as usize].trip.trip.0);
        }
        if green && !self.green {
            self.waited = head_waits;
            self.served = false;
            self.start = self.ticks;
        }
        if !green && self.green {
            self.greens += 1;
            if self.waited {
                self.waiting += 1;
                if !self.served {
                    self.unserved += 1;
                    let why = c.grant_refusal(self.head as usize);
                    self.misses.push((self.start, self.ticks - self.start, why));
                    let hv = &c.veh[self.head as usize];
                    let r = c.route_nodes(self.head as usize);
                    let ix = hv.route_pos as usize;
                    let mut room = String::new();
                    if ix + 2 < r.len() {
                        let far = r[ix + 2];
                        for k in 0..net.node_lanes[far as usize] {
                            let l = net.lane_of(far, k);
                            if l == NONE {
                                continue;
                            }
                            room += &format!(
                                " [exit lane {l} ({:.1} m): room {:.1} needed {:.1}]",
                                net.lanes[l as usize].length,
                                traffic_core::junction::grant_room(net, &c.p, &c.veh, &c.lists, l),
                                traffic_core::junction::room_needed(net, &c.p, hv, l)
                            );
                        }
                    }
                    eprintln!(
                        "SERVEMISSROOM {} head trip {} length {:.2}:{room}",
                        self.name, hv.trip.trip.0, hv.trip.vehicle.length_m
                    );
                    for l in self.mid.lines() {
                        eprintln!("SERVEMISSMID {} {l}", self.name);
                    }
                }
            }
        }
        self.green = green;
        self.on = now;
    }
}

/// Per trip (`--road-cut-trips`): metres, the last look it was seen at, its segment directions,
/// and on each its first and last lane seen.
type TripCut = (f64, f64, Vec<(u32, u8)>, Vec<(u8, u8)>);

/// `--road-cut PREFIX` (tables; measures only): at each frame's look,
/// every vehicle on a road lane or in a box, by hour of the window, by segment direction and
/// by junction box. Writes `PREFIX_hours.csv`, `PREFIX_segs.csv` and `PREFIX_boxes.csv`.
#[derive(Default)]
struct RoadCut {
    on: bool,
    prefix: String,
    last_now: f64,
    last_delivered: u64,
    /// Per slot: the trip and its odometer at the last look (any state).
    last: Vec<(u32, f64)>,
    /// Trips seen on a road or in a box.
    seen: std::collections::HashSet<u32>,
    /// Per hour: vehicle-seconds, of them standing (below 0.1 m/s), metres, trips first
    /// seen on a road, trips delivered.
    hours: Vec<[f64; 5]>,
    /// Per (segment index, direction): vehicle-seconds, standing, metres.
    segs: HashMap<(u32, u8), [f64; 3]>,
    /// Per junction index: vehicle-seconds in its box, standing.
    boxes: HashMap<u32, [f64; 2]>,
    /// `--road-cut-trips`: per trip, `PREFIX_trips.csv`.
    per_trip: bool,
    /// Per trip: metres on a road or in a box, the last look it was seen at, and the segment
    /// directions it was seen on (index, direction), in order.
    trips: HashMap<u32, TripCut>,
    /// The CONTRACT 27.8 re-plans read from the route trace (with `--chains`, which enables it).
    heads: Vec<traffic_core::RouteRecord>,
    /// Per slot: its trip and the segment direction it was on at the last look (`None`: in
    /// a box, off the road, or no vehicle).
    last_sd: Vec<(u32, Option<(u32, u8)>)>,
    /// Per (segment index, direction, hour): vehicles entering, vehicles leaving,
    /// vehicle-seconds, of them standing. `PREFIX_seghours.csv`.
    seg_hours: HashMap<(u32, u8, usize), [f64; 4]>,
}

impl RoadCut {
    /// The 27.8 re-plans of the route trace since its last drain.
    fn heads(&mut self, c: &Core) {
        self.heads.extend(
            c.route_trace()
                .iter()
                .filter(|r| r.kind == traffic_core::trace_kind::HEAD_REPLAN)
                .copied(),
        );
    }

    fn look(&mut self, c: &Core, now: f64, h: usize) {
        let out = c.output();
        let dt = if self.last_now > 0.0 {
            now - self.last_now
        } else {
            0.0
        };
        self.last_now = now;
        if self.hours.len() <= h {
            self.hours.resize(h + 1, [0.0; 5]);
        }
        if self.last.len() < out.vehicles.len() {
            self.last.resize(out.vehicles.len(), (u32::MAX, 0.0));
        }
        if self.last_sd.len() < out.vehicles.len() {
            self.last_sd.resize(out.vehicles.len(), (u32::MAX, None));
        }
        let r = &mut self.hours[h];
        r[4] += (out.stats.delivered - self.last_delivered) as f64;
        self.last_delivered = out.stats.delivered;
        for (i, v) in out.vehicles.iter().enumerate() {
            let odo = c.veh[i].odo;
            let (t0, o0) = std::mem::replace(&mut self.last[i], (v.trip.0, odo));
            let here = match v.place {
                tc::Place::Road {
                    segment, direction, ..
                } if matches!(v.state, tc::VehicleState::OnRoad) => {
                    Some((segment, direction as u8))
                }
                _ => None,
            };
            let was = std::mem::replace(&mut self.last_sd[i], (v.trip.0, here));
            if was != (v.trip.0, here) {
                if let Some((s, d)) = was.1 {
                    self.seg_hours.entry((s, d, h)).or_default()[1] += 1.0;
                }
                if let Some((s, d)) = here {
                    self.seg_hours.entry((s, d, h)).or_default()[0] += 1.0;
                }
            }
            if !matches!(v.state, tc::VehicleState::OnRoad | tc::VehicleState::InBox) {
                continue;
            }
            let m = if t0 == v.trip.0 {
                (odo - o0).max(0.0)
            } else {
                0.0
            };
            let st = if v.speed_m_s < 0.1 { dt } else { 0.0 };
            r[0] += dt;
            r[1] += st;
            r[2] += m;
            if self.seen.insert(v.trip.0) {
                r[3] += 1.0;
            }
            if self.per_trip {
                let t = self.trips.entry(v.trip.0).or_default();
                t.0 += m;
                t.1 = now;
                if let tc::Place::Road {
                    segment,
                    direction,
                    lane,
                    ..
                } = v.place
                {
                    if t.2.last() != Some(&(segment, direction as u8)) {
                        t.2.push((segment, direction as u8));
                        t.3.push((lane, lane));
                    } else if let Some(l) = t.3.last_mut() {
                        l.1 = lane;
                    }
                }
            }
            match v.place {
                tc::Place::Road {
                    segment, direction, ..
                } => {
                    let e = self.segs.entry((segment, direction as u8)).or_default();
                    e[0] += dt;
                    e[1] += st;
                    e[2] += m;
                    let e = self
                        .seg_hours
                        .entry((segment, direction as u8, h))
                        .or_default();
                    e[2] += dt;
                    e[3] += st;
                }
                tc::Place::Box { junction, .. } => {
                    let e = self.boxes.entry(junction).or_default();
                    e[0] += dt;
                    e[1] += st;
                }
                _ => {}
            }
        }
    }

    /// `PREFIX_heads.csv` (the 27.8 re-plans: the lane, the junction ahead, the seat's node and
    /// the nodes the lane's movements enter) and `PREFIX_graph.csv` (the planner's graph:
    /// each edge's nodes and box, each node's length and free speed), for the added way.
    fn write_heads(&self, c: &Core) {
        let net = &c.net;
        let nd = |n: u32| {
            let id = net
                .segment_ids
                .get((n / 2) as usize)
                .copied()
                .unwrap_or(u32::MAX);
            format!("{id}:{}", if n & 1 == 0 { "ab" } else { "ba" })
        };
        let mut h = String::from("tick,trip,node,lane_no,junction,target,exits\n");
        for r in &self.heads {
            let lane = &net.lanes[r.edge as usize];
            let ex: Vec<String> = net
                .movements_of_lane(r.edge)
                .iter()
                .map(|&m| nd(net.lanes[net.movements[m as usize].to_lane as usize].node))
                .collect();
            let j = net
                .junction_ids
                .get(r.junction as usize)
                .copied()
                .unwrap_or(u32::MAX);
            let _ = writeln!(
                h,
                "{},{},{},{},{j},{},{}",
                r.tick,
                r.trip,
                nd(r.node),
                lane.lane_no,
                if r.target == u32::MAX {
                    "-".to_string()
                } else {
                    nd(r.target)
                },
                ex.join(" ")
            );
        }
        std::fs::write(format!("{}_heads.csv", self.prefix), h).unwrap();
        let g = net.graph();
        let mut s = String::from("from,to,box_m,to_length_m,to_free_speed_m_s,from_exits\n");
        for e in 0..g.edge_count() {
            let (a, b) = (g.edge_from[e], g.edge_to[e]);
            let _ = writeln!(
                s,
                "{},{},{:.2},{:.2},{:.2},{}",
                nd(a),
                nd(b),
                g.edge_box_length_m[e],
                g.node_length_m[b as usize],
                g.node_free_speed[b as usize],
                g.out_edges(a).len()
            );
        }
        std::fs::write(format!("{}_graph.csv", self.prefix), s).unwrap();
    }

    fn write(&self, c: &Core) {
        let mut a = String::from(
            "hour_from,vehicles_mean,standing_share,vehicle_hours,vehicle_km,trips_starting,trips_finishing\n",
        );
        for (h, r) in self.hours.iter().enumerate() {
            let _ = writeln!(
                a,
                "{:02}:00,{:.1},{:.4},{:.1},{:.1},{},{}",
                (6 + h) % 24,
                r[0] / 3600.0,
                r[1] / r[0].max(1e-9),
                r[0] / 3600.0,
                r[2] / 1000.0,
                r[3],
                r[4]
            );
        }
        std::fs::write(format!("{}_hours.csv", self.prefix), a).unwrap();
        let mut b =
            String::from("segment,direction,vehicle_hours,vehicle_hours_standing,vehicle_km\n");
        let mut segs: Vec<_> = self.segs.iter().collect();
        segs.sort_unstable_by_key(|(k, _)| **k);
        for ((sg, d), e) in segs {
            let id = c
                .net
                .segment_ids
                .get(*sg as usize)
                .copied()
                .unwrap_or(u32::MAX);
            let _ = writeln!(
                b,
                "{id},{d},{:.2},{:.2},{:.2}",
                e[0] / 3600.0,
                e[1] / 3600.0,
                e[2] / 1000.0
            );
        }
        std::fs::write(format!("{}_segs.csv", self.prefix), b).unwrap();
        let mut sh = String::from(
            "segment,direction,hour_from,entered,left,vehicle_hours,vehicle_hours_standing\n",
        );
        let mut keys: Vec<_> = self.seg_hours.keys().copied().collect();
        keys.sort_unstable();
        for k in keys {
            let e = self.seg_hours[&k];
            let id = c
                .net
                .segment_ids
                .get(k.0 as usize)
                .copied()
                .unwrap_or(u32::MAX);
            let _ = writeln!(
                sh,
                "{id},{},{:02}:00,{},{},{:.3},{:.3}",
                k.1,
                (6 + k.2) % 24,
                e[0],
                e[1],
                e[2] / 3600.0,
                e[3] / 3600.0
            );
        }
        std::fs::write(format!("{}_seghours.csv", self.prefix), sh).unwrap();
        let mut x = String::from("junction,vehicle_hours,vehicle_hours_standing\n");
        let mut boxes: Vec<_> = self.boxes.iter().collect();
        boxes.sort_unstable_by_key(|(k, _)| **k);
        for (j, e) in boxes {
            let id = c
                .net
                .junction_ids
                .get(*j as usize)
                .copied()
                .unwrap_or(u32::MAX);
            let _ = writeln!(x, "{id},{:.2},{:.2}", e[0] / 3600.0, e[1] / 3600.0);
        }
        std::fs::write(format!("{}_boxes.csv", self.prefix), x).unwrap();
        if self.per_trip {
            let mut t = String::from(
                "trip,metres,on_network_at_end,path,lanes
",
            );
            let mut ks: Vec<_> = self.trips.keys().copied().collect();
            ks.sort_unstable();
            for k in ks {
                let (m, last, path, lanes) = &self.trips[&k];
                let p: Vec<String> = path
                    .iter()
                    .map(|&(sg, d)| {
                        let id = c
                            .net
                            .segment_ids
                            .get(sg as usize)
                            .copied()
                            .unwrap_or(u32::MAX);
                        format!("{id}:{}", if d == 0 { "ab" } else { "ba" })
                    })
                    .collect();
                let l: Vec<String> = lanes.iter().map(|(a, b)| format!("{a}-{b}")).collect();
                let _ = writeln!(
                    t,
                    "{k},{m:.1},{},{},{}",
                    u8::from(*last >= self.last_now),
                    p.join(" "),
                    l.join(" ")
                );
            }
            std::fs::write(format!("{}_trips.csv", self.prefix), t).unwrap();
            self.write_heads(c);
        }
    }
}

/// `--head-watch SEG:DIR,...` with `--box-watch J,...` and `--head-watch-out FILE` (a
/// measure): per approach, in three windows of the day's clock (06:00 to 09:00 and 19:00 to 23:00
/// on its first date, 06:00 to 09:00 on its second), each lane
/// head's state at every green tick, the greens and the vehicles leaving the approach; per
/// junction box, the vehicles in it and their time there.
struct HeadWatch {
    out: String,
    tick_s: f64,
    ids: Vec<(u32, u8)>,
    box_ids: Vec<u32>,
    ready: bool,
    lanes_n: Vec<u8>,
    nodes: Vec<u32>,
    box_lanes: Vec<Vec<u32>>,
    green: Vec<bool>,
    on: Vec<Vec<u32>>,
    in_box: Vec<Vec<u32>>,
    /// Per approach and window: lane-ticks of green by state (`HW_STATES`), green ticks,
    /// greens begun, vehicles leaving.
    ap: Vec<[[u64; 12]; 3]>,
    /// Per box and window: ticks, vehicle-ticks, entries.
    bx: Vec<[[u64; 3]; 3]>,
    /// Per approach and window: the movements in the box that conflict with a head refused
    /// for a conflict (from and to segment directions), in head-ticks.
    holders: Vec<[HashMap<String, u64>; 3]>,
    /// Per approach and lane: the head standing for a conflict and its ticks so far.
    crun: Vec<Vec<(u32, u64)>>,
    /// Per approach and window: the lengths of those stands, ticks.
    runs: Vec<[Vec<u64>; 3]>,
}

const HW_STATES: [&str; 9] = [
    "empty lane",
    "moving",
    "short of the line",
    "asking or wanting a lane",
    "conflict",
    "gap",
    "no room beyond",
    "beyond a short exit lane",
    "at the line with no request decided",
];

impl HeadWatch {
    fn window(&self, c: &Core) -> Option<usize> {
        let t = c.now().as_secs_f64();
        // Seconds from midnight of the day's first date: each window once, on its own date.
        match t {
            t if (21_600.0..32_400.0).contains(&t) => Some(0),
            t if (68_400.0..82_800.0).contains(&t) => Some(1),
            t if (108_000.0..118_800.0).contains(&t) => Some(2),
            _ => None,
        }
    }

    fn end_run(&mut self, a: usize, k: usize, w: Option<usize>) {
        let (s, n) = std::mem::replace(&mut self.crun[a][k], (u32::MAX, 0));
        if let (Some(w), true) = (w, s != u32::MAX && n > 0) {
            self.runs[a][w].push(n);
        }
    }

    #[allow(clippy::needless_range_loop)]
    fn tick(&mut self, c: &Core) {
        use traffic_core::rules::NONE;
        let net = &c.net;
        if !self.ready {
            self.ready = true;
            for &(id, d) in &self.ids {
                let s = net
                    .segment_ids
                    .iter()
                    .position(|&x| x == id)
                    .expect("--head-watch: segment");
                let dir = if d == 0 {
                    tc::Direction::AToB
                } else {
                    tc::Direction::BToA
                };
                self.nodes.push(traffic_core::net::Net::node_of(s, dir));
                self.lanes_n
                    .push(net.node_lanes[*self.nodes.last().unwrap() as usize]);
            }
            for &id in &self.box_ids {
                let j = net
                    .junction_ids
                    .iter()
                    .position(|&x| x == id)
                    .expect("--box-watch: junction") as u32;
                self.box_lanes.push(
                    (0..net.lanes.len() as u32)
                        .filter(|&l| {
                            net.lanes[l as usize].is_box() && net.lanes[l as usize].junction == j
                        })
                        .collect(),
                );
            }
            self.green = vec![false; self.nodes.len()];
            self.on = vec![Vec::new(); self.nodes.len()];
            self.in_box = vec![Vec::new(); self.box_ids.len()];
            self.ap = vec![[[0; 12]; 3]; self.nodes.len()];
            self.bx = vec![[[0; 3]; 3]; self.box_ids.len()];
            self.holders = vec![[HashMap::new(), HashMap::new(), HashMap::new()]; self.nodes.len()];
            self.crun = self
                .lanes_n
                .iter()
                .map(|&n| vec![(NONE, 0); n as usize])
                .collect();
            self.runs = vec![[Vec::new(), Vec::new(), Vec::new()]; self.nodes.len()];
        }
        let w = self.window(c);
        for a in 0..self.nodes.len() {
            let node = self.nodes[a];
            let lanes = net.node_lanes[node as usize];
            let lane0 = net.lane_of(node, 0);
            let j = net.lanes[lane0 as usize].junction;
            let green = j != NONE && net.junctions[j as usize].signal != NONE && {
                let s = net.junctions[j as usize].signal as usize;
                c.sig[s].lights[net.node_group[node as usize] as usize] == tc::Light::Green
            };
            let mut now = Vec::new();
            let mut states = [0u64; 9];
            for k in 0..lanes {
                let lane = net.lane_of(node, k);
                if lane == NONE {
                    continue;
                }
                let items: Vec<u32> = c
                    .lists
                    .lane(lane)
                    .iter()
                    .copied()
                    .filter(|&x| c.veh[x as usize].lane == lane)
                    .collect();
                now.extend_from_slice(&items);
                let Some(&h) = items.first() else {
                    states[0] += 1;
                    self.end_run(a, k as usize, w);
                    continue;
                };
                let v = &c.veh[h as usize];
                let st = if v.v >= c.p.standing_speed || v.ncommit > 0 {
                    1
                } else if net.lanes[lane as usize].length - v.s > 10.0 {
                    2
                } else if v.ask_lane != NONE || c.debug_want(h as usize).0 != 0 {
                    3
                } else {
                    match c.grant_refusal(h as usize) {
                        Some(2) => 4,
                        Some(3) => 5,
                        Some(4) => 6,
                        Some(5) => 7,
                        _ => 8,
                    }
                };
                states[st] += 1;
                if st == 4 && green {
                    if self.crun[a][k as usize].0 != h {
                        self.end_run(a, k as usize, w);
                        self.crun[a][k as usize].0 = h;
                    }
                    self.crun[a][k as usize].1 += 1;
                    if let Some(w) = w {
                        let m = c.debug_want(h as usize).1;
                        if m != NONE {
                            let nd = |n: u32| {
                                let id = net
                                    .segment_ids
                                    .get((n / 2) as usize)
                                    .copied()
                                    .unwrap_or(u32::MAX);
                                format!("{id}:{}", n & 1)
                            };
                            for &x in net.conflicts_of(m) {
                                let mv = &net.movements[x as usize];
                                let bl = mv.lane;
                                if c.lists
                                    .lane(bl)
                                    .iter()
                                    .any(|&y| c.veh[y as usize].lane == bl)
                                {
                                    let name = format!(
                                        "{}>{}",
                                        nd(net.lanes[mv.from_lane as usize].node),
                                        nd(net.lanes[mv.to_lane as usize].node)
                                    );
                                    *self.holders[a][w].entry(name).or_insert(0) += 1;
                                }
                            }
                        }
                    }
                } else {
                    self.end_run(a, k as usize, w);
                }
            }
            let left = self.on[a]
                .iter()
                .filter(|x| !now.contains(x))
                .filter(|&&x| {
                    let v = &c.veh[x as usize];
                    v.lane != NONE && net.lanes[v.lane as usize].node != node
                });
            let left = left.count() as u64;
            if let Some(w) = w {
                let r = &mut self.ap[a][w];
                if green {
                    for (i, n) in states.iter().enumerate() {
                        r[i] += n;
                    }
                    r[9] += 1;
                    if !self.green[a] {
                        r[10] += 1;
                    }
                }
                r[11] += left;
            }
            self.green[a] = green;
            self.on[a] = now;
        }
        for b in 0..self.box_lanes.len() {
            let mut now = Vec::new();
            for &l in &self.box_lanes[b] {
                for &x in c.lists.lane(l) {
                    if c.veh[x as usize].lane == l && !now.contains(&x) {
                        now.push(x);
                    }
                }
            }
            if let Some(w) = w {
                let r = &mut self.bx[b][w];
                r[0] += 1;
                r[1] += now.len() as u64;
                r[2] += now.iter().filter(|x| !self.in_box[b].contains(x)).count() as u64;
            }
            self.in_box[b] = now;
        }
    }
}

impl Drop for HeadWatch {
    fn drop(&mut self) {
        let wn = [
            "day 1 06:00-09:00",
            "day 1 19:00-23:00",
            "day 2 06:00-09:00",
        ];
        let hours = [3.0, 4.0, 3.0];
        let mut s = String::from("kind,name,window,");
        s += &HW_STATES.join(",");
        s += ",green_s,greens,greens_per_hour,mean_green_s,left,left_per_green,box_vehicles_mean,box_mean_time_s\n";
        for (a, &(id, d)) in self.ids.iter().enumerate() {
            let lanes = f64::from(self.lanes_n[a]);
            for w in 0..3 {
                let r = &self.ap[a][w];
                let lt = (r[9] as f64 * lanes).max(1.0);
                let _ = write!(s, "approach,{id}:{d},{}", wn[w]);
                for x in r.iter().take(9) {
                    let _ = write!(s, ",{:.3}", *x as f64 / lt);
                }
                let _ = writeln!(
                    s,
                    ",{:.0},{},{:.2},{:.1},{},{:.2},,",
                    r[9] as f64 * self.tick_s,
                    r[10],
                    r[10] as f64 / hours[w],
                    r[9] as f64 * self.tick_s / r[10].max(1) as f64,
                    r[11],
                    r[11] as f64 / r[10].max(1) as f64
                );
            }
        }
        for (b, id) in self.box_ids.iter().enumerate() {
            for w in 0..3 {
                let r = &self.bx[b][w];
                let _ = writeln!(
                    s,
                    "box,J{id},{}{},{:.3},{:.1}",
                    wn[w],
                    ",".repeat(15),
                    r[1] as f64 / r[0].max(1) as f64,
                    r[1] as f64 * self.tick_s / r[2].max(1) as f64
                );
            }
        }
        std::fs::write(&self.out, s).unwrap();
        let mut t = String::from("approach,window,stands_for_a_conflict,mean_s,p50_s,p90_s,holder_movements_in_the_box_by_head_ticks\n");
        for (a, &(id, d)) in self.ids.iter().enumerate() {
            for w in 0..3 {
                let mut r = self.runs[a][w].clone();
                r.sort_unstable();
                let q = |f: f64| {
                    r.get(((r.len() as f64 * f) as usize).min(r.len().saturating_sub(1)))
                        .map_or(0.0, |&x| x as f64 * self.tick_s)
                };
                let mean = r.iter().sum::<u64>() as f64 * self.tick_s / r.len().max(1) as f64;
                let mut hs: Vec<_> = self.holders[a][w].iter().collect();
                hs.sort_by(|x, y| y.1.cmp(x.1).then(x.0.cmp(y.0)));
                let hs: Vec<String> = hs.iter().take(4).map(|(k, v)| format!("{k} {v}")).collect();
                let _ = writeln!(
                    t,
                    "{id}:{d},{},{},{mean:.1},{:.0},{:.0},{}",
                    wn[w],
                    r.len(),
                    q(0.5),
                    q(0.9),
                    hs.join(" | ")
                );
            }
        }
        std::fs::write(self.out.replace(".csv", "_conflicts.csv"), t).unwrap();
    }
}

/// An open green of [`GreenWatch`].
type OpenGreen = (usize, f64, u64, f32, f32, u64, u64, u64, u64);

/// `--road-watch` (a measure; the numbers to stderr at the end): the entries onto roads of a
/// type the dataset closes to vehicles, those of them from an open road, and the trips that made
/// them; and the vehicle-ticks stood in a box with no room beyond, at a plain two-leg seam (one
/// road drawn as two segments, no control: nothing to keep clear) and at every other junction.
struct RoadWatch {
    shut: Vec<bool>,
    seam: Vec<bool>,
    box_mov: Vec<(u32, u32)>,
    ready: bool,
    /// Per slot: the trip and the node it was last seen on.
    last: Vec<(u32, u32)>,
    entries: u64,
    from_open: u64,
    trips: std::collections::HashSet<u32>,
    stuck: [u64; 2],
}

impl RoadWatch {
    fn new(net: &tc::Network, shut_types: &[u32]) -> Self {
        let plain = |j: &tc::Junction| {
            j.legs.len() == 2
                && j.legs[0].segment != j.legs[1].segment
                && j.signal.is_none()
                && j.approaches
                    .iter()
                    .all(|a| a.control == tc::Control::Uncontrolled)
        };
        Self {
            shut: net
                .segments
                .iter()
                .map(|s| shut_types.contains(&s.road_type.0))
                .collect(),
            seam: net.junctions.iter().map(plain).collect(),
            box_mov: Vec::new(),
            ready: false,
            last: Vec::new(),
            entries: 0,
            from_open: 0,
            trips: std::collections::HashSet::new(),
            stuck: [0; 2],
        }
    }

    fn tick(&mut self, c: &Core) {
        use traffic_core::rules::NONE;
        let net = &c.net;
        if !self.ready {
            self.ready = true;
            self.box_mov = (0..net.movements.len() as u32)
                .map(|m| (net.movements[m as usize].lane, m))
                .collect();
        }
        self.last.resize(c.veh.len(), (u32::MAX, NONE));
        for (v, last) in c.veh.iter().zip(&mut self.last) {
            if v.lane == NONE {
                *last = (u32::MAX, NONE);
                continue;
            }
            let l = &net.lanes[v.lane as usize];
            if l.is_box() || l.is_lot() || l.node == NONE {
                continue;
            }
            let trip = v.trip.trip.0;
            let was = if last.0 == trip { last.1 } else { NONE };
            if l.node != was && self.shut[(l.node / 2) as usize] {
                self.entries += 1;
                self.trips.insert(trip);
                self.from_open += u64::from(was != NONE && !self.shut[(was / 2) as usize]);
            }
            *last = (trip, l.node);
        }
        for &(l, m) in &self.box_mov {
            let mv = &net.movements[m as usize];
            for &x in c.lists.lane(l) {
                let v = &c.veh[x as usize];
                if v.lane == l
                    && v.v.abs() < 0.05
                    && BoxWatch::room(c, mv.to_lane) < v.trip.vehicle.length_m
                {
                    self.stuck[usize::from(!self.seam[mv.junction as usize])] += 1;
                }
            }
        }
    }
}

impl Drop for RoadWatch {
    fn drop(&mut self) {
        eprintln!(
            "road watch: closed entries {}, open to closed {}, trips on a closed road {}; stood in a box with no room beyond, vehicle-ticks: plain seams {}, junctions {}",
            self.entries,
            self.from_open,
            self.trips.len(),
            self.stuck[0],
            self.stuck[1]
        );
    }
}

/// `--green-watch J,...` with `--green-watch-out FILE` (a measure): every green of
/// the junctions' signals, one row each: its group, start, length, the controller's
/// seconds in phase and since presence at its last tick (how it ended), the vehicles that
/// entered the box from its start to the next green (yellow included), and its ticks with
/// every lane head of the group standing at the line refused for a conflict, a gap or room.
#[derive(Default)]
struct GreenWatch {
    out: String,
    ids: Vec<u32>,
    ready: bool,
    sig: Vec<u32>,
    box_lanes: Vec<Vec<u32>>,
    heads: Vec<[Vec<u32>; 2]>,
    in_box: Vec<Vec<u32>>,
    was: Vec<[bool; 2]>,
    /// Per junction: the open green (group, start s, green ticks, in phase s, since
    /// presence s, entries, ticks all heads stuck, ticks with no entry, ticks with a head).
    open: Vec<Option<OpenGreen>>,
    rows: String,
}

impl GreenWatch {
    fn close(&mut self, b: usize) {
        if let Some(r) = self.open[b].take() {
            let _ = writeln!(
                self.rows,
                "{},{},{:.0},{},{:.1},{:.1},{},{},{},{}",
                self.ids[b], r.0, r.1, r.2, r.3, r.4, r.5, r.6, r.7, r.8
            );
        }
    }

    fn tick(&mut self, c: &Core) {
        use traffic_core::rules::NONE;
        let net = &c.net;
        if !self.ready {
            self.ready = true;
            for &id in &self.ids {
                let j = net
                    .junction_ids
                    .iter()
                    .position(|&x| x == id)
                    .expect("--green-watch: junction") as u32;
                self.sig.push(net.junctions[j as usize].signal);
                self.box_lanes.push(
                    (0..net.lanes.len() as u32)
                        .filter(|&l| {
                            net.lanes[l as usize].is_box() && net.lanes[l as usize].junction == j
                        })
                        .collect(),
                );
                let mut h: [Vec<u32>; 2] = [Vec::new(), Vec::new()];
                for (l, ln) in net.lanes.iter().enumerate() {
                    if !ln.is_box() && !ln.is_lot() && ln.node != NONE && ln.junction == j {
                        let g = net.node_group[ln.node as usize] as usize;
                        if g < 2 {
                            h[g].push(l as u32);
                        }
                    }
                }
                self.heads.push(h);
            }
            self.in_box = vec![Vec::new(); self.ids.len()];
            self.was = vec![[false; 2]; self.ids.len()];
            self.open = vec![None; self.ids.len()];
        }
        let now_s = c.now().as_secs_f64();
        let dt = f64::from(c.tick_s());
        for b in 0..self.ids.len() {
            let mut now = Vec::new();
            for &l in &self.box_lanes[b] {
                for &x in c.lists.lane(l) {
                    if c.veh[x as usize].lane == l && !now.contains(&x) {
                        now.push(x);
                    }
                }
            }
            let entries = now.iter().filter(|x| !self.in_box[b].contains(x)).count() as u64;
            self.in_box[b] = now;
            let s = self.sig[b];
            if s == NONE {
                continue;
            }
            let st = &c.sig[s as usize];
            for g in 0..2 {
                let green = st.lights[g] == tc::Light::Green;
                if green && !self.was[b][g] {
                    self.close(b);
                    self.open[b] = Some((g, now_s - dt, 0, 0.0, 0.0, 0, 0, 0, 0));
                }
                if green {
                    let (mut n, mut stuck) = (0u32, 0u32);
                    for &l in &self.heads[b][g] {
                        let Some(&h) = c
                            .lists
                            .lane(l)
                            .iter()
                            .find(|&&x| c.veh[x as usize].lane == l)
                        else {
                            continue;
                        };
                        n += 1;
                        let v = &c.veh[h as usize];
                        if v.v < c.p.standing_speed
                            && net.lanes[l as usize].length - v.s < 10.0
                            && matches!(c.grant_refusal(h as usize), Some(2..=5))
                        {
                            stuck += 1;
                        }
                    }
                    if let Some(r) = self.open[b].as_mut() {
                        r.2 += 1;
                        r.3 = st.in_phase_s;
                        r.4 = st.since_presence_s[g];
                        r.6 += u64::from(n > 0 && stuck == n);
                        r.7 += u64::from(entries == 0);
                        r.8 += u64::from(n > 0);
                    }
                }
                self.was[b][g] = green;
            }
            if let Some(r) = self.open[b].as_mut() {
                r.5 += entries;
            }
        }
    }
}

impl Drop for GreenWatch {
    fn drop(&mut self) {
        for b in 0..self.open.len() {
            self.close(b);
        }
        let mut s = String::from("junction,group,start_s,green_ticks,in_phase_s_last,since_presence_s_last,entered_box,ticks_all_heads_stuck,ticks_no_entry,ticks_with_a_head\n");
        s += &self.rows;
        std::fs::write(&self.out, s).unwrap();
    }
}

/// `--red-watch-out FILE` with `--full-watch SEG:DIR,...` (a measure): per road lane of
/// a signal group, when its green begins, how long the head standing at the line (within 10 m
/// of it, below the standing speed) has stood there, the same vehicle throughout; a head that
/// leaves on the red (a right turn on red) is not counted,
/// and per watched segment direction the ticks on which every lane of it had less room at its
/// start than a car and its standstill gap (it stands full).
#[derive(Default)]
struct RedWatch {
    out: String,
    full_ids: Vec<(u32, u8)>,
    ready: bool,
    /// Per signal and group: its road lanes.
    lanes: Vec<[Vec<u32>; 2]>,
    /// Per signal and group: whether its light was not green on the last tick.
    red: Vec<[bool; 2]>,
    /// Per signal and group, per lane of `lanes`: the standing head and since when (s).
    head: Vec<[Vec<(u32, f64)>; 2]>,
    reds: Vec<f32>,
    full_nodes: Vec<u32>,
    full_ticks: Vec<u64>,
    ticks: u64,
}

impl RedWatch {
    fn tick(&mut self, c: &Core) {
        use traffic_core::rules::NONE;
        let net = &c.net;
        let now = c.now().as_secs_f64();
        if !self.ready {
            self.ready = true;
            self.lanes = vec![[Vec::new(), Vec::new()]; c.sig.len()];
            for (l, ln) in net.lanes.iter().enumerate() {
                if ln.is_box() || ln.is_lot() || ln.node == NONE || ln.junction == NONE {
                    continue;
                }
                let s = net.junctions[ln.junction as usize].signal;
                let g = net.node_group[ln.node as usize] as usize;
                if s != NONE && g < 2 {
                    self.lanes[s as usize][g].push(l as u32);
                }
            }
            self.red = vec![[false; 2]; c.sig.len()];
            self.head = self
                .lanes
                .iter()
                .map(|g| {
                    [
                        vec![(u32::MAX, 0.0); g[0].len()],
                        vec![(u32::MAX, 0.0); g[1].len()],
                    ]
                })
                .collect();
            for &(id, d) in &self.full_ids {
                let s = net
                    .segment_ids
                    .iter()
                    .position(|&x| x == id)
                    .expect("--full-watch: segment");
                let dir = if d == 0 {
                    tc::Direction::AToB
                } else {
                    tc::Direction::BToA
                };
                self.full_nodes
                    .push(traffic_core::net::Net::node_of(s, dir));
            }
            self.full_ticks = vec![0; self.full_nodes.len()];
        }
        self.ticks += 1;
        for s in 0..c.sig.len() {
            for g in 0..2 {
                let green = c.sig[s].lights[g] == tc::Light::Green;
                let heads = &mut self.head[s][g];
                if green {
                    if self.red[s][g] {
                        for h in heads.iter_mut() {
                            if h.0 != u32::MAX {
                                self.reds.push((now - h.1) as f32);
                            }
                            *h = (u32::MAX, 0.0);
                        }
                    }
                    self.red[s][g] = false;
                    continue;
                }
                self.red[s][g] = true;
                for (k, &l) in self.lanes[s][g].iter().enumerate() {
                    let at = c.lists.lane(l).iter().copied().find(|&x| {
                        let v = &c.veh[x as usize];
                        v.lane == l
                            && v.v < c.p.standing_speed
                            && net.lanes[l as usize].length - v.s < 10.0
                    });
                    match at {
                        Some(x) if heads[k].0 == x => {}
                        Some(x) => heads[k] = (x, now),
                        None => heads[k] = (u32::MAX, 0.0),
                    }
                }
            }
        }
        for (k, &node) in self.full_nodes.iter().enumerate() {
            let lanes = net.node_lanes[node as usize];
            let full = (0..lanes).all(|q| {
                let l = net.lane_of(node, q);
                l == NONE
                    || traffic_core::junction::grant_room(net, &c.p, &c.veh, &c.lists, l)
                        < 4.5 + c.p.s_queue
            });
            self.full_ticks[k] += u64::from(full);
        }
    }
}

impl Drop for RedWatch {
    fn drop(&mut self) {
        let mut r = self.reds.clone();
        r.sort_unstable_by(f32::total_cmp);
        let q = |f: f64| {
            r.get(((r.len() as f64 * f) as usize).min(r.len().saturating_sub(1)))
                .copied()
                .unwrap_or(0.0)
        };
        let mut s = format!(
            "heads_at_green,{}\nred_mean_s,{:.1}\nred_p50_s,{:.0}\nred_p90_s,{:.0}\nred_p99_s,{:.0}\nred_max_s,{:.0}\n",
            r.len(),
            r.iter().map(|&x| f64::from(x)).sum::<f64>() / r.len().max(1) as f64,
            q(0.5),
            q(0.9),
            q(0.99),
            r.last().copied().unwrap_or(0.0)
        );
        for (k, &(id, d)) in self.full_ids.iter().enumerate() {
            let _ = writeln!(
                s,
                "full_share_{id}:{d},{:.3}",
                self.full_ticks[k] as f64 / self.ticks.max(1) as f64
            );
        }
        std::fs::write(&self.out, s).unwrap();
    }
}

/// `--box-stuck-out FILE` (a measure): every stand of a vehicle in a junction box
/// whose exit lane has less free room at its start than the vehicle is long (the checker's
/// "standing in a box it cannot leave", judged at every tick on the step's own state). One row
/// per stand: the junction and the movement, when the vehicle entered the box and how (its
/// group's light on the tick before its first tick in the box: green, yellow, all-red, red with
/// the other group's light on, or no signal; and whether its exit had room for it then), the
/// stand's start and length, and the heads of other approaches refused for a conflict with its
/// movement during the stand (head-ticks, the other group's and the same group's).
#[derive(Default)]
struct BoxWatch {
    out: String,
    ready: bool,
    box_lanes: Vec<u32>,
    /// Per lane: the movement whose box lane it is (`NONE`: none).
    mov_of: Vec<u32>,
    /// Per slot: (box lane, entered at s, light code, room at entry).
    entry: Vec<(u32, f64, u8, bool)>,
    /// Per slot: (stand start s, NaN when none; refused head-ticks other group, same group;
    /// the tick it was last seen standing).
    open: Vec<(f64, u64, u64, u64)>,
    open_slots: Vec<u32>,
    /// Per slot, at the stand's start: the vehicle ahead on the exit lane (trip, its lane's
    /// node, its offset and speed, how long it has stood, its last refusal at a line) and the
    /// stander's plan tick; written at the stand's end with whether it planned again.
    lead: Vec<(String, u64)>,
    last_lights: Vec<[tc::Light; 2]>,
    rows: String,
    stuck_ticks: u64,
    ticks: u64,
}

impl BoxWatch {
    /// Free room at the start of lane `l`: to the rear of its last vehicle, or its length.
    fn room(c: &Core, l: u32) -> f32 {
        let mut r = c.net.lanes[l as usize].length;
        for &x in c.lists.lane(l) {
            let v = &c.veh[x as usize];
            if v.lane == l {
                r = r.min(v.s - v.trip.vehicle.length_m);
            }
        }
        r
    }

    fn close(&mut self, c: &Core, i: usize, now: f64) {
        use std::fmt::Write as _;
        let (start, other, same, _) = self.open[i];
        let (l, at, code, room) = self.entry[i];
        let net = &c.net;
        let m = &net.movements[self.mov_of[l as usize] as usize];
        let nd = |lane: u32| {
            let n = net.lanes[lane as usize].node;
            let id = net
                .segment_ids
                .get((n / 2) as usize)
                .copied()
                .unwrap_or(u32::MAX);
            format!("{id}:{}", n & 1)
        };
        let (lead, plan0) = std::mem::take(&mut self.lead[i]);
        let _ = writeln!(
            self.rows,
            "{},{},{},{},{:.0},{},{},{:.0},{:.0},{},{},{},{}",
            net.junction_ids[m.junction as usize],
            nd(m.from_lane),
            nd(m.to_lane),
            c.veh[i].trip.trip.0,
            at,
            ["green", "yellow", "all-red", "red", "none"][code as usize],
            u8::from(room),
            start,
            now - start,
            other,
            same,
            lead,
            u8::from(c.veh[i].plan_tick != plan0)
        );
        self.open[i].0 = f64::NAN;
    }

    fn tick(&mut self, c: &Core) {
        use traffic_core::rules::NONE;
        let net = &c.net;
        let now = c.now().as_secs_f64();
        if !self.ready {
            self.ready = true;
            self.mov_of = vec![NONE; net.lanes.len()];
            for (m, mv) in net.movements.iter().enumerate() {
                self.mov_of[mv.lane as usize] = m as u32;
            }
            self.box_lanes = (0..net.lanes.len() as u32)
                .filter(|&l| net.lanes[l as usize].is_box() && self.mov_of[l as usize] != NONE)
                .collect();
            self.last_lights = c.sig.iter().map(|s| s.lights).collect();
        }
        if self.entry.len() < c.veh.len() {
            self.entry.resize(c.veh.len(), (NONE, 0.0, 0, false));
            self.open.resize(c.veh.len(), (f64::NAN, 0, 0, 0));
            self.lead.resize(c.veh.len(), (String::new(), 0));
        }
        self.ticks += 1;
        for bi in 0..self.box_lanes.len() {
            let l = self.box_lanes[bi];
            let m = self.mov_of[l as usize];
            let mv = &net.movements[m as usize];
            let g = net.node_group[net.lanes[mv.from_lane as usize].node as usize] as usize;
            for &x in c.lists.lane(l) {
                let v = &c.veh[x as usize];
                if v.lane != l {
                    continue;
                }
                let i = x as usize;
                let len = v.trip.vehicle.length_m;
                if self.entry[i].0 != l {
                    let s = net.junctions[mv.junction as usize].signal;
                    let code = if s == NONE || g > 1 {
                        4
                    } else {
                        let ll = self.last_lights[s as usize];
                        match ll[g] {
                            tc::Light::Green => 0,
                            tc::Light::Yellow => 1,
                            tc::Light::Red if ll[1 - g] == tc::Light::Red => 2,
                            tc::Light::Red => 3,
                        }
                    };
                    self.entry[i] = (l, now, code, Self::room(c, mv.to_lane) >= len);
                }
                if v.v.abs() >= 0.05 || Self::room(c, mv.to_lane) >= len {
                    continue;
                }
                self.stuck_ticks += 1;
                if self.open[i].0.is_nan() {
                    self.open[i] = (now, 0, 0, 0);
                    self.open_slots.push(x);
                    let tl = mv.to_lane;
                    let lead = c
                        .lists
                        .lane(tl)
                        .iter()
                        .copied()
                        .rfind(|&y| c.veh[y as usize].lane == tl)
                        .or_else(|| c.lists.lane(tl).iter().copied().next_back());
                    let desc = lead.map_or("none".to_string(), |y| {
                        let u = &c.veh[y as usize];
                        let n = if u.lane == NONE {
                            u32::MAX
                        } else {
                            net.lanes[u.lane as usize].node
                        };
                        let id = net
                            .segment_ids
                            .get((n / 2) as usize)
                            .copied()
                            .unwrap_or(u32::MAX);
                        format!(
                            "trip {} on {id}:{} s {:.1} v {:.2} stood {:.0} refusal {:?}",
                            u.trip.trip.0,
                            n & 1,
                            u.s,
                            u.v,
                            u.stand_s,
                            c.grant_refusal(y as usize)
                        )
                    });
                    self.lead[i] = (desc, v.plan_tick);
                }
                // 20 s into the stand: what the stander asks for next.
                if (20.0..22.0).contains(&(now - self.open[i].0)) {
                    let (_, m2) = c.debug_want(i);
                    let nd = |lane: u32| {
                        let n = net.lanes[lane as usize].node;
                        let id = net
                            .segment_ids
                            .get((n / 2) as usize)
                            .copied()
                            .unwrap_or(u32::MAX);
                        format!("{id}:{}", n & 1)
                    };
                    let want = if m2 == NONE {
                        "none".to_string()
                    } else {
                        let w = &net.movements[m2 as usize];
                        format!(
                            "J{} {}>{} {:?}",
                            net.junction_ids[w.junction as usize],
                            nd(w.from_lane),
                            nd(w.to_lane),
                            w.kind
                        )
                    };
                    let fr = if v.frontier == NONE {
                        u32::MAX
                    } else {
                        net.junction_ids[v.frontier as usize]
                    };
                    let _ = write!(
                        self.lead[i].0,
                        "; at 20 s: frontier J{fr} wants {want} refusal {:?} commits {}",
                        c.grant_refusal(i),
                        v.ncommit
                    );
                }
                self.open[i].3 = self.ticks;
                for &xm in net.conflicts_of(m) {
                    let fl = net.movements[xm as usize].from_lane;
                    let Some(&h) = c
                        .lists
                        .lane(fl)
                        .iter()
                        .find(|&&y| c.veh[y as usize].lane == fl)
                    else {
                        continue;
                    };
                    if c.veh[h as usize].v < c.p.standing_speed
                        && c.grant_refusal(h as usize) == Some(2)
                        && c.debug_want(h as usize).1 == xm
                    {
                        if net.node_group[net.lanes[fl as usize].node as usize] as usize == g {
                            self.open[i].2 += 1;
                        } else {
                            self.open[i].1 += 1;
                        }
                    }
                }
            }
        }
        let mut k = 0;
        while k < self.open_slots.len() {
            let i = self.open_slots[k] as usize;
            if self.open[i].3 != self.ticks {
                self.close(c, i, now);
                self.open_slots.swap_remove(k);
            } else {
                k += 1;
            }
        }
        for (s, sig) in c.sig.iter().enumerate() {
            self.last_lights[s] = sig.lights;
        }
    }
}

impl Drop for BoxWatch {
    fn drop(&mut self) {
        let s = format!(
            "junction,from,to,trip,entered_s,entered_on,room_at_entry,stand_start_s,stand_s,refused_head_ticks_other_group,refused_head_ticks_same_group,ahead_at_start,planned_again\n{}# stuck vehicle-ticks {} of {} ticks; stands still open at the end: {}\n",
            self.rows,
            self.stuck_ticks,
            self.ticks,
            self.open_slots.len()
        );
        std::fs::write(&self.out, s).unwrap();
    }
}

/// `--green-stop-out FILE` (a measure; changes nothing): who stands on a green light and why.
/// Per tick, on every road lane whose approach shows green: every standing vehicle, and for each
/// standing group its first vehicle (the *blocker*) with the cause that holds it and the
/// vehicles standing behind it; how many answers (27.10) and asks begin at a flowing speed on a
/// green and end in a stop; how often a vehicle stands at a green line in a lane without a
/// movement to its next node and then leaves by that lane; and how many vehicles enter a road
/// in a lane that does not reach their next node.
#[derive(Default)]
struct GreenStop {
    out: String,
    /// Per cause: blocker ticks, the same after 10 s of green, followers' standing ticks,
    /// blocker ticks in the kerb lane of a road of two or more lanes.
    why: [[u64; 4]; GS_CAUSES.len()],
    standing: u64,
    standing_kerb: u64,
    on_green: u64,
    slow_askers: u64,
    veh_ticks: u64,
    ticks: u64,
    slots: Vec<GsSlot>,
    /// Answers begun / begun on green at >= 2 m/s / of those: stopped / slowed under half.
    ans: [u64; 4],
    /// Asks, likewise.
    asks: [u64; 4],
    /// Wrong-lane stands at a green line that then left by the same lane: count, seconds, the
    /// longest, in the kerb lane, going straight; and those that ended by a lane change.
    went: [f64; 6],
    /// Entries onto a road from a box: all, and in a lane that does not reach the next node,
    /// and of those on a road of at least 100 m whose line is a signal's.
    entries: [u64; 3],
    /// Crossings of a signal line: all, and by a vehicle that never stood on this approach.
    lines: [u64; 2],
    bails: String,
}

const GS_CAUSES: [&str; 13] = [
    "answering an asker (27.10)",
    "asker held at its place (27.10)",
    "wrong lane, at the line",
    "wrong lane, short of the line",
    "right lane, at the line: light",
    "right lane, at the line: conflict held",
    "right lane, at the line: gap",
    "right lane, at the line: no room beyond",
    "right lane, at the line: short exit chain",
    "right lane, at the line: no refusal (starting, hold)",
    "on its destination's road",
    "right lane, short of the line, asking",
    "right lane, short of the line, other",
];

#[derive(Clone, Copy)]
struct GsSlot {
    trip: u32,
    lane: u32,
    answer: (u32, f32, f32, bool),
    ask: (u32, f32, f32, bool),
    /// Ticks stood at the green line since first seen there in a wrong lane; kerb.
    stood: u32,
    kerb: bool,
    ever_stood: bool,
    missed: u8,
    in_tick: u64,
    in_wrong: bool,
    in_changes: u8,
    red_stand: bool,
    asked: bool,
}

impl Default for GsSlot {
    fn default() -> Self {
        let n = traffic_core::rules::NONE;
        Self {
            trip: n,
            lane: n,
            answer: (n, 0.0, 0.0, false),
            ask: (n, 0.0, 0.0, false),
            stood: 0,
            kerb: false,
            ever_stood: false,
            missed: 0,
            in_tick: 0,
            in_wrong: false,
            in_changes: 0,
            red_stand: false,
            asked: false,
        }
    }
}

impl GreenStop {
    fn episode(tally: &mut [u64; 4], o: &mut (u32, f32, f32, bool), now: u32, v: f32, green: bool) {
        let none = traffic_core::rules::NONE;
        if o.0 != none && o.0 == now {
            o.2 = o.2.min(v);
            return;
        }
        if o.0 != none && o.3 {
            tally[2] += u64::from(o.2 < 0.05);
            tally[3] += u64::from(o.2 < 0.5 * o.1);
        }
        if now != none {
            tally[0] += 1;
            let f = green && v >= 2.0;
            tally[1] += u64::from(f);
            *o = (now, v, v, f);
        } else {
            o.0 = none;
        }
    }

    fn tick(&mut self, c: &Core) {
        use traffic_core::junction::{approach_light, green_for_s};
        use traffic_core::net::TurnKind;
        use traffic_core::rules::NONE;
        use traffic_core::state::Phase;
        let net = &c.net;
        let dt = f64::from(c.tick_s());
        self.ticks += 1;
        if self.slots.len() < c.veh.len() {
            self.slots.resize(c.veh.len(), GsSlot::default());
        }
        let reaches = |lane: u32, next: u32| {
            net.movements_of_lane(lane)
                .iter()
                .any(|&m| net.edge_to[net.movements[m as usize].edge as usize] == next)
        };
        let next_of = |i: usize| {
            let v = &c.veh[i];
            let ix = v.route_pos as usize + v.ncommit as usize;
            if ix + 1 < v.route_len as usize {
                c.route_nodes(i)[ix + 1]
            } else {
                NONE
            }
        };
        let green = |l: u32| approach_light(net, &c.sig, l) == Some(tc::Light::Green);
        // Each vehicle's own episodes.
        for (i, v) in c.veh.iter().enumerate() {
            let s = &mut self.slots[i];
            if v.phase != Phase::Driving {
                if s.trip != NONE {
                    *s = GsSlot::default();
                }
                continue;
            }
            self.veh_ticks += 1;
            if s.trip != v.trip.trip.0 {
                *s = GsSlot {
                    trip: v.trip.trip.0,
                    lane: v.lane,
                    ..GsSlot::default()
                };
            }
            let ln = &net.lanes[v.lane as usize];
            let g = !ln.is_box() && green(v.lane);
            Self::episode(&mut self.ans, &mut s.answer, v.answer, v.v, g);
            Self::episode(&mut self.asks, &mut s.ask, v.ask_lane, v.v, g);
            if s.lane != v.lane {
                let was = &net.lanes[s.lane as usize];
                if ln.is_box() && !was.is_box() {
                    if approach_light(net, &c.sig, s.lane).is_some() {
                        self.lines[0] += 1;
                        self.lines[1] += u64::from(!s.ever_stood);
                    }
                    if s.stood > 0 {
                        let sec = f64::from(s.stood) * dt;
                        self.went[0] += 1.0;
                        self.went[1] += sec;
                        self.went[2] = self.went[2].max(sec);
                        self.went[3] += f64::from(u8::from(s.kerb));
                        let k = net.movements[ln.movement as usize].kind;
                        self.went[4] += f64::from(u8::from(k == TurnKind::Straight));
                    }
                } else if !ln.is_box() && !was.is_box() && ln.node == was.node && s.stood > 0 {
                    self.went[5] += 1.0;
                }
                if !ln.is_box() && ln.node != was.node {
                    let nx = next_of(i);
                    s.in_tick = self.ticks;
                    s.red_stand = false;
                    s.asked = false;
                    s.in_wrong = nx != NONE && !reaches(v.lane, nx);
                    s.in_changes = (0..net.node_lanes[ln.node as usize])
                        .filter(|&k| nx != NONE && reaches(net.lane_of(ln.node, k), nx))
                        .map(|k| k.abs_diff(ln.lane_no))
                        .min()
                        .unwrap_or(99);
                }
                if !ln.is_box() && was.is_box() {
                    self.entries[0] += 1;
                    let nx = next_of(i);
                    if nx != NONE && v.ncommit == 0 && !reaches(v.lane, nx) {
                        self.entries[1] += 1;
                        self.entries[2] += u64::from(
                            ln.length >= 100.0 && approach_light(net, &c.sig, v.lane).is_some(),
                        );
                    }
                }
                s.stood = 0;
                if ln.is_box() || ln.node != was.node {
                    s.ever_stood = false;
                }
                s.lane = v.lane;
            }
            s.ever_stood |= v.v < c.p.standing_speed;
            s.red_stand |= !g && v.v < c.p.standing_speed;
            s.asked |= v.ask_lane != NONE;
            if v.missed > s.missed {
                s.missed = v.missed;
                let (side, code, who) = c.lane_want(i);
                let wv = if who != NONE {
                    c.veh[who as usize].v
                } else {
                    -1.0
                };
                let _ = writeln!(
                    self.bails,
                    "{},{},{:.0},{:.1},{:.2},{},{},{},{side},{code},{wv:.2},{},{},{},{}",
                    v.trip.trip.0,
                    v.lane,
                    ln.length,
                    ln.length - v.s,
                    v.v,
                    self.ticks - s.in_tick,
                    u8::from(s.in_wrong),
                    s.in_changes,
                    u8::from(v.ask_lane != NONE),
                    u8::from(s.asked),
                    u8::from(s.red_stand),
                    v.missed
                );
            }
        }
        // The green lanes.
        let mut q: Vec<u32> = Vec::new();
        for l in 0..net.lanes.len() as u32 {
            let ln = &net.lanes[l as usize];
            if ln.is_box() || ln.is_lot() || ln.node == NONE || !green(l) {
                continue;
            }
            q.clear();
            q.extend(c.lists.lane(l).iter().copied().filter(|&x| {
                let v = &c.veh[x as usize];
                v.lane == l && v.phase == Phase::Driving
            }));
            if q.is_empty() {
                continue;
            }
            let late = green_for_s(net, &c.sig, l).is_some_and(|t| t >= 10.0);
            let n = net.node_lanes[ln.node as usize];
            let kerb = n >= 2 && ln.lane_no + 1 == n;
            let mut cause: Option<usize> = None;
            for (k, &x) in q.iter().enumerate() {
                let i = x as usize;
                let v = &c.veh[i];
                self.on_green += 1;
                self.slow_askers +=
                    u64::from(v.ask_lane != NONE && v.v >= c.p.standing_speed && v.v < 2.5);
                if v.v >= c.p.standing_speed {
                    cause = None;
                    continue;
                }
                self.standing += 1;
                self.standing_kerb += u64::from(kerb);
                let behind = k > 0 && cause.is_some() && {
                    let u = &c.veh[q[k - 1] as usize];
                    u.s - u.trip.vehicle.length_m - v.s < 8.0
                };
                let nx = next_of(i);
                let to_end = ln.length - v.s;
                let at_line = k == 0 && to_end < c.p.stop_zone_m;
                let wrong = nx != NONE && v.ncommit == 0 && !reaches(l, nx);
                if at_line && (wrong || self.slots[i].stood > 0) {
                    self.slots[i].stood += 1;
                    self.slots[i].kerb = kerb;
                }
                if behind {
                    self.why[cause.unwrap()][2] += 1;
                    continue;
                }
                let answered = || {
                    c.lists
                        .lane(v.ask_lane)
                        .iter()
                        .any(|&y| c.veh[y as usize].answer == x)
                };
                let w = if v.answer != NONE {
                    0
                } else if wrong && at_line {
                    2
                } else if v.ask_lane != NONE && answered() {
                    1
                } else if wrong {
                    3
                } else if v.ask_lane != NONE {
                    11
                } else if v.dest_node == ln.node && nx == NONE {
                    10
                } else if at_line {
                    match c.grant_refusal(i) {
                        Some(r @ 1..=5) => 3 + r as usize,
                        _ => 9,
                    }
                } else {
                    12
                };
                let e = &mut self.why[w];
                e[0] += 1;
                e[1] += u64::from(late);
                e[3] += u64::from(kerb);
                cause = Some(w);
            }
        }
    }
}

impl Drop for GreenStop {
    fn drop(&mut self) {
        let mut s = String::from("key,value\n");
        let mut put = |k: &str, v: f64| {
            let _ = writeln!(s, "{},{v}", k.replace(',', ";"));
        };
        put("ticks", self.ticks as f64);
        put("vehicle_ticks", self.veh_ticks as f64);
        put("on_green_ticks", self.on_green as f64);
        put("standing_on_green_ticks", self.standing as f64);
        put("standing_on_green_kerb_ticks", self.standing_kerb as f64);
        put("asker_creep_on_green_ticks", self.slow_askers as f64);
        for (k, n) in GS_CAUSES.iter().enumerate() {
            for (j, m) in ["blocker", "blocker_after_10s", "behind_it", "blocker_kerb"]
                .iter()
                .enumerate()
            {
                put(&format!("why {k:02} {n} | {m}"), self.why[k][j] as f64);
            }
        }
        for (a, t) in [("answers", self.ans), ("asks", self.asks)] {
            for (n, v) in [
                "all",
                "flowing_on_green",
                "of_those_stopped",
                "of_those_halved",
            ]
            .iter()
            .zip(t)
            {
                put(&format!("{a} {n}"), v as f64);
            }
        }
        for (n, v) in [
            "count",
            "seconds",
            "longest_s",
            "in_kerb_lane",
            "went_straight",
            "ended_by_lane_change",
        ]
        .iter()
        .zip(self.went)
        {
            put(&format!("stood_wrong_on_green_then_went {n}"), v);
        }
        for (n, v) in ["all", "wrong_lane", "wrong_lane_signal_road_100m"]
            .iter()
            .zip(self.entries)
        {
            put(&format!("road_entries {n}"), v as f64);
        }
        for (n, v) in ["all", "never_stood"].iter().zip(self.lines) {
            put(&format!("signal_lines_crossed {n}"), v as f64);
        }
        std::fs::write(&self.out, s).unwrap();
        std::fs::write(format!("{}.bails", self.out), &self.bails).unwrap();
    }
}
