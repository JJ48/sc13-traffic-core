//! D1: why a third of the trips on the test city end within 2 s of reaching a road
//! (`docs/d1_predictions.md`, `docs/d1_report.md`).
//!
//! The account's runs (milestone 3): `data-v0.2/`, pressure
//! signals, a 2 s tick, 4 threads, frames at 30 fps (8 simulated s), every hand-over
//! accepted. With the core's delivery trace on, every delivery is classified:
//! - `1-node`: handed over on another node than its seat group's (should not happen);
//! - `1-line`: handed over as the first vehicle stopped at the line, short of the curb;
//! - `1-behind`: the seat lies behind the plan's source (the origin's curb point) on the
//!   launch node, and the vehicle was handed over without driving to it;
//! - `2`: the seat lies ahead of the origin's curb point but behind where the launch put the
//!   vehicle's front (`max(curb, length + 0.1)`);
//! - `3`: the seat lies ahead of the launch point on the launch node (a genuine short
//!   drive), or on another node (a drive).
//!
//! With contract 0.9 (2.3, the candidate list is a priority order) it also counts, for
//! the chooser given by `--rule priority|old` (and `--skip-own`), the day as the baseline
//! does (a look at every tick, minutes floored; vehicles on the roads per hour) and
//! the distances of `baseline/trip_distances.json`: shortest paths along the centre
//! lines in the direction of travel, through the movements of `network/turns.json`, a seat
//! group reached from its side or from either side where `segments.json` says
//! `stop_from_either_direction`; "first place" is the origin's curb point, "last place"
//! the delivered seat group's (in its own direction: the core stops on one side only).
//!
//! usage: cargo run --release -p traffic-bench --example d1 -- [--dir data-v0.3]
//!        [--rule priority|old] [--skip-own] [--days baseline_a,baseline_b] [--hours H]
//!        [--out docs/d1_runs.md] [--csv DIR]

use std::cmp::Reverse;
use std::collections::{BinaryHeap, HashMap};
use std::fmt::Write as _;
use std::path::PathBuf;

use traffic_bench::driver::{run, Frame, Observer, RunOpts, Scenario, TickCtx};
use traffic_bench::frames::Schedule;
use traffic_bench::loader::{load_with, LoadOpts};
use traffic_bench::measures::Measures;
use traffic_bench::tcgeom::bez;
use traffic_bench::trips::Input;
use traffic_contract as tc;
use traffic_core::rules::destination::{CandidateOrder, ChooserParams, TimeAndSeats};
use traffic_core::rules::route::{MeasuredTimes, RouteParams};
use traffic_core::rules::{Rules, SignalKind};
use traffic_core::{Config, Core, DeliveryRecord};

/// The baseline's counting, as the recorder did it (confirmed by the people
/// who made the recordings): one look per frame, every 8 simulated seconds at 30 fps at the
/// fastest setting (the recorder polled more often, but the recorded program moves its
/// vehicles once per frame). A trip is seen on a road if a look found it on a road or in a
/// box; its record is gone at its end (delivered or cancelled, from the events, at the
/// tick). The recording gives both times in whole minutes: [`Look::minutes`]. Beside it,
/// the exact count: a look at every tick (`seen`).
struct Look {
    /// First tick (2 s) on a road.
    seen: Vec<Option<f64>>,
    /// First frame (8 s) on a road.
    seen_f: Vec<Option<f64>>,
    end: Vec<Option<f64>>,
}

impl Look {
    fn new(n: usize) -> Self {
        Look {
            seen: vec![None; n],
            seen_f: vec![None; n],
            end: vec![None; n],
        }
    }

    /// Seen at a frame and ended, the duration floored as the recording's: minute of the
    /// end less the minute of the first sighting, in minutes.
    fn minutes(&self, t: usize) -> Option<f64> {
        match (self.seen_f[t], self.end[t]) {
            (Some(a), Some(b)) => Some((b / 60.0).floor() - (a / 60.0).floor()),
            _ => None,
        }
    }

    /// Per hour of the window from `start`: the mean number of trips on the roads (seen,
    /// not yet ended), from the overlap of each trip's interval with the hour.
    fn on_roads(
        &self,
        seen: &[Option<f64>],
        start: f64,
        end_s: f64,
        keep: impl Fn(usize) -> bool,
    ) -> (f64, f64) {
        let nh = ((end_s - start) / 3600.0).ceil().max(1.0) as usize;
        let mut h = vec![0.0f64; nh];
        for t in (0..seen.len()).filter(|&t| keep(t)) {
            let Some(a) = seen[t] else {
                continue;
            };
            let b = self.end[t].unwrap_or(end_s).min(end_s);
            for (i, x) in h.iter_mut().enumerate() {
                let (h0, h1) = (start + i as f64 * 3600.0, start + (i + 1) as f64 * 3600.0);
                *x += (b.min(h1) - a.max(h0)).max(0.0) / 3600.0;
            }
        }
        let mean = h.iter().sum::<f64>() / nh as f64;
        (mean, h.iter().copied().fold(0.0, f64::max))
    }
}

impl Observer for Look {
    fn frame(&mut self, _f: &Frame, out: &tc::StepOutput) {
        let now = out.now.as_secs_f64();
        for v in out.vehicles {
            if matches!(v.state, tc::VehicleState::OnRoad | tc::VehicleState::InBox) {
                if let Some(x) = self.seen_f.get_mut(v.trip.0 as usize) {
                    x.get_or_insert(now);
                }
            }
        }
        for e in out.events {
            if let tc::Event::Delivered { trip, .. } | tc::Event::Cancelled { trip, .. } = e.event {
                if let Some(x) = self.end.get_mut(trip.0 as usize) {
                    x.get_or_insert(e.at.as_secs_f64());
                }
            }
        }
    }

    fn wants_ticks(&self) -> bool {
        true
    }

    fn tick(&mut self, _t: &TickCtx, out: &tc::StepOutput) {
        let now = out.now.as_secs_f64();
        for v in out.vehicles {
            if matches!(v.state, tc::VehicleState::OnRoad | tc::VehicleState::InBox) {
                if let Some(x) = self.seen.get_mut(v.trip.0 as usize) {
                    x.get_or_insert(now);
                }
            }
        }
    }
}

/// Shortest paths along the centre lines, as `trip_distances.json` counts them. A node is
/// a segment in one direction; `e2s[a * n + b]` is the distance from the end of node a to
/// the start of node b (junctions joined at their point at no cost).
struct Roads {
    n: usize,
    arc: Vec<[f32; 11]>,
    either: Vec<bool>,
    e2s: Vec<f32>,
}

impl Roads {
    fn new(net: &tc::Network, seg: &HashMap<u32, usize>, either_ids: &[u32]) -> Self {
        let n = net.segments.len() * 2;
        let node =
            |sid: u32, d: tc::Direction| seg[&sid] * 2 + matches!(d, tc::Direction::BToA) as usize;
        let mut succ: Vec<Vec<usize>> = vec![Vec::new(); n];
        for j in &net.junctions {
            for t in &j.turns {
                let (a, b) = (
                    node(t.from_segment.0, t.from_direction),
                    node(t.to_segment.0, t.to_direction),
                );
                if !succ[a].contains(&b) {
                    succ[a].push(b);
                }
            }
        }
        let arc: Vec<[f32; 11]> = net.segments.iter().map(|s| s.arc_length_at_param).collect();
        let len = |u: usize| arc[u / 2][10];
        let mut e2s = vec![f32::INFINITY; n * n];
        let mut heap = BinaryHeap::new();
        for a in 0..n {
            let d = &mut e2s[a * n..a * n + n];
            for &b in &succ[a] {
                d[b] = 0.0;
                heap.push(Reverse((0u32, b)));
            }
            // Distances in millimetres as integers for the heap's order.
            while let Some(Reverse((dm, u))) = heap.pop() {
                let du = dm as f32 / 1000.0;
                if du > d[u] + 1e-3 {
                    continue;
                }
                let next = du + len(u);
                for &w in &succ[u] {
                    if next < d[w] - 1e-3 {
                        d[w] = next;
                        heap.push(Reverse(((next * 1000.0) as u32, w)));
                    }
                }
            }
        }
        let mut either = vec![false; net.segments.len()];
        for id in either_ids {
            if let Some(&i) = seg.get(id) {
                either[i] = true;
            }
        }
        Roads {
            n,
            arc,
            either,
            e2s,
        }
    }

    fn s_at(&self, si: usize, param: f32) -> f32 {
        let a = &self.arc[si];
        let x = (param.clamp(0.0, 1.0) * 10.0).min(10.0);
        let i = (x.floor() as usize).min(9);
        a[i] + (a[i + 1] - a[i]) * (x - i as f32)
    }

    /// (node, distance from the node's start) of a curb point in its direction.
    fn at(&self, seg: &HashMap<u32, usize>, c: &tc::CurbAccess, flip: bool) -> (usize, f32) {
        let si = seg[&c.segment.0];
        let back = matches!(c.direction, tc::Direction::BToA) ^ flip;
        let s = self.s_at(si, c.param);
        (
            si * 2 + back as usize,
            if back { self.arc[si][10] - s } else { s },
        )
    }

    fn dist(&self, a: (usize, f32), b: (usize, f32)) -> f32 {
        if a.0 == b.0 && b.1 >= a.1 - 1e-3 {
            return (b.1 - a.1).max(0.0);
        }
        (self.arc[a.0 / 2][10] - a.1) + self.e2s[a.0 * self.n + b.0] + b.1
    }

    /// To a seat group: from its side, or from either side where the segment allows.
    fn to_group(&self, seg: &HashMap<u32, usize>, from: (usize, f32), c: &tc::CurbAccess) -> f32 {
        let d = self.dist(from, self.at(seg, c, false));
        if self.either[seg[&c.segment.0]] {
            d.min(self.dist(from, self.at(seg, c, true)))
        } else {
            d
        }
    }
}

/// The trip_distances percentiles: linear between order statistics.
fn pcts(v: &mut [f64]) -> String {
    v.sort_by(f64::total_cmp);
    [10.0, 25.0, 50.0, 75.0, 90.0]
        .iter()
        .map(|&p| {
            let x = lin(v, p);
            if x < 10.0 {
                format!("{x:.2}")
            } else {
                format!("{x:.0}")
            }
        })
        .collect::<Vec<_>>()
        .join(" / ")
}

fn rec_pcts(j: &serde_json::Value) -> String {
    ["p10", "p25", "p50", "p75", "p90"]
        .iter()
        .map(|k| {
            let x = j[*k].as_f64().unwrap_or(f64::NAN);
            if x < 10.0 {
                format!("{x:.2}")
            } else {
                format!("{x:.0}")
            }
        })
        .collect::<Vec<_>>()
        .join(" / ")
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

fn arg(args: &[String], k: &str) -> Option<String> {
    args.iter()
        .position(|a| a == k)
        .and_then(|i| args.get(i + 1).cloned())
}

/// A curb point's position in the world.
fn pos(net: &tc::Network, seg: &HashMap<u32, usize>, c: &tc::CurbAccess) -> Option<[f32; 2]> {
    seg.get(&c.segment.0)
        .map(|&i| bez(&net.segments[i].curve, c.param))
}

fn dist(a: [f32; 2], b: [f32; 2]) -> f32 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2)).sqrt()
}

fn dir(d: tc::Direction) -> &'static str {
    match d {
        tc::Direction::AToB => "a_to_b",
        tc::Direction::BToA => "b_to_a",
    }
}

fn class(r: &DeliveryRecord) -> &'static str {
    if r.node != r.dest_node || r.launch_node != r.dest_node {
        if r.node != r.dest_node {
            "1-node"
        } else {
            "3"
        }
    } else if r.by_line {
        "1-line"
    } else if r.dest_off < r.kerb_off - 0.01 {
        "1-behind"
    } else if r.dest_off < r.launch_off {
        "2"
    } else {
        "3"
    }
}

fn pct(v: &mut [f32], p: f64) -> f32 {
    if v.is_empty() {
        return f32::NAN;
    }
    v.sort_by(f32::total_cmp);
    v[((v.len() - 1) as f64 * p / 100.0).round() as usize]
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let dir_ = PathBuf::from(arg(&args, "--dir").unwrap_or_else(|| "data-v0.3".into()));
    let days: Vec<String> = arg(&args, "--days")
        .unwrap_or_else(|| "baseline_a,baseline_b".into())
        .split(',')
        .map(String::from)
        .collect();
    let hours: Option<f64> = arg(&args, "--hours").map(|h| h.parse().unwrap());
    let out = PathBuf::from(arg(&args, "--out").unwrap_or_else(|| "docs/d1_runs.md".into()));
    let csv_dir = arg(&args, "--csv").map(PathBuf::from);
    let tick = 2.0;
    // The staircase of CONTRACT 0.10 (section 15), one change at a time:
    // 0 the priority order with the old stand-ins (start at the origin's first seat group,
    //   own building allowed, rule 4.1 in the replay, the planner's horizon, one side);
    // 1 + start at the lot's connector (15.6) and no trip to its own building (15.1);
    // 2 + the replay's seats (15.4); 3 + reachable means a route exists (15.2: no horizon);
    // 4 + a stop from either direction (15.5). Default 4.
    let step: u8 = arg(&args, "--step").map_or(4, |x| x.parse().unwrap());
    let skip_own = step >= 1 || args.iter().any(|a| a == "--skip-own");
    // The planner's horizon (`RouteParams::horizon_s`; none by default since contract 0.10,
    // so steps 0 to 2 set the former 21,600 s).
    let horizon: Option<f32> = arg(&args, "--horizon")
        .map(|h| h.parse().unwrap())
        .or((step < 3).then_some(21_600.0));
    let rule = arg(&args, "--rule").unwrap_or_else(|| "priority".into());
    let order = match rule.as_str() {
        "priority" => CandidateOrder::Priority,
        "old" => CandidateOrder::Penalty,
        r => panic!("--rule priority|old, not {r}"),
    };
    let read_json = |rel: &str| -> Option<serde_json::Value> {
        let f = std::fs::read_to_string(dir_.join(rel)).ok()?;
        serde_json::from_str(&f).ok()
    };
    let either_ids: Vec<u32> = read_json("network/segments.json")
        .and_then(|j| {
            j["segments"].as_array().map(|a| {
                a.iter()
                    .filter(|s| s["stop_from_either_direction"].as_bool() == Some(true))
                    .filter_map(|s| s["id"].as_u64().map(|x| x as u32))
                    .collect()
            })
        })
        .unwrap_or_default();
    let recorded = read_json("baseline/trip_distances.json");

    let data = load_with(
        &dir_,
        &LoadOpts {
            start_at_seat_group: step < 1,
            one_side_only: step < 4,
            ..LoadOpts::default()
        },
    )
    .expect("load the dataset");
    let net = &data.network;
    let seg: HashMap<u32, usize> = net
        .segments
        .iter()
        .enumerate()
        .map(|(i, s)| (s.id.0, i))
        .collect();
    let dest: HashMap<u32, usize> = net
        .destinations
        .iter()
        .enumerate()
        .map(|(i, d)| (d.id.0, i))
        .collect();
    let bld: HashMap<u32, usize> = net
        .buildings
        .iter()
        .enumerate()
        .map(|(i, b)| (b.id.0, i))
        .collect();
    let roads = Roads::new(net, &seg, &either_ids);

    let mut md = String::new();
    let _ = writeln!(
        md,
        "# D1: deliveries on the test city, classified\n\nGenerated by `cargo run --release -p traffic-bench --example d1 -- --dir {} --rule {rule} --step {step}{}{}`. Chooser: {}{}. Pressure signals, a {tick} s tick, 4 threads, 30 fps (8 simulated s per frame), every hand-over accepted, seed 1. Classes: see `crates/traffic-bench/examples/d1.rs`. \"Within 2 s\": handed over at most one tick after the launch.\n",
        dir_.display(),
        if skip_own { " --skip-own" } else { "" },
        horizon.map_or(String::new(), |h| format!(" --horizon {h}")),
        match order {
            CandidateOrder::Priority => "the priority order (contract 0.9, 2.3)",
            CandidateOrder::Penalty => "the old rule (nearest free seat over all ids, 600 s per place down the list)",
        },
        if skip_own { ", leaving out the origin's own seat groups" } else { "" },
    );
    for day in data.days.iter().filter(|d| days.contains(&d.name)) {
        let end_s = hours.map_or(day.window_s.1, |h| day.window_s.0 + h * 3600.0);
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
        let mut core = Core::new(
            Config {
                tick_s: tick,
                threads: 4,
                max_vehicles: 40_000,
                seed: 1,
                record_tick_hashes: false,
                ..Default::default()
            },
            {
                let mut r = Rules::lane3(SignalKind::Pressure);
                r.chooser = Box::new(TimeAndSeats {
                    params: ChooserParams {
                        order,
                        skip_origin_building: skip_own,
                        ..ChooserParams::default()
                    },
                });
                if let Some(h) = horizon {
                    r.planner = Box::new(MeasuredTimes {
                        params: RouteParams {
                            horizon_s: h,
                            ..RouteParams::default()
                        },
                    });
                }
                r
            },
        );
        core.p.replay_seats = step >= 2;
        core.enable_delivery_trace(200_000);
        let mut m = Measures::new(sc.script.trips.len());
        let mut look = Look::new(sc.script.trips.len());
        let _ = run(
            &mut core,
            &sc,
            &RunOpts::new(Schedule::FastestAt { fps: 30.0 }),
            &mut [&mut m, &mut look],
        );
        // The day by the baseline's counting: a look at every tick; durations exact and
        // floored to whole minutes as the recording gives them. All trips and without
        // same-segment trips. Vehicle-hours and the vehicles on the roads from the first
        // sighting to the trip's end, or to the window's end.
        let _ = writeln!(
            md,
            "## {} by the baseline's counting\n\nAs recorded: a look every frame (8 s), times floored to whole minutes. Exact: a look at every tick ({tick} s), times in seconds. \"Reached a road\": seen on a road or in a box at a look; \"finished\": reached a road and ended (delivered or cancelled) inside the window. Left out on both sides: trips never seen on a road (in the recording, seen only in a lot, or delivered without a drive when a building's queue grew past a limit; here, launched and delivered between two looks).

| trips | look, durations | reached a road | finished | duration p25 / p50 / p75 / p90 s | vehicle-hours | on the roads, mean of the hours / highest hour |\n|---|---|---|---|---|---|---|",
            day.name
        );
        let n_trips = sc.script.trips.len();
        for (label, nss) in [("all trips", false), ("without same-segment trips", true)] {
            let keep = |t: usize| !nss || !day.same_segment.get(t).copied().unwrap_or(false);
            for (read, floored) in [
                ("every frame, whole minutes (as recorded)", true),
                ("every tick, exact", false),
            ] {
                let seen = if floored { &look.seen_f } else { &look.seen };
                let (mean, top) = look.on_roads(seen, day.window_s.0, end_s, keep);
                let (mut reached, mut fin, mut d, mut vh) = (0usize, 0usize, Vec::new(), 0.0f64);
                for t in (0..n_trips).filter(|&t| keep(t)) {
                    let Some(a) = seen[t] else {
                        continue;
                    };
                    reached += 1;
                    vh += (look.end[t].unwrap_or(end_s).min(end_s) - a).max(0.0) / 3600.0;
                    if let Some(b) = look.end[t].filter(|&b| b <= end_s) {
                        fin += 1;
                        d.push(if floored {
                            60.0 * look.minutes(t).unwrap_or(f64::NAN)
                        } else {
                            b - a
                        });
                    }
                }
                d.sort_by(f64::total_cmp);
                let _ = writeln!(
                    md,
                    "| {label} | {read} | {reached} | {fin} | {:.0} / {:.0} / {:.0} / {:.0} | {vh:.0} | {mean:.0} / {top:.0} |",
                    lin(&d, 25.0),
                    lin(&d, 50.0),
                    lin(&d, 75.0),
                    lin(&d, 90.0)
                );
            }
        }
        // Short trips at the recording's resolution: all trips seen on a road at a frame
        // look and ended.
        let mins: Vec<f64> = (0..n_trips).filter_map(|t| look.minutes(t)).collect();
        let share = |x: f64| {
            100.0 * mins.iter().filter(|&&m| m <= x).count() as f64 / mins.len().max(1) as f64
        };
        let mut sorted = mins.clone();
        sorted.sort_by(f64::total_cmp);
        let rec_short = match day.name.as_str() {
            "baseline_a" => "30 of 32,938 (0.1 %) | 1.9 % / 4.6 % / 9.2 % / 16.1 % | 37",
            "baseline_b" => "103 of 36,267 (0.3 %) | 2.8 % / 5.0 % / 10.0 % / 19.4 % | 26",
            _ => "- | - | -",
        };
        let _ = writeln!(
            md,
            "\n| all trips seen on a road (a look every frame) and ended | 0 min | at most 1 / 2 / 5 / 10 min | median, min |\n|---|---|---|---|\n| this run ({}) | {} ({:.1} %) | {:.1} % / {:.1} % / {:.1} % / {:.1} % | {:.0} |\n| the recording (maintainer) | {rec_short} |",
            mins.len(),
            mins.iter().filter(|&&m| m <= 0.0).count(),
            share(0.0),
            share(1.0),
            share(2.0),
            share(5.0),
            share(10.0),
            lin(&sorted, 50.0)
        );
        md.push('\n');
        let recs = core.delivery_trace();
        let trips = &sc.script.trips;
        let origin_curb = |t: usize| {
            bld.get(&trips[t].origin.0)
                .and_then(|&b| net.buildings[b].curb)
        };
        let cand_of = |t: usize, seat: u32| -> usize {
            let tr = &trips[t];
            for (k, c) in tr
                .candidates
                .iter()
                .take(tr.candidate_count as usize)
                .enumerate()
            {
                if let Some(&d) = dest.get(&c.0) {
                    if net.destinations[d].seat_groups.contains(&seat) {
                        return k + 1;
                    }
                }
            }
            0
        };
        // Classify.
        let mut counts: Vec<(&str, usize, usize)> = Vec::new(); // class, all, not same-seg
        let mut by_cand: HashMap<usize, usize> = HashMap::new();
        let mut ahead: Vec<f32> = Vec::new();
        let mut behind: Vec<f32> = Vec::new();
        let mut short = 0usize;
        let mut csv = String::from("trip,origin_building,seat_building,same_segment,origin_segment,origin_direction,origin_param,launch_node,kerb_off,launch_off,seat_group,seat_segment,seat_direction,seat_param,candidate,dest_node,dest_off,along_m,launch_tick,deliver_tick,by_line,route_len,class\n");
        for r in recs {
            if r.deliver_tick > r.launch_tick + 1 {
                continue;
            }
            short += 1;
            let t = r.trip as usize;
            let same = day.same_segment.get(t).copied().unwrap_or(false);
            let c = class(r);
            match counts.iter_mut().find(|x| x.0 == c) {
                Some(x) => {
                    x.1 += 1;
                    x.2 += (!same) as usize;
                }
                None => counts.push((c, 1, (!same) as usize)),
            }
            *by_cand.entry(cand_of(t, r.seat)).or_default() += 1;
            let along = if r.launch_node == r.dest_node {
                r.dest_off - r.kerb_off
            } else {
                f32::NAN
            };
            if along.is_finite() {
                if along >= 0.0 {
                    ahead.push(along);
                } else {
                    behind.push(-along);
                }
            }
            if csv_dir.is_some() {
                let oc = origin_curb(t);
                let sg = &net.seat_groups[r.seat as usize];
                let _ = writeln!(
                    csv,
                    "{},{},{},{},{},{},{:.4},{},{:.1},{:.1},{},{},{},{:.4},{},{},{:.1},{:.1},{},{},{},{},{}",
                    r.trip,
                    trips[t].origin.0,
                    sg.building.0,
                    same as u8,
                    oc.map_or(0, |c| c.segment.0),
                    oc.map_or("-", |c| dir(c.direction)),
                    oc.map_or(f32::NAN, |c| c.param),
                    r.launch_node,
                    r.kerb_off,
                    r.launch_off,
                    sg.id.0,
                    sg.curb.segment.0,
                    dir(sg.curb.direction),
                    sg.curb.param,
                    cand_of(t, r.seat),
                    r.dest_node,
                    r.dest_off,
                    along,
                    r.launch_tick,
                    r.deliver_tick,
                    r.by_line as u8,
                    r.route_len,
                    c
                );
            }
        }
        counts.sort();
        let finished = recs.len();
        let _ = writeln!(
            md,
            "## {}\n\nDeliveries {finished}; within 2 s of the launch **{short}** ({:.1} %).\n\n| class | trips | without same-segment trips |\n|---|---|---|",
            day.name,
            100.0 * short as f64 / finished.max(1) as f64
        );
        for (c, n, ns) in &counts {
            let _ = writeln!(md, "| {c} | {n} | {ns} |");
        }
        let mut bc: Vec<_> = by_cand.into_iter().collect();
        bc.sort();
        let _ = writeln!(
            md,
            "\nThe seat's candidate (1 = first, 0 = not found): {}.\n",
            bc.iter()
                .map(|(k, n)| format!("{k}: {n}"))
                .collect::<Vec<_>>()
                .join(", ")
        );
        let _ = writeln!(
            md,
            "On the launch node, the seat's offset less the origin's curb offset: ahead (>= 0) {} trips, p50 / p90 / max {:.1} / {:.1} / {:.1} m; behind {} trips, p50 / p90 / max {:.1} / {:.1} / {:.1} m.\n",
            ahead.len(),
            pct(&mut ahead, 50.0),
            pct(&mut ahead, 90.0),
            pct(&mut ahead, 100.0),
            behind.len(),
            pct(&mut behind, 50.0),
            pct(&mut behind, 90.0),
            pct(&mut behind, 100.0)
        );
        // Over all deliveries: the straight distance from the origin's curb to the seat's.
        let mut d_all: Vec<f32> = Vec::new();
        for r in recs {
            let t = r.trip as usize;
            if let (Some(oc), sg) = (origin_curb(t), &net.seat_groups[r.seat as usize]) {
                if let (Some(a), Some(b)) = (pos(net, &seg, &oc), pos(net, &seg, &sg.curb)) {
                    d_all.push(dist(a, b));
                }
            }
        }
        let n_all = d_all.len();
        let within = |v: &[f32], x: f32| {
            100.0 * v.iter().filter(|&&d| d <= x).count() as f64 / v.len().max(1) as f64
        };
        let _ = writeln!(
            md,
            "Every delivery ({n_all}): straight distance from the origin's curb point to the chosen seat group's, p10 / p25 / p50 / p75 / p90 {:.0} / {:.0} / {:.0} / {:.0} / {:.0} m; within 50 m {:.1} %, 200 m {:.1} %, 1 km {:.1} %.\n",
            pct(&mut d_all, 10.0),
            pct(&mut d_all, 25.0),
            pct(&mut d_all, 50.0),
            pct(&mut d_all, 75.0),
            pct(&mut d_all, 90.0),
            within(&d_all, 50.0),
            within(&d_all, 200.0),
            within(&d_all, 1000.0)
        );
        // Every loaded trip: the nearest seat group of its first candidate.
        let mut d_first: Vec<f32> = Vec::new();
        let mut d_first_nss: Vec<f32> = Vec::new();
        for (t, tr) in trips.iter().enumerate() {
            let (Some(oc), Some(&d)) = (origin_curb(t), dest.get(&tr.candidates[0].0)) else {
                continue;
            };
            let Some(a) = pos(net, &seg, &oc) else {
                continue;
            };
            let best = net.destinations[d]
                .seat_groups
                .iter()
                .filter_map(|&g| pos(net, &seg, &net.seat_groups[g as usize].curb))
                .map(|b| dist(a, b))
                .fold(f32::INFINITY, f32::min);
            if best.is_finite() {
                d_first.push(best);
                if !day.same_segment.get(t).copied().unwrap_or(false) {
                    d_first_nss.push(best);
                }
            }
        }
        let _ = writeln!(
            md,
            "Every loaded trip ({}): the nearest seat group of its first candidate, straight from the origin's curb point: within 50 m {:.1} %, 200 m {:.1} %, 1 km {:.1} %; p50 {:.0} m. Without same-segment trips ({}): {:.1} %, {:.1} %, {:.1} %; p50 {:.0} m.\n",
            d_first.len(),
            within(&d_first, 50.0),
            within(&d_first, 200.0),
            within(&d_first, 1000.0),
            pct(&mut d_first, 50.0),
            d_first_nss.len(),
            within(&d_first_nss, 50.0),
            within(&d_first_nss, 200.0),
            within(&d_first_nss, 1000.0),
            pct(&mut d_first_nss, 50.0)
        );
        // The distances of `baseline/trip_distances.json`. Free seats as the host set them
        // at or before the trip's creation (the recording: at the last 30-minute instant at
        // or before the first sighting).
        let nt = trips.len();
        let mut by_time: Vec<usize> = (0..nt).collect();
        by_time.sort_by_key(|&t| sc.script.created_at[t].0);
        let mut free = sc.script.initial_free.clone();
        let mut k_in = 0usize;
        let mut near1 = vec![(f32::INFINITY, u32::MAX); nt];
        let mut near_any = vec![(f32::INFINITY, u32::MAX); nt];
        for &t in &by_time {
            let now = sc.script.created_at[t].0;
            while k_in < sc.script.inputs.len() && sc.script.inputs[k_in].0 .0 <= now {
                if let Input::SetFreeSeats {
                    seat_group,
                    free: f,
                } = &sc.script.inputs[k_in].1
                {
                    if let Some(x) = free.get_mut(*seat_group as usize) {
                        *x = *f;
                    }
                }
                k_in += 1;
            }
            let Some(oc) = origin_curb(t) else {
                continue;
            };
            let from = roads.at(&seg, &oc, false);
            let tr = &trips[t];
            for (k, c) in tr
                .candidates
                .iter()
                .take(tr.candidate_count as usize)
                .enumerate()
            {
                let Some(&d) = dest.get(&c.0) else {
                    continue;
                };
                for &g in &net.destinations[d].seat_groups {
                    if free.get(g as usize).copied().unwrap_or(0) == 0 {
                        continue;
                    }
                    let x = roads.to_group(&seg, from, &net.seat_groups[g as usize].curb);
                    if k == 0 && x < near1[t].0 {
                        near1[t] = (x, g);
                    }
                    if x < near_any[t].0 {
                        near_any[t] = (x, g);
                    }
                }
            }
        }
        // Ended on a segment and direction from which a seat group of the first id is
        // reached (the recording's "ended at a seat group of the first candidate").
        let first_on = |t: usize, at: &tc::CurbAccess| -> bool {
            let Some(&d) = dest.get(&trips[t].candidates[0].0) else {
                return false;
            };
            net.destinations[d].seat_groups.iter().any(|&g| {
                let c = &net.seat_groups[g as usize].curb;
                c.segment == at.segment
                    && (c.direction == at.direction || roads.either[seg[&c.segment.0]])
            })
        };
        let rec = recorded
            .as_ref()
            .map(|j| j["days"][day.name.as_str()]["all"].clone())
            .unwrap_or(serde_json::Value::Null);
        let (mut sum_first, mut sum_trav) = (f64::NAN, f64::NAN);
        for (set, polled_only) in [
            (
                "seen on a road at a frame look and ended (the recording's set)",
                true,
            ),
            ("every delivery", false),
        ] {
            let (mut trav, mut n1, mut na, mut r1, mut ra) =
                (Vec::new(), Vec::new(), Vec::new(), Vec::new(), Vec::new());
            let (mut n, mut first_exact, mut first_seg, mut of, mut at0) = (0, 0, 0, 0, 0);
            let (mut at_near, mut w50, mut twice, mut at_any, mut of_any) = (0, 0, 0, 0, 0);
            for r in recs {
                let t = r.trip as usize;
                if polled_only && look.minutes(t).is_none() {
                    continue;
                }
                let Some(oc) = origin_curb(t) else {
                    continue;
                };
                let from = roads.at(&seg, &oc, false);
                let sg = &net.seat_groups[r.seat as usize];
                let last = roads.at(&seg, &sg.curb, false);
                let tv = roads.dist(from, last);
                n += 1;
                trav.push(tv as f64);
                first_exact += (cand_of(t, r.seat) == 1) as usize;
                first_seg += first_on(t, &sg.curb) as usize;
                let (d1, g1) = near1[t];
                if d1.is_finite() {
                    of += 1;
                    n1.push(d1 as f64);
                    if d1 > 0.0 {
                        r1.push((tv / d1) as f64);
                    } else {
                        at0 += 1;
                    }
                    let gc = &net.seat_groups[g1 as usize].curb;
                    let ended = gc.segment == sg.curb.segment;
                    let mut apart = f32::INFINITY;
                    for flip in [false, true] {
                        if flip && !roads.either[seg[&gc.segment.0]] {
                            continue;
                        }
                        let p1 = roads.at(&seg, gc, flip);
                        apart = apart.min(roads.dist(last, p1)).min(roads.dist(p1, last));
                    }
                    at_near += ended as usize;
                    w50 += (ended || apart <= 50.0) as usize;
                    twice += (tv > 2.0 * d1) as usize;
                }
                let (da, ga) = near_any[t];
                if da.is_finite() {
                    of_any += 1;
                    na.push(da as f64);
                    if da > 0.0 {
                        ra.push((tv / da) as f64);
                    }
                    at_any +=
                        (net.seat_groups[ga as usize].curb.segment == sg.curb.segment) as usize;
                }
            }
            let sh = |a: usize, b: usize| format!("{:.1} %", 100.0 * a as f64 / b.max(1) as f64);
            let rs = |k: &str| {
                rec[k]
                    .as_f64()
                    .map_or("-".into(), |x| format!("{:.1} %", 100.0 * x))
            };
            let _ = writeln!(
                md,
                "### {}: distances, {set}\n\n{n} trips; {of} with a free seat group of the first id ({at0} of them at 0 m: their own building); along the centre lines (`docs/d1_report.md`).\n\n| p10 / p25 / p50 / p75 / p90 | this run | the recording (`trip_distances.json`) |\n|---|---|---|\n| travelled (m) | {} | {} |\n| nearest free seat group of the first id (m) | {} | {} |\n| nearest free seat group of any id (m) | {} | {} |\n| travelled / nearest of the first id | {} | {} |\n| travelled / nearest of any id | {} | {} |\n\n| share of trips | this run | the recording |\n|---|---|---|\n| delivered at a seat group of the first id | {} | - |\n| ended on a segment and direction holding a seat group of the first id (the recording's count) | {} | {} |\n| ended at the nearest free seat group of the first id (its segment) | {} | {} |\n| ... within 50 m of it | {} | {} |\n| travelled more than twice its distance | {} | {} |\n| ended at the nearest free seat group of any id | {} | {} |\n",
                day.name,
                pcts(&mut trav),
                rec_pcts(&rec["travelled_m"]),
                pcts(&mut n1),
                rec_pcts(&rec["nearest_free_seat_group_of_first_candidate_m"]),
                pcts(&mut na),
                rec_pcts(&rec["nearest_free_seat_group_of_any_candidate_m"]),
                pcts(&mut r1),
                rec_pcts(&rec["ratio_travelled_to_nearest_first_candidate"]),
                pcts(&mut ra),
                rec_pcts(&rec["ratio_travelled_to_nearest_any_candidate"]),
                sh(first_exact, n),
                sh(first_seg, n),
                rs("share_ended_at_a_seat_group_of_first_candidate"),
                sh(at_near, of),
                rs("share_ended_at_nearest_first_candidate_group"),
                sh(w50, of),
                rs("share_ended_within_50_m_of_it"),
                sh(twice, of),
                rs("share_travelled_more_than_twice_its_distance"),
                sh(at_any, of_any),
                rs("share_ended_at_nearest_free_seat_group_of_any_candidate"),
            );
            if polled_only {
                sum_first = 100.0 * first_seg as f64 / n.max(1) as f64;
                sum_trav = lin(&trav, 50.0);
            }
        }
        if let Some(dirp) = &csv_dir {
            let p = dirp.join(format!("d1_{}.csv", day.name));
            std::fs::write(&p, &csv).expect("write csv");
            eprintln!("wrote {}", p.display());
        }
        let cs = core.choice_stats();
        let pc = |x: u64| 100.0 * x as f64 / cs.choices.max(1) as f64;
        // One line for the staircase: all trips, a look every frame, minutes floored.
        {
            let mut d: Vec<f64> = (0..n_trips)
                .filter(|&t| look.end[t].is_some_and(|b| b <= end_s))
                .filter_map(|t| look.minutes(t))
                .collect();
            d.sort_by(f64::total_cmp);
            let vh: f64 = (0..n_trips)
                .filter_map(|t| {
                    look.seen_f[t]
                        .map(|a| (look.end[t].unwrap_or(end_s).min(end_s) - a).max(0.0) / 3600.0)
                })
                .sum();
            let zero =
                100.0 * d.iter().filter(|&&m| m <= 0.0).count() as f64 / d.len().max(1) as f64;
            let line = format!(
                "| {} | step {step} | {} | {:.0} / {:.0} / {:.0} / {:.0} | {vh:.0} | {zero:.1} % | {sum_first:.1} % | {sum_trav:.0} | {:.2} | {} |",
                day.name,
                d.len(),
                lin(&d, 25.0),
                lin(&d, 50.0),
                lin(&d, 75.0),
                lin(&d, 90.0),
                cs.choices as f64 / finished.max(1) as f64,
                cs.replay_kept,
            );
            let _ = writeln!(
                md,
                "### {}: the staircase line

| day | step | finished | duration p25 / p50 / p75 / p90 min | vehicle-hours | 0 min | ended at a first-id seat group | median travelled m | fresh choices per delivery | seats the replay kept |
|---|---|---|---|---|---|---|---|---|---|
{line}
",
                day.name
            );
            eprintln!("STAIR{line}");
        }
        let _ = writeln!(
            md,
            "### {}: where the fresh choices went

Counted when a vehicle without a seat commits to one (its launch, or a choice again after a lost seat, refusals or no route): {} choices. The first id: {} ({:.1} %). A later id, because no group of the ids before it had a free seat by the host's count: {} ({:.1} %); because the host's free seats there were all taken by this step's own vehicles: {} ({:.1} %); because a group with a seat free was passed over (unreachable, excluded after refusals, or the origin's own building): {} ({:.1} %).
",
            day.name,
            cs.choices,
            cs.first,
            pc(cs.first),
            cs.later_host_none,
            pc(cs.later_host_none),
            cs.later_taken,
            pc(cs.later_taken),
            cs.later_other,
            pc(cs.later_other)
        );
        eprintln!(
            "{}: deliveries {finished}, within 2 s {short}, {counts:?}",
            day.name
        );
    }
    std::fs::write(&out, md).expect("write the report");
    eprintln!("wrote {}", out.display());
}
