//! Is the turn rule's hysteresis tuned wrong? A controlled test on small networks
//! where flapping cannot hide (see `docs/h1_predictions.md`, written before the runs, and
//! `docs/h1_report.md`).
//!
//! Networks (all roads one lane, vehicles of the bench's types):
//! - origin: `--feeders` roads of `--olen` m with `--oplaces` kerb places each, joining a
//!   trunk at 30 degrees; the trunk leads to the diverge;
//! - routes leave the diverge at 30 degrees, run along at an offset and rejoin at the merge
//!   (A 1,280 m, B 1,361 m, C 1,200 m); half way along each, a crossing with a side street
//!   (300 m each side, 8 places each side) carrying `--cross` trips per second of its own
//!   traffic, not measured;
//! - the merge leads to a destination road of `--dlen` m, `--dlanes` lanes, `--dplaces`
//!   kerb places: the one destination;
//! - `two`: routes A and B, crossings are all-way stops; `signals`: the same with actuated
//!   two-group signals; `three`: A, B and C, all-way stops. `one`, `onesig` and `free` are
//!   for `--calibrate`.
//!
//! Demand: Poisson, the rate ramping linearly from `--r0` to `--r1` trips per second over
//! `--hours`, then 30 minutes with no new trips. Measures over the trips created during the
//! ramp: swing over blocks of 10 vehicles at the diverge, lopsided %, alternation period,
//! throughput, time in system, standing over 5 minutes, changes of mind and reversals.
//!
//! usage: cargo run --release -p traffic-core --example h1 -- [--nets two,signals,three]
//!        [--variants minimum,fixed,random,earlier,earlier100] [--seeds 20] [--r0 X]
//!        [--r1 X] [--hours H] [--out docs/h1_runs.md] [--calibrate RATE]
//!
//! A variant is a preset, optionally with overrides: `random+abs=40+rel=0` (keys: abs,
//! rel, spread, dwell, dspread, jitter, back, worse, reconsider, look, fresh; `inf` for
//! never), then optionally cost overrides after `|`: `earlier|quiet=120|tau=120` sets the
//! measured times' `quiet_s` and `relax_tau_s` (and `weight=`, `empty=1` for
//! `relax_only_empty`, `habit=1` for `relax_to_habit`, `hn=` for `habit_samples`).
// This harness's own network and demand use the platform's math: CONTRACT 18.23 binds the
// core, not the harness that feeds it.
#![allow(clippy::disallowed_methods)]

use std::fmt::Write as _;

use traffic_bench::city::{from_layout, City, Dir, Layout};
use traffic_bench::driver::{run, RunOpts, Scenario};
use traffic_bench::frames::Schedule;
use traffic_bench::geom::P2;
use traffic_bench::measures::Measures;
use traffic_bench::network;
use traffic_bench::rng::Rng;
use traffic_bench::stats::percentile_sorted;
use traffic_bench::trips::{draw_vehicle, Input, Script};
use traffic_contract as tc;
use traffic_core::rules::route_table::Tabled;
use traffic_core::rules::turn::Hysteresis;
use traffic_core::rules::{Rules, SignalKind};
use traffic_core::{trace_kind, Config, Core};

/// Length of the routes' middle part (m).
/// A side street's origin places and its destination places.
type SideStreet = (Vec<u32>, Vec<u32>);

const L: f64 = 1200.0;
/// Share bins (s).
const BIN_S: f64 = 60.0;
/// The swing's blocks: this many consecutive vehicles at the diverge; the trend is over
/// `BLOCK_HALF` blocks each side (70 vehicles).
const BLOCK: usize = 10;
const BLOCK_HALF: usize = 3;
/// Bins with fewer passes are left out of the share's measures.
const MIN_PASSES: u32 = 5;
/// Seconds of the run after the ramp with no new trips.
const DRAIN_S: f64 = 1800.0;

struct TestNet {
    name: &'static str,
    city: City,
    /// The first segment of each route (leaving the diverge), and its name.
    routes: Vec<(u32, String)>,
    origins: Vec<u32>,
    /// Each crossing's cross street: its origin places and its destination id.
    cross: Vec<(Vec<u32>, u32)>,
}

struct B {
    l: Layout,
}

/// What the route's crossing is.
#[derive(Clone, Copy, PartialEq)]
enum Crossing {
    None,
    Stop,
    Signal,
}

impl B {
    fn j(&mut self, x: f64, y: f64) -> u32 {
        self.l.junctions.push(P2::new(x, y));
        self.l.junctions.len() as u32 - 1
    }
    fn s(&mut self, a: u32, z: u32) -> u32 {
        self.l.segments.push((a, z, 1));
        self.l.segments.len() as u32 - 1
    }
    fn places(&mut self, seg: u32, n: usize, from: f64, to: f64) -> Vec<u32> {
        (0..n)
            .map(|k| {
                let t = from + (to - from) * k as f64 / n as f64;
                self.l.places.push((seg, Dir::AtoB, t, 1_000_000));
                self.l.places.len() as u32 - 1
            })
            .collect()
    }
    /// A route from `j0` (at x = 0) to `j1` (at x = L): out at 30 degrees to offset `y`,
    /// along, back at 30 degrees (`y` = 0: straight along). Half way along, a crossing with
    /// a side street (300 m each side, eight kerb places north, eight south: its own
    /// destination), an all-way stop or a signal. Returns the first segment, the length,
    /// and the side street's origins and destination places.
    fn route(
        &mut self,
        (j0, j1): (u32, u32),
        y: f64,
        crossing: Crossing,
    ) -> (u32, f64, Option<SideStreet>) {
        let dx = y.abs() / 30f64.to_radians().tan();
        let (prev, first, mut len) = if y == 0.0 {
            (j0, None, 0.0)
        } else {
            let p1 = self.j(dx, y);
            (p1, Some(self.s(j0, p1)), 4.0 * y.abs())
        };
        len += L - 2.0 * dx;
        let m = self.j(L / 2.0, y);
        let s1 = self.s(prev, m);
        let first = first.unwrap_or(s1);
        if y == 0.0 {
            self.s(m, j1);
        } else {
            let p2 = self.j(L - dx, y);
            self.s(m, p2);
            self.s(p2, j1);
        }
        let side = if crossing == Crossing::None {
            None
        } else {
            let n = self.j(L / 2.0, y + 300.0);
            let so = self.j(L / 2.0, y - 300.0);
            let sn = self.s(n, m);
            let ss = self.s(m, so);
            match crossing {
                Crossing::Stop => self.l.stops.push(m),
                _ => self.l.signals.push(m),
            }
            Some((self.places(sn, 8, 0.1, 0.8), self.places(ss, 8, 0.2, 0.9)))
        };
        (first, len, side)
    }
}

/// The origin and destination roads and the side streets' traffic (`--olen`, `--dlen`,
/// `--oplaces`, `--dplaces`, `--feeders`, `--dlanes`, `--cross`: trips per second on each
/// side street).
struct Geo {
    olen: f64,
    dlen: f64,
    oplaces: usize,
    dplaces: usize,
    feeders: usize,
    dlanes: u8,
    cross: f64,
}

fn geo() -> Geo {
    let args: Vec<String> = std::env::args().collect();
    let num = |k: &str, d: f64| arg(&args, k).map_or(d, |x| x.parse().unwrap());
    Geo {
        olen: num("--olen", 600.0),
        dlen: num("--dlen", 500.0),
        oplaces: num("--oplaces", 8.0) as usize,
        dplaces: num("--dplaces", 8.0) as usize,
        feeders: num("--feeders", 3.0) as usize,
        dlanes: num("--dlanes", 1.0) as u8,
        cross: num("--cross", 0.02),
    }
}

fn test_net(name: &str) -> TestNet {
    let mut b = B {
        l: Layout::default(),
    };
    let g = geo();
    let j0 = b.j(0.0, 0.0);
    let j1 = b.j(L, 0.0);
    let jd = b.j(L + g.dlen, 0.0);
    // The origin area: `feeders` roads of `olen` m with kerb places, joining a trunk to the
    // diverge every 300 m at 30 degrees. One lane takes about 165 launches per hour from
    // its kerbs (a launch from standstill holds it about 20 s), and a lane carries about
    // as many at these vehicles' accelerations, so the area has several feeders and nothing
    // turns sharply on the way.
    let mut feeders = Vec::new();
    let mut down = j0;
    let (c30, s30) = (30f64.to_radians().cos(), 30f64.to_radians().sin());
    for f in 0..g.feeders {
        let x = -300.0 * (f + 1) as f64;
        let xj = b.j(x, 0.0);
        b.s(xj, down);
        down = xj;
        let start = if f + 1 == g.feeders {
            b.j(x - g.olen, 0.0)
        } else {
            b.j(x - g.olen * c30, g.olen * s30)
        };
        feeders.push(b.s(start, xj));
    }
    b.l.segments.push((j1, jd, g.dlanes));
    let sd = b.l.segments.len() as u32 - 1;
    // Calibration nets: one route only, with its crossing (`one`, `onesig`), or none
    // (`free`).
    let crossing = match name {
        "signals" | "onesig" => Crossing::Signal,
        "free" => Crossing::None,
        _ => Crossing::Stop,
    };
    let mut routes = Vec::new();
    let mut sides = Vec::new();
    let mut ys = vec![(150.0, "A")];
    if !matches!(name, "one" | "onesig" | "free") {
        ys.push((-300.0, "B"));
    }
    if name == "three" {
        ys.push((0.0, "C"));
    }
    for (y, tag) in ys {
        let (first, len, side) = b.route((j0, j1), y, crossing);
        routes.push((first, format!("{tag} {len:.0} m")));
        sides.extend(side);
    }
    assert!(
        matches!(
            name,
            "two" | "signals" | "three" | "one" | "onesig" | "free"
        ),
        "unknown net {name}"
    );
    let mut origins = Vec::new();
    for &so in &feeders {
        origins.extend(b.places(so, g.oplaces, 0.1, 0.85));
    }
    let dest = b.places(sd, g.dplaces, 0.2, 0.9);
    b.l.destinations = vec![dest];
    let mut cross = Vec::new();
    for (o, d) in sides {
        b.l.destinations.push(d);
        cross.push((o, b.l.destinations.len() as u32 - 1));
    }
    let city = from_layout(&b.l);
    TestNet {
        name: match name {
            "two" => "two",
            "signals" => "signals",
            "three" => "three",
            "one" => "one",
            "onesig" => "onesig",
            _ => "free",
        },
        city,
        routes,
        origins,
        cross,
    }
}

/// Calibration: where the vehicles are at one moment (per segment direction and lane:
/// count, mean speed, the front-most offset; per junction box: count).
struct Snap {
    at_s: f64,
    done: bool,
    lanes: std::collections::BTreeMap<(u32, u8, u8), (u32, f64, f32)>,
    boxes: std::collections::BTreeMap<u32, u32>,
    waiting: u32,
}

impl traffic_bench::driver::Observer for Snap {
    fn frame(&mut self, _f: &traffic_bench::driver::Frame, out: &tc::StepOutput) {
        if self.done || out.now.as_secs_f64() < self.at_s {
            return;
        }
        self.done = true;
        for v in out.vehicles {
            match (v.state, v.place) {
                (
                    tc::VehicleState::OnRoad,
                    tc::Place::Road {
                        segment,
                        direction,
                        lane,
                        offset_m,
                    },
                ) => {
                    let e = self
                        .lanes
                        .entry((segment, direction.index() as u8, lane))
                        .or_insert((0, 0.0, 0.0));
                    e.0 += 1;
                    e.1 += v.speed_m_s as f64;
                    e.2 = e.2.max(offset_m);
                }
                (tc::VehicleState::InBox, tc::Place::Box { junction, .. }) => {
                    *self.boxes.entry(junction).or_insert(0) += 1;
                }
                (tc::VehicleState::WaitingAtOrigin, _) => self.waiting += 1,
                _ => {}
            }
        }
    }
}

fn at(s: f64) -> tc::SimTime {
    tc::SimTime((s * 1e6).round() as u64)
}

/// Trips at a rate ramping from `r0` to `r1` per second over `ramp_s`.
fn script(net: &TestNet, r0: f64, r1: f64, ramp_s: f64, seed: u64) -> Script {
    let mut rng = Rng::new(seed).fork(0x4831);
    let mut trips = Vec::new();
    let mut created_at = Vec::new();
    let mut inputs = Vec::new();
    let mut t = 0.0;
    loop {
        let rate = r0 + (r1 - r0) * (t / ramp_s).min(1.0);
        t += -(1.0 - rng.f64()).ln() / rate;
        if t >= ramp_s {
            break;
        }
        let id = trips.len() as u32;
        let mut candidates = [tc::DestinationId(0); tc::MAX_CANDIDATES];
        candidates[0] = tc::DestinationId(0);
        trips.push(tc::TripSpec {
            trip: tc::TripId(id),
            origin: tc::BuildingId(*rng.pick(&net.origins)),
            vehicle: draw_vehicle(&mut rng),
            candidates,
            candidate_count: 1,
            start: Default::default(),
            start_on: None,
        });
        created_at.push(at(t));
        inputs.push((at(t), Input::AddTrip(id)));
    }
    // The side streets: a constant rate each, over the whole run.
    let cr = geo().cross;
    for (k, (origins, dest)) in net.cross.iter().enumerate() {
        let mut rng = Rng::new(seed).fork(0x5100 + k as u64);
        let mut t = 0.0;
        if cr <= 0.0 {
            continue;
        }
        loop {
            t += -(1.0 - rng.f64()).ln() / cr;
            if t >= ramp_s + DRAIN_S {
                break;
            }
            let id = trips.len() as u32;
            let mut candidates = [tc::DestinationId(0); tc::MAX_CANDIDATES];
            candidates[0] = tc::DestinationId(*dest);
            trips.push(tc::TripSpec {
                trip: tc::TripId(id),
                origin: tc::BuildingId(*rng.pick(origins)),
                vehicle: draw_vehicle(&mut rng),
                candidates,
                candidate_count: 1,
                start: Default::default(),
                start_on: None,
            });
            created_at.push(at(t));
            inputs.push((at(t), Input::AddTrip(id)));
        }
    }
    inputs.sort_by_key(|(t, _)| *t);
    Script {
        trips,
        created_at,
        inputs,
        initial_free: net.city.buildings.iter().map(|b| b.seats).collect(),
    }
}

/// A preset with overrides (see the module docs); after `|`, the cost rule's overrides:
/// `random|quiet=300|tau=300` (`MeasuredTimes`: quiet_s, relax_tau_s; weight:
/// sample_weight; empty=1: relax_only_empty; habit=1: relax_to_habit; hn: habit_samples).
fn variant(spec: &str) -> Hysteresis {
    let turn = spec.split('|').next().unwrap();
    Hysteresis::from_spec(turn).unwrap_or_else(|e| panic!("{e}"))
}

fn planner(spec: &str) -> Tabled {
    let mut t = Tabled::default();
    for kv in spec.split('|').skip(1) {
        let (k, v) = kv.split_once('=').expect("key=value");
        let x: f32 = v.parse().expect("a number");
        let c = &mut t.base.costs.params;
        match k {
            "quiet" => c.quiet_s = x,
            "tau" => c.relax_tau_s = x,
            "weight" => c.sample_weight = x,
            "empty" => c.relax_only_empty = x != 0.0,
            "habit" => c.relax_to_habit = x != 0.0,
            "hn" => c.habit_samples = x,
            "blend" => c.habit_blend = x,
            _ => panic!("unknown cost key {k}"),
        }
    }
    t
}

/// One run's measures.
#[derive(Clone, Debug, Default)]
struct Res {
    /// Passes at the diverge per bin and route.
    bins: Vec<[u32; 3]>,
    swing: f64,
    raw: f64,
    period_s: f64,
    /// The same over 5-minute bins.
    tswing: f64,
    /// Share of passes in 10-minute bins where one route takes 90 % or more (from the
    /// first fifth of the ramp to its end), and the mean time between route A's swings
    /// from under 20 % to over 80 % of a 10-minute bin.
    lopsided: f64,
    alt_period_s: f64,
    created: usize,
    delivered: usize,
    /// Delivered per hour over the run.
    throughput: f64,
    tis_mean: f64,
    tis_p90: f64,
    stood5: f64,
    changes_per_trip: f64,
    changed_share: f64,
    reversals_per_k: f64,
    /// Share of the passes on each route.
    share: [f64; 3],
}

fn run_one(net: &TestNet, spec: &str, seed: u64, r0: f64, r1: f64, ramp_s: f64) -> Res {
    run_obs(net, spec, seed, (r0, r1, ramp_s), None)
}

fn run_obs(
    net: &TestNet,
    spec: &str,
    seed: u64,
    (r0, r1, ramp_s): (f64, f64, f64),
    snap: Option<&mut Snap>,
) -> Res {
    let sc = Scenario {
        network: network::to_network(&net.city),
        edit: None,
        script: script(net, r0, r1, ramp_s, seed),
        end_s: ramp_s + DRAIN_S,
        refuse_p: 0.0,
        host_seed: seed ^ 0xA5A5,
    };
    let mut step = Core::new(
        Config {
            tick_s: 2.0,
            threads: 1,
            max_vehicles: 8192,
            seed,
            ..Config::default()
        },
        Rules::lane3_with(
            SignalKind::Actuated,
            Box::new(planner(spec)),
            Box::new(variant(spec)),
        ),
    );
    step.enable_route_trace(4_000_000);
    let mut m = Measures::new(sc.script.trips.len());
    let opts = RunOpts::new(Schedule::FastestAt { fps: 30.0 });
    match snap {
        Some(sn) => {
            let _ = run(&mut step, &sc, &opts, &mut [&mut m, sn]);
        }
        None => {
            let _ = run(&mut step, &sc, &opts, &mut [&mut m]);
        }
    }
    let g = step.graph();
    let nr = net.routes.len();
    let route_of = |node: u32| {
        net.routes
            .iter()
            .position(|&(s, _)| s * 2 == node)
            .map(|k| k as u32)
    };
    let nbins = ((ramp_s + DRAIN_S) / BIN_S).ceil() as usize + 1;
    let mut bins = vec![[0u32; 3]; nbins];
    let trips = sc.script.trips.len();
    let mut passed = vec![false; trips];
    let mut changes = vec![0u32; trips];
    let mut reversals = 0usize;
    let mut seq: Vec<(f64, usize)> = Vec::new();
    for r in step.route_trace() {
        let t = r.trip as usize;
        match r.kind {
            trace_kind::PASS_ROUTE | trace_kind::PASS_TABLE => {
                if let Some(k) = route_of(g.edge_to[r.edge as usize]) {
                    let b = ((r.tick as f64 * 2.0) / BIN_S) as usize;
                    bins[b.min(nbins - 1)][k as usize] += 1;
                    seq.push((r.tick as f64 * 2.0, k as usize));
                    passed[t] = true;
                }
            }
            trace_kind::CHANGE => changes[t] += 1,
            trace_kind::REVERSAL => reversals += 1,
            _ => {}
        }
    }
    // The primary measure: blocks of BLOCK consecutive vehicles at the diverge.
    let blocks: Vec<(f64, [u32; 3], u32)> = seq
        .as_chunks::<BLOCK>()
        .0
        .iter()
        .map(|c| {
            let mut n = [0u32; 3];
            for &(_, k) in c {
                n[k] += 1;
            }
            let t = c.iter().map(|x| x.0).sum::<f64>() / c.len() as f64;
            (t, n, BLOCK as u32)
        })
        .collect();
    let (swing, raw, period_s) = flapping(&blocks, nr, BLOCK_HALF, BLOCK as u32);
    // The measure written first: time bins of 5 minutes (the 60 s bins of the first
    // version rarely held 5 passes at these flows).
    let five: Vec<(f64, [u32; 3], u32)> = bins
        .chunks(5)
        .enumerate()
        .map(|(i, c)| {
            let mut n = [0u32; 3];
            for b in c {
                for k in 0..3 {
                    n[k] += b[k];
                }
            }
            ((i as f64 + 0.5) * 5.0 * BIN_S, n, n[..nr].iter().sum())
        })
        .collect();
    let (tswing, _, _) = flapping(&five, nr, 3, MIN_PASSES);
    let (lopsided, alt_period_s) = alternation(&bins, nr, ramp_s);
    // Time in the system: creation to delivery; a trip not delivered counts to the end
    // (a lower bound).
    let end = ramp_s + DRAIN_S;
    let mut tis = Vec::with_capacity(trips);
    let mut delivered = 0;
    let mut stood5 = 0;
    let mut created = 0;
    for (t, c) in sc.script.created_at.iter().enumerate() {
        // The side streets' trips are not measured.
        if sc.script.trips[t].candidates[0].0 != 0 {
            continue;
        }
        created += 1;
        stood5 += m.stood_over_limit(t) as usize;
        let c = c.as_secs_f64();
        match m.finished_at(t) {
            Some(f) => {
                delivered += 1;
                tis.push(f.as_secs_f64() - c);
            }
            None => tis.push(end - c),
        }
    }
    tis.sort_by(|a, b| a.total_cmp(b));
    let n_passed = passed.iter().filter(|&&p| p).count().max(1);
    let tot: Vec<f64> = (0..3)
        .map(|k| bins.iter().map(|b| b[k] as f64).sum())
        .collect();
    let all: f64 = tot.iter().sum::<f64>().max(1.0);
    Res {
        swing,
        raw,
        period_s,
        tswing,
        lopsided,
        alt_period_s,
        created,
        delivered,
        throughput: delivered as f64 / (end / 3600.0),
        tis_mean: tis.iter().sum::<f64>() / tis.len().max(1) as f64,
        tis_p90: percentile_sorted(&tis, 90.0).unwrap_or(f64::NAN),
        stood5: stood5 as f64,
        changes_per_trip: changes.iter().map(|&c| c as f64).sum::<f64>() / n_passed as f64,
        changed_share: changes.iter().filter(|&&c| c > 0).count() as f64 / n_passed as f64,
        reversals_per_k: 1000.0 * reversals as f64 / n_passed as f64,
        share: [tot[0] / all, tot[1] / all, tot[2] / all],
        bins,
    }
}

/// The flapping of the stream's split over a series of points (time, passes per route,
/// passes): each route's share per point less its trend (the share over the `half`
/// points each side), over points with `min_n` passes or more. Returns (swing, raw,
/// period): `raw` is the RMS of that difference; `swing` is what is left of it after the
/// binomial noise of a point's few passes (sqrt of the mean of (difference² - p(1-p)/n), at
/// least 0), averaged over the routes (two routes: route A); `period` is the mean time
/// between two upward crossings of the difference (smoothed over 3 points, a crossing
/// counted when it passes +0.1 after -0.1), on the route with the largest swing (NaN:
/// fewer than two).
fn flapping(pts: &[(f64, [u32; 3], u32)], nr: usize, half: usize, min_n: u32) -> (f64, f64, f64) {
    let n = pts.len();
    let mut swing_sum = 0.0;
    let mut raw_sum = 0.0;
    let mut best = (-1.0, f64::NAN);
    let routes = if nr == 2 { 1 } else { nr };
    for r in 0..routes {
        let mut sq = 0.0;
        let mut ex = 0.0;
        let mut cnt = 0usize;
        let mut resid = vec![f64::NAN; n];
        for k in 0..n {
            let tot = pts[k].2;
            if tot < min_n || tot == 0 {
                continue;
            }
            let lo = k.saturating_sub(half);
            let hi = (k + half + 1).min(n);
            let (a, b): (u32, u32) =
                (lo..hi).fold((0, 0), |s, j| (s.0 + pts[j].1[r], s.1 + pts[j].2));
            let trend = a as f64 / b as f64;
            let d = pts[k].1[r] as f64 / tot as f64 - trend;
            resid[k] = d;
            sq += d * d;
            ex += d * d - trend * (1.0 - trend) / tot as f64;
            cnt += 1;
        }
        if cnt == 0 {
            continue;
        }
        let raw = (sq / cnt as f64).sqrt();
        let swing = (ex / cnt as f64).max(0.0).sqrt();
        raw_sum += raw;
        swing_sum += swing;
        let mut ups = Vec::new();
        let mut state = 0i8;
        for k in 0..n {
            if !resid[k].is_finite() {
                continue;
            }
            let w: Vec<f64> = (k.saturating_sub(1)..(k + 2).min(n))
                .map(|j| resid[j])
                .filter(|x| x.is_finite())
                .collect();
            let x = w.iter().sum::<f64>() / w.len() as f64;
            if x > 0.1 && state < 0 {
                ups.push(pts[k].0);
                state = 1;
            } else if x > 0.1 {
                state = 1;
            } else if x < -0.1 {
                state = -1;
            }
        }
        let period = if ups.len() >= 2 {
            (ups[ups.len() - 1] - ups[0]) / (ups.len() - 1) as f64
        } else {
            f64::NAN
        };
        if swing > best.0 {
            best = (swing, period);
        }
    }
    (swing_sum / routes as f64, raw_sum / routes as f64, best.1)
}

/// The slow alternation (see `Res::lopsided`).
fn alternation(bins: &[[u32; 3]], nr: usize, ramp_s: f64) -> (f64, f64) {
    let per = (600.0 / BIN_S) as usize;
    let first = (0.2 * ramp_s / 600.0).ceil() as usize;
    let last = (ramp_s / 600.0).floor() as usize;
    let mut lop = 0u32;
    let mut all = 0u32;
    let mut ups = Vec::new();
    let mut state = 0i8;
    for (i, c) in bins.chunks(per).enumerate() {
        if i < first || i >= last {
            continue;
        }
        let mut n = [0u32; 3];
        for b in c {
            for k in 0..3 {
                n[k] += b[k];
            }
        }
        let tot: u32 = n[..nr].iter().sum();
        if tot < MIN_PASSES {
            continue;
        }
        all += tot;
        if n[..nr].iter().any(|&x| x as f64 >= 0.9 * tot as f64) {
            lop += tot;
        }
        let a = n[0] as f64 / tot as f64;
        if a > 0.8 && state < 0 {
            ups.push(i as f64 * 600.0);
            state = 1;
        } else if a > 0.8 {
            state = 1;
        } else if a < 0.2 {
            state = -1;
        }
    }
    let period = if ups.len() >= 2 {
        (ups[ups.len() - 1] - ups[0]) / (ups.len() - 1) as f64
    } else {
        f64::NAN
    };
    (lop as f64 / all.max(1) as f64, period)
}

fn mean_sd(x: &[f64]) -> (f64, f64) {
    let v: Vec<f64> = x.iter().copied().filter(|x| x.is_finite()).collect();
    if v.is_empty() {
        return (f64::NAN, f64::NAN);
    }
    let m = v.iter().sum::<f64>() / v.len() as f64;
    let s = if v.len() > 1 {
        (v.iter().map(|x| (x - m) * (x - m)).sum::<f64>() / (v.len() - 1) as f64).sqrt()
    } else {
        0.0
    };
    (m, s)
}

fn arg<'a>(args: &'a [String], k: &str) -> Option<&'a str> {
    args.iter()
        .position(|a| a == k)
        .and_then(|i| args.get(i + 1))
        .map(|s| s.as_str())
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let num = |k: &str, d: f64| arg(&args, k).map_or(d, |x| x.parse().unwrap());
    let nets: Vec<String> = arg(&args, "--nets")
        .unwrap_or("two,signals,three")
        .split(',')
        .map(String::from)
        .collect();
    let variants: Vec<String> = arg(&args, "--variants")
        .unwrap_or("minimum,fixed,random,earlier,earlier100")
        .split(',')
        .map(String::from)
        .collect();
    let seeds = num("--seeds", 20.0) as u64;
    let (r0, r1, hours) = (
        num("--r0", 0.0111),
        num("--r1", 0.0556),
        num("--hours", 12.0),
    );
    let ramp_s = hours * 3600.0;
    let threads = std::thread::available_parallelism().map_or(4, |n| n.get());

    if let Some(rate) = arg(&args, "--calibrate") {
        // A constant rate, each net, the plain minimum and the fixed variant: deliveries
        // per hour per route in the second half.
        let rate: f64 = rate.parse().unwrap();
        for name in &nets {
            let net = test_net(name);
            for spec in ["minimum"] {
                let mut sn = Snap {
                    at_s: ramp_s / 2.0,
                    done: false,
                    lanes: Default::default(),
                    boxes: Default::default(),
                    waiting: 0,
                };
                let r = run_obs(&net, spec, 1, (rate, rate, ramp_s), Some(&mut sn));
                let mut top: Vec<_> = sn.lanes.iter().collect();
                top.sort_by_key(|x| std::cmp::Reverse(x.1 .0));
                let segs = &net.city.segments;
                let pos = |j: u32| net.city.junctions[j as usize].pos;
                for ((sg, d, ln), (c, sp, front)) in top.iter().take(10) {
                    let sgm = &segs[*sg as usize];
                    let (a, z) = (pos(sgm.junction_a), pos(sgm.junction_b));
                    println!(
                        "  seg {sg} dir {d} lane {ln} ({:.0},{:.0})->({:.0},{:.0}) {:.0} m: {c} vehicles, mean speed {:.2}, front at {front:.0} m",
                        a.x, a.y, z.x, z.y, sgm.length_m, sp / *c as f64
                    );
                }
                println!("  boxes {:?}; waiting at origin {}", sn.boxes, sn.waiting);
                let half = r.bins.len() / 2;
                let per_h: Vec<f64> = (0..net.routes.len())
                    .map(|k| {
                        r.bins[half..].iter().map(|b| b[k] as f64).sum::<f64>()
                            / ((r.bins.len() - half) as f64 * BIN_S / 3600.0)
                    })
                    .collect();
                println!(
                    "{name} {spec} rate {rate}/s ({:.0}/h): created {} delivered {} ({:.0}/h); passes per hour per route in the second half {:?}; time in system mean {:.0} p90 {:.0}; stood>5min {}",
                    rate * 3600.0,
                    r.created,
                    r.delivered,
                    r.throughput,
                    per_h.iter().map(|x| x.round()).collect::<Vec<_>>(),
                    r.tis_mean,
                    r.tis_p90,
                    r.stood5
                );
            }
        }
        return;
    }

    let mut md = String::new();
    let _ = writeln!(
        md,
        "# The turn rule's hysteresis on small networks\n\nGenerated by `cargo run --release -p traffic-core --example h1 -- {}`. Demand ramps from {r0} to {r1} trips per second ({:.0} to {:.0} per hour) over {hours} h, then {DRAIN_S:.0} s with no new trips; seeds 1 to {seeds}, the same for every variant; tick 2 s, 30 fps at the fastest setting, 1 thread per run. Each cell: mean ± standard deviation over the seeds.\n\nSwing: each route's share over blocks of {BLOCK} consecutive vehicles at the diverge, less its trend (the share over the {} vehicles around), RMS after the binomial noise of a block (0: no more flapping than vehicles choosing independently at random); two routes: route A; three: the mean over the routes. Raw: the same before the noise is taken out. Period: the mean time between upward crossings of that difference (seeds with fewer than two crossings left out; n given). Swing over 5-min bins: the same over 5-minute bins with 5 passes or more and a 35-minute trend (the first definition used 60 s bins, which rarely hold 5 passes at these flows). Time in system: creation to delivery, a trip not delivered by the end counted to the end. Changes and reversals per trip that passed the diverge.\n",
        args[1..].join(" "),
        r0 * 3600.0,
        r1 * 3600.0,
        BLOCK * (2 * BLOCK_HALF + 1)
    );
    for name in &nets {
        let net = test_net(name);
        let _ = writeln!(
            md,
            "## Network `{}`: routes {}\n",
            net.name,
            net.routes
                .iter()
                .map(|r| r.1.as_str())
                .collect::<Vec<_>>()
                .join(", ")
        );
        let _ = writeln!(md, "| variant | swing | raw | period s (n) | swing over 5-min bins | lopsided % | alternation period s (n) | trips created | delivered per h | time in system mean s | p90 s | stood > 5 min | changes per trip | trips changing % | reversals per 1,000 | share of passes per route % |\n|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|");
        let mut series = String::new();
        for spec in &variants {
            let jobs: Vec<u64> = (1..=seeds).collect();
            let mut res: Vec<(u64, Res)> = Vec::new();
            for chunk in jobs.chunks(threads) {
                let out: Vec<(u64, Res)> = std::thread::scope(|s| {
                    let hs: Vec<_> = chunk
                        .iter()
                        .map(|&seed| {
                            let net = &net;
                            s.spawn(move || (seed, run_one(net, spec, seed, r0, r1, ramp_s)))
                        })
                        .collect();
                    hs.into_iter().map(|h| h.join().unwrap()).collect()
                });
                res.extend(out);
            }
            res.sort_by_key(|r| r.0);
            let col =
                |f: &dyn Fn(&Res) -> f64| mean_sd(&res.iter().map(|r| f(&r.1)).collect::<Vec<_>>());
            let fmt = |(m, s): (f64, f64), d: usize| format!("{m:.d$} ± {s:.d$}");
            let periods = res.iter().filter(|r| r.1.period_s.is_finite()).count();
            let alts = res.iter().filter(|r| r.1.alt_period_s.is_finite()).count();
            let shares: Vec<String> = (0..net.routes.len())
                .map(|k| format!("{:.0}", 100.0 * col(&|r| r.share[k]).0))
                .collect();
            let _ = writeln!(
                md,
                "| {spec} | {} | {} | {} ({periods}) | {} | {} | {} ({alts}) | {:.0} | {} | {} | {} | {} | {} | {} | {} | {} |",
                fmt(col(&|r| r.swing), 3),
                fmt(col(&|r| r.raw), 3),
                fmt(col(&|r| r.period_s), 0),
                fmt(col(&|r| r.tswing), 3),
                fmt(col(&|r| 100.0 * r.lopsided), 1),
                fmt(col(&|r| r.alt_period_s), 0),
                col(&|r| r.created as f64).0,
                fmt(col(&|r| r.throughput), 1),
                fmt(col(&|r| r.tis_mean), 0),
                fmt(col(&|r| r.tis_p90), 0),
                fmt(col(&|r| r.stood5), 1),
                fmt(col(&|r| r.changes_per_trip), 2),
                fmt(col(&|r| 100.0 * r.changed_share), 1),
                fmt(col(&|r| r.reversals_per_k), 1),
                shares.join(" / ")
            );
            // Seed 1: route A's share per 5 minutes.
            let b = &res[0].1.bins;
            let five: Vec<String> = b
                .chunks(5)
                .map(|c| {
                    let a: u32 = c.iter().map(|x| x[0]).sum();
                    let t: u32 = c
                        .iter()
                        .map(|x| x[..net.routes.len()].iter().sum::<u32>())
                        .sum();
                    if t < 5 {
                        "-".into()
                    } else {
                        format!("{:.0}", 100.0 * a as f64 / t as f64)
                    }
                })
                .collect();
            let _ = writeln!(series, "- {spec}: {}", five.join(" "));
            let per_seed: Vec<String> = res
                .iter()
                .map(|(s, r)| format!("{s}: {:.3}", r.swing))
                .collect();
            let _ = writeln!(series, "  - swing per seed: {}", per_seed.join(", "));
            eprintln!(
                "{name} {spec}: swing {} lopsided {} alternation {} ({alts}) throughput {} tis {} p90 {} changes {}",
                fmt(col(&|r| r.swing), 3),
                fmt(col(&|r| 100.0 * r.lopsided), 1),
                fmt(col(&|r| r.alt_period_s), 0),
                fmt(col(&|r| r.throughput), 1),
                fmt(col(&|r| r.tis_mean), 0),
                fmt(col(&|r| r.tis_p90), 0),
                fmt(col(&|r| r.changes_per_trip), 2)
            );
        }
        let _ = writeln!(
            md,
            "\nSeed 1, route A's share of the passes per 5 minutes (%; `-`: fewer than 5 passes):\n\n{series}"
        );
    }
    let out = arg(&args, "--out").unwrap_or("docs/h1_runs.md");
    std::fs::write(out, md).expect("write the runs");
    eprintln!("wrote {out}");
}
