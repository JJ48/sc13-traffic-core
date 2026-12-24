//! CONTRACT 19.11 on the bench: a join from a lot that lands ahead of a vehicle holding a
//! right to cross (the lock replayed at junction 274, day c seed 4).
//!
//! A straight road from the west, one lane each way: a far end `--alen` m west of junction
//! 0 (two legs, uncontrolled), a link of `--gap` m to junction 1 (two legs, an all-way stop),
//! too short to stand in, then 300 m east to the far end. A building's lot exits onto the
//! west segment, its join point `--lotat` m before junction 0. Road trips start at kerbs on
//! the west segment's far part at `--rate` per second; the lot's trips at `--lotrate`. All go
//! east. A road vehicle is granted the chain through the short link while still approaching;
//! a join landing between it and the line becomes the head, and asks for the link's room
//! the holder has promised.
//!
//! Measures per seed, over the window after `--warm` h: deliveries per hour by source (road,
//! lot), the first time a vehicle on the west segment or the link had stood 10 minutes (the
//! lock), vehicles standing over 10 minutes at the end, the rule's give-backs, overlaps.
//!
//! usage: cargo run --release -p traffic-core --example joinlot -- [--seeds 5] [--hours 3]
//!        [--warm 1] [--rate 0.05] [--lotrate 0.02] [--lotat 40] [--gap 12] [--alen 600]
//!        [--tick 2] [--out docs/x.md]
// The demand (exponential gaps between trips) is this harness's, not the step's: CONTRACT
// 18.23 binds the core, so the platform's `ln` is allowed here.
#![allow(clippy::disallowed_methods)]

use std::collections::HashMap;
use std::fmt::Write as _;
use std::ops::Add as _;

use traffic_bench::checks::{CheckParams, Checker};
use traffic_bench::city::{from_layout, City, Dir, Layout, Lot, LotShape, LANE_WIDTH_M};
use traffic_bench::driver::{run, Frame, Observer, RunOpts, Scenario};
use traffic_bench::frames::Schedule;
use traffic_bench::geom::{Bezier, P2};
use traffic_bench::network;
use traffic_bench::rng::Rng;
use traffic_bench::trips::{draw_vehicle, Input, Script};
use traffic_contract as tc;
use traffic_core::rules::{Rules, SignalKind};
use traffic_core::{Config, Core};

/// A vehicle standing this long on the west segment or the link: the lock.
const LOCK_S: f64 = 600.0;

struct Opts {
    seeds: u64,
    hours: f64,
    warm_h: f64,
    rate: f64,
    lot_rate: f64,
    lot_at: f64,
    gap: f64,
    alen: f64,
    tick: f64,
    debug: bool,
}

fn arg(args: &[String], k: &str) -> Option<String> {
    args.iter()
        .position(|a| a == k)
        .and_then(|i| args.get(i + 1).cloned())
}

fn at(s: f64) -> tc::SimTime {
    tc::SimTime((s * 1e6).round() as u64)
}

/// Segments: 0 the west road (far end to junction 0), 1 the link, 2 the east road. Places:
/// the road origins, the lot's building, the destination's places.
struct Net {
    city: City,
    road: Vec<u32>,
    lot: u32,
}

fn build(o: &Opts) -> Net {
    let mut l = Layout {
        junctions: vec![
            P2::new(-o.alen, 0.0),
            P2::new(0.0, 0.0),
            P2::new(o.gap, 0.0),
            P2::new(o.gap + 300.0, 0.0),
        ],
        segments: vec![(0, 1, 1), (1, 2, 1), (2, 3, 1)],
        stops: vec![2],
        ..Layout::default()
    };
    let road: Vec<u32> = (0..10)
        .map(|q| {
            l.places
                .push((0, Dir::AtoB, 0.05 + 0.03 * q as f64, 1_000_000));
            l.places.len() as u32 - 1
        })
        .collect();
    // The lot's building: its exit (20 m on along the road) `lot_at` m before junction 0.
    let width = 20.0;
    l.places.push((
        0,
        Dir::AtoB,
        (o.alen - o.lot_at - width) / o.alen,
        1_000_000,
    ));
    let lot = l.places.len() as u32 - 1;
    let dest: Vec<u32> = [0.6, 0.7, 0.8]
        .iter()
        .map(|&t| {
            l.places.push((2, Dir::AtoB, t, 1_000_000));
            l.places.len() as u32 - 1
        })
        .collect();
    l.destinations.push(dest);
    let mut city = from_layout(&l);
    // The lot's shape, as j1's lot case.
    let depth = 12.0;
    let nodes = vec![
        P2::new(0.0, 0.0),
        P2::new(3.0, depth),
        P2::new(width - 3.0, depth),
        P2::new(width, 0.0),
    ];
    let curves = vec![
        (
            0,
            1,
            Bezier::hermite(nodes[0], P2::new(1.0, 0.3), nodes[1], P2::new(0.2, 1.0)),
        ),
        (1, 2, Bezier::line(nodes[1], nodes[2])),
        (
            2,
            3,
            Bezier::hermite(nodes[2], P2::new(0.2, -1.0), nodes[3], P2::new(1.0, -0.3)),
        ),
    ];
    city.lot_shapes.push(LotShape {
        id: 0,
        nodes,
        curves,
        entry_curve: 0,
        exit_curve: 2,
        exit_x: width,
    });
    let bd = &mut city.buildings[lot as usize];
    let sg = &city.segments[bd.segment as usize];
    let kerb = sg.lanes[bd.dir.idx()] - 1;
    let kerb_pt = sg.lane_point(bd.dir, kerb, bd.param);
    let x_axis = sg.travel_dir(bd.dir, bd.param);
    bd.exit_param = bd.param + width / sg.length_m;
    bd.lot = Some(Lot {
        shape: 0,
        origin: kerb_pt.add(x_axis.right().scale(LANE_WIDTH_M * 0.5)),
        x_axis,
    });
    Net { city, road, lot }
}

/// Trips from the road's kerbs at `rate` and from the lot at `lot_rate`, all to the east.
/// Returns the script and each trip's source (0 road, 1 lot).
fn script(n: &Net, o: &Opts, seed: u64) -> (Script, Vec<u8>) {
    let end_s = o.hours * 3600.0;
    let mut trips = Vec::new();
    let mut created_at = Vec::new();
    let mut inputs = Vec::new();
    let mut src = Vec::new();
    for (k, rate) in [o.rate, o.lot_rate].into_iter().enumerate() {
        let mut rng = Rng::new(seed).fork(0x1911 + k as u64);
        let mut t = 0.0;
        loop {
            t += -(1.0 - rng.f64()).ln() / rate;
            if t >= end_s {
                break;
            }
            let id = trips.len() as u32;
            let origin = if k == 0 { *rng.pick(&n.road) } else { n.lot };
            let mut candidates = [tc::DestinationId(0); tc::MAX_CANDIDATES];
            candidates[0] = tc::DestinationId(0);
            trips.push(tc::TripSpec {
                trip: tc::TripId(id),
                origin: tc::BuildingId(origin),
                vehicle: draw_vehicle(&mut rng),
                candidates,
                candidate_count: 1,
                start: Default::default(),
                start_on: None,
            });
            src.push(k as u8);
            created_at.push(at(t));
            inputs.push((at(t), Input::AddTrip(id)));
        }
    }
    inputs.sort_by_key(|(t, _)| *t);
    let initial_free = (0..n.city.buildings.len()).map(|_| 1_000_000).collect();
    let script = Script {
        trips,
        created_at,
        inputs,
        initial_free,
    };
    (script, src)
}

#[derive(Default)]
struct Obs {
    warm_s: f64,
    src: Vec<u8>,
    delivered: [u32; 2],
    stand_since: HashMap<u32, f64>,
    first_lock: Option<f64>,
    standing_end: u32,
}

impl Observer for Obs {
    fn frame(&mut self, f: &Frame, out: &tc::StepOutput) {
        let t = out.now.0 as f64 * 1e-6;
        for e in out.events {
            if let tc::Event::Delivered { trip, .. } = e.event {
                if t >= self.warm_s {
                    self.delivered[self.src[trip.0 as usize] as usize] += 1;
                }
            }
        }
        let mut standing = 0;
        for v in out.vehicles {
            let on = matches!(v.place, tc::Place::Road { segment, .. } if segment < 2)
                && (v.state == tc::VehicleState::OnRoad || v.state == tc::VehicleState::InBox);
            if !on {
                self.stand_since.remove(&v.trip.0);
                continue;
            }
            let since = if v.speed_m_s < 0.05 {
                *self.stand_since.entry(v.trip.0).or_insert(t)
            } else {
                self.stand_since.remove(&v.trip.0);
                t
            };
            if t - since >= LOCK_S {
                standing += 1;
                if self.first_lock.is_none() {
                    self.first_lock = Some(t);
                }
            }
        }
        self.standing_end = standing;
        let _ = f;
    }
}

struct Res {
    delivered_h: [f64; 2],
    first_lock: Option<f64>,
    standing_end: u32,
    give_backs: u64,
    head_refusals: u64,
    overlaps: u64,
}

fn run_one(on: bool, seed: u64, o: &Opts) -> Res {
    let n = build(o);
    let (script, src) = script(&n, o, seed);
    let end_s = o.hours * 3600.0;
    let sc = Scenario {
        network: network::to_network(&n.city),
        edit: None,
        script,
        end_s,
        refuse_p: 0.0,
        host_seed: seed ^ 0xA5A5,
    };
    let mut cfg = Config {
        tick_s: o.tick,
        threads: 1,
        max_vehicles: 65_536,
        seed,
        ..Config::default()
    };
    cfg.net.lots = true;
    let mut core = Core::new(cfg, Rules::lane3(SignalKind::Actuated));
    core.p.join_give_back = on;
    let mut obs = Obs {
        warm_s: o.warm_h * 3600.0,
        src,
        ..Obs::default()
    };
    let mut checker = Checker::new(CheckParams::default());
    let opts = RunOpts::new(Schedule::FastestAt { fps: 30.0 });
    let _ = run(&mut core, &sc, &opts, &mut [&mut obs, &mut checker]);
    let window_h = o.hours - o.warm_h;
    if o.debug {
        // The vehicles standing over 10 minutes at the end, as the core sees them.
        let mut long: Vec<(u32, f64)> = obs
            .stand_since
            .iter()
            .filter(|(_, &s)| end_s - s >= LOCK_S)
            .map(|(&t, &s)| (t, s))
            .collect();
        long.sort_unstable_by_key(|x| x.0);
        for (t, s) in long.iter().take(3) {
            eprintln!("STANDING since {s:.0}: {}", core.debug_trip(*t));
        }
    }
    Res {
        delivered_h: obs.delivered.map(|x| x as f64 / window_h),
        first_lock: obs.first_lock,
        standing_end: obs.standing_end,
        give_backs: core.join_give_backs,
        head_refusals: core.join_head_refusals,
        overlaps: checker.overlaps(),
    }
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let num = |k: &str, d: f64| arg(&args, k).map_or(d, |x| x.parse().unwrap());
    let o = Opts {
        seeds: num("--seeds", 5.0) as u64,
        hours: num("--hours", 3.0),
        warm_h: num("--warm", 1.0),
        rate: num("--rate", 0.05),
        lot_rate: num("--lotrate", 0.02),
        lot_at: num("--lotat", 40.0),
        gap: num("--gap", 12.0),
        alen: num("--alen", 600.0),
        tick: num("--tick", 2.0),
        debug: args.iter().any(|a| a == "--debug"),
    };
    let link = build(&o).city.segments[1].length_m;
    let mut s = String::new();
    let _ = writeln!(
        s,
        "# A join landing ahead of a vehicle holding a right to cross, on the bench (CONTRACT 19.11)\n\nMade by `cargo run --release -p traffic-core --example joinlot -- {}`. A west road of {} m into an uncontrolled two-leg junction, a link of {:.1} m (centre line) to an all-way stop, 300 m on; a lot's join point {} m before the first junction. Road trips {} per second, lot trips {} per second, all east; {} seeds of {} h, measured over the last {} h, tick {} s; main's rules.\n",
        args[1..].join(" "),
        o.alen,
        link,
        o.lot_at,
        o.rate,
        o.lot_rate,
        o.seeds,
        o.hours,
        o.hours - o.warm_h,
        o.tick
    );
    let _ = writeln!(
        s,
        "| rule | seed | delivered per hour, road / lot | lower source, per hour | first vehicle standing 10 min (s) | standing over 10 min at the end | give-backs | refusals in a join's tick | overlaps |"
    );
    let _ = writeln!(s, "|---|---|---|---|---|---|---|---|---|");
    for on in [false, true] {
        let name = if on { "19.11 on" } else { "off" };
        let (mut low, mut locks, mut del) = (f64::INFINITY, 0, 0.0);
        for seed in 1..=o.seeds {
            let r = run_one(on, seed, &o);
            let lo = r.delivered_h[0].min(r.delivered_h[1]);
            low = low.min(lo);
            del += r.delivered_h[0] + r.delivered_h[1];
            if r.first_lock.is_some() {
                locks += 1;
            }
            let line = format!(
                "| {name} | {seed} | {:.0} / {:.0} | {lo:.0} | {} | {} | {} | {} | {} |",
                r.delivered_h[0],
                r.delivered_h[1],
                r.first_lock.map_or("never".into(), |t| format!("{t:.0}")),
                r.standing_end,
                r.give_backs,
                r.head_refusals,
                r.overlaps
            );
            eprintln!("{line}");
            let _ = writeln!(s, "{line}");
        }
        let _ = writeln!(
            s,
            "| {name} | all | delivered {:.0} per hour (mean over seeds) | {low:.0} (lowest source-seed) | stood 10 min in {locks} of {} seeds | | | | |",
            del / o.seeds as f64,
            o.seeds
        );
    }
    match arg(&args, "--out") {
        Some(p) => std::fs::write(&p, &s).expect("write --out"),
        None => print!("{s}"),
    }
}
