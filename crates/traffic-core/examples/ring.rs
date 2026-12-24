//! CONTRACT 19.6 on the bench: the smallest network that makes the ring of full lanes.
//!
//! Four signalled junctions at the corners of a square block of `--side` m, a ring segment
//! between neighbours (one lane each way) and at each corner one arm from outside of `--alen`
//! m pointing straight into the next ring lane, counter-clockwise: corner 0 (0, 0) its west
//! arm, corner 1 (side, 0) its south arm, corner 2 (side, side) its east arm, corner 3
//! (0, side) its north arm. Every trip from arm k goes to the middle of the ring lane after
//! next (corner k+1 to k+2): it drives one ring lane to its end and turns left into the next,
//! so every ring lane's head wants the next ring lane. Above the corners' capacity the four
//! ring lanes fill; without CONTRACT 19.6 they lock.
//!
//! `--shape turnback` (CONTRACT 19.6 with 19.10): one segment of `--len` m (63, as day c's
//! 132) with two lanes each way between two signalled junctions A (0, 0) and B (len, 0); at A
//! an arm from the west and one from the south, at B one from the east and one from the
//! north. Arm 0 (south, turning right at A) goes to the middle of B-to-A: along A-to-B and
//! back at B; arm 1 (north, turning right at B) to the middle of A-to-B: along B-to-A and back
//! at A. The feeds are in the other signal group than the turn backs (fed straight in from
//! west and east, the turn backs starved the straight: `docs/s7_runs/ring_turnback_straight_feed.md`).
//! The planner's turn-back penalty is
//! `--turn-back-penalty` (0 by default in this shape: day c's row of 19.10). Each direction's
//! turn-back lane (lane 0) then holds heads that want the other direction's: a ring of two.
//!
//! Measures per seed, over the window after `--warm` h: entries into the ring and deliveries
//! per arm and hour, the first time all four ring heads had stood 10 minutes (the lock),
//! the ring's vehicles standing over 10 minutes at the end, the rule's refusals and the
//! vehicle-seconds they cost, its re-plans with a movement left out, overlaps.
//!
//! usage: cargo run --release -p traffic-core --example ring -- [--seeds 5] [--hours 3]
//!        [--warm 1] [--rate 0.08] [--side 120] [--alen 600] [--tick 2] [--out docs/x.md]
//!        [--shape turnback] [--len 63] [--turn-back-penalty S]
// The demand (exponential gaps between trips) is this harness's, not the step's: CONTRACT
// 18.23 binds the core, so the platform's `ln` is allowed here.
#![allow(clippy::disallowed_methods)]

use std::collections::HashMap;
use std::fmt::Write as _;

use traffic_bench::checks::{CheckParams, Checker};
use traffic_bench::city::{from_layout, City, Dir, Layout, Movement, Turn};
use traffic_bench::driver::{run, Frame, Observer, RunOpts, Scenario};
use traffic_bench::frames::Schedule;
use traffic_bench::geom::{Bezier, P2};
use traffic_bench::network;
use traffic_bench::rng::Rng;
use traffic_bench::trips::{draw_vehicle, Input, Script};
use traffic_contract as tc;
use traffic_core::rules::route::{MeasuredTimes, RouteParams};
use traffic_core::rules::{Rules, SignalKind};
use traffic_core::{Config, Core};

/// A ring head standing this long, all four at once: the lock.
const LOCK_S: f64 = 600.0;

struct Opts {
    seeds: u64,
    hours: f64,
    warm_h: f64,
    rate: f64,
    side: f64,
    alen: f64,
    tick: f64,
    turnback: bool,
    len: f64,
    turn_back: Option<f32>,
    debug: bool,
}

/// A bench network: its layout, each arm's origins, and the ring lanes whose heads all
/// standing is the lock: (segment, direction, lane or any).
struct Bench {
    layout: Layout,
    origins: Vec<Vec<u32>>,
    ring: Vec<(u32, tc::Direction, Option<u8>)>,
}

fn arg(args: &[String], k: &str) -> Option<String> {
    args.iter()
        .position(|a| a == k)
        .and_then(|i| args.get(i + 1).cloned())
}

fn at(s: f64) -> tc::SimTime {
    tc::SimTime((s * 1e6).round() as u64)
}

/// The block: segments 0 to 3 the ring (corner k to k+1, a-to-b the ring's way), 4 to 7 the
/// arms (far end to corner k, a-to-b inbound). Origins per arm, destination k the middle of
/// ring lane k+1.
fn layout(o: &Opts) -> Bench {
    if o.turnback {
        return turnback(o);
    }
    let (s, a) = (o.side, o.alen);
    let mut l = Layout {
        junctions: vec![
            P2::new(0.0, 0.0),
            P2::new(s, 0.0),
            P2::new(s, s),
            P2::new(0.0, s),
            P2::new(-a, 0.0),
            P2::new(s, -a),
            P2::new(s + a, s),
            P2::new(0.0, s + a),
        ],
        ..Layout::default()
    };
    for k in 0..4u32 {
        l.segments.push((k, (k + 1) % 4, 1));
    }
    for k in 0..4u32 {
        l.segments.push((4 + k, k, 1));
    }
    l.signals = vec![0, 1, 2, 3];
    let mut origins = Vec::new();
    for k in 0..4u32 {
        let places: Vec<u32> = (0..10)
            .map(|q| {
                l.places
                    .push((4 + k, Dir::AtoB, 0.1 + 0.04 * q as f64, 1_000_000));
                l.places.len() as u32 - 1
            })
            .collect();
        origins.push(places);
    }
    for k in 0..4u32 {
        let dest: Vec<u32> = [0.45, 0.5, 0.55]
            .iter()
            .map(|&t| {
                l.places.push(((k + 1) % 4, Dir::AtoB, t, 1_000_000));
                l.places.len() as u32 - 1
            })
            .collect();
        l.destinations.push(dest);
    }
    Bench {
        layout: l,
        origins,
        ring: (0..4).map(|k| (k, tc::Direction::AToB, None)).collect(),
    }
}

/// The turn backs at both ends of segment `seg`, lane 0 into lane 0. `from_layout` makes a
/// turn back at dead ends only; the day's data has them at junctions too (CONTRACT 19.10).
/// The curve is a hairpin reaching 6 m past the stop line.
fn add_turn_backs(c: &mut City, seg: u32) {
    let s = c.segments[seg as usize].clone();
    for (j, din, dout) in [
        (s.junction_a, Dir::BtoA, Dir::AtoB),
        (s.junction_b, Dir::AtoB, Dir::BtoA),
    ] {
        let tin = s.lane_ends[din.idx()][0].stop_param;
        let tout = s.lane_ends[dout.idx()][0].start_param;
        let a = s.lane_point(din, 0, tin);
        let z = s.lane_point(dout, 0, tout);
        let d = s.travel_dir(din, tin).norm().scale(6.0);
        let curve = Bezier([a, a + d, z + d, z]);
        c.junctions[j as usize].movements.push(Movement {
            from_segment: seg,
            from_dir: din,
            from_lane: 0,
            to_segment: seg,
            to_dir: dout,
            to_lane: 0,
            turn: Turn::UTurn,
            length_m: curve.length(),
            curve,
        });
    }
}

/// The turn-back ring: segment 0 from A to B (two lanes each way), arms 1 (west, into A), 2
/// (east, into B), 3 (south, into A) and 4 (north, into B). Arm 0 starts on the south arm and
/// ends in the middle of B-to-A; arm 1 starts on the north arm and ends in the middle of A-to-B.
fn turnback(o: &Opts) -> Bench {
    let (len, a) = (o.len, o.alen);
    let mut l = Layout {
        junctions: vec![
            P2::new(0.0, 0.0),
            P2::new(len, 0.0),
            P2::new(-a, 0.0),
            P2::new(len + a, 0.0),
            P2::new(0.0, -a),
            P2::new(len, a),
        ],
        segments: vec![(0, 1, 2), (2, 0, 1), (3, 1, 1), (4, 0, 1), (5, 1, 1)],
        signals: vec![0, 1],
        ..Layout::default()
    };
    let mut origins = Vec::new();
    for seg in [3u32, 4] {
        let places: Vec<u32> = (0..10)
            .map(|q| {
                l.places
                    .push((seg, Dir::AtoB, 0.1 + 0.04 * q as f64, 1_000_000));
                l.places.len() as u32 - 1
            })
            .collect();
        origins.push(places);
    }
    for dir in [Dir::BtoA, Dir::AtoB] {
        let dest: Vec<u32> = [0.45, 0.5, 0.55]
            .iter()
            .map(|&t| {
                l.places.push((0, dir, t, 1_000_000));
                l.places.len() as u32 - 1
            })
            .collect();
        l.destinations.push(dest);
    }
    Bench {
        layout: l,
        origins,
        ring: vec![
            (0, tc::Direction::AToB, Some(0)),
            (0, tc::Direction::BToA, Some(0)),
        ],
    }
}

/// Trips: from each arm at `rate` per second, to its destination. Returns the script and
/// each trip's arm.
fn script(l: &Layout, origins: &[Vec<u32>], o: &Opts, seed: u64) -> (Script, Vec<u8>) {
    let end_s = o.hours * 3600.0;
    let mut trips = Vec::new();
    let mut created_at = Vec::new();
    let mut inputs = Vec::new();
    let mut arm = Vec::new();
    for (k, places) in origins.iter().enumerate() {
        let mut rng = Rng::new(seed).fork(0x5216 + k as u64);
        let mut t = 0.0;
        loop {
            t += -(1.0 - rng.f64()).ln() / o.rate;
            if t >= end_s {
                break;
            }
            let id = trips.len() as u32;
            let mut candidates = [tc::DestinationId(0); tc::MAX_CANDIDATES];
            candidates[0] = tc::DestinationId(k as u32);
            trips.push(tc::TripSpec {
                trip: tc::TripId(id),
                origin: tc::BuildingId(*rng.pick(places)),
                vehicle: draw_vehicle(&mut rng),
                candidates,
                candidate_count: 1,
                start: Default::default(),
                start_on: None,
            });
            arm.push(k as u8);
            created_at.push(at(t));
            inputs.push((at(t), Input::AddTrip(id)));
        }
    }
    inputs.sort_by_key(|(t, _)| *t);
    let script = Script {
        trips,
        created_at,
        inputs,
        initial_free: l.places.iter().map(|p| p.3).collect(),
    };
    (script, arm)
}

#[derive(Default)]
struct Obs {
    warm_s: f64,
    arm: Vec<u8>,
    ring: Vec<(u32, tc::Direction, Option<u8>)>,
    seen: Vec<bool>,
    entries: Vec<u32>,
    delivered: Vec<u32>,
    stand_since: HashMap<u32, f64>,
    first_lock: Option<f64>,
    /// At the last frame: the ring's vehicles standing over 10 minutes; all four heads so.
    ring_standing: u32,
    locked_at_end: bool,
}

impl Observer for Obs {
    fn frame(&mut self, f: &Frame, out: &tc::StepOutput) {
        let t = out.now.0 as f64 * 1e-6;
        let after = t >= self.warm_s;
        for e in out.events {
            if let tc::Event::Delivered { trip, .. } = e.event {
                if after {
                    self.delivered[self.arm[trip.0 as usize] as usize] += 1;
                }
            }
        }
        let mut head: Vec<Option<(f32, u32)>> = vec![None; self.ring.len()];
        let mut standing = 0u32;
        for v in out.vehicles {
            if v.state != tc::VehicleState::OnRoad && v.state != tc::VehicleState::InBox {
                self.stand_since.remove(&v.trip.0);
                continue;
            }
            let since = if v.speed_m_s < 0.05 {
                *self.stand_since.entry(v.trip.0).or_insert(t)
            } else {
                self.stand_since.remove(&v.trip.0);
                t
            };
            if let tc::Place::Road {
                segment,
                direction,
                lane,
                offset_m,
            } = v.place
            {
                let on_ring = self
                    .ring
                    .iter()
                    .any(|&(s, d, _)| s == segment && d == direction);
                if on_ring {
                    let tr = v.trip.0 as usize;
                    if self.seen.len() <= tr {
                        self.seen.resize(tr + 1, false);
                    }
                    if !self.seen[tr] {
                        self.seen[tr] = true;
                        if after {
                            self.entries[self.arm[tr] as usize] += 1;
                        }
                    }
                    for (k, &(s, d, ln)) in self.ring.iter().enumerate() {
                        if s == segment
                            && d == direction
                            && ln.is_none_or(|x| x == lane)
                            && head[k].is_none_or(|(o, _)| offset_m > o)
                        {
                            head[k] = Some((offset_m, v.trip.0));
                        }
                    }
                    if t - since >= LOCK_S {
                        standing += 1;
                    }
                }
            }
        }
        let locked = head.iter().all(|h| {
            h.is_some_and(|(_, tr)| self.stand_since.get(&tr).is_some_and(|&s| t - s >= LOCK_S))
        });
        if locked && self.first_lock.is_none() {
            self.first_lock = Some(t);
        }
        self.ring_standing = standing;
        self.locked_at_end = locked;
        let _ = f;
    }
}

struct Res {
    entries_h: Vec<f64>,
    delivered_h: Vec<f64>,
    first_lock: Option<f64>,
    ring_standing: u32,
    locked_at_end: bool,
    refusals: u64,
    refused_s: f64,
    replan_skips: u64,
    overlaps: u64,
    red: u64,
}

fn run_one(guard: bool, seed: u64, o: &Opts) -> Res {
    let b = layout(o);
    let mut city = from_layout(&b.layout);
    if o.turnback {
        add_turn_backs(&mut city, 0);
    }
    let (script, arm) = script(&b.layout, &b.origins, o, seed);
    let arms = b.origins.len();
    let end_s = o.hours * 3600.0;
    let sc = Scenario {
        network: network::to_network(&city),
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
    cfg.net.lots = false;
    let mut rules = Rules::lane3(SignalKind::Actuated);
    if let Some(x) = o.turn_back {
        rules.planner = Box::new(MeasuredTimes {
            params: RouteParams {
                turn_back_penalty_s: x,
                ..RouteParams::default()
            },
        });
    }
    let mut core = Core::new(cfg, rules);
    core.p.ring_guard = guard;
    let mut obs = Obs {
        warm_s: o.warm_h * 3600.0,
        arm,
        ring: b.ring,
        entries: vec![0; arms],
        delivered: vec![0; arms],
        ..Obs::default()
    };
    let mut checker = Checker::new(CheckParams::default());
    let opts = RunOpts::new(Schedule::FastestAt { fps: 30.0 });
    let _ = run(&mut core, &sc, &opts, &mut [&mut obs, &mut checker]);
    if o.debug {
        // The vehicles standing longest at the end, as the core sees them.
        let mut long: Vec<(u32, f64)> = obs
            .stand_since
            .iter()
            .filter(|(_, &s)| end_s - s >= LOCK_S)
            .map(|(&t, &s)| (t, s))
            .collect();
        long.sort_unstable_by(|a, b| a.1.total_cmp(&b.1).then(a.0.cmp(&b.0)));
        eprintln!(
            "seed {seed} guard {guard}: {} standing over 10 min",
            long.len()
        );
        for (t, s) in long.iter().take(6) {
            eprintln!("STANDING since {s:.0}: {}", core.debug_trip(*t));
        }
    }
    let window_h = o.hours - o.warm_h;
    use tc::TrafficStep;
    let red = core.output().stats.red_crossings;
    Res {
        entries_h: obs.entries.iter().map(|&n| n as f64 / window_h).collect(),
        delivered_h: obs.delivered.iter().map(|&n| n as f64 / window_h).collect(),
        first_lock: obs.first_lock,
        ring_standing: obs.ring_standing,
        locked_at_end: obs.locked_at_end,
        refusals: core.ring_refusals,
        refused_s: core.ring_refused_s,
        replan_skips: core.ring_replan_skips,
        overlaps: checker.overlaps(),
        red,
    }
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let num = |k: &str, d: f64| arg(&args, k).map_or(d, |x| x.parse().unwrap());
    let o = Opts {
        seeds: num("--seeds", 5.0) as u64,
        hours: num("--hours", 3.0),
        warm_h: num("--warm", 1.0),
        rate: num("--rate", 0.08),
        side: num("--side", 120.0),
        alen: num("--alen", 600.0),
        tick: num("--tick", 2.0),
        turnback: arg(&args, "--shape").is_some_and(|x| x == "turnback"),
        len: num("--len", 63.0),
        turn_back: arg(&args, "--turn-back-penalty").map(|x| x.parse().unwrap()),
        debug: args.iter().any(|a| a == "--debug"),
    };
    let o = Opts {
        turn_back: o.turn_back.or(if o.turnback { Some(0.0) } else { None }),
        ..o
    };
    let shape = if o.turnback {
        format!(
            "One segment of {} m, two lanes each way, between two signalled junctions, fed by a right turn from the side arms; each arm's trips turn back at the far one (turn-back penalty {} s)",
            o.len,
            o.turn_back.unwrap_or(0.0)
        )
    } else {
        format!("A square block of {} m, four signalled corners", o.side)
    };
    let mut s = String::new();
    let _ = writeln!(
        s,
        "# The ring of full lanes on the bench (CONTRACT 19.6)\n\nMade by `cargo run --release -p traffic-core --example ring -- {}`. {shape}, arms of {} m, {} trips per second per arm, {} seeds of {} h, measured over the last {} h, tick {} s.\n",
        args[1..].join(" "),
        o.alen,
        o.rate,
        o.seeds,
        o.hours,
        o.hours - o.warm_h,
        o.tick
    );
    let _ = writeln!(
        s,
        "| rule | seed | entries per hour by arm | delivered per hour by arm | lowest arm, delivered per hour | first lock (s) | ring vehicles standing over 10 min at the end | locked at the end | refusals | refused vehicle-seconds | re-plans with a movement left out | overlaps | red crossings |"
    );
    let _ = writeln!(s, "|---|---|---|---|---|---|---|---|---|---|---|---|---|");
    for guard in [false, true] {
        let mut low = f64::INFINITY;
        let mut locks = 0;
        let mut del = 0.0;
        for seed in 1..=o.seeds {
            let r = run_one(guard, seed, &o);
            let f = |a: &[f64]| {
                a.iter()
                    .map(|x| format!("{x:.0}"))
                    .collect::<Vec<_>>()
                    .join(" / ")
            };
            let lo = r.delivered_h.iter().copied().fold(f64::INFINITY, f64::min);
            low = low.min(lo);
            del += r.delivered_h.iter().sum::<f64>();
            if r.first_lock.is_some() {
                locks += 1;
            }
            let line = format!(
                "| {} | {seed} | {} | {} | {lo:.0} | {} | {} | {} | {} | {:.0} | {} | {} | {} |",
                if guard { "19.6 on" } else { "off" },
                f(&r.entries_h),
                f(&r.delivered_h),
                r.first_lock.map_or("never".into(), |t| format!("{t:.0}")),
                r.ring_standing,
                if r.locked_at_end { "yes" } else { "no" },
                r.refusals,
                r.refused_s,
                r.replan_skips,
                r.overlaps,
                r.red
            );
            eprintln!("{line}");
            let _ = writeln!(s, "{line}");
        }
        let _ = writeln!(
            s,
            "| {} | all | | delivered {:.0} per hour (mean over seeds) | {low:.0} (per-arm minimum) | locked in {locks} of {} seeds | | | | | | | |",
            if guard { "19.6 on" } else { "off" },
            del / o.seeds as f64,
            o.seeds
        );
    }
    match arg(&args, "--out") {
        Some(p) => std::fs::write(&p, &s).expect("write --out"),
        None => print!("{s}"),
    }
}
