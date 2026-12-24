//! E15: the bench's mock host (`e1/host.rs`) given the host's writer of 2026-12-07, to drive a
//! step the way the host now does and count what the host counted.
//!
//! usage: cargo run --release -p traffic-bench --example e15_host -- [--dir data-v0.4]
//!        [--day baseline_a] [--hours 1] [--threads 4] [--seed 1] [--out FILE]
//!
//! Frames of 8 s, ticks of 2 s, the host's build (`Core::host_default`, its record printed at the top), the following law's standing gap `--jam` (3.0 m)
//! (the host's gap of 3.0 m front to rear, 23.23; under S12 the law stops at `jam_spacing_m`
//! without undershooting it; stand-alone keeps `2.0 m` by default).
//! After each frame the host writes every vehicle the step handed back (its position, 23.27),
//! by its writer's rule:
//!
//! - a vehicle holding a right (released) is written where the step put it, its front beyond
//!   the line if so;
//! - a box vehicle up to its position at the curve's end;
//! - any other vehicle on a lane that ends at a box is held with its front at most 0.05 m
//!   short of the stop value (the lane's end), and every vehicle not released at least 3.0 m
//!   behind the rear of the one ahead on its lane (as written);
//!
//! and gives each vehicle it wrote elsewhere back to the step by `relocate` before the next
//! frame. "Released" is the hand-back's bit (23.28) where the step has it; before it, the
//! host's own look through the step's history (a grant held, `emb_history`), kept by the host
//! until the vehicle is in a box or on another lane.
//!
//! Counted, per drive: box conflicts (a vehicle in a box at the frame's end that was not in it
//! at its start, beside a vehicle that was in a conflicting box at the start, or stood
//! released with its front over its line toward a conflicting movement, and is still there);
//! the writer's put-backs by reason; vehicles with the front beyond the stop value and no
//! right; the step's refusals by why (the room beyond's share); throughput.
//!
//! What differs between the step's versions lives in `e15/shim.rs` (each version's own copy).
//!
//! E18 (CONTRACT 23.31): `--own-signals` gives the step the lights of every junction the host
//! may give (`host::own_signal_junctions`), with the full mode's default rule (the actuated
//! controller, 25.1); the host reads the two groups at every frame's end and passes no call
//! (the mock has no pedestrians and no other system). Without it the lights are the host's
//! recorded cycle. A row is written at `--snap-hours` (3) after the window's start and at the
//! end (`E18ROW` lines): delivered, the median trip, the landing pass, the heads standing at
//! one place an hour or more.

use std::collections::HashMap;
use std::fmt::Write as _;
use std::time::Instant;

use traffic_bench::loader::{load_with, LoadOpts};
use traffic_bench::trips::Input;
use traffic_contract::embedded::{EmbeddedStep, Handback, Relocated};
use traffic_contract::{Network, Place, TrafficStep, TripId};
use traffic_core::host::HOST_JAM_M;
use traffic_core::net::Net;
use traffic_core::rules::actuated::{Actuated, ActuatedParams};
use traffic_core::rules::following::{Idm, IdmParams};
use traffic_core::rules::{Rules, SignalKind, NONE};
use traffic_core::{Config, Core, StepParams};

#[path = "e15/corridor.rs"]
mod corridor;
#[path = "e1/host.rs"]
mod host;
#[path = "e15/shim.rs"]
mod shim;
#[path = "e1/three_hours.rs"]
mod three_hours;
use host::{run_frame, Drive, EmbHost, FrameIn, FrameOut, HostDay, TripPhase};

/// A signal's approaches: (segment, direction 0 a to b, group).
type Approaches = Vec<(u32, usize, usize)>;

/// The host's numbers.
const STOP_MARGIN_M: f32 = 0.05;
const GAP_M: f32 = 3.0;
const TOL_M: f32 = 1e-3;

fn arg(args: &[String], k: &str) -> Option<String> {
    args.iter()
        .position(|a| a == k)
        .and_then(|i| args.get(i + 1).cloned())
}

#[allow(clippy::too_many_arguments)]
fn new_core(
    net: &Network,
    host: &EmbHost,
    threads: usize,
    seed: u64,
    jam: f32,
    slack: Option<f32>,
    no_lc: bool,
    own: &[u32],
    own_kind: SignalKind,
    timing: Option<(f32, f32)>,
) -> Core {
    // The host's build (`Core::host_default`), so that the mock and a host run the same thing;
    // a bench switch that differs from it (`--jam`, `--slack`, `--no-lc`, `--signal-kind`)
    // builds from the same parts with that one change, and the record printed at the top
    // shows it.
    let host_build = jam == HOST_JAM_M
        && slack.is_none()
        && !no_lc
        && own_kind == SignalKind::Actuated
        && timing.is_none();
    let mut c = if host_build {
        Core::host_default(threads, 40_000, seed)
    } else {
        let mut p = StepParams {
            s_queue: jam,
            lane_changes: !no_lc,
            ..StepParams::host_default()
        };
        if let Some(m) = slack {
            shim::set_line_slack(&mut p, m);
        }
        let mut rules = Rules::host_default();
        rules.signals = Rules::lane3(own_kind).signals;
        // `--yellow Y --all-red R` (the own lights, actuated): the controller's yellow and
        // all-red, s; the rest of its table as 25.1's.
        if let Some((y, r)) = timing {
            let mut t = ActuatedParams::default();
            t.timing.yellow_s = y;
            t.timing.all_red_s = r;
            rules.signals = Box::new(Actuated { params: t });
        }
        rules.following = Box::new(Idm {
            params: IdmParams {
                jam_spacing_m: jam,
                ..Default::default()
            },
        });
        Core::with_params(Config::host_default(threads, 40_000, seed), p, rules)
    };
    c.set_own_signals(own);
    // E19 (CONTRACT 23.32 (a)): the routes the step's own, read by the build.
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

/// A place a lane head stands at: a lane, or a box (movement).
fn place_key(p: At) -> Option<(u8, u32, f32)> {
    match p {
        At::Lane(l, s) => Some((0, l, s)),
        At::Box(m, s) => Some((1, m, s)),
        At::Other => None,
    }
}

/// The host's position distance behind the front (23.27).
fn back_m(len: f32, front: f32) -> f32 {
    if front > 0.0 && front < len {
        front
    } else {
        0.5 * len
    }
}

/// A place as the host lists it: a road lane and the position on it, or a box (movement)
/// and the offset along its curve.
#[derive(Clone, Copy, PartialEq, Debug)]
enum At {
    Lane(u32, f32),
    Box(u32, f32),
    Other,
}

fn at_of(net: &Net, p: Place) -> At {
    match p {
        Place::Road {
            segment,
            direction,
            lane,
            offset_m,
        } => {
            let l = net.lane_of(Net::node_of(segment as usize, direction), lane);
            if l == NONE {
                At::Other
            } else {
                At::Lane(l, offset_m)
            }
        }
        Place::Box {
            junction,
            turn,
            offset_m,
        } => {
            let j = &net.junctions[junction as usize];
            (j.mov_off..j.mov_off + j.mov_len)
                .find(|&m| net.movements[m as usize].turn == turn)
                .map_or(At::Other, |m| At::Box(m, offset_m))
        }
        _ => At::Other,
    }
}

fn with_offset(p: Place, x: f32) -> Place {
    match p {
        Place::Road {
            segment,
            direction,
            lane,
            ..
        } => Place::Road {
            segment,
            direction,
            lane,
            offset_m: x,
        },
        Place::Box { junction, turn, .. } => Place::Box {
            junction,
            turn,
            offset_m: x,
        },
        p => p,
    }
}

/// Why the writer wrote a vehicle elsewhere.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Why {
    Line,
    Gap,
    BoxEnd,
    /// `--refuse-share`, `--refuse-moves`: an entry into a box the host does not take; the
    /// vehicle is given back at its frame-start place.
    Refused,
}

/// Box vehicles standing more than 30 frames (the step's view), by what holds them: the last
/// vehicle on the exit lane (its rear by the host's position leaving room or not), a vehicle
/// ahead in its box, one of another box into the same exit nearer to it, a host-moved vehicle
/// of either kind, the next line without a right for it, nothing.
#[derive(Default)]
struct BoxStands {
    /// trip -> frames in a row standing in a box.
    frames: HashMap<u32, u32>,
    exit_no_room: u64,
    exit_room_by_host: u64,
    /// Of the exit lane's last vehicles that hold: their rear's distance ahead of the box's end,
    /// by the step and by the host's position (pairs, m).
    exit_rears: Vec<(f32, f32)>,
    in_box: u64,
    same_exit: u64,
    host_moved: u64,
    line: u64,
    nothing: u64,
    examples: Vec<String>,
}

impl BoxStands {
    #[allow(clippy::too_many_arguments)]
    fn count(
        &mut self,
        a: &Core,
        f: u64,
        end: &HashMap<u32, At>,
        ty: &HashMap<u32, (f32, f32)>,
        gap: f32,
    ) {
        use traffic_core::state::{flag, Phase};
        let net = &a.net;
        let mut on_lane: HashMap<u32, Vec<(f32, usize)>> = HashMap::new();
        for (i, v) in a.veh.iter().enumerate() {
            if v.phase == Phase::Driving {
                on_lane.entry(v.lane).or_default().push((v.s, i));
            }
        }
        let thr = gap + 1.0;
        for (i, v) in a.veh.iter().enumerate() {
            if v.phase != Phase::Driving {
                continue;
            }
            let trip = v.trip.trip.0;
            let ln = &net.lanes[v.lane as usize];
            if !ln.is_box() || v.v >= 0.1 {
                self.frames.remove(&trip);
                continue;
            }
            let n = self.frames.entry(trip).or_insert(0);
            *n += 1;
            if *n <= 30 {
                continue;
            }
            let mv = &net.movements[ln.movement as usize];
            let to = mv.to_lane;
            let to_box = ln.length - v.s;
            // (gap, kind, slot): 0 exit lane, 1 in the box, 2 same exit.
            let mut best = (f32::INFINITY, 0u8, usize::MAX);
            if let Some(l) = on_lane.get(&v.lane) {
                for &(s, j) in l {
                    if j != i && s > v.s {
                        let g = s - a.veh[j].trip.vehicle.length_m - v.s;
                        if g < best.0 {
                            best = (g, 1, j);
                        }
                    }
                }
            }
            for (m2, om) in net.movements.iter().enumerate() {
                if om.to_lane != to || m2 as u32 == ln.movement {
                    continue;
                }
                let bl = net.lanes[om.lane as usize].length;
                if let Some(l) = on_lane.get(&om.lane) {
                    for &(s, j) in l {
                        let dj = bl - s;
                        if dj < to_box {
                            let g = to_box - dj - a.veh[j].trip.vehicle.length_m;
                            if g < best.0 {
                                best = (g, 2, j);
                            }
                        }
                    }
                }
            }
            let mut exit_host = f32::NAN;
            if let Some(l) = on_lane.get(&to) {
                if let Some(&(s, j)) = l.iter().min_by(|x, y| x.0.total_cmp(&y.0)) {
                    let len = a.veh[j].trip.vehicle.length_m;
                    let g = to_box + s - len;
                    let tj = a.veh[j].trip.trip.0;
                    if let (Some(At::Lane(l2, p)), Some(&(hl, hf))) = (end.get(&tj), ty.get(&tj)) {
                        if *l2 == to {
                            exit_host = to_box + p - (hl - back_m(hl, hf));
                        }
                    }
                    if g < best.0 {
                        best = (g, 0, j);
                    }
                }
            }
            if best.0 < thr {
                let j = best.2;
                if a.veh[j].flags & flag::EMB_HOST_MOVED != 0 {
                    self.host_moved += 1;
                    continue;
                }
                match best.1 {
                    0 => {
                        let g_host = if exit_host.is_nan() {
                            best.0
                        } else {
                            exit_host
                        };
                        self.exit_rears.push((best.0 - to_box, g_host - to_box));
                        if g_host >= gap {
                            self.exit_room_by_host += 1;
                        } else {
                            self.exit_no_room += 1;
                        }
                    }
                    1 => self.in_box += 1,
                    _ => self.same_exit += 1,
                }
                continue;
            }
            // The next line, without a right from the exit lane.
            let to_line = to_box + net.lanes[to as usize].length;
            let holds = v.commits[..v.ncommit as usize]
                .iter()
                .any(|&c| net.movements[c as usize].from_lane == to);
            if to_line < thr + 2.0 && !holds {
                self.line += 1;
                continue;
            }
            self.nothing += 1;
            if self.examples.len() < 8 {
                self.examples.push(format!(
                    "frame {} trip {} in box {} (length {:.2}) at {:.2}, {} frames standing, {:.3} m/s, grants {:?}, flags {:#x}, hold {:?}; exit lane {} (length {:.2}); nearest ahead {:.2} m (kind {})",
                    f + 1,
                    trip,
                    ln.movement,
                    ln.length,
                    v.s,
                    *self.frames.get(&trip).unwrap_or(&0),
                    v.v,
                    &v.commits[..v.ncommit as usize],
                    v.flags,
                    v.hold,
                    to,
                    net.lanes[to as usize].length,
                    best.0,
                    best.1
                ));
            }
        }
    }
}

/// The first frame of a window starting at `start_s`.
/// The standard normal law's quantile at `p` (0 < p < 1), Acklam's rational approximation
/// (relative error below 1.2e-9).
fn inv_normal(p: f64) -> f64 {
    const A: [f64; 6] = [
        -3.969_683_028_665_376e1,
        2.209_460_984_245_205e2,
        -2.759_285_104_469_687e2,
        1.383_577_518_672_69e2,
        -3.066_479_806_614_716e1,
        2.506_628_277_459_239,
    ];
    const B: [f64; 5] = [
        -5.447_609_879_822_406e1,
        1.615_858_368_580_409e2,
        -1.556_989_798_598_866e2,
        6.680_131_188_771_972e1,
        -1.328_068_155_288_572e1,
    ];
    const C: [f64; 6] = [
        -7.784_894_002_430_293e-3,
        -3.223_964_580_411_365e-1,
        -2.400_758_277_161_838,
        -2.549_732_539_343_734,
        4.374_664_141_464_968,
        2.938_163_982_698_783,
    ];
    const D: [f64; 4] = [
        7.784_695_709_041_462e-3,
        3.224_671_290_700_398e-1,
        2.445_134_137_142_996,
        3.754_408_661_907_416,
    ];
    let tail = |q: f64| {
        (((((C[0] * q + C[1]) * q + C[2]) * q + C[3]) * q + C[4]) * q + C[5])
            / ((((D[0] * q + D[1]) * q + D[2]) * q + D[3]) * q + 1.0)
    };
    if p < 0.024_25 {
        tail((-2.0 * p.ln()).sqrt())
    } else if p > 1.0 - 0.024_25 {
        -tail((-2.0 * (1.0 - p).ln()).sqrt())
    } else {
        let q = p - 0.5;
        let r = q * q;
        (((((A[0] * r + A[1]) * r + A[2]) * r + A[3]) * r + A[4]) * r + A[5]) * q
            / (((((B[0] * r + B[1]) * r + B[2]) * r + B[3]) * r + B[4]) * r + 1.0)
    }
}

fn f0_of(start_s: f64, dt: f64) -> u64 {
    (start_s / dt).floor() as u64
}

fn pct(sorted: &[f64], p: f64) -> f64 {
    if sorted.is_empty() {
        return f64::NAN;
    }
    let x = p / 100.0 * (sorted.len() - 1) as f64;
    let (i, f) = (x.floor() as usize, x - x.floor());
    let j = (i + 1).min(sorted.len() - 1);
    sorted[i] + (sorted[j] - sorted[i]) * f
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let dir = std::path::PathBuf::from(arg(&args, "--dir").unwrap_or_else(|| "data-v0.4".into()));
    let day_name = arg(&args, "--day").unwrap_or_else(|| "baseline_a".into());
    let threads: usize = arg(&args, "--threads").map_or(4, |x| x.parse().unwrap());
    let seed: u64 = arg(&args, "--seed").map_or(1, |x| x.parse().unwrap());
    let hours: f64 = arg(&args, "--hours").map_or(1.0, |x| x.parse().unwrap());
    let jam: f32 = arg(&args, "--jam").map_or(3.0, |x| x.parse().unwrap());
    // The host's third pattern: no host frame between the step's (nothing written elsewhere).
    let no_writer = args.iter().any(|x| x == "--no-writer");
    let no_lc = args.iter().any(|x| x == "--no-lc");
    let slack: Option<f32> = arg(&args, "--slack").map(|x| x.parse().unwrap());
    let out_path = arg(&args, "--out").unwrap_or_else(|| "e15_host.md".into());
    let own_sig = args.iter().any(|x| x == "--own-signals");
    // The controller of the own junctions (`--signal-kind actuated|pressure|recorded`; the
    // full mode's default, actuated).
    let own_kind = match arg(&args, "--signal-kind").as_deref() {
        None | Some("actuated") => SignalKind::Actuated,
        Some("pressure") => SignalKind::Pressure,
        Some("recorded") => SignalKind::Recorded,
        Some(x) => panic!("--signal-kind: unknown {x}"),
    };
    let snap_h: f64 = arg(&args, "--snap-hours").map_or(3.0, |x| x.parse().unwrap());

    // Days c and d load with their own seat groups (as `m3_lots`).
    let opts = LoadOpts {
        days_c_d: traffic_bench::loader::DAYS_C_D.contains(&day_name.as_str()),
        ..LoadOpts::default()
    };
    let mut data = load_with(&dir, &opts).expect("load the dataset");
    let k = data
        .days
        .iter()
        .position(|d| d.name == day_name)
        .expect("the day");
    let day = data.days.swap_remove(k);
    let network = data.network;
    let sc = &day.script;
    // `--brake-x F`: every vehicle type's braking times F (the host's vehicles).
    let brake_x: f32 = arg(&args, "--brake-x").map_or(1.0, |x| x.parse().unwrap());
    let hd = HostDay {
        trips: sc
            .trips
            .iter()
            .map(|t| {
                let mut t = *t;
                t.vehicle.braking_m_s2 *= brake_x;
                t
            })
            .collect(),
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
    let mut host = EmbHost::new(&network, hd);
    // E19 (`--own-routes`, CONTRACT 23.32): the step plans the routes to the host's stops;
    // the host's own new routes for its vehicles are stopped (23.32 (g)).
    let own_routes = args.iter().any(|x| x == "--own-routes");
    host.own_routes = own_routes;
    // E20: `--no-hold`: the arrivals leave at their report (as before E20); `--never-take P`:
    // the host never takes P % of the arrivals (by trip).
    host.hold_arrivals = !args.iter().any(|x| x == "--no-hold");
    host.never_take_pct = arg(&args, "--never-take").map_or(0, |x| x.parse().unwrap());
    // L2: `--take-after W`: the host takes each arrival W frames after its first report (1,
    // the next frame, by default); `--take-tail N,W`: one arrival in N only after W frames.
    host.take_after = arg(&args, "--take-after").map_or(1, |x| x.parse().unwrap());
    // L2: `--stop-dir0 all|far12`: every either-direction stop given in direction 0, or only
    // those more than 12 segments from the trip's start (`e1/host.rs`, `stop_dir0`).
    host.stop_dir0 = match arg(&args, "--stop-dir0").as_deref() {
        None => 0,
        Some("all") => 1,
        Some("far12") => 2,
        Some(x) => panic!("--stop-dir0: unknown {x}"),
    };
    // L1 (CONTRACT 23.38 (e)): `--stop-either`: every stop of a seat group reached from either
    // direction is given with `either_direction`.
    host.stop_either = args.iter().any(|x| x == "--stop-either");
    // L2 (CONTRACT 23.39 (a)): `--delayed-stop P,H[,lots|kind]`: a share P (0..1) of the
    // vehicles is put with no stop and the first 12 segments of its route and given its stop
    // H frames later (`e1/host.rs`, `delayed_stop`); `lots`: P of those put from a lot's exit,
    // none of the others; `kind`: every one put from a lot's exit, P of the others. H
    // `first-junction`: the stop given in the frame after the vehicle's front entered its first
    // junction (the live host's rule).
    host.delayed_stop = arg(&args, "--delayed-stop").map(|x| {
        let v: Vec<&str> = x.split(',').collect();
        assert!(own_routes, "--delayed-stop: with --own-routes");
        let p: f64 = v[0].parse().expect("--delayed-stop P,H[,lots|kind]");
        let pm = (p * 1000.0).round() as u32;
        let (lot_per_mille, per_mille) = match v.get(2) {
            None => (pm, pm),
            Some(&"lots") => (pm, 0),
            Some(&"kind") => (1000, pm),
            Some(x) => panic!("--delayed-stop: unknown {x}"),
        };
        host::DelayedStop {
            lot_per_mille,
            per_mille,
            frames: match *v.get(1).expect("--delayed-stop P,H") {
                "first-junction" => 0,
                h => h.parse::<u32>().unwrap().max(1),
            },
        }
    });
    // L2 (CONTRACT 23.39 (c)): `--flip-either-dir`: a stop given with `either_direction` is
    // named again in the direction the step's route hand-back ends in, at the point abreast
    // (`e1/host.rs`, `flip_either`); with --stop-either.
    host.flip_either = args.iter().any(|x| x == "--flip-either-dir");
    assert!(
        !host.flip_either || (own_routes && host.stop_either),
        "--flip-either-dir: with --own-routes and --stop-either"
    );
    // L2 (a measure of the live host's lots): `--host-lot-obstacles
    // [IN_S,SHARE,MED_S,P90_S,MAX_S]`: a vehicle pulling into a lot stands where its arrival
    // was taken, at rest and host-moved, IN_S seconds (156: the live 19.5 frames of 8 s); a
    // share of those pulling out (0.02) is held at its join point, host-moved, for a time drawn
    // by trip from a log-normal law of median MED_S and 90th percentile P90_S, cut at MAX_S
    // (28 min, 13 h, 28 h: the live stuck pull-outs). Four values `IN_S,SHARE,LO_S,HI_S`: the
    // first form (a time drawn uniformly between LO_S and HI_S; the rows of 2026-12-08 with
    // the wrong numbers: 39,0.5,14,389). `--reach-present`: every lot stop reached at the
    // point (reach 0 in place of 10 m; a kerb's is 0 already).
    if let Some(x) = args
        .iter()
        .position(|x| x == "--host-lot-obstacles")
        .map(|i| args.get(i + 1).filter(|y| !y.starts_with("--")).cloned())
    {
        let v: Vec<f64> = x.map_or(vec![156.0, 0.02, 1680.0, 46_800.0, 100_800.0], |y| {
            y.split(',').map(|z| z.parse().unwrap()).collect()
        });
        host.lot_in_frames = (v[0] / 8.0).ceil() as u32;
        let c = v.get(4).copied().unwrap_or(0.0);
        host.lot_out = Some(((v[1] * 1000.0).round() as u32, v[2], v[3], c));
        if c > 0.0 {
            // Log-normal: median v[2], 90th percentile v[3]; 1000 quantiles at (i + 0.5) / 1000.
            let sigma = (v[3] / v[2]).ln() / 1.281_551_6;
            host.lot_out_q = (0..1000)
                .map(|i| v[2] * (sigma * inv_normal((i as f64 + 0.5) / 1000.0)).exp())
                .collect();
        }
    }
    // L2: `--lot-wait-off-road`: the pull-outs `--host-lot-obstacles` holds wait off the road,
    // in their lot (a later launch), not on the lane (the host's own program, its fixed
    // adapter).
    host.lot_out_off = args.iter().any(|x| x == "--lot-wait-off-road");
    // L2: `--lot-join-frames N`: the host's fixed launch from a lot (`e1/host.rs`,
    // `lot_join_frames`): tested on the frame's hand-back ahead and upstream, put at rest and
    // host-moved N frames at the join point, then moving at the lot's speed.
    host.lot_join_frames = arg(&args, "--lot-join-frames").map_or(0, |x| x.parse().unwrap());
    // L2: `--lot-join-speed V`: the speed the launched vehicle is given at while host-moved
    // (0, at rest, by default; the live host's).
    host.lot_join_speed = arg(&args, "--lot-join-speed").map_or(0.0, |x| x.parse().unwrap());
    // L2: `--lot-join-moving`: the fixed launch's second form: put as an ordinary vehicle of
    // the step (not entering, not host-moved) at `--lot-join-speed` in the frame its gap test
    // passes.
    host.lot_join_moving = args.iter().any(|x| x == "--lot-join-moving");
    // L2: `--recorded-stop FILE`: the recording's trip paths (`flows/trip_paths_X.csv.gz`):
    // each trip's seat is chosen first on the segment direction of its last recorded entry.
    if let Some(path) = arg(&args, "--recorded-stop") {
        use std::io::Read as _;
        let bytes = std::fs::read(&path).expect("read --recorded-stop");
        let mut text = String::new();
        flate2::read::GzDecoder::new(&bytes[..])
            .read_to_string(&mut text)
            .expect("gunzip --recorded-stop");
        let seg_index: HashMap<u32, usize> = network
            .segments
            .iter()
            .enumerate()
            .map(|(i, s)| (s.id.0, i))
            .collect();
        let trip_of_row: HashMap<u32, usize> =
            day.row.iter().enumerate().map(|(i, &r)| (r, i)).collect();
        host.rec_last = vec![NONE; day.row.len()];
        let mut given = 0;
        for line in text.lines().skip(1) {
            let mut f = line.split(',');
            let row: u32 = f.next().unwrap().parse().unwrap();
            let last = f.nth(1).unwrap_or("").split(' ').next_back().unwrap_or("");
            let mut p = last.split(':');
            let (Some(seg), Some(dir)) = (p.next(), p.next()) else {
                continue;
            };
            let (Ok(seg), Some(&k)) = (seg.parse::<u32>(), trip_of_row.get(&row)) else {
                continue;
            };
            let Some(&si) = seg_index.get(&seg) else {
                continue;
            };
            let d = if dir == "ab" {
                traffic_contract::Direction::AToB
            } else {
                traffic_contract::Direction::BToA
            };
            host.rec_last[k] = Net::node_of(si, d);
            given += 1;
        }
        println!("RECSTOP given {given} of {} trips", day.row.len());
    }
    // L2: `--recorded-path PATHS.csv.gz,ROWS`: the trips whose recorded rows are listed in
    // ROWS (one a line) drive their recorded path as the host's route, with no stop until
    // `--recorded-path-near N` (3) segments from its end (`e1/host.rs`, `rec_path`). With
    // `--recorded-stop`, only those trips choose their seat on their last segment first.
    if let Some(x) = arg(&args, "--recorded-path") {
        use std::io::Read as _;
        let (paths, rows) = x.split_once(',').expect("--recorded-path PATHS,ROWS");
        let want: std::collections::HashSet<u32> = std::fs::read_to_string(rows)
            .expect("read the rows")
            .lines()
            .filter_map(|l| l.trim().parse().ok())
            .collect();
        let bytes = std::fs::read(paths).expect("read the paths");
        let mut text = String::new();
        flate2::read::GzDecoder::new(&bytes[..])
            .read_to_string(&mut text)
            .expect("gunzip the paths");
        let seg_index: HashMap<u32, usize> = network
            .segments
            .iter()
            .enumerate()
            .map(|(i, s)| (s.id.0, i))
            .collect();
        let trip_of_row: HashMap<u32, usize> =
            day.row.iter().enumerate().map(|(i, &r)| (r, i)).collect();
        host.rec_near = arg(&args, "--recorded-path-near").map_or(3, |x| x.parse().unwrap());
        let mut set = 0;
        let mut kept: std::collections::HashSet<usize> = std::collections::HashSet::new();
        for line in text.lines().skip(1) {
            let mut f = line.split(',');
            let row: u32 = f.next().unwrap().parse().unwrap();
            if !want.contains(&row) {
                continue;
            }
            let Some(&k) = trip_of_row.get(&row) else {
                continue;
            };
            let raw: Vec<u32> = f
                .nth(1)
                .unwrap_or("")
                .split(' ')
                .filter_map(|e| {
                    let mut p = e.split(':');
                    let si = *seg_index.get(&p.next()?.parse::<u32>().ok()?)?;
                    let d = if p.next()? == "ab" {
                        traffic_contract::Direction::AToB
                    } else {
                        traffic_contract::Direction::BToA
                    };
                    Some(Net::node_of(si, d))
                })
                .collect();
            host.rec_path_set(k, &raw);
            set += 1;
            kept.insert(k);
        }
        if !host.rec_last.is_empty() {
            for k in 0..host.rec_last.len() {
                if !kept.contains(&k) {
                    host.rec_last[k] = NONE;
                }
            }
            host.rec_free_only = true;
        }
        println!("RECPATH set {set} of {} rows listed", want.len());
    }
    // L2: `--arrival-moved M[,speed]`: the host completing its arrivals (`e1/host.rs`,
    // `arr_moved_frames`): each arrival stays on its lane host-moved M frames before it is
    // taken, at rest, or with `speed` at the speed it had in the frame it arrived.
    if let Some(x) = arg(&args, "--arrival-moved") {
        let mut it = x.split(',');
        host.arr_moved_frames = it.next().unwrap().parse().unwrap();
        host.arr_moved_speed = it.next() == Some("speed");
        assert!(
            !args.iter().any(|y| y == "--take-live") && host.hold_arrivals,
            "--arrival-moved: with the arrivals held and without --take-live"
        );
    }
    // L2: behind a launched vehicle host-moved at its join point: vehicles made to stop
    // (speed to below 0.1 m/s from at least 1 m/s) within 30 m behind it on its lane, and the
    // time each needs to be back at 90 % of its speed before (per trip: when stopped, that
    // speed).
    let mut join_prev_v: HashMap<u32, f32> = HashMap::new();
    let mut join_stopped: HashMap<u32, (f64, f32)> = HashMap::new();
    let (mut join_stops, mut join_back_n, mut join_back_s) = (0u64, 0u64, 0.0f64);
    // L2 (CONTRACT 23.40 (e)): `--take-live`: the host takes a reported arrival only under
    // the live host's conditions (`e1/host.rs`, `take_ok`).
    host.take_live = args.iter().any(|x| x == "--take-live");
    // `--take-live-kerb-lane`: with it, a lot's stop only from the kerb lane (the condition as
    // first given, wrongly).
    host.take_live_kerb_lane = args.iter().any(|x| x == "--take-live-kerb-lane");
    // L2: `--take-live-past-refused`: the conditions as first read (misread): measured from
    // the vehicle's position, and more than 1.5 m past the point refused.
    host.take_live_past_refused = args.iter().any(|x| x == "--take-live-past-refused");
    let mut stand16 = String::new();
    if args.iter().any(|x| x == "--reach-present") {
        host.reach_all = Some(0.0);
    }
    host.take_tail = arg(&args, "--take-tail").map(|x| {
        let (n, w) = x.split_once(',').expect("--take-tail N,W");
        (n.parse().unwrap(), w.parse().unwrap())
    });
    // Ladder rung 1 (the default): the host plans anew a vehicle at rest 600 s (`Replan`);
    // `--fixed-routes`: the free-flow tables alone, as before.
    let replan = !own_routes && !args.iter().any(|x| x == "--fixed-routes");
    if replan {
        host.enable_replan();
    }
    // Rung 2: every signal's cycle starts with group 0 green at this time, s from midnight
    // (the host's: its signals are set up anew when its state loads, at 05:21).
    host.cycle_origin_s = arg(&args, "--cycle-origin").map_or(19_260.0, |x| x.parse().unwrap());
    let own: Vec<u32> = if own_sig {
        host::own_signal_junctions(&network)
    } else {
        Vec::new()
    };
    let mut a = new_core(
        &network,
        &host,
        threads,
        seed,
        jam,
        slack,
        no_lc,
        &own,
        own_kind,
        arg(&args, "--yellow").map(|y| {
            (
                y.parse().unwrap(),
                arg(&args, "--all-red").map_or(10.0, |r| r.parse().unwrap()),
            )
        }),
    );
    let n_signals = network
        .junctions
        .iter()
        .filter(|j| j.signal.is_some())
        .count();
    // E19: a jam re-route at rest may change the next segment (then waits for its hand-back);
    // `--own-held-jam`: it may not (the hold of 23.32 (g) alone).
    a.p.own_jam_free_next = !args.iter().any(|x| x == "--own-held-jam");
    if let Some(x) = arg(&args, "--own-plan-budget") {
        a.p.own_plan_budget = x.parse().unwrap();
    }
    // E19 reading only (`--own-rest-reroute S`): the step's jam re-route as the host's rule,
    // at rest S seconds and no more often (the full mode's: 300 s, or slow on its node).
    if let Some(x) = arg(&args, "--own-rest-reroute") {
        let x: f32 = x.parse().unwrap();
        a.rules.reroute = Box::new(traffic_core::rules::reroute::JamReroute {
            params: traffic_core::rules::reroute::RerouteParams {
                jam_stand_s: x,
                slow_factor: f32::INFINITY,
                slow_slack_s: 0.0,
                min_since_plan_s: x,
            },
        });
    }
    a.hard_tally_on = true;
    // What the step runs, as a host writes it to its log after the build (with the bench's
    // switches above).
    let record = a.step_record().expect("the step gives its record");
    println!("{record}");
    let dt = 8.0;
    let frames = ((day.window_s.0 + hours * 3600.0) / dt).ceil() as u64;
    let tick_us = 2_000_000u64;

    // The host's data per trip: length, front.
    let ty: HashMap<u32, (f32, f32)> = host
        .trips()
        .iter()
        .map(|t| (t.trip.0, (t.vehicle.length_m, t.vehicle.front_m)))
        .collect();
    let net = &host.net;
    let n_lanes = net.lanes.len();
    // A lane with a stop value: one that ends at a box of some length.
    let has_stop: Vec<bool> = (0..n_lanes as u32)
        .map(|l| {
            let ln = &net.lanes[l as usize];
            !ln.is_box()
                && ln.lot == NONE
                && net
                    .movements_of_lane(l)
                    .iter()
                    .any(|&m| net.lanes[net.movements[m as usize].lane as usize].length > 0.0)
        })
        .collect();
    let lane_len: Vec<f32> = net.lanes.iter().map(|l| l.length).collect();
    let movements: Vec<(u32, u32, u32, u32)> = net
        .movements
        .iter()
        .map(|m| (m.junction, m.from_lane, m.to_lane, m.lane))
        .collect();
    let conflicts: Vec<Vec<u32>> = (0..movements.len() as u32)
        .map(|m| net.conflicts_of(m).to_vec())
        .collect();
    let lane_node: Vec<u32> = net.lanes.iter().map(|l| l.node).collect();
    let node_segment = net.node_segment.clone();
    let movs_of_lane: Vec<Vec<u32>> = (0..n_lanes as u32)
        .map(|l| net.movements_of_lane(l).to_vec())
        .collect();

    // Counters.
    let mut fin = FrameIn::default();
    let mut out = FrameOut::default();
    let mut written: Vec<Handback> = Vec::new();
    let mut put_back: Vec<(Handback, Why, bool)> = Vec::new();
    // Entries into a box the host does not take (off by default): `--refuse-share P` a share
    // P of the entries, drawn per entry (trip, frame); `--refuse-moves J:T,...` every entry
    // of turn T of junction J (indices into the network). The vehicle is given back at its
    // frame-start place, as the host's writer does (E14, 23.33).
    let refuse_share: f64 = arg(&args, "--refuse-share").map_or(0.0, |x| x.parse().unwrap());
    let refuse_moves: Vec<(u32, u32)> = arg(&args, "--refuse-moves").map_or(Vec::new(), |x| {
        x.split(',')
            .map(|y| {
                let (j, t) = y.split_once(':').expect("--refuse-moves J:T,...");
                (j.parse().unwrap(), t.parse().unwrap())
            })
            .collect()
    });
    let refuse_on = refuse_share > 0.0 || !refuse_moves.is_empty();
    let refuse_at_line = args.iter().any(|x| x == "--refuse-at-line");
    let trace_trip: Option<(u32, u64, u64)> = arg(&args, "--trace-trip").map(|x| {
        let v: Vec<u64> = x.split(',').map(|y| y.parse().unwrap()).collect();
        (v[0] as u32, v[1], v[2])
    });
    let line_len: HashMap<(u32, traffic_contract::Direction, u8), f32> = host
        .lane_lengths()
        .roads
        .iter()
        .map(|r| ((r.segment, r.direction, r.lane), r.length_m))
        .collect();
    // Entries by (junction, turn) at the junctions `--entries-at J,...` names, and those the
    // host refused.
    let entries_at: Vec<u32> = arg(&args, "--entries-at").map_or(Vec::new(), |x| {
        x.split(',').map(|y| y.parse().unwrap()).collect()
    });
    let mut entries: HashMap<(u32, u32), u64> = HashMap::new();
    let (mut entries_all, mut refused_n) = (0u64, 0u64);
    let mut refused_trips: std::collections::HashSet<u32> = Default::default();
    let mut takes_refused = 0u64;
    // Head-frames standing at the line of a junction of the step's own on its green, by
    // junction.
    let mut host_green_heads: HashMap<u32, u64> = HashMap::new();
    // The host's own released mark (versions without 23.28): trip -> lane it was marked on.
    let mut host_mark: HashMap<u32, u32> = HashMap::new();
    let mut pb = [[0u64; 2]; 4]; // [why][standing, moving]
    let mut pb_vehicles: HashMap<u32, u64> = HashMap::new();
    let (mut rl_kept, mut rl_rebuilt, mut rl_err) = (0u64, 0u64, 0u64);
    // The refused entries given back: kept, rebuilt, refused by `relocate`.
    let mut rl_ref = [0u64; 3];
    // Of them: given back before the line (23.37), of those again, and kept with the front
    // carried past the line into the box (the front past the line).
    let mut rl_ref_how = [0u64; 3];
    let mut conflicts_n = 0u64;
    let mut conflict_frames = 0u64;
    let mut conflicts_host_put = 0u64;
    let mut conflicts_overline = 0u64;
    let mut examples: Vec<String> = Vec::new();
    let mut over_no_right = 0u64; // front beyond the stop value, no right, not given so
    let mut over_no_right_given = 0u64;
    let mut over_marked_not_held = 0u64; // host's (persisted) mark, no step right, front over
    let mut over_marked_written_prev = 0u64;
    let mut over_examples: Vec<String> = Vec::new();
    let mut head_gap: Vec<f64> = Vec::new(); // standing waiting lane heads: stop value - front
    let mut gap_excess: Vec<f64> = Vec::new(); // gap put-backs: metres over the limit
                                               // Put-backs at the line [0] and for the gap [1], by cause (the host.s own placing of the
                                               // vehicle; of its leader; the writer.s cascade; the step), standing / moving.
    let mut pb_cause = [[[0u64; 2]; 4]; 2];
    let mut step_examples: Vec<String> = Vec::new();
    // 0.95's check: the step's own invariant check at every frame's end (failures, the first),
    // and the largest gap put-back with its vehicles.
    let (mut inv_bad, mut inv_first) = (0u64, String::new());
    let mut gap_max: (f64, String) = (f64::NEG_INFINITY, String::new());
    let mut box_stands = BoxStands::default();
    // Vehicles holding the step's right and standing on a lane 17 frames in a row: (trip ->
    // frames, lane, place); how many reached 17 with the front short of / over the line.
    let mut long_hold: HashMap<u32, (u32, u32, f32)> = HashMap::new();
    let mut long_n = [0u64; 2];
    let mut long_examples: Vec<String> = Vec::new();
    let mut over_given_trips: std::collections::HashSet<u32> = Default::default();
    let trace: Option<u32> = std::env::var("E15_TRACE").ok().map(|x| x.parse().unwrap());
    let mut frame_ns: Vec<f64> = Vec::new();
    let mut moved_prev: std::collections::HashSet<u32> = Default::default();
    // E18: the signals handed back; lane heads standing at one place: trip -> (kind, id,
    // offset, frames); those that stood an hour (450 frames): (kind, id, trip, frame).
    let mut sv: Vec<traffic_contract::SignalView> = Vec::new();
    let mut own_seen = 0usize;
    let mut head_stand: HashMap<u32, (u8, u32, f32, u32, u32)> = HashMap::new();
    // Of the heads that stood an hour at the line of a junction of its own: their group was
    // green at some frame's end in that hour (and they did not move), or never.
    let mut own_frozen = [0u64; 2];
    // E18: pedestrians' calls on the own junctions' groups, passed by
    // `own_signal_request` before each frame as the host would. `--ped-per-hour X`: candidate
    // arrivals per group per hour; at each frame boundary a group gets a call if a draw from
    // a fixed stream (`--ped-seed`, hashed with the frame, junction and group) falls under
    // 1 - exp(-X * 8 s / 3600 s), so lower rates are the same stream thinned; no new call on
    // a group while one stands. A call on a red group is served at once (pedestrians cross on
    // red); one on a green or yellow group stands until a frame's end shows the group red.
    let ped_per_hour: f64 = arg(&args, "--ped-per-hour").map_or(0.0, |x| x.parse().unwrap());
    let ped_seed: u64 = arg(&args, "--ped-seed").map_or(7, |x| x.parse().unwrap());
    let ped_p = 1.0 - (-ped_per_hour * dt / 3600.0).exp();
    // CONTRACT 16.3's bound for the actuated default (max green + 2 (yellow + all-red)), and
    // one frame, as the host reads the frame's end.
    let ped_bound_s = {
        let t = traffic_core::rules::actuated::ActuatedParams::default().timing;
        f64::from(t.max_green_s + 2.0 * (t.yellow_s + t.all_red_s)) + dt
    };
    let mut ped_pending: Vec<[Option<f64>; 2]> = Vec::new();
    let (mut ped_calls, mut ped_on_red) = (0u64, 0u64);
    let mut ped_waits: Vec<f64> = Vec::new();
    let mut ped_share_sum = 0.0f64;
    let mut ped_samples = 0u64;
    let mut prev_green: Vec<[bool; 2]> = Vec::new();
    let (mut green_ends, mut green_ends_call) = (0u64, 0u64);
    let mut ped_rows: Vec<String> = Vec::new();
    let mut frozen: Vec<(u8, u32, u32, u64)> = Vec::new();
    let mut rows: Vec<String> = Vec::new();
    let snap_f = f0_of(day.window_s.0, dt) + (snap_h * 3600.0 / dt).round() as u64;
    let wall = Instant::now();

    // `--three-hours`: the first three hours from the window's start and the whole run, one
    // tally with the stand-alone day's (`e1/three_hours.rs`).
    let three = args.iter().any(|x| x == "--three-hours").then(|| {
        let legs: Vec<usize> = network.junctions.iter().map(|j| j.legs.len()).collect();
        let w0 = day.window_s.0;
        let mut th =
            three_hours::ThreeHours::new((w0, w0 + 3.0 * 3600.0), host.trips().len(), &legs);
        th.start_s = Some((w0 / dt).floor() * dt);
        // The host's scorecard: each trip's creation, by trip id.
        for (k, tr) in host.trips().iter().enumerate() {
            if let Some(x) = th.card.created_s.get_mut(tr.trip.0 as usize) {
                *x = host.created_s[k];
            }
        }
        // `--trace-at T1,T2,...` (day seconds): the heads on segment 132 inbound, traced.
        th.trace_at = arg(&args, "--trace-at").map_or(Vec::new(), |x| {
            x.split(',').map(|y| y.parse().unwrap()).collect()
        });
        // `--watch-132 FROM,TO` (day seconds): every way into segment 132's lanes, every grant
        // into them with CONTRACT 19.6's walk redone, the cycles of full-lane waits (`WATCH`).
        if let Some(w) = arg(&args, "--watch-132") {
            let (x, y) = w.split_once(',').expect("--watch-132 FROM,TO");
            th.watch = Some(three_hours::LaneWatch::new((
                x.parse().unwrap(),
                y.parse().unwrap(),
            )));
        }
        // `--watch-seg SEG,FROM,TO`: the same watch on another segment.
        if let Some(w) = arg(&args, "--watch-seg") {
            let v: Vec<f64> = w.split(',').map(|y| y.parse().unwrap()).collect();
            let mut x = three_hours::LaneWatch::new((v[1], v[2]));
            x.seg = v[0] as u32;
            th.watch = Some(x);
        }
        std::sync::Arc::new(std::sync::Mutex::new(th))
    });
    // `--s9-audit FROM,TO` (day seconds): the core's audit of refusals for a conflict held,
    // with the holders. The embedded core's clock runs from the drive's first frame.
    if let Some(w) = arg(&args, "--s9-audit") {
        let (x, y) = w.split_once(',').expect("--s9-audit FROM,TO");
        let s0 = (day.window_s.0 / dt).floor() * dt;
        a.s9_window = (
            x.parse::<f64>().unwrap() - s0,
            y.parse::<f64>().unwrap() - s0,
        );
    }
    if let Some(th) = three.clone() {
        // With `--trace-tick TRIP,T0,T1`: the core's own view of one trip at every tick.
        let tt: Option<(u32, u64, u64)> = arg(&args, "--trace-tick").map(|x| {
            let v: Vec<u64> = x.split(',').map(|y| y.parse().unwrap()).collect();
            (v[0] as u32, v[1], v[2])
        });
        a.tick_hook = Some(Box::new(move |c: &Core| {
            th.lock().unwrap().tick(c);
            if let Some((trip, t0, t1)) = tt {
                let k = c.output().stats.ticks;
                if k >= t0 && k <= t1 {
                    eprintln!("TICK|{}", c.debug_trip(trip).replace('\n', "\n    "));
                }
            }
        }));
    }
    // The corridor's readings (`e15/corridor.rs`).
    let mut cor = corridor::Corridor {
        links: arg(&args, "--links").map_or(Vec::new(), |x| corridor::parse_links(&x)),
        stand_links: arg(&args, "--stand-links").map_or(Vec::new(), |x| corridor::parse_links(&x)),
        heads: arg(&args, "--heads").map_or(Vec::new(), |x| corridor::parse_links(&x)),
        ..Default::default()
    };
    if let Some(w) = arg(&args, "--sig-watch") {
        assert!(three.is_none(), "--sig-watch: not with --three-hours");
        let (j, l) = w.split_once(',').expect("--sig-watch J,SEG:DIR");
        let s0 = (day.window_s.0 / dt).floor() * dt;
        a.tick_hook = Some(corridor::sig_hook(
            &a,
            j.parse().unwrap(),
            corridor::parse_links(l)[0],
            s0,
        ));
        // Which group each approach of the junction is in.
        if let Some(jn) = network
            .junctions
            .iter()
            .find(|x| x.id.0 == j.parse::<u32>().unwrap())
        {
            for ap in &jn.approaches {
                println!(
                    "SIGGROUP {j} segment {} group {:?}",
                    ap.segment.0, ap.signal_group
                );
            }
        }
    }
    // `--no-lc-carry all|half|smaller` (CONTRACT 23.21 (a)): the host does not carry a lane
    // change inside a segment: a vehicle handed back in another lane of the segment direction
    // it was on at the frame's start is given back by `relocate` where it was then; `all`:
    // every such change; `half`: every second one (by a hash of the trip and the frame);
    // `smaller`: those whose offset in the new lane is smaller than at the frame's start;
    // `shorter`: the host's check as its side describes it: refused when the offset in the
    // new lane is below the offset abreast in the old lane (the same share of the lane's
    // length, 27.13 (a)), i.e. every change toward a shorter lane.
    let no_lc_carry = arg(&args, "--no-lc-carry");
    let lane_len_of: HashMap<(u32, usize, u8), f32> = host
        .lane_lengths()
        .roads
        .iter()
        .map(|r| ((r.segment, r.direction.index(), r.lane), r.length_m))
        .collect();
    let mut lc_seen = 0u64;
    let mut lc_back: Vec<Handback> = Vec::new();
    let (mut lc_back_n, mut lc_back_err) = (0u64, 0u64);
    // `--head-tally J`: every frame, the frontmost vehicle of each lane of each signalled
    // approach of junction J whose group is green at the frame's end: its request (`why`) by
    // its next segment (the host's record of the step's route); printed at the end
    // (`HEADTALLY`).
    let head_tally: Option<(usize, Approaches)> = arg(&args, "--head-tally").map(|j| {
        let j: u32 = j.parse().unwrap();
        let jn = network
            .junctions
            .iter()
            .find(|x| x.id.0 == j)
            .expect("--head-tally: junction");
        let k = (0..a.net.junction_ids.len())
            .find(|&k| a.net.junction_ids[k] == j)
            .unwrap();
        let sig = a.net.junctions[k].signal as usize;
        let aps = jn
            .approaches
            .iter()
            .filter_map(|ap| {
                let d = usize::from(ap.end == traffic_contract::SegmentEnd::A);
                ap.signal_group.map(|g| (ap.segment.0, d, g as usize))
            })
            .collect();
        (sig, aps)
    });
    let mut tally: std::collections::BTreeMap<(u32, usize, u32, String), u64> = Default::default();
    // `--green-heads`: every frame, the lane heads standing within 5 m of a signal's line
    // while their group is green, per junction (`GREENHEADS`, the worst at the end), and the
    // arrivals standing at their stop (`AT_STOP` mean and most over the frames).
    let green_heads = args.iter().any(|x| x == "--green-heads");
    // L2: `--green-heads-at M,V`: a head counts within M m of its line below V m/s (5, 0.05
    // by default; the live host's count: 6, 0.1).
    let green_at: (f32, f32) = arg(&args, "--green-heads-at").map_or((5.0, 0.05), |x| {
        let (m, v) = x.split_once(',').expect("--green-heads-at M,V");
        (m.parse().unwrap(), v.parse().unwrap())
    });
    let mut green_tally: HashMap<u32, (u64, u64)> = HashMap::new();
    // L2: `--long-cut`: vehicle-frames by place, hour, trip and segment direction, for the
    // comparison with the recording (`e15/corridor.rs`, `LongCut`).
    let long_cut_on = args.iter().any(|x| x == "--long-cut");
    let mut long_cut = corridor::LongCut::default();
    // L2: `--long-cut-trips FILE`: per trip, its recorded row and its frames by place.
    let long_cut_trips = arg(&args, "--long-cut-trips");
    let long_cut_rows: Vec<u32> = day.row.clone();
    // With `--long-cut` and `--green-heads`: the head-frames at the five junctions of
    // `corridor::LONG_CUT_FIVE`, summed to each hour's end.
    let mut gh_hour: Vec<[u64; 5]> = Vec::new();
    let seg_node = |id: u32| {
        network
            .segments
            .iter()
            .position(|s| s.id.0 == id)
            .map_or(NONE, |i| Net::node_of(i, traffic_contract::Direction::AToB))
    };
    let (node_31_0, node_28_0) = (seg_node(31), seg_node(28));
    let (mut at_stop_sum, mut at_stop_frames) = (0u64, 0u64);
    // `--stop-trace`: trips seen on their stop's segment in the other direction before they
    // arrive (passed and come back), and the trips delivered per stop direction
    // (`STOPDIR`).
    let stop_trace = args.iter().any(|x| x == "--stop-trace");
    let mut other_dir_seen: std::collections::HashSet<u32> = Default::default();
    // L1 (23.38): per trip, the directions of its stop's segment it was handed back on (bit
    // per direction), and the place of its first report at its stop (segment, direction).
    let mut dirs_seen: HashMap<u32, u8> = HashMap::new();
    let mut first_seen: HashMap<u32, u8> = HashMap::new();
    let mut arr_at: HashMap<u32, (u32, usize)> = HashMap::new();
    let mut was_delivered = vec![false; host.trips().len()];
    let f0 = f0_of(day.window_s.0, dt);
    for f in f0..frames {
        let t = f as f64 * dt;
        for h in &lc_back {
            let r = host.import_of(h);
            if r.key.stamp == 0 {
                continue;
            }
            match a.relocate(&r) {
                Ok(_) => lc_back_n += 1,
                Err(_) => lc_back_err += 1,
            }
        }
        // The host gives back what it wrote elsewhere.
        for (h, why, _) in &put_back {
            let r = host.import_of(h);
            if r.key.stamp == 0 {
                continue;
            }
            let s0 = (*why == Why::Refused).then(|| a.emb_stats());
            let res = a.relocate(&r);
            if trace_trip.is_some_and(|x| x.0 == r.trip.0) {
                eprintln!(
                    "TRACE|frame {f}|relocate {why:?} {:?} v {} -> {res:?}",
                    r.place, r.speed_m_s
                );
            }
            if let Some(s0) = s0 {
                let s1 = a.emb_stats();
                rl_ref_how[0] += s1.entries_given_back - s0.entries_given_back;
                rl_ref_how[1] += s1.entries_given_back_again - s0.entries_given_back_again;
                rl_ref_how[2] += s1.relocated_across_end - s0.relocated_across_end;
            }
            let k = match res {
                Ok(Relocated::Kept) => {
                    rl_kept += 1;
                    0
                }
                Ok(Relocated::Rebuilt) => {
                    rl_rebuilt += 1;
                    1
                }
                Err(_) => {
                    rl_err += 1;
                    2
                }
            };
            if *why == Why::Refused {
                rl_ref[k] += 1;
            }
        }
        // `--trace-trip TRIP,F0,F1`: one trip's place as the host wrote it and the step's `why`.
        if let Some((tt, t0, t1)) = trace_trip {
            if f >= t0 && f <= t1 {
                let hp = written
                    .iter()
                    .find(|h| h.trip.0 == tt)
                    .map(|h| (h.place, h.speed_m_s));
                let pbk = put_back.iter().find(|x| x.0.trip.0 == tt).map(|x| x.1);
                eprintln!(
                    "TRACE|frame {f}|tick {}|written {hp:?}|given back {pbk:?}|why {:?}",
                    f - f0,
                    a.why(TripId(tt))
                );
            }
        }
        // The frame's start as the host wrote it.
        let start: HashMap<u32, (At, bool, bool)> = {
            let mut m = HashMap::new();
            for h in &written {
                let released = match shim::right_bit(h) {
                    Some(b) => b,
                    None => host_mark.contains_key(&h.trip.0),
                };
                m.insert(
                    h.trip.0,
                    (
                        at_of(&host.net, h.place),
                        released,
                        moved_prev.contains(&h.trip.0),
                    ),
                );
            }
            m
        };
        // Who stood in each box, or released over its line toward a movement, at the start.
        let mut box_at_start: HashMap<u32, Vec<(u32, bool)>> = HashMap::new();
        // A vehicle over its line: the movements of its lane toward its next segment (its
        // right is for one of them; a conflict is counted only if every one conflicts).
        let mut cands: HashMap<u32, Vec<u32>> = HashMap::new();
        for h in &written {
            let (pl, released, _) = start[&h.trip.0];
            match pl {
                At::Box(m, _) => box_at_start.entry(m).or_default().push((h.trip.0, false)),
                At::Lane(l, s) if released && has_stop[l as usize] => {
                    let (len, fm) = ty[&h.trip.0];
                    let front = s + back_m(len, fm);
                    if front > lane_len[l as usize] + TOL_M {
                        // Its movement: toward the next segment of the route the host gives.
                        let r = host.import_of(h);
                        if r.route.len > 0 {
                            let seg = r.route.next[0];
                            let c: Vec<u32> = movs_of_lane[l as usize]
                                .iter()
                                .copied()
                                .filter(|&m| {
                                    let to = movements[m as usize].2;
                                    node_segment[lane_node[to as usize] as usize] == seg
                                })
                                .collect();
                            for &m in &c {
                                box_at_start.entry(m).or_default().push((h.trip.0, true));
                            }
                            cands.insert(h.trip.0, c);
                        }
                    }
                }
                _ => {}
            }
        }

        if own_sig && ped_p > 0.0 && !sv.is_empty() {
            ped_pending.resize(sv.len(), [None; 2]);
            for (k, sg) in sv.iter().enumerate() {
                for g in 0..2 {
                    if ped_pending[k][g].is_some() {
                        continue;
                    }
                    // splitmix64 of (seed, frame, junction, group): one draw a boundary.
                    let mut z = ped_seed
                        ^ f.wrapping_mul(0x9e37_79b9_7f4a_7c15)
                        ^ (u64::from(sg.junction) << 1 | g as u64)
                            .wrapping_mul(0xbf58_476d_1ce4_e5b9);
                    z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
                    z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
                    z ^= z >> 31;
                    let u = (z >> 11) as f64 / (1u64 << 53) as f64;
                    if u >= ped_p {
                        continue;
                    }
                    a.own_signal_request(
                        sg.junction,
                        g as u8,
                        traffic_contract::RequestFlags(traffic_contract::RequestFlags::PED_CALL),
                    )
                    .expect("a pedestrian's call accepted");
                    ped_calls += 1;
                    if sg.groups[g].light == traffic_contract::Light::Red {
                        ped_on_red += 1;
                        ped_waits.push(0.0);
                    } else {
                        ped_pending[k][g] = Some(t);
                    }
                }
            }
        }
        host.lot_joins(&mut a, &written, t);
        host.frame_input(t, dt, &written, &mut fin);
        let t0 = Instant::now();
        run_frame(
            &mut a,
            &fin,
            Drive::Ticks,
            tick_us,
            &mut host,
            &mut out,
            &mut |_| {},
        );
        if let Err(e) = a.check_invariants() {
            inv_bad += 1;
            if inv_first.is_empty() {
                inv_first = format!("frame {f}: {e}");
            }
        }
        if own_sig {
            // What the host reads at the frame's end (23.31 (c)).
            sv.clear();
            a.own_signals(&mut sv);
            own_seen = sv.len();
            // Calls served (their group red at the frame's end), green ends, the pending share.
            prev_green.resize(sv.len(), [false; 2]);
            ped_pending.resize(sv.len(), [None; 2]);
            let mut pending_now = 0usize;
            for (k, sg) in sv.iter().enumerate() {
                for g in 0..2 {
                    let light = sg.groups[g].light;
                    let green_now = light == traffic_contract::Light::Green;
                    if prev_green[k][g] && !green_now {
                        green_ends += 1;
                        if ped_pending[k][g].is_some() {
                            green_ends_call += 1;
                        }
                    }
                    prev_green[k][g] = green_now;
                    if let Some(t0) = ped_pending[k][g] {
                        if light == traffic_contract::Light::Red {
                            ped_waits.push(t + dt - t0);
                            ped_pending[k][g] = None;
                        } else {
                            pending_now += 1;
                        }
                    }
                }
            }
            if let Some(tj) = std::env::var("E18_PEDTRACE")
                .ok()
                .and_then(|x| x.parse::<u32>().ok())
            {
                if let Ok(k) = sv.binary_search_by_key(&tj, |x| x.junction) {
                    eprintln!(
                        "PEDTRACE f{} {:?} {:.0} / {:?} {:.0} pending {:?}",
                        f + 1,
                        sv[k].groups[0].light,
                        sv[k].groups[0].timer_s,
                        sv[k].groups[1].light,
                        sv[k].groups[1].timer_s,
                        ped_pending.get(k)
                    );
                }
            }
            if ped_p > 0.0 {
                ped_share_sum += pending_now as f64 / (2 * sv.len()) as f64;
                ped_samples += 1;
            }
            for s in &sv {
                assert!(
                    !(s.groups[0].light == traffic_contract::Light::Green
                        && s.groups[1].light == traffic_contract::Light::Green),
                    "junction {}: both groups green",
                    s.junction
                );
            }
        }
        frame_ns.push(t0.elapsed().as_nanos() as f64);
        takes_refused += fin.taken.len() as u64 - out.taken_ok;
        if host.lot_join_frames > 0 {
            let held = host.join_held();
            for h in &out.hb {
                let before = join_prev_v.get(&h.trip.0).copied().unwrap_or(0.0);
                if let Some(&(t0, v0)) = join_stopped.get(&h.trip.0) {
                    if h.speed_m_s >= 0.9 * v0 {
                        join_back_n += 1;
                        join_back_s += t + dt - t0;
                        join_stopped.remove(&h.trip.0);
                    }
                } else if h.speed_m_s < 0.1 && before >= 1.0 {
                    if let Place::Road {
                        segment,
                        direction,
                        lane,
                        offset_m,
                    } = h.place
                    {
                        let behind = held.iter().any(|&(s2, d2, l2, x)| {
                            s2 == segment
                                && d2 == direction
                                && l2 == lane
                                && x > offset_m
                                && x - offset_m <= 30.0
                        });
                        if behind {
                            join_stops += 1;
                            join_stopped.insert(h.trip.0, (t + dt, before));
                        }
                    }
                }
            }
            join_prev_v.clear();
            join_prev_v.extend(out.hb.iter().map(|h| (h.trip.0, h.speed_m_s)));
        }
        if host.take_live && (f + 1 - f0) * (dt as u64) == 16 * 3600 {
            // The live picture at hour 16: vehicles standing, and of them on their stop's
            // segment; arrivals reported and not taken.
            let (mut standing, mut on_stop_seg) = (0usize, 0usize);
            for h in &out.hb {
                if h.speed_m_s < 0.1 {
                    standing += 1;
                    if let (Place::Road { segment, .. }, Some(st)) =
                        (h.place, host.stop_for(h.trip))
                    {
                        on_stop_seg += usize::from(segment == st.segment);
                    }
                }
            }
            stand16 = format!(
                "STAND16 standing {standing} on_own_stop_segment {on_stop_seg} arrivals_not_taken {}",
                host.arrivals_waiting()
            );
        }
        host.lot_obstacles(&mut a);
        host.on_reports(&out.reports);
        host.arr_holds(&mut a, &out.hb);
        host.own_frame_end(&out.hb, &out.route_hb);
        if cor.active() {
            cor.frame(&a, &out.hb, t + dt);
        }
        if stop_trace {
            for h in &out.hb {
                if let Place::Road {
                    segment, direction, ..
                } = h.place
                {
                    if let Some(st) = host.stop_for(h.trip) {
                        if st.segment == segment && st.direction != direction {
                            other_dir_seen.insert(h.trip.0);
                        }
                        if st.segment == segment {
                            *dirs_seen.entry(h.trip.0).or_default() |= 1 << direction.index();
                        }
                    }
                }
                first_seen.entry(h.trip.0).or_insert_with(|| match h.place {
                    Place::Road {
                        segment, direction, ..
                    } if host
                        .stop_for(h.trip)
                        .is_some_and(|st| st.segment == segment) =>
                    {
                        1 << direction.index()
                    }
                    _ => 0,
                });
            }
            for r in &out.reports {
                if r.kind != traffic_contract::embedded::ReportKind::ReachedStop {
                    continue;
                }
                if let Place::Road {
                    segment, direction, ..
                } = r.place
                {
                    arr_at
                        .entry(r.trip.0)
                        .or_insert((segment, direction.index()));
                }
            }
        }
        if long_cut_on {
            long_cut.frame(&a, t + dt);
            long_cut.waiting(t + dt, host.waiting_at_origin(node_31_0, node_28_0));
        }
        if green_heads {
            corridor::green_heads(&a, &mut green_tally, green_at);
            if long_cut_on {
                let h = ((t + dt - 21_600.0) / 3600.0).floor().max(0.0) as usize;
                if gh_hour.len() <= h {
                    let last = gh_hour.last().copied().unwrap_or([0; 5]);
                    gh_hour.resize(h + 1, last);
                }
                for (i, j) in corridor::LONG_CUT_FIVE.iter().enumerate() {
                    gh_hour[h][i] = green_tally.get(j).map_or(0, |x| x.0);
                }
            }
            let es = a.emb_stats();
            at_stop_sum += es.at_stop_now;
            at_stop_frames += 1;
        }
        if let Some((sig, aps)) = &head_tally {
            for &(s, d, g) in aps {
                if a.sig[*sig].lights[g] != traffic_contract::Light::Green {
                    continue;
                }
                for trip in corridor::heads_of(&a, s, d) {
                    let next = host
                        .record_of(TripId(trip))
                        .next_segments()
                        .first()
                        .copied();
                    let req = a.why(TripId(trip)).map_or("gone".to_string(), |w| {
                        let x = format!("{:?}", w.request);
                        // The kind only: without the junction's index.
                        x.split([' ', '(']).next().unwrap_or("").to_string()
                            + &match w.request {
                                traffic_contract::embedded::TripRequest::Refused { by, .. } => {
                                    format!(" {by:?}")
                                }
                                traffic_contract::embedded::TripRequest::None(n) => {
                                    format!(" {n:?}")
                                }
                                _ => String::new(),
                            }
                    });
                    *tally
                        .entry((s, d, next.unwrap_or(u32::MAX), req))
                        .or_default() += 1;
                }
            }
        }
        if let Some(mode) = no_lc_carry.as_deref() {
            lc_back.clear();
            let mut next: HashMap<u32, Handback> = HashMap::with_capacity(out.hb.len());
            for h in &out.hb {
                let mut keep = *h;
                if let (
                    Place::Road {
                        segment: s1,
                        direction: d1,
                        lane: l1,
                        ..
                    },
                    Some(p),
                ) = (h.place, cor.prev_hb.get(&h.trip.0))
                {
                    if let Place::Road {
                        segment: s0,
                        direction: d0,
                        lane: l0,
                        offset_m: o0,
                    } = p.place
                    {
                        let o1 = match h.place {
                            Place::Road { offset_m, .. } => offset_m,
                            _ => f32::NAN,
                        };
                        if s0 == s1 && d0 == d1 && l0 != l1 {
                            lc_seen += 1;
                            let back = match mode {
                                "all" => true,
                                "half" => {
                                    (u64::from(h.trip.0) ^ f.wrapping_mul(0x9e37_79b9))
                                        .wrapping_mul(0xbf58_476d_1ce4_e5b9)
                                        >> 63
                                        == 1
                                }
                                "smaller" => o1 < o0,
                                "shorter" => {
                                    let ln = lane_len_of[&(s1, d1.index(), l1)];
                                    let lo = lane_len_of[&(s0, d0.index(), l0)];
                                    o1 < o1 / ln * lo
                                }
                                x => panic!("--no-lc-carry: unknown {x}"),
                            };
                            if back {
                                lc_back.push(*p);
                                keep = *p;
                            }
                        }
                    }
                }
                next.insert(h.trip.0, keep);
            }
            cor.prev_hb = next;
            if ((t + dt) % 3600.0).abs() < 1e-9 {
                println!(
                    "LCBACK {:.0} seen {lc_seen} given back {lc_back_n} refused {lc_back_err}",
                    t + dt
                );
            }
        }
        if let Some(th) = &three {
            let mut th = th.lock().unwrap();
            let end = t + dt;
            for (k, ph) in host.phase.iter().enumerate() {
                if *ph == TripPhase::Delivered && !was_delivered[k] {
                    was_delivered[k] = true;
                    let i = host.trips()[k].trip.0 as usize;
                    th.delivered(end, i, day.same_segment.get(i).copied().unwrap_or(false));
                }
            }
            if (end / 3600.0 - (end / 3600.0).round()).abs() < 1e-9 {
                let w = host
                    .phase
                    .iter()
                    .filter(|p| matches!(p, TripPhase::NoSeat | TripPhase::Queued))
                    .count();
                th.set_waiting_hour(end, w as u64);
                th.waiting_end = Some(w as u64);
            }
            if (end - th.window.1).abs() < 1e-6 {
                let w = host
                    .phase
                    .iter()
                    .filter(|p| matches!(p, TripPhase::NoSeat | TripPhase::Queued))
                    .count();
                let x = host
                    .phase
                    .iter()
                    .filter(|p| matches!(p, TripPhase::OnExit))
                    .count();
                th.waiting_at_w1 = Some(w as u64);
                eprintln!("THREEH host_waiting_at_w1 no_seat_or_queued {w} on_exit_curve {x}");
            }
        }
        // The vehicles the host put in this frame, where it put them.
        let mut put_now: HashMap<u32, At> = HashMap::new();
        {
            let mut k = 0;
            for (_, ps) in &out.put_log {
                for p in ps {
                    if out.put_ok[k] {
                        put_now.insert(p.trip.0, at_of(&host.net, p.place));
                    }
                    k += 1;
                }
            }
        }
        // Where the host last gave a vehicle to the step: put in this frame, else written.
        let given_at = |trip: u32| -> Option<At> {
            put_now
                .get(&trip)
                .copied()
                .or_else(|| start.get(&trip).map(|x| x.0))
        };
        if let Some(tr) = trace {
            let st = start.get(&tr).copied();
            let e = out.hb.iter().find(|h| h.trip.0 == tr);
            if st.is_some() || e.is_some() {
                eprintln!(
                    "TRACE f{} start {:?} end {:?} v {:?} bit {:?} hist {:?}",
                    f + 1,
                    st,
                    e.map(|h| at_of(&host.net, h.place)),
                    e.map(|h| h.speed_m_s),
                    e.and_then(shim::right_bit),
                    a.emb_history(traffic_contract::TripId(tr))
                );
                if let Some(rh) = out.route_hb.iter().find(|x| x.trip.0 == tr) {
                    eprintln!("   handed back {:?}", rh.segments());
                }
                if let Some(h) = e {
                    let h = *h;
                    let r = host.import_of(&h);
                    let vs = a.veh.iter().find(|v| {
                        v.trip.trip.0 == tr && v.phase == traffic_core::state::Phase::Driving
                    });
                    eprintln!(
                        "   route stop {:?} next {:?} reports {:?}; veh {:?}",
                        r.route.stop,
                        r.route.next_segments(),
                        out.reports
                            .iter()
                            .filter(|x| x.trip.0 == tr)
                            .map(|x| x.kind)
                            .collect::<Vec<_>>(),
                        vs.map(|v| (v.lane, v.s, v.route_pos, v.route_len, v.hold, v.flags))
                    );
                    if let Some(v) = vs {
                        let l = &a.net.lanes[v.lane as usize];
                        let x = if l.is_box() {
                            a.net.movements[l.movement as usize].to_lane
                        } else {
                            v.lane
                        };
                        let xl = &a.net.lanes[x as usize];
                        eprintln!("   lane len {} node {} box {}; exit {} len {} node {}; dest {} off {} len {} ncommit {} v {}", l.length, l.node, l.is_box(), x, xl.length, xl.node, v.dest_node, v.dest_off, v.trip.vehicle.length_m, v.ncommit, v.v);
                    }
                }
            }
        }

        // The step's right per vehicle handed back.
        let right = |h: &Handback, a: &Core| -> bool {
            match shim::right_bit(h) {
                Some(b) => b,
                None => a.emb_history(h.trip).is_some_and(|x| x.1 > 0),
            }
        };
        // The host's mark (versions without the bit): set from a grant seen on a road lane,
        // kept until the vehicle is in a box or on another lane.
        let mut end: HashMap<u32, At> = HashMap::with_capacity(out.hb.len());
        for h in &out.hb {
            let p = at_of(&host.net, h.place);
            end.insert(h.trip.0, p);
            match p {
                At::Lane(l, _) => {
                    if host_mark.get(&h.trip.0).is_some_and(|&ml| ml != l) {
                        host_mark.remove(&h.trip.0);
                    }
                    if right(h, &a) {
                        host_mark.insert(h.trip.0, l);
                    }
                }
                _ => {
                    host_mark.remove(&h.trip.0);
                }
            }
        }

        // Box conflicts.
        let mut any = false;
        for h in &out.hb {
            let At::Box(mb, _) = end[&h.trip.0] else {
                continue;
            };
            let was = start.get(&h.trip.0).map(|x| x.0);
            if matches!(was, Some(At::Box(m, _)) if m == mb) {
                continue;
            }
            'c: for &c in &conflicts[mb as usize] {
                let Some(list) = box_at_start.get(&c) else {
                    continue;
                };
                for &(ta, overline) in list {
                    if ta == h.trip.0 {
                        continue;
                    }
                    let still = match end.get(&ta) {
                        Some(At::Box(m, _)) => *m == c,
                        Some(At::Lane(l, _)) => overline && movements[c as usize].1 == *l,
                        _ => false,
                    };
                    if !still {
                        continue;
                    }
                    if overline
                        && !cands[&ta]
                            .iter()
                            .all(|m| conflicts[mb as usize].contains(m))
                    {
                        continue;
                    }
                    conflicts_n += 1;
                    any = true;
                    let host_put = start.get(&ta).is_some_and(|x| x.2);
                    conflicts_host_put += u64::from(host_put);
                    conflicts_overline += u64::from(overline);
                    if examples.len() < 12 {
                        examples.push(format!(
                            "| {} | {} | {} | {} | {} | {} | {} | {} |",
                            f + 1,
                            h.trip.0,
                            mb,
                            movements[mb as usize].0,
                            ta,
                            c,
                            if overline {
                                "over its line"
                            } else {
                                "in its box"
                            },
                            if host_put { "yes" } else { "no" }
                        ));
                    }
                    break 'c;
                }
            }
        }
        conflict_frames += u64::from(any);

        // Long holders: released (the step's right), standing on a lane, frames in a row.
        for h in &out.hb {
            let run = match end[&h.trip.0] {
                At::Lane(l, s) if right(h, &a) && h.speed_m_s < 0.1 => {
                    let r = long_hold.entry(h.trip.0).or_insert((0, l, s));
                    if r.1 != l {
                        *r = (0, l, s);
                    }
                    r.0 += 1;
                    r.2 = s;
                    r.0
                }
                _ => {
                    long_hold.remove(&h.trip.0);
                    0
                }
            };
            if run == 17 {
                let At::Lane(l, s) = end[&h.trip.0] else {
                    unreachable!()
                };
                let (len, fm) = ty[&h.trip.0];
                let fr = s + back_m(len, fm) - lane_len[l as usize];
                long_n[usize::from(fr > TOL_M)] += 1;
                if long_examples.len() < 12 {
                    long_examples.push(format!(
                        "frame {} trip {} lane {} (junction {}, signal {}) front {:+.2} m from the line, given over the line {}",
                        f + 1,
                        h.trip.0,
                        l,
                        host.net.lanes[l as usize].junction,
                        host.net.junctions.get(host.net.lanes[l as usize].junction as usize).map_or(NONE, |j| j.signal),
                        fr,
                        over_given_trips.contains(&h.trip.0)
                    ));
                }
            }
        }
        // Fronts beyond the stop value without a right.
        for h in &out.hb {
            let At::Lane(l, s) = end[&h.trip.0] else {
                continue;
            };
            if !has_stop[l as usize] {
                continue;
            }
            let (len, fm) = ty[&h.trip.0];
            let front = s + back_m(len, fm);
            if front <= lane_len[l as usize] + TOL_M || right(h, &a) {
                continue;
            }
            // Given to the step that way: written over the line, not released, last frame.
            let rel0 = start.get(&h.trip.0).is_some_and(|x| x.1);
            let given = !rel0
                && matches!(given_at(h.trip.0), Some(At::Lane(l0, s0))
                    if l0 == l && s0 + back_m(len, fm) > lane_len[l as usize] + TOL_M);
            if given {
                over_no_right_given += 1;
                over_given_trips.insert(h.trip.0);
            } else {
                over_no_right += 1;
                if over_examples.len() < 8 {
                    over_examples.push(format!(
                        "frame {} trip {} lane {} front {:.2} m beyond, {:.2} m/s",
                        f + 1,
                        h.trip.0,
                        l,
                        front - lane_len[l as usize],
                        h.speed_m_s
                    ));
                }
            }
        }

        // Heads standing at one place (E18).
        {
            let mut head: HashMap<(u8, u32), (f32, usize)> = HashMap::new();
            for (k, h) in out.hb.iter().enumerate() {
                if let Some((kind, id, s)) = place_key(end[&h.trip.0]) {
                    let e = head.entry((kind, id)).or_insert((s, k));
                    if s > e.0 {
                        *e = (s, k);
                    }
                }
            }
            let mut standing: std::collections::HashSet<u32> = Default::default();
            for (&(kind, id), &(s, k)) in &head {
                let h = &out.hb[k];
                if h.speed_m_s >= 0.1 {
                    continue;
                }
                standing.insert(h.trip.0);
                // Its group's light, for a head waiting at the line of a junction of the
                // step's own: green or not.
                let own_green = (kind == 0 && own_sig && has_stop[id as usize]).then(|| {
                    let ln = &host.net.lanes[id as usize];
                    let g = host.net.node_group[ln.node as usize] as usize;
                    sv.binary_search_by_key(&ln.junction, |x| x.junction)
                        .ok()
                        .map(|i| sv[i].groups[g.min(1)].light == traffic_contract::Light::Green)
                });
                let e = head_stand.entry(h.trip.0).or_insert((kind, id, s, 0, 0));
                if e.0 != kind || e.1 != id || (e.2 - s).abs() > 0.5 {
                    *e = (kind, id, s, 0, 0);
                }
                e.3 += 1;
                if own_green == Some(Some(true)) {
                    *host_green_heads
                        .entry(host.net.lanes[id as usize].junction)
                        .or_default() += 1;
                    e.4 += 1;
                }
                if e.3 == 450 {
                    frozen.push((kind, id, h.trip.0, f + 1));
                    // The first heads frozen an hour: where they stand and what holds them.
                    if frozen.len() <= 6 {
                        eprintln!(
                            "FROZEN|frame {}|trip {}|{:?} v {}|why {:?}",
                            f + 1,
                            h.trip.0,
                            h.place,
                            h.speed_m_s,
                            a.why(h.trip)
                        );
                    }
                    if let Some(Some(_)) = own_green {
                        own_frozen[usize::from(e.4 == 0)] += 1;
                    }
                }
            }
            head_stand.retain(|t, _| standing.contains(t));
        }
        box_stands.count(&a, f, &end, &ty, jam);
        // The writer.
        let w_start: HashMap<u32, Handback> = if refuse_on || !entries_at.is_empty() {
            written.iter().map(|h| (h.trip.0, *h)).collect()
        } else {
            HashMap::new()
        };
        written.clear();
        written.extend_from_slice(&out.hb);
        put_back.clear();
        let released_w = |h: &Handback| match shim::right_bit(h) {
            Some(b) => b,
            None => host_mark.contains_key(&h.trip.0),
        };
        // Old versions: the host's mark kept while the step holds no right, front over.
        for h in &written {
            if shim::right_bit(h).is_some() {
                break;
            }
            if let At::Lane(l, s) = end[&h.trip.0] {
                let (len, fm) = ty[&h.trip.0];
                if host_mark.contains_key(&h.trip.0)
                    && !right(h, &a)
                    && s + back_m(len, fm) > lane_len[l as usize] + TOL_M
                {
                    over_marked_not_held += 1;
                    if start.get(&h.trip.0).is_some_and(|x| x.2) {
                        over_marked_written_prev += 1;
                    }
                }
            }
        }
        let mut by_lane: Vec<(u32, f32, usize)> = Vec::new();
        for (k, h) in written.iter().enumerate() {
            match end[&h.trip.0] {
                At::Lane(l, s) => by_lane.push((l, s, k)),
                At::Box(m, s) => {
                    let bl = lane_len[movements[m as usize].3 as usize];
                    if s > bl + TOL_M {
                        let wh = Handback {
                            place: with_offset(h.place, bl),
                            ..*h
                        };
                        put_back.push((wh, Why::BoxEnd, h.speed_m_s < 0.1));
                    }
                }
                At::Other => {}
            }
        }
        by_lane.sort_by(|x, y| x.0.cmp(&y.0).then(y.1.total_cmp(&x.1)));
        let mut new_place: HashMap<usize, (f32, Why)> = HashMap::new();
        let mut k = 0;
        while k < by_lane.len() {
            let l = by_lane[k].0;
            let mut leader_rear = f32::INFINITY;
            let mut leader_ix = usize::MAX;
            let mut head = true;
            while k < by_lane.len() && by_lane[k].0 == l {
                let (_, s, ix) = by_lane[k];
                let h = &written[ix];
                let (len, fm) = ty[&h.trip.0];
                let b = back_m(len, fm);
                let mut w = s;
                if !released_w(h) {
                    let mut lim = (f32::INFINITY, Why::Line);
                    if has_stop[l as usize] {
                        lim = (lane_len[l as usize] - STOP_MARGIN_M - b, Why::Line);
                        if head && h.speed_m_s < 0.1 {
                            head_gap.push(f64::from(lane_len[l as usize] - (s + b)));
                        }
                    }
                    let g = leader_rear - GAP_M - b;
                    if g < lim.0 {
                        lim = (g, Why::Gap);
                    }
                    // A vehicle given to the step past its line stays (23.27 (g)).
                    let given_over = lim.1 == Why::Line
                        && matches!(given_at(h.trip.0), Some(At::Lane(l0, s0))
                            if l0 == l && s0 > lim.0 + TOL_M && s <= s0 + TOL_M);
                    if s > lim.0 + TOL_M && !given_over {
                        w = lim.0.max(0.0).min(s);
                        new_place.insert(ix, (w, lim.1));
                        // Its cause: the host's own placing (this vehicle or its leader put
                        // in this frame or written elsewhere at its start), the writer's
                        // cascade (its leader put back just now), else the step.
                        let hosts =
                            |t: u32| put_now.contains_key(&t) || start.get(&t).is_some_and(|x| x.2);
                        let cause = if hosts(h.trip.0) {
                            0
                        } else if lim.1 == Why::Gap && hosts(written[leader_ix].trip.0) {
                            1
                        } else if lim.1 == Why::Gap && new_place.contains_key(&leader_ix) {
                            2
                        } else {
                            3
                        };
                        let wi = usize::from(lim.1 == Why::Gap);
                        pb_cause[wi][cause][usize::from(h.speed_m_s >= 0.1)] += 1;
                        if lim.1 == Why::Gap {
                            gap_excess.push(f64::from(s - lim.0));
                            if f64::from(s - lim.0) > gap_max.0 {
                                let lh = written[leader_ix];
                                if std::env::var("E15_GAPMAX").is_ok() {
                                    eprintln!(
                                        "GAPMAX f{} {:.3}\n{}\n{}",
                                        f + 1,
                                        s - lim.0,
                                        a.debug_trip(h.trip.0),
                                        a.debug_trip(lh.trip.0)
                                    );
                                }
                                gap_max = (
                                    f64::from(s - lim.0),
                                    format!(
                                        "frame {} lane {} trip {} at {:.2} ({:.2} m/s, length {:.2}, front {:.2} ahead; start {:?}; given {:?}) cause {cause}; leader {} handed back at {:?} ({:.2} m/s; start {:?}; given {:?}), put back to {:?}",
                                        f + 1,
                                        l,
                                        h.trip.0,
                                        s,
                                        h.speed_m_s,
                                        len,
                                        b,
                                        start.get(&h.trip.0).map(|x| x.0),
                                        given_at(h.trip.0),
                                        lh.trip.0,
                                        end.get(&lh.trip.0),
                                        lh.speed_m_s,
                                        start.get(&lh.trip.0).map(|x| x.0),
                                        given_at(lh.trip.0),
                                        new_place.get(&leader_ix).map(|x| x.0)
                                    ),
                                );
                            }
                        }
                        if cause == 3 && step_examples.len() < 40 {
                            let lh = (leader_ix != usize::MAX).then(|| written[leader_ix]);
                            let same_lane_self = matches!(start.get(&h.trip.0).map(|x| x.0), Some(At::Lane(l0, _)) if l0 == l);
                            let same_lane_lead = lh.is_some_and(|x| matches!(start.get(&x.trip.0).map(|y| y.0), Some(At::Lane(l0, _)) if l0 == l));
                            step_examples.push(format!(
                                "frame {} lane {} (length {:.2}) trip {} at {:.2} ({:.2} m/s; length {:.2}, front {:.2} ahead; prev {:?}) over its {:?} limit by {:.2} m; leader {:?} at {:?}, {:?} m/s (prev {:?}, same_lane self={same_lane_self} lead={same_lane_lead})",
                                f + 1,
                                l,
                                lane_len[l as usize],
                                h.trip.0,
                                s,
                                h.speed_m_s,
                                len,
                                b,
                                start.get(&h.trip.0).map(|x| x.0),
                                lim.1,
                                s - lim.0,
                                lh.map(|x| x.trip.0),
                                lh.map(|x| at_of(&host.net, x.place)),
                                lh.map(|x| x.speed_m_s),
                                lh.and_then(|x| start.get(&x.trip.0).map(|y| y.0))
                            ));
                        }
                    }
                }
                leader_rear = w - (len - b);
                leader_ix = ix;
                head = false;
                k += 1;
            }
        }
        let mut ixs: Vec<_> = new_place.into_iter().collect();
        ixs.sort_by_key(|x| x.0);
        moved_prev.clear();
        for (ix, (w, why)) in ixs {
            let h = written[ix];
            let standing = h.speed_m_s < 0.1;
            let wh = Handback {
                place: with_offset(h.place, w),
                speed_m_s: if why == Why::Line { 0.0 } else { h.speed_m_s },
                ..h
            };
            written[ix] = wh;
            put_back.push((wh, why, standing));
        }
        if no_writer {
            written.clear();
            written.extend_from_slice(&out.hb);
            put_back.clear();
        }
        for (h, why, standing) in &put_back {
            let w = match why {
                Why::Line => 0,
                Why::Gap => 1,
                Why::BoxEnd => 2,
                Why::Refused => 3,
            };
            pb[w][usize::from(!standing)] += 1;
            *pb_vehicles.entry(h.trip.0).or_default() += 1;
            moved_prev.insert(h.trip.0);
        }
        // Box-end put-backs into the written list too.
        for (h, why, _) in &put_back {
            if *why == Why::BoxEnd {
                if let Some(x) = written.iter_mut().find(|x| x.trip == h.trip) {
                    *x = *h;
                }
            }
        }
        // The host does not take some entries into a box (`--refuse-share`, `--refuse-moves`):
        // a vehicle in a box at the frame's end that was on a lane at its start is written back
        // at its frame-start place.
        if refuse_on || !entries_at.is_empty() {
            for ix in 0..written.len() {
                let h = out.hb[ix];
                let Place::Box { junction, turn, .. } = h.place else {
                    continue;
                };
                let Some(s) = w_start.get(&h.trip.0) else {
                    continue;
                };
                if !matches!(s.place, Place::Road { .. }) {
                    continue;
                }
                entries_all += 1;
                if entries_at.contains(&junction) {
                    *entries.entry((junction, turn)).or_default() += 1;
                }
                let mut z = seed
                    ^ u64::from(h.trip.0).wrapping_mul(0x9e37_79b9_7f4a_7c15)
                    ^ f.wrapping_mul(0xbf58_476d_1ce4_e5b9);
                z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
                z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
                z ^= z >> 31;
                let u = (z >> 11) as f64 / (1u64 << 53) as f64;
                if u < refuse_share || refuse_moves.contains(&(junction, turn)) {
                    refused_n += 1;
                    refused_trips.insert(h.trip.0);
                    // `--refuse-at-line`: as the live host does, on its lane at rest with its
                    // front the writer's margin (0.05 m) short of the line; else where its frame
                    // began.
                    let mut g = *s;
                    if let (
                        true,
                        Place::Road {
                            segment,
                            direction,
                            lane,
                            ..
                        },
                    ) = (refuse_at_line, s.place)
                    {
                        let len = line_len[&(segment, direction, lane)];
                        let front = host.import_of(s).vehicle.front_m;
                        g.place = Place::Road {
                            segment,
                            direction,
                            lane,
                            offset_m: len - 0.05 - front,
                        };
                        g.speed_m_s = 0.0;
                    }
                    put_back.retain(|x| x.0.trip != h.trip);
                    written[ix] = g;
                    put_back.push((g, Why::Refused, g.speed_m_s < 0.1));
                    pb[3][usize::from(g.speed_m_s >= 0.1)] += 1;
                    moved_prev.insert(h.trip.0);
                }
            }
        }
        if own_sig && (f + 1 == snap_f || f + 1 == frames) {
            let mut w = ped_waits.clone();
            w.sort_by(|x, y| x.total_cmp(y));
            let on_green: Vec<f64> = w.iter().copied().filter(|&x| x > 0.0).collect();
            let hours_run = (f + 1 - f0) as f64 * dt / 3600.0;
            let oldest = ped_pending
                .iter()
                .flat_map(|x| x.iter().flatten())
                .map(|&t0| t + dt - t0)
                .fold(0.0f64, f64::max);
            let row = format!(
                "E18PED|{day_name}|seed {seed}|{hours_run:.1} h|per hour {ped_per_hour}|share pending {:.4}|calls {ped_calls}|on red {ped_on_red}|per junction-hour {:.2}|wait on green or yellow p50 {:.0} p90 {:.0} max {:.0} s (n {})|still pending {} (oldest {:.0} s)|green ends {green_ends}|with a call pending {green_ends_call}|over 16.3's bound plus a frame ({:.0} s) {}",
                ped_share_sum / ped_samples.max(1) as f64,
                ped_calls as f64 / (sv.len().max(1) as f64 * hours_run),
                pct(&on_green, 50.0),
                pct(&on_green, 90.0),
                on_green.last().copied().unwrap_or(0.0),
                on_green.len(),
                ped_pending.iter().flat_map(|x| x.iter().flatten()).count(),
                oldest,
                ped_bound_s,
                on_green.iter().filter(|&&x| x > ped_bound_s).count()
            );
            eprintln!("{row}");
            for (k, x) in ped_pending.iter().enumerate() {
                for (g, c) in x.iter().enumerate() {
                    if let Some(t0) = c {
                        if t + dt - t0 > 300.0 {
                            eprintln!(
                                "E18PED long: junction {} group {g} pending {:.0} s; view {:?}",
                                sv[k].junction,
                                t + dt - t0,
                                sv[k]
                            );
                        }
                    }
                }
            }
            ped_rows.push(row);
        }
        if f + 1 == snap_f || f + 1 == frames {
            let mut trip_s: Vec<f64> = (0..host.trips().len())
                .filter(|&k| host.phase[k] == TripPhase::Delivered)
                // The step's clock starts at 0 at the window's first frame.
                .map(|k| host.end_s[k] + f0 as f64 * dt - host.created_s[k])
                .collect();
            trip_s.sort_by(|x, y| x.total_cmp(y));
            let st = a.output().stats;
            // The places of the heads that stood an hour, by junction and its lights.
            let mut by_place: std::collections::BTreeMap<(u32, &str, u8, u32), u32> =
                Default::default();
            for &(kind, id, _, _) in &frozen {
                let j = if kind == 0 {
                    host.net.lanes[id as usize].junction
                } else {
                    movements[id as usize].0
                };
                let lights = match host.net.junctions.get(j as usize) {
                    Some(jn) if jn.signal != NONE => {
                        if own.contains(&j) {
                            "own"
                        } else {
                            "host's"
                        }
                    }
                    _ => "none",
                };
                *by_place.entry((j, lights, kind, id)).or_default() += 1;
            }
            let places: Vec<String> = by_place
                .iter()
                .map(|(&(j, li, kind, id), n)| {
                    format!(
                        "j{j} ({li} lights) {} {id} x{n}",
                        if kind == 0 { "lane" } else { "box" }
                    )
                })
                .collect();
            let row = format!(
                "E18ROW|{day_name}|{}|seed {seed}|{:.1} h|{}|{:.0}|{}|{}|{}|{}|{}|{} / {}|{}",
                match (own_sig, own_kind) {
                    (false, _) => "host's cycle",
                    (true, SignalKind::Actuated) => "own",
                    (true, SignalKind::Pressure) => "own pressure",
                    (true, SignalKind::Recorded) => "own recorded",
                },
                (f + 1 - f0) as f64 * dt / 3600.0,
                trip_s.len(),
                pct(&trip_s, 50.0),
                conflicts_n,
                st.red_crossings,
                pb[0][0] + pb[0][1],
                over_no_right,
                frozen.len(),
                own_frozen[0],
                own_frozen[1],
                places.join("; ")
            );
            eprintln!("{row}");
            rows.push(row);
        }
        if (f + 1) % 450 == 0 {
            eprintln!(
                "frame {} on the roads {} conflicts {} put back {:?} wall {:.0} s",
                f + 1,
                out.hb.len(),
                conflicts_n,
                pb,
                wall.elapsed().as_secs_f64()
            );
        }
    }

    let es = a.emb_stats();
    let st = a.output().stats;
    println!(
        "E20 arrivals: hold {} (never take {} %): delivered {}; taken {} (unheld {}), untaken {}; at the stop now {} most {} longest {:.0} s; reports again {}, stops completed {}, past the stop {}",
        host.hold_arrivals,
        host.never_take_pct,
        (0..host.trips().len())
            .filter(|&k| host.phase[k] == TripPhase::Delivered)
            .count(),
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
    let delivered = (0..host.trips().len())
        .filter(|&k| host.phase[k] == TripPhase::Delivered)
        .count();
    // The refused entries and what they cost (`--refuse-share`, `--refuse-moves`).
    {
        let mut gh: Vec<(u32, u64)> = host_green_heads.iter().map(|(&j, &n)| (j, n)).collect();
        println!(
            "RELEASE169|releases given / given back in the yellow or all-red {:?}",
            a.release_counts
        );
        gh.sort_by(|x, y| y.1.cmp(&x.1).then(x.0.cmp(&y.0)));
        let total: u64 = gh.iter().map(|x| x.1).sum();
        println!(
            "REFUSE|share {refuse_share}|moves {refuse_moves:?}|at the line {refuse_at_line}|delivered {delivered}|entries {entries_all}|refused {refused_n} ({} vehicles)|given back: kept / rebuilt / refused {rl_ref:?}; before the line / again / carried past the line {rl_ref_how:?}|head-frames standing on green {total}; the five worst junctions {:?}",
            refused_trips.len(),
            &gh[..gh.len().min(5)]
        );
        let mut ent: Vec<((u32, u32), u64)> = entries.iter().map(|(&k, &n)| (k, n)).collect();
        ent.sort_by_key(|x| x.0);
        for &j in &entries_at {
            println!(
                "ENTRIES|junction {j}|by turn {:?}",
                ent.iter()
                    .filter(|x| x.0 .0 == j)
                    .map(|x| (x.0 .1, x.1))
                    .collect::<Vec<_>>()
            );
            // The busiest turn: from which segment end into which.
            if let Some(x) = ent.iter().filter(|x| x.0 .0 == j).max_by_key(|x| x.1) {
                let jn = &network.junctions[j as usize];
                let t = &jn.turns[x.0 .1 as usize];
                let head = |s: traffic_contract::SegmentId| {
                    jn.legs
                        .iter()
                        .find(|l| l.segment == s)
                        .map(|l| l.heading_deg)
                };
                println!(
                    "ENTRIES|junction {j} (id {:?})|busiest turn {}: segment {:?} {:?} lane {} (leg heading {:?}) into segment {:?} {:?} lane {} (leg heading {:?}), {} entries",
                    jn.id,
                    x.0 .1,
                    t.from_segment,
                    t.from_direction,
                    t.from_lane,
                    head(t.from_segment),
                    t.to_segment,
                    t.to_direction,
                    t.to_lane,
                    head(t.to_segment),
                    x.1
                );
            }
        }
    }
    let refused: u64 = es.refused_why[..5].iter().sum();
    let room = es.refused_why[3];
    let mut fns = frame_ns.clone();
    fns.sort_by(|x, y| x.total_cmp(y));
    head_gap.sort_by(|x, y| x.total_cmp(y));
    let mut md = String::new();
    let _ = writeln!(
        md,
        "# E15 mock host: {day_name}, {hours} h, step {}\n",
        shim::VERSION
    );
    let _ = writeln!(md, "The step's record: {record}.\n");
    let _ = writeln!(
        md,
        "Frames of 8 s, ticks of 2 s, {threads} threads, seed {seed}; the law's standing gap {jam} m; the writer's stop margin {STOP_MARGIN_M} m and gap {GAP_M} m.\n"
    );
    let _ = writeln!(
        md,
        "Lights: {} ({} junctions with a signal record; {} given to the step, {} handed back at the last frame).\n",
        if own_sig {
            match own_kind {
                SignalKind::Actuated => "the step's own (the actuated controller, 25.1)",
                SignalKind::Pressure => "the step's own (the pressure controller)",
                SignalKind::Recorded => "the step's own (the recorded cycle, 25.2)",
            }
        } else {
            "the host's recorded cycle"
        },
        n_signals,
        own.len(),
        own_seen
    );
    let _ = writeln!(
        md,
        "E18 rows: day | lights | seed | hours from the window's start | delivered | median trip, s | box conflicts | entries on red | waiting vehicles put back | fronts past the line without a right | heads standing at one place an hour or more | of those at the line of a junction of its own: their group green at some frame's end in the hour / never | their places\n"
    );
    for r in rows.iter().chain(&ped_rows) {
        let _ = writeln!(md, "    {r}");
    }
    let _ = writeln!(md);
    let _ = writeln!(md, "| measure | value |\n|---|---|");
    let _ = writeln!(
        md,
        "| box conflicts (entries beside a conflicting vehicle): all; in frames; the other put there by the host's writer; the other over its line, released | {conflicts_n}; {conflict_frames}; {conflicts_host_put}; {conflicts_overline} |"
    );
    let _ = writeln!(
        md,
        "| put back by the writer, waiting at the line (standing / moving) | {} / {} |",
        pb[0][0], pb[0][1]
    );
    let _ = writeln!(
        md,
        "| put back by the writer, the gap (standing / moving) | {} / {} |",
        pb[1][0], pb[1][1]
    );
    let _ = writeln!(
        md,
        "| put back by the writer, a box vehicle beyond its curve's end (standing / moving) | {} / {} |",
        pb[2][0], pb[2][1]
    );
    let _ = writeln!(
        md,
        "| vehicles put back (distinct) | {} |",
        pb_vehicles.len()
    );
    let _ = writeln!(
        md,
        "| relocate: kept / rebuilt / refused | {rl_kept} / {rl_rebuilt} / {rl_err} |"
    );
    let _ = writeln!(
        md,
        "| vehicle-frames with the front beyond the stop value and no right: not given so; given so | {over_no_right}; {over_no_right_given} |"
    );
    let _ = writeln!(
        md,
        "| vehicle-frames marked released by the host (its kept mark), front over, no right of the step: all; written so by the host the frame before | {over_marked_not_held}; {over_marked_written_prev} |"
    );
    let _ = writeln!(
        md,
        "| standing waiting lane heads, stop value minus front, m: p50 / p95 / p99 (n) | {:.2} / {:.2} / {:.2} ({}) |",
        pct(&head_gap, 50.0),
        pct(&head_gap, 95.0),
        pct(&head_gap, 99.0),
        head_gap.len()
    );
    let _ = writeln!(
        md,
        "| refusals by light / conflict / gap / room beyond / short exit lane; the room beyond's share | {:?}; {:.1} % |",
        &es.refused_why[..5],
        100.0 * room as f64 / refused.max(1) as f64
    );
    let _ = writeln!(
        md,
        "| holders before their line by frames held 1 / 2-4 / 5-16 / 17+ (all; standing) | {} |",
        shim::line_frames(&es).map_or("n/a".to_string(), |(x, y)| format!("{x:?}; {y:?}"))
    );
    let _ = writeln!(
        md,
        "| reached / delivered by the host | {} / {delivered} |",
        es.reached
    );
    let _ = writeln!(
        md,
        "| 23.33 (completed, 0.95): grants past a conflict held only by vehicles behind the asker in its lane's order; grants on room promised to them | {} ; {} |",
        a.behind_grants[0], a.behind_grants[1]
    );
    let _ = writeln!(
        md,
        "| crossings on red / hard brakes | {} / {} |",
        st.red_crossings, st.hard_brakes
    );
    if own_routes {
        let r = a.route_stats();
        let _ = writeln!(
            md,
            "| E19 own routes: plans (dropped as stale at apply); next segment changed; held back (plans / turns); let through at the line (then waited for the hand-back); new stops; routes ignored; no way; hand-back records (short not at the stop; first not the place's); stops admitted outside their road types; plans with no way inside the road types, made with every type | {} ({}); {}; {} / {}; {}; {}; {}; {}; {} ({}; {}); {}; {} |",
            es.own_plans,
            es.own_plan_stale,
            es.own_next_changed,
            es.own_plan_held,
            es.own_turn_held,
            es.own_free_next,
            es.own_new_stops,
            es.own_routes_ignored,
            es.own_unreachable,
            es.own_routes_out,
            es.own_out_short_not_at_stop,
            es.own_out_first_not_here,
            es.own_stop_closed,
            es.own_start_closed
        );
        let _ = writeln!(
            md,
            "| E19 the host's record at changes of segment: onto its first next; further along it; onto one not named (of those in a box) | {}; {}; {} ({}) |",
            host.own_shift, host.own_shift_far, host.own_unnamed, host.own_unnamed_box
        );
        let _ = writeln!(
            md,
            "| E19 the planner: jobs; work; jam re-routes; plans waiting at the last tick | {}; {}; {}; {} |",
            r.jobs, r.job_work, st.reroutes, st.plans_waiting
        );
        let per = |x: u64| x as f64 / es.take_overs.max(1) as f64;
        let _ = writeln!(
            md,
            "| steady cost: take-overs; plans kept from a take-over's misses (a take-over); plans made (a take-over) | {} ; {} ({:.1}) ; {} ({:.1}) |",
            es.take_overs, es.own_plans_kept, per(es.own_plans_kept), es.own_plans, per(es.own_plans)
        );
    }
    gap_excess.sort_by(|x, y| x.total_cmp(y));
    let _ = writeln!(
        md,
        "| gap put-backs, metres over the limit: p50 / p95 / p99 / max | {:.3} / {:.3} / {:.3} / {:.3} |",
        pct(&gap_excess, 50.0),
        pct(&gap_excess, 95.0),
        pct(&gap_excess, 99.0),
        gap_excess.last().copied().unwrap_or(f64::NAN)
    );
    for (wi, name) in ["waiting at the line", "the gap"].iter().enumerate() {
        let c = &pb_cause[wi];
        let _ = writeln!(
            md,
            "| put back for {name}, by cause (standing / moving): the vehicle placed by the host; its leader placed by the host; behind a vehicle put back just now; the step | {} / {}; {} / {}; {} / {}; {} / {} |",
            c[0][0], c[0][1], c[1][0], c[1][1], c[2][0], c[2][1], c[3][0], c[3][1]
        );
    }
    let bs = &box_stands;
    let mut er: Vec<(f32, f32)> = bs.exit_rears.clone();
    er.sort_by(|x, y| x.0.total_cmp(&y.0));
    let med = |v: &[(f32, f32)], k: usize| -> f64 {
        let mut x: Vec<f64> = v
            .iter()
            .map(|p| f64::from(if k == 0 { p.0 } else { p.1 }))
            .collect();
        x.sort_by(|a, b| a.total_cmp(b));
        pct(&x, 50.0)
    };
    let _ = writeln!(
        md,
        "| box vehicle-frames standing more than 30 frames, held by: the exit lane's last vehicle, no room by the host's position too / room by the host's position; a vehicle ahead in its box; one of another box into the same exit; a host-moved vehicle; the next line without a right; nothing | {} / {}; {}; {}; {}; {}; {} |",
        bs.exit_no_room, bs.exit_room_by_host, bs.in_box, bs.same_exit, bs.host_moved, bs.line, bs.nothing
    );
    let _ = writeln!(
        md,
        "| of those held by the exit lane's last vehicle: its rear beyond the box's end, m, p50 by the step / by the host's position | {:.2} / {:.2} |",
        med(&er, 0),
        med(&er, 1)
    );
    let _ = writeln!(md, "| E15's counts | {} |", shim::e15_counts(&a));
    let _ = writeln!(
        md,
        "| the step's calls per frame, ms: p50 / p95 / p99 / max (wall, this machine) | {:.2} / {:.2} / {:.2} / {:.2} |",
        pct(&fns, 50.0) / 1e6,
        pct(&fns, 95.0) / 1e6,
        pct(&fns, 99.0) / 1e6,
        fns.last().copied().unwrap_or(f64::NAN) / 1e6
    );
    let _ = writeln!(
        md,
        "\nThe first box conflicts:\n\n| frame | entering trip | movement | junction | other trip | its movement | where | put by the writer |\n|---|---|---|---|---|---|---|---|"
    );
    for e in &examples {
        let _ = writeln!(md, "{e}");
    }
    let _ = writeln!(
        md,
        "\nHolding the step's right, standing on a lane 17 frames in a row: front short of the line {}, over it {}\n",
        long_n[0], long_n[1]
    );
    for e in &long_examples {
        let _ = writeln!(md, "- {e}");
    }
    let _ = writeln!(
        md,
        "\nBox vehicles standing more than 30 frames held by nothing (the first):\n"
    );
    for e in &bs.examples {
        let _ = writeln!(md, "- {e}");
    }
    let _ = writeln!(
        md,
        "\n0.95's check: the step's invariant check at frames' ends: {inv_bad} failing (the first: {inv_first}); the largest gap put-back, {:.3} m over: {}\n",
        gap_max.0, gap_max.1
    );
    let _ = writeln!(md, "\nThe first put-backs the step caused:\n");
    for e in &step_examples {
        let _ = writeln!(md, "- {e}");
    }
    let _ = writeln!(md, "\nThe first fronts beyond the line without a right:\n");
    for e in &over_examples {
        let _ = writeln!(md, "- {e}");
    }
    if !a.red_samples.is_empty() {
        let _ = writeln!(md, "\nRed crossings ({}):\n", a.red_samples.len());
        for s in &a.red_samples {
            let _ = writeln!(
                md,
                "- tick {} trip {} j={} v_cross={:.3} (at change: tick {} light {} v={:.3} dist={:.3} can_stop={} stand={:.1}s, ncommit={}, released={})",
                s[0] as u64,
                s[1] as u32,
                s[11] as u32,
                s[10],
                s[2] as i64,
                s[4] as u32,
                s[5],
                s[6],
                s[7] as u32,
                s[8],
                s[12] as u32,
                s[16] as u32
            );
        }
    }
    if let Some(rp) = &host.replan {
        let l = format!(
            "THREEH replan samples {} replans {} changed {} failed {}
",
            rp.samples, rp.replans, rp.changed, rp.failed
        );
        eprint!("{l}");
        md.push_str(&l);
    }
    if let Some(th) = &three {
        let lines = th.lock().unwrap().lines();
        eprint!("{lines}");
        let _ = writeln!(
            md,
            "
```
{lines}```"
        );
    }
    std::fs::write(&out_path, &md).expect("write the report");
    if long_cut_on {
        print!("{}", long_cut.report(&a, dt));
        let mut prev = [0u64; 5];
        for (h, x) in gh_hour.iter().enumerate() {
            println!(
                "LONGCUT_HEADS {:02} {}",
                (6 + h) % 24,
                corridor::LONG_CUT_FIVE
                    .iter()
                    .enumerate()
                    .map(|(i, j)| format!("j{j} {}", x[i] - prev[i]))
                    .collect::<Vec<_>>()
                    .join(" ")
            );
            prev = *x;
        }
        if let Some(path) = &long_cut_trips {
            let mut o = String::from(
                "row,entry31_28_ab,seg31_28_ba,approach_five,elsewhere,box
",
            );
            let mut v: Vec<(&u32, &[u32; 5])> = long_cut.by_trip.iter().collect();
            v.sort();
            for (&trip, x) in v {
                let row = long_cut_rows
                    .get(trip as usize)
                    .copied()
                    .unwrap_or(u32::MAX);
                let _ = writeln!(o, "{row},{},{},{},{},{}", x[0], x[1], x[2], x[3], x[4]);
            }
            std::fs::write(path, o).expect("write --long-cut-trips");
        }
    }
    if green_heads {
        let mut v: Vec<(u32, (u64, u64))> = green_tally.iter().map(|(&j, &x)| (j, x)).collect();
        v.sort_by_key(|x| std::cmp::Reverse(x.1 .0));
        let total: u64 = v.iter().map(|x| x.1 .0).sum();
        let five: u64 = v.iter().take(5).map(|x| x.1 .0).sum();
        println!(
            "GREENHEADS total {total} worst5 {five} | {}",
            v.iter()
                .take(5)
                .map(|(j, (n, f))| format!("j{j} {n} head-frames in {f} frames"))
                .collect::<Vec<_>>()
                .join("; ")
        );
        let es = a.emb_stats();
        println!(
            "AT_STOP mean {:.1} most {} taken {} never {}",
            at_stop_sum as f64 / at_stop_frames.max(1) as f64,
            es.at_stop_max,
            host.arrivals_taken,
            host.arrivals_untaken
        );
    }
    if green_heads || host.delayed_stop.is_some() {
        // The delivered trips' median time over the whole run: from the trip's creation (the
        // scorecard's) and from its put on the road.
        let f0s = f0_of(day.window_s.0, dt) as f64 * dt;
        let med = |from: &dyn Fn(usize) -> f64| {
            let mut v: Vec<f64> = (0..host.trips().len())
                .filter(|&k| host.phase[k] == TripPhase::Delivered)
                .map(|k| host.end_s[k] + f0s - from(k))
                .collect();
            v.sort_by(|x, y| x.total_cmp(y));
            v.get(v.len() / 2).copied().unwrap_or(0.0)
        };
        println!(
            "TRIPTIME p50 from_creation {:.0} s from_road {:.0} s | green heads within {} m below {} m/s",
            med(&|k| host.created_s[k]),
            med(&|k| host.put_s[k]),
            green_at.0,
            green_at.1
        );
        let es = a.emb_stats();
        let (re_now, re_longest) = host.route_ended_now();
        println!(
            "DELAYED puts {} given {} late {} | ROUTEENDED trips {} reports {} most {} at_end {re_now} longest {re_longest:.0} s | out_short_not_at_stop {} new_stops {} routes_ignored {} plans {} stops_given_later {}",
            host.delayed_puts,
            host.delayed_given,
            host.delayed_late,
            host.re_trips.len(),
            host.re_reports,
            host.re_most,
            es.own_out_short_not_at_stop,
            es.own_new_stops,
            es.own_routes_ignored,
            es.own_plans,
            es.own_stops_given_later,
        );
    }
    if host.lot_join_frames > 0 || host.lot_join_moving {
        println!(
            "JOIN launches {} speed {} | stopped_within_30m_behind {join_stops} back_at_speed {join_back_n} mean_s {:.1} still_slow {}",
            host.lot_out_held,
            host.lot_join_speed,
            join_back_s / join_back_n.max(1) as f64,
            join_stopped.len()
        );
    }
    if host.take_live {
        println!(
            "TAKELIVE refused(frames) not_on_stop_seg {} too_far_or_leader {} kerb_at_rest_short {} lot_inner_lane {} in_box {} no_place {} | waiting_at_end {} by_reason {:?} most_frames {} | taken_most_frames {} taken_after_3plus {} | reach_not_taken {} stand_short_freed {} | {stand16}",
            host.take_refused[0],
            host.take_refused[1],
            host.take_refused[2],
            host.take_refused[3],
            host.take_refused[4],
            host.take_refused[5],
            host.arrivals_waiting(),
            host.waiting_by_reason().0,
            host.waiting_by_reason().1,
            host.take_tries_max,
            host.take_late3,
            a.emb_stats().reach_not_taken,
            a.emb_stats().stand_short_freed
        );
    }
    if host.lot_out_off {
        println!(
            "LOTWAIT off_road held {} seconds {:.0} held_at_once_mean {:.1}",
            host.lot_wait_n,
            host.lot_wait_s,
            host.lot_wait_s / (host.lot_frames.max(1) as f64 * dt)
        );
    }
    if host.lot_in_frames > 0 || host.lot_out.is_some() {
        println!(
            "LOTS pull_in_put {} refused {} frames {} | pull_out_held {} refused {} held_frames {} held_at_once_mean {:.1}",
            host.lot_in_put,
            host.lot_in_refused,
            host.lot_in_frames,
            host.lot_out_held,
            host.lot_out_refused,
            host.lot_out_frames,
            host.lot_out_frames as f64 / host.lot_frames.max(1) as f64
        );
    }
    if !host.rec_path.is_empty() {
        println!(
            "RECPATH puts_on_path {} not_on_path {} stops_given_near_end {} left_path {} refills {}",
            host.rec_path_puts,
            host.rec_path_missed,
            host.rec_path_given,
            host.rec_path_left,
            host.rec_path_refills
        );
    }
    if !host.rec_last.is_empty() {
        println!(
            "RECSTOP chosen_on_recorded_segment {} of_them_full {} fell_back {}",
            host.rec_hit, host.rec_full, host.rec_miss
        );
    }
    if host.arr_moved_frames > 0 {
        println!(
            "ARRMOVED frames {} speed {} put {} refused {}",
            host.arr_moved_frames, host.arr_moved_speed, host.arr_moved_put, host.arr_moved_refused
        );
    }
    if host.flip_either {
        let es = a.emb_stats();
        println!(
            "FLIP named_again {} of_held {} takes_refused {takes_refused} | plans {} new_stops {} plans_across {} delivered {}",
            host.flips,
            host.flips_held,
            es.own_plans,
            es.own_new_stops,
            es.own_plans_across,
            host.phase.iter().filter(|p| **p == TripPhase::Delivered).count(),
        );
    }
    if stop_trace {
        let mut by: std::collections::BTreeMap<(u32, usize), u64> = Default::default();
        let mut passed = 0u64;
        for (k, ph) in host.phase.iter().enumerate() {
            if *ph != TripPhase::Delivered {
                continue;
            }
            let t = host.trips()[k].trip;
            if let Some(st) = host.stop_for(t) {
                *by.entry((st.segment, st.direction.index())).or_default() += 1;
            }
            passed += u64::from(other_dir_seen.contains(&t.0));
        }
        println!(
            "STOPDIR moved_to_dir0 {} delivered_passed_and_back {passed} seen_other_dir_all {} | 31:1 {} 28:1 {} 31:0 {} 28:0 {}",
            host.stops_dir0,
            other_dir_seen.len(),
            by.get(&(31, 1)).copied().unwrap_or(0),
            by.get(&(28, 1)).copied().unwrap_or(0),
            by.get(&(31, 0)).copied().unwrap_or(0),
            by.get(&(28, 0)).copied().unwrap_or(0),
        );
        // L1 (23.38): by the direction each trip arrived in (its first report's place), and
        // the trips handed back on their stop's segment in the other direction than the one
        // they arrived in (on a marked segment or not; already there in their first hand-back
        // or not); the step's own count of 23.38 (c).
        let mut arr: std::collections::BTreeMap<(u32, usize), u64> = Default::default();
        let (mut back_m, mut back_u, mut back_m_start, mut back_u_start) = (0u64, 0u64, 0u64, 0u64);
        for (k, ph) in host.phase.iter().enumerate() {
            if *ph != TripPhase::Delivered {
                continue;
            }
            let t = host.trips()[k].trip.0;
            let Some(&(seg, d)) = arr_at.get(&t) else {
                continue;
            };
            *arr.entry((seg, d)).or_default() += 1;
            let other = 1u8 << (1 - d);
            if dirs_seen.get(&t).copied().unwrap_or(0) & other == 0 {
                continue;
            }
            let marked = host.seg_marked.get(seg as usize).copied().unwrap_or(false);
            let start = first_seen.get(&t).copied().unwrap_or(0) & other != 0;
            match (marked, start) {
                (true, false) => back_m += 1,
                (true, true) => back_m_start += 1,
                (false, false) => back_u += 1,
                (false, true) => back_u_start += 1,
            }
        }
        let es = a.emb_stats();
        println!(
            "ARRDIR 31:1 {} 28:1 {} 31:0 {} 28:0 {} | other_dir_then_arrived marked {back_m} (+{back_m_start} started there) unmarked {back_u} (+{back_u_start} started there) | step: pass_back {} marked {} (+{} / {} there when given) plans_across {} routes_again {}",
            arr.get(&(31, 1)).copied().unwrap_or(0),
            arr.get(&(28, 1)).copied().unwrap_or(0),
            arr.get(&(31, 0)).copied().unwrap_or(0),
            arr.get(&(28, 0)).copied().unwrap_or(0),
            es.own_pass_back,
            es.own_pass_back_marked,
            es.own_pass_back_start,
            es.own_pass_back_start_marked,
            es.own_plans_across,
            es.own_routes_again,
        );
    }
    for ((s, d, next, req), n) in &tally {
        println!("HEADTALLY {s}:{d} next {next} {req} {n}");
    }
    print!("{md}");
}
