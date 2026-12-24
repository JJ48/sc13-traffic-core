//! J1: the capacity of one junction, in isolation (see `docs/j1_predictions.md`, written
//! before the runs, and `docs/j1_report.md`).
//!
//! Networks. A junction with four arms of `--alen` m (default 1,500): east, north, west and
//! south. Each arm carries kerb origins from 400 m to `--alen` − 50 m up its inbound
//! direction, and 10 destination places near its far end on the outbound direction. Trips
//! go 60 % straight, 20 % left and 20 % right, at `--rate` trips per second per approach
//! lane: above capacity, so the queues stand.
//!
//! The case names `<control><lanes>[@<block>]`:
//! - `signal`: two groups, actuated (horizontal arms against vertical);
//! - `stop`: an all-way stop;
//! - `yield`: east–west priority, north–south yield;
//! - `merge`: a T, west and south inbound only, every trip to the east arm, uncontrolled;
//! - `lot` / `lotq`: a straight road through a two-leg junction (free / all-way stop), a
//!   building with a lot 200 m before it at `--lotrate` trips per second; `kerb` / `kerbq`:
//!   the same building as a plain kerb place (a launch from the kerb);
//!
//! A `p` after the lanes (`signal1p`): each far inbound arm ends in a 45 m segment with a
//! left-turn pocket on the inside, as milestone 1's pocket corridor (lane 3's S1).
//!
//! `@60` or `@150` puts a second junction of the same control that far east of the first,
//! with its own north and south arms; the east arm continues from it.
//!
//! The switches, one at a time (`--switches base,req,hold1,...`):
//! - `req`: ask from the stopping distance plus two ticks (braking share 1, margin 0);
//!   `req2`: the same with a 2 m margin (a head standing at the line still asks);
//! - `hold1`: hold one junction ahead, not four;
//! - `room0`: `s_queue` 0;
//! - `gap0` / `gap10` / `gap20` / `gap30`: `gap_accept_s` 0 / 10 / 20 / 30;
//! - `red`: all-red 4 s, yellow 10 s;
//! - `ming`: min green 8 s;
//! - `gapout`: gap-out 30 s;
//! - `lenient`: room0, gap0, red, ming and gapout together (asking late is not lenient:
//!   see the report).
//! - `standing`: CONTRACT 16.5 (`StepParams::standing_first`), a head standing at its line
//!   before a vehicle of an equal approach still approaching;
//! - `fixed`: a fixed cycle of 450 / 30 / 0 s; `recorded`: the junction's recorded cycle
//!   (CONTRACT 25.2; j1's junctions have no record, so 450 s green, 30 s yellow, no all-red);
//! - `yclear`: the yellow clearance (lane 3's proposal, `StepParams::yellow_clear_s` = the
//!   all-red); combine with `+`, e.g. `yclear+gap0`.
//!
//! usage: cargo run --release -p traffic-core --example j1 -- --cases signal1,stop1
//!        [--switches base] [--seeds 10] [--hours 2.5] [--warm 1.0] [--rate 0.2]
//!        [--tick 2] [--out docs/j1_runs.md]
// The demand (exponential gaps between trips) is this harness's, not the step's: CONTRACT
// 18.23 binds the core, so the platform's `ln` is allowed here.
#![allow(clippy::disallowed_methods)]

use std::collections::HashMap;
use std::fmt::Write as _;

use std::ops::Add as _;
use traffic_bench::checks::Checker;
use traffic_bench::city::{
    from_layout, City, Control, Dir, Layout, Lot, LotShape, Turn, LANE_WIDTH_M,
};
use traffic_bench::driver::{run, Frame, Observer, RunOpts, Scenario, TickCtx};
use traffic_bench::frames::Schedule;
use traffic_bench::geom::Bezier;
use traffic_bench::geom::P2;
use traffic_bench::measures::PocketTrace;
use traffic_bench::network;
use traffic_bench::rng::Rng;
use traffic_bench::trips::{draw_vehicle, Input, Script};
use traffic_contract as tc;
use traffic_core::rules::actuated::{Actuated, ActuatedParams};
use traffic_core::rules::pressure::{Pressure, PressureParams};
use traffic_core::rules::recorded::Recorded;
use traffic_core::rules::standin::{FixedTime, FixedTimeParams};
use traffic_core::rules::{Rules, SignalKind};
use traffic_core::{grant_kind, Config, Core};

fn arg(args: &[String], k: &str) -> Option<String> {
    args.iter()
        .position(|a| a == k)
        .and_then(|i| args.get(i + 1).cloned())
}

#[derive(Clone, Copy, PartialEq, Debug)]
enum Ctl {
    Signal,
    Stop,
    /// East–west priority, north–south yield.
    Yield,
    /// North–south priority, east–west yield (the row's road yields).
    YieldV,
    /// CONTRACT 16.5's case (junction 274 of day c): a T, east and west yield to each other
    /// facing, the south arm an all-way stop; no priority road.
    YieldT,
    /// No control at all (every approach uncontrolled).
    Free,
    Merge,
    /// A straight road through a two-leg junction (free, or an all-way stop so the lane
    /// stands), with a building's lot 200 m before it whose exit joins the kerb lane.
    Lot,
    LotQ,
    /// The same with a plain kerb place instead of the lot (a building's launch).
    Kerb,
    KerbQ,
    /// The kerb case's road without its junction: one segment from the far west end to the
    /// far east end, the same kerbs and destinations (lane 3's S3: the lane without the
    /// junction). The flow is measured where the junction would be.
    Line,
}

/// A case: `<control>[-<control>...]<lanes>[@<block m>[x<junctions>]]`, e.g. `signal1`,
/// `yield1@60`, `free1@60x3`, `signal-yieldv1@150` (the first junction signalled, the
/// second yielding on the row). Junctions without a control of their own take the last.
#[derive(Clone, Debug)]
struct Case {
    name: String,
    ctls: Vec<Ctl>,
    lanes: u8,
    block: f64,
    /// A `p` after the lanes: each far inbound arm ends in a 45 m segment with one more
    /// lane, a left-turn pocket on the inside (milestone 1's pocket corridor).
    pocket: bool,
}

impl Case {
    fn ctl(&self) -> Ctl {
        self.ctls[0]
    }
    fn n(&self) -> usize {
        self.ctls.len()
    }
}

fn parse_ctl(c: &str) -> Ctl {
    match c {
        "signal" => Ctl::Signal,
        "stop" => Ctl::Stop,
        "yield" => Ctl::Yield,
        "yieldv" => Ctl::YieldV,
        "yieldt" => Ctl::YieldT,
        "free" => Ctl::Free,
        "merge" => Ctl::Merge,
        "lot" => Ctl::Lot,
        "lotq" => Ctl::LotQ,
        "kerb" => Ctl::Kerb,
        "kerbq" => Ctl::KerbQ,
        "line" => Ctl::Line,
        c => panic!("unknown control {c}"),
    }
}

fn parse_case(s: &str) -> Case {
    let (head, tail) = match s.split_once('@') {
        Some((h, b)) => (h, Some(b)),
        None => (s, None),
    };
    let (head, pocket) = match head.strip_suffix('p') {
        Some(h) => (h, true),
        None => (head, false),
    };
    let lanes: u8 = head[head.len() - 1..].parse().expect("lanes digit");
    let mut ctls: Vec<Ctl> = head[..head.len() - 1].split('-').map(parse_ctl).collect();
    let (block, n) = match tail {
        None => (0.0, 1),
        Some(t) => match t.split_once('x') {
            Some((b, n)) => (b.parse().expect("block m"), n.parse().expect("count")),
            None => (t.parse().expect("block m"), 2),
        },
    };
    while ctls.len() < n {
        ctls.push(*ctls.last().unwrap());
    }
    ctls.truncate(n);
    assert!(
        !matches!(ctls[0], Ctl::Merge) || n <= 2,
        "a merge row has at most two junctions"
    );
    assert!(
        !matches!(ctls[0], Ctl::Lot | Ctl::LotQ | Ctl::Kerb | Ctl::KerbQ) || n == 1,
        "the lot case has one junction"
    );
    Case {
        name: s.to_string(),
        ctls,
        lanes,
        block,
        pocket,
    }
}

/// Ticks a queue's starter is followed after its green began.
const TRACK_TICKS: usize = 60;

/// An arm's direction from its junction: 0 east, 1 north, 2 west, 3 south.
const ARM_NAMES: [&str; 4] = ["E", "N", "W", "S"];

/// What is at the end of a junction's arm.
#[derive(Clone, Copy, Debug)]
enum ArmEnd {
    None,
    /// A far end: its destination id.
    Far {
        dest: u32,
    },
    /// A link to the next or previous junction of the row.
    Link {
        to: usize,
    },
}

struct TestNet {
    city: City,
    /// The measured junctions (city ids), west to east.
    js: Vec<u32>,
    /// Per measured junction, per arm.
    arms: Vec<[ArmEnd; 4]>,
    /// Origins: (places, junction index, arm).
    origins: Vec<(Vec<u32>, usize, usize)>,
    /// The links between the junctions (segments; AtoB runs west, into the western one).
    links: Vec<u32>,
    /// The lot case: the building with the lot.
    lot: Option<u32>,
    /// Where the flow past a point is measured (segment, metres from its a end), lane
    /// direction a to b, lane 0: the lot and kerb cases at the building, the line where the
    /// junction would be.
    spot: Option<(u32, f64)>,
    /// The pocket case: the west arm of the first junction (upstream segment, pocket
    /// segment), both toward the junction in AtoB.
    pocket: Option<(u32, u32)>,
}

fn build(case: &Case, alen: f64) -> TestNet {
    if case.ctl() == Ctl::Line {
        return build_line(case, alen);
    }
    let mut l = Layout::default();
    let jn = |l: &mut Layout, x: f64, y: f64| {
        l.junctions.push(P2::new(x, y));
        l.junctions.len() as u32 - 1
    };
    let lanes = case.lanes;
    let n = case.n();
    let ctl0 = case.ctl();
    let js: Vec<u32> = (0..n)
        .map(|i| jn(&mut l, i as f64 * case.block, 0.0))
        .collect();
    let mut arms: Vec<[ArmEnd; 4]> = vec![[ArmEnd::None; 4]; n];
    let dirs = [(1.0, 0.0), (0.0, 1.0), (-1.0, 0.0), (0.0, -1.0)];
    let lotcase = matches!(ctl0, Ctl::Lot | Ctl::LotQ | Ctl::Kerb | Ctl::KerbQ);
    let mut origins = Vec::new();
    let mut pocket_w = None;
    let mut far_arm = |l: &mut Layout, ji: usize, k: usize| -> ArmEnd {
        let (dx, dy) = dirs[k];
        let at = l.junctions[js[ji] as usize];
        let f = jn(l, at.x + dx * alen, at.y + dy * alen);
        let inbound = !(matches!(
            ctl0,
            Ctl::Merge | Ctl::Lot | Ctl::LotQ | Ctl::Kerb | Ctl::KerbQ
        ) && k == 0);
        // The segment points into the junction: inbound is AtoB, outbound BtoA. With a
        // pocket: far end -> split 45 m before the junction -> the pocket segment.
        let end = if case.pocket && inbound {
            let pk = 45.0;
            jn(l, at.x + dx * pk, at.y + dy * pk)
        } else {
            js[ji]
        };
        l.segments.push((f, end, lanes));
        let seg = l.segments.len() as u32 - 1;
        if end != js[ji] {
            l.segments.push((end, js[ji], lanes));
            let ps = l.segments.len() as u32 - 1;
            l.pockets.push(ps);
            if ji == 0 && k == 2 {
                pocket_w = Some((seg, ps));
            }
        }
        if inbound {
            let np = 20;
            let (a, z) = (50.0 / alen, (alen - 400.0) / alen);
            let places: Vec<u32> = (0..np)
                .map(|q| {
                    let t = a + (z - a) * q as f64 / (np - 1) as f64;
                    l.places.push((seg, Dir::AtoB, t, 1_000_000));
                    l.places.len() as u32 - 1
                })
                .collect();
            origins.push((places, ji, k));
        }
        let dest: Vec<u32> = (0..10)
            .map(|q| {
                let t = 0.04 + 0.01 * q as f64 * (1500.0 / alen);
                l.places.push((seg, Dir::BtoA, t, 1_000_000));
                l.places.len() as u32 - 1
            })
            .collect();
        l.destinations.push(dest);
        ArmEnd::Far {
            dest: l.destinations.len() as u32 - 1,
        }
    };
    // Arms: east first at the last junction (so that in the one-junction lot case the west
    // arm is segment 1), then the links, then the rest.
    arms[n - 1][0] = far_arm(&mut l, n - 1, 0);
    let mut links = Vec::new();
    for i in 0..n - 1 {
        l.segments.push((js[i + 1], js[i], lanes));
        links.push(l.segments.len() as u32 - 1);
        arms[i][0] = ArmEnd::Link { to: i + 1 };
        arms[i + 1][2] = ArmEnd::Link { to: i };
    }
    arms[0][2] = far_arm(&mut l, 0, 2);
    for (i, arm) in arms.iter_mut().enumerate() {
        let side: &[usize] = match ctl0 {
            Ctl::Merge | Ctl::YieldT if i == 0 => &[3],
            Ctl::Merge | Ctl::Lot | Ctl::LotQ | Ctl::Kerb | Ctl::KerbQ => &[],
            _ => &[1, 3],
        };
        for &k in side {
            arm[k] = far_arm(&mut l, i, k);
        }
    }
    for (i, &j) in js.iter().enumerate() {
        match case.ctls[i] {
            Ctl::Signal => l.signals.push(j),
            Ctl::Stop | Ctl::LotQ | Ctl::KerbQ => l.stops.push(j),
            _ => {}
        }
    }
    // The lot: on the west arm (segment 1: east is built first), 200 m before the junction,
    // a building place whose lot is set after the city is made.
    let mut lot = None;
    if lotcase {
        let seg = 1u32;
        l.places
            .push((seg, Dir::AtoB, (alen - 200.0) / alen, 1_000_000));
        lot = Some(l.places.len() as u32 - 1);
    }
    let mut city = from_layout(&l);
    if let Some(b) = lot.filter(|_| matches!(ctl0, Ctl::Lot | Ctl::LotQ)) {
        let (depth, width) = (12.0, 20.0);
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
        let bd = &mut city.buildings[b as usize];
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
    }
    for (i, &j) in js.iter().enumerate() {
        let major_h = match case.ctls[i] {
            Ctl::Yield => true,
            Ctl::YieldV => false,
            Ctl::YieldT => {
                for leg in &mut city.junctions[j as usize].legs {
                    leg.control = if leg.heading.cos().abs() > 0.7 {
                        Control::Yield
                    } else {
                        Control::AllWayStop
                    };
                }
                continue;
            }
            _ => continue,
        };
        for leg in &mut city.junctions[j as usize].legs {
            let horizontal = leg.heading.cos().abs() > 0.7;
            leg.control = if horizontal == major_h {
                Control::Priority
            } else {
                Control::Yield
            };
        }
    }
    let spot = lot.map(|b| {
        let bd = &city.buildings[b as usize];
        (
            bd.segment,
            bd.param * city.segments[bd.segment as usize].length_m,
        )
    });
    TestNet {
        city,
        js,
        arms,
        origins,
        links,
        lot,
        spot,
        pocket: pocket_w,
    }
}

/// The `line` case: the kerb case's west arm and east arm as one segment, no junction
/// between. Node 0 (the far east end) stands in as the measured junction; nothing reaches it.
fn build_line(case: &Case, alen: f64) -> TestNet {
    let mut l = Layout::default();
    l.junctions.push(P2::new(alen, 0.0));
    l.junctions.push(P2::new(-alen, 0.0));
    l.segments.push((1, 0, case.lanes));
    let total = 2.0 * alen;
    // The kerb case's origins: 50 m to alen - 400 m from the far west end.
    let np = 20;
    let (a, z) = (50.0 / total, (alen - 400.0) / total);
    let places: Vec<u32> = (0..np)
        .map(|q| {
            let t = a + (z - a) * q as f64 / (np - 1) as f64;
            l.places.push((0, Dir::AtoB, t, 1_000_000));
            l.places.len() as u32 - 1
        })
        .collect();
    // Its destinations: 60 to 150 m before the far east end, on the same direction.
    let dest: Vec<u32> = (0..10)
        .map(|q| {
            let from_end = (0.04 + 0.01 * q as f64) * 1500.0;
            l.places
                .push((0, Dir::AtoB, (total - from_end) / total, 1_000_000));
            l.places.len() as u32 - 1
        })
        .collect();
    l.destinations.push(dest);
    let city = from_layout(&l);
    let mut arms = vec![[ArmEnd::None; 4]];
    arms[0][0] = ArmEnd::Far { dest: 0 };
    TestNet {
        city,
        js: vec![0],
        arms,
        origins: vec![(places, 0, 2)],
        links: Vec::new(),
        lot: None,
        spot: Some((0, alen)),
        pocket: None,
    }
}

/// The destination of a trip from arm `k` of junction `ji` taking `turn` (0 straight, 1
/// left, 2 right) there, straight on along the row.
fn dest_of(net: &TestNet, ji: usize, k: usize, turn: usize) -> Option<u32> {
    let out = match turn {
        0 => (k + 2) % 4,
        1 => (k + 3) % 4,
        _ => (k + 1) % 4,
    };
    let mut j = ji;
    loop {
        match net.arms[j][out] {
            ArmEnd::None => return None,
            ArmEnd::Far { dest } => return Some(dest),
            ArmEnd::Link { to } => j = to,
        }
    }
}

fn at(s: f64) -> tc::SimTime {
    tc::SimTime((s * 1e6).round() as u64)
}

fn script(
    net: &TestNet,
    case: &Case,
    (rate, side_rate, lot_rate): (f64, f64, f64),
    end_s: f64,
    seed: u64,
    o: &Opts,
) -> Script {
    let mut trips = Vec::new();
    let mut created_at = Vec::new();
    let mut inputs = Vec::new();
    for (q, (places, ji, k)) in net.origins.iter().enumerate() {
        let mut rng = Rng::new(seed).fork(0x4A31 + q as u64);
        // S10: `--arm-rate K:R` overrides the rate of the first junction's arm K.
        let r = o
            .arm_rates
            .iter()
            .find(|(a, _)| *ji == 0 && a == k)
            .map_or(if *ji > 0 { side_rate } else { rate }, |x| x.1)
            * case.lanes as f64;
        let mut t = 0.0;
        loop {
            t += -(1.0 - rng.f64()).ln() / r;
            if t >= end_s {
                break;
            }
            let u = rng.f64();
            // The merge: every trip to the east arm (west straight on, south right).
            let turn = if case.ctl() == Ctl::Merge {
                if *k == 3 {
                    2
                } else {
                    0
                }
            } else if u < 0.8 - o.lefts {
                0
            } else if u < 0.8 {
                1
            } else {
                2
            };
            // A movement with no arm (the merge's T): straight, then right.
            let dest = dest_of(net, *ji, *k, turn)
                .or_else(|| dest_of(net, *ji, *k, 0))
                .or_else(|| dest_of(net, *ji, *k, 2))
                .or_else(|| dest_of(net, *ji, *k, 1))
                .expect("a destination");
            let id = trips.len() as u32;
            let mut candidates = [tc::DestinationId(0); tc::MAX_CANDIDATES];
            candidates[0] = tc::DestinationId(dest);
            trips.push(tc::TripSpec {
                trip: tc::TripId(id),
                origin: tc::BuildingId(*rng.pick(places)),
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
    if let Some(b) = net.lot {
        let mut rng = Rng::new(seed).fork(0x4C07);
        let dest = dest_of(net, 0, 2, 0).expect("east");
        let mut t = 0.0;
        loop {
            t += -(1.0 - rng.f64()).ln() / lot_rate;
            if t >= end_s {
                break;
            }
            let id = trips.len() as u32;
            let mut candidates = [tc::DestinationId(0); tc::MAX_CANDIDATES];
            candidates[0] = tc::DestinationId(dest);
            trips.push(tc::TripSpec {
                trip: tc::TripId(id),
                origin: tc::BuildingId(b),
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
    // S10's 137 case (`--burst K:N:T`): N lefts on the first junction's arm K at T s, at once.
    if let Some((k, n, t0)) = o.burst {
        let (places, _, _) = net
            .origins
            .iter()
            .find(|(_, ji, a)| *ji == 0 && *a == k)
            .expect("--burst: arm");
        let mut rng = Rng::new(seed).fork(0xB0B5);
        let dest = dest_of(net, 0, k, 1).expect("--burst: a left");
        for x in 0..n {
            let id = trips.len() as u32;
            let mut candidates = [tc::DestinationId(0); tc::MAX_CANDIDATES];
            candidates[0] = tc::DestinationId(dest);
            trips.push(tc::TripSpec {
                trip: tc::TripId(id),
                origin: tc::BuildingId(places[x % places.len().min(2)]),
                vehicle: draw_vehicle(&mut rng),
                candidates,
                candidate_count: 1,
                start: Default::default(),
                start_on: None,
            });
            created_at.push(at(t0 + x as f64));
            inputs.push((at(t0 + x as f64), Input::AddTrip(id)));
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

/// One approach lane of a measured junction.
#[derive(Clone, Debug, Default)]
struct AppLane {
    /// Measured junction index, arm, lane.
    ji: usize,
    arm: usize,
    lane: u8,
    group: Option<u8>,
    /// The front-most offset ever seen on it (the stop line, within the margin).
    line: f32,
    entries: u32,
    by_kind: [u32; 3],
    entries_yellow: u32,
    entries_red: u32,
    green_s: f64,
    /// Seconds of green in which no vehicle of this approach lane was in the box.
    green_empty_s: f64,
    last_entry: f64,
    next_queued: bool,
    headways: Vec<f64>,
    /// Head standing at the line, seconds; of which with the box empty, own light green
    /// (or none) and no vehicle moving within reach on another approach.
    head_wait_s: f64,
    head_idle_s: f64,
    /// Each head's wait standing at the line, seconds, in the window (the one still waiting
    /// at the end counted with its wait so far); the current head's so far.
    waits: Vec<f64>,
    cur_wait: f64,
    /// The same for heads turning left at this junction (their trip's turn), and the trip
    /// of the head now waiting.
    left_waits: Vec<f64>,
    wait_trip: u32,
    /// The same, counted only with a vehicle queued behind the head.
    head_idle_queued_s: f64,
}

/// A group's greens: their lengths, and whether a queue stood at the end.
#[derive(Clone, Debug, Default)]
struct GroupLog {
    start: Option<f64>,
    /// Since this green's start while a vehicle from another group's approach is still in
    /// the box; each green's such seconds.
    blocked_from: Option<f64>,
    start_blocked: Vec<f64>,
    greens: Vec<(f64, u32)>,
    /// The green's start, kept through its yellow; the red's start.
    span_start: Option<f64>,
    red_start: Option<f64>,
    /// The longest span from a green's start to the red (pedestrians cross on red).
    walk_wait_max: f64,
    reds: Vec<f64>,
}

/// One lane of a link between two junctions of the row.
#[derive(Clone, Debug, Default)]
struct LinkLane {
    /// Index of the link, its direction (0 AtoB: west), lane.
    link: usize,
    dir: u8,
    lane: u8,
    /// The junction (measured index) that feeds it.
    feeder: usize,
    /// Ticks its tail stood; the room free at its start then (1 m bins), and the
    /// vehicles on it.
    standing: u64,
    free_hist: Vec<u32>,
    n_sum: u64,
    n_max: u32,
    /// Ticks the tail and its leader both stood: the gap between them (0.25 m bins).
    gap_hist: Vec<u32>,
    /// The tail's room was below `ROOM_M` at the last tick.
    short: bool,
    /// Times the room at its start came back to `ROOM_M` or more, with the feeding
    /// junction's lights then.
    room_events: Vec<(f64, Option<[tc::Light; 2]>)>,
    /// Ticks its free room was below `ROOM_M` while the tail stood.
    short_ticks: u64,
}

/// The room the entry rule asks for the reference car (6.3 m + `s_queue` 2 m).
const ROOM_M: f32 = 8.3;

struct Obs {
    warm_s: f64,
    tick_s: f64,
    /// City junction ids measured.
    js: Vec<u32>,
    /// Network approach (segment, direction) and lane -> index into `lanes`.
    lane_ix: HashMap<(u32, u8, u8), usize>,
    lanes: Vec<AppLane>,
    /// Per measured junction: per turn index, the approach lane index and kind (0 straight,
    /// 1 left, 2 right).
    turn_of: Vec<HashMap<u32, (usize, usize)>>,
    /// Per tick (index: seconds / tick): the lights per measured junction, and per approach
    /// lane whether its front-most vehicle is within `QUEUE_M` of the line.
    lights_log: Vec<Vec<Option<[tc::Light; 2]>>>,
    queued_log: Vec<Vec<bool>>,
    /// Per tick and lane: the head's trip when it stands at the line, else `u32::MAX`.
    still_log: Vec<Vec<u32>>,
    /// Queues starting on green (in the window): per tracked trip its measured junction,
    /// rank in the standing queue (1 the head), the green's tick and its type's acceleration;
    /// and its speed at each tick for up to [`TRACK_TICKS`] ticks.
    starters: HashMap<u32, (usize, u8, usize, f32)>,
    speeds: HashMap<u32, Vec<(usize, f32)>>,
    groups: Vec<[GroupLog; 2]>,
    /// Measured junction: signal view index.
    sig_ix: Vec<Option<usize>>,
    /// (segment, direction, lane) of a link lane -> index into `links`.
    link_ix: HashMap<(u32, u8, u8), usize>,
    links: Vec<LinkLane>,
    /// Per trip: its turn at the junction of its origin arm (0 straight, 1 left, 2 right;
    /// 255 unknown, e.g. from the lot).
    trip_kind: Vec<u8>,
}

const REACH_M: f32 = 30.0;
const QUEUE_M: f32 = 50.0;

impl Obs {
    fn new(net: &TestNet, n: &tc::Network, warm_s: f64, tick_s: f64, trip_kind: Vec<u8>) -> Self {
        let mut lane_ix = HashMap::new();
        let mut lanes = Vec::new();
        let mut turn_of = Vec::new();
        for (ji, &j) in net.js.iter().enumerate() {
            let cj = &net.city.junctions[j as usize];
            let nj = &n.junctions[j as usize];
            let mut tmap = HashMap::new();
            for (ti, t) in nj.turns.iter().enumerate() {
                let key = (
                    t.from_segment.0,
                    t.from_direction.index() as u8,
                    t.from_lane,
                );
                let ix = *lane_ix.entry(key).or_insert_with(|| {
                    // The arm: the leg of this segment, by heading.
                    let leg = cj
                        .legs
                        .iter()
                        .find(|g| g.segment == t.from_segment.0)
                        .expect("leg");
                    let arm =
                        ((leg.heading.to_degrees().rem_euclid(360.0) + 45.0) / 90.0) as usize % 4;
                    let group = nj
                        .approaches
                        .iter()
                        .find(|a| a.segment == t.from_segment)
                        .and_then(|a| a.signal_group);
                    lanes.push(AppLane {
                        ji,
                        arm,
                        lane: t.from_lane,
                        group,
                        last_entry: f64::NEG_INFINITY,
                        ..AppLane::default()
                    });
                    lanes.len() - 1
                });
                let kind = match cj.movements[ti].turn {
                    Turn::Straight => 0,
                    Turn::Left | Turn::UTurn => 1,
                    Turn::Right => 2,
                };
                tmap.insert(ti as u32, (ix, kind));
            }
            turn_of.push(tmap);
        }
        let mut link_ix = HashMap::new();
        let mut links = Vec::new();
        for (li, &seg) in net.links.iter().enumerate() {
            for dir in 0..2u8 {
                for lane in 0..net.city.segments[seg as usize].lanes[dir as usize] {
                    link_ix.insert((seg, dir, lane), links.len());
                    links.push(LinkLane {
                        link: li,
                        dir,
                        lane,
                        // AtoB runs west, into junction `li`: fed by `li + 1`.
                        feeder: if dir == 0 { li + 1 } else { li },
                        free_hist: vec![0; 64],
                        gap_hist: vec![0; 40],
                        ..LinkLane::default()
                    });
                }
            }
        }
        let sig_ix = net
            .js
            .iter()
            .map(|&j| {
                n.junctions
                    .iter()
                    .filter(|x| x.signal.is_some())
                    .position(|x| x.id.0 == j)
            })
            .collect();
        Obs {
            warm_s,
            tick_s,
            js: net.js.clone(),
            lane_ix,
            lanes,
            turn_of,
            lights_log: Vec::new(),
            queued_log: Vec::new(),
            still_log: Vec::new(),
            starters: HashMap::new(),
            speeds: HashMap::new(),
            groups: vec![Default::default(); net.js.len()],
            sig_ix,
            link_ix,
            links,
            trip_kind,
        }
    }
}

impl Observer for Obs {
    fn frame(&mut self, _f: &Frame, _out: &tc::StepOutput) {}
    fn wants_ticks(&self) -> bool {
        true
    }
    fn tick(&mut self, c: &TickCtx, out: &tc::StepOutput) {
        let t = out.now.as_secs_f64();
        let on = t >= self.warm_s;
        let dt = self.tick_s;
        // Lights per measured junction.
        let mut lights: Vec<Option<[tc::Light; 2]>> = Vec::with_capacity(self.js.len());
        for (ji, &j) in self.js.iter().enumerate() {
            let l = self.sig_ix[ji].and_then(|_| {
                out.signals
                    .iter()
                    .find(|s| s.junction == j)
                    .map(|s| [s.groups[0].light, s.groups[1].light])
            });
            lights.push(l);
        }
        // Heads, followers and movers per approach lane.
        let nl = self.lanes.len();
        let mut head: Vec<Option<(f32, f32)>> = vec![None; nl];
        let mut head_trip: Vec<u32> = vec![u32::MAX; nl];
        let mut second: Vec<Option<f32>> = vec![None; nl];
        let mut moving_near = vec![false; nl];
        let mut in_box_from = vec![false; nl];
        let mut box_n = vec![0u32; self.js.len()];
        let mut on_link: Vec<Vec<(f32, f32, f32)>> = vec![Vec::new(); self.links.len()];
        let mut on_lane: Vec<Vec<(f32, u32, f32)>> = vec![Vec::new(); nl];
        for v in out.vehicles {
            if let (
                tc::VehicleState::OnRoad,
                tc::Place::Road {
                    segment,
                    direction,
                    lane,
                    offset_m,
                },
            ) = (v.state, v.place)
            {
                if let Some(&li) = self.link_ix.get(&(segment, direction.index() as u8, lane)) {
                    on_link[li].push((offset_m, v.length_m, v.speed_m_s));
                }
            }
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
                    if let Some(&ix) = self.lane_ix.get(&(segment, direction.index() as u8, lane)) {
                        on_lane[ix].push((offset_m, v.trip.0, v.speed_m_s));
                        let a = &mut self.lanes[ix];
                        // The line: where heads stand (`line_margin_m` before it).
                        if offset_m > a.line && v.speed_m_s < 0.05 {
                            a.line = offset_m;
                        }
                        match head[ix] {
                            Some((o, _)) if o >= offset_m => {
                                if second[ix].is_none_or(|s| offset_m > s) {
                                    second[ix] = Some(offset_m);
                                }
                            }
                            h => {
                                if let Some((o, _)) = h {
                                    second[ix] = Some(o);
                                }
                                head[ix] = Some((offset_m, v.speed_m_s));
                                head_trip[ix] = v.trip.0;
                            }
                        }
                        if v.speed_m_s > 0.05 && a.line - offset_m < REACH_M {
                            moving_near[ix] = true;
                        }
                    }
                }
                (tc::VehicleState::InBox, tc::Place::Box { junction, turn, .. }) => {
                    if let Some(ji) = self.js.iter().position(|&j| j == junction) {
                        box_n[ji] += 1;
                        if let Some(&(ix, _)) = self.turn_of[ji].get(&turn) {
                            in_box_from[ix] = true;
                        }
                    }
                }
                _ => {}
            }
        }
        // The logs, indexed by tick.
        let k = (t / dt).round() as usize;
        if self.lights_log.len() <= k {
            self.lights_log.resize(k + 1, Vec::new());
            self.queued_log.resize(k + 1, Vec::new());
            self.still_log.resize(k + 1, Vec::new());
        }
        self.queued_log[k] = (0..nl)
            .map(|ix| head[ix].is_some_and(|(o, _)| self.lanes[ix].line - o < QUEUE_M))
            .collect();
        self.still_log[k] = (0..nl)
            .map(|ix| match head[ix] {
                Some((o, v)) if v < 0.05 && self.lanes[ix].line - o < 1.5 => head_trip[ix],
                _ => u32::MAX,
            })
            .collect();
        // Queues starting on green: the standing vehicles ranked 1, 2 and 5 on each lane whose
        // light turned green at this tick; then every tracked trip's speed.
        if on && k > 0 {
            for (ix, q) in on_lane.iter_mut().enumerate() {
                let (ji, Some(g)) = (self.lanes[ix].ji, self.lanes[ix].group) else {
                    continue;
                };
                let was = self.lights_log[k - 1].get(ji).copied().flatten();
                let now = lights[ji];
                let started = now.is_some_and(|l| l[g as usize] == tc::Light::Green)
                    && was.is_some_and(|l| l[g as usize] != tc::Light::Green);
                if !started {
                    continue;
                }
                q.sort_by(|a, b| b.0.total_cmp(&a.0));
                for rank in [1u8, 2, 5] {
                    let Some(&(_, trip, v)) = q.get(rank as usize - 1) else {
                        continue;
                    };
                    if v < 0.05 {
                        let a = c.script.trips[trip as usize].vehicle.acceleration_m_s2;
                        self.starters.insert(trip, (ji, rank, k, a));
                        self.speeds.insert(trip, Vec::new());
                    }
                }
            }
        }
        if !self.speeds.is_empty() {
            for v in out.vehicles {
                if let Some(&(_, _, k0, _)) = self.starters.get(&v.trip.0) {
                    if k <= k0 + TRACK_TICKS {
                        if let Some(sp) = self.speeds.get_mut(&v.trip.0) {
                            sp.push((k, v.speed_m_s));
                        }
                    }
                }
            }
        }
        self.lights_log[k] = lights.clone();
        if !on {
            return;
        }
        for ix in 0..nl {
            let ji = self.lanes[ix].ji;
            let green = match (lights[ji], self.lanes[ix].group) {
                (Some(l), Some(g)) => l[g as usize] == tc::Light::Green,
                _ => true,
            };
            let a = &self.lanes[ix];
            let signalled = lights[ji].is_some();
            let at_line = head[ix].is_some_and(|(o, v)| v < 0.05 && a.line - o < 1.5);
            let others_moving =
                (0..nl).any(|k| k != ix && self.lanes[k].ji == ji && moving_near[k]);
            let a = &mut self.lanes[ix];
            if signalled && green {
                a.green_s += dt;
                if !in_box_from[ix] {
                    a.green_empty_s += dt;
                }
            }
            if at_line {
                a.cur_wait += dt;
                a.wait_trip = head_trip[ix];
            } else if a.cur_wait > 0.0 {
                a.waits.push(a.cur_wait);
                if self.trip_kind.get(a.wait_trip as usize) == Some(&1) {
                    a.left_waits.push(a.cur_wait);
                }
                a.cur_wait = 0.0;
            }
            if at_line {
                a.head_wait_s += dt;
                if box_n[ji] == 0 && green && !others_moving {
                    a.head_idle_s += dt;
                    if second[ix].is_some_and(|s| a.line - s < QUEUE_M) {
                        a.head_idle_queued_s += dt;
                    }
                }
            }
        }
        // The links: where a standing tail stops, and when room comes back.
        for (li, vs) in on_link.iter_mut().enumerate() {
            vs.sort_by(|a, b| a.0.total_cmp(&b.0));
            let feeder_lights = lights[self.links[li].feeder];
            let ll = &mut self.links[li];
            let free = vs.first().map_or(f32::INFINITY, |&(o, len, _)| o - len);
            let short = free < ROOM_M;
            if ll.short && !short {
                ll.room_events.push((t, feeder_lights));
            }
            ll.short = short;
            if let Some(&(o, _, v)) = vs.first() {
                if v < 0.05 {
                    ll.standing += 1;
                    ll.free_hist[(free.max(0.0) as usize).min(63)] += 1;
                    if short {
                        ll.short_ticks += 1;
                    }
                    let n = vs.len() as u32;
                    ll.n_sum += n as u64;
                    ll.n_max = ll.n_max.max(n);
                    if let Some(&(o2, len2, v2)) = vs.get(1) {
                        if v2 < 0.05 {
                            let gap = o2 - len2 - o;
                            ll.gap_hist[((gap.max(0.0) * 4.0) as usize).min(39)] += 1;
                        }
                    }
                }
            }
        }
        // Greens: length and the queue at their end.
        for ji in 0..self.js.len() {
            let Some(l) = lights[ji] else { continue };
            for g in 0..2 {
                // Its start blocked: a vehicle from another group's approach in the box.
                let other_in_box = (0..nl).any(|k| {
                    let a = &self.lanes[k];
                    a.ji == ji && a.group.is_some_and(|x| x as usize != g) && in_box_from[k]
                });
                let gl = &mut self.groups[ji][g];
                if let Some(b) = gl.blocked_from {
                    if !other_in_box || l[g] != tc::Light::Green {
                        gl.start_blocked.push(t - b);
                        gl.blocked_from = None;
                    }
                }
                let is_green = l[g] == tc::Light::Green;
                if is_green && gl.span_start.is_none() {
                    gl.span_start = Some(t);
                    if let Some(r) = gl.red_start.take() {
                        gl.reds.push(t - r);
                    }
                }
                if l[g] == tc::Light::Red {
                    if let Some(s0) = gl.span_start.take() {
                        gl.walk_wait_max = gl.walk_wait_max.max(t - s0);
                        gl.red_start = Some(t);
                    }
                }
                match (gl.start, is_green) {
                    (None, true) => {
                        gl.start = Some(t);
                        if other_in_box {
                            gl.blocked_from = Some(t);
                        } else {
                            gl.start_blocked.push(0.0);
                        }
                    }
                    (Some(s), false) => {
                        let q = (0..nl)
                            .filter(|&k| {
                                let a = &self.lanes[k];
                                a.ji == ji
                                    && a.group == Some(g as u8)
                                    && head[k].is_some_and(|(o, _)| a.line - o < QUEUE_M)
                            })
                            .count() as u32;
                        gl.greens.push((t - s, q));
                        gl.start = None;
                    }
                    _ => {}
                }
            }
        }
    }
}

/// A switch: what it changes.
/// The signal controller a switch asks for.
#[derive(Clone, Copy, PartialEq)]
enum Ctrl {
    Actuated,
    Pressure,
    /// Fixed time: green, yellow, all-red.
    Fixed(f32, f32, f32),
    /// CONTRACT 25.2: the junction's recorded cycle, no all-red (j1's junctions have no
    /// record, so the record's defaults: 450 s green, 30 s yellow).
    Recorded,
}

fn apply_switch(
    sw: &str,
    core: &mut Core,
    timing: &mut traffic_core::rules::signal_core::SignalTiming,
) -> Ctrl {
    fn one(
        k: &str,
        core: &mut Core,
        timing: &mut traffic_core::rules::signal_core::SignalTiming,
        ctrl: &mut Ctrl,
    ) {
        match k {
            "base" => {}
            // F1: CONTRACT 24.1 (`StepParams::free_accel`).
            "free" => core.p.free_accel = true,
            "nofree" => core.p.free_accel = false,
            // F2: CONTRACT 24.5 off.
            "nojoinv" => core.p.lot_join_speed = false,
            // F2 step 3A: CONTRACT 24.6's first clause off (11.9 in the box only).
            "noshared" => core.p.shared_on_lane = false,
            // The cycle tests (second set).
            "pressure" => *ctrl = Ctrl::Pressure,
            "maxg90" => timing.max_green_s = 90.0,
            "maxg180" => timing.max_green_s = 180.0,
            "maxg300" => timing.max_green_s = 300.0,
            "maxg450" => timing.max_green_s = 450.0,
            "nored" => timing.all_red_s = 0.0,
            // The recorded durations: green 450 s, yellow 30 s, no all-red recorded.
            "fixed" => *ctrl = Ctrl::Fixed(450.0, 30.0, 0.0),
            "fixedr" => *ctrl = Ctrl::Fixed(450.0, 30.0, 10.0),
            "recorded" => *ctrl = Ctrl::Recorded,
            // CONTRACT 16.2 as 25.2 reads it: a released head's rear clear of the box before
            // a crossing vehicle can reach its line (`StepParams::release_rear_clear`).
            "rearclear" => core.p.release_rear_clear = true,
            "req" => {
                core.p.request_braking_share = 1.0;
                core.p.request_margin_m = 0.0;
            }
            // The same with a margin that still covers a head standing at the line.
            "req2" => {
                core.p.request_braking_share = 1.0;
                core.p.request_margin_m = 2.0;
            }
            "hold1" => core.p.max_commits = 1,
            // Lane 3's S3: the room beyond counts where the last vehicle is bound to be.
            "room171" => core.p.exit_room_ahead = true,
            "release" => core.p.left_release = true,
            "room0" => core.p.s_queue = 0.0,
            "gap0" => core.p.gap_accept_s = 0.0,
            // CONTRACT 16.5 (lane 3's S7): a standing head before an approaching equal.
            "standing" => core.p.standing_first = true,
            "gap20" => core.p.gap_accept_s = 20.0,
            "gap30" => core.p.gap_accept_s = 30.0,
            "gap10" => core.p.gap_accept_s = 10.0,
            "red" => {
                timing.all_red_s = 4.0;
                timing.yellow_s = 10.0;
            }
            "ming" => timing.min_green_s = 8.0,
            "gapout" => timing.gap_s = 30.0,
            // S10: a standing queue is presence (1: any; 2: served).
            "gq1" => core.p.gap_queue = 1,
            "gq2" => core.p.gap_queue = 2,
            // 25.2 (a): the green's end for a starved left head, T = 20 s.
            "lge20" => {
                core.p.left_green_end = true;
                core.p.left_green_end_s = 20.0;
            }
            // Lane 3's proposal: the yellow clearance, counting on the all-red.
            // (Put it after `nored`: it reads the all-red.)
            "yclear" => {
                core.p.yellow_entry = true;
                core.p.yellow_clear_s = timing.all_red_s;
            }
            // Lane 3's S4, CONTRACT 17.3 at a yield: `liftN`, N seconds. S5: `startN`, the
            // release's start share.
            k if k.starts_with("start") => {
                core.p.release_start_accel_share = k["start".len()..].parse().expect("startN")
            }
            k if k.starts_with("lift") => {
                core.p.yield_lift_s = k["lift".len()..].parse().expect("liftN")
            }
            // J4b's bisect rows: `loose0` the lights and
            // the following law only; `loose1` + the room test; `loose2` + conflicts and
            // gaps at signals; row 3 is `base`.
            "loose0" | "loose1" | "loose2" => {
                let n: u8 = k[5..].parse().unwrap();
                core.p.rule_room = n >= 1;
                core.p.rule_conflicts_signal = n >= 2;
                core.p.rule_conflicts_other = false;
            }
            // One family off at a time, the others as `main`.
            "noroom" => core.p.rule_room = false,
            "noconf" => {
                core.p.rule_conflicts_signal = false;
                core.p.rule_conflicts_other = false;
            }
            _ => panic!("unknown switch {k}"),
        }
    }
    let mut ctrl = Ctrl::Actuated;
    if sw == "lenient" {
        for k in ["room0", "gap0", "red", "ming", "gapout"] {
            one(k, core, timing, &mut ctrl);
        }
    } else {
        for k in sw.split('+') {
            one(k, core, timing, &mut ctrl);
        }
    }
    ctrl
}

/// One run's results.
#[derive(Clone, Debug, Default)]
struct Res {
    lanes: Vec<AppLane>,
    groups: Vec<[GroupLog; 2]>,
    /// Per measured junction: grant hold before entry, box crossing (entry to exit),
    /// rear clearing (exit to clear), seconds; grants given back.
    hold_before: Vec<Vec<f64>>,
    cross: Vec<Vec<f64>>,
    clear: Vec<Vec<f64>>,
    /// Heads from standing at the line to the rear clearing the box, seconds.
    head_clear: Vec<Vec<f64>>,
    /// Queue starters on green: (rank, mean acceleration over 10 s, to clearing the box),
    /// shares of the type's acceleration.
    starts: Vec<(u8, f64, f64)>,
    backs: Vec<u32>,
    /// The lot case: entries at the junction of trips from the lot, and of the others.
    lot_entries: u32,
    main_entries: u32,
    links: Vec<LinkLane>,
    /// Per link lane: from the room's return to the next entry into it, seconds; and the
    /// room returns with no entry before the run's end.
    room_latency: Vec<Vec<f64>>,
    room_unserved: Vec<u32>,
    overlaps: u64,
    red_crossings: u64,
    /// Released lefts' fronts over the line in the all-red (`StepParams::left_release`).
    released_all_red: u64,
    /// The core's entries of released lefts by light (`Core::release_tally`).
    release_tally: Vec<u64>,
    line_clamps: u64,
    /// Vehicle-ticks standing in a box whose exit cannot take its length (the step's count),
    /// and the same only when what is ahead of it stands too.
    box_blocked: u64,
    box_blocked_standing: u64,
    window_h: f64,
    /// The launch test's outcomes over the whole run (warm-up included).
    launch: traffic_core::LaunchTally,
    grants: traffic_core::GrantTally,
    /// CONTRACT 16.5's refusals (`standing`): requests, vehicle-seconds.
    standing: (u64, f64),
    hard_brakes: u64,
    /// The core's hard brakes by cause (`Core::hard_tally`).
    hard_tally: Vec<u64>,
    /// F1 (`--speed-audit`): the speed audit (CONTRACT 24.2), whole run.
    audit: traffic_core::audit::SpeedAudit,
    /// The lot and kerb cases: the launch bound from the gaps at the building's spot, and the
    /// road vehicles passing it, per hour of the window.
    spot_bound_h: f64,
    spot_passes_h: f64,
    /// Seconds between consecutive vehicles passing the measured point (window).
    spot_headways: Vec<f64>,
    /// The pocket case, west arm, over the whole run, seconds: green shown while the last
    /// car before the pocket stood within 15 m of its end; the pocket lane full.
    pocket_lost_s: f64,
    pocket_full_s: f64,
    /// S10: the first junction's greens (`Core::watch_log`).
    watch: Vec<[f32; 5]>,
}

fn run_one(case: &Case, sw: &str, seed: u64, o: &Opts) -> Res {
    let net = build(case, o.alen);
    let end_s = o.hours * 3600.0;
    let sc = Scenario {
        network: network::to_network(&net.city),
        edit: None,
        script: {
            let mut sc = script(
                &net,
                case,
                (o.rate, o.side_rate, o.lot_rate),
                end_s,
                seed,
                o,
            );
            for t in sc.trips.iter_mut() {
                t.vehicle.acceleration_m_s2 *= o.accel_scale;
                t.vehicle.braking_m_s2 *= o.brake_scale;
            }
            sc
        },
        end_s,
        refuse_p: 0.0,
        host_seed: seed ^ 0xA5A5,
    };
    let mut rules = Rules::lane3(SignalKind::Actuated);
    let mut timing = traffic_core::rules::signal_core::SignalTiming::default();
    let mut cfg = Config {
        tick_s: o.tick,
        threads: 1,
        max_vehicles: 65_536,
        seed,
        ..Config::default()
    };
    // The lot cases launch through the lot's exit curve (CONTRACT 14; lane 3's S2: in J1
    // lots were off and the lot case was the kerb's launch).
    cfg.net.lots = matches!(case.ctl(), Ctl::Lot | Ctl::LotQ) && !o.lots_off;
    let mut core = Core::new(cfg, Rules::lane3(SignalKind::Actuated));
    core.hard_tally_on = true;
    // S10: the first junction's greens and their lefts.
    core.watch_junction_id = net.js[0];
    core.watch_log.reserve(4096);
    if o.audit {
        core.enable_speed_audit();
    }
    let ctrl = apply_switch(sw, &mut core, &mut timing);
    if let Ctrl::Fixed(_, _, all_red_s) = ctrl {
        // The yellow clearance counts on the fixed cycle's all-red.
        if core.p.yellow_entry {
            core.p.yellow_clear_s = all_red_s;
        }
    }
    if ctrl == Ctrl::Recorded && core.p.yellow_entry {
        // The recorded cycle has no all-red to clear in.
        core.p.yellow_clear_s = 0.0;
    }
    rules.signals = match ctrl {
        Ctrl::Actuated => Box::new(Actuated {
            params: ActuatedParams { timing },
        }),
        Ctrl::Pressure => Box::new(Pressure {
            params: PressureParams {
                timing,
                ..PressureParams::default()
            },
        }),
        Ctrl::Recorded => Box::new(Recorded::default()),
        Ctrl::Fixed(green_s, yellow_s, all_red_s) => Box::new(FixedTime {
            params: FixedTimeParams {
                green_s,
                yellow_s,
                all_red_s,
            },
        }),
    };
    core.rules = rules;
    core.enable_grant_trace(1_000_000);
    if let Some(b) = net.lot {
        core.launch_tally_origin = b;
    }
    // Each trip's turn at its first junction: from its origin arm and its destination.
    let trip_kind: Vec<u8> = sc
        .script
        .trips
        .iter()
        .map(|tr| {
            let Some((_, ji, k)) = net
                .origins
                .iter()
                .find(|(places, _, _)| places.contains(&tr.origin.0))
            else {
                return u8::MAX;
            };
            (0..3usize)
                .find(|&t| dest_of(&net, *ji, *k, t) == Some(tr.candidates[0].0))
                .map_or(u8::MAX, |t| t as u8)
        })
        .collect();
    let mut obs = Obs::new(&net, &sc.network, o.warm_h * 3600.0, o.tick, trip_kind);
    let opts = RunOpts::new(Schedule::FastestAt { fps: 30.0 });
    let mut checker = Checker::default();
    let mut spot = net.spot.map(|(segment, at_m)| Spot {
        segment,
        at_m: at_m as f32,
        warm_s: o.warm_h * 3600.0,
        last: HashMap::new(),
        passes: Vec::new(),
    });
    let mut pt = net
        .pocket
        .map(|(up, pk)| PocketTrace::new(up, pk, tc::Direction::AToB, net.js[0]));
    match (pt.as_mut(), spot.as_mut()) {
        (Some(pt), _) => {
            let _ = run(&mut core, &sc, &opts, &mut [&mut obs, &mut checker, pt]);
        }
        (None, Some(sp)) => {
            let _ = run(&mut core, &sc, &opts, &mut [&mut obs, &mut checker, sp]);
        }
        (None, None) => {
            let _ = run(&mut core, &sc, &opts, &mut [&mut obs, &mut checker]);
        }
    }
    if let Some(min_s) = o.dump_heads_s {
        for (ix, a) in obs.lanes.iter().enumerate() {
            if a.cur_wait >= min_s {
                eprintln!(
                    "HEAD seed {seed} lane {ix} standing {:.0} s: {}",
                    a.cur_wait,
                    core.debug_trip(a.wait_trip)
                );
            }
        }
    }
    // The grant trace, per trip and junction, in the window.
    let warm_tick = (o.warm_h * 3600.0 / o.tick) as u32;
    let nj = net.js.len();
    let mut hold_before = vec![Vec::new(); nj];
    let mut cross = vec![Vec::new(); nj];
    let mut clear = vec![Vec::new(); nj];
    // A head that stood at its line: from its last standing tick to its rear clearing the box.
    let mut head_clear = vec![Vec::new(); nj];
    let mut head_start: HashMap<(u32, u32), usize> = HashMap::new();
    // Queue starters: (rank, mean acceleration over the first 10 s, and to the rear clearing
    // the box), each as a share of the type's own.
    let mut starts: Vec<(u8, f64, f64)> = Vec::new();
    let mut backs = vec![0u32; nj];
    let mut last: HashMap<(u32, u32), [Option<u32>; 3]> = HashMap::new();
    let (mut lot_entries, mut main_entries) = (0u32, 0u32);
    let from_lot = |trip: u32| {
        net.lot
            .is_some_and(|b| sc.script.trips[trip as usize].origin.0 == b)
    };
    for r in core.grant_trace() {
        let Some(ji) = net.js.iter().position(|&j| j == r.junction) else {
            continue;
        };
        let e = last.entry((r.trip, r.junction)).or_insert([None; 3]);
        let s = |a: u32, b: u32| (b as f64 - a as f64) * o.tick;
        match r.kind {
            grant_kind::GRANT => e[0] = Some(r.tick),
            grant_kind::BACK => {
                e[0] = None;
                if r.tick >= warm_tick {
                    backs[ji] += 1;
                }
            }
            grant_kind::ENTER => {
                if r.tick >= warm_tick {
                    if from_lot(r.trip) {
                        lot_entries += 1;
                    } else {
                        main_entries += 1;
                    }
                    if let Some(&(ix, kind)) = obs.turn_of[ji].get(&r.turn) {
                        // The step's tick r.tick ends at (r.tick + 1) * tick.
                        let k = (r.tick as usize + 1).min(obs.lights_log.len().saturating_sub(1));
                        let light = obs.lights_log[k]
                            .get(ji)
                            .copied()
                            .flatten()
                            .zip(obs.lanes[ix].group);
                        let queued_before = obs.queued_log[k.saturating_sub(1)]
                            .get(ix)
                            .copied()
                            .unwrap_or(false);
                        let te = (r.tick as f64 + 1.0) * o.tick;
                        if std::env::var("J1_RED").is_ok()
                            && light.is_some_and(|(l, g)| l[g as usize] == tc::Light::Red)
                        {
                            let g0 = e[0].unwrap_or(0) as usize + 1;
                            let seq: Vec<String> = (g0.min(k)..=k)
                                .map(|x| format!("{:?}", obs.lights_log[x].get(ji)))
                                .collect();
                            eprintln!(
                                "RED seed {seed} trip {} kind {kind} granted tick {:?} entered tick {}: {}",
                                r.trip,
                                e[0],
                                r.tick,
                                seq.join(" ")
                            );
                        }
                        let k0 = k.saturating_sub(1);
                        if let Some(x) = (k0.saturating_sub(30)..=k0)
                            .rev()
                            .find(|&x| obs.still_log[x].get(ix) == Some(&r.trip))
                        {
                            head_start.insert((r.trip, r.junction), x);
                        }
                        let a = &mut obs.lanes[ix];
                        a.entries += 1;
                        a.by_kind[kind] += 1;
                        match light.map(|(l, g)| l[g as usize]) {
                            Some(tc::Light::Yellow) => a.entries_yellow += 1,
                            Some(tc::Light::Red) => a.entries_red += 1,
                            _ => {}
                        }
                        if a.next_queued && a.last_entry.is_finite() {
                            a.headways.push(te - a.last_entry);
                        }
                        a.last_entry = te;
                        // Saturated headway: the next one was queued behind this one.
                        let _ = queued_before;
                        a.next_queued = obs.queued_log[k].get(ix).copied().unwrap_or(false);
                    }
                }
                if let Some(g) = e[0] {
                    if r.tick >= warm_tick {
                        hold_before[ji].push(s(g, r.tick));
                    }
                }
                e[1] = Some(r.tick);
            }
            grant_kind::EXIT => {
                if let Some(en) = e[1] {
                    if r.tick >= warm_tick {
                        cross[ji].push(s(en, r.tick));
                    }
                }
                e[2] = Some(r.tick);
            }
            grant_kind::CLEAR => {
                if let Some(ex) = e[2] {
                    if r.tick >= warm_tick {
                        clear[ji].push(s(ex, r.tick));
                    }
                }
                if let Some(&(sj, rank, k0, a)) = obs.starters.get(&r.trip) {
                    if sj == ji {
                        let sp = &obs.speeds[&r.trip];
                        let at = |kk: usize| sp.iter().find(|x| x.0 == kk).map(|x| x.1 as f64);
                        let k10 = k0 + (10.0 / o.tick).round() as usize;
                        let kc = r.tick as usize + 1;
                        let a = (a as f64).max(1e-6);
                        starts.push((
                            rank,
                            at(k10).map_or(f64::NAN, |v| v / 10.0 / a),
                            at(kc).map_or(f64::NAN, |v| v / ((kc - k0) as f64 * o.tick) / a),
                        ));
                    }
                }
                if let Some(x) = head_start.remove(&(r.trip, r.junction)) {
                    if r.tick >= warm_tick {
                        head_clear[ji].push((r.tick as f64 + 1.0 - x as f64) * o.tick);
                    }
                }
                last.remove(&(r.trip, r.junction));
            }
            _ => {}
        }
    }
    // From the room's return at a link's start to the next entry into it.
    let mut into: Vec<Vec<f64>> = vec![Vec::new(); obs.links.len()];
    for r in core.grant_trace() {
        if r.kind != grant_kind::ENTER {
            continue;
        }
        let t = &sc.network.junctions[r.junction as usize].turns[r.turn as usize];
        if let Some(&li) =
            obs.link_ix
                .get(&(t.to_segment.0, t.to_direction.index() as u8, t.to_lane))
        {
            into[li].push((r.tick as f64 + 1.0) * o.tick);
        }
    }
    let mut room_latency = vec![Vec::new(); obs.links.len()];
    let mut room_unserved = vec![0u32; obs.links.len()];
    for (li, ll) in obs.links.iter().enumerate() {
        for &(t, _) in &ll.room_events {
            match into[li].iter().find(|&&e| e >= t) {
                Some(&e) => room_latency[li].push(e - t),
                None => room_unserved[li] += 1,
            }
        }
    }
    for l in obs.lanes.iter_mut() {
        if l.cur_wait > 0.0 {
            let w = l.cur_wait;
            l.waits.push(w);
            if obs.trip_kind.get(l.wait_trip as usize) == Some(&1) {
                l.left_waits.push(w);
            }
            l.cur_wait = 0.0;
        }
    }
    let st = core_stats(&core);
    if std::env::var("J1_DEBUG").is_ok() {
        for (ix, l) in obs.lanes.iter().enumerate() {
            eprintln!("lane {ix}: ji {} arm {} lane {} group {:?} line {:.1} entries {} wait {:.0} idle {:.0}", l.ji, ARM_NAMES[l.arm], l.lane, l.group, l.line, l.entries, l.head_wait_s, l.head_idle_s);
        }
        let mut c = [0usize; 5];
        for r in core.grant_trace() {
            c[r.kind as usize] += 1;
        }
        eprintln!("trace kinds {c:?}; trips {}", sc.script.trips.len());
        use tc::TrafficStep;
        let out = core.output();
        let mut st = std::collections::BTreeMap::new();
        for v in out.vehicles {
            *st.entry(format!("{:?}", v.state)).or_insert(0) += 1;
        }
        eprintln!("states {st:?}");
        // Heads standing over 3,000 s at a line: the core's view of them.
        for (i, v) in out.vehicles.iter().enumerate() {
            if let tc::Place::Road { offset_m, .. } = v.place {
                if v.state == tc::VehicleState::OnRoad
                    && core.veh[i].stand_s > 3000.0
                    && offset_m > 1480.0
                {
                    eprintln!("STUCK {}", core.debug_trip(v.trip.0));
                }
            }
        }
        for v in out
            .vehicles
            .iter()
            .filter(|v| v.state == tc::VehicleState::OnRoad)
            .take(400)
        {
            if let tc::Place::Road {
                segment,
                direction,
                lane,
                offset_m,
            } = v.place
            {
                if v.speed_m_s < 0.05 {
                    eprint!("[{segment} {:?} {lane} {offset_m:.0}] ", direction);
                }
            }
        }
        eprintln!();
    }
    Res {
        lanes: obs.lanes,
        groups: obs.groups,
        hold_before,
        cross,
        clear,
        head_clear,
        starts,
        backs,
        lot_entries,
        main_entries,
        links: obs.links,
        room_latency,
        room_unserved,
        overlaps: checker.overlaps(),
        released_all_red: st.0,
        red_crossings: st.1,
        line_clamps: st.2,
        box_blocked: st.3,
        box_blocked_standing: st.4,
        window_h: o.hours - o.warm_h,
        launch: core.launch_tally,
        grants: core.grant_tally,
        standing: (core.standing_refusals, core.standing_refused_s),
        hard_brakes: {
            use tc::TrafficStep;
            core.output().stats.hard_brakes
        },
        release_tally: core.release_tally.to_vec(),
        watch: core.watch_log.clone(),
        audit: core.audit.clone(),
        hard_tally: {
            if std::env::var("J1_HARD").is_ok() {
                for x in &core.hard_samples {
                    eprintln!("HARD {x:?}");
                }
            }
            core.hard_tally.to_vec()
        },
        spot_bound_h: spot
            .as_ref()
            .map_or(0.0, |sp| sp.bound(o.tick) / (o.hours - o.warm_h)),
        spot_passes_h: spot
            .as_ref()
            .map_or(0.0, |sp| sp.passes.len() as f64 / (o.hours - o.warm_h)),
        spot_headways: spot.as_ref().map_or(Vec::new(), |sp| {
            sp.passes.windows(2).map(|w| w[1].0 - w[0].0).collect()
        }),
        pocket_lost_s: pt.as_ref().map_or(0.0, |p| p.blocked_green_s),
        pocket_full_s: pt.as_ref().map_or(0.0, |p| p.pocket_full_s),
    }
}

/// The road vehicles passing a building's spot (lane 0 of its segment, AtoB), after the
/// warm-up: when, at what speed, their length (lane 3's S2, the launch bound).
struct Spot {
    segment: u32,
    at_m: f32,
    warm_s: f64,
    last: HashMap<u32, f32>,
    /// (time s, speed m/s, trip)
    passes: Vec<(f64, f32, u32)>,
}

impl Spot {
    /// Launches the gaps at the spot allow: a gap from a leader's passing to its follower's,
    /// at the follower's speed v, is long enough when the distance it leaves covers the new
    /// car (6.3 m), the spacing ahead (1 m) and the follower's own need behind a standing car
    /// (1 m + v²/2b + v·tick, b = 0.125); each further 17 s (the last launch clears the spot
    /// from standing, sqrt(2 · 7.3 / 0.069) + a tick) takes one more.
    fn bound(&self, tick: f64) -> f64 {
        let (l, smin, b, t_clear) = (6.3, 1.0, 0.125, 17.0);
        let mut n = 0.0;
        for w in self.passes.windows(2) {
            let (t0, _, _) = w[0];
            let (t1, v, _) = w[1];
            let v = f64::from(v).max(0.1);
            let need_d = l + 2.0 * smin + v * v / (2.0 * b) + v * tick;
            let dt = t1 - t0;
            let d = dt * v - l;
            if d >= need_d {
                n += 1.0 + ((dt - (need_d + l) / v) / t_clear).floor().max(0.0);
            }
        }
        n
    }
}

impl Observer for Spot {
    fn frame(&mut self, _f: &Frame, _out: &tc::StepOutput) {}
    fn wants_ticks(&self) -> bool {
        true
    }
    fn tick(&mut self, _t: &TickCtx, out: &tc::StepOutput) {
        let now = out.now.as_secs_f64();
        for v in out.vehicles.iter() {
            if let tc::Place::Road {
                segment,
                direction: tc::Direction::AToB,
                lane: 0,
                offset_m,
            } = v.place
            {
                if segment != self.segment {
                    continue;
                }
                let prev = self.last.insert(v.trip.0, offset_m);
                if let Some(p) = prev {
                    if p < self.at_m && offset_m >= self.at_m && now >= self.warm_s {
                        self.passes.push((now, v.speed_m_s, v.trip.0));
                    }
                }
            }
        }
    }
}

fn core_stats(core: &Core) -> (u64, u64, u64, u64, u64) {
    use tc::TrafficStep;
    let s = core.output().stats;
    (
        s.released_all_red_entries,
        s.red_crossings,
        s.line_clamps,
        s.box_blocked_ticks,
        s.box_blocked_standing_ticks,
    )
}

struct Opts {
    /// `--lots-off`: the lot cases launch at the connector, as in J1.
    lots_off: bool,
    seeds: u64,
    hours: f64,
    warm_h: f64,
    rate: f64,
    tick: f64,
    alen: f64,
    lot_rate: f64,
    /// Trips per second per approach lane on the arms of the junctions after the first.
    side_rate: f64,
    /// `--speed-audit`: F1 (CONTRACT 24.2).
    audit: bool,
    /// `--dump-heads S`: at a run's end, the core's view of each head standing at its line
    /// for S s or more.
    dump_heads_s: Option<f64>,
    /// `--accel-scale` / `--brake-scale` (bench only): every
    /// vehicle's acceleration / braking multiplied.
    accel_scale: f32,
    brake_scale: f32,
    /// S10: `--lefts` the share of lefts (rights stay 20 %); `--arm-rate K:R,...`; `--burst
    /// K:N:T`.
    lefts: f64,
    arm_rates: Vec<(usize, f64)>,
    burst: Option<(usize, usize, f64)>,
}

fn mean_sd(x: &[f64]) -> (f64, f64) {
    if x.is_empty() {
        return (f64::NAN, f64::NAN);
    }
    let m = x.iter().sum::<f64>() / x.len() as f64;
    let v = x.iter().map(|y| (y - m) * (y - m)).sum::<f64>() / (x.len().max(2) - 1) as f64;
    (m, v.sqrt())
}

fn pct(x: &mut [f64], q: f64) -> f64 {
    if x.is_empty() {
        return f64::NAN;
    }
    x.sort_by(|a, b| a.total_cmp(b));
    let k = ((x.len() - 1) as f64 * q).round() as usize;
    x[k]
}

fn ms(x: &[f64]) -> String {
    let (m, s) = mean_sd(x);
    if m.is_nan() {
        "–".into()
    } else if m.abs() >= 100.0 {
        format!("{m:.0} ± {s:.0}")
    } else {
        format!("{m:.1} ± {s:.1}")
    }
}

/// The report of one case and switch over its seeds; and a one-line summary.
fn report(case: &Case, sw: &str, rs: &[Res], tick: f64) -> (String, String) {
    let mut s = String::new();
    let signalled = case.ctls.contains(&Ctl::Signal);
    let nlanes = rs[0].lanes.len();
    let _ = writeln!(
        s,
        "\n### {} / {sw} ({} seeds, tick {tick} s)\n",
        case.name,
        rs.len()
    );
    let _ = writeln!(
        s,
        "| junction | arm | lane | per hour | lowest seed, per hour | per hour of green | straight/left/right % | sat. headway p50 (s) | head wait / veh (s) | idle head wait / veh (s) | idle, queued / veh (s) | green with none in the box | entries on yellow / red |"
    );
    let _ = writeln!(s, "|---|---|---|---|---|---|---|---|---|---|---|---|---|");
    let mut tot_h = vec![Vec::new(); rs[0].groups.len()];
    for ix in 0..nlanes {
        let a0 = &rs[0].lanes[ix];
        if rs
            .iter()
            .all(|r| r.lanes[ix].entries == 0 && r.lanes[ix].head_wait_s == 0.0)
        {
            continue;
        }
        let per_h: Vec<f64> = rs
            .iter()
            .map(|r| r.lanes[ix].entries as f64 / r.window_h)
            .collect();
        let per_g: Vec<f64> = rs
            .iter()
            .filter(|r| r.lanes[ix].green_s > 0.0)
            .map(|r| r.lanes[ix].entries as f64 * 3600.0 / r.lanes[ix].green_s)
            .collect();
        let per_green: Vec<f64> = rs
            .iter()
            .filter_map(|r| {
                let a = &r.lanes[ix];
                let g = a.group? as usize;
                let n = r.groups[a.ji][g].greens.len();
                (n > 0).then(|| a.entries as f64 / n as f64)
            })
            .collect();
        let tot: f64 = rs.iter().map(|r| r.lanes[ix].entries as f64).sum();
        let kinds: Vec<f64> = (0..3)
            .map(|k| {
                100.0
                    * rs.iter()
                        .map(|r| r.lanes[ix].by_kind[k] as f64)
                        .sum::<f64>()
                    / tot.max(1.0)
            })
            .collect();
        let hw: Vec<f64> = rs
            .iter()
            .map(|r| pct(&mut r.lanes[ix].headways.clone(), 0.5))
            .filter(|x| x.is_finite())
            .collect();
        let per_veh = |f: &dyn Fn(&AppLane) -> f64| -> Vec<f64> {
            rs.iter()
                .filter(|r| r.lanes[ix].entries > 0)
                .map(|r| f(&r.lanes[ix]) / r.lanes[ix].entries as f64)
                .collect()
        };
        let wait = per_veh(&|a| a.head_wait_s);
        let idle = per_veh(&|a| a.head_idle_s);
        let idleq = per_veh(&|a| a.head_idle_queued_s);
        let empty: Vec<f64> = rs
            .iter()
            .filter(|r| r.lanes[ix].green_s > 0.0)
            .map(|r| 100.0 * r.lanes[ix].green_empty_s / r.lanes[ix].green_s)
            .collect();
        let yel: f64 = rs.iter().map(|r| r.lanes[ix].entries_yellow as f64).sum();
        let red: f64 = rs.iter().map(|r| r.lanes[ix].entries_red as f64).sum();
        tot_h[a0.ji].push(per_h.clone());
        let _ = writeln!(
            s,
            "| {} | {} | {} | {} | {:.1} | {} | {:.0}/{:.0}/{:.0} | {} | {} | {} | {} | {} | {:.1}% / {:.0} |",
            a0.ji,
            ARM_NAMES[a0.arm],
            a0.lane,
            ms(&per_h),
            per_h.iter().copied().fold(f64::INFINITY, f64::min),
            if signalled && !per_g.is_empty() {
                format!("{} ({} per green)", ms(&per_g), ms(&per_green))
            } else {
                "–".into()
            },
            kinds[0],
            kinds[1],
            kinds[2],
            ms(&hw),
            ms(&wait),
            ms(&idle),
            ms(&idleq),
            if signalled {
                format!("{} %", ms(&empty))
            } else {
                "–".into()
            },
            100.0 * yel / tot.max(1.0),
            red
        );
    }
    // Each head's wait at the line, seeds pooled.
    let mut wl = String::new();
    let mut ws = String::from(
        "\nHeads' waits standing at the line, each head (seeds pooled; one still waiting at the end counted with its wait so far), p50 / p90 / max s (heads):",
    );
    for (ix, a0) in rs[0].lanes.iter().enumerate() {
        let mut w: Vec<f64> = rs.iter().flat_map(|r| r.lanes[ix].waits.clone()).collect();
        if w.is_empty() {
            continue;
        }
        let mx = w.iter().copied().fold(0.0, f64::max);
        let (p50, p90) = (pct(&mut w, 0.5), pct(&mut w, 0.9));
        let name = format!("{}{}", ARM_NAMES[a0.arm], a0.lane);
        let _ = write!(ws, " {name} {p50:.0} / {p90:.0} / {mx:.0} ({});", w.len());
        let _ = write!(wl, " {name} {p50:.0}/{p90:.0}/{mx:.0}");
    }
    let _ = writeln!(s, "{ws}");
    // Left turns: heads' waits (pooled), per hour and per cycle; the greens' starts blocked.
    {
        let mut rt = [0u64; 12];
        for r in rs {
            for (a, b) in rt.iter_mut().zip(r.release_tally.iter()) {
                *a += b;
            }
        }
        let _ = writeln!(
            s,
            "\nEntries, all seeds, whole run: released lefts at the line: yellow {} all-red {} red after it {} green {}; released lefts behind the line: yellow {} all-red {} red after it {} green {}; other vehicles on red: all-red {} after it {}.",
            rt[0], rt[1], rt[2], rt[3], rt[4], rt[5], rt[6], rt[7], rt[9], rt[10]
        );
        let mut lw: Vec<f64> = rs
            .iter()
            .flat_map(|r| r.lanes.iter().flat_map(|a| a.left_waits.clone()))
            .collect();
        let lh: Vec<f64> = rs
            .iter()
            .map(|r| r.lanes.iter().map(|a| a.by_kind[1] as f64).sum::<f64>() / r.window_h)
            .collect();
        let cyc: Vec<f64> = rs
            .iter()
            .filter_map(|r| {
                let n = r.groups.first()?[0].greens.len();
                (n > 0).then(|| r.window_h * 3600.0 / n as f64)
            })
            .collect();
        let cycle = mean_sd(&cyc).0;
        let blocked: Vec<f64> = rs
            .iter()
            .flat_map(|r| {
                r.groups
                    .iter()
                    .flat_map(|g| g.iter().flat_map(|x| x.start_blocked.clone()))
            })
            .collect();
        let rel: u64 = rs.iter().map(|r| r.released_all_red).sum();
        let lw_s = if lw.is_empty() {
            "none".to_string()
        } else {
            let mx = lw.iter().copied().fold(0.0, f64::max);
            format!(
                "{:.0}/{:.0}/{:.0} ({})",
                pct(&mut lw, 0.5),
                pct(&mut lw, 0.9),
                mx,
                lw.len()
            )
        };
        let per_cycle = if cycle.is_finite() && cycle > 0.0 {
            format!("{:.2}", mean_sd(&lh).0 * cycle / 3600.0)
        } else {
            "–".into()
        };
        let bl = if blocked.is_empty() {
            "–".to_string()
        } else {
            let mut b = blocked.clone();
            format!(
                "mean {:.1} s, p90 {:.0} s, max {:.0} s ({} greens)",
                mean_sd(&b).0,
                pct(&mut b, 0.9),
                b.iter().copied().fold(0.0, f64::max),
                b.len()
            )
        };
        let _ = writeln!(
            s,
            "\nLeft turns: {} per hour, {} per cycle; left heads' waits at the line p50/p90/max s (heads) {}; a green's start with another group's vehicle still in the box: {}; released lefts' entries in the all-red {}.",
            ms(&lh),
            per_cycle,
            lw_s,
            bl,
            rel
        );
        let _ = write!(
            wl,
            " | lefts {} /h, {} /cycle, left heads {} | green start blocked {} | released all-red {}",
            ms(&lh),
            per_cycle,
            lw_s,
            bl,
            rel
        );
    }
    // Arms (all lanes of one approach) that passed nothing over the window, per seed.
    let mut arms: Vec<(usize, usize)> = rs[0].lanes.iter().map(|a| (a.ji, a.arm)).collect();
    arms.sort_unstable();
    arms.dedup();
    let mut frozen = Vec::new();
    let mut arm_seeds = 0usize;
    for &(ji, arm) in &arms {
        let seeds: Vec<usize> = rs
            .iter()
            .enumerate()
            .filter(|(_, r)| {
                // Passed nothing although a head stood at its line (an arm with no demand
                // is not frozen).
                let mine = || r.lanes.iter().filter(|a| a.ji == ji && a.arm == arm);
                mine().map(|a| a.entries).sum::<u32>() == 0 && mine().any(|a| !a.waits.is_empty())
            })
            .map(|(k, _)| k + 1)
            .collect();
        arm_seeds += seeds.len();
        if !seeds.is_empty() {
            frozen.push(format!(
                "junction {ji} arm {} seeds {seeds:?}",
                ARM_NAMES[arm]
            ));
        }
    }
    // Each arm's vehicles per hour: mean over the seeds, and its lowest seed.
    let mut arm_line = String::from("Arms, vehicles per hour of the window, mean (lowest seed):");
    let mut arm_sum = String::new();
    for &(ji, arm) in &arms {
        let per: Vec<f64> = rs
            .iter()
            .map(|r| {
                r.lanes
                    .iter()
                    .filter(|a| a.ji == ji && a.arm == arm)
                    .map(|a| a.entries as f64)
                    .sum::<f64>()
                    / r.window_h
            })
            .collect();
        let lo = per.iter().copied().fold(f64::INFINITY, f64::min);
        let name = if arms.iter().any(|&(j, _)| j != 0) {
            format!("j{ji}{}", ARM_NAMES[arm])
        } else {
            ARM_NAMES[arm].to_string()
        };
        let _ = write!(arm_line, " {name} {:.1} ({lo:.1});", mean_sd(&per).0);
        let _ = write!(arm_sum, " {name} {:.0}({lo:.0})", mean_sd(&per).0);
    }
    let _ = writeln!(s, "{arm_line}");
    let nfrozen: usize = frozen.len();
    let _ = writeln!(
        s,
        "Arms that passed nothing over the window although a head stood at their line: {} of {} arms, {} arm-seeds of {}{}{}.",
        nfrozen,
        arms.len(),
        arm_seeds,
        arms.len() * rs.len(),
        if frozen.is_empty() { "" } else { ": " },
        frozen.join("; ")
    );
    // Junction totals.
    let mut line = format!(
        "SUM| {} | {sw} | frozen arms {nfrozen} ({arm_seeds} arm-seeds) | arms/h (lowest){arm_sum} |",
        case.name
    );
    if !wl.is_empty() {
        let _ = write!(line, " waits{wl} |");
    }
    for (ji, lanes) in tot_h.iter().enumerate() {
        let per_seed: Vec<f64> = (0..rs.len())
            .map(|k| lanes.iter().map(|l| l[k]).sum())
            .collect();
        let _ = writeln!(
            s,
            "\nJunction {ji}: {} vehicles per hour in all.",
            ms(&per_seed)
        );
        let _ = write!(line, " j{ji} {} /h |", ms(&per_seed));
        // Grant holds.
        let hb: Vec<f64> = rs.iter().map(|r| mean_sd(&r.hold_before[ji]).0).collect();
        let hb50: Vec<f64> = rs
            .iter()
            .map(|r| pct(&mut r.hold_before[ji].clone(), 0.5))
            .collect();
        let hb90: Vec<f64> = rs
            .iter()
            .map(|r| pct(&mut r.hold_before[ji].clone(), 0.9))
            .collect();
        let cr: Vec<f64> = rs.iter().map(|r| mean_sd(&r.cross[ji]).0).collect();
        let cl: Vec<f64> = rs.iter().map(|r| mean_sd(&r.clear[ji]).0).collect();
        let bk: Vec<f64> = rs.iter().map(|r| r.backs[ji] as f64 / r.window_h).collect();
        let hc50: Vec<f64> = rs
            .iter()
            .map(|r| pct(&mut r.head_clear[ji].clone(), 0.5))
            .collect();
        let hc90: Vec<f64> = rs
            .iter()
            .map(|r| pct(&mut r.head_clear[ji].clone(), 0.9))
            .collect();
        let _ = writeln!(
            s,
            "Heads from standing at the line to the rear clearing the box: p50 {} s, p90 {} s ({} per run).",
            ms(&hc50),
            ms(&hc90),
            ms(&rs.iter().map(|r| r.head_clear[ji].len() as f64).collect::<Vec<_>>())
        );
        // Queue starters on green: mean acceleration as a share of the type's own, per rank.
        let share = |r: &Res, rank: u8, which: usize| -> f64 {
            let x: Vec<f64> = r
                .starts
                .iter()
                .filter(|s| s.0 == rank)
                .map(|s| 100.0 * if which == 0 { s.1 } else { s.2 })
                .filter(|x| x.is_finite())
                .collect();
            if x.is_empty() {
                f64::NAN
            } else {
                x.iter().sum::<f64>() / x.len() as f64
            }
        };
        let mut parts = Vec::new();
        for rank in [1u8, 2, 5] {
            let per = |which: usize| -> Vec<f64> {
                rs.iter()
                    .map(|r| share(r, rank, which))
                    .filter(|x| x.is_finite())
                    .collect()
            };
            let n: Vec<f64> = rs
                .iter()
                .map(|r| r.starts.iter().filter(|s| s.0 == rank).count() as f64)
                .collect();
            parts.push(format!(
                "rank {rank}: first 10 s {}, to the rear clearing the box {} ({} per run)",
                ms(&per(0)),
                ms(&per(1)),
                ms(&n)
            ));
        }
        let _ = writeln!(
            s,
            "Queues starting on green, mean acceleration in % of the type's own: {}.",
            parts.join("; ")
        );
        let _ = writeln!(
            s,
            "Grant held before entry: mean {} s (p50 {}, p90 {}); front in the box {} s; rear still in the box after the front left {} s; grants given back {} per hour.",
            ms(&hb),
            ms(&hb50),
            ms(&hb90),
            ms(&cr),
            ms(&cl),
            ms(&bk)
        );
        let _ = write!(line, " hold {} s |", ms(&hb));
        if signalled {
            for g in 0..2 {
                let lens: Vec<f64> = rs
                    .iter()
                    .map(|r| {
                        mean_sd(
                            &r.groups[ji][g]
                                .greens
                                .iter()
                                .map(|x| x.0)
                                .collect::<Vec<_>>(),
                        )
                        .0
                    })
                    .collect();
                let short_q: Vec<f64> = rs
                    .iter()
                    .map(|r| {
                        let gs = &r.groups[ji][g].greens;
                        100.0 * gs.iter().filter(|x| x.0 < 88.0 && x.1 > 0).count() as f64
                            / gs.len().max(1) as f64
                    })
                    .collect();
                if rs.iter().all(|r| r.groups[ji][g].greens.is_empty()) {
                    continue;
                }
                let reds: Vec<f64> = rs
                    .iter()
                    .map(|r| mean_sd(&r.groups[ji][g].reds).0)
                    .collect();
                let red_max = rs
                    .iter()
                    .flat_map(|r| r.groups[ji][g].reds.iter().copied())
                    .fold(0.0, f64::max);
                let walk = rs
                    .iter()
                    .map(|r| r.groups[ji][g].walk_wait_max)
                    .fold(0.0, f64::max);
                let cycle: Vec<f64> = rs
                    .iter()
                    .map(|r| r.window_h * 3600.0 / r.groups[ji][g].greens.len().max(1) as f64)
                    .collect();
                let _ = writeln!(
                    s,
                    "Junction {ji} group {g}: green {} s long; {} % of greens ended before 88 s with a queue standing; red {} s (longest {:.0} s); cycle {} s; the pedestrians' longest wait (green start to red) {:.0} s.",
                    ms(&lens),
                    ms(&short_q),
                    ms(&reds),
                    red_max,
                    ms(&cycle),
                    walk
                );
                let _ = write!(line, " g{g} cycle {} s, walk {walk:.0} s |", ms(&cycle));
            }
        }
    }
    if !rs[0].links.is_empty() {
        let _ = writeln!(
            s,
            "
| link lane | tail standing, share of time | room free at its start when it stands: p10 / p50 / p90 (m) | below {ROOM_M} m | short by under 2 m | vehicles standing on it (mean, max) | tail to its leader, both standing: p50 / p90 (m) | room returns per hour | to the next entry: p50 / p90 (s) | returns never served | returns while the feeder's group 0 is not green |"
        );
        let _ = writeln!(s, "|---|---|---|---|---|---|---|---|---|---|---|");
        for li in 0..rs[0].links.len() {
            let l0 = &rs[0].links[li];
            let mut free = vec![0u64; 64];
            let mut gap = vec![0u64; 40];
            let (mut standing, mut short, mut n_sum, mut n_max) = (0u64, 0u64, 0u64, 0u32);
            let mut lat = Vec::new();
            let (mut events, mut unserved, mut not_green) = (0usize, 0u32, 0usize);
            for r in rs {
                let ll = &r.links[li];
                for (k, &c) in ll.free_hist.iter().enumerate() {
                    free[k] += c as u64;
                }
                for (k, &c) in ll.gap_hist.iter().enumerate() {
                    gap[k] += c as u64;
                }
                standing += ll.standing;
                short += ll.short_ticks;
                n_sum += ll.n_sum;
                n_max = n_max.max(ll.n_max);
                lat.extend_from_slice(&r.room_latency[li]);
                events += ll.room_events.len();
                unserved += r.room_unserved[li];
                not_green += ll
                    .room_events
                    .iter()
                    .filter(|e| e.1.is_some_and(|l| l[0] != tc::Light::Green))
                    .count();
            }
            let hq = |h: &[u64], q: f64, w: f64| {
                let tot: u64 = h.iter().sum();
                let mut acc = 0;
                for (k, &c) in h.iter().enumerate() {
                    acc += c;
                    if tot > 0 && acc as f64 >= q * tot as f64 {
                        return k as f64 * w;
                    }
                }
                f64::NAN
            };
            let near: u64 = free[6..8].iter().sum();
            let ticks_total: f64 = rs.iter().map(|r| r.window_h * 3600.0 / tick).sum();
            let hours: f64 = rs.iter().map(|r| r.window_h).sum();
            let _ = writeln!(
                s,
                "| {} {} lane {} (fed by junction {}) | {:.0} % | {:.0} / {:.0} / {:.0} | {:.0} % | {:.0} % | {:.1}, {} | {:.2} / {:.2} | {:.1} | {:.0} / {:.0} | {} | {:.0} % |",
                l0.link,
                if l0.dir == 0 { "west" } else { "east" },
                l0.lane,
                l0.feeder,
                100.0 * standing as f64 / ticks_total,
                hq(&free, 0.1, 1.0),
                hq(&free, 0.5, 1.0),
                hq(&free, 0.9, 1.0),
                100.0 * short as f64 / standing.max(1) as f64,
                100.0 * near as f64 / standing.max(1) as f64,
                n_sum as f64 / standing.max(1) as f64,
                n_max,
                hq(&gap, 0.5, 0.25),
                hq(&gap, 0.9, 0.25),
                events as f64 / hours,
                pct(&mut lat.clone(), 0.5),
                pct(&mut lat, 0.9),
                unserved,
                100.0 * not_green as f64 / events.max(1) as f64
            );
        }
    }
    if matches!(case.ctl(), Ctl::Lot | Ctl::LotQ | Ctl::Kerb | Ctl::KerbQ) {
        let lot: Vec<f64> = rs
            .iter()
            .map(|r| r.lot_entries as f64 / r.window_h)
            .collect();
        let main: Vec<f64> = rs
            .iter()
            .map(|r| r.main_entries as f64 / r.window_h)
            .collect();
        let _ = writeln!(
            s,
            "Through the junction per hour: from the lot {}, from the kerbs upstream {}.",
            ms(&lot),
            ms(&main)
        );
        let _ = write!(line, " lot {} /h, main {} /h |", ms(&lot), ms(&main));
        let bound: Vec<f64> = rs.iter().map(|r| r.spot_bound_h).collect();
        let passes: Vec<f64> = rs.iter().map(|r| r.spot_passes_h).collect();
        let hb: Vec<f64> = rs.iter().map(|r| r.hard_brakes as f64).collect();
        let _ = writeln!(
            s,
            "Road vehicles passing the building's spot {} per hour; the launch bound from their gaps {} per hour; hard brakes per run {}.",
            ms(&passes),
            ms(&bound),
            ms(&hb)
        );
        let _ = write!(line, " bound {} /h |", ms(&bound));
        // The launch test's outcomes, summed over the seeds (whole runs).
        const NAMES: [&str; 7] = [
            "ok",
            "one per lane per tick",
            "keeps_promises",
            "incoming",
            "a vehicle ahead",
            "the last one out ahead",
            "gap_is_safe (a vehicle behind)",
        ];
        for (c, cname) in ["kerb", "lot exit"].iter().enumerate() {
            let tot: Vec<u64> = (0..7)
                .map(|k| rs.iter().map(|r| r.launch.why[c][k]).sum())
                .collect();
            let all: u64 = tot.iter().sum();
            if all == 0 {
                continue;
            }
            let refused = all - tot[0];
            let mut t =
                format!("Launch tests at the {cname} (all seeds, whole runs): {all}, of which");
            for (k, n) in NAMES.iter().enumerate() {
                let share = if k == 0 {
                    100.0 * tot[k] as f64 / all as f64
                } else {
                    100.0 * tot[k] as f64 / refused.max(1) as f64
                };
                let _ = write!(
                    t,
                    " {n} {} ({share:.1} %{});",
                    tot[k],
                    if k == 0 {
                        " of the tests"
                    } else {
                        " of the refusals"
                    }
                );
            }
            let gap: Vec<u64> = (0..6)
                .map(|k| rs.iter().map(|r| r.launch.gap[c][k]).sum())
                .collect();
            let spd: Vec<u64> = (0..6)
                .map(|k| rs.iter().map(|r| r.launch.speed[c][k]).sum())
                .collect();
            let _ = writeln!(
                t,
                " refused by a vehicle behind, its gap [0,25) [25,50) [50,75) [75,111) [111,200) 200+ m: {gap:?}; its speed [0,1) .. 5+ m/s: {spd:?}."
            );
            s += &t;
            let _ = write!(
                line,
                " {cname}: ok {:.1} %, promises {:.0} %, ahead {:.0} %, behind {:.0} % |",
                100.0 * tot[0] as f64 / all as f64,
                100.0 * (tot[2] + tot[3]) as f64 / refused.max(1) as f64,
                100.0 * (tot[4] + tot[5]) as f64 / refused.max(1) as f64,
                100.0 * tot[6] as f64 / refused.max(1) as f64
            );
        }
    }
    if case.ctl() == Ctl::Line || matches!(case.ctl(), Ctl::Kerb | Ctl::Lot) {
        let passes: Vec<f64> = rs.iter().map(|r| r.spot_passes_h).collect();
        let mut hw: Vec<f64> = rs.iter().flat_map(|r| r.spot_headways.clone()).collect();
        hw.sort_by(f64::total_cmp);
        let q = |p: f64| {
            hw.get(((hw.len() as f64 - 1.0) * p) as usize)
                .copied()
                .unwrap_or(f64::NAN)
        };
        let _ = writeln!(
            s,
            "Past the measured point: {} per hour; headway p10 / p50 / p90 {:.1} / {:.1} / {:.1} s.",
            ms(&passes),
            q(0.1),
            q(0.5),
            q(0.9)
        );
        let _ = write!(line, " point {} /h, hw p50 {:.1} s |", ms(&passes), q(0.5));
    }
    if signalled {
        // S10: the first junction's greens, all seeds, whole runs (`Core::watch_log`).
        for g in 0..2 {
            let w: Vec<&[f32; 5]> = rs
                .iter()
                .flat_map(|r| r.watch.iter())
                .filter(|x| x[1] as usize == g)
                .collect();
            if w.is_empty() {
                continue;
            }
            let n = w.len() as f32;
            let four: Vec<_> = w.iter().filter(|x| x[3] >= 4.0).collect();
            let short = four.iter().filter(|x| x[2] < 2.0).count();
            let first_burst: Vec<String> = rs
                .iter()
                .filter_map(|r| {
                    r.watch
                        .iter()
                        .find(|x| x[1] as usize == g && x[3] >= 4.0)
                        .map(|x| format!("{:.0}", x[2]))
                })
                .collect();
            let _ = writeln!(
                s,
                "\nS10, junction 0 group {g}: {} greens, mean {:.1} s; lefts passed per green {:.2}; greens with 4 or more lefts standing at their start {}, of them passing fewer than 2: {}; per seed, the first such green's lefts: [{}].",
                w.len(),
                w.iter().map(|x| x[4]).sum::<f32>() / n,
                w.iter().map(|x| x[2]).sum::<f32>() / n,
                four.len(),
                short,
                first_burst.join(", ")
            );
            let _ = write!(
                line,
                " g{g} lefts/green {:.2}, >=4 standing {} (<2: {}) |",
                w.iter().map(|x| x[2]).sum::<f32>() / n,
                four.len(),
                short
            );
        }
    }
    {
        let mut t = String::from("Grant decisions (all seeds, whole runs; per request and tick, the first test refusing):");
        for (h, hname) in [
            "on a movement nobody holds",
            "on a movement already held (a follower)",
        ]
        .iter()
        .enumerate()
        {
            let w: Vec<u64> = (0..6)
                .map(|k| rs.iter().map(|r| r.grants.why[h][k]).sum())
                .collect();
            let _ = write!(
                t,
                " {hname}: granted {}, light {}, conflict {}, gap {}, room beyond {}, beyond a short lane {};",
                w[0], w[1], w[2], w[3], w[4], w[5]
            );
        }
        let (n, secs) = rs
            .iter()
            .fold((0, 0.0), |a, r| (a.0 + r.standing.0, a.1 + r.standing.1));
        let _ = write!(
            t,
            " 16.5's refusals (within the gap's): {n}, {secs:.0} vehicle-s;"
        );
        let _ = writeln!(s, "{t}");
    }
    if case.pocket {
        let lost: Vec<f64> = rs.iter().map(|r| r.pocket_lost_s).collect();
        let full: Vec<f64> = rs.iter().map(|r| r.pocket_full_s).collect();
        let _ = writeln!(
            s,
            "Pocket, west arm, over the whole run (warm-up included): green lost with the last car before the pocket standing {} s; pocket full {} s.",
            ms(&lost),
            ms(&full)
        );
        let _ = write!(line, " pocket lost {} s |", ms(&lost));
    }
    let ov: u64 = rs.iter().map(|r| r.overlaps).sum();
    let red: u64 = rs.iter().map(|r| r.red_crossings).sum();
    let lc: u64 = rs.iter().map(|r| r.line_clamps).sum();
    let bb: u64 = rs.iter().map(|r| r.box_blocked).sum();
    let bbs: u64 = rs.iter().map(|r| r.box_blocked_standing).sum();
    let hbk: Vec<f64> = rs.iter().map(|r| r.hard_brakes as f64).collect();
    let hbk = ms(&hbk);
    let _ = writeln!(
        s,
        "Checks over all seeds: overlaps {ov}, red crossings {red}, line clamps {lc}, vehicle-ticks standing in a box with the exit blocked {bbs} (the old count, a leader moving or not: {bb}); hard brakes per run {hbk}."
    );
    let _ = write!(
        line,
        " overlaps {ov}, red {red}, box blocked {bbs} (old {bb}), hard {hbk} /run |"
    );
    // Hard brakes by cause, summed over the seeds (whole run, warm-up included).
    const WHY: [&str; 8] = [
        "?",
        "stop line",
        "lead on its lane, moving",
        "lead on its lane, standing",
        "lead beyond its lane, moving",
        "lead beyond its lane, standing",
        "a second candidate ahead",
        "lot or keep-clear stop",
    ];
    let mut t = [0u64; 80];
    for r in rs {
        for (a, b) in t.iter_mut().zip(r.hard_tally.iter()) {
            *a += b;
        }
    }
    let _ = writeln!(
        s,
        "\nHard brakes by cause, all seeds, whole run (speed cap / travel clamp). Stop line: refused at its last request | gave a grant back | no grant | end of its grants. Lead on its lane: it braked hard the tick before | it launched within its last 10 m | neither | neither, the follower holding a grant or in a box. Others: on a lane, no grant | on a lane, holding a grant | in a box.\n"
    );
    let _ = writeln!(
        s,
        "By how much harder than the limit (share of one tick's braking at the limit): under 0.1% {}, 0.1 to 1% {}, 1 to 10% {}, over 10% {}; by the travel clamp {}.\n",
        t[64], t[65], t[66], t[67], t[68]
    );
    let _ = writeln!(s, "| cause | by | col 0 | col 1 | col 2 | col 3 |");
    let _ = writeln!(s, "|---|---|---|---|---|---|");
    for (w, name) in WHY.iter().enumerate().skip(1) {
        for clamp in 0..2 {
            let row = w + 8 * clamp;
            let c = &t[row * 4..row * 4 + 4];
            if c.iter().sum::<u64>() == 0 {
                continue;
            }
            let _ = writeln!(
                s,
                "| {name} | {} | {} | {} | {} | {} |",
                if clamp == 1 { "clamp" } else { "cap" },
                c[0],
                c[1],
                c[2],
                c[3]
            );
        }
    }
    if rs.iter().any(|r| r.audit.on) {
        let mut a = traffic_core::audit::SpeedAudit::default();
        for r in rs {
            a.merge(&r.audit);
        }
        let _ = writeln!(
            s,
            "
F1, all seeds, whole run (warm-up included):
"
        );
        s.push_str(&a.report());
    }
    (s, line)
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let num = |k: &str, d: f64| arg(&args, k).map_or(d, |x| x.parse().unwrap());
    let o = Opts {
        seeds: num("--seeds", 10.0) as u64,
        hours: num("--hours", 2.5),
        warm_h: num("--warm", 1.0),
        rate: num("--rate", 0.2),
        tick: num("--tick", 2.0),
        alen: num("--alen", 1500.0),
        lot_rate: num("--lotrate", 0.1),
        lots_off: args.iter().any(|a| a == "--lots-off"),
        audit: args.iter().any(|a| a == "--speed-audit"),
        dump_heads_s: arg(&args, "--dump-heads").map(|x| x.parse().unwrap()),
        side_rate: num("--siderate", num("--rate", 0.2)),
        accel_scale: num("--accel-scale", 1.0) as f32,
        brake_scale: num("--brake-scale", 1.0) as f32,
        lefts: num("--lefts", 0.2),
        arm_rates: arg(&args, "--arm-rate").map_or(Vec::new(), |x| {
            x.split(',')
                .map(|kv| {
                    let (k, r) = kv.split_once(':').expect("--arm-rate K:R");
                    (k.parse().unwrap(), r.parse().unwrap())
                })
                .collect()
        }),
        burst: arg(&args, "--burst").map(|x| {
            let v: Vec<&str> = x.split(':').collect();
            (
                v[0].parse().unwrap(),
                v[1].parse().unwrap(),
                v[2].parse().unwrap(),
            )
        }),
    };
    let cases: Vec<Case> = arg(&args, "--cases")
        .unwrap_or_else(|| "signal1".into())
        .split(',')
        .map(parse_case)
        .collect();
    let switches: Vec<String> = arg(&args, "--switches")
        .unwrap_or_else(|| "base".into())
        .split(',')
        .map(String::from)
        .collect();
    let out = arg(&args, "--out");
    let threads = std::thread::available_parallelism().map_or(4, |n| n.get());
    let mut doc = String::new();
    let mut sums = Vec::new();
    for case in &cases {
        for sw in &switches {
            let t0 = std::time::Instant::now();
            let seeds: Vec<u64> = (1..=o.seeds).collect();
            let mut rs: Vec<Option<Res>> = vec![None; seeds.len()];
            for chunk in seeds.chunks(threads) {
                let got: Vec<Res> = std::thread::scope(|sc| {
                    let hs: Vec<_> = chunk
                        .iter()
                        .map(|&seed| {
                            let o = &o;
                            sc.spawn(move || run_one(case, sw, seed, o))
                        })
                        .collect();
                    hs.into_iter().map(|h| h.join().unwrap()).collect()
                });
                for (k, r) in chunk.iter().zip(got) {
                    rs[(*k - 1) as usize] = Some(r);
                }
            }
            let rs: Vec<Res> = rs.into_iter().map(Option::unwrap).collect();
            let (s, line) = report(case, sw, &rs, o.tick);
            println!("{s}");
            println!("{line}  [{:.0} s wall]", t0.elapsed().as_secs_f64());
            doc.push_str(&s);
            sums.push(line);
        }
    }
    println!();
    for l in &sums {
        println!("{l}");
    }
    if let Some(p) = out {
        let mut f = String::new();
        let _ = writeln!(
            f,
            "# J1 runs\n\nMade by `cargo run --release -p traffic-core --example j1 -- {}`. Seeds {}, {} h runs, measured over the last {} h, tick {} s, {} trips per second per approach lane, arms of {} m.\n",
            args[1..].join(" "),
            o.seeds,
            o.hours,
            o.hours - o.warm_h,
            o.tick,
            o.rate,
            o.alen
        );
        f.push_str(&doc);
        let _ = writeln!(f, "\n## Summary lines\n\n```");
        for l in &sums {
            let _ = writeln!(f, "{l}");
        }
        let _ = writeln!(f, "```");
        std::fs::write(&p, f).expect("write --out");
    }
}
