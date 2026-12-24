//! v1.0 (road types), on a whole city: a car on every closed road, in each direction, gets out
//! and to its stop, and no route goes from an open road onto a closed one
//! (`traffic_core::rules::RoadGraph::entry_s`). The embedded step with its own routes and signals.
//!
//! `closed_escape --dir <dataset> [--hours 4]`: once per distinct set of road types the
//! destinations have (CONTRACT 26.4). Whether a way out and to the stop exists at all is found by
//! a walk over the movements that shares nothing with the planner. Exit 1: a car with a way did
//! not arrive, or a route or a car went from an open road onto a closed one.
use std::collections::{BTreeSet, HashMap};
use std::path::PathBuf;

use traffic_bench::loader::{load_with, LoadOpts};
use traffic_contract::{embedded::*, *};
use traffic_core::rules::Rules;
use traffic_core::{Config, Core};

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let arg = |k: &str| {
        let i = args.iter().position(|a| a == k)?;
        args.get(i + 1).cloned()
    };
    let dir = PathBuf::from(arg("--dir").expect("--dir"));
    let hours: f64 = arg("--hours").map_or(4.0, |h| h.parse().expect("--hours"));
    let opts = LoadOpts {
        day_e: true,
        start_at_sighting: true,
        ..LoadOpts::default()
    };
    let net = load_with(&dir, &opts).expect("dataset").network;
    let bit = |t: RoadTypeId| net.road_types.iter().position(|r| r.id == t);
    let mut masks: BTreeSet<u64> = BTreeSet::new();
    for d in net.destinations.iter().filter(|d| !d.road_types.is_empty()) {
        masks.insert(
            d.road_types
                .iter()
                .filter_map(|&t| bit(t))
                .fold(0, |m, k| m | 1 << k),
        );
    }
    let mut bad = 0;
    for mask in masks {
        bad += run(&net, mask, hours);
    }
    assert!(bad == 0, "{bad} failures");
}

/// Every node a car can get to from `from`: over closed roads until it is on an open one, then
/// over open ones only.
fn reach(out: &[Vec<usize>], open: &[bool], from: usize) -> Vec<bool> {
    let mut seen = vec![false; open.len()];
    let mut todo = vec![from];
    while let Some(n) = todo.pop() {
        for &t in &out[n] {
            if !seen[t] && (open[t] || !open[n]) {
                seen[t] = true;
                todo.push(t);
            }
        }
    }
    seen
}

fn run(net: &Network, mask: u64, hours: f64) -> u32 {
    let mut c = Core::new(Config::host_default(1, 4096, 1), Rules::host_default());
    c.p.flow_pack = 1;
    c.p.s_queue = 2.0;
    c.p.own_plan_budget = 256;
    c.set_own_routes(12);
    c.set_hold_arrivals(true);
    let signals: Vec<u32> = (0..net.junctions.len() as u32)
        .filter(|&j| net.junctions[j as usize].signal.is_some())
        .collect();
    c.set_own_signals(&signals);
    c.build_embedded(net, &LaneLengths::default());
    c.take_over(c.clock(), &[]);
    let types: Vec<u64> = net
        .segments
        .iter()
        .map(|s| {
            let k = net.road_types.iter().position(|r| r.id == s.road_type);
            let k = k.expect("type");
            u64::from(net.road_types[k].vehicles) << k
        })
        .collect();
    let open: Vec<bool> = (0..2 * types.len())
        .map(|n| types[n / 2] & mask != 0)
        .collect();
    let mut out = vec![Vec::new(); open.len()];
    for m in &c.net.movements {
        let node = |l: u32| c.net.lanes[l as usize].node as usize;
        out[node(m.from_lane)].push(node(m.to_lane));
    }
    // Stops: the open roads of 60 m and more, in turn.
    let lane0 = |n: usize| {
        let s = &net.segments[n / 2];
        if n.is_multiple_of(2) {
            s.lanes_a_to_b.first()
        } else {
            s.lanes_b_to_a.first()
        }
    };
    let long = |n: &usize| lane0(*n).is_some() && net.segments[n / 2].length_m >= 60.0;
    let stops: Vec<usize> = (0..open.len()).filter(|&n| open[n]).filter(long).collect();
    let dir = |n: usize| {
        if n.is_multiple_of(2) {
            Direction::AToB
        } else {
            Direction::BToA
        }
    };
    struct Trip {
        from: usize,
        stop: usize,
        out: bool,
        there: Option<u32>,
    }
    let mut trips: HashMap<u32, Trip> = HashMap::new();
    let (mut no_way, mut no_room, mut roads) = (0u32, 0u32, 0u32);
    c.begin_frame(&[], &[]);
    for n in (0..open.len()).filter(|&n| !open[n] && lane0(n).is_some()) {
        roads += 1;
        let r = reach(&out, &open, n);
        let k = n * 37 % stops.len();
        let Some(&stop) = stops[k..].iter().chain(&stops[..k]).find(|&&s| r[s]) else {
            no_way += 1;
            continue;
        };
        let id = n as u32 + 1;
        let place = |seg: usize, share: f32| net.segments[seg / 2].length_m * share;
        let v = VehicleImport {
            key: VehicleKey { slot: id, stamp: 1 },
            trip: TripId(id),
            vehicle: VehicleType {
                id: VehicleTypeId(12),
                length_m: 5.78,
                front_m: 3.96,
                acceleration_m_s2: 0.07,
                braking_m_s2: 0.36,
                top_speed_m_s: 5.0,
            },
            place: Place::Road {
                segment: n as u32 / 2,
                direction: dir(n),
                lane: 0,
                offset_m: place(n, 0.4),
            },
            speed_m_s: 0.0,
            route: Route {
                len: 0,
                stop: Some(Stop {
                    segment: stop as u32 / 2,
                    direction: dir(stop),
                    offset_m: place(stop, 0.6),
                    road_types: mask,
                    reach_before_m: 4.0,
                    either_direction: false,
                }),
                ..Default::default()
            },
            entering: false,
        };
        if c.put(&v).is_err() {
            no_room += 1;
            continue;
        }
        let t = Trip {
            from: n,
            stop,
            out: false,
            there: None,
        };
        trips.insert(id, t);
    }
    let (mut hb, mut rc) = (Vec::new(), Vec::new());
    let (mut back_on, mut bad_routes) = (0u32, 0u32);
    for t in 0..(hours * 1800.0) as u32 {
        if t > 0 {
            let done: Vec<TripId> = c
                .reports()
                .iter()
                .filter(|r| r.kind == ReportKind::ReachedStop)
                .map(|r| r.trip)
                .collect();
            c.begin_frame(&[], &[]);
            for h in &hb {
                let h: &Handback = h;
                let Place::Road {
                    segment, direction, ..
                } = h.place
                else {
                    continue;
                };
                let n = 2 * segment as usize + usize::from(direction == Direction::BToA);
                let x = trips.get_mut(&h.trip.0).expect("trip");
                back_on += u32::from(x.out && !open[n]);
                x.out |= open[n];
            }
            for x in done {
                c.arrival_taken(x);
                trips.get_mut(&x.0).expect("trip").there = Some(2 * t);
            }
        }
        c.advance(SimDuration(2_000_000));
        rc.clear();
        c.route_changes(&mut rc);
        for r in &rc {
            let next = &r.next[..usize::from(r.len)];
            let is = |s: u32| open[2 * s as usize];
            bad_routes += next.windows(2).filter(|w| is(w[0]) && !is(w[1])).count() as u32;
        }
        hb.clear();
        c.handback(&mut hb);
        if hb.is_empty() {
            break;
        }
    }
    let mut late: Vec<_> = trips.values().filter(|x| x.there.is_none()).collect();
    late.sort_unstable_by_key(|x| x.from);
    let in_ = trips.values().filter(|x| !x.out).count();
    let max = trips.values().filter_map(|x| x.there).max().unwrap_or(0);
    let e = c.emb_stats();
    println!(
        "mask {mask:#x}: closed road directions {roads} (no way out to any stop in the network {no_way}, no room for the car {no_room}); cars {}, never out {in_}, not arrived {}, last arrival {max} s; back onto a closed road {back_on}, routes open to closed {bad_routes}; plans without a way {}",
        trips.len(),
        late.len(),
        e.own_unreachable
    );
    for x in late.iter().take(12) {
        let s = |n: usize| {
            (
                net.segments[n / 2].id.0,
                dir(n),
                net.segments[n / 2].road_type.0,
            )
        };
        println!(
            "  not arrived: from {:?} to {:?} at {:.0} m, out {}; now {:?}",
            s(x.from),
            s(x.stop),
            net.segments[x.stop / 2].length_m * 0.6,
            x.out,
            hb.iter()
                .find(|h: &&Handback| h.trip.0 == x.from as u32 + 1)
                .map(|h| (h.place, h.speed_m_s))
        );
    }
    late.len() as u32 + back_on + bad_routes
}
