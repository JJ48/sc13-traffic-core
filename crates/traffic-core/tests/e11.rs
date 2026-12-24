//! E11: the host takes the step's vehicles over once and then lets the step keep them over
//! many frames, telling it only what the host changed: puts of new vehicles, removals
//! (`take_off`), re-planned routes (`set_route`) and the lights of each frame. Every frame's
//! hand-back, reports, demands and put answers must equal those of a step that is given the
//! same changes by a full take-over of its own hand-back (the cache path, 18.2 and 18.14);
//! the held step's calls allocate nothing in steady state (CONTRACT 5.2).
mod common;
#[path = "../../traffic-bench/examples/e1/host.rs"]
mod host;

use std::alloc::{GlobalAlloc, Layout, System};
use std::collections::BTreeMap;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};

use common::*;
use host::*;
use traffic_contract::embedded::{EmbeddedStep, Handback, Route, VehicleImport};
use traffic_contract::*;
use traffic_core::rules::{Rules, SignalKind, NONE};
use traffic_core::{Config, Core};

struct Counting;
static COUNT: AtomicU64 = AtomicU64::new(0);
static ON: AtomicBool = AtomicBool::new(false);

unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, l: Layout) -> *mut u8 {
        if ON.load(Ordering::Relaxed) {
            COUNT.fetch_add(1, Ordering::Relaxed);
        }
        System.alloc(l)
    }
    unsafe fn dealloc(&self, p: *mut u8, l: Layout) {
        System.dealloc(p, l)
    }
    unsafe fn realloc(&self, p: *mut u8, l: Layout, n: usize) -> *mut u8 {
        if ON.load(Ordering::Relaxed) {
            COUNT.fetch_add(1, Ordering::Relaxed);
        }
        System.realloc(p, l, n)
    }
}

#[global_allocator]
static A: Counting = Counting;

const FRAME_S: f64 = 8.0;
const TICK_US: u64 = 1_000_000;
const FRAMES: u64 = 450;
const TAKEN_OVER: usize = 500;

fn city() -> (Network, HostDay) {
    let mut g = grid(8, 6, 150.0, 2, &[(1, 1), (3, 2), (5, 3), (6, 4)], false);
    add_lots(&mut g.net, 1);
    let groups = g.net.seat_groups.len() as u32;
    let trips: Vec<TripSpec> = (0..6000u32)
        .map(|k| {
            trip(
                k,
                (k * 7919) % groups,
                &[(k * 104_729 + 13) % groups, (k * 31) % groups],
                5.0,
            )
        })
        .collect();
    let n = trips.len();
    let day = HostDay {
        trips,
        created_s: (0..n).map(|k| k as f64 * 0.5).collect(),
        initial_free: vec![10; groups as usize],
        seat_events: (0..150u32)
            .map(|k| (k as f64 * 80.0, (k * 7) % groups, k % 4))
            .collect(),
    };
    (g.net, day)
}

/// 27.12's look-ahead (on by default) for the next cores built. The comparison's coverage
/// (a re-plan that trims a grant) was found with it off; with it on, the fixed schedule of
/// re-plans happens to hit no vehicle holding a grant, so it is run both ways.
static LOOK_AHEAD: AtomicBool = AtomicBool::new(true);

fn core(net: &Network, host: &EmbHost, threads: usize) -> Core {
    let mut cfg = Config {
        tick_s: 1.0,
        threads,
        max_vehicles: 4096,
        ..Config::default()
    };
    cfg.net.lane_use.look_ahead = LOOK_AHEAD.load(Ordering::SeqCst);
    let mut c = Core::new(cfg, Rules::lane3(SignalKind::Pressure));
    c.build_embedded(net, &host.lane_lengths());
    c
}

#[derive(Debug, Default)]
struct Held {
    taken_over: usize,
    frames: u64,
    mismatches: u64,
    first_bad: Option<u64>,
    removed: u64,
    rerouted: u64,
    set_route_refused: u64,
    puts: u64,
    reached: u64,
    allocations: u64,
    cache_hits: u64,
    /// B's routes changed and grants given back for them (`EmbStats`).
    routes_changed: u64,
    grants_trimmed: u64,
}

/// The route the host gives vehicle `h`: its own, or after a re-plan the one toward the
/// destination of trip index `k2` (`over`), from where it is.
fn route_of(host: &mut EmbHost, over: &BTreeMap<u32, u32>, h: &Handback) -> Option<Route> {
    let (node, s, in_box) = host.node_of_place(h.place);
    if node == NONE {
        return None;
    }
    let k = match over.get(&h.trip.0) {
        Some(&k2) => k2,
        None => host.index_of(h.trip) as u32,
    };
    Some(host.route_from(k, node, s, in_box))
}

/// `tell`: B is told a re-plan by `set_route` (false: not at all, the control that shows the
/// comparison can fail).
fn run(threads: usize, tell: bool) -> Held {
    let (net, day) = city();
    let mut host = EmbHost::new(&net, day);
    let (mut fin, mut fin_b, mut ow, mut oa, mut ob) = (
        FrameIn::default(),
        FrameIn::default(),
        FrameOut::default(),
        FrameOut::default(),
        FrameOut::default(),
    );
    // A third step drives the city until it holds the vehicles to take over.
    let mut w = core(&net, &host, threads);
    let mut hb: Vec<Handback> = Vec::with_capacity(4096);
    let mut f0 = 0u64;
    let mut most = 0;
    while hb.len() < TAKEN_OVER {
        most = most.max(hb.len());
        assert!(
            f0 < 2000,
            "the city never held {TAKEN_OVER} vehicles (at most {most})"
        );
        host.frame_input(f0 as f64 * FRAME_S, FRAME_S, &hb, &mut fin);
        run_frame(
            &mut w,
            &fin,
            Drive::Ticks,
            TICK_US,
            &mut host,
            &mut ow,
            &mut |_| {},
        );
        host.on_reports(&ow.reports);
        std::mem::swap(&mut hb, &mut ow.hb);
        f0 += 1;
    }
    let mut imports: Vec<VehicleImport> = hb.iter().map(|h| host.import_of(h)).collect();
    // A: given every change by a full take-over of its own hand-back. B: taken over once.
    let mut a = core(&net, &host, threads);
    let mut b = core(&net, &host, threads);
    a.take_over(w.clock(), &imports);
    b.take_over(w.clock(), &imports);
    let mut r = Held {
        taken_over: imports.len(),
        ..Held::default()
    };
    // Re-planned trips: trip -> the trip index whose destination it now drives to.
    let mut over: BTreeMap<u32, u32> = BTreeMap::new();
    let trips = host.trips().len();
    for k in 0..FRAMES {
        let t = (f0 + k) as f64 * FRAME_S;
        let warm = k >= 20;
        // The host removes a vehicle every third frame.
        let mut removed = None;
        if k % 3 == 1 && !hb.is_empty() {
            let gone = hb[(k as usize * 7919) % hb.len()].trip;
            hb.retain(|h| h.trip != gone);
            over.remove(&gone.0);
            removed = Some(gone);
        }
        // It re-plans a vehicle on a road every second frame: toward another destination.
        let mut replanned = None;
        if k % 2 == 0 && hb.len() > 1 {
            let k0 = (k as usize * 104_729 + 7) % hb.len();
            // Every eighth frame, the first from there that holds a grant (so that re-plans
            // that trim a grant are covered, not left to the hash).
            let h = if k % 8 == 0 {
                (0..hb.len())
                    .map(|j| hb[(k0 + j) % hb.len()])
                    .find(|h| b.emb_history(h.trip).is_some_and(|x| x.1 > 0))
                    .unwrap_or(hb[k0])
            } else {
                hb[k0]
            };
            // 23.27 (b): the host lists a vehicle on its lane until its position, not its front,
            // is in the box; one whose front the step has in the box already cannot take
            // another route there (`set_route` refuses it; a take-over reports it).
            let front_on_road = (0..b.veh.len()).any(|i| {
                b.veh[i].phase == traffic_core::state::Phase::Driving
                    && b.veh[i].trip.trip == h.trip
                    && !b.net.lanes[b.veh[i].lane as usize].is_box()
            });
            // E20 (23.34): a trip whose arrival the host has (it takes it at the next frame)
            // is not given another destination.
            let arrived = host.phase[host.index_of(h.trip)] == TripPhase::Delivered;
            if matches!(h.place, Place::Road { .. }) && front_on_road && !arrived {
                let own = route_of(&mut host, &over, &h);
                let k2 = ((host.index_of(h.trip) + 1 + k as usize) % trips) as u32;
                let mut tried = over.clone();
                tried.insert(h.trip.0, k2);
                let new = route_of(&mut host, &tried, &h);
                if let (Some(own), Some(new)) = (own, new) {
                    if new.len > 0 && new != own {
                        over = tried;
                        replanned = Some((h.trip, new));
                    }
                }
            }
        }
        // The frame's lights and routes (the re-planned ones as re-planned).
        host.frame_input(t, FRAME_S, &hb, &mut fin);
        for u in fin.routes.iter_mut() {
            if over.contains_key(&u.trip.0) {
                let h = *hb.iter().find(|h| h.trip == u.trip).unwrap();
                u.route = route_of(&mut host, &over, &h).unwrap();
            }
        }
        // B's frame: the same lights and routes, but not the route re-planned at this frame:
        // that one it is told by `set_route` alone.
        fin_b.t = fin.t;
        fin_b.dt = fin.dt;
        fin_b.lights.clone_from(&fin.lights);
        fin_b.taken.clone_from(&fin.taken);
        fin_b.routes.clear();
        fin_b.routes.extend(
            fin.routes
                .iter()
                .filter(|u| replanned.is_none_or(|(trip, _)| u.trip != trip)),
        );
        // A: its own hand-back as records, without the removed one, with the new routes.
        imports.clear();
        for h in &hb {
            let mut rec = host.import_of(h);
            if over.contains_key(&h.trip.0) {
                rec.route = route_of(&mut host, &over, h).unwrap();
            }
            imports.push(rec);
        }
        a.take_over(a.clock(), &imports);
        // B: the same changes as calls, no take-over.
        ON.store(warm, Ordering::SeqCst);
        if let Some(gone) = removed {
            b.take_off(gone);
        }
        let ok = replanned
            .filter(|_| tell)
            .map(|(trip, route)| b.set_route(trip, &route));
        ON.store(false, Ordering::SeqCst);
        r.removed += removed.is_some() as u64;
        match ok {
            Some(true) => r.rerouted += 1,
            Some(false) => r.set_route_refused += 1,
            None => {}
        }
        run_frame(
            &mut a,
            &fin,
            Drive::Ticks,
            TICK_US,
            &mut host,
            &mut oa,
            &mut |_| {},
        );
        run_frame(
            &mut b,
            &fin_b,
            Drive::Ticks,
            TICK_US,
            &mut Replay(&oa.put_log),
            &mut ob,
            &mut |on| {
                if warm {
                    ON.store(on, Ordering::SeqCst);
                }
            },
        );
        let same = hb_digest(&oa.hb) == hb_digest(&ob.hb)
            && oa.hb == ob.hb
            && oa.reports == ob.reports
            && oa.demands == ob.demands
            && oa.put_ok == ob.put_ok;
        if !same {
            r.mismatches += 1;
            r.first_bad.get_or_insert(k);
        }
        r.puts += oa.put_ok.iter().filter(|&&x| x).count() as u64;
        host.on_reports(&oa.reports);
        std::mem::swap(&mut hb, &mut oa.hb);
        r.frames += 1;
    }
    ON.store(false, Ordering::SeqCst);
    r.allocations = COUNT.swap(0, Ordering::SeqCst);
    r.reached = b.emb_stats().reached;
    r.cache_hits = a.emb_stats().cache_hits;
    r.routes_changed = b.emb_stats().routes_changed;
    r.grants_trimmed = b.emb_stats().grants_trimmed;
    assert!(b.check_invariants().is_ok());
    r
}

#[test]
fn held_over_many_frames_equals_the_cache_path() {
    // With 27.12's look-ahead (the default): the same frames, no allocation.
    for threads in [1, 4] {
        let r = run(threads, true);
        println!("{threads} thread(s), look-ahead: {r:?}");
        assert_eq!(r.mismatches, 0, "{threads} thread(s), look-ahead: {r:?}");
        assert_eq!(r.allocations, 0, "{threads} thread(s), look-ahead: {r:?}");
    }
    // Without it, the full coverage (a re-plan that trims a grant).
    LOOK_AHEAD.store(false, Ordering::SeqCst);
    for threads in [1, 4] {
        let r = run(threads, true);
        println!("{threads} thread(s): {r:?}");
        assert!(r.taken_over >= TAKEN_OVER);
        assert_eq!(r.frames, FRAMES);
        assert_eq!(
            r.mismatches, 0,
            "{threads} thread(s): a frame differs (first {:?})",
            r.first_bad
        );
        assert_eq!(r.allocations, 0, "{threads} thread(s): allocations");
        assert!(r.removed >= 100 && r.rerouted >= 100, "{r:?}");
        assert!(r.puts >= 100 && r.reached >= 100, "{r:?}");
        assert!(r.cache_hits > 100_000, "{r:?}");
        assert!(
            r.routes_changed >= r.rerouted && r.grants_trimmed > 0,
            "{r:?}"
        );
    }
    // The control: not told the re-plans, B's frames differ from A's.
    let r = run(1, false);
    println!("not told: {r:?}");
    assert!(r.mismatches > 0, "the comparison cannot fail: {r:?}");
}
