//! No heap allocation in steady state (CONTRACT.md 5.2): a counting allocator around the
//! step's calls after warm-up, on 1 and on 4 threads.
mod common;
#[path = "../../traffic-bench/examples/e1/host.rs"]
mod host;

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::Mutex;

use common::*;
use traffic_contract::*;
use traffic_core::rules::{Rules, SignalKind};
use traffic_core::{Config, Core};

struct Counting;
static COUNT: AtomicU64 = AtomicU64::new(0);
static ON: AtomicBool = AtomicBool::new(false);
/// `NO_ALLOC_TRACE=1`: every counted allocation's thread and call stack, printed at the end.
static TRACE: AtomicBool = AtomicBool::new(false);
static TRACES: Mutex<Vec<String>> = Mutex::new(Vec::new());
thread_local! {
    /// Inside the trace's own capture (its allocations are not the step's).
    static IN_TRACE: Cell<bool> = const { Cell::new(false) };
}

fn counted() {
    COUNT.fetch_add(1, Ordering::Relaxed);
    if TRACE.load(Ordering::Relaxed) && !IN_TRACE.with(|t| t.replace(true)) {
        let t = std::thread::current();
        let s = format!(
            "thread {:?} ({:?}):
{}",
            t.name(),
            t.id(),
            std::backtrace::Backtrace::force_capture()
        );
        TRACES.lock().unwrap().push(s);
        IN_TRACE.with(|t| t.set(false));
    }
}

unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, l: Layout) -> *mut u8 {
        if ON.load(Ordering::Relaxed) && !IN_TRACE.with(|t| t.get()) {
            counted();
        }
        System.alloc(l)
    }
    unsafe fn dealloc(&self, p: *mut u8, l: Layout) {
        System.dealloc(p, l)
    }
    unsafe fn realloc(&self, p: *mut u8, l: Layout, n: usize) -> *mut u8 {
        if ON.load(Ordering::Relaxed) && !IN_TRACE.with(|t| t.get()) {
            counted();
        }
        System.realloc(p, l, n)
    }
}

#[global_allocator]
static A: Counting = Counting;

fn run(threads: usize, rules: Rules) -> u64 {
    let mut g = grid(5, 4, 150.0, 2, &[(1, 1), (3, 2)], false);
    add_lots(&mut g.net, 2);
    let mut core = Core::new(
        Config {
            tick_s: 1.0,
            threads,
            max_vehicles: 4096,
            ..Config::default()
        },
        rules,
    );
    core.rebuild(&g.net);
    let groups = g.net.seat_groups.len() as u32;
    let trips: Vec<TripSpec> = (0..3000u32)
        .map(|k| {
            trip(
                k,
                (k * 7919) % groups,
                &[(k * 104_729 + 13) % groups, (k * 31) % groups],
                5.0,
            )
        })
        .collect();
    let mut slots: Vec<VehicleSlot> = Vec::with_capacity(trips.len());
    let sig_j = g
        .net
        .junctions
        .iter()
        .position(|j| j.signal.is_some())
        .unwrap() as u32;
    for gi in 0..groups {
        core.set_free_seats(SimTime(0), gi, 3).unwrap();
    }
    let mut next = 0usize;
    let mut now_us = 0u64;
    for frame in 0..1500u64 {
        if frame == 300 {
            ON.store(true, Ordering::SeqCst); // warm-up done
        }
        let end = now_us + 8_000_000;
        while next < trips.len() && (next as u64) * 3_000_000 < end {
            let at = SimTime((next as u64) * 3_000_000);
            slots.push(core.add_trip(at, &trips[next]).unwrap());
            // The host removes a live trip by its own handle (a handle of an ended and
            // removed trip is gone; its slot may hold another trip now).
            let old = slots.get(next.wrapping_sub(40)).copied();
            if let Some(s) = old.filter(|_| next.is_multiple_of(13)) {
                let v = core.output().vehicles[s.0 as usize];
                if v.trip == trips[next - 40].trip && v.state != VehicleState::Ended {
                    core.remove_trip(at, s).unwrap();
                }
            }
            next += 1;
        }
        if frame % 10 == 0 {
            core.set_free_seats(
                SimTime(now_us),
                (frame as u32 * 7) % groups,
                (frame % 4) as u32,
            )
            .unwrap();
            core.signal_request(
                sig_j,
                (frame % 2) as u8,
                RequestFlags(RequestFlags::PED_CALL),
            )
            .unwrap();
        }
        core.step(SimDuration(8_000_000), &mut AcceptAll);
        let _ = core.output();
        remove_ended(&mut core);
        now_us = end;
    }
    ON.store(false, Ordering::SeqCst);
    assert!(core.output().stats.delivered > 500);
    COUNT.swap(0, Ordering::SeqCst)
}

/// The embedded mode (CONTRACT 12) driven by the mock host: only the step's own calls are
/// counted (the host's code allocates as it likes).
/// With `own_records`, the step takes over its own hand-back at every frame boundary (18.2:
/// the cache's hits). With `hostile`, every 100th frame two puts the host may make (18.12):
/// one on a standing vehicle's place, one 1 m ahead of the fastest vehicle with room ahead;
/// taken off again at the next frame. With `repeat` (CONTRACT 23.26: any order of calls the
/// interface allows), every 50th frame after the warm-up the records are taken over `repeat` more times in a
/// row with no `begin_frame` between (a host comparing), a third of them changed each time
/// so that they miss and are placed anew. With `held` (CONTRACT 23.19, 23.27 (e): the host's
/// writer), after every frame a third of the vehicles are given back by `relocate` at their
/// place at the frame's start (held back, across a lane's end and out of a box included).
/// With `own_sig` (CONTRACT 23.31), every junction's lights are the step's own: after every
/// frame the hand-back of the signals into the caller's buffer, and the full mode's calls
/// (a demand and a pedestrian's call each frame, "end now" every 37th, the box hold set and
/// released every 90th, a pre-emption every 113th).
#[allow(clippy::too_many_arguments)]
fn run_embedded(
    threads: usize,
    drive: host::Drive,
    own_records: bool,
    hostile: bool,
    repeat: u32,
    held: bool,
    own_both: (bool, bool),
) -> u64 {
    // (the lights the step's own, E18; the routes the step's own, E19)
    let (own_sig, own_routes) = own_both;
    use traffic_contract::embedded::{EmbeddedStep, Relocated};
    use traffic_contract::embedded::{Route, VehicleImport, VehicleKey};
    let mut g = grid(5, 4, 150.0, 2, &[(1, 1), (3, 2)], false);
    add_lots(&mut g.net, 2);
    let groups = g.net.seat_groups.len() as u32;
    let trips: Vec<TripSpec> = (0..3000u32)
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
    let day = host::HostDay {
        trips,
        created_s: (0..n).map(|k| k as f64 * 3.0).collect(),
        initial_free: vec![3; groups as usize],
        seat_events: (0..150u32)
            .map(|k| (k as f64 * 80.0, (k * 7) % groups, k % 4))
            .collect(),
    };
    let mut h = host::EmbHost::new(&g.net, day);
    h.own_routes = own_routes;
    let mut core = Core::new(
        Config {
            tick_s: 1.0,
            threads,
            max_vehicles: 4096,
            ..Config::default()
        },
        Rules::lane3(SignalKind::Pressure),
    );
    let all: Vec<u32> = (0..g.net.junctions.len() as u32).collect();
    if own_sig {
        core.set_own_signals(&all);
    }
    // E19 (23.32 (h)): the step's own routes, a record of 12.
    core.set_own_routes(if own_routes { 12 } else { 0 });
    core.build_embedded(&g.net, &h.lane_lengths());
    let mut sv: Vec<SignalView> = Vec::with_capacity(64);
    let mut own_js: Vec<u32> = Vec::new();
    if own_sig {
        core.own_signals(&mut sv);
        own_js.extend(sv.iter().map(|x| x.junction));
        assert_eq!(own_js.len(), 2);
    }
    let (mut fin, mut out) = (host::FrameIn::default(), host::FrameOut::default());
    out.route_hb.reserve(4096);
    let mut hb = Vec::with_capacity(4096);
    let mut imports = Vec::with_capacity(4096);
    let mut hb_start: Vec<traffic_contract::embedded::Handback> = Vec::with_capacity(4096);
    let mut recs = Vec::with_capacity(4096);
    let mut kept = 0u64;
    let mut why_held = 0u64;
    let mut warm = false;
    let mut hostile_on = false;
    let mut hostile_puts = 0;
    for frame in 0..1500u64 {
        if frame == 300 {
            warm = true;
        }
        let t = frame as f64 * 8.0;
        if hostile_on {
            ON.store(warm, Ordering::SeqCst);
            core.take_off(TripId(1_000_000));
            core.take_off(TripId(1_000_001));
            ON.store(false, Ordering::SeqCst);
            hostile_on = false;
        }
        hb.retain(|x: &traffic_contract::embedded::Handback| x.trip.0 < 1_000_000);
        if hostile && frame % 100 == 50 {
            let vehicle = h.trips()[0].vehicle;
            let len = vehicle.length_m;
            let lane_len = |p: Place| match p {
                Place::Road {
                    segment,
                    direction,
                    lane,
                    ..
                } => {
                    let node = traffic_core::net::Net::node_of(segment as usize, direction);
                    h.net.lanes[h.net.lane_of(node, lane) as usize].length
                }
                _ => 0.0,
            };
            let standing = hb
                .iter()
                .find(|x| matches!(x.place, Place::Road { .. }) && x.speed_m_s < 0.1);
            let fast = hb
                .iter()
                .filter(|x| match x.place {
                    Place::Road { offset_m, .. } => offset_m + 1.0 + len <= lane_len(x.place),
                    _ => false,
                })
                .max_by(|x, y| x.speed_m_s.total_cmp(&y.speed_m_s));
            if let (Some(st), Some(fa)) = (standing, fast) {
                let mut ahead = fa.place;
                if let Place::Road { offset_m, .. } = &mut ahead {
                    *offset_m += 1.0 + len;
                }
                let mk = |k: u32, place: Place| VehicleImport {
                    key: VehicleKey {
                        slot: 1_000_000 + k,
                        stamp: 1,
                    },
                    trip: TripId(1_000_000 + k),
                    vehicle,
                    place,
                    speed_m_s: 0.0,
                    route: Route::default(),
                    entering: true,
                };
                let puts = [mk(0, st.place), mk(1, ahead)];
                ON.store(warm, Ordering::SeqCst);
                for p in &puts {
                    let _ = core.put(p);
                }
                ON.store(false, Ordering::SeqCst);
                hostile_on = true;
                hostile_puts += 1;
            }
        }
        if own_records {
            imports.clear();
            for x in &hb {
                imports.push(h.import_of(x));
            }
            let c = core.clock();
            ON.store(warm, Ordering::SeqCst);
            core.take_over(c, &imports);
            if warm && frame % 50 == 25 {
                for r in 0..repeat {
                    for (k, x) in imports.iter_mut().enumerate() {
                        if k % 3 == 0 {
                            x.speed_m_s = if r % 2 == 0 {
                                x.speed_m_s + 0.01
                            } else {
                                (x.speed_m_s - 0.01).max(0.0)
                            };
                        }
                    }
                    core.take_over(c, &imports);
                }
            }
            ON.store(false, Ordering::SeqCst);
        }
        if held {
            hb_start.clear();
            hb_start.extend_from_slice(&hb);
        }
        h.frame_input(t, 8.0, &hb, &mut fin);
        host::run_frame(
            &mut core,
            &fin,
            drive,
            1_000_000,
            &mut h,
            &mut out,
            &mut |on| {
                if warm {
                    ON.store(on, Ordering::SeqCst);
                }
            },
        );
        out.reports.retain(|r| r.trip.0 < 1_000_000);
        h.on_reports(&out.reports);
        h.own_frame_end(&out.hb, &out.route_hb);
        std::mem::swap(&mut hb, &mut out.hb);
        // The host's live drives: `why` after a frame, for held trips and gone ones.
        ON.store(warm, Ordering::SeqCst);
        for x in hb.iter().step_by(7) {
            why_held += u64::from(core.why(x.trip).is_some_and(|w| w.held));
        }
        for t in (0..4000u32).step_by(97) {
            let _ = core.why(TripId(t));
        }
        ON.store(false, Ordering::SeqCst);
        if own_sig {
            ON.store(warm, Ordering::SeqCst);
            sv.clear();
            core.own_signals(&mut sv);
            for (k, &j) in own_js.iter().enumerate() {
                let g = ((frame as usize + k) % 2) as u8;
                let _ = core.own_signal_request(j, g, RequestFlags(RequestFlags::DEMAND));
                let _ = core.own_signal_request(j, 1 - g, RequestFlags(RequestFlags::PED_CALL));
                if frame % 37 == 0 {
                    let _ = core.own_signal_end_now(j, g);
                }
                if frame % 113 == 0 {
                    let _ = core.own_signal_request(j, g, RequestFlags(RequestFlags::PREEMPT));
                }
                if frame % 90 == 0 {
                    let _ = core.own_box_hold(j, true);
                } else if frame % 90 == 3 {
                    let _ = core.own_box_hold(j, false);
                }
            }
            ON.store(false, Ordering::SeqCst);
        }
        if held && frame > 0 {
            recs.clear();
            for x in hb.iter().step_by(3) {
                if let Ok(j) = hb_start.binary_search_by_key(&x.trip.0, |y| y.trip.0) {
                    recs.push(h.import_of(&hb_start[j]));
                }
            }
            ON.store(warm, Ordering::SeqCst);
            for r in &recs {
                if let Ok(Relocated::Kept) = core.relocate(r) {
                    kept += 1;
                }
            }
            hb.clear();
            core.handback(&mut hb);
            ON.store(false, Ordering::SeqCst);
        }
    }
    ON.store(false, Ordering::SeqCst);
    assert!(why_held > 1000, "why held {why_held}");
    assert!(core.emb_stats().reached > 500);
    assert!(!own_records || core.emb_stats().cache_hits > 100_000);
    assert!(!hostile || (hostile_puts > 10 && core.emb_stats().puts_overlapping > 10));
    assert!(!held || kept > 10_000, "kept {kept}");
    assert!(!own_routes || core.emb_stats().own_plans > 1000);
    assert!(!own_sig || sv.len() == 2);
    COUNT.swap(0, Ordering::SeqCst)
}

#[test]
fn no_allocation_in_steady_state() {
    // `slots.push` above is the test's own and is pre-sized.
    TRACE.store(
        std::env::var("NO_ALLOC_TRACE").is_ok_and(|v| v == "1"),
        Ordering::SeqCst,
    );
    let t0 = std::time::Instant::now();
    let mut lines = Vec::new();
    for (name, make) in [
        ("standin", Rules::standin as fn() -> Rules),
        ("actuated", || Rules::lane3(SignalKind::Actuated)),
        ("pressure", || Rules::lane3(SignalKind::Pressure)),
        ("tables", || Rules::lane3_tables(SignalKind::Actuated)),
    ] {
        let one = run(1, make());
        let four = run(4, make());
        lines.push((name, one, four));
    }
    for (name, drive, own, hostile, repeat, held, own_both) in [
        (
            "embedded, whole ticks",
            host::Drive::Ticks,
            false,
            false,
            0,
            false,
            (false, false),
        ),
        (
            "embedded, three phases",
            host::Drive::Phases {
                each_tick: true,
                between: true,
            },
            false,
            false,
            0,
            false,
            (false, false),
        ),
        (
            "embedded, whole ticks, own records taken over every frame",
            host::Drive::Ticks,
            true,
            false,
            0,
            false,
            (false, false),
        ),
        (
            "embedded, whole ticks, own records taken over 150 more times in a row every 50 frames (23.26)",
            host::Drive::Ticks,
            true,
            false,
            150,
            false,
            (false, false),
        ),
        (
            "embedded, whole ticks, hostile puts every 100 frames (18.12)",
            host::Drive::Ticks,
            false,
            true,
            0,
            false,
            (false, false),
        ),
        (
            "embedded, whole ticks, a third held at their place by relocate every frame (23.19, 23.27)",
            host::Drive::Ticks,
            false,
            false,
            0,
            true,
            (false, false),
        ),
        (
            "embedded, whole ticks, every junction's lights the step's own, with the full mode's calls (23.31)",
            host::Drive::Ticks,
            false,
            false,
            0,
            false,
            (true, false),
        ),
        (
            "embedded, whole ticks, the step's own routes (E19, 23.32)",
            host::Drive::Ticks,
            false,
            false,
            0,
            false,
            (false, true),
        ),
        (
            "embedded, whole ticks, own routes and lights, own records taken over and a third held by relocate every frame (E18, E19)",
            host::Drive::Ticks,
            true,
            false,
            0,
            true,
            (true, true),
        ),
    ] {
        let one = run_embedded(1, drive, own, hostile, repeat, held, own_both);
        let four = run_embedded(4, drive, own, hostile, repeat, held, own_both);
        lines.push((name, one, four));
    }
    for (name, one, four) in &lines {
        println!("{name}: allocations after warm-up: 1 thread {one}, 4 threads {four}");
    }
    println!("the test's run: {:.1} s", t0.elapsed().as_secs_f64());
    for t in TRACES.lock().unwrap().iter() {
        println!("COUNTED ALLOCATION {t}");
    }
    assert!(lines.iter().all(|&(_, a, b)| a == 0 && b == 0));
}
