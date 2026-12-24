//! Live-Game Blocker #2 (E16): multi-day 32-bit stability, `TripId` recycling,
//! bounded heap growth under high-occupancy churn, long-session clock precision
//! past `2^24` and `2^32` ticks, and zero-allocation invariant under churn.
mod common;

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::Mutex;

use common::*;
use traffic_contract::embedded::{
    ApproachLight, Clock, EmbeddedStep, Handback, LaneLengths, Route, RouteUpdate, Stop,
    VehicleImport, VehicleKey, VehicleSpeed,
};
use traffic_contract::*;
use traffic_core::net::{Net, NetParams, TurnKind};
use traffic_core::rules::{Rules, SignalKind};
use traffic_core::{Config, Core, StepParams};

struct Counting;
static COUNT: AtomicU64 = AtomicU64::new(0);
static ON: AtomicBool = AtomicBool::new(false);
static TRACE: AtomicBool = AtomicBool::new(false);
static TRACES: Mutex<Vec<String>> = Mutex::new(Vec::new());
/// Serializes tests in this binary so `no_alloc_under_steady_trip_id_churn` never
/// observes allocations from sibling test threads.
static SERIAL: Mutex<()> = Mutex::new(());

thread_local! {
    static IN_TRACE: Cell<bool> = const { Cell::new(false) };
}

fn counted() {
    COUNT.fetch_add(1, Ordering::Relaxed);
    if TRACE.load(Ordering::Relaxed) && !IN_TRACE.with(|t| t.replace(true)) {
        let t = std::thread::current();
        let s = format!(
            "thread {:?} ({:?}):\n{}",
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

fn car_type(id: u32) -> VehicleType {
    VehicleType {
        id: VehicleTypeId(id),
        length_m: 5.0,
        front_m: 2.5,
        acceleration_m_s2: 1.5,
        braking_m_s2: 2.5,
        top_speed_m_s: 12.0,
    }
}

fn lane_place(net: &Net, lane: u32, s: f32) -> Place {
    let node = net.lanes[lane as usize].node;
    Place::Road {
        segment: net.node_segment[node as usize],
        direction: if node.is_multiple_of(2) {
            Direction::AToB
        } else {
            Direction::BToA
        },
        lane: net.lanes[lane as usize].lane_no,
        offset_m: s,
    }
}

fn route_of(segs: &[u32], stop: Option<Stop>) -> Route {
    let mut r = Route {
        stop,
        ..Route::default()
    };
    for (k, &s) in segs.iter().take(r.next.len()).enumerate() {
        r.next[k] = s;
    }
    r.len = segs.len().min(r.next.len()) as u8;
    r
}

/// Builds a 3-segment route continuing out of road `lane` (avoiding U-turns where possible).
fn sample_route(net: &Net, lane: u32, stop_on_cur: bool) -> Route {
    let mut segs = [0u32; 4];
    let mut n = 0usize;
    let mut cur_lane = lane;
    let start_node = net.lanes[lane as usize].node;
    let stop = if stop_on_cur {
        let len = net.lanes[lane as usize].length;
        Some(Stop {
            segment: net.node_segment[start_node as usize],
            direction: if start_node.is_multiple_of(2) {
                Direction::AToB
            } else {
                Direction::BToA
            },
            offset_m: (len - 8.0).max(6.0),
            road_types: u64::MAX,
            reach_before_m: traffic_contract::embedded::STOP_REACH_PRESENT,
            either_direction: false,
        })
    } else {
        None
    };
    for _ in 0..4 {
        let movs = net.movements_of_lane(cur_lane);
        let chosen = movs
            .iter()
            .copied()
            .find(|&m| net.movements[m as usize].kind == TurnKind::Straight)
            .or_else(|| movs.first().copied());
        let Some(m) = chosen else { break };
        let to = net.movements[m as usize].to_lane;
        let tn = net.lanes[to as usize].node;
        segs[n] = net.node_segment[tn as usize];
        n += 1;
        cur_lane = to;
    }
    route_of(&segs[..n], stop)
}

fn all_sig_lights(net_spec: &Network, net: &Net, phase: u64) -> Vec<ApproachLight> {
    let mut out = Vec::new();
    let green_g = ((phase / 4) % 2) as u8;
    let in_phase = phase % 4;
    let (main_l, main_t, cross_t) = match in_phase {
        0 => (Light::Green, 24.0, 34.0),
        1 => (Light::Green, 16.0, 26.0),
        2 => (Light::Green, 8.0, 18.0),
        _ => (Light::Yellow, 6.0, 10.0),
    };
    for (jx, j) in net_spec.junctions.iter().enumerate() {
        if j.signal.is_none() {
            continue;
        }
        for (ai, app) in j.approaches.iter().enumerate() {
            let dir = match app.end {
                SegmentEnd::B => Direction::AToB,
                SegmentEnd::A => Direction::BToA,
            };
            let node = app.segment.0 as usize * 2 + dir.index();
            let g = net.node_group[node];
            let (light, timer_s) = if g == green_g {
                (main_l, main_t)
            } else {
                (Light::Red, cross_t)
            };
            out.push(ApproachLight {
                junction: jx as u32,
                approach: ai as u32,
                light,
                timer_s,
            });
        }
    }
    out
}

/// 1. High-occupancy churn across 50,000+ cumulative spawns/despawns:
///    heap capacity stays bit-identical, zero slot leaks, zero `emb.exempt` leaks,
///    and all core invariants hold throughout.
#[test]
fn high_occupancy_churn_bounded_heap_and_slot_reuse() {
    let _guard = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    let g = grid(
        6,
        5,
        140.0,
        2,
        &[(1, 1), (2, 2), (3, 1), (4, 2), (2, 3), (4, 3)],
        false,
    );
    let net = Net::build(&g.net, &NetParams::default());
    let max_veh = 2048usize;
    let mut core = Core::new(
        Config {
            tick_s: 2.0,
            threads: 1,
            max_vehicles: max_veh,
            ..Config::default()
        },
        Rules::lane3(SignalKind::Actuated),
    );
    core.build_embedded(&g.net, &LaneLengths::default());

    let road_lanes: Vec<u32> = (0..net.lanes.len() as u32)
        .filter(|&l| !net.lanes[l as usize].is_box() && net.lanes[l as usize].length >= 60.0)
        .collect();
    let routes: Vec<Route> = road_lanes
        .iter()
        .enumerate()
        .map(|(k, &l)| sample_route(&net, l, k % 5 == 0))
        .collect();

    let base_heap = core.dynamic_heap_bytes();
    core.take_over(Clock::default(), &[]);

    let mut active_trips: Vec<TripId> = Vec::with_capacity(max_veh);
    let mut stamp = 1u32;
    let mut total_spawns = 0usize;
    let mut hb: Vec<Handback> = Vec::with_capacity(max_veh);
    let mut to_remove: Vec<TripId> = Vec::with_capacity(256);

    // Seed high occupancy (~1,024 active vehicles).
    let lights0 = all_sig_lights(&g.net, &net, 0);
    core.begin_frame(&lights0, &[]);
    for k in 0..1024usize {
        let li = k % road_lanes.len();
        let lane = road_lanes[li];
        let slot_in_lane = (k / road_lanes.len()) as f32;
        let off = 8.0 + slot_in_lane * 10.0;
        let trip = TripId(10_000 + k as u32);
        let imp = VehicleImport {
            key: VehicleKey {
                slot: k as u32,
                stamp,
            },
            trip,
            vehicle: car_type((k % 8) as u32 + 1),
            place: lane_place(&net, lane, off),
            speed_m_s: 3.0,
            route: routes[li],
            entering: false,
        };
        if core.put(&imp).is_ok() {
            active_trips.push(trip);
            total_spawns += 1;
        }
    }
    assert!(active_trips.len() >= 1000);
    core.advance(SimDuration::from_secs_f64(8.0));
    assert_eq!(core.dynamic_heap_bytes(), base_heap);
    core.check_invariants().unwrap();

    // 250 frames × ~200 churn ops/frame = ~50,000+ cumulative spawns on 2,048 slots.
    let mut tid_cursor = 0u32;
    for frame in 1..=250u64 {
        let lights = all_sig_lights(&g.net, &net, frame);
        core.begin_frame(&lights, &[]);

        // Remove 200 live trips in batch (`take_off_many`) + 10 individually (`take_off`).
        to_remove.clear();
        let batch = 200.min(active_trips.len());
        for _ in 0..batch {
            to_remove.push(active_trips.swap_remove(0));
        }
        core.take_off_many(&to_remove);
        for _ in 0..10.min(active_trips.len()) {
            let t = active_trips.swap_remove(0);
            core.take_off(t);
        }

        // Re-spawn 210 trips, intentionally recycling a tight pool of TripIds (0..1600)
        // including intentional overlapping puts every 25th spawn to exercise `emb.exempt`.
        stamp = stamp.wrapping_add(1);
        for j in 0..210usize {
            let tid = TripId(tid_cursor % 1600);
            tid_cursor = tid_cursor.wrapping_add(1);
            let li = (frame as usize * 37 + j * 13) % road_lanes.len();
            let lane = road_lanes[li];
            let off = if j % 25 == 0 {
                // Intentional overlap at same offset to mark `EMB_HOST_OVERLAP`.
                12.0
            } else {
                10.0 + ((j * 7) % 85) as f32
            };
            let imp = VehicleImport {
                key: VehicleKey { slot: tid.0, stamp },
                trip: tid,
                vehicle: car_type((j % 16) as u32 + 1),
                place: lane_place(&net, lane, off),
                speed_m_s: if j % 3 == 0 { 0.0 } else { 4.0 },
                route: routes[li],
                entering: false,
            };
            if core.put(&imp).is_ok() {
                active_trips.push(tid);
                total_spawns += 1;
                if j % 40 == 0 {
                    let alt = sample_route(&net, lane, j % 80 == 0);
                    core.set_route(tid, &alt);
                }
                if j % 90 == 0 {
                    core.set_host_moved(tid);
                }
            }
        }

        // Exercise `relocate` on a few existing vehicles.
        hb.clear();
        core.handback(&mut hb);
        for h in hb.iter().take(5) {
            let imp = VehicleImport {
                key: h.key,
                trip: h.trip,
                vehicle: car_type(1),
                place: h.place,
                speed_m_s: h.speed_m_s,
                route: routes[0],
                entering: false,
            };
            let _ = core.relocate(&imp);
        }

        core.advance(SimDuration::from_secs_f64(8.0));

        // Remove any trips that arrived so our mirror stays accurate.
        for r in core.reports() {
            if matches!(r.kind, traffic_contract::embedded::ReportKind::ReachedStop) {
                if let Some(pos) = active_trips.iter().position(|&t| t == r.trip) {
                    active_trips.swap_remove(pos);
                }
            }
        }

        if frame % 50 == 0 {
            let (live, free) = core.emb_slot_counts();
            assert_eq!(live + free, max_veh, "slot leak at frame {frame}");
            assert_eq!(
                core.dynamic_heap_bytes(),
                base_heap,
                "heap grew at frame {frame}"
            );
            core.check_invariants()
                .unwrap_or_else(|e| panic!("invariant failed at frame {frame}: {e}"));
        }
    }

    assert!(
        total_spawns > 45_000,
        "expected > 45k cumulative spawns, got {total_spawns}"
    );
    assert_eq!(core.dynamic_heap_bytes(), base_heap);

    // Tear down every remaining vehicle and verify zero leaked slots & zero `emb.exempt`.
    core.emb_build_output();
    let remaining: Vec<TripId> = core
        .output()
        .vehicles
        .iter()
        .filter(|v| v.state != VehicleState::Free && v.state != VehicleState::Ended)
        .map(|v| v.trip)
        .collect();
    core.take_off_many(&remaining);
    let (live, free) = core.emb_slot_counts();
    assert_eq!(live, 0, "live slots remain after removing all trips");
    assert_eq!(free, max_veh, "free_slots missing entries after teardown");
    assert_eq!(
        core.emb_exempt_count(),
        0,
        "emb.exempt leaked after removing overlapping vehicles"
    );
    core.check_invariants().unwrap();
}

/// 2. `TripId` recycling: removing a trip mid-box, while standing-released (`STOOD_GREEN | RELEASED`),
///    while `EMB_HOST_MOVED` + `EMB_HOST_OVERLAP` + `EMB_EXIT_TABLE`, via stop arrival, and via
///    `take_over` drops — then re-inserting the exact same `TripId` leaks zero stale state.
#[test]
fn trip_id_recycling_no_stale_state_leakage() {
    let _guard = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    let g = grid(3, 3, 120.0, 2, &[(1, 1)], false);
    let net = Net::build(&g.net, &NetParams::default());
    let j_sig = 4u32; // (1, 1)

    // Pick a straight movement and a left movement at `j_sig` on group 0, plus a cross approach on group 1.
    let mut m_left = u32::MAX;
    let mut m_opp = u32::MAX;
    let mut m_cross = u32::MAX;
    for m in 0..net.movements.len() as u32 {
        let mv = net.movements[m as usize];
        if mv.junction != j_sig {
            continue;
        }
        let g_of = net.node_group[net.lanes[mv.from_lane as usize].node as usize];
        if g_of == 0 && mv.kind == TurnKind::Left && m_left == u32::MAX {
            m_left = m;
        } else if g_of == 1 && mv.kind == TurnKind::Straight && m_cross == u32::MAX {
            m_cross = m;
        }
    }
    for &c in net.conflicts_of(m_left) {
        let mv = net.movements[c as usize];
        let g_of = net.node_group[net.lanes[mv.from_lane as usize].node as usize];
        if g_of == 0 && mv.kind == TurnKind::Straight {
            m_opp = c;
            break;
        }
    }
    assert_ne!(m_left, u32::MAX);
    assert_ne!(m_opp, u32::MAX);
    assert_ne!(m_cross, u32::MAX);

    let ml = net.movements[m_left as usize];
    let mo = net.movements[m_opp as usize];
    let mc = net.movements[m_cross as usize];
    let left_to_seg = net.node_segment[net.lanes[ml.to_lane as usize].node as usize];
    let opp_to_seg = net.node_segment[net.lanes[mo.to_lane as usize].node as usize];
    let cross_to_seg = net.node_segment[net.lanes[mc.to_lane as usize].node as usize];

    let sig_l = |g0: Light, t0: f32, g1: Light, t1: f32| -> Vec<ApproachLight> {
        let j = &g.net.junctions[j_sig as usize];
        j.approaches
            .iter()
            .enumerate()
            .map(|(ai, app)| {
                let dir = match app.end {
                    SegmentEnd::B => Direction::AToB,
                    SegmentEnd::A => Direction::BToA,
                };
                let node = app.segment.0 as usize * 2 + dir.index();
                let (light, timer_s) = if net.node_group[node] == 0 {
                    (g0, t0)
                } else {
                    (g1, t1)
                };
                ApproachLight {
                    junction: j_sig,
                    approach: ai as u32,
                    light,
                    timer_s,
                }
            })
            .collect()
    };

    let mut core = Core::with_params(
        Config {
            tick_s: 2.0,
            threads: 1,
            max_vehicles: 32,
            ..Config::default()
        },
        StepParams {
            left_release: true,
            left_green_end: false,
            ..StepParams::default()
        },
        Rules::lane3(SignalKind::Actuated),
    );
    core.build_embedded(&g.net, &LaneLengths::default());

    let recycled = TripId(42);
    let l_left_len = net.lanes[ml.from_lane as usize].length;
    let l_cross_len = net.lanes[mc.from_lane as usize].length;

    // --- Case A: Remove while standing-released (`STOOD_GREEN | STOOD_AT_LINE | RELEASED`)
    //     and mid-box, then re-insert the exact same `TripId(42)` on a RED cross approach.
    core.take_over(
        Clock::default(),
        &[
            VehicleImport {
                key: VehicleKey { slot: 1, stamp: 1 },
                trip: recycled,
                vehicle: car_type(1),
                place: lane_place(&net, ml.from_lane, l_left_len - 3.5),
                speed_m_s: 0.0,
                route: route_of(&[left_to_seg], None),
                entering: false,
            },
            VehicleImport {
                key: VehicleKey { slot: 2, stamp: 1 },
                trip: TripId(99),
                vehicle: car_type(1),
                place: Place::Box {
                    junction: j_sig,
                    turn: mo.turn,
                    offset_m: 1.0,
                },
                speed_m_s: 2.0,
                route: route_of(&[opp_to_seg], None),
                entering: false,
            },
        ],
    );
    // Stand during Green while host-moved blocker 99 holds `m_opp` inside `j_sig`'s box,
    // so `recycled` stands through green (`STOOD_GREEN | STOOD_AT_LINE`).
    assert!(core.set_host_moved(TripId(99)));
    core.begin_frame(&sig_l(Light::Green, 10.0, Light::Red, 30.0), &[]);
    core.advance(SimDuration::from_secs_f64(6.0));
    assert!(
        core.emb_history(recycled).unwrap().2,
        "expected STOOD_GREEN set before release"
    );
    // Yellow: remove blocker 99 so `recycled` is released and enters `j_sig`'s box.
    core.take_off(TripId(99));
    core.begin_frame(&sig_l(Light::Yellow, 20.0, Light::Red, 26.0), &[]);
    core.advance(SimDuration::from_secs_f64(6.0));
    core.check_invariants().unwrap();
    let mut hb_mid = Vec::new();
    core.handback(&mut hb_mid);
    assert!(
        hb_mid.iter().any(|h| h.trip == recycled
            && (h.released || matches!(h.place, Place::Box { junction, .. } if junction == j_sig))),
        "expected recycled trip to be released/in-box before mid-box removal: {hb_mid:?}"
    );

    // Remove `recycled` mid-box / while released.
    core.take_off(recycled);
    core.check_invariants().unwrap();
    assert_eq!(core.emb_slot_counts().0, 0);

    // Same frame: re-insert exact same `TripId(42)` at a RED cross approach!
    // Must NOT inherit `STOOD_GREEN`, `RELEASED`, `prev_lane`, `rear_mov`, or grants.
    core.put(&VehicleImport {
        key: VehicleKey { slot: 1, stamp: 2 },
        trip: recycled,
        vehicle: car_type(1),
        place: lane_place(&net, mc.from_lane, l_cross_len - 3.5),
        speed_m_s: 0.0,
        route: route_of(&[cross_to_seg], None),
        entering: false,
    })
    .unwrap();
    let hist = core.emb_history(recycled).unwrap();
    assert_eq!(hist.0, 0.0, "stale stand_s leaked into recycled TripId");
    assert_eq!(hist.1, 0, "stale ncommit leaked into recycled TripId");
    assert!(!hist.2, "stale STOOD_GREEN leaked into recycled TripId");

    // Advance on Yellow/All-Red for group 0 (Red for group 1): recycled TripId(42) must stay stopped!
    core.begin_frame(&sig_l(Light::Yellow, 10.0, Light::Red, 16.0), &[]);
    core.advance(SimDuration::from_secs_f64(6.0));
    let mut hb = Vec::new();
    core.handback(&mut hb);
    assert_eq!(hb.len(), 1);
    assert_eq!(hb[0].trip, recycled);
    assert!(
        matches!(hb[0].place, Place::Road { .. }),
        "recycled TripId(42) crossed red using stale RELEASED state: {:?}",
        hb[0].place
    );
    core.check_invariants().unwrap();

    // --- Case B: `EMB_HOST_MOVED` + `EMB_HOST_OVERLAP` + `EMB_EXIT_TABLE` removed and recycled.
    let overlap_trip = TripId(43);
    core.put(&VehicleImport {
        key: VehicleKey { slot: 2, stamp: 2 },
        trip: overlap_trip,
        vehicle: car_type(1),
        place: lane_place(&net, mc.from_lane, l_cross_len - 3.5), // overlaps TripId(42)!
        speed_m_s: 0.0,
        route: route_of(&[cross_to_seg], None),
        entering: false,
    })
    .unwrap();
    core.begin_frame(&sig_l(Light::Red, 20.0, Light::Red, 20.0), &[]);
    assert!(core.emb_overlap_exempt(overlap_trip));
    assert!(core.emb_exempt_count() >= 1);
    assert!(core.set_host_moved(overlap_trip));
    assert!(core.set_exit_lanes(recycled, &[Some(0)]).is_ok());

    // Remove both -> `emb.exempt` MUST drop back to 0!
    core.take_off_many(&[recycled, overlap_trip]);
    assert_eq!(
        core.emb_exempt_count(),
        0,
        "emb.exempt leaked after take_off_many of overlapping/host-moved trips"
    );

    // Re-insert `overlap_trip` (was `EMB_HOST_MOVED` + `EMB_HOST_OVERLAP`) on a clear green road.
    core.put(&VehicleImport {
        key: VehicleKey { slot: 2, stamp: 3 },
        trip: overlap_trip,
        vehicle: car_type(1),
        place: lane_place(&net, mc.from_lane, 15.0),
        speed_m_s: 4.0,
        route: route_of(&[cross_to_seg], None),
        entering: false,
    })
    .unwrap();
    core.begin_frame(&sig_l(Light::Red, 20.0, Light::Green, 20.0), &[]);
    core.advance(SimDuration::from_secs_f64(4.0));
    hb.clear();
    core.handback(&mut hb);
    assert_eq!(
        hb.len(),
        1,
        "recycled TripId inherited EMB_HOST_MOVED and was omitted from handback"
    );
    assert_eq!(hb[0].trip, overlap_trip);
    assert!(!core.emb_overlap_exempt(overlap_trip));
    assert_eq!(core.emb_exempt_count(), 0);
    if let Place::Road { offset_m, .. } = hb[0].place {
        assert!(
            offset_m > 25.0,
            "recycled TripId did not move (offset_m={offset_m})"
        );
    } else {
        panic!("expected road place, got {:?}", hb[0].place);
    }

    // --- Case C: Overlapping vehicle arrives at stop (`emb_arrive` -> `end_vehicle`)
    //     and overlapping vehicle dropped by `take_over` -> `emb.exempt` returns to 0!
    core.take_off(overlap_trip);
    let seg_c = net.node_segment[net.lanes[mc.from_lane as usize].node as usize];
    let dir_c = if net.lanes[mc.from_lane as usize].node.is_multiple_of(2) {
        Direction::AToB
    } else {
        Direction::BToA
    };
    let near_stop = Some(Stop {
        segment: seg_c,
        direction: dir_c,
        offset_m: 30.0,
        road_types: u64::MAX,
        reach_before_m: traffic_contract::embedded::STOP_REACH_PRESENT,
        either_direction: false,
    });
    for (k, tid) in [(1u32, TripId(u32::MAX - 1)), (2u32, TripId(u32::MAX))] {
        core.put(&VehicleImport {
            key: VehicleKey { slot: k, stamp: 4 },
            trip: tid,
            vehicle: car_type(1),
            place: lane_place(&net, mc.from_lane, 28.0),
            speed_m_s: 4.0,
            route: route_of(&[cross_to_seg], near_stop),
            entering: false,
        })
        .unwrap();
    }
    core.begin_frame(&sig_l(Light::Red, 20.0, Light::Green, 20.0), &[]);
    assert!(core.emb_exempt_count() >= 1);
    core.advance(SimDuration::from_secs_f64(8.0));
    // Drop any remaining via empty `take_over` (tests both arrival and `emb_take_all`).
    core.take_over(core.clock(), &[]);
    assert_eq!(
        core.emb_exempt_count(),
        0,
        "emb.exempt leaked after arrival / take_over"
    );
    assert_eq!(core.emb_slot_counts(), (0, 32));
    core.check_invariants().unwrap();
}

/// 3. Long-session clock & precision past `2^24` ticks (All-Way Stop FIFO via `Request::key: f64`)
///    and past `2^32` ticks (Yield FIFO via relative `standing_key`), plus three-phase stepping
///    with default `win_last == u64::MAX`.
#[test]
fn long_session_clock_and_precision_past_10m_ticks() {
    let _guard = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    // --- Part A: All-Way Stop FIFO at tick 20,000,000 (> 2^24 = 16,777,216, ~463 game-days at 2 s).
    let g_aws = grid(3, 3, 120.0, 1, &[], true);
    let net_aws = Net::build(&g_aws.net, &NetParams::default());
    let j_mid = 4u32;
    let mut mov_a = u32::MAX;
    let mut mov_b = u32::MAX;
    let mut mov_blk = u32::MAX;
    for m in 0..net_aws.movements.len() as u32 {
        let mv = net_aws.movements[m as usize];
        if mv.junction != j_mid || mv.kind != TurnKind::Straight {
            continue;
        }
        if mov_a == u32::MAX {
            mov_a = m;
        } else if net_aws.conflicts_of(mov_a).contains(&m) {
            mov_b = m;
            break;
        }
    }
    for m in 0..net_aws.movements.len() as u32 {
        if net_aws.movements[m as usize].junction == j_mid
            && net_aws.conflicts_of(mov_a).contains(&m)
            && net_aws.conflicts_of(mov_b).contains(&m)
        {
            mov_blk = m;
            break;
        }
    }
    assert_ne!(mov_a, u32::MAX);
    assert_ne!(mov_b, u32::MAX);
    assert_ne!(mov_blk, u32::MAX);
    let ma = net_aws.movements[mov_a as usize];
    let mb = net_aws.movements[mov_b as usize];
    let mk = net_aws.movements[mov_blk as usize];
    let seg_a = net_aws.node_segment[net_aws.lanes[ma.to_lane as usize].node as usize];
    let seg_b = net_aws.node_segment[net_aws.lanes[mb.to_lane as usize].node as usize];
    let seg_k = net_aws.node_segment[net_aws.lanes[mk.to_lane as usize].node as usize];
    let len_a = net_aws.lanes[ma.from_lane as usize].length;
    let len_b = net_aws.lanes[mb.from_lane as usize].length;

    let mut core = Core::new(
        Config {
            tick_s: 2.0,
            threads: 1,
            max_vehicles: 32,
            ..Config::default()
        },
        Rules::lane3(SignalKind::Actuated),
    );
    core.build_embedded(&g_aws.net, &LaneLengths::default());

    // Start at tick 20,000,000 (40,000,000 s = 463 game-days; `20_000_000` and `20_000_001`
    // collide in `f32`, so `Request::key` MUST be `f64`).
    let start_tick = 20_000_000u64;
    let start_clock = Clock {
        now: SimTime(start_tick * 2_000_000),
        carry: SimDuration(0),
    };
    // Place a host-moved blocker conflicting with BOTH `mov_a` and `mov_b` so A and B
    // stand at their lines on consecutive ticks (20_000_000 vs 20_000_001).
    core.take_over(
        start_clock,
        &[
            // Trip 900 (higher TripId) stops FIRST on tick 20,000,000.
            VehicleImport {
                key: VehicleKey { slot: 1, stamp: 1 },
                trip: TripId(900),
                vehicle: car_type(1),
                place: lane_place(&net_aws, ma.from_lane, len_a - 3.5),
                speed_m_s: 0.0,
                route: route_of(&[seg_a], None),
                entering: false,
            },
            // Host-moved blocker in box of `mov_blk` holding conflicts with BOTH A and B.
            VehicleImport {
                key: VehicleKey { slot: 3, stamp: 1 },
                trip: TripId(50),
                vehicle: car_type(1),
                place: Place::Box {
                    junction: j_mid,
                    turn: mk.turn,
                    offset_m: 1.0,
                },
                speed_m_s: 0.0,
                route: route_of(&[seg_k], None),
                entering: false,
            },
        ],
    );
    assert!(core.set_host_moved(TripId(50)));
    assert_eq!(core.ticks, start_tick);
    core.begin_frame(&[], &[]);
    // Advance 1 tick (2 s) without calling `frame_ticks_left` via three-phase API:
    // also verifies that `win_last == u64::MAX` does not overflow.
    core.tick_decide();
    core.tick_move();
    let t1 = core.tick_commit();
    assert_eq!(t1, start_tick + 1);

    // On tick 20,000,001, insert Trip 100 (LOWER TripId!) at the conflicting All-Way Stop line.
    core.put(&VehicleImport {
        key: VehicleKey { slot: 2, stamp: 1 },
        trip: TripId(100),
        vehicle: car_type(1),
        place: lane_place(&net_aws, mb.from_lane, len_b - 3.5),
        speed_m_s: 0.0,
        route: route_of(&[seg_b], None),
        entering: false,
    })
    .unwrap();
    core.begin_frame(&[], &[]);
    core.advance(SimDuration::from_secs_f64(2.0));
    // Verify BOTH 900 and 100 are still waiting on road before blocker is removed.
    let mut hb = Vec::new();
    core.handback(&mut hb);
    assert!(hb
        .iter()
        .all(|h| !h.released && matches!(h.place, Place::Road { .. })));

    // Remove blocker and let the All-Way Stop grant ONE of {900, 100}: MUST be 900 (stopped 1 tick earlier)!
    core.take_off(TripId(50));
    core.begin_frame(&[], &[]);
    core.advance(SimDuration::from_secs_f64(2.0));
    hb.clear();
    core.handback(&mut hb);
    let h900 = hb.iter().find(|h| h.trip == TripId(900)).unwrap();
    let h100 = hb.iter().find(|h| h.trip == TripId(100)).unwrap();
    let went_900 = h900.released || matches!(h900.place, Place::Box { .. });
    let went_100 = h100.released || matches!(h100.place, Place::Box { .. });
    assert!(
        went_900 && !went_100,
        "All-Way Stop FIFO failed past 2^24 ticks: h900={h900:?}, h100={h100:?}"
    );
    core.check_invariants().unwrap();

    // --- Part B: Yield `standing_first` FIFO past `u32::MAX` ticks (4.29e9 ticks).
    let mut g_yld = grid(3, 3, 120.0, 1, &[], false);
    for app in &mut g_yld.net.junctions[j_mid as usize].approaches {
        app.control = Control::Yield;
    }
    let net_yld = Net::build(&g_yld.net, &NetParams::default());
    let mut core_y = Core::new(
        Config {
            tick_s: 2.0,
            threads: 1,
            max_vehicles: 32,
            ..Config::default()
        },
        Rules::lane3(SignalKind::Actuated),
    );
    core_y.build_embedded(&g_yld.net, &LaneLengths::default());
    let big_tick = u64::from(u32::MAX) + 10_000;
    core_y.take_over(
        Clock {
            now: SimTime(big_tick * 2_000_000),
            carry: SimDuration(0),
        },
        &[
            VehicleImport {
                key: VehicleKey { slot: 1, stamp: 1 },
                trip: TripId(900),
                vehicle: car_type(1),
                place: lane_place(&net_yld, ma.from_lane, len_a - 3.5),
                speed_m_s: 0.0,
                route: route_of(&[seg_a], None),
                entering: false,
            },
            VehicleImport {
                key: VehicleKey { slot: 3, stamp: 1 },
                trip: TripId(50),
                vehicle: car_type(1),
                place: Place::Box {
                    junction: j_mid,
                    turn: mk.turn,
                    offset_m: 1.0,
                },
                speed_m_s: 0.0,
                route: route_of(&[seg_k], None),
                entering: false,
            },
        ],
    );
    assert!(core_y.set_host_moved(TripId(50)));
    core_y.begin_frame(&[], &[]);
    core_y.advance(SimDuration::from_secs_f64(2.0));
    core_y
        .put(&VehicleImport {
            key: VehicleKey { slot: 2, stamp: 1 },
            trip: TripId(100),
            vehicle: car_type(1),
            place: lane_place(&net_yld, mb.from_lane, len_b - 3.5),
            speed_m_s: 0.0,
            route: route_of(&[seg_b], None),
            entering: false,
        })
        .unwrap();
    core_y.begin_frame(&[], &[]);
    core_y.advance(SimDuration::from_secs_f64(2.0));
    hb.clear();
    core_y.handback(&mut hb);
    assert!(hb
        .iter()
        .all(|h| !h.released && matches!(h.place, Place::Road { .. })));

    core_y.take_off(TripId(50));
    core_y.begin_frame(&[], &[]);
    core_y.advance(SimDuration::from_secs_f64(2.0));
    hb.clear();
    core_y.handback(&mut hb);
    let y900 = hb.iter().find(|h| h.trip == TripId(900)).unwrap();
    let y100 = hb.iter().find(|h| h.trip == TripId(100)).unwrap();
    let y_went_900 = y900.released || matches!(y900.place, Place::Box { .. });
    let y_went_100 = y100.released || matches!(y100.place, Place::Box { .. });
    assert!(
        y_went_900 && !y_went_100,
        "Yield standing_first FIFO failed past u32::MAX ticks: y900={y900:?}, y100={y100:?}"
    );
    core_y.check_invariants().unwrap();
}

/// 4. Zero-allocation invariant (CONTRACT 23.26) under steady-state `TripId` churn
///    (`take_off_many` + `put` + `set_route` + `relocate` + `advance` + `handback` + `speeds`)
///    on both 1 thread and 4 threads.
#[test]
fn no_alloc_under_steady_trip_id_churn() {
    let _guard = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    TRACE.store(
        std::env::var_os("NO_ALLOC_TRACE").is_some(),
        Ordering::SeqCst,
    );

    let g = grid(5, 4, 140.0, 2, &[(1, 1), (3, 2)], false);
    let net = Net::build(&g.net, &NetParams::default());
    let road_lanes: Vec<u32> = (0..net.lanes.len() as u32)
        .filter(|&l| !net.lanes[l as usize].is_box() && net.lanes[l as usize].length >= 60.0)
        .collect();
    let routes: Vec<Route> = road_lanes
        .iter()
        .map(|&l| sample_route(&net, l, false))
        .collect();
    let alt_routes: Vec<Route> = road_lanes
        .iter()
        .map(|&l| sample_route(&net, l, true))
        .collect();
    let lights_cycle: Vec<Vec<ApproachLight>> =
        (0..8).map(|p| all_sig_lights(&g.net, &net, p)).collect();

    for threads in [1usize, 4] {
        let max_veh = 1024usize;
        let mut core = Core::new(
            Config {
                tick_s: 2.0,
                threads,
                max_vehicles: max_veh,
                ..Config::default()
            },
            Rules::lane3(SignalKind::Actuated),
        );
        core.build_embedded(&g.net, &LaneLengths::default());

        // Pre-allocate caller scratch buffers so only the step's calls are measured.
        let mut hb: Vec<Handback> = Vec::with_capacity(max_veh);
        let mut sp: Vec<VehicleSpeed> = Vec::with_capacity(max_veh);
        let mut live: Vec<TripId> = Vec::with_capacity(max_veh);
        let mut batch: Vec<TripId> = Vec::with_capacity(128);
        let mut updates: Vec<RouteUpdate> = Vec::with_capacity(64);
        let base_heap = core.dynamic_heap_bytes();

        // Warm-up: populate 512 vehicles and run 20 frames.
        core.take_over(Clock::default(), &[]);
        core.begin_frame(&lights_cycle[0], &[]);
        for k in 0..512usize {
            let li = k % road_lanes.len();
            let off = 10.0 + ((k / road_lanes.len()) as f32) * 10.0;
            let tid = TripId(k as u32);
            let imp = VehicleImport {
                key: VehicleKey {
                    slot: k as u32,
                    stamp: 1,
                },
                trip: tid,
                vehicle: car_type((k % 4) as u32 + 1),
                place: lane_place(&net, road_lanes[li], off),
                speed_m_s: 3.0,
                route: routes[li],
                entering: false,
            };
            if core.put(&imp).is_ok() {
                live.push(tid);
            }
        }
        for f in 0..20u64 {
            core.begin_frame(&lights_cycle[(f % 8) as usize], &[]);
            core.advance(SimDuration::from_secs_f64(8.0));
            hb.clear();
            sp.clear();
            core.handback(&mut hb);
            core.speeds(&mut sp);
        }

        // Turn on counting allocator across 80 frames of heavy `TripId` churn (~6,400 spawns).
        COUNT.store(0, Ordering::SeqCst);
        TRACES.lock().unwrap().clear();
        let mut stamp = 2u32;
        let mut cursor = 0u32;
        for f in 0..80u64 {
            let lights = &lights_cycle[(f % 8) as usize];
            updates.clear();
            for (idx, &t) in live.iter().take(16).enumerate() {
                updates.push(RouteUpdate {
                    trip: t,
                    route: routes[(idx + f as usize) % routes.len()],
                });
            }
            batch.clear();
            for _ in 0..80.min(live.len()) {
                batch.push(live.swap_remove(0));
            }
            stamp = stamp.wrapping_add(1);

            ON.store(true, Ordering::SeqCst);
            core.begin_frame(lights, &updates);
            core.take_off_many(&batch);
            for j in 0..80usize {
                let tid = TripId(cursor % 700);
                cursor = cursor.wrapping_add(1);
                let li = (f as usize * 17 + j * 11) % road_lanes.len();
                let off = 10.0 + ((j * 9) % 80) as f32;
                let imp = VehicleImport {
                    key: VehicleKey { slot: tid.0, stamp },
                    trip: tid,
                    vehicle: car_type((j % 4) as u32 + 1),
                    place: lane_place(&net, road_lanes[li], off),
                    speed_m_s: 2.0,
                    route: routes[li],
                    entering: false,
                };
                if core.put(&imp).is_ok() {
                    if j % 8 == 0 {
                        core.set_route(tid, &alt_routes[li]);
                    }
                    // Push to pre-allocated `live` (capacity `max_veh`).
                    if live.len() < live.capacity() {
                        live.push(tid);
                    }
                }
            }
            // Relocate first 4 vehicles from previous handback (if still present).
            for h in hb.iter().take(4) {
                let imp = VehicleImport {
                    key: h.key,
                    trip: h.trip,
                    vehicle: car_type(1),
                    place: h.place,
                    speed_m_s: h.speed_m_s,
                    route: routes[0],
                    entering: false,
                };
                let _ = core.relocate(&imp);
            }
            core.advance(SimDuration::from_secs_f64(8.0));
            hb.clear();
            sp.clear();
            core.handback(&mut hb);
            core.speeds(&mut sp);
            ON.store(false, Ordering::SeqCst);

            // Sync `live` with any arrivals (outside counted region).
            for r in core.reports() {
                if matches!(r.kind, traffic_contract::embedded::ReportKind::ReachedStop) {
                    if let Some(pos) = live.iter().position(|&t| t == r.trip) {
                        live.swap_remove(pos);
                    }
                }
            }
        }

        let allocs = COUNT.swap(0, Ordering::SeqCst);
        if allocs != 0 && TRACE.load(Ordering::Relaxed) {
            for tr in TRACES.lock().unwrap().iter().take(10) {
                eprintln!("{tr}");
            }
        }
        assert_eq!(
            allocs, 0,
            "CONTRACT 23.26 violated on {threads} threads under steady TripId churn: {allocs} allocations"
        );
        assert_eq!(core.dynamic_heap_bytes(), base_heap);
    }
}

/// 5. Measures and bounds exact memory footprint for 10,000 active vehicles on 32-bit & 64-bit.
#[test]
fn footprint_10k_vehicles_bounded() {
    let _guard = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    let g = grid(8, 8, 120.0, 2, &[(2, 2), (5, 5)], false);
    let mut core = Core::new(
        Config {
            tick_s: 2.0,
            threads: 1,
            max_vehicles: 10_000,
            ..Config::default()
        },
        Rules::lane3(SignalKind::Actuated),
    );
    core.build_embedded(&g.net, &LaneLengths::default());
    let bytes = core.dynamic_heap_bytes();
    let mib = bytes as f64 / (1024.0 * 1024.0);
    println!(
        "E16 footprint ({}-bit, max_vehicles=10000): dynamic_heap_bytes={} ({:.2} MiB), Veh={} B, Request={} B, Next={} B, DriveKey={} B",
        usize::BITS,
        bytes,
        mib,
        std::mem::size_of::<traffic_core::state::Veh>(),
        std::mem::size_of::<traffic_core::state::Request>(),
        std::mem::size_of::<traffic_core::state::Next>(),
        std::mem::size_of::<traffic_core::state::DriveKey>(),
    );
    // Must fit comfortably in a 32-bit process (< 64 MiB for 10k slots + network side-tables).
    assert!(
        bytes < 64 * 1024 * 1024,
        "10k-vehicle embedded footprint too large for 32-bit host: {mib:.2} MiB"
    );
}

/// 6. E17: skipping per-frame `output::build` when `emb_poses` is false produces bit-identical
///    embedded handback/reports/demands/stats across both `advance` and three-phase drivers, and
///    `emb_build_output()` produces an identical `StepOutput` snapshot (modulo poses) on demand.
#[test]
fn emb_skips_output_by_default_and_matches_on_demand() {
    let _guard = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    let g = grid(5, 5, 100.0, 2, &[(2, 2)], false);
    let net = Net::build(&g.net, &NetParams::default());
    let road_lanes: Vec<u32> = (0..net.lanes.len() as u32)
        .filter(|&l| !net.lanes[l as usize].is_box() && net.lanes[l as usize].length >= 60.0)
        .collect();
    let routes: Vec<Route> = road_lanes
        .iter()
        .enumerate()
        .map(|(k, &l)| sample_route(&net, l, k % 4 == 0))
        .collect();

    for use_phases in [false, true] {
        let make = |emb_poses: bool| {
            let p = StepParams {
                emb_poses,
                ..StepParams::default()
            };
            let mut c = Core::with_params(
                Config {
                    tick_s: 2.0,
                    threads: 1,
                    max_vehicles: 512,
                    ..Config::default()
                },
                p,
                Rules::lane3(SignalKind::Actuated),
            );
            c.build_embedded(&g.net, &LaneLengths::default());
            c.take_over(Clock::default(), &[]);
            c
        };

        let mut fast = make(false);
        let mut full = make(true);
        let (mut hb_fast, mut hb_full) = (Vec::new(), Vec::new());

        for frame in 0..20u64 {
            let lights = all_sig_lights(&g.net, &net, frame);
            fast.begin_frame(&lights, &[]);
            full.begin_frame(&lights, &[]);
            if frame == 0 {
                for k in 0..80usize {
                    let li = k % road_lanes.len();
                    let lane = road_lanes[li];
                    let off = 10.0 + ((k / road_lanes.len()) as f32) * 12.0;
                    let imp = VehicleImport {
                        key: VehicleKey {
                            slot: k as u32,
                            stamp: 1,
                        },
                        trip: TripId(1000 + k as u32),
                        vehicle: car_type((k % 4) as u32 + 1),
                        place: lane_place(&net, lane, off),
                        speed_m_s: 3.0,
                        route: routes[li],
                        entering: false,
                    };
                    assert_eq!(fast.put(&imp), full.put(&imp));
                }
            }
            if use_phases {
                fast.frame_ticks_left(4);
                full.frame_ticks_left(4);
                for _ in 0..4 {
                    fast.tick_decide();
                    full.tick_decide();
                    fast.tick_move();
                    full.tick_move();
                    assert_eq!(fast.tick_commit(), full.tick_commit());
                }
            } else {
                assert_eq!(
                    fast.advance(SimDuration::from_secs_f64(8.0)),
                    full.advance(SimDuration::from_secs_f64(8.0))
                );
            }
            hb_fast.clear();
            hb_full.clear();
            fast.handback(&mut hb_fast);
            full.handback(&mut hb_full);
            assert_eq!(
                hb_fast, hb_full,
                "handback mismatch (phases={use_phases}, frame={frame})"
            );
            assert_eq!(fast.reports(), full.reports());
            assert_eq!(fast.demands(), full.demands());
            assert_eq!(fast.output().stats, full.output().stats);
        }

        // Before `emb_build_output`, `views` were not populated by the skipped build.
        assert!(
            fast.output()
                .vehicles
                .iter()
                .all(|v| v.state == VehicleState::Free),
            "expected views unpopulated when emb_poses is false (phases={use_phases})"
        );
        assert!(fast.output().stats.vehicles_on_network > 0);

        // On-demand snapshot matches full output (except poses, which are Pose::default() when !emb_poses).
        fast.emb_build_output();
        let of = fast.output();
        let oa = full.output();
        assert_eq!(of.stats, oa.stats);
        assert_eq!(of.segment_lists.offsets, oa.segment_lists.offsets);
        assert_eq!(of.segment_lists.entries, oa.segment_lists.entries);
        assert_eq!(of.box_lists.offsets, oa.box_lists.offsets);
        assert_eq!(of.box_lists.entries, oa.box_lists.entries);
        assert_eq!(of.census.vehicles, oa.census.vehicles);
        assert_eq!(of.census.by_type.offsets, oa.census.by_type.offsets);
        assert_eq!(of.census.by_type.entries, oa.census.by_type.entries);
        assert_eq!(of.signals, oa.signals);
        assert_eq!(of.vehicles.len(), oa.vehicles.len());
        for (vf, va) in of.vehicles.iter().zip(oa.vehicles.iter()) {
            assert_eq!(vf.trip, va.trip);
            assert_eq!(vf.state, va.state);
            assert_eq!(vf.place, va.place);
            assert_eq!(vf.speed_m_s.to_bits(), va.speed_m_s.to_bits());
            assert_eq!(vf.hold, va.hold);
            assert_eq!(vf.wants, va.wants);
        }
    }
}
