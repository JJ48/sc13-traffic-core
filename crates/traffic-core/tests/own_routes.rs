//! E19 (CONTRACT 23.32): the step's own routes in the embedded mode, on the grid city driven
//! by the bench's mock host (`traffic-bench/examples/e1/host.rs`), whose record holds 12
//! segments and is shifted by the host itself at each change of segment (23.32 (g)).
mod common;
#[path = "../../traffic-bench/examples/e1/host.rs"]
mod host;

use common::*;
use host::*;
use traffic_contract::embedded::{EmbeddedStep, Handback, Route, RouteHandback, RouteUpdate, Stop};
use traffic_contract::*;
use traffic_core::net::Net;
use traffic_core::rules::{Rules, SignalKind};
use traffic_core::{Config, Core, EmbStats};

const FRAME_S: f64 = 8.0;
const TICK_US: u64 = 1_000_000;
const RECORD: u8 = 12;

fn city() -> (Network, HostDay) {
    let mut g = grid(5, 4, 150.0, 2, &[(1, 1), (3, 2)], false);
    add_lots(&mut g.net, 2);
    let groups = g.net.seat_groups.len() as u32;
    let trips: Vec<TripSpec> = (0..1200u32)
        .map(|k| {
            trip(
                k,
                (k * 7919) % groups,
                &[(k * 104_729 + 13) % groups, (k * 31) % groups],
                5.0,
            )
        })
        .collect();
    let created_s = (0..trips.len()).map(|k| k as f64 * 2.0).collect();
    let seat_events = (0..40u32)
        .map(|k| (k as f64 * 60.0, (k * 7) % groups, k % 4))
        .collect();
    let day = HostDay {
        trips,
        created_s,
        initial_free: vec![3; groups as usize],
        seat_events,
    };
    (g.net, day)
}

/// `record`: `None` leaves the switch untouched (the default); `Some(n)` sets it.
fn core(net: &Network, host: &EmbHost, threads: usize, record: Option<u8>) -> Core {
    let cfg = Config {
        tick_s: 1.0,
        threads,
        max_vehicles: 4096,
        ..Config::default()
    };
    let mut c = Core::new(cfg, Rules::lane3(SignalKind::Pressure));
    if let Some(n) = record {
        c.set_own_routes(n);
    }
    c.build_embedded(net, &host.lane_lengths());
    c
}

fn fold(h: &mut u64, x: u64) {
    *h ^= x;
    *h = h.wrapping_mul(0x0100_0000_01b3);
}

fn routes_digest(rs: &[RouteHandback]) -> u64 {
    let mut h = 0xcbf2_9ce4_8422_2325u64;
    for r in rs {
        fold(
            &mut h,
            (u64::from(r.key.slot) << 32) | u64::from(r.key.stamp),
        );
        fold(&mut h, u64::from(r.trip.0));
        for &s in r.segments() {
            fold(&mut h, u64::from(s));
        }
        fold(&mut h, u64::from(r.len));
    }
    h
}

#[derive(Default, Debug)]
struct OwnRun {
    digest: u64,
    stats: EmbStats,
    delivered: usize,
    red: u64,
    invariants_bad: u64,
    first_bad: String,
    /// Hand-back entries, and vehicles new in a frame's hand-back without a route hand-back
    /// in that frame (23.32 (h): must be 0).
    route_entries: u64,
    new_without_route: u64,
    /// Entries longer than the record.
    too_long: u64,
    /// The host's record: changes of segment onto a segment it named; onto one it did not.
    shifts: u64,
    unnamed: u64,
}

fn run_own(threads: usize, frames: u64, record: Option<u8>) -> OwnRun {
    let (net, day) = city();
    let mut host = EmbHost::new(&net, day);
    host.own_routes = record.is_some_and(|n| n > 0);
    let mut a = core(&net, &host, threads, record);
    let mut r = OwnRun {
        digest: 0xcbf2_9ce4_8422_2325,
        ..OwnRun::default()
    };
    let (mut fin, mut out) = (FrameIn::default(), FrameOut::default());
    let mut hb_prev: Vec<Handback> = Vec::new();
    for f in 0..frames {
        host.frame_input(f as f64 * FRAME_S, FRAME_S, &hb_prev, &mut fin);
        run_frame(
            &mut a,
            &fin,
            Drive::Ticks,
            TICK_US,
            &mut host,
            &mut out,
            &mut |_| {},
        );
        host.on_reports(&out.reports);
        host.own_frame_end(&out.hb, &out.route_hb);
        if let Err(e) = a.check_invariants() {
            r.invariants_bad += 1;
            if r.first_bad.is_empty() {
                r.first_bad = format!("frame {f}: {e}");
            }
        }
        for h in &out.hb {
            let new = !hb_prev.iter().any(|x| x.key == h.key);
            if host.own_routes && new && !out.route_hb.iter().any(|x| x.key == h.key) {
                r.new_without_route += 1;
            }
        }
        r.route_entries += out.route_hb.len() as u64;
        r.too_long += out
            .route_hb
            .iter()
            .filter(|x| x.len > record.unwrap_or(0))
            .count() as u64;
        for x in [
            hb_digest(&out.hb),
            routes_digest(&out.route_hb),
            out.reports.len() as u64,
        ] {
            fold(&mut r.digest, x);
        }
        std::mem::swap(&mut hb_prev, &mut out.hb);
    }
    r.delivered = host
        .phase
        .iter()
        .filter(|&&p| p == TripPhase::Delivered)
        .count();
    r.stats = a.emb_stats();
    r.red = a.output().stats.red_crossings;
    r.shifts = host.own_shift;
    r.unnamed = host.own_unnamed;
    r
}

const FRAMES: u64 = 400;

/// 23.32 (g), (h): with the step's own routes, every box entry is onto a segment the host's
/// record named (the hold), every list starts where the vehicle is and a short one ends at
/// its stop, every new vehicle is handed back in its first frame; the same bits on 1 and 4
/// threads.
#[test]
fn own_routes_keep_the_host_record_whole() {
    let one = run_own(1, FRAMES, Some(RECORD));
    let four = run_own(4, FRAMES, Some(RECORD));
    let host_routes = run_own(1, FRAMES, None);
    println!(
        "the host's routes, {FRAMES} frames: delivered {}; red {}",
        host_routes.delivered, host_routes.red
    );
    let s = &one.stats;
    println!(
        "own routes, {FRAMES} frames: delivered {}; plans {} (stale {}); next changed {}; held (plans / turns) {} / {}; let through at the line {}; hand-back entries {}; host record shifts {}, unnamed {}; red {}",
        one.delivered,
        s.own_plans,
        s.own_plan_stale,
        s.own_next_changed,
        s.own_plan_held,
        s.own_turn_held,
        s.own_free_next,
        one.route_entries,
        one.shifts,
        one.unnamed,
        one.red
    );
    assert_eq!(one.digest, four.digest, "1 and 4 threads differ");
    assert_eq!(one.invariants_bad, 0, "{}", one.first_bad);
    assert!(s.own_plans > 100 && one.route_entries > 1000);
    assert!(one.shifts > 1000, "the host's record was not followed");
    assert_eq!(
        one.unnamed, 0,
        "a box entry onto a segment the record did not name"
    );
    assert_eq!(s.own_out_short_not_at_stop, 0);
    assert_eq!(s.own_out_first_not_here, 0);
    assert_eq!(one.new_without_route, 0);
    assert_eq!(one.too_long, 0);
    assert!(one.delivered > 200, "delivered {}", one.delivered);
}

/// 23.32 (e): the switch at 0 is the default; no route hand-back; the same frames as without
/// the call.
#[test]
fn the_switch_off_changes_nothing() {
    let unset = run_own(2, 200, None);
    let off = run_own(2, 200, Some(0));
    assert_eq!(off.route_entries, 0);
    assert_eq!(unset.digest, off.digest);
    assert_eq!(unset.delivered, off.delivered);
}

/// The stop of seat group `g` at its kerb, every road type admitted.
fn stop_at(net: &Net, g: usize) -> Stop {
    let node = net.group_node[g];
    let seg = net.node_segment[node as usize];
    let direction = if Net::node_of(seg as usize, Direction::AToB) == node {
        Direction::AToB
    } else {
        Direction::BToA
    };
    Stop {
        segment: seg,
        direction,
        offset_m: net.group_offset[g],
        road_types: u64::MAX,
        reach_before_m: traffic_contract::embedded::STOP_REACH_PRESENT,
        either_direction: false,
    }
}

/// 23.32 (g), (h): a new stop given at a frame's start is planned to at once, for a vehicle
/// on a road and for one in a box (from its fixed exit); that frame's hand-back ends in the
/// new stop.
#[test]
fn a_new_stop_at_a_frames_start_ends_that_frames_hand_back() {
    let (net, day) = city();
    let mut host = EmbHost::new(&net, day);
    host.own_routes = true;
    let mut a = core(&net, &host, 2, Some(RECORD));
    let (mut fin, mut out) = (FrameIn::default(), FrameOut::default());
    let mut hb_prev: Vec<Handback> = Vec::new();
    let mut tested = [0u32; 2];
    let groups = host.net.group_node.len();
    for f in 0..FRAMES {
        host.frame_input(f as f64 * FRAME_S, FRAME_S, &hb_prev, &mut fin);
        // From frame 100, every 10th frame: the first moving road vehicle and the first box
        // vehicle are given a new stop (a group's stop on another segment than theirs).
        let mut given: Vec<(Handback, Stop, u32)> = Vec::new();
        if f >= 100 && f % 10 == 0 {
            for want_box in [false, true] {
                let Some(h) = hb_prev.iter().find(|h| {
                    if want_box {
                        matches!(h.place, Place::Box { .. })
                    } else {
                        matches!(h.place, Place::Road { .. }) && h.speed_m_s > 1.0
                    }
                }) else {
                    continue;
                };
                let (node, _, _) = host.node_of_place(h.place);
                if node == u32::MAX {
                    continue;
                }
                let here = host.net.node_segment[node as usize];
                let cur = host.import_of(h).route.stop;
                let g = (0..groups)
                    .map(|k| (k + f as usize) % groups)
                    .find(|&g| {
                        let st = stop_at(&host.net, g);
                        st.segment != here && cur.is_none_or(|c| c.segment != st.segment)
                    })
                    .unwrap();
                let st = stop_at(&host.net, g);
                fin.routes.retain(|u| u.trip != h.trip);
                fin.routes.push(RouteUpdate {
                    trip: h.trip,
                    route: Route {
                        stop: Some(st),
                        ..Route::default()
                    },
                });
                given.push((*h, st, here));
            }
        }
        // The routes are given in trip order, as the host gives them.
        fin.routes.sort_by_key(|u| u.trip.0);
        let before = a.emb_stats().own_new_stops;
        run_frame(
            &mut a,
            &fin,
            Drive::Ticks,
            TICK_US,
            &mut host,
            &mut out,
            &mut |_| {},
        );
        assert_eq!(a.emb_stats().own_new_stops - before, given.len() as u64);
        for (h, st, here) in &given {
            let Some(e) = out.hb.iter().find(|x| x.key == h.key) else {
                continue; // delivered within the frame
            };
            let rh = out
                .route_hb
                .iter()
                .find(|x| x.key == h.key)
                .unwrap_or_else(|| panic!("frame {f}: no route hand-back after a new stop"));
            let segs = rh.segments();
            if rh.len < RECORD {
                assert_eq!(
                    *segs.last().unwrap(),
                    st.segment,
                    "frame {f}: {segs:?} does not end at the new stop {st:?}"
                );
            }
            if let Place::Box { .. } = h.place {
                // Its exit was fixed: the new route goes on from it (checked while it is still
                // in that box or on its exit).
                let (end, _, _) = host.node_of_place(e.place);
                if end == u32::MAX || host.net.node_segment[end as usize] != *here {
                    continue;
                }
                let n = segs.len().min(2);
                assert!(
                    segs[..n].contains(here),
                    "frame {f}: a box vehicle's exit {here} left: {segs:?} (now {:?})",
                    e.place
                );
                tested[1] += 1;
            } else {
                tested[0] += 1;
            }
        }
        host.on_reports(&out.reports);
        host.own_frame_end(&out.hb, &out.route_hb);
        std::mem::swap(&mut hb_prev, &mut out.hb);
    }
    println!(
        "new stops tested: on a road {}, in a box {}",
        tested[0], tested[1]
    );
    assert!(tested[0] >= 10 && tested[1] >= 5, "{tested:?}");
}

/// E19 (23.32 (b), 23.26): a take-over whose records are cache hits, with the same stop and
/// the same given route, plans nothing: the vehicles keep the plans they have. Two cores
/// driven alike; at one frame's end core A takes over its own records five times in a row;
/// in the next frame both make the same plans, and every record was a hit.
#[test]
fn a_take_over_of_cache_hits_plans_nothing() {
    const AT: u64 = 150;
    const TIMES: usize = 5;
    let (net, day) = city();
    let mut hosts = [EmbHost::new(&net, day), EmbHost::new(&net, city().1)];
    for h in &mut hosts {
        h.own_routes = true;
    }
    let mut cores = [
        core(&net, &hosts[0], 2, Some(RECORD)),
        core(&net, &hosts[1], 2, Some(RECORD)),
    ];
    let mut fin = FrameIn::default();
    let mut outs = [FrameOut::default(), FrameOut::default()];
    let mut prev: [Vec<Handback>; 2] = [Vec::new(), Vec::new()];
    let mut imports = Vec::new();
    for f in 0..=AT + 1 {
        let plans_before = [0, 1].map(|k| cores[k].emb_stats().own_plans);
        for k in 0..2 {
            hosts[k].frame_input(f as f64 * FRAME_S, FRAME_S, &prev[k], &mut fin);
            run_frame(
                &mut cores[k],
                &fin,
                Drive::Ticks,
                TICK_US,
                &mut hosts[k],
                &mut outs[k],
                &mut |_| {},
            );
            hosts[k].on_reports(&outs[k].reports);
            hosts[k].own_frame_end(&outs[k].hb, &outs[k].route_hb);
        }
        let made = [0, 1].map(|k| cores[k].emb_stats().own_plans - plans_before[k]);
        assert_eq!(made[0], made[1], "frame {f}: plans {made:?}");
        if f == AT + 1 {
            println!("plans in the frame after {TIMES} take-overs: {made:?}");
        }
        if f == AT {
            let (a, ha) = (&mut cores[0], &mut hosts[0]);
            let hb = &outs[0].hb;
            assert!(hb.len() > 100, "{} vehicles", hb.len());
            for _ in 0..TIMES {
                imports.clear();
                imports.extend(hb.iter().map(|h| ha.import_of(h)));
                let s0 = a.emb_stats();
                let plans0 = s0.own_plans;
                a.take_over(a.clock(), &imports);
                let s = a.emb_stats();
                assert_eq!(s.cache_hits - s0.cache_hits, hb.len() as u64);
                assert_eq!(s.cache_misses, s0.cache_misses);
                assert_eq!(s.own_new_stops, s0.own_new_stops);
                assert_eq!(s.own_plans, plans0);
            }
            // The other host is asked for the same records (its state stays the same).
            for h in &outs[1].hb {
                let _ = hosts[1].import_of(h);
            }
        }
        for k in 0..2 {
            std::mem::swap(&mut prev[k], &mut outs[k].hb);
        }
    }
}

/// The steady cost (2026-12-08): a take-over whose records miss the cache (the host's places
/// moved a little) for trips the step holds, with the same stop, keeps the plans: the vehicles
/// placed from those records are planned no more often than a core that was not taken over.
/// Two cores driven alike; at one frame's end core A takes over records of its own vehicles,
/// every other road place moved 1 cm back (a miss; the rest are hits). Fails with the plans
/// not kept: each miss with a stop plans again.
#[test]
fn a_take_over_of_cache_misses_keeps_the_plans() {
    const AT: u64 = 150;
    const AFTER: u64 = 3;
    let (net, day) = city();
    let mut hosts = [EmbHost::new(&net, day), EmbHost::new(&net, city().1)];
    for h in &mut hosts {
        h.own_routes = true;
    }
    let mut cores = [
        core(&net, &hosts[0], 2, Some(RECORD)),
        core(&net, &hosts[1], 2, Some(RECORD)),
    ];
    let mut fin = FrameIn::default();
    let mut outs = [FrameOut::default(), FrameOut::default()];
    let mut prev: [Vec<Handback>; 2] = [Vec::new(), Vec::new()];
    let mut imports = Vec::new();
    let mut made_after = [0u64; 2];
    let mut misses = 0u64;
    let mut kept = 0u64;
    for f in 0..=AT + AFTER {
        let plans_before = [0, 1].map(|k| cores[k].emb_stats().own_plans);
        for k in 0..2 {
            hosts[k].frame_input(f as f64 * FRAME_S, FRAME_S, &prev[k], &mut fin);
            run_frame(
                &mut cores[k],
                &fin,
                Drive::Ticks,
                TICK_US,
                &mut hosts[k],
                &mut outs[k],
                &mut |_| {},
            );
            hosts[k].on_reports(&outs[k].reports);
            hosts[k].own_frame_end(&outs[k].hb, &outs[k].route_hb);
        }
        let made = [0, 1].map(|k| cores[k].emb_stats().own_plans - plans_before[k]);
        if f <= AT {
            assert_eq!(made[0], made[1], "frame {f}: plans {made:?}");
        } else {
            made_after[0] += made[0];
            made_after[1] += made[1];
        }
        if f == AT {
            let (a, ha) = (&mut cores[0], &mut hosts[0]);
            let hb = &outs[0].hb;
            assert!(hb.len() > 100, "{} vehicles", hb.len());
            imports.clear();
            let mut n = 0;
            for h in hb {
                let mut r = ha.import_of(h);
                if let Place::Road { offset_m, .. } = &mut r.place {
                    if *offset_m > 1.0 {
                        n += 1;
                        if n % 2 == 0 {
                            *offset_m -= 0.01;
                        }
                    }
                }
                imports.push(r);
            }
            let s0 = a.emb_stats();
            a.take_over(a.clock(), &imports);
            let s = a.emb_stats();
            misses = s.cache_misses - s0.cache_misses;
            kept = s.own_plans_kept - s0.own_plans_kept;
            assert_eq!(s.take_overs - s0.take_overs, 1);
            assert!(s.cache_hits > s0.cache_hits);
            assert_eq!(s.own_new_stops, s0.own_new_stops);
            for h in &outs[1].hb {
                let _ = hosts[1].import_of(h);
            }
        }
        for k in 0..2 {
            std::mem::swap(&mut prev[k], &mut outs[k].hb);
        }
    }
    println!(
        "misses {misses}, plans kept {kept}; plans in the {AFTER} frames after: {made_after:?}"
    );
    assert!(misses >= 40, "{misses} misses");
    assert!(kept * 10 >= misses * 9, "kept {kept} of {misses}");
    assert!(
        made_after[0] <= made_after[1] + misses / 10,
        "plans after {made_after:?}, misses {misses}"
    );
}

/// E19 (23.32 (b)): a take-over of a whole city by a fresh core (every record new) plans
/// within `own_plan_budget` a tick; a vehicle waiting for its plan drives on the route it was
/// given, and every vehicle is handed back with its segments in that first frame (23.32 (h)).
#[test]
fn a_whole_city_taken_over_plans_within_the_budget() {
    const AT: u64 = 150;
    const BUDGET: usize = 4;
    let (net, day) = city();
    let mut host = EmbHost::new(&net, day);
    host.own_routes = true;
    let mut a = core(&net, &host, 2, Some(RECORD));
    let mut fin = FrameIn::default();
    let mut out = FrameOut::default();
    let mut prev: Vec<Handback> = Vec::new();
    for f in 0..AT {
        host.frame_input(f as f64 * FRAME_S, FRAME_S, &prev, &mut fin);
        run_frame(
            &mut a,
            &fin,
            Drive::Ticks,
            TICK_US,
            &mut host,
            &mut out,
            &mut |_| {},
        );
        host.on_reports(&out.reports);
        host.own_frame_end(&out.hb, &out.route_hb);
        std::mem::swap(&mut prev, &mut out.hb);
    }
    let imports: Vec<_> = prev.iter().map(|h| host.import_of(h)).collect();
    let mut b = core(&net, &host, 2, Some(RECORD));
    b.p.own_plan_budget = BUDGET;
    b.take_over(a.clock(), &imports);
    let ticks = (FRAME_S * 1e6) as u64 / TICK_US;
    assert!(
        imports.len() as u64 > 2 * BUDGET as u64 * ticks,
        "{}",
        imports.len()
    );
    host.frame_input(AT as f64 * FRAME_S, FRAME_S, &prev, &mut fin);
    run_frame(
        &mut b,
        &fin,
        Drive::Ticks,
        TICK_US,
        &mut host,
        &mut out,
        &mut |_| {},
    );
    let s = b.emb_stats();
    println!(
        "{} vehicles taken over; plans in the first frame {} ({} ticks, budget {BUDGET})",
        imports.len(),
        s.own_plans,
        ticks
    );
    assert!(s.own_plans <= BUDGET as u64 * ticks, "{}", s.own_plans);
    assert!(s.own_plans > 0);
    for h in &out.hb {
        assert!(
            out.route_hb.iter().any(|x| x.key == h.key),
            "{:?}: no route hand-back in its first frame",
            h.trip
        );
    }
    b.check_invariants().unwrap();
}
