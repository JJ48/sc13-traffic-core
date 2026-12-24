//! The embedded mode (CONTRACT.md section 12) on the grid city, driven by the bench's mock
//! host (`traffic-bench/examples/e1/host.rs`): the tests that decide.
mod common;
#[path = "../../traffic-bench/examples/e1/host.rs"]
mod host;

use common::*;
use host::*;
use traffic_contract::embedded::{self, Clock, EmbeddedStep, Handback};
use traffic_contract::*;
use traffic_core::rules::{Rules, SignalKind};
use traffic_core::{Config, Core, EmbStats};

/// Counts the allocations of the thread that switched it on (`COUNT_HERE`), for the tests
/// here that run a one-thread core (the other tests of this binary run beside them).
struct Counting;
thread_local! {
    static COUNT_HERE: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    static COUNTED: std::cell::Cell<u64> = const { std::cell::Cell::new(0) };
}
fn counted_here() -> bool {
    COUNT_HERE.try_with(|c| c.get()).unwrap_or(false)
}
unsafe impl std::alloc::GlobalAlloc for Counting {
    unsafe fn alloc(&self, l: std::alloc::Layout) -> *mut u8 {
        if counted_here() {
            let _ = COUNTED.try_with(|c| c.set(c.get() + 1));
        }
        std::alloc::System.alloc(l)
    }
    unsafe fn dealloc(&self, p: *mut u8, l: std::alloc::Layout) {
        std::alloc::System.dealloc(p, l)
    }
    unsafe fn realloc(&self, p: *mut u8, l: std::alloc::Layout, n: usize) -> *mut u8 {
        if counted_here() {
            let _ = COUNTED.try_with(|c| c.set(c.get() + 1));
        }
        std::alloc::System.realloc(p, l, n)
    }
}
#[global_allocator]
static ALLOC: Counting = Counting;

const FRAME_S: f64 = 8.0;
const TICK_US: u64 = 1_000_000;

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

/// `history`: the rules that read a vehicle's history (CONTRACT 18.24: `left_release`,
/// `yield_lift_s`, 27.10's ask and answer) as by default; off for the record-alone round
/// trip's equal frames.
fn core(net: &Network, host: &EmbHost, threads: usize, history: bool) -> Core {
    let mut cfg = Config {
        tick_s: 1.0,
        threads,
        max_vehicles: 4096,
        ..Config::default()
    };
    cfg.net.lane_use.let_over = history;
    let mut c = Core::new(cfg, Rules::lane3(SignalKind::Pressure));
    if !history {
        c.p.left_release = false;
        c.p.yield_lift_s = 0.0;
        c.p.left_green_end = false;
    }
    c.build_embedded(net, &host.lane_lengths());
    c
}

#[derive(Default, Debug)]
struct Run {
    digest: u64,
    frames: u64,
    eie_bad: u64,
    rt_bad: u64,
    rt_first: Option<u64>,
    invariants_bad: u64,
    first_bad: String,
    overlaps: u64,
    in_box_max: usize,
    delivered: usize,
    puts_ok: u64,
    stats: EmbStats,
    red: u64,
    /// `Rt::Fresh`: vehicle-frames whose next-frame record differs, of all; overlaps there.
    fresh_diff: u64,
    fresh_total: u64,
    fresh_overlaps: u64,
    /// `Rt::Record` (18.24, the next frame sound): B's frames' overlapping pairs; B's entries
    /// on red of vehicles not released (`release_tally` 9 and 10), and A's; B's hand-backs
    /// that an emptied core does not take back whole (export, import, export).
    b_overlaps: u64,
    b_red_unreleased: u64,
    a_red_unreleased: u64,
    b_reimport_bad: u64,
}

/// The round trip of 12.3 and 18.2 at every frame boundary.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Rt {
    No,
    /// A takes over its own records (the cache hits); B never takes over: equal frames.
    Cache,
    /// Both without the cache; B takes over from A's records: equal frames.
    Record,
    /// A with the cache; B emptied takes over from A's records alone (18.10): measured.
    Fresh,
}

/// A re-export `a` of the hand-back `b` after a take-over from its records, before any tick:
/// equal but for the right bit of 23.28 (a vehicle taken over from its record alone holds no
/// right until the next frame's start decides its grants again) and the speed: 23.35 (a), a
/// vehicle given and not yet driven is handed back at rest, and `core` holds the speed it was
/// given as its own.
fn reexported(core: &Core, a: &[Handback], b: &[Handback]) -> bool {
    a.len() == b.len()
        && a.iter().zip(b).all(|(x, y)| {
            Handback {
                released: y.released,
                speed_m_s: y.speed_m_s,
                ..*x
            } == *y
                && x.speed_m_s == 0.0
                && core
                    .why(x.trip)
                    .is_some_and(|w| w.own_speed_m_s.to_bits() == y.speed_m_s.to_bits())
        })
}

/// 23.17: hand-backs equal up to the rounding of 23.27's conversion (1 mm of offset, 1e-5 m/s
/// of speed): a core taking every vehicle over from its record alone carries each front
/// forward from the host's position, which does not give the bits of the front back.
fn close_hb(a: &[Handback], b: &[Handback]) -> bool {
    let off = |p: Place| match p {
        Place::Road { offset_m, .. } | Place::Box { offset_m, .. } => offset_m,
        _ => 0.0,
    };
    let with_off = |p: Place, o: f32| match p {
        Place::Road {
            segment,
            direction,
            lane,
            ..
        } => Place::Road {
            segment,
            direction,
            lane,
            offset_m: o,
        },
        Place::Box { junction, turn, .. } => Place::Box {
            junction,
            turn,
            offset_m: o,
        },
        x => x,
    };
    a.len() == b.len()
        && a.iter().zip(b).all(|(x, y)| {
            (off(x.place) - off(y.place)).abs() <= 1e-3
                && (x.speed_m_s - y.speed_m_s).abs() <= 1e-5
                && Handback {
                    place: with_off(x.place, off(y.place)),
                    speed_m_s: y.speed_m_s,
                    ..*x
                } == *y
        })
}

/// Overlapping pairs in a hand-back, without the vehicles the step exempts (18.12).
fn overlap_pairs(hb: &[Handback], len: f32, c: &Core) -> u64 {
    let mut v: Vec<((u8, u32, u32, u8), f32)> = hb
        .iter()
        .filter(|h| !c.emb_overlap_exempt(h.trip))
        .filter_map(|h| match h.place {
            Place::Road {
                segment,
                direction,
                lane,
                offset_m,
            } => Some(((0, segment, direction.index() as u32, lane), offset_m)),
            Place::Box {
                junction,
                turn,
                offset_m,
            } => Some(((1, junction, turn, 0), offset_m)),
            _ => None,
        })
        .collect();
    v.sort_by(|a, b| a.0.cmp(&b.0).then(b.1.total_cmp(&a.1)));
    v.windows(2)
        .filter(|w| w[0].0 == w[1].0 && w[0].1 - len - w[1].1 < -1e-3)
        .count() as u64
}

/// Runs `frames` frames, with the round trip `rt` at every frame boundary.
fn run(threads: usize, drive: Drive, frames: u64, rt: Rt) -> Run {
    run_with(threads, drive, frames, rt, true)
}

/// `run` with the history rules (18.24) on or off.
fn run_with(threads: usize, drive: Drive, frames: u64, rt: Rt, history: bool) -> Run {
    let (net, day) = city();
    let mut host = EmbHost::new(&net, day);
    let mut a = core(&net, &host, threads, history);
    let mut b = (rt != Rt::No).then(|| core(&net, &host, threads, history));
    let mut d = (rt == Rt::Record).then(|| core(&net, &host, threads, history));
    let mut hb_d = Vec::new();
    if rt == Rt::Record {
        a.emb_set_cache(false);
        b.as_mut().unwrap().emb_set_cache(false);
    }
    let mut r = Run {
        digest: 0xcbf2_9ce4_8422_2325,
        ..Run::default()
    };
    let (mut fin, mut oa, mut ob) = (FrameIn::default(), FrameOut::default(), FrameOut::default());
    let mut hb_prev: Vec<Handback> = Vec::new();
    let mut hb_b = Vec::new();
    for f in 0..frames {
        let t = f as f64 * FRAME_S;
        if rt != Rt::No && f > 0 {
            let imports: Vec<_> = hb_prev.iter().map(|h| host.import_of(h)).collect();
            let c = a.clock();
            let target = if rt == Rt::Cache {
                &mut a
            } else {
                let bc = b.as_mut().unwrap();
                if rt == Rt::Fresh {
                    bc.take_over(Clock::default(), &[]);
                }
                bc
            };
            target.take_over(c, &imports);
            hb_b.clear();
            target.handback(&mut hb_b);
            let equal = if rt == Rt::Cache {
                hb_digest(&hb_b) == hb_digest(&hb_prev) && hb_b == hb_prev
            } else {
                reexported(target, &hb_b, &hb_prev)
            };
            if !equal {
                r.eie_bad += 1;
            }
        }
        host.frame_input(t, FRAME_S, &hb_prev, &mut fin);
        run_frame(
            &mut a,
            &fin,
            drive,
            TICK_US,
            &mut host,
            &mut oa,
            &mut |_| {},
        );
        if let Some(bc) = b.as_mut().filter(|_| f > 0 || rt == Rt::Cache) {
            run_frame(
                bc,
                &fin,
                drive,
                TICK_US,
                &mut Replay(&oa.put_log),
                &mut ob,
                &mut |_| {},
            );
            if rt == Rt::Fresh {
                for h in &ob.hb {
                    if !oa.hb.iter().any(|x| x == h) {
                        r.fresh_diff += 1;
                    }
                }
                r.fresh_total += oa.hb.len() as u64;
                r.fresh_overlaps += overlap_pairs(&ob.hb, 5.78, bc);
            }
            if rt == Rt::Record {
                r.b_overlaps += overlap_pairs(&ob.hb, 5.78, bc);
                let dc = d.as_mut().unwrap();
                let imports: Vec<_> = ob.hb.iter().map(|h| host.import_of(h)).collect();
                dc.take_over(Clock::default(), &[]);
                dc.take_over(bc.clock(), &imports);
                hb_d.clear();
                dc.handback(&mut hb_d);
                if !reexported(dc, &hb_d, &ob.hb) {
                    r.b_reimport_bad += 1;
                }
            }
            let hb_same = if rt == Rt::Record {
                close_hb(&oa.hb, &ob.hb)
            } else {
                hb_digest(&oa.hb) == hb_digest(&ob.hb) && oa.hb == ob.hb
            };
            let same = hb_same
                && oa.reports.len() == ob.reports.len()
                && oa.demands == ob.demands
                && oa.put_ok == ob.put_ok;
            if !same {
                r.rt_bad += 1;
                r.rt_first.get_or_insert(f);
            }
        }
        host.on_reports(&oa.reports);
        if let Err(e) = a.check_invariants() {
            r.invariants_bad += 1;
            if r.first_bad.is_empty() {
                r.first_bad = format!("frame {f}: {e}");
            }
        }
        r.overlaps += overlap_pairs(&oa.hb, 5.78, &a);
        r.in_box_max = r.in_box_max.max(
            oa.hb
                .iter()
                .filter(|h| matches!(h.place, Place::Box { .. }))
                .count(),
        );
        r.puts_ok += oa.put_ok.iter().filter(|&&x| x).count() as u64;
        for x in [hb_digest(&oa.hb), oa.reports.len() as u64] {
            r.digest ^= x;
            r.digest = r.digest.wrapping_mul(0x0100_0000_01b3);
        }
        std::mem::swap(&mut hb_prev, &mut oa.hb);
        r.frames += 1;
    }
    r.delivered = host
        .phase
        .iter()
        .filter(|&&p| p == TripPhase::Delivered)
        .count();
    r.stats = a.emb_stats();
    r.red = a.output().stats.red_crossings;
    r.a_red_unreleased = a.release_tally[9] + a.release_tally[10];
    if let Some(bc) = &b {
        r.b_red_unreleased = bc.release_tally[9] + bc.release_tally[10];
    }
    r
}

const FRAMES: u64 = 400;

fn check_equal(r: &Run, what: &str) {
    println!("{what}: {r:?}");
    assert_eq!(r.eie_bad, 0, "{what}: export, import, export differs");
    assert_eq!(
        r.rt_bad, 0,
        "{what}: the next frame differs (first {:?})",
        r.rt_first
    );
    assert_eq!(r.invariants_bad, 0, "{what}: {}", r.first_bad);
    assert_eq!(r.overlaps, 0, "{what}");
    assert_eq!(r.stats.lat_at_boundary, 0, "{what}");
    assert!(
        r.delivered > 200 && r.in_box_max > 0,
        "{what}: too little traffic"
    );
}

#[test]
fn with_the_cache_the_frame_equals_the_uninterrupted_one() {
    let r = run(2, Drive::Ticks, FRAMES, Rt::Cache);
    check_equal(&r, "cache");
    assert_eq!(
        r.stats.cache_misses, 0,
        "a record handed out unchanged missed"
    );
    assert!(r.stats.cache_hits > 10_000);
}

#[test]
fn from_the_record_alone_every_frame() {
    // 18.24: equal frames with the history rules off.
    check_equal(
        &run_with(2, Drive::Ticks, FRAMES, Rt::Record, false),
        "record",
    );
}

/// 18.24: from the record alone with the history rules on, the next frame is only required
/// to be sound: export, import, export identical; no overlap; no entry on red but a
/// released one beyond what the uninterrupted run has; every vehicle importable again.
fn check_sound(r: &Run, what: &str) {
    println!("{what}: {r:?}");
    assert_eq!(r.eie_bad, 0, "{what}: export, import, export differs");
    assert_eq!(r.b_overlaps, 0, "{what}: overlaps in the next frame");
    // The uninterrupted run itself has entries on red that were not released (30 to 40 on
    // this city, before I1 too): none beyond its count, with the noise of frames that differ.
    assert!(
        r.b_red_unreleased <= r.a_red_unreleased + r.a_red_unreleased / 10 + 1,
        "{what}: entries on red not released, {} against the uninterrupted run's {}",
        r.b_red_unreleased,
        r.a_red_unreleased
    );
    assert_eq!(
        r.b_reimport_bad, 0,
        "{what}: a hand-back not importable again"
    );
    assert_eq!(r.invariants_bad, 0, "{what}: {}", r.first_bad);
    assert!(
        r.frames == FRAMES && r.delivered > 200,
        "{what}: too little traffic"
    );
}

#[test]
fn from_the_record_alone_with_the_history_rules_is_sound() {
    let r = run_with(2, Drive::Ticks, FRAMES, Rt::Record, true);
    check_sound(&r, "record, history rules on");
    println!(
        "record, history rules on: {} of {} frames differ from the uninterrupted run",
        r.rt_bad,
        r.frames - 1
    );
}

#[test]
fn from_the_record_alone_into_an_empty_core() {
    // 18.10: the next frame may differ (the conservative rear, the grants decided again);
    // export, import, export may not, and nothing may overlap.
    let r = run(2, Drive::Ticks, FRAMES, Rt::Fresh);
    println!("fresh: {r:?}");
    assert_eq!(r.eie_bad, 0, "export, import, export differs");
    assert_eq!(
        r.fresh_overlaps, 0,
        "overlaps after a take-over from the record alone"
    );
    assert_eq!(r.invariants_bad, 0, "{}", r.first_bad);
    assert!(r.fresh_total > 10_000);
    println!(
        "fresh: {} of {} vehicle-frames differ ({:.2} %) in {} of {} frames",
        r.fresh_diff,
        r.fresh_total,
        100.0 * r.fresh_diff as f64 / r.fresh_total as f64,
        r.rt_bad,
        r.frames - 1
    );
}

#[test]
fn round_trip_with_the_other_drivers() {
    for rt in [Rt::Cache, Rt::Record] {
        for d in [
            Drive::Split(3),
            Drive::Phases {
                each_tick: true,
                between: true,
            },
        ] {
            // 18.24: the cache with every rule on; the record alone with the history
            // rules off (equal frames) and on (sound).
            let r = run_with(2, d, FRAMES, rt, rt == Rt::Cache);
            check_equal(&r, &format!("{rt:?} {d:?}"));
            assert!(r.puts_ok > 200);
            if rt == Rt::Record {
                check_sound(
                    &run_with(2, d, FRAMES, rt, true),
                    &format!("{rt:?} {d:?} on"),
                );
            }
        }
    }
}

#[test]
fn one_and_four_threads_agree() {
    let a = run(1, Drive::Ticks, FRAMES, Rt::No);
    let b = run(4, Drive::Ticks, FRAMES, Rt::No);
    assert_eq!(a.digest, b.digest);
    let c = run(
        1,
        Drive::Phases {
            each_tick: true,
            between: false,
        },
        FRAMES,
        Rt::No,
    );
    let d = run(
        4,
        Drive::Phases {
            each_tick: true,
            between: false,
        },
        FRAMES,
        Rt::No,
    );
    assert_eq!(c.digest, d.digest);
}

#[test]
fn three_phases_equal_whole_ticks() {
    // The host does nothing between the phases: it puts before the frame's first tick only.
    let a = run(2, Drive::Ticks, FRAMES, Rt::No);
    let b = run(
        2,
        Drive::Phases {
            each_tick: false,
            between: false,
        },
        FRAMES,
        Rt::No,
    );
    assert_eq!(a.digest, b.digest);
    assert_eq!(a.stats.lane_changes, b.stats.lane_changes);
}

#[test]
fn take_off_and_put_between_phases() {
    let (net, day) = city();
    let mut host = EmbHost::new(&net, day);
    let mut a = core(&net, &host, 2, true);
    let (mut fin, mut oa) = (FrameIn::default(), FrameOut::default());
    let mut hb: Vec<Handback> = Vec::new();
    let mut taken_off = Vec::new();
    for f in 0..200u64 {
        let t = f as f64 * FRAME_S;
        host.frame_input(t, FRAME_S, &hb, &mut fin);
        if f % 10 != 5 || hb.is_empty() {
            run_frame(
                &mut a,
                &fin,
                Drive::Ticks,
                TICK_US,
                &mut host,
                &mut oa,
                &mut |_| {},
            );
            host.on_reports(&oa.reports);
            hb = std::mem::take(&mut oa.hb);
        } else {
            // By hand: take one vehicle off and put the host's new ones between the
            // second tick's decide and move.
            let victim = hb[hb.len() / 2].trip;
            a.begin_frame(&fin.lights, &fin.routes);
            a.frame_ticks_left(8);
            let mut puts = Vec::new();
            for k in 0..8 {
                a.tick_decide();
                if k == 1 {
                    a.take_off(victim);
                    host.joins(t + 1.0, &mut puts);
                    let ok: Vec<bool> = puts.iter().map(|p| a.put(p).is_ok()).collect();
                    host.put_results(&puts, &ok, t + 1.0);
                }
                a.tick_move();
                a.tick_commit();
            }
            host.on_reports(a.reports());
            hb.clear();
            a.handback(&mut hb);
            assert!(
                hb.iter().all(|h| h.trip != victim),
                "taken off, still there"
            );
            taken_off.push(victim);
        }
        a.check_invariants()
            .unwrap_or_else(|e| panic!("frame {f}: {e}"));
        assert_eq!(overlap_pairs(&hb, 5.78, &a), 0, "frame {f}");
    }
    assert!(taken_off.len() >= 15);
    assert_eq!(a.emb_stats().lat_at_boundary, 0);
}

/// 18.12's two hostile puts, built from the last hand-back: one on a standing vehicle's own
/// place (overlapping it), one with its rear 1 m ahead of the front of the fastest vehicle
/// that has the room ahead on its lane. Trips from 1,000,000 on (unknown to the host).
fn hostile_puts(host: &EmbHost, hb: &[Handback]) -> [embedded::VehicleImport; 2] {
    let vehicle = host.trips()[0].vehicle;
    let len = vehicle.length_m;
    let mk = |k: u32, place: Place| embedded::VehicleImport {
        key: embedded::VehicleKey {
            slot: 1_000_000 + k,
            stamp: 1,
        },
        trip: TripId(1_000_000 + k),
        vehicle,
        place,
        speed_m_s: 0.0,
        route: embedded::Route::default(),
        entering: true,
    };
    let lane_len = |p: Place| match p {
        Place::Road {
            segment,
            direction,
            lane,
            ..
        } => {
            let node = traffic_core::net::Net::node_of(segment as usize, direction);
            host.net.lanes[host.net.lane_of(node, lane) as usize].length
        }
        _ => 0.0,
    };
    let standing = hb
        .iter()
        .find(|h| matches!(h.place, Place::Road { .. }) && h.speed_m_s < 0.1)
        .expect("a standing vehicle");
    let fast = hb
        .iter()
        .filter(|h| match h.place {
            Place::Road { offset_m, .. } => offset_m + 1.0 + len <= lane_len(h.place),
            _ => false,
        })
        .max_by(|x, y| x.speed_m_s.total_cmp(&y.speed_m_s))
        .expect("a moving vehicle with room ahead");
    let Place::Road {
        segment,
        direction,
        lane,
        offset_m,
    } = fast.place
    else {
        unreachable!()
    };
    [
        mk(0, standing.place),
        mk(
            1,
            Place::Road {
                segment,
                direction,
                lane,
                offset_m: offset_m + 1.0 + len,
            },
        ),
    ]
}

/// What `hostile_run` measured.
#[derive(Debug, Default)]
struct Hostile {
    at: u64,
    accepted: [bool; 2],
    /// Overlapping puts counted at the two puts (the host's own other puts not included);
    /// the overlapping one exempt right after.
    counted: u64,
    exempt: bool,
    importable: bool,
    /// The vehicle the second put lands 1 m ahead of: its trip, speed before, speed after
    /// the frame.
    behind: (u32, f32, f32),
    /// Hard brakes (ticks in which a vehicle's step was cut to its room) in the put's frame
    /// and in the 20 frames from it.
    hard_frame: u64,
    hard_20: u64,
}

/// The day of `city()` with (`put`) or without the two hostile puts, at the first frame from
/// the 30th where the vehicle the second lands ahead of drives at full speed (80 % of its
/// type's top speed or more).
fn hostile_run(put: bool) -> Hostile {
    let (net, day) = city();
    let mut host = EmbHost::new(&net, day);
    let mut a = core(&net, &host, 2, true);
    let (mut fin, mut oa) = (FrameIn::default(), FrameOut::default());
    let mut hb: Vec<Handback> = Vec::new();
    let mut r = Hostile {
        importable: true,
        ..Hostile::default()
    };
    let mut at = None;
    let mut hard0 = 0;
    for f in 0..400 {
        if at.is_some_and(|a| f >= a + 20) {
            break;
        }
        let t = f as f64 * FRAME_S;
        let known: Vec<Handback> = hb
            .iter()
            .copied()
            .filter(|h| h.trip.0 < 1_000_000)
            .collect();
        host.frame_input(t, FRAME_S, &known, &mut fin);
        if at.is_none() && f >= 30 {
            let puts = hostile_puts(&host, &hb);
            if let Place::Road { offset_m, .. } = puts[1].place {
                let len = puts[1].vehicle.length_m;
                if let Some(h) = hb.iter().find(|h| match h.place {
                    Place::Road { offset_m: o, .. } => (o - (offset_m - 1.0 - len)).abs() < 1e-4,
                    _ => false,
                }) {
                    r.behind = (h.trip.0, h.speed_m_s, f32::NAN);
                }
            }
            if r.behind.1 >= 0.8 * host.trips()[0].vehicle.top_speed_m_s {
                at = Some(f);
                r.at = f;
            }
        }
        if at == Some(f) {
            hard0 = a.output().stats.hard_brakes;
        }
        if at == Some(f) && put {
            let puts = hostile_puts(&host, &hb);
            a.begin_frame(&fin.lights, &fin.routes);
            let o0 = a.emb_stats().puts_overlapping;
            for (k, p) in puts.iter().enumerate() {
                r.accepted[k] = a.put(p).is_ok();
            }
            // 18.20: the puts are classified when they are inserted, at the next phase.
            a.advance(fin.dt);
            r.counted = a.emb_stats().puts_overlapping - o0;
            r.exempt = a.emb_overlap_exempt(puts[0].trip);
            hb.clear();
            a.handback(&mut hb);
            let reports: Vec<_> = a
                .reports()
                .iter()
                .copied()
                .filter(|r| r.trip.0 < 1_000_000)
                .collect();
            host.on_reports(&reports);
            // Importable: an emptied core takes the records alone, and hands them back.
            let imports: Vec<_> = hb
                .iter()
                .map(|h| match puts.iter().find(|p| p.trip == h.trip) {
                    Some(p) => embedded::VehicleImport {
                        place: h.place,
                        speed_m_s: h.speed_m_s,
                        entering: false,
                        ..*p
                    },
                    None => host.import_of(h),
                })
                .collect();
            let mut b = core(&net, &host, 2, true);
            b.take_over(a.clock(), &imports);
            let mut hb_b = Vec::new();
            b.handback(&mut hb_b);
            r.importable = reexported(&b, &hb_b, &hb);
        } else {
            run_frame(
                &mut a,
                &fin,
                Drive::Ticks,
                TICK_US,
                &mut host,
                &mut oa,
                &mut |_| {},
            );
            let reports: Vec<_> = oa
                .reports
                .iter()
                .copied()
                .filter(|r| r.trip.0 < 1_000_000)
                .collect();
            host.on_reports(&reports);
            hb = std::mem::take(&mut oa.hb);
        }
        if at == Some(f) {
            r.hard_frame = a.output().stats.hard_brakes - hard0;
            r.behind.2 = hb
                .iter()
                .find(|h| h.trip.0 == r.behind.0)
                .map_or(f32::NAN, |h| h.speed_m_s);
        }
        a.check_invariants()
            .unwrap_or_else(|e| panic!("frame {f}: {e}"));
        assert_eq!(overlap_pairs(&hb, 5.78, &a), 0, "frame {f}");
    }
    r.hard_20 = a.output().stats.hard_brakes - hard0;
    r
}

#[test]
fn every_put_is_accepted_even_overlapping() {
    let with = hostile_run(true);
    let without = hostile_run(false);
    println!("hostile puts: with {with:?}; without {without:?}");
    assert_eq!(with.accepted, [true, true]);
    assert_eq!(with.counted, 1, "the overlapping put is counted once");
    assert!(with.exempt, "the overlapping put is not exempt");
    assert!(
        with.importable,
        "the state after the puts is not importable"
    );
    assert!(
        with.behind.1 >= 4.0,
        "the second put is not ahead of a fast vehicle"
    );
}

/// 18.7, 18.16: a vehicle standing at its line in a lane that does not reach its next segment,
/// with a vehicle standing beside it in the lane that does (no lane change left to it), is
/// reported "cannot continue" when it has stood there the step's wait (180 s), and again at
/// every further wait; it stays the step's; once the host gives a route its lane reaches, the
/// reports stop.
#[test]
fn cannot_continue_is_reported_and_the_vehicle_stays() {
    use embedded::{Route, VehicleImport, VehicleKey};
    let (net, day) = city();
    let host = EmbHost::new(&net, day);
    let n = &host.net;
    let reach = |lane: u32| -> Vec<u32> {
        n.movements_of_lane(lane)
            .iter()
            .map(|&m| n.edge_to[n.movements[m as usize].edge as usize])
            .collect()
    };
    // A node with two lanes where lane 1 reaches a next node that lane 0 does not.
    let (node, wrong_next, right_next) = (0..n.node_lanes.len() as u32)
        .filter(|&x| n.node_lanes[x as usize] >= 2)
        .find_map(|x| {
            let (r0, r1) = (reach(n.lane_of(x, 0)), reach(n.lane_of(x, 1)));
            let only1 = r1.iter().copied().find(|t| !r0.contains(t))?;
            Some((x, only1, *r0.first()?))
        })
        .expect("a node whose lanes reach different nodes");
    let len = n.lanes[n.lane_of(node, 0) as usize].length;
    let seg = n.node_segment[node as usize];
    let direction = if node.is_multiple_of(2) {
        Direction::AToB
    } else {
        Direction::BToA
    };
    let vehicle = host.trips()[0].vehicle;
    let route_to = |to: u32| {
        let mut r = Route::default();
        r.next[0] = n.node_segment[to as usize];
        r.len = 1;
        r
    };
    let mk = |k: u32, lane: u8, route: Route| VehicleImport {
        key: VehicleKey { slot: k, stamp: 1 },
        trip: TripId(k),
        vehicle,
        place: Place::Road {
            segment: seg,
            direction,
            lane,
            offset_m: len - 1.0,
        },
        speed_m_s: 0.0,
        route,
        entering: false,
    };
    let mut a = core(&net, &host, 2, true);
    let c = a.clock();
    // X in lane 0 wants a node only lane 1 reaches; Y beside it in lane 1, its route ended.
    a.take_over(
        c,
        &[mk(1, 0, route_to(wrong_next)), mk(2, 1, Route::default())],
    );
    let mut at = Vec::new();
    let mut hb = Vec::new();
    for f in 0..70u64 {
        a.begin_frame(&[], &[]);
        a.advance(SimDuration(8_000_000));
        let k = a
            .reports()
            .iter()
            .filter(|r| r.trip == TripId(1) && r.kind == embedded::ReportKind::CannotContinue)
            .count();
        assert!(k <= 1, "reported more than once in frame {f}");
        if k == 1 {
            at.push(f);
        }
        hb.clear();
        a.handback(&mut hb);
        let x = hb
            .iter()
            .find(|h| h.trip == TripId(1))
            .expect("X is still the step's");
        assert!(
            matches!(x.place, Place::Road { lane: 0, .. }),
            "X left its lane"
        );
        assert!(x.speed_m_s < 0.1, "X does not stand");
    }
    let wait = 180.0 / 8.0;
    println!("cannot continue: reported in frames {at:?} of 70 (a wait is {wait} frames)");
    assert_eq!(at.len(), 3, "once per wait");
    assert!(at[0] as f64 >= wait - 1.0 && at[0] as f64 <= wait + 1.0);
    for w in at.windows(2) {
        let d = (w[1] - w[0]) as f64;
        assert!((d - wait).abs() <= 1.0, "the reports are a wait apart");
    }
    // The host answers with a route its lane reaches: no more reports.
    let update = embedded::RouteUpdate {
        trip: TripId(1),
        route: route_to(right_next),
    };
    for _ in 0..5 {
        a.begin_frame(&[], &[update]);
        a.advance(SimDuration(8_000_000));
        assert!(a
            .reports()
            .iter()
            .all(|r| r.kind != embedded::ReportKind::CannotContinue));
    }
}

/// 18.17: a put outside a frame (before the first `begin_frame`, or after a take-over and
/// before the next `begin_frame`) is refused with an error value, without a panic and without
/// a report. Inside a frame it is accepted: after `begin_frame`, between two phases, and after
/// `advance` (12.12: the host's lot code after the call). 18.20: the puts waiting at a
/// take-over are inserted first and handed back.
#[test]
fn a_put_outside_a_frame_is_refused() {
    use embedded::{PlaceError, Route, VehicleImport, VehicleKey};
    let (net, day) = city();
    let host = EmbHost::new(&net, day);
    let n = &host.net;
    let node = (0..n.node_lanes.len() as u32)
        .find(|&x| n.node_lanes[x as usize] >= 1 && n.lanes[n.lane_of(x, 0) as usize].length > 80.0)
        .expect("a lane of more than 80 m");
    let len = n.lanes[n.lane_of(node, 0) as usize].length;
    let seg = n.node_segment[node as usize];
    let direction = if node.is_multiple_of(2) {
        Direction::AToB
    } else {
        Direction::BToA
    };
    let vehicle = host.trips()[0].vehicle;
    let mk = |k: u32| VehicleImport {
        key: VehicleKey { slot: k, stamp: 1 },
        trip: TripId(k),
        vehicle,
        place: Place::Road {
            segment: seg,
            direction,
            lane: 0,
            offset_m: len - 1.0 - 12.0 * k as f32,
        },
        speed_m_s: 0.0,
        route: Route::default(),
        entering: true,
    };
    let mut a = core(&net, &host, 2, true);
    assert_eq!(a.put(&mk(1)), Err(PlaceError::OutsideFrame));
    assert!(a.reports().is_empty());
    let c = a.clock();
    a.take_over(c, &[]);
    assert_eq!(a.put(&mk(2)), Err(PlaceError::OutsideFrame));
    a.begin_frame(&[], &[]);
    assert_eq!(a.put(&mk(3)), Ok(()));
    a.frame_ticks_left(8);
    EmbeddedStep::tick_decide(&mut a);
    assert_eq!(a.put(&mk(4)), Ok(()));
    EmbeddedStep::tick_move(&mut a);
    EmbeddedStep::tick_commit(&mut a);
    a.advance(SimDuration(7_000_000));
    assert_eq!(a.put(&mk(5)), Ok(()));
    assert!(a
        .reports()
        .iter()
        .all(|r| !matches!(r.kind, embedded::ReportKind::NotPlaced(_))));
    let mut hb = Vec::new();
    a.handback(&mut hb);
    let trips: Vec<u32> = hb.iter().map(|h| h.trip.0).collect();
    assert_eq!(trips, vec![3, 4, 5]);
    let imports: Vec<VehicleImport> = hb
        .iter()
        .map(|h| VehicleImport {
            key: h.key,
            trip: h.trip,
            vehicle,
            place: h.place,
            speed_m_s: h.speed_m_s,
            route: Route::default(),
            entering: false,
        })
        .collect();
    let c = a.clock();
    a.take_over(c, &imports);
    assert_eq!(a.put(&mk(6)), Err(PlaceError::OutsideFrame));
    let mut hb2 = Vec::new();
    a.handback(&mut hb2);
    assert_eq!(hb, hb2, "the puts waiting at the take-over are kept");
    assert_eq!(a.emb_stats().puts_outside_frame, 3);
}

/// How a box vehicle with its rear on its entry lane comes to the step (18.18).
#[derive(Clone, Copy, Debug, PartialEq)]
enum BoxRearWay {
    /// From the record alone into an empty core (a take-over without a hit).
    Record,
    /// A take-over with a hit for another vehicle and misses for these two.
    CacheMiss,
    /// Put by the host inside a frame.
    Put,
}

/// 18.18: a vehicle X in a box 1 m along its movement, so that its rear is on the end of its
/// entry lane, and a vehicle Y behind it on that lane, driving toward it to take another
/// movement from the lane (so that X is not ahead of it on its own way). Y must stay behind
/// X's rear at every tick, however X came to the step. Returns the smallest gap from Y's front
/// to X's rear seen while X's rear was on the lane, metres.
fn box_rear_run(way: BoxRearWay) -> f32 {
    use embedded::{Route, VehicleImport, VehicleKey};
    let (net, day) = city();
    let host = EmbHost::new(&net, day);
    let n = &host.net;
    let vehicle = host.trips()[0].vehicle;
    let len = vehicle.length_m;
    // A movement whose box is longer than a vehicle and whose entry lane is long, and another
    // movement from that lane to another node.
    let (j, m, m2) = (0..n.junctions.len() as u32)
        .find_map(|j| {
            let jc = &n.junctions[j as usize];
            let ms = jc.mov_off..jc.mov_off + jc.mov_len;
            ms.clone().find_map(|m| {
                let mv = &n.movements[m as usize];
                if n.lanes[mv.lane as usize].length <= len + 2.0
                    || n.lanes[mv.from_lane as usize].length <= 40.0
                {
                    return None;
                }
                let to = n.lanes[mv.to_lane as usize].node;
                ms.clone()
                    .find(|&q| {
                        let o = &n.movements[q as usize];
                        o.from_lane == mv.from_lane && n.lanes[o.to_lane as usize].node != to
                    })
                    .map(|q| (j, m, q))
            })
        })
        .expect("two movements from one long lane, one with a long box");
    let mv = n.movements[m as usize];
    let from = mv.from_lane;
    let node = n.lanes[from as usize].node;
    let lane_no = (0..n.node_lanes[node as usize])
        .find(|&k| n.lane_of(node, k) == from)
        .unwrap();
    let ll = n.lanes[from as usize].length;
    let to_node = n.lanes[mv.to_lane as usize].node;
    let mut route = Route::default();
    route.next[0] = n.node_segment[to_node as usize];
    route.len = 1;
    let sx = 1.0f32;
    let rear = ll - (len - sx);
    let x = VehicleImport {
        key: VehicleKey { slot: 1, stamp: 1 },
        trip: TripId(1),
        vehicle,
        place: Place::Box {
            junction: j,
            turn: mv.turn,
            offset_m: sx,
        },
        speed_m_s: 0.0,
        route,
        entering: false,
    };
    let direction = if node.is_multiple_of(2) {
        Direction::AToB
    } else {
        Direction::BToA
    };
    let mut route_y = Route::default();
    route_y.next[0] =
        n.node_segment[n.lanes[n.movements[m2 as usize].to_lane as usize].node as usize];
    route_y.len = 1;
    let y = VehicleImport {
        key: VehicleKey { slot: 2, stamp: 1 },
        trip: TripId(2),
        route: route_y,
        place: Place::Road {
            segment: n.node_segment[node as usize],
            direction,
            lane: lane_no,
            offset_m: rear - 6.0,
        },
        speed_m_s: 3.0,
        ..x
    };
    let mut a = core(&net, &host, 2, true);
    let c = a.clock();
    match way {
        BoxRearWay::Record => a.take_over(c, &[x, y]),
        BoxRearWay::CacheMiss => {
            // Z, far away, handed out and taken back with a hit; X and Y are misses.
            let far = (0..n.node_lanes.len() as u32)
                .find(|&q| {
                    q / 2 != node / 2
                        && q / 2 != to_node / 2
                        && n.node_lanes[q as usize] >= 1
                        && n.lanes[n.lane_of(q, 0) as usize].length > 20.0
                })
                .unwrap();
            let z = VehicleImport {
                key: VehicleKey { slot: 3, stamp: 1 },
                trip: TripId(3),
                place: Place::Road {
                    segment: n.node_segment[far as usize],
                    direction: if far.is_multiple_of(2) {
                        Direction::AToB
                    } else {
                        Direction::BToA
                    },
                    lane: 0,
                    offset_m: 5.0,
                },
                speed_m_s: 0.0,
                route: Route::default(),
                ..x
            };
            a.take_over(c, &[z]);
            a.begin_frame(&[], &[]);
            a.advance(SimDuration(8_000_000));
            let mut hb = Vec::new();
            a.handback(&mut hb);
            let zb = hb[0];
            let z2 = VehicleImport {
                place: zb.place,
                speed_m_s: zb.speed_m_s,
                ..z
            };
            let c = a.clock();
            a.take_over(c, &[z2, x, y]);
            assert_eq!(a.emb_stats().cache_hits, 1);
        }
        BoxRearWay::Put => {
            a.take_over(c, &[]);
        }
    }
    a.begin_frame(&[], &[]);
    if way == BoxRearWay::Put {
        a.put(&x).unwrap();
        a.put(&y).unwrap();
    }
    a.frame_ticks_left(8);
    let mut min_gap = f32::INFINITY;
    let mut hb = Vec::new();
    for t in 0..8 {
        EmbeddedStep::tick_decide(&mut a);
        EmbeddedStep::tick_move(&mut a);
        EmbeddedStep::tick_commit(&mut a);
        hb.clear();
        a.handback(&mut hb);
        let hx = hb.iter().find(|h| h.trip == TripId(1)).map(|h| h.place);
        let hy = hb.iter().find(|h| h.trip == TripId(2)).map(|h| h.place);
        let x_off = match hx {
            Some(Place::Box {
                junction,
                turn,
                offset_m,
            }) if junction == j && turn == mv.turn => offset_m,
            _ => continue,
        };
        if x_off >= len {
            continue;
        }
        let y_front = match hy {
            Some(Place::Road {
                segment, offset_m, ..
            }) if segment == n.node_segment[node as usize] => offset_m,
            _ => continue,
        };
        let gap = ll - (len - x_off) - y_front;
        min_gap = min_gap.min(gap);
        assert!(
            gap >= -1e-3,
            "{way:?}, tick {t}: Y's front {y_front} m is past X's rear {} m",
            ll - (len - x_off)
        );
    }
    min_gap
}

#[test]
fn a_box_vehicle_with_its_rear_on_the_entry_lane() {
    for way in [BoxRearWay::Record, BoxRearWay::CacheMiss, BoxRearWay::Put] {
        let g = box_rear_run(way);
        println!("18.18, {way:?}: the smallest gap behind X's rear {g:.2} m");
        assert!(g < 3.0, "{way:?}: Y never came near X's rear ({g} m)");
    }
}

/// How the vehicles at one offset come to the step (18.21).
#[derive(Clone, Copy, Debug)]
enum GivenWay {
    /// Put in one frame, in the order given.
    Put,
    /// Taken over from records in the order given, into an empty core.
    TakeOver,
}

/// 18.21: vehicles at one offset of a lane keep the order the host gave them; the first given
/// is ahead (the head). The trips are given with their ids falling (30, 20, 10), so that the
/// old tie-break, by trip id, would put the last given ahead. Checks the lane's list at once
/// and, after two frames, that the first given has gone furthest. Returns the list's trips.
fn given_order_run(way: GivenWay, count: usize) -> Vec<u32> {
    use embedded::{Route, VehicleImport, VehicleKey};
    use traffic_core::state::Phase;
    let (net, day) = city();
    let host = EmbHost::new(&net, day);
    let n = &host.net;
    let node = (0..n.node_lanes.len() as u32)
        .find(|&x| n.node_lanes[x as usize] >= 1 && n.lanes[n.lane_of(x, 0) as usize].length > 80.0)
        .expect("a lane of more than 80 m");
    let len = n.lanes[n.lane_of(node, 0) as usize].length;
    let seg = n.node_segment[node as usize];
    let direction = if node.is_multiple_of(2) {
        Direction::AToB
    } else {
        Direction::BToA
    };
    let vehicle = host.trips()[0].vehicle;
    let given: Vec<u32> = [30, 20, 10][..count].to_vec();
    let mk = |t: u32| VehicleImport {
        key: VehicleKey { slot: t, stamp: 1 },
        trip: TripId(t),
        vehicle,
        place: Place::Road {
            segment: seg,
            direction,
            lane: 0,
            offset_m: len * 0.5,
        },
        speed_m_s: 0.0,
        route: Route::default(),
        entering: false,
    };
    let mut a = core(&net, &host, 2, true);
    let c = a.clock();
    match way {
        GivenWay::Put => {
            a.take_over(c, &[]);
            a.begin_frame(&[], &[]);
            for &t in &given {
                assert_eq!(a.put(&mk(t)), Ok(()));
            }
        }
        GivenWay::TakeOver => {
            let records: Vec<VehicleImport> = given.iter().map(|&t| mk(t)).collect();
            a.take_over(c, &records);
            a.begin_frame(&[], &[]);
        }
    }
    a.advance(SimDuration(TICK_US));
    let slot = |a: &Core, t: u32| {
        (0..a.veh.len())
            .find(|&i| a.veh[i].phase == Phase::Driving && a.veh[i].trip.trip.0 == t)
            .unwrap_or_else(|| panic!("trip {t} is not on the road"))
    };
    let lane = a.veh[slot(&a, given[0])].lane;
    let listed: Vec<u32> = a
        .lists
        .lane(lane)
        .iter()
        .map(|&i| a.veh[i as usize].trip.trip.0)
        .filter(|t| given.contains(t))
        .collect();
    for _ in 0..2 {
        a.begin_frame(&[], &[]);
        a.advance(SimDuration((FRAME_S * 1e6) as u64));
    }
    let s: Vec<f32> = given.iter().map(|&t| a.veh[slot(&a, t)].s).collect();
    assert!(
        s[1..].iter().all(|&x| s[0] > x),
        "{way:?}, {count}: the first given is not the furthest along after two frames: {s:?}"
    );
    listed
}

#[test]
fn vehicles_at_one_offset_keep_the_order_given() {
    for way in [GivenWay::Put, GivenWay::TakeOver] {
        assert_eq!(given_order_run(way, 2), vec![30, 20], "{way:?}, two");
        assert_eq!(given_order_run(way, 3), vec![30, 20, 10], "{way:?}, three");
    }
}

/// E7 (19.5 and 19.7 completed for puts): a put that lands ahead of a vehicle holding a grant
/// out of its lane takes that grant back at once (the vehicle asks again behind it). On the
/// city: the first vehicle at a frame boundary holding such a grant that can still stop before
/// its line with a wide margin gets a put 0.5 m ahead of it, on its route; after the put's
/// flush (the next decide) it holds no grant. Would prove it wrong: the grant kept, or no give-back counted.
#[test]
fn a_put_ahead_of_a_grant_holder_takes_its_grant_back() {
    use traffic_core::state::Phase;
    let (net, day) = city();
    let mut host = EmbHost::new(&net, day);
    let mut a = core(&net, &host, 2, true);
    let (mut fin, mut oa) = (FrameIn::default(), FrameOut::default());
    let mut hb_prev: Vec<Handback> = Vec::new();
    let mut found = None;
    for f in 0..FRAMES {
        host.frame_input(f as f64 * FRAME_S, FRAME_S, &hb_prev, &mut fin);
        run_frame(
            &mut a,
            &fin,
            Drive::Ticks,
            TICK_US,
            &mut host,
            &mut oa,
            &mut |_| {},
        );
        host.on_reports(&oa.reports);
        std::mem::swap(&mut hb_prev, &mut oa.hb);
        found = (0..a.veh.len()).find(|&i| {
            let v = &a.veh[i];
            if v.phase != Phase::Driving || v.ncommit == 0 {
                return false;
            }
            let lane = &a.net.lanes[v.lane as usize];
            let dist = lane.length - v.s;
            // It can still stop before its line, with a wide margin.
            !lane.is_box()
                && a.net.movements[v.commits[0] as usize].from_lane == v.lane
                && dist > 5.0
                && v.v * v.v / v.trip.vehicle.braking_m_s2 < dist
                && hb_prev.iter().any(|h| h.trip == v.trip.trip)
        });
        if found.is_some() {
            break;
        }
    }
    let i = found.expect("a vehicle standing at its line with a grant");
    let trip = a.veh[i].trip.trip;
    let h = *hb_prev.iter().find(|h| h.trip == trip).unwrap();
    let mut p = host.import_of(&h);
    p.key = embedded::VehicleKey {
        slot: 900_000,
        stamp: 1,
    };
    p.trip = TripId(900_000);
    p.entering = true;
    if let Place::Road { offset_m, .. } = &mut p.place {
        *offset_m += 0.5;
    }
    let f = hb_prev.len() as f64;
    host.frame_input(f * FRAME_S, FRAME_S, &hb_prev, &mut fin);
    a.begin_frame(&fin.lights, &fin.routes);
    assert_eq!(a.put(&p), Ok(()));
    let before = a.emb_stats().put_give_backs;
    a.frame_ticks_left(1);
    a.tick_decide();
    assert_eq!(a.veh[i].trip.trip, trip);
    assert_eq!(a.veh[i].ncommit, 0, "the grant was kept behind the put");
    assert!(a.emb_stats().put_give_backs > before);
}

/// The city after `frames` frames of the mock host: the step, the host and the last hand-back.
fn city_after(frames: u64) -> (Network, EmbHost, Core, Vec<Handback>) {
    let (net, day) = city();
    let mut host = EmbHost::new(&net, day);
    let mut a = core(&net, &host, 2, true);
    let (mut fin, mut oa) = (FrameIn::default(), FrameOut::default());
    let mut hb_prev: Vec<Handback> = Vec::new();
    for f in 0..frames {
        host.frame_input(f as f64 * FRAME_S, FRAME_S, &hb_prev, &mut fin);
        run_frame(
            &mut a,
            &fin,
            Drive::Ticks,
            TICK_US,
            &mut host,
            &mut oa,
            &mut |_| {},
        );
        host.on_reports(&oa.reports);
        std::mem::swap(&mut hb_prev, &mut oa.hb);
    }
    (net, host, a, hb_prev)
}

/// CONTRACT 23.6 and 23.10: an offset outside its lane is accepted on import, beyond the stop
/// value and before the start, and handed back unconverted. The vehicle is never moved back:
/// past its line it waits there and goes on into its movement when granted; before the start
/// it drives on. Would prove it wrong: a refusal, a different offset handed back, an offset
/// that falls while it is on that lane, a speed not finite, or the vehicle still on that lane
/// after 60 frames.
#[test]
fn an_offset_outside_the_lane_is_accepted() {
    let (net, mut host, a, hb) = city_after(40);
    let lane_len = |h: &Handback| match h.place {
        Place::Road {
            segment,
            direction,
            lane,
            ..
        } => {
            let node = 2 * host_seg_index(&host, segment) + direction.index() as u32;
            Some(host.net.lanes[host.net.lane_of(node, lane) as usize].length)
        }
        _ => None,
    };
    // A vehicle on a road lane, with a route through a movement beyond it.
    let h = *hb
        .iter()
        .find(|h| {
            lane_len(h).is_some()
                && a.veh
                    .iter()
                    .any(|v| v.trip.trip == h.trip && v.route_len > 1)
        })
        .expect("a road vehicle with a route");
    let len = lane_len(&h).unwrap();
    for off in [len + 1.5, -3.0] {
        let mut b = core(&net, &host, 2, true);
        let mut imp = host.import_of(&h);
        imp.entering = false;
        if let Place::Road { offset_m, .. } = &mut imp.place {
            *offset_m = off;
        }
        b.take_over(a.clock(), &[imp]);
        let mut out = Vec::new();
        b.handback(&mut out);
        assert_eq!(out.len(), 1, "{off}: refused");
        assert_eq!(
            out[0].place, imp.place,
            "{off}: not handed back unconverted"
        );
        let mut fin = FrameIn::default();
        let mut last = off;
        let mut left = false;
        // E20: the host takes each arrival one frame after its report.
        let mut taken: Vec<TripId> = Vec::new();
        for f in 0..60u64 {
            host.frame_input((40 + f) as f64 * FRAME_S, FRAME_S, &out, &mut fin);
            b.begin_frame(&fin.lights, &fin.routes);
            for t in taken.drain(..) {
                b.arrival_taken(t);
            }
            b.advance(SimDuration((FRAME_S * 1e6) as u64));
            taken.extend(
                b.reports()
                    .iter()
                    .filter(|r| r.kind == embedded::ReportKind::ReachedStop)
                    .map(|r| r.trip),
            );
            out.clear();
            b.handback(&mut out);
            let Some(x) = out.iter().find(|x| x.trip == h.trip) else {
                left = true;
                break;
            };
            assert!(x.speed_m_s.is_finite(), "{off}: speed {}", x.speed_m_s);
            match x.place {
                Place::Road {
                    segment,
                    direction,
                    lane,
                    offset_m,
                } if (segment, direction, lane) == road_key(imp.place) => {
                    assert!(
                        offset_m >= last,
                        "{off}: moved back from {last} to {offset_m}"
                    );
                    last = offset_m;
                }
                _ => {
                    left = true;
                    break;
                }
            }
        }
        assert!(left, "{off}: still on its lane after 60 frames, at {last}");
    }
}

fn road_key(p: Place) -> (u32, Direction, u8) {
    match p {
        Place::Road {
            segment,
            direction,
            lane,
            ..
        } => (segment, direction, lane),
        _ => (u32::MAX, Direction::AToB, u8::MAX),
    }
}

fn host_seg_index(host: &EmbHost, segment: u32) -> u32 {
    host.net
        .segment_ids
        .iter()
        .position(|&x| x == segment)
        .expect("a segment of the network") as u32
}

/// CONTRACT 23.7: a movement of no length (a bend: the host joins two segments with no
/// junction of its own) is never a place handed back. Under 23.27 a vehicle crossing it is handed
/// back at its position, `front_m` behind its front along its path: on the lane it left while
/// that point is behind the box, at the exit lane's 0 while it is in the box. Since 23.44 the box
/// is a turn in place (1 mm), so a vehicle crossing it has its front in the box or already on the
/// exit lane with its body behind; both are checked. On the city, every movement of the busiest
/// unsignalled junction is given length 0. Would prove it wrong: such a box longer than 1 mm, a
/// hand-back in a box of that junction, a vehicle crossing one handed back anywhere but at its
/// position, or the crossing never met in 150 frames.
#[test]
fn a_movement_of_no_length_is_handed_back_on_its_exit_lane() {
    use traffic_core::state::Phase;
    let (net, day) = city();
    let mut host = EmbHost::new(&net, day);
    // The unsignalled junction with the most movements.
    let n = &host.net;
    let j = (0..n.junctions.len())
        .filter(|&j| n.junctions[j].signal == u32::MAX)
        .max_by_key(|&j| (n.junctions[j].mov_len, std::cmp::Reverse(j)))
        .expect("an unsignalled junction") as u32;
    let mut lengths = host.lane_lengths();
    let mut zeroed = 0;
    for t in &mut lengths.turns {
        if t.junction == j {
            t.length_m = 0.0;
            zeroed += 1;
        }
    }
    assert!(zeroed > 0);
    let mut a = Core::new(
        Config {
            tick_s: 1.0,
            threads: 2,
            max_vehicles: 4096,
            ..Config::default()
        },
        Rules::lane3(SignalKind::Pressure),
    );
    a.build_embedded(&net, &lengths);
    let of_j = |a: &Core, l: u32| {
        let ln = &a.net.lanes[l as usize];
        ln.is_box() && a.net.movements[ln.movement as usize].junction == j
    };
    let boxes = (0..a.net.lanes.len() as u32)
        .filter(|&l| of_j(&a, l))
        .count();
    assert!(boxes > 0);
    for l in (0..a.net.lanes.len() as u32).filter(|&l| of_j(&a, l)) {
        assert_eq!(
            a.net.lanes[l as usize].length, 0.001,
            "23.44: box {l} is not in place"
        );
    }
    let (mut fin, mut oa) = (FrameIn::default(), FrameOut::default());
    let mut hb_prev: Vec<Handback> = Vec::new();
    let mut met = 0;
    for f in 0..150u64 {
        host.frame_input(f as f64 * FRAME_S, FRAME_S, &hb_prev, &mut fin);
        run_frame(
            &mut a,
            &fin,
            Drive::Ticks,
            TICK_US,
            &mut host,
            &mut oa,
            &mut |_| {},
        );
        host.on_reports(&oa.reports);
        for h in &oa.hb {
            assert!(
                !matches!(h.place, Place::Box { junction, .. } if junction == j),
                "frame {f}: handed back in a box of no length: {h:?}"
            );
        }
        for v in a.veh.iter().filter(|v| v.phase == Phase::Driving) {
            let back = v.trip.vehicle.front_m;
            // The box of junction `j` its front is in, or that its body still crosses from the
            // exit lane; `p`: its position measured from that box's start.
            let (bx, p) = if of_j(&a, v.lane) {
                (v.lane, v.s - back)
            } else if v.s < back {
                let bx = if v.prev_lane != u32::MAX && a.net.lanes[v.prev_lane as usize].is_box() {
                    v.prev_lane
                } else if v.rear_mov != u32::MAX {
                    a.net.movements[v.rear_mov as usize].lane
                } else {
                    continue;
                };
                if !of_j(&a, bx)
                    || a.net.movements[a.net.lanes[bx as usize].movement as usize].to_lane != v.lane
                {
                    continue;
                }
                (bx, a.net.lanes[bx as usize].length + v.s - back)
            } else {
                continue;
            };
            let mv = &a.net.movements[a.net.lanes[bx as usize].movement as usize];
            let in_it = p >= 0.0;
            let from = &a.net.lanes[if in_it { mv.to_lane } else { mv.from_lane } as usize];
            let want = if in_it { 0.0 } else { from.length + p };
            if want < 0.0 {
                // Its position lies beyond the lane before the box: not this test's case.
                continue;
            }
            let h = oa.hb.iter().find(|h| h.trip == v.trip.trip).unwrap();
            match h.place {
                Place::Road {
                    segment,
                    lane,
                    offset_m,
                    ..
                } => {
                    assert_eq!(segment, a.net.node_segment[from.node as usize]);
                    assert_eq!(lane, from.lane_no);
                    assert!((offset_m - want).abs() < 1e-3, "{offset_m} against {want}");
                }
                p => {
                    panic!("frame {f}: a vehicle crossing a box of no length handed back at {p:?}")
                }
            }
            met += 1;
        }
        std::mem::swap(&mut hb_prev, &mut oa.hb);
    }
    assert!(
        met > 0,
        "no vehicle was crossing a box of no length at a frame's end"
    );
    println!("vehicle-frames crossing a box of no length at a frame's end: {met}");
}

/// The vehicle's front can reach the next box while its reference point is still on the
/// road before a plain join. The hand-back must follow that join onto the upstream road.
#[test]
fn handback_across_a_short_road_and_a_plain_join() {
    let grid = grid(4, 1, 100.0, 2, &[], false);
    let mut lengths = embedded::LaneLengths::default();
    lengths.roads.push(embedded::RoadLaneLength {
        segment: 1,
        direction: Direction::AToB,
        lane: 0,
        length_m: 1.0,
    });
    let join = &grid.net.junctions[1];
    let turn = join
        .turns
        .iter()
        .position(|t| {
            t.from_segment == SegmentId(0) && t.to_segment == SegmentId(1) && t.from_lane == 0
        })
        .unwrap();
    lengths.turns.push(embedded::TurnLength {
        junction: join.id.0,
        turn: turn as u32,
        length_m: 0.0,
    });
    let mut core = Core::new(
        Config {
            tick_s: 0.1,
            max_vehicles: 4,
            ..Config::default()
        },
        Rules::lane3(SignalKind::Pressure),
    );
    core.build_embedded(&grid.net, &lengths);
    let upstream = core.net.lane_of(0, 0);
    let upstream_len = core.net.lanes[upstream as usize].length;
    let mut route = embedded::Route::default();
    route.next[..2].copy_from_slice(&[1, 2]);
    route.len = 2;
    let mut vehicle = trip(0, 0, &[0], 6.0).vehicle;
    vehicle.front_m = 3.0;
    let car = embedded::VehicleImport {
        key: embedded::VehicleKey { slot: 0, stamp: 1 },
        trip: TripId(0),
        vehicle,
        place: Place::Road {
            segment: 0,
            direction: Direction::AToB,
            lane: 0,
            offset_m: upstream_len - 1.5,
        },
        speed_m_s: 1.0,
        route,
        entering: false,
    };
    core.take_over(core.clock(), &[car]);
    assert!(core.reports().is_empty(), "{:?}", core.reports());
    core.begin_frame(&[], &[]);
    core.advance(SimDuration(100_000));

    let v = core
        .veh
        .iter()
        .find(|v| v.phase == traffic_core::state::Phase::Driving)
        .unwrap();
    assert!(core.net.lanes[v.lane as usize].is_box());
    assert!(v.s > 0.5 && v.s < vehicle.front_m - 1.0, "{v:?}");

    let mut out = Vec::new();
    core.handback(&mut out);
    let expected = upstream_len + (v.s + 1.0 - vehicle.front_m);
    assert_eq!(
        out[0].place,
        Place::Road {
            segment: 0,
            direction: Direction::AToB,
            lane: 0,
            offset_m: expected,
        }
    );
    assert!(out[0].released);
    assert!(core.set_route(car.trip, &car.route));

    // With the front just across the plain join, a lane change clears prev_lane
    // but keeps the recorded movement that brought it onto this road.
    let mut car = car;
    car.place = Place::Road {
        segment: 0,
        direction: Direction::AToB,
        lane: 0,
        offset_m: upstream_len - 2.5,
    };
    core.take_over(core.clock(), &[car]);
    let v = core
        .veh
        .iter_mut()
        .find(|v| v.phase == traffic_core::state::Phase::Driving)
        .unwrap();
    let sibling = core.net.lane_of(2, 1);
    assert_eq!(v.lane, core.net.lane_of(2, 0));
    assert_ne!(v.rear_mov, traffic_core::rules::NONE);
    v.lane = sibling;
    v.prev_lane = traffic_core::rules::NONE;

    out.clear();
    core.handback(&mut out);
    assert_eq!(out[0].place, car.place);
    assert!(out[0].released);
}

/// A long road lane of the city: (segment, direction, its length).
fn long_lane(host: &EmbHost) -> (u32, Direction, f32) {
    let n = &host.net;
    let node = (0..n.node_lanes.len() as u32)
        .find(|&x| {
            n.node_lanes[x as usize] >= 1 && n.lanes[n.lane_of(x, 0) as usize].length > 120.0
        })
        .expect("a lane of more than 120 m");
    let direction = if node.is_multiple_of(2) {
        Direction::AToB
    } else {
        Direction::BToA
    };
    (
        n.node_segment[node as usize],
        direction,
        n.lanes[n.lane_of(node, 0) as usize].length,
    )
}

fn road_import(
    host: &EmbHost,
    t: u32,
    seg: u32,
    direction: Direction,
    offset_m: f32,
    speed_m_s: f32,
) -> embedded::VehicleImport {
    embedded::VehicleImport {
        key: embedded::VehicleKey { slot: t, stamp: 1 },
        trip: TripId(t),
        vehicle: host.trips()[0].vehicle,
        place: Place::Road {
            segment: seg,
            direction,
            lane: 0,
            offset_m,
        },
        speed_m_s,
        route: embedded::Route::default(),
        entering: false,
    }
}

/// CONTRACT 23.5, a host-moved vehicle ahead on a lane, and one the host moves between frames.
/// H stands host-moved in the middle of a long lane; F comes behind it at 8 m/s. F brakes and
/// stops behind H's rear; H is never moved, handed back or reported by the step. After 6
/// frames the host takes H over 5 m further on and marks it again; the step holds it there.
/// Would prove it wrong: F's front past H's rear, H moved by the step, H in a hand-back or a
/// report, or H not where the host put it.
#[test]
fn a_host_moved_vehicle_is_an_obstacle_the_step_never_moves() {
    host_moved_run(true);
}

/// E11: the same with the vehicles held over the frames: the host gives H's new place by
/// `take_off` and `put` (a put of a trip held is refused as a duplicate), then
/// `set_host_moved`, without a take-over.
#[test]
fn a_host_moved_vehicle_moved_without_a_take_over() {
    host_moved_run(false);
}

fn host_moved_run(by_take_over: bool) {
    use traffic_core::state::Phase;
    let (net, day) = city();
    let host = EmbHost::new(&net, day);
    let (seg, direction, len) = long_lane(&host);
    let mut a = core(&net, &host, 2, true);
    let hl = host.trips()[0].vehicle.length_m;
    // 23.27: the step holds the front, `front_m` ahead of the host's position.
    let back = host.trips()[0].vehicle.front_m;
    let mut h_at = len * 0.6;
    let h = road_import(&host, 7001, seg, direction, h_at, 0.0);
    let f = road_import(&host, 7002, seg, direction, (h_at - 60.0).max(1.0), 8.0);
    let c = a.clock();
    a.take_over(c, &[h, f]);
    assert!(a.set_host_moved(TripId(7001)));
    let slot = |a: &Core, t: u32| {
        (0..a.veh.len())
            .find(|&i| a.veh[i].phase == Phase::Driving && a.veh[i].trip.trip.0 == t)
            .unwrap_or_else(|| panic!("trip {t} is not on the road"))
    };
    let mut out = Vec::new();
    for frame in 0..14 {
        if frame == 6 {
            // The host moved H 5 m on: it gives it again (F from the step's own record).
            h_at += 5.0;
            let moved = road_import(&host, 7001, seg, direction, h_at, 0.0);
            if by_take_over {
                let fr = *out.iter().find(|x: &&Handback| x.trip.0 == 7002).unwrap();
                let mut f2 = f;
                f2.place = fr.place;
                f2.speed_m_s = fr.speed_m_s;
                let c = a.clock();
                a.take_over(c, &[moved, f2]);
            } else {
                assert!(a.put(&moved).is_err(), "a put of a trip held");
                a.take_off(TripId(7001));
                a.put(&moved).expect("put again after take_off");
            }
            assert!(a.set_host_moved(TripId(7001)));
        }
        a.begin_frame(&[], &[]);
        a.advance(SimDuration((FRAME_S * 1e6) as u64));
        out.clear();
        a.handback(&mut out);
        assert!(out.iter().all(|x| x.trip.0 != 7001), "H handed back");
        assert!(a.reports().iter().all(|r| r.trip.0 != 7001), "H reported");
        let (hi, fi) = (slot(&a, 7001), slot(&a, 7002));
        assert_eq!(
            a.veh[hi].s,
            h_at + back,
            "frame {frame}: H moved by the step"
        );
        if a.veh[fi].lane == a.veh[hi].lane {
            assert!(
                a.veh[fi].s <= h_at + back - hl + 1e-3,
                "frame {frame}: F at {} past H's rear at {}",
                a.veh[fi].s,
                h_at + back - hl
            );
        }
    }
    // F came up behind H and stands there.
    let fi = slot(&a, 7002);
    assert!(
        a.veh[fi].s > h_at - hl - 15.0,
        "F did not come up to H: {}",
        a.veh[fi].s
    );
}

/// CONTRACT 23.5, host-moved vehicles standing at a join (where a lot or a kerb meets a lane:
/// the mock host puts its vehicles there). On the city, from the first 5 join points the host
/// has put a vehicle at (frames 20 on), a host-moved vehicle standing at each is added by a
/// take-over of the step's own records with them; then the city runs on 60 frames, its puts
/// included. No vehicle comes into one of them from behind (the host's own overlapping puts,
/// exempt by 18.12, apart), and the step never moves, hands back or reports them. Would prove
/// it wrong: an overlap, a move, a hand-back or a report.
#[test]
fn host_moved_vehicles_standing_at_a_join() {
    use traffic_core::state::Phase;
    let (net, day) = city();
    let mut host = EmbHost::new(&net, day);
    let mut a = core(&net, &host, 2, true);
    let (mut fin, mut oa) = (FrameIn::default(), FrameOut::default());
    let mut hb: Vec<Handback> = Vec::new();
    let mut joins: Vec<embedded::VehicleImport> = Vec::new();
    let mut f = 0u64;
    while f < FRAMES && joins.len() < 5 {
        host.frame_input(f as f64 * FRAME_S, FRAME_S, &hb, &mut fin);
        run_frame(
            &mut a,
            &fin,
            Drive::Ticks,
            TICK_US,
            &mut host,
            &mut oa,
            &mut |_| {},
        );
        host.on_reports(&oa.reports);
        std::mem::swap(&mut hb, &mut oa.hb);
        f += 1;
        if f < 20 {
            continue;
        }
        for (_, puts) in &oa.put_log {
            for p in puts {
                if matches!(p.place, Place::Road { .. })
                    && joins.len() < 5
                    && joins.iter().all(|j| j.place != p.place)
                {
                    let t = 800_000 + joins.len() as u32;
                    let mut j = *p;
                    j.key = embedded::VehicleKey { slot: t, stamp: 1 };
                    j.trip = TripId(t);
                    j.speed_m_s = 0.0;
                    j.entering = false;
                    joins.push(j);
                }
            }
        }
    }
    assert!(!joins.is_empty(), "no join point put at");
    let mut records: Vec<embedded::VehicleImport> = hb.iter().map(|h| host.import_of(h)).collect();
    records.extend_from_slice(&joins);
    let c = a.clock();
    a.take_over(c, &records);
    let mut at = Vec::new();
    for j in &joins {
        assert!(a.set_host_moved(j.trip));
        let i = (0..a.veh.len())
            .find(|&i| a.veh[i].phase == Phase::Driving && a.veh[i].trip.trip == j.trip)
            .unwrap();
        at.push((i, a.veh[i].lane, a.veh[i].s, a.veh[i].trip.vehicle.length_m));
    }
    for k in 0..60u64 {
        host.frame_input((f + k) as f64 * FRAME_S, FRAME_S, &hb, &mut fin);
        run_frame(
            &mut a,
            &fin,
            Drive::Ticks,
            TICK_US,
            &mut host,
            &mut oa,
            &mut |_| {},
        );
        host.on_reports(&oa.reports);
        std::mem::swap(&mut hb, &mut oa.hb);
        for &(i, lane, s, len) in &at {
            let t = a.veh[i].trip.trip;
            assert!(
                hb.iter().all(|x| x.trip != t),
                "frame {k}: {t:?} handed back"
            );
            assert!(
                oa.reports.iter().all(|r| r.trip != t),
                "frame {k}: {t:?} reported"
            );
            assert_eq!(
                (a.veh[i].lane, a.veh[i].s),
                (lane, s),
                "frame {k}: {t:?} moved"
            );
            for (j, w) in a.veh.iter().enumerate() {
                if j != i
                    && w.phase == Phase::Driving
                    && w.lane == lane
                    && w.s <= s
                    && !a.emb_overlap_exempt(w.trip.trip)
                {
                    assert!(
                        w.s <= s - len + 1e-3,
                        "frame {k}: trip {} at {} overlaps host-moved {t:?} at {s}",
                        w.trip.trip.0,
                        w.s
                    );
                }
            }
        }
    }
    println!("host-moved at a join: {} vehicles", joins.len());
}

/// CONTRACT 23.9: the host's lists are in no order, within a lane either; the import assumes
/// none. The city's records after 60 frames are taken over by two emptied steps, once in the
/// order handed back and once shuffled (vehicles at one place keep their relative order: that
/// order is 18.21's); both then run 20 frames. Would prove it wrong: any difference in the
/// hand-backs.
#[test]
fn the_import_assumes_no_order() {
    let (net, mut host, a, hb) = city_after(60);
    let records: Vec<embedded::VehicleImport> = hb.iter().map(|h| host.import_of(h)).collect();
    let place_key = |p: Place| -> (u8, u32, u32, u8, u32) {
        match p {
            Place::Road {
                segment,
                direction,
                lane,
                offset_m,
            } => (
                0,
                segment,
                direction.index() as u32,
                lane,
                offset_m.to_bits(),
            ),
            Place::Box {
                junction,
                turn,
                offset_m,
            } => (1, junction, turn, 0, offset_m.to_bits()),
            _ => (2, 0, 0, 0, 0),
        }
    };
    let mix = |k: (u8, u32, u32, u8, u32)| {
        let mut h = 0xcbf2_9ce4_8422_2325u64;
        for x in [k.0 as u32, k.1, k.2, k.3 as u32, k.4] {
            h = (h ^ x as u64).wrapping_mul(0x100_0000_01b3);
        }
        h
    };
    let mut shuffled = records.clone();
    shuffled.sort_by_key(|r| mix(place_key(r.place)));
    assert_ne!(
        shuffled.iter().map(|r| r.trip).collect::<Vec<_>>(),
        records.iter().map(|r| r.trip).collect::<Vec<_>>()
    );
    let mut outs = Vec::new();
    for recs in [&records, &shuffled] {
        let mut b = core(&net, &host, 2, true);
        b.take_over(a.clock(), recs);
        let mut out = Vec::new();
        let mut fin = FrameIn::default();
        for f in 0..20u64 {
            host.frame_input((60 + f) as f64 * FRAME_S, FRAME_S, &out, &mut fin);
            b.begin_frame(&fin.lights, &fin.routes);
            b.advance(SimDuration((FRAME_S * 1e6) as u64));
            out.clear();
            b.handback(&mut out);
        }
        outs.push(out);
    }
    assert!(outs[0].len() > 50);
    assert_eq!(
        outs[0], outs[1],
        "the order of the import changed the state"
    );
}

/// CONTRACT 23.14: a frame shorter than the tick. With a 2 s tick and frames of 1.3 s, a frame
/// that advances no tick says so (`Advanced::ticks` 0, time 0) and leaves the hand-back as it
/// was; the accumulator carries the rest, so over 100 frames the time advanced plus the carry
/// is exactly 130 s. Would prove it wrong: a hand-back that changes in a frame without a tick,
/// or time lost or gained.
#[test]
fn a_frame_shorter_than_the_tick() {
    let (net, day) = city();
    let mut host = EmbHost::new(&net, day);
    let mut a = Core::new(
        Config {
            tick_s: 2.0,
            threads: 2,
            max_vehicles: 4096,
            ..Config::default()
        },
        Rules::lane3(SignalKind::Pressure),
    );
    a.build_embedded(&net, &host.lane_lengths());
    let (mut fin, mut oa) = (FrameIn::default(), FrameOut::default());
    let mut hb: Vec<Handback> = Vec::new();
    for f in 0..30u64 {
        host.frame_input(f as f64 * FRAME_S, FRAME_S, &hb, &mut fin);
        run_frame(
            &mut a,
            &fin,
            Drive::Ticks,
            2 * TICK_US,
            &mut host,
            &mut oa,
            &mut |_| {},
        );
        host.on_reports(&oa.reports);
        std::mem::swap(&mut hb, &mut oa.hb);
    }
    assert!(hb.len() > 50);
    let frame_us = 1_300_000u64;
    let c0 = a.clock();
    let mut advanced_us = 0u64;
    let (mut without, mut with) = (0, 0);
    let mut out = hb.clone();
    let mut before = Vec::new();
    for f in 0..100u64 {
        host.frame_input(30.0 * FRAME_S + f as f64 * 1.3, 1.3, &out, &mut fin);
        a.begin_frame(&fin.lights, &fin.routes);
        let adv = a.advance(SimDuration(frame_us));
        advanced_us += adv.time.0;
        std::mem::swap(&mut before, &mut out);
        out.clear();
        a.handback(&mut out);
        if adv.ticks == 0 {
            without += 1;
            assert_eq!(adv.time.0, 0);
            // 23.35 (a): no tick moved them, so every vehicle is handed back at rest, where
            // it was.
            let at_rest: Vec<Handback> = before
                .iter()
                .map(|h| Handback {
                    speed_m_s: 0.0,
                    ..*h
                })
                .collect();
            assert_eq!(
                out, at_rest,
                "frame {f}: the hand-back changed without a tick"
            );
        } else {
            with += 1;
        }
    }
    let c1 = a.clock();
    assert!(
        without > 20 && with > 20,
        "{without} frames without a tick, {with} with"
    );
    assert_eq!(c1.now.0 - c0.now.0, advanced_us);
    assert_eq!(
        advanced_us + c1.carry.0,
        c0.carry.0 + 100 * frame_us,
        "time lost or gained over 100 frames"
    );
}

/// CONTRACT 23.18 (E12, item 1): a host-moved vehicle in a box holds as one on a lane. X stands
/// host-moved in the middle of a box at a junction without a signal, with no route. Y comes on
/// the lane of a movement that crosses X's toward its line, and F on X's own entry lane,
/// wanting X's movement. Over 20 frames: X is never moved, handed back or reported; Y never
/// enters its crossing movement's box (it reaches its line and waits); F, if it enters X's box,
/// stays behind X's rear. Would prove it wrong: X moved, handed back or reported; Y in the
/// crossing box; F past X's rear; or Y not at its line (the test then tells nothing).
#[test]
fn a_host_moved_vehicle_in_a_box_is_an_obstacle_the_step_never_moves() {
    use embedded::{Route, VehicleImport, VehicleKey};
    use traffic_core::state::Phase;
    let (net, day) = city();
    let host = EmbHost::new(&net, day);
    let n = &host.net;
    let vehicle = host.trips()[0].vehicle;
    let len = vehicle.length_m;
    let unsignalled = |l: u32| n.node_control[n.lanes[l as usize].node as usize] != Control::Signal;
    // A movement m with a box longer than two vehicles and a long entry lane at a junction
    // without a signal, and a movement c from another approach that crosses it.
    let (j, m, c) = (0..n.junctions.len() as u32)
        .find_map(|j| {
            let jc = &n.junctions[j as usize];
            (jc.mov_off..jc.mov_off + jc.mov_len).find_map(|m| {
                let mv = &n.movements[m as usize];
                if n.lanes[mv.lane as usize].length <= 2.0 * len + 2.0
                    || n.lanes[mv.from_lane as usize].length <= 60.0
                    || !unsignalled(mv.from_lane)
                {
                    return None;
                }
                n.conflicts_of(m)
                    .iter()
                    .copied()
                    .find(|&c| {
                        let o = &n.movements[c as usize];
                        n.lanes[o.from_lane as usize].node != n.lanes[mv.from_lane as usize].node
                            && n.lanes[o.from_lane as usize].length > 60.0
                            && unsignalled(o.from_lane)
                    })
                    .map(|c| (j, m, c))
            })
        })
        .expect("a long box at a junction without a signal, crossed from another approach");
    let (mv, cv) = (n.movements[m as usize], n.movements[c as usize]);
    let road = |lane: u32, offset_m: f32| {
        let node = n.lanes[lane as usize].node;
        let lane_no = (0..n.node_lanes[node as usize])
            .find(|&k| n.lane_of(node, k) == lane)
            .unwrap();
        Place::Road {
            segment: n.node_segment[node as usize],
            direction: if node.is_multiple_of(2) {
                Direction::AToB
            } else {
                Direction::BToA
            },
            lane: lane_no,
            offset_m,
        }
    };
    let route_to = |to_lane: u32| {
        let mut r = Route::default();
        r.next[0] = n.node_segment[n.lanes[to_lane as usize].node as usize];
        r.len = 1;
        r
    };
    let x_off = len + 1.0;
    // 23.27: the step holds X's front, `front_m` ahead of the host's position.
    let x_front = x_off + vehicle.front_m;
    let x = VehicleImport {
        key: VehicleKey { slot: 1, stamp: 1 },
        trip: TripId(1),
        vehicle,
        place: Place::Box {
            junction: j,
            turn: mv.turn,
            offset_m: x_off,
        },
        speed_m_s: 0.0,
        route: Route::default(),
        entering: false,
    };
    let (ly, lf) = (
        n.lanes[cv.from_lane as usize].length,
        n.lanes[mv.from_lane as usize].length,
    );
    let y = VehicleImport {
        key: VehicleKey { slot: 2, stamp: 1 },
        trip: TripId(2),
        place: road(cv.from_lane, ly - 40.0),
        speed_m_s: 4.0,
        route: route_to(cv.to_lane),
        ..x
    };
    let f = VehicleImport {
        key: VehicleKey { slot: 3, stamp: 1 },
        trip: TripId(3),
        place: road(mv.from_lane, lf - 40.0),
        speed_m_s: 4.0,
        route: route_to(mv.to_lane),
        ..x
    };
    let mut a = core(&net, &host, 2, true);
    let clock = a.clock();
    a.take_over(clock, &[x, y, f]);
    assert!(a.set_host_moved(TripId(1)));
    let slot = |a: &Core, t: u32| {
        (0..a.veh.len()).find(|&i| a.veh[i].phase == Phase::Driving && a.veh[i].trip.trip.0 == t)
    };
    let mut out = Vec::new();
    let mut f_in_box = 0;
    for frame in 0..20 {
        a.begin_frame(&[], &[]);
        a.advance(SimDuration((FRAME_S * 1e6) as u64));
        out.clear();
        a.handback(&mut out);
        assert!(
            out.iter().all(|h| h.trip.0 != 1),
            "frame {frame}: X handed back"
        );
        assert!(
            a.reports().iter().all(|r| r.trip.0 != 1),
            "frame {frame}: X reported"
        );
        let xi = slot(&a, 1).expect("X held");
        assert_eq!(
            (a.veh[xi].lane, a.veh[xi].s),
            (mv.lane, x_front),
            "frame {frame}: X moved by the step"
        );
        if let Some(yi) = slot(&a, 2) {
            assert_ne!(
                a.veh[yi].lane, cv.lane,
                "frame {frame}: Y entered the crossing box"
            );
        }
        if let Some(fi) = slot(&a, 3) {
            if a.veh[fi].lane == mv.lane {
                f_in_box += 1;
                assert!(
                    a.veh[fi].s <= x_front - len + 1e-3,
                    "frame {frame}: F at {} past X's rear at {}",
                    a.veh[fi].s,
                    x_front - len
                );
            }
        }
    }
    let yi = slot(&a, 2).expect("Y still on the road");
    assert!(
        a.veh[yi].lane == cv.from_lane && a.veh[yi].s > ly - 15.0,
        "Y did not come up to its line: lane {} s {}",
        a.veh[yi].lane,
        a.veh[yi].s
    );
    eprintln!("F frames in X's box: {f_in_box}");
}

/// CONTRACT 23.27 with 27.13: a vehicle the step moved to another lane of its road is handed
/// back on the new lane, its place `front_m` behind its front along that lane (the front put
/// abreast of where it was by the change, `Net::abreast`), and that record taken over from the
/// record alone gives the same front back. Would prove it wrong: a lane change handed back on
/// the old lane, at any other offset, a front past the new lane's end, a record that does not
/// give the front back, or fewer than 20 lane changes met in 200 frames.
#[test]
fn a_lane_change_is_handed_back_converted_on_the_new_lane() {
    let (net, day) = city();
    let mut host = EmbHost::new(&net, day);
    let mut a = core(&net, &host, 2, true);
    let (mut fin, mut oa) = (FrameIn::default(), FrameOut::default());
    let mut hb_prev: Vec<Handback> = Vec::new();
    let mut changes = 0u32;
    for f in 0..200u64 {
        host.frame_input(f as f64 * FRAME_S, FRAME_S, &hb_prev, &mut fin);
        run_frame(
            &mut a,
            &fin,
            Drive::Ticks,
            TICK_US,
            &mut host,
            &mut oa,
            &mut |_| {},
        );
        host.on_reports(&oa.reports);
        for h in &oa.hb {
            let Some(p) = hb_prev.iter().find(|x| x.trip == h.trip) else {
                continue;
            };
            let (k0, k1) = (road_key(p.place), road_key(h.place));
            if k0.2 == u8::MAX || k1.2 == u8::MAX || (k0.0, k0.1) != (k1.0, k1.1) || k0.2 == k1.2 {
                continue;
            }
            // Changed lane on the same road within the frame.
            let i = (0..a.veh.len())
                .find(|&i| {
                    a.veh[i].phase == traffic_core::state::Phase::Driving
                        && a.veh[i].trip.trip == h.trip
                })
                .expect("the step holds it");
            let v = &a.veh[i];
            let ty = v.trip.vehicle;
            let back = if ty.front_m > 0.0 && ty.front_m < ty.length_m {
                ty.front_m
            } else {
                0.5 * ty.length_m
            };
            let lane = &a.net.lanes[v.lane as usize];
            if lane.is_box() {
                // Changed lane and entered the box from the new lane in the same frame: handed
                // back on that lane, behind its front in the box (the box's own test).
                continue;
            }
            assert_eq!(
                lane.lane_no, k1.2,
                "trip {:?}: handed back on its lane",
                h.trip
            );
            assert!(
                v.s <= lane.length,
                "trip {:?}: past the new lane's end",
                h.trip
            );
            let Place::Road { offset_m, .. } = h.place else {
                unreachable!()
            };
            if v.s >= back {
                assert_eq!(
                    offset_m.to_bits(),
                    (v.s - back).to_bits(),
                    "trip {:?}: front {} less front_m {}",
                    h.trip,
                    v.s,
                    back
                );
                changes += 1;
                // From the record alone: the same front on the new lane.
                let mut b = core(&net, &host, 1, true);
                b.emb_set_cache(false);
                b.take_over(a.clock(), &[host.import_of(h)]);
                let w = b
                    .veh
                    .iter()
                    .find(|w| w.phase == traffic_core::state::Phase::Driving)
                    .expect("taken over");
                assert_eq!(w.lane, v.lane, "trip {:?}: the record's lane", h.trip);
                assert!(
                    (w.s - v.s).abs() <= 1e-4,
                    "trip {:?}: front {} from the record, {} in the step",
                    h.trip,
                    w.s,
                    v.s
                );
            }
        }
        std::mem::swap(&mut hb_prev, &mut oa.hb);
    }
    println!("lane changes handed back and checked: {changes}");
    assert!(changes >= 20, "only {changes} lane changes met");
}

/// CONTRACT 23.30: the host re-planned a vehicle on its curve and repaired neither curve nor
/// exit; it gives it as host-moved until it is on a lane. On the city after 40 frames, three
/// box vehicles are taken over standing, with the route of a road vehicle elsewhere (no
/// segment of it is their own route's first), and set host-moved; the city runs 10 frames.
/// Would prove it wrong: a failed check, one of them moved, handed back or reported, or no
/// route refused.
#[test]
fn a_host_moved_box_vehicle_whose_route_names_another_exit() {
    use traffic_core::state::Phase;
    let (_net, mut host, mut a, hb) = city_after(40);
    let mut recs: Vec<embedded::VehicleImport> = hb.iter().map(|h| host.import_of(h)).collect();
    let boxed: Vec<usize> = (0..recs.len())
        .filter(|&k| matches!(recs[k].place, Place::Box { .. }))
        .take(3)
        .collect();
    assert_eq!(boxed.len(), 3, "three box vehicles");
    let mut changed = Vec::new();
    for &k in &boxed {
        let own = recs[k].route.next_segments().first().copied();
        let other = recs
            .iter()
            .find(|r| {
                matches!(r.place, Place::Road { .. })
                    && r.route.len > 1
                    && r.route.next_segments().iter().all(|s| Some(*s) != own)
            })
            .expect("a road vehicle with another route")
            .route;
        recs[k].route = other;
        // The host moves it; this test does not: it stands, as given.
        recs[k].speed_m_s = 0.0;
        changed.push(recs[k].trip);
    }
    let refused0 = a.emb_stats().not_from_box_exit;
    let c = a.clock();
    a.take_over(c, &recs);
    // E18: refused under its own name (a box vehicle's exit is fixed, 23.16).
    assert!(
        a.emb_stats().not_from_box_exit > refused0,
        "no route refused as not from the box's exit"
    );
    for &t in &changed {
        assert!(a.set_host_moved(t));
    }
    let at = |a: &Core, t: TripId| {
        let i = (0..a.veh.len())
            .find(|&i| a.veh[i].phase == Phase::Driving && a.veh[i].trip.trip == t)
            .unwrap_or_else(|| panic!("trip {} is not on the road", t.0));
        (a.veh[i].lane, a.veh[i].s.to_bits())
    };
    let start: Vec<_> = changed.iter().map(|&t| at(&a, t)).collect();
    let mut out = Vec::new();
    for frame in 0..10 {
        a.begin_frame(&[], &[]);
        a.advance(SimDuration((FRAME_S * 1e6) as u64));
        out.clear();
        a.handback(&mut out);
        if let Err(e) = a.check_invariants() {
            panic!("frame {frame}: {e}");
        }
        for (k, &t) in changed.iter().enumerate() {
            assert!(
                out.iter().all(|x| x.trip != t),
                "frame {frame}: {} handed back",
                t.0
            );
            assert!(
                a.reports().iter().all(|r| r.trip != t),
                "frame {frame}: {} reported",
                t.0
            );
            assert_eq!(at(&a, t), start[k], "frame {frame}: {} moved", t.0);
        }
    }
}

/// S12: a standing follower stops at `jam_spacing_m` (both the 2.0 m default and the host's
/// 3.0 m gap) without closing inside it, and a waiting head at a red line stands 0.05 m short of
/// the stop value (`emb_line_margin_m` + `emb_line_slack_m` = 0.054 m) with 0 crossings on red
/// and 0 hard brakes.
#[test]
fn standing_follower_and_waiting_head_gaps() {
    use traffic_core::rules::following::{Idm, IdmParams};
    use traffic_core::state::Phase;
    let (net, day) = city();
    let host = EmbHost::new(&net, day);
    let n = &host.net;
    // Find a long signalized lane with an outgoing movement so a vehicle can ask for its light.
    let (node, lane_id, next_seg, j_id, app_idx) = (0..n.node_lanes.len() as u32)
        .find_map(|x| {
            if n.node_lanes[x as usize] < 1 || n.node_control[x as usize] != Control::Signal {
                return None;
            }
            let l = n.lane_of(x, 0);
            if n.lanes[l as usize].length <= 120.0 {
                return None;
            }
            let &m = n.movements_of_lane(l).first()?;
            let mv = &n.movements[m as usize];
            let next_node = n.lanes[mv.to_lane as usize].node;
            let next_seg = n.node_segment[next_node as usize];
            let j_ix = n.lanes[l as usize].junction as usize;
            let j_id = n.junction_ids[j_ix];
            let j_spec = net.junctions.iter().find(|j| j.id.0 == j_id)?;
            let seg = n.node_segment[x as usize];
            let end = if x.is_multiple_of(2) {
                SegmentEnd::B
            } else {
                SegmentEnd::A
            };
            let app_idx = j_spec
                .approaches
                .iter()
                .position(|a| a.segment.0 == seg && a.end == end)? as u32;
            Some((x, l, next_seg, j_id, app_idx))
        })
        .expect("a long signalized lane with an outgoing movement");
    let seg = n.node_segment[node as usize];
    let dir = if node.is_multiple_of(2) {
        Direction::AToB
    } else {
        Direction::BToA
    };
    let len = n.lanes[lane_id as usize].length;
    let veh = host.trips()[0].vehicle;
    let back = veh.front_m;
    let mut route = embedded::Route::default();
    route.next[0] = next_seg;
    route.len = 1;

    // 1) Follower stops at jam_spacing_m (2.0 m default and 3.0 m host gap) behind a standing
    //    host-moved vehicle, and `build_embedded` matches `s_queue` to the configured gap.
    for jam in [2.0f32, 3.0] {
        let mut rules = Rules::lane3(SignalKind::Pressure);
        rules.following = Box::new(Idm {
            params: IdmParams {
                jam_spacing_m: jam,
                ..Default::default()
            },
        });
        let mut a = Core::with_params(
            Config {
                tick_s: TICK_US as f64 / 1e6,
                threads: 1,
                max_vehicles: 4096,
                ..Config::default()
            },
            traffic_core::StepParams::default(),
            rules,
        );
        a.build_embedded(&net, &host.lane_lengths());
        assert!(
            a.p.s_queue >= jam - 1e-4,
            "s_queue {} below jam {jam}",
            a.p.s_queue
        );
        let h_at = len * 0.65;
        let mut init = Vec::new();
        let mut blockers = Vec::new();
        for lno in 0..n.node_lanes[node as usize] {
            let tid = 9101 + lno as u32;
            let mut h = road_import(&host, tid, seg, dir, h_at, 0.0);
            if let Place::Road { lane, .. } = &mut h.place {
                *lane = lno;
            }
            init.push(h);
            blockers.push(TripId(tid));
        }
        let mut f = road_import(&host, 9120, seg, dir, h_at - 50.0, 3.0);
        f.route = route;
        init.push(f);
        let c = a.clock();
        a.take_over(c, &init);
        for &tid in &blockers {
            assert!(a.set_host_moved(tid));
        }
        let mut out = Vec::new();
        for _ in 0..30 {
            a.begin_frame(&[], &[]);
            a.advance(SimDuration((FRAME_S * 1e6) as u64));
            out.clear();
            a.handback(&mut out);
        }
        let fi = (0..a.veh.len())
            .find(|&i| a.veh[i].phase == Phase::Driving && a.veh[i].trip.trip == TripId(9120))
            .expect("follower driving");
        let h_rear = h_at + back - veh.length_m;
        let gap = h_rear - a.veh[fi].s;
        assert!(
            a.veh[fi].v < 1e-3,
            "follower did not stop (jam={jam}): v={}",
            a.veh[fi].v
        );
        assert!(
            (jam - 1e-3..=jam + 1e-2).contains(&gap),
            "standing follower gap {gap:.6} m, expected ~{jam} m"
        );
        assert_eq!(
            a.output().stats.hard_brakes,
            0,
            "hard brakes stopping behind leader (jam={jam})"
        );
    }

    // 2) Waiting head at a red line stands ~0.05 m short of the stop value, 0 red crossings.
    {
        let mut a = core(&net, &host, 1, true);
        let mut f = road_import(&host, 9103, seg, dir, len - 60.0, 3.0);
        f.route = route;
        let c = a.clock();
        a.take_over(c, &[f]);
        let red = [embedded::ApproachLight {
            junction: j_id,
            approach: app_idx,
            light: Light::Red,
            timer_s: 300.0,
        }];
        let mut out = Vec::new();
        for _ in 0..30 {
            a.begin_frame(&red, &[]);
            a.advance(SimDuration((FRAME_S * 1e6) as u64));
            out.clear();
            a.handback(&mut out);
        }
        let fi = (0..a.veh.len())
            .find(|&i| a.veh[i].phase == Phase::Driving && a.veh[i].trip.trip == TripId(9103))
            .expect("head driving");
        let short = len - a.veh[fi].s;
        assert!(a.veh[fi].v < 1e-3, "head did not stop: v={}", a.veh[fi].v);
        assert!(
            (0.050..=0.056).contains(&short),
            "waiting head {short:.6} m short of stop line, expected ~0.054 m"
        );
        assert_eq!(a.output().stats.red_crossings, 0, "red crossings");
        assert_eq!(
            a.output().stats.hard_brakes,
            0,
            "hard brakes stopping at line"
        );
    }
}

/// E16 (a): a minimal hand-made `traffic_contract::Network` for `Core::build_embedded` — empty
/// `road_types`, `lots`, `buildings`, `seat_groups`, `destinations`; zeroed non-read fields
/// (`Segment::length_m`, `arc_length_at_param`, `Junction::position`, `Leg::heading_deg`,
/// `Turn::length_m`) — builds cleanly, obeys host red/green signals, emits `ApproachDemand`,
/// crosses a plain-end join (`no_length`), and reports `ReachedStop`.
#[test]
fn minimal_hand_made_embedded_network_builds_and_steps() {
    let line = |x0: f32, y0: f32, x1: f32, y1: f32| Curve {
        points: [
            Vec3 {
                x: x0,
                y: y0,
                z: 0.0,
            },
            Vec3 {
                x: x0 + (x1 - x0) / 3.0,
                y: y0 + (y1 - y0) / 3.0,
                z: 0.0,
            },
            Vec3 {
                x: x0 + 2.0 * (x1 - x0) / 3.0,
                y: y0 + 2.0 * (y1 - y0) / 3.0,
                z: 0.0,
            },
            Vec3 {
                x: x1,
                y: y1,
                z: 0.0,
            },
        ],
    };

    // Three collinear segments along +x:
    //   seg 0 (id 100): x = 0..100, ends at signalled junction 0 (id 10)
    //   seg 1 (id 200): x = 110..112 (short 2 m link after j0, plain-end j1 at x = 112)
    //   seg 2 (id 300): x = 112..212 (after plain-end j1)
    let lane_ab = vec![LaneSpec {
        lane: 0,
        start_param: 0.0,
        stop_param: 1.0,
    }];
    let net = Network {
        road_types: Vec::new(),
        segments: vec![
            Segment {
                id: SegmentId(100),
                junction_a: JunctionId(u32::MAX),
                junction_b: JunctionId(10),
                curve: line(0.0, 0.0, 100.0, 0.0),
                length_m: 0.0,
                arc_length_at_param: [0.0; 11],
                road_type: RoadTypeId(0),
                lanes_a_to_b: lane_ab.clone(),
                lanes_b_to_a: Vec::new(),
            },
            Segment {
                id: SegmentId(200),
                junction_a: JunctionId(10),
                junction_b: JunctionId(20),
                curve: line(110.0, 0.0, 112.0, 0.0),
                length_m: 0.0,
                arc_length_at_param: [0.0; 11],
                road_type: RoadTypeId(0),
                lanes_a_to_b: lane_ab.clone(),
                lanes_b_to_a: Vec::new(),
            },
            Segment {
                id: SegmentId(300),
                junction_a: JunctionId(20),
                junction_b: JunctionId(u32::MAX),
                curve: line(112.0, 0.0, 212.0, 0.0),
                length_m: 0.0,
                arc_length_at_param: [0.0; 11],
                road_type: RoadTypeId(0),
                lanes_a_to_b: lane_ab,
                lanes_b_to_a: Vec::new(),
            },
        ],
        junctions: vec![
            Junction {
                id: JunctionId(10),
                position: Vec3::default(),
                legs: vec![
                    Leg {
                        segment: SegmentId(100),
                        end: SegmentEnd::B,
                        heading_deg: 0.0,
                    },
                    Leg {
                        segment: SegmentId(200),
                        end: SegmentEnd::A,
                        heading_deg: 0.0,
                    },
                ],
                approaches: vec![Approach {
                    segment: SegmentId(100),
                    end: SegmentEnd::B,
                    control: Control::Signal,
                    signal_group: Some(0),
                }],
                signal: Some([SignalTimingHint::default(); 2]),
                turns: vec![Turn {
                    from_segment: SegmentId(100),
                    from_direction: Direction::AToB,
                    from_lane: 0,
                    to_segment: SegmentId(200),
                    to_direction: Direction::AToB,
                    to_lane: 0,
                    curve: line(100.0, -1.75, 110.0, -1.75),
                    length_m: 0.0,
                }],
            },
            Junction {
                id: JunctionId(20),
                position: Vec3::default(),
                legs: vec![
                    Leg {
                        segment: SegmentId(200),
                        end: SegmentEnd::B,
                        heading_deg: 0.0,
                    },
                    Leg {
                        segment: SegmentId(300),
                        end: SegmentEnd::A,
                        heading_deg: 0.0,
                    },
                ],
                approaches: Vec::new(),
                signal: None,
                turns: vec![Turn {
                    from_segment: SegmentId(200),
                    from_direction: Direction::AToB,
                    from_lane: 0,
                    to_segment: SegmentId(300),
                    to_direction: Direction::AToB,
                    to_lane: 0,
                    curve: line(112.0, -1.75, 112.0, -1.75),
                    length_m: 0.0,
                }],
            },
        ],
        lots: Vec::new(),
        buildings: Vec::new(),
        seat_groups: Vec::new(),
        destinations: Vec::new(),
    };

    let lengths = embedded::LaneLengths {
        roads: vec![
            embedded::RoadLaneLength {
                segment: 0,
                direction: Direction::AToB,
                lane: 0,
                length_m: 100.0,
            },
            embedded::RoadLaneLength {
                segment: 1,
                direction: Direction::AToB,
                lane: 0,
                length_m: 2.0,
            },
            embedded::RoadLaneLength {
                segment: 2,
                direction: Direction::AToB,
                lane: 0,
                length_m: 100.0,
            },
        ],
        turns: vec![
            embedded::TurnLength {
                junction: 0,
                turn: 0,
                length_m: 10.0,
            },
            embedded::TurnLength {
                junction: 1,
                turn: 0,
                length_m: 0.0,
            },
        ],
    };

    let mut c = Core::new(
        Config {
            tick_s: 1.0,
            threads: 1,
            max_vehicles: 16,
            ..Config::default()
        },
        Rules::lane3(SignalKind::Pressure),
    );
    // As before E20: the arrival leaves the step at its report (tests/e20.rs holds it).
    c.set_hold_arrivals(false);
    c.build_embedded(&net, &lengths);

    let mut route = embedded::Route::default();
    route.next[0] = 1;
    route.next[1] = 2;
    route.len = 2;
    route.stop = Some(embedded::Stop {
        segment: 2,
        direction: Direction::AToB,
        offset_m: 40.0,
        road_types: u64::MAX,
        reach_before_m: traffic_contract::embedded::STOP_REACH_PRESENT,
        either_direction: false,
    });
    let car = embedded::VehicleImport {
        key: embedded::VehicleKey { slot: 7, stamp: 1 },
        trip: TripId(42),
        vehicle: VehicleType {
            id: VehicleTypeId(1),
            length_m: 4.5,
            front_m: 2.25,
            acceleration_m_s2: 1.5,
            braking_m_s2: 3.0,
            top_speed_m_s: 10.0,
        },
        place: Place::Road {
            segment: 0,
            direction: Direction::AToB,
            lane: 0,
            offset_m: 50.0,
        },
        speed_m_s: 0.0,
        route,
        entering: false,
    };
    c.take_over(c.clock(), &[car]);
    assert!(c.reports().is_empty(), "{:?}", c.reports());

    // Red light holds the vehicle before junction 0 and raises ApproachDemand.
    let red = [embedded::ApproachLight {
        junction: 0,
        approach: 0,
        light: Light::Red,
        timer_s: 60.0,
    }];
    let mut saw_demand = false;
    let mut hb = Vec::new();
    for _ in 0..10 {
        c.begin_frame(&red, &[]);
        c.advance(SimDuration(2_000_000));
        saw_demand |= c.demands().contains(&embedded::ApproachDemand {
            junction: 0,
            approach: 0,
        });
        hb.clear();
        c.handback(&mut hb);
        assert_eq!(hb.len(), 1);
        assert!(matches!(hb[0].place, Place::Road { segment: 0, .. }));
        c.check_invariants().unwrap();
    }
    assert!(saw_demand, "expected ApproachDemand on red");
    assert_eq!(c.output().stats.red_crossings, 0);

    // Green light lets it cross junction 0, short seg 1, plain-end j1, and reach its stop on seg 2.
    let green = [embedded::ApproachLight {
        junction: 0,
        approach: 0,
        light: Light::Green,
        timer_s: 120.0,
    }];
    let mut reached = false;
    for _ in 0..20 {
        c.begin_frame(&green, &[]);
        c.advance(SimDuration(2_000_000));
        c.check_invariants().unwrap();
        if c.reports()
            .iter()
            .any(|r| r.trip == TripId(42) && r.kind == embedded::ReportKind::ReachedStop)
        {
            reached = true;
            break;
        }
    }
    assert!(reached, "vehicle did not reach its stop on minimal network");
    hb.clear();
    c.handback(&mut hb);
    assert!(hb.is_empty(), "vehicle should leave step after ReachedStop");
}

/// E16 (b): mid-session `Core::build_embedded` on a populated network with live road vehicles,
/// mid-box vehicles, `EMB_STOP`, `EMB_HOST_MOVED`, `EMB_REAR_UNKNOWN`, `EMB_HOST_OVERLAP`, and
/// transient lane-change/ask indices:
/// 1) Permuting segment & junction indices (renumbering) preserves every survivor with its exact
///    `VehicleKey` and remapped places/stops/routes on a warm handoff (`build_embedded` ->
///    `begin_frame` -> `advance`).
/// 2) Removing a populated segment & junction + shortening lane lengths cleanly frees vehicles on
///    removed lanes/boxes (no `Phase::Waiting` zombies, no slot or `exempt` leak), clears all
///    stale indices, and keeps invariants clean.
/// 3) Full city reload (`build_embedded` -> `take_over` -> `begin_frame`) and empty network
///    unload (`Network::default()`) are panic-free and leak-free.
#[test]
fn mid_session_rebuild_road_edits_and_city_reload() {
    use std::collections::HashMap;
    use traffic_core::rules::NONE;
    use traffic_core::state::{flag, Phase};

    let (net, _host, mut c, hb0) = city_after(40);
    assert!(
        hb0.len() >= 50,
        "expected populated city after 40 frames, got {}",
        hb0.len()
    );
    let max_v = c.veh.len();

    // Mark one road vehicle host-moved, give one a stop, and seed transient indices (`ask_lane`,
    // `ask_done_node`, `let_node`, `head_skip_lane`, `head_far_lane`, `frontier`) to verify
    // rebuild scrubs every stale index.
    let mut box_trips = Vec::new();
    let mut road_trips = Vec::new();
    for h in &hb0 {
        match h.place {
            Place::Box { .. } => box_trips.push(h.trip),
            Place::Road { .. } => road_trips.push(h.trip),
            _ => {}
        }
    }
    assert!(
        !box_trips.is_empty(),
        "expected at least one mid-box vehicle"
    );
    assert!(road_trips.len() >= 10, "expected road vehicles");
    let host_moved_trip = road_trips[0];
    assert!(c.set_host_moved(host_moved_trip));

    let active_before: Vec<(TripId, embedded::VehicleKey, u32)> = c
        .veh
        .iter()
        .enumerate()
        .filter(|(_, v)| v.phase == Phase::Driving)
        .map(|(i, v)| {
            let mut key_slot = 0u32;
            let mut key_stamp = 0u32;
            if let Some(h) = hb0.iter().find(|h| h.trip == v.trip.trip) {
                key_slot = h.key.slot;
                key_stamp = h.key.stamp;
            }
            (
                v.trip.trip,
                embedded::VehicleKey {
                    slot: key_slot,
                    stamp: key_stamp,
                },
                i as u32,
            )
        })
        .collect();

    // Seed stale transient indices on every active vehicle before rebuild.
    let bad_lane = (c.net.lanes.len() - 1) as u32;
    let bad_node = (c.net.node_lanes.len() - 1) as u32;
    let bad_junc = (c.net.junctions.len() - 1) as u32;
    for v in c.veh.iter_mut().filter(|v| v.phase == Phase::Driving) {
        v.ask_lane = bad_lane;
        v.ask_done_node = bad_node;
        v.let_node = bad_node;
        v.head_skip_lane = bad_lane;
        v.head_far_lane = bad_lane;
        v.frontier = bad_junc;
    }

    // Helper: check zero stale indices across all live slots and zero leaked/zombie slots.
    let assert_clean_state = |c: &Core, label: &str| {
        let mut driving = 0usize;
        let mut free = 0usize;
        for (i, v) in c.veh.iter().enumerate() {
            match v.phase {
                Phase::Free => free += 1,
                Phase::Driving => {
                    driving += 1;
                    assert!(
                        (v.lane as usize) < c.net.lanes.len(),
                        "{label}: slot {i} stale lane {}",
                        v.lane
                    );
                    if v.prev_lane != NONE {
                        assert!(
                            (v.prev_lane as usize) < c.net.lanes.len(),
                            "{label}: slot {i} stale prev_lane {}",
                            v.prev_lane
                        );
                    }
                    if v.rear_mov != NONE {
                        assert!(
                            (v.rear_mov as usize) < c.net.movements.len(),
                            "{label}: slot {i} stale rear_mov {}",
                            v.rear_mov
                        );
                    }
                    for &m in &v.commits[..v.ncommit as usize] {
                        assert!(
                            (m as usize) < c.net.movements.len(),
                            "{label}: slot {i} stale commit {m}"
                        );
                    }
                    if v.dest_node != NONE {
                        assert!(
                            (v.dest_node as usize) < c.net.node_lanes.len(),
                            "{label}: slot {i} stale dest_node {}",
                            v.dest_node
                        );
                    }
                    if v.frontier != NONE {
                        assert!(
                            (v.frontier as usize) < c.net.junctions.len(),
                            "{label}: slot {i} stale frontier {}",
                            v.frontier
                        );
                    }
                    if v.ask_lane != NONE {
                        assert!(
                            (v.ask_lane as usize) < c.net.lanes.len(),
                            "{label}: slot {i} stale ask_lane {}",
                            v.ask_lane
                        );
                    }
                    assert_eq!(
                        v.flags & (flag::NEEDS_PLAN | flag::EDIT_REPLAN),
                        0,
                        "{label}: slot {i} got stand-alone NEEDS_PLAN"
                    );
                    assert!(v.route_len >= 1, "{label}: slot {i} empty route");
                }
                other => panic!("{label}: slot {i} unexpected embedded phase {other:?}"),
            }
        }
        assert_eq!(
            driving + free,
            max_v,
            "{label}: slot count mismatch (driving={driving}, free={free}, max={max_v})"
        );
        c.check_invariants()
            .unwrap_or_else(|e| panic!("{label}: invariant failed: {e}"));
    };

    // 1) Permute (reverse) `segments` and `junctions`, then rebuild mid-session and warm-handoff.
    let mut rev_net = net.clone();
    rev_net.segments.reverse();
    rev_net.junctions.reverse();
    let seg_map: HashMap<u32, u32> = rev_net
        .segments
        .iter()
        .enumerate()
        .map(|(i, s)| (s.id.0, i as u32))
        .collect();
    let junc_map: HashMap<u32, u32> = rev_net
        .junctions
        .iter()
        .enumerate()
        .map(|(i, j)| (j.id.0, i as u32))
        .collect();
    let mut rev_lengths = embedded::LaneLengths::default();
    let orig_lengths = c.road_lane_lengths();
    for r in orig_lengths.roads {
        let sid = net.segments[r.segment as usize].id.0;
        rev_lengths.roads.push(embedded::RoadLaneLength {
            segment: seg_map[&sid],
            direction: r.direction,
            lane: r.lane,
            length_m: r.length_m,
        });
    }
    c.build_embedded(&rev_net, &rev_lengths);
    assert_clean_state(&c, "after-permute");

    // Immediately after build_embedded (even before begin_frame), handback reports remapped
    // segment & junction indices and preserves every survivor's exact VehicleKey.
    let mut hb1 = Vec::new();
    c.handback(&mut hb1);
    assert_eq!(
        hb1.len(),
        hb0.len() - 1, // host_moved_trip is not handed back
        "permute should keep every non-host-moved vehicle"
    );
    for h in &hb1 {
        let orig = hb0
            .iter()
            .find(|x| x.trip == h.trip)
            .expect("original handback");
        assert_eq!(h.key, orig.key, "VehicleKey lost for trip {:?}", h.trip);
        match (orig.place, h.place) {
            (
                Place::Road {
                    segment: s0,
                    direction: d0,
                    lane: l0,
                    ..
                },
                Place::Road {
                    segment: s1,
                    direction: d1,
                    lane: l1,
                    ..
                },
            ) => {
                assert_eq!(s1, seg_map[&net.segments[s0 as usize].id.0]);
                assert_eq!(d1, d0);
                assert_eq!(l1, l0);
            }
            (
                Place::Box {
                    junction: j0,
                    turn: t0,
                    ..
                },
                Place::Box {
                    junction: j1,
                    turn: t1,
                    ..
                },
            ) => {
                assert_eq!(j1, junc_map[&net.junctions[j0 as usize].id.0]);
                assert_eq!(t1, t0);
            }
            _ => {}
        }
    }
    let _ = active_before;

    // Step 5 frames warm-handoff on the permuted network.
    for f in 0..5 {
        c.begin_frame(&[], &[]);
        c.advance(SimDuration(2_000_000));
        assert_clean_state(&c, &format!("permute-frame-{f}"));
    }

    // 2) Road edit removing a populated segment & a populated junction + shortening a surviving
    //    segment's lane length below a vehicle's offset.
    let mut hb2 = Vec::new();
    c.handback(&mut hb2);
    let drop_seg_idx = hb2
        .iter()
        .find_map(|h| match h.place {
            Place::Road { segment, .. } => Some(segment as usize),
            _ => None,
        })
        .expect("a populated segment to remove");
    let drop_seg_id = rev_net.segments[drop_seg_idx].id;
    let drop_junc_idx = hb2.iter().find_map(|h| match h.place {
        Place::Box { junction, .. } => Some(junction as usize),
        _ => None,
    });
    let drop_junc_id = drop_junc_idx.map(|j| rev_net.junctions[j].id);

    let mut edited_net = rev_net.clone();
    edited_net.segments.retain(|s| s.id != drop_seg_id);
    if let Some(jid) = drop_junc_id {
        edited_net.junctions.retain(|j| j.id != jid);
    }
    let mut edited_lengths = embedded::LaneLengths::default();
    let edited_seg_map: HashMap<u32, u32> = edited_net
        .segments
        .iter()
        .enumerate()
        .map(|(i, s)| (s.id.0, i as u32))
        .collect();
    for r in &rev_lengths.roads {
        let sid = rev_net.segments[r.segment as usize].id.0;
        if let Some(&ns) = edited_seg_map.get(&sid) {
            edited_lengths.roads.push(embedded::RoadLaneLength {
                segment: ns,
                direction: r.direction,
                lane: r.lane,
                length_m: r.length_m,
            });
        }
    }
    let before_drop = c.veh.iter().filter(|v| v.phase == Phase::Driving).count();
    c.build_embedded(&edited_net, &edited_lengths);
    let after_drop = c.veh.iter().filter(|v| v.phase == Phase::Driving).count();
    assert!(
        after_drop < before_drop,
        "expected vehicles on removed segment/junction to be dropped ({after_drop} vs {before_drop})"
    );
    assert_clean_state(&c, "after-removal");
    for f in 0..5 {
        c.begin_frame(&[], &[]);
        c.advance(SimDuration(2_000_000));
        assert_clean_state(&c, &format!("removal-frame-{f}"));
    }

    // Verify post-`emb_set_length` clamping when a road edit shortens a lane under a live
    // vehicle (standing vehicle at s = 90 m when its lane is shortened to 60 m).
    {
        let g_short = grid(2, 1, 120.0, 1, &[], false);
        let mut sc = Core::new(
            Config {
                tick_s: 1.0,
                threads: 1,
                max_vehicles: 8,
                ..Config::default()
            },
            Rules::lane3(SignalKind::Pressure),
        );
        sc.build_embedded(&g_short.net, &embedded::LaneLengths::default());
        let imp = embedded::VehicleImport {
            key: embedded::VehicleKey { slot: 1, stamp: 1 },
            trip: TripId(501),
            vehicle: trip(0, 0, &[0], 5.0).vehicle,
            place: Place::Road {
                segment: 0,
                direction: Direction::AToB,
                lane: 0,
                offset_m: 90.0,
            },
            speed_m_s: 0.0,
            route: embedded::Route::default(),
            entering: false,
        };
        sc.take_over(sc.clock(), &[imp]);
        let mut short_len = embedded::LaneLengths::default();
        short_len.roads.push(embedded::RoadLaneLength {
            segment: 0,
            direction: Direction::AToB,
            lane: 0,
            length_m: 60.0,
        });
        sc.build_embedded(&g_short.net, &short_len);
        let vi = (0..sc.veh.len())
            .find(|&i| sc.veh[i].phase == Phase::Driving && sc.veh[i].trip.trip == TripId(501))
            .expect("trip 501 survived shorten");
        assert!(
            sc.veh[vi].s <= 60.0,
            "s={} was not clamped to shortened host length 60.0",
            sc.veh[vi].s
        );
        sc.begin_frame(&[], &[]);
        sc.advance(SimDuration(1_000_000));
        sc.check_invariants().unwrap();
    }

    // 3) Full city reload onto a brand-new grid network via `build_embedded` + `take_over`.
    let g = grid(3, 2, 120.0, 2, &[(1, 1)], false);
    c.build_embedded(&g.net, &embedded::LaneLengths::default());
    assert_clean_state(&c, "after-reload-build");
    let mut route = embedded::Route::default();
    route.next[0] = 1;
    route.len = 1;
    let fresh = embedded::VehicleImport {
        key: embedded::VehicleKey { slot: 99, stamp: 1 },
        trip: TripId(7777),
        vehicle: trip(0, 0, &[0], 5.0).vehicle,
        place: Place::Road {
            segment: 0,
            direction: Direction::AToB,
            lane: 0,
            offset_m: 20.0,
        },
        speed_m_s: 3.0,
        route,
        entering: false,
    };
    let reload_clock = embedded::Clock {
        now: SimTime(10_000_000),
        carry: SimDuration(0),
    };
    c.take_over(reload_clock, &[fresh]);
    c.begin_frame(&[], &[]);
    c.advance(SimDuration(2_000_000));
    assert_clean_state(&c, "after-reload-step");
    // The reload was a road edit 2 s ago on the clock the reload gave (its `take_over` set the
    // clock back to 10 s): the hard brakes of its first `edit_settle_s` are counted apart.
    let since = c.secs_since_edit().expect("the reload is a road edit");
    assert!(
        (0.0..=2.0 + 1e-3).contains(&since),
        "after the reload, {since} s since the last edit (2 s were stepped)"
    );
    let mut hb3 = Vec::new();
    c.handback(&mut hb3);
    assert_eq!(hb3.len(), 1);
    assert_eq!(hb3[0].trip, TripId(7777));

    // 4) Empty network unload: every vehicle cleanly freed, zero panics.
    c.build_embedded(&Network::default(), &embedded::LaneLengths::default());
    // The host can still have a light update for the city that just unloaded.
    c.begin_frame(
        &[embedded::ApproachLight {
            junction: 0,
            approach: 0,
            light: Light::Green,
            timer_s: 30.0,
        }],
        &[],
    );
    assert_clean_state(&c, "after-empty-unload");
    hb3.clear();
    c.handback(&mut hb3);
    assert!(hb3.is_empty());

    // 5) Repeated drop-via-rebuild must not leak slots from `free_slots`: fill a small core
    //    (max_vehicles = 8), drop all 8 by removing their segment, then put 8 new vehicles.
    let mut small = Core::new(
        Config {
            tick_s: 1.0,
            threads: 1,
            max_vehicles: 8,
            ..Config::default()
        },
        Rules::lane3(SignalKind::Pressure),
    );
    let g2 = grid(2, 1, 120.0, 2, &[], false);
    for round in 0..3u32 {
        small.build_embedded(&g2.net, &embedded::LaneLengths::default());
        small.begin_frame(&[], &[]);
        for k in 0..8u32 {
            let imp = embedded::VehicleImport {
                key: embedded::VehicleKey {
                    slot: k,
                    stamp: round + 1,
                },
                trip: TripId(round * 100 + k),
                vehicle: trip(0, 0, &[0], 5.0).vehicle,
                place: Place::Road {
                    segment: 0,
                    direction: Direction::AToB,
                    lane: (k % 2) as u8,
                    offset_m: 10.0 + (k / 2) as f32 * 12.0,
                },
                speed_m_s: 0.0,
                route: embedded::Route::default(),
                entering: false,
            };
            small
                .put(&imp)
                .unwrap_or_else(|e| panic!("round {round} put {k} failed (slot leak?): {e:?}"));
        }
        small.advance(SimDuration(1_000_000));
        // Drop all 8 via empty rebuild without take_over.
        small.build_embedded(&Network::default(), &embedded::LaneLengths::default());
        assert_eq!(
            small.veh.iter().filter(|v| v.phase != Phase::Free).count(),
            0
        );
    }
}

/// E16 latency measure (`--ignored --nocapture`): times `Core::build_embedded` on the full
/// Riverbend network (`vectors/day_a_busiest_hour.tcv`: 429 segments, 377 junctions) both truly
/// cold (fresh `Core`), warm single-segment geometry edits with 5,039 live vehicles (typical and
/// largest-junction endpoints), and full `take_over` reload.
#[test]
#[ignore]
fn rebuild_latency_riverbend() {
    use std::path::PathBuf;
    use std::time::Instant;
    let path =
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../vectors/day_a_busiest_hour.tcv");
    let bytes = std::fs::read(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    let vec = traffic_contract::vectors::read(&bytes).expect("read day_a_busiest_hour.tcv");
    let full_net = &vec.network;
    let lengths = &vec.lengths;
    let road_only = Network {
        road_types: full_net.road_types.clone(),
        segments: full_net.segments.clone(),
        junctions: full_net.junctions.clone(),
        lots: Vec::new(),
        buildings: Vec::new(),
        seat_groups: Vec::new(),
        destinations: Vec::new(),
    };
    let f0 = &vec.frames[0];
    let to0 = f0.take_over.as_ref().expect("frame 0 take_over");
    let live = to0.vehicles.len();

    let new_core = || {
        Core::new(
            Config {
                tick_s: 2.0,
                threads: 1,
                max_vehicles: vec.max_vehicles as usize,
                ..Config::default()
            },
            Rules::lane3(SignalKind::Pressure),
        )
    };
    let stats = |mut times_us: Vec<u64>| {
        times_us.sort_unstable();
        let n = times_us.len();
        let p50 = times_us[n / 2] as f64 / 1000.0;
        let p95 = times_us[(n * 95) / 100] as f64 / 1000.0;
        let max = *times_us.last().unwrap() as f64 / 1000.0;
        let mean = times_us.iter().sum::<u64>() as f64 / n as f64 / 1000.0;
        (mean, p50, p95, max)
    };
    let perturb_seg = |base: &Network, seg_idx: usize| -> (Network, u32, u32, usize) {
        let mut out = base.clone();
        let seg_id = out.segments[seg_idx].id;
        let j0 = out.segments[seg_idx].junction_a;
        let j1 = out.segments[seg_idx].junction_b;
        out.segments[seg_idx].curve.points[1].x += 0.10;
        out.segments[seg_idx].curve.points[2].x += 0.10;
        let mut touched_turns = 0usize;
        for j in &mut out.junctions {
            if j.id == j0 || j.id == j1 {
                for t in &mut j.turns {
                    if t.from_segment == seg_id || t.to_segment == seg_id {
                        t.curve.points[1].x += 0.05;
                        t.curve.points[2].x += 0.05;
                        touched_turns += 1;
                    }
                }
            }
        }
        (out, j0.0, j1.0, touched_turns)
    };
    let n_reps = 10usize;

    // 1) Truly cold road-only minimal network build (fresh Core each rep, no prior Net)
    {
        let mut warm = new_core();
        warm.build_embedded(&road_only, lengths);
    }
    let mut t_cold_road = Vec::with_capacity(n_reps);
    for _ in 0..n_reps {
        let mut cold = new_core();
        let t0 = Instant::now();
        cold.build_embedded(&road_only, lengths);
        t_cold_road.push(t0.elapsed().as_micros() as u64);
    }

    // 2) Truly cold full-network build (fresh Core each rep, buildings/lots/seats present)
    let mut t_cold_full = Vec::with_capacity(n_reps);
    for _ in 0..n_reps {
        let mut cold = new_core();
        let t0 = Instant::now();
        cold.build_embedded(full_net, lengths);
        t_cold_full.push(t0.elapsed().as_micros() as u64);
    }

    // Build populated core for warm mid-session scenarios (5,039 live vehicles).
    let mut c = new_core();
    c.build_embedded(&road_only, lengths);
    c.take_over(to0.clock, &to0.vehicles);
    c.begin_frame(&f0.lights, &f0.routes);
    c.advance(SimDuration(f0.advance_us));

    let jids: std::collections::HashSet<u32> = road_only.junctions.iter().map(|j| j.id.0).collect();
    let j_movs = |jid: u32| -> u32 {
        c.net
            .junction_ids
            .iter()
            .position(|&id| id == jid)
            .map(|i| c.net.junctions[i].mov_len)
            .unwrap_or(0)
    };

    // Typical interior two-way segment (first matching: seg id=0, j0=3 movs, j1=12 movs).
    let typ_seg = road_only
        .segments
        .iter()
        .position(|s| {
            s.junction_a != s.junction_b
                && jids.contains(&s.junction_a.0)
                && jids.contains(&s.junction_b.0)
                && !s.lanes_a_to_b.is_empty()
                && !s.lanes_b_to_a.is_empty()
        })
        .expect("interior two-way segment");
    let (typ_edited, typ_j0, typ_j1, typ_turns) = perturb_seg(&road_only, typ_seg);
    let (typ_m0, typ_m1) = (j_movs(typ_j0), j_movs(typ_j1));

    // Worst-case single-segment edit: segment whose endpoint junctions maximize mov_a^2 + mov_b^2.
    let max_seg = road_only
        .segments
        .iter()
        .enumerate()
        .filter(|(_, s)| {
            s.junction_a != s.junction_b
                && jids.contains(&s.junction_a.0)
                && jids.contains(&s.junction_b.0)
        })
        .max_by_key(|(_, s)| {
            let a = j_movs(s.junction_a.0) as u64;
            let b = j_movs(s.junction_b.0) as u64;
            a * a + b * b
        })
        .map(|(i, _)| i)
        .expect("max-junction segment");
    let (max_edited, max_j0, max_j1, max_turns) = perturb_seg(&road_only, max_seg);
    let (max_m0, max_m1) = (j_movs(max_j0), j_movs(max_j1));

    // 3) Populated warm single-geometry edit (typical interior segment)
    for r in 0..2 {
        let net = if r % 2 == 0 { &typ_edited } else { &road_only };
        c.build_embedded(net, lengths);
        c.begin_frame(&f0.lights, &f0.routes);
    }
    let mut t_edit_typ_build = Vec::with_capacity(n_reps);
    let mut t_edit_typ_settle = Vec::with_capacity(n_reps);
    for r in 0..n_reps {
        let net = if r % 2 == 0 { &typ_edited } else { &road_only };
        let t0 = Instant::now();
        c.build_embedded(net, lengths);
        t_edit_typ_build.push(t0.elapsed().as_micros() as u64);
        let t1 = Instant::now();
        c.begin_frame(&f0.lights, &f0.routes);
        t_edit_typ_settle.push(t1.elapsed().as_micros() as u64);
    }

    // 4) Populated warm single-geometry edit (worst-case max-junction segment)
    for r in 0..2 {
        let net = if r % 2 == 0 { &max_edited } else { &road_only };
        c.build_embedded(net, lengths);
        c.begin_frame(&f0.lights, &f0.routes);
    }
    let mut t_edit_max_build = Vec::with_capacity(n_reps);
    let mut t_edit_max_settle = Vec::with_capacity(n_reps);
    for r in 0..n_reps {
        let net = if r % 2 == 0 { &max_edited } else { &road_only };
        let t0 = Instant::now();
        c.build_embedded(net, lengths);
        t_edit_max_build.push(t0.elapsed().as_micros() as u64);
        let t1 = Instant::now();
        c.begin_frame(&f0.lights, &f0.routes);
        t_edit_max_settle.push(t1.elapsed().as_micros() as u64);
    }

    // 5) Populated warm unchanged rebuild (all 377/377 junctions unchanged)
    c.build_embedded(&road_only, lengths);
    c.begin_frame(&f0.lights, &f0.routes);
    let mut t_pop_same = Vec::with_capacity(n_reps);
    for _ in 0..n_reps {
        let t0 = Instant::now();
        c.build_embedded(&road_only, lengths);
        t_pop_same.push(t0.elapsed().as_micros() as u64);
        c.begin_frame(&f0.lights, &f0.routes);
    }

    // 6) Populated mid-session rebuild + full take_over + begin_frame (reload recipe)
    let mut t_reload_to = Vec::with_capacity(n_reps);
    let mut t_reload_bf = Vec::with_capacity(n_reps);
    for _ in 0..n_reps {
        c.build_embedded(&road_only, lengths);
        let t0 = Instant::now();
        c.take_over(
            embedded::Clock {
                now: SimTime(to0.clock.now.0 + 1_000_000),
                carry: SimDuration(0),
            },
            &to0.vehicles,
        );
        t_reload_to.push(t0.elapsed().as_micros() as u64);
        let t1 = Instant::now();
        c.begin_frame(&f0.lights, &f0.routes);
        t_reload_bf.push(t1.elapsed().as_micros() as u64);
    }

    let (m1, p50_1, p95_1, mx1) = stats(t_cold_road);
    let (m2, p50_2, p95_2, mx2) = stats(t_cold_full);
    let (m3, p50_3, p95_3, mx3) = stats(t_edit_typ_build);
    let (m4, p50_4, p95_4, mx4) = stats(t_edit_typ_settle);
    let (m5, p50_5, p95_5, mx5) = stats(t_edit_max_build);
    let (m6, p50_6, p95_6, mx6) = stats(t_edit_max_settle);
    let (m7, p50_7, p95_7, mx7) = stats(t_pop_same);
    let (m8, p50_8, p95_8, mx8) = stats(t_reload_to);
    let (m9, p50_9, p95_9, mx9) = stats(t_reload_bf);
    println!(
        "E16 Riverbend rebuild latency ({}-bit, {} segs, {} juncs, {} lanes, {} movs, {} live veh, {} reps):",
        usize::BITS,
        road_only.segments.len(),
        road_only.junctions.len(),
        c.net.lanes.len(),
        c.net.movements.len(),
        live,
        n_reps
    );
    println!("  road-only cold build_embedded:                                 mean {m1:.2} ms, p50 {p50_1:.2} ms, p95 {p95_1:.2} ms, max {mx1:.2} ms");
    println!("  full-net  cold build_embedded:                                 mean {m2:.2} ms, p50 {p50_2:.2} ms, p95 {p95_2:.2} ms, max {mx2:.2} ms");
    println!("  warm 1-seg edit typ (j={typ_j0}[{typ_m0}],{typ_j1}[{typ_m1}], {typ_turns}t) build_embedded: mean {m3:.2} ms, p50 {p50_3:.2} ms, p95 {p95_3:.2} ms, max {mx3:.2} ms");
    println!("  warm 1-seg edit typ begin_frame:                               mean {m4:.2} ms, p50 {p50_4:.2} ms, p95 {p95_4:.2} ms, max {mx4:.2} ms");
    println!("  warm 1-seg edit max (j={max_j0}[{max_m0}],{max_j1}[{max_m1}], {max_turns}t) build_embedded: mean {m5:.2} ms, p50 {p50_5:.2} ms, p95 {p95_5:.2} ms, max {mx5:.2} ms");
    println!("  warm 1-seg edit max begin_frame:                               mean {m6:.2} ms, p50 {p50_6:.2} ms, p95 {p95_6:.2} ms, max {mx6:.2} ms");
    println!("  warm unchanged (377/377) build_embedded:                       mean {m7:.2} ms, p50 {p50_7:.2} ms, p95 {p95_7:.2} ms, max {mx7:.2} ms");
    println!("  populated ({live} veh) reload take_over:                       mean {m8:.2} ms, p50 {p50_8:.2} ms, p95 {p95_8:.2} ms, max {mx8:.2} ms");
    println!("  populated ({live} veh) reload begin_frame:                     mean {m9:.2} ms, p50 {p50_9:.2} ms, p95 {p95_9:.2} ms, max {mx9:.2} ms");
}

/// Finds a conflicting pair of real-box movements `(ma, mb)` at an unsignalized junction in `n`
/// whose entry and exit lanes are long enough for stopping tests.
fn conflicting_movements(n: &traffic_core::net::Net) -> (u32, u32) {
    for ma in 0..n.movements.len() as u32 {
        let mva = n.movements[ma as usize];
        let j = &n.junctions[mva.junction as usize];
        if j.signal != traffic_core::rules::NONE {
            continue;
        }
        if n.lanes[mva.lane as usize].length < 4.0
            || n.lanes[mva.from_lane as usize].length < 60.0
            || n.lanes[mva.to_lane as usize].length < 60.0
        {
            continue;
        }
        for &mb in n.conflicts_of(ma) {
            let mvb = n.movements[mb as usize];
            if mvb.from_lane == mva.from_lane || mvb.to_lane == mva.to_lane {
                continue;
            }
            if n.lanes[mvb.lane as usize].length < 4.0
                || n.lanes[mvb.from_lane as usize].length < 60.0
                || n.lanes[mvb.to_lane as usize].length < 60.0
            {
                continue;
            }
            return (ma, mb);
        }
    }
    panic!("no suitable conflicting movement pair");
}

fn lane_coords(n: &traffic_core::net::Net, lane: u32) -> (u32, Direction, u8) {
    let l = &n.lanes[lane as usize];
    let dir = if l.node.is_multiple_of(2) {
        Direction::AToB
    } else {
        Direction::BToA
    };
    (n.node_segment[l.node as usize], dir, l.lane_no)
}

fn make_import(
    host: &EmbHost,
    trip_id: u32,
    place: Place,
    speed_m_s: f32,
    next_segs: &[u32],
) -> embedded::VehicleImport {
    let mut r = embedded::Route::default();
    for (k, &s) in next_segs.iter().enumerate().take(embedded::MAX_NEXT) {
        r.next[k] = s;
        r.len = (k + 1) as u8;
    }
    embedded::VehicleImport {
        key: embedded::VehicleKey {
            slot: trip_id,
            stamp: 1,
        },
        trip: TripId(trip_id),
        vehicle: host.trips()[0].vehicle,
        place,
        speed_m_s,
        route: r,
        entering: false,
    }
}

/// When `relocate` keeps a vehicle (`Relocated::Kept`) whose rear
/// moves back into a box after `tick_move` had cleared `rear_mov`, `emb_flush_puts` must run
/// `emb_host_conflicts` even when `put_list` is empty so a conflicting vehicle's grant is revoked.
#[test]
fn relocate_kept_back_into_box_rear_revokes_conflicting_grant() {
    use traffic_core::rules::NONE;
    use traffic_core::state::Phase;
    let (net, day) = city();
    let host = EmbHost::new(&net, day);
    let mut a = core(&net, &host, 1, true);
    let (ma, mb) = conflicting_movements(&a.net);
    let mva = a.net.movements[ma as usize];
    let mvb = a.net.movements[mb as usize];
    let veh = host.trips()[0].vehicle;
    let back = veh.front_m;
    let blen_a = a.net.lanes[mva.lane as usize].length;
    let flen_b = a.net.lanes[mvb.from_lane as usize].length;
    let (to_a_seg, to_a_dir, to_a_no) = lane_coords(&a.net, mva.to_lane);
    let (from_b_seg, from_b_dir, from_b_no) = lane_coords(&a.net, mvb.from_lane);
    let to_b_seg = a.net.node_segment[a.net.lanes[mvb.to_lane as usize].node as usize];

    // Car A starts at the end of box `ma` (front already onto `to_a` at `s = back - 0.5 < len`,
    // `rear_mov == ma`), moving fast enough to clear `veh.length_m` in one frame.
    let rec_a_start = make_import(
        &host,
        9201,
        Place::Box {
            junction: mva.junction,
            turn: mva.turn,
            offset_m: (blen_a - 0.5).max(0.0),
        },
        3.0,
        &[],
    );
    // Car B approaches `from_b`, far enough back that it can still stop after getting grant `mb`.
    let rec_b_start = make_import(
        &host,
        9202,
        Place::Road {
            segment: from_b_seg,
            direction: from_b_dir,
            lane: from_b_no,
            offset_m: flen_b - 30.0 - back,
        },
        1.5,
        &[to_b_seg],
    );
    let c0 = a.clock();
    a.take_over(c0, &[rec_a_start, rec_b_start]);
    a.begin_frame(&[], &[]);
    a.advance(SimDuration(4_000_000));
    a.check_invariants().expect("after frame 1");

    let ia = (0..a.veh.len())
        .find(|&i| a.veh[i].phase == Phase::Driving && a.veh[i].trip.trip == TripId(9201))
        .expect("car A driving");
    let ib = (0..a.veh.len())
        .find(|&i| a.veh[i].phase == Phase::Driving && a.veh[i].trip.trip == TripId(9202))
        .expect("car B driving");
    assert_eq!(a.veh[ia].lane, mva.to_lane, "A on exit lane");
    assert_eq!(a.veh[ia].rear_mov, NONE, "A cleared box rear");
    assert!(
        a.veh[ia].s >= veh.length_m,
        "A past length_m: {}",
        a.veh[ia].s
    );
    assert!(
        a.veh[ib].ncommit > 0 && a.veh[ib].commits[0] == mb,
        "B holds conflicting grant mb before relocate (ncommit={}, lane={}, s={}/{})",
        a.veh[ib].ncommit,
        a.veh[ib].lane,
        a.veh[ib].s,
        flen_b
    );

    // Host gap-clamps A back to its start-of-frame box position (carried onto `to_a` with
    // `s < length_m`, so `relocate` keeps A and restores `rear_mov = ma`, with NO `put` calls).
    let rec_a_held = make_import(
        &host,
        9201,
        Place::Road {
            segment: to_a_seg,
            direction: to_a_dir,
            lane: to_a_no,
            offset_m: 0.2,
        },
        0.0,
        &[],
    );
    let before_gb = a.emb_stats().host_conflict_gave_back;
    let res = a.relocate(&rec_a_held);
    assert_eq!(res, Ok(embedded::Relocated::Kept));
    assert_eq!(a.veh[ia].rear_mov, ma, "A's rear_mov restored to ma");

    // Next frame: `emb_flush_puts` must revoke B's conflicting grant even with `put_list` empty.
    a.begin_frame(&[], &[]);
    a.advance(SimDuration(8_000_000));
    a.check_invariants().expect("after frame 2");
    assert!(
        a.emb_stats().host_conflict_gave_back > before_gb,
        "conflicting grant was not revoked after relocate-kept back into box rear"
    );
    assert_ne!(
        a.veh[ib].lane, mvb.lane,
        "B entered conflicting box mb while A's rear was back in ma"
    );
}

/// `emb_settle_some` (cache-hit take-over with a miss in a
/// conflicting box) must call `emb_host_conflicts` to revoke the hit's conflicting grant.
#[test]
fn take_over_cache_hit_revokes_grant_against_miss_in_box() {
    use traffic_core::state::Phase;
    let (net, day) = city();
    let host = EmbHost::new(&net, day);
    let mut a = core(&net, &host, 1, true);
    let (ma, mb) = conflicting_movements(&a.net);
    let mva = a.net.movements[ma as usize];
    let mvb = a.net.movements[mb as usize];
    let veh = host.trips()[0].vehicle;
    let back = veh.front_m;
    let flen_b = a.net.lanes[mvb.from_lane as usize].length;
    let (from_b_seg, from_b_dir, from_b_no) = lane_coords(&a.net, mvb.from_lane);
    let to_b_seg = a.net.node_segment[a.net.lanes[mvb.to_lane as usize].node as usize];

    let rec_b = make_import(
        &host,
        9211,
        Place::Road {
            segment: from_b_seg,
            direction: from_b_dir,
            lane: from_b_no,
            offset_m: flen_b - 25.0 - back,
        },
        1.5,
        &[to_b_seg],
    );
    let c0 = a.clock();
    a.take_over(c0, &[rec_b]);
    a.begin_frame(&[], &[]);
    a.advance(SimDuration(2_000_000));

    let ib = (0..a.veh.len())
        .find(|&i| a.veh[i].phase == Phase::Driving && a.veh[i].trip.trip == TripId(9211))
        .expect("car B driving");
    assert!(
        a.veh[ib].ncommit > 0 && a.veh[ib].commits[0] == mb,
        "B should hold grant mb before take_over"
    );

    let mut hb = Vec::new();
    a.handback(&mut hb);
    let b_now = hb.iter().find(|h| h.trip == TripId(9211)).expect("B in hb");
    let rec_b_hit = make_import(&host, 9211, b_now.place, b_now.speed_m_s, &[to_b_seg]);
    let rec_a_miss = make_import(
        &host,
        9212,
        Place::Box {
            junction: mva.junction,
            turn: mva.turn,
            offset_m: 1.0,
        },
        0.0,
        &[],
    );

    let hits0 = a.emb_stats().cache_hits;
    let gb0 = a.emb_stats().host_conflict_gave_back;
    let clk = a.clock();
    a.take_over(clk, &[rec_b_hit, rec_a_miss]);
    assert!(a.emb_stats().cache_hits > hits0, "B must be a cache hit");

    // `begin_frame` runs `emb_settle_some`, which must revoke B's conflicting grant.
    a.begin_frame(&[], &[]);
    assert!(
        a.emb_stats().host_conflict_gave_back > gb0,
        "emb_settle_some did not revoke hit's conflicting grant"
    );
    a.advance(SimDuration(8_000_000));
    a.check_invariants().expect("after cache-hit take_over");
    let ib2 = (0..a.veh.len())
        .find(|&i| a.veh[i].phase == Phase::Driving && a.veh[i].trip.trip == TripId(9211))
        .expect("car B still driving");
    assert_ne!(
        a.veh[ib2].lane, mvb.lane,
        "B entered conflicting box mb while miss A was in ma"
    );
}

/// `put` of a vehicle on an exit road with `s < length_m`
/// (`EMB_REAR_UNKNOWN`, `rear_mov == NONE`) holds every incoming movement via `emb_rear_hold`,
/// and `emb_host_conflicts` must also revoke existing grants conflicting with those movements.
#[test]
fn put_unknown_rear_on_exit_lane_revokes_conflicting_grant() {
    use traffic_core::state::{flag, Phase};
    let (net, day) = city();
    let host = EmbHost::new(&net, day);
    let mut a = core(&net, &host, 1, true);
    let (ma, mb) = conflicting_movements(&a.net);
    let mva = a.net.movements[ma as usize];
    let mvb = a.net.movements[mb as usize];
    let veh = host.trips()[0].vehicle;
    let back = veh.front_m;
    let flen_b = a.net.lanes[mvb.from_lane as usize].length;
    let (to_a_seg, to_a_dir, to_a_no) = lane_coords(&a.net, mva.to_lane);
    let (from_b_seg, from_b_dir, from_b_no) = lane_coords(&a.net, mvb.from_lane);
    let to_b_seg = a.net.node_segment[a.net.lanes[mvb.to_lane as usize].node as usize];

    let rec_b = make_import(
        &host,
        9221,
        Place::Road {
            segment: from_b_seg,
            direction: from_b_dir,
            lane: from_b_no,
            offset_m: flen_b - 25.0 - back,
        },
        1.5,
        &[to_b_seg],
    );
    let c0 = a.clock();
    a.take_over(c0, &[rec_b]);
    a.begin_frame(&[], &[]);
    a.advance(SimDuration(2_000_000));

    let ib = (0..a.veh.len())
        .find(|&i| a.veh[i].phase == Phase::Driving && a.veh[i].trip.trip == TripId(9221))
        .expect("car B driving");
    assert!(
        a.veh[ib].ncommit > 0 && a.veh[ib].commits[0] == mb,
        "B holds grant mb before put"
    );

    // Put A on exit lane `to_a` with `0.2 + back < length_m` (`EMB_REAR_UNKNOWN`).
    let rec_a = make_import(
        &host,
        9222,
        Place::Road {
            segment: to_a_seg,
            direction: to_a_dir,
            lane: to_a_no,
            offset_m: 0.2,
        },
        0.0,
        &[],
    );
    let gb0 = a.emb_stats().host_conflict_gave_back;
    a.put(&rec_a).expect("put A on exit lane");
    let ia = (0..a.veh.len())
        .find(|&i| a.veh[i].phase == Phase::Driving && a.veh[i].trip.trip == TripId(9222))
        .expect("car A placed");
    assert_ne!(
        a.veh[ia].flags & flag::EMB_REAR_UNKNOWN,
        0,
        "A should have EMB_REAR_UNKNOWN set"
    );

    a.begin_frame(&[], &[]);
    a.advance(SimDuration(8_000_000));
    a.check_invariants().expect("after unknown-rear put");
    assert!(
        a.emb_stats().host_conflict_gave_back > gb0,
        "EMB_REAR_UNKNOWN put did not revoke conflicting grant"
    );
    assert_ne!(
        a.veh[ib].lane, mvb.lane,
        "B entered conflicting box mb while A held unknown rear on to_a"
    );
}

/// A vehicle standing with its front already inside a box (handed
/// back on its entry lane with `released == true`) that the host gap-clamps slightly back while
/// standing (`moved == 0`) must stay in its box with `released == true`, rather than being
/// rebuilt into `EMB_OVER_LINE` with `released == false`.
#[test]
fn relocate_standing_in_box_keeps_right_and_occupancy() {
    use traffic_core::state::{flag, Phase};
    let (net, day) = city();
    let host = EmbHost::new(&net, day);
    let mut a = core(&net, &host, 1, true);
    let (ma, mb) = conflicting_movements(&a.net);
    let mva = a.net.movements[ma as usize];
    let mvb = a.net.movements[mb as usize];
    let veh = host.trips()[0].vehicle;
    let back = veh.front_m;
    let flen_a = a.net.lanes[mva.from_lane as usize].length;
    let (from_a_seg, from_a_dir, from_a_no) = lane_coords(&a.net, mva.from_lane);
    let (to_a_seg, to_a_dir, to_a_no) = lane_coords(&a.net, mva.to_lane);

    // Put a host-moved blocker inside the box (front at `1.5 + length + 3.0`, so rear is at
    // `4.5 m`) so A stops at `s ~ 1.5 m < front_m` with its front inside box `ma`.
    let blocker = make_import(
        &host,
        9230,
        Place::Box {
            junction: mva.junction,
            turn: mva.turn,
            offset_m: 1.5 + veh.length_m + 3.0 - back,
        },
        0.0,
        &[],
    );
    // A starts moving past its line into box `ma` (front 1.2 m into `ma`).
    let rec_a = make_import(
        &host,
        9231,
        Place::Road {
            segment: from_a_seg,
            direction: from_a_dir,
            lane: from_a_no,
            offset_m: flen_a + 1.2 - back,
        },
        1.5,
        &[to_a_seg],
    );
    let c0 = a.clock();
    a.take_over(c0, &[blocker, rec_a]);
    assert!(a.set_host_moved(TripId(9230)));

    // Run until A comes to a complete stop inside box `ma` with `v.s < back` (so handback is on
    // `from_a` with `released == true`), then run one more frame with `moved == 0`.
    let mut hb = Vec::new();
    for _ in 0..8 {
        a.begin_frame(&[], &[]);
        a.advance(SimDuration(2_000_000));
        hb.clear();
        a.handback(&mut hb);
    }
    let ia = (0..a.veh.len())
        .find(|&i| a.veh[i].phase == Phase::Driving && a.veh[i].trip.trip == TripId(9231))
        .expect("car A driving");
    assert_eq!(a.veh[ia].lane, mva.lane, "A front is inside box ma");
    assert!(
        a.veh[ia].s > 0.5 && a.veh[ia].s < back,
        "A front inside box but position on from_a: s={}",
        a.veh[ia].s
    );
    assert!(a.veh[ia].v < 1e-3, "A standing: v={}", a.veh[ia].v);
    let h_before = hb.iter().find(|h| h.trip == TripId(9231)).expect("A in hb");
    assert!(
        h_before.released,
        "A must be released while front is in box"
    );
    let Place::Road { offset_m, .. } = h_before.place else {
        panic!("expected road handback, got {:?}", h_before.place);
    };

    // Host writer clamps A back 0.15 m on `from_a` while standing (`moved == 0`, front still in box).
    let rec_clamped = make_import(
        &host,
        9231,
        Place::Road {
            segment: from_a_seg,
            direction: from_a_dir,
            lane: from_a_no,
            offset_m: offset_m - 0.15,
        },
        0.0,
        &[to_a_seg],
    );
    let res = a.relocate(&rec_clamped);
    assert_eq!(
        res,
        Ok(embedded::Relocated::Kept),
        "clamping standing box car on from_a must keep it in box ma"
    );
    assert_eq!(a.veh[ia].lane, mva.lane, "A must remain in box ma");
    assert_eq!(
        a.veh[ia].flags & flag::EMB_OVER_LINE,
        0,
        "A must not be degraded to EMB_OVER_LINE"
    );
    assert!(
        a.lists.occupants[ma as usize] >= 1,
        "box occupancy must remain held"
    );

    a.begin_frame(&[], &[]);
    a.advance(SimDuration(2_000_000));
    a.check_invariants().expect("after box-standing relocate");
    hb.clear();
    a.handback(&mut hb);
    let h_after = hb.iter().find(|h| h.trip == TripId(9231)).expect("A in hb");
    assert!(
        h_after.released,
        "A must keep released == true after standing box relocate"
    );

    // Contrast (CONTRACT 23.27 (g)): a cold `take_over` of a standing over-line car blocked by a
    // conflicting box vehicle keeps it on `from_a` with `EMB_OVER_LINE`, `released == false`,
    // and does not advance it while blocked.
    let _ = (to_a_dir, to_a_no);
    let conflict_blocker = make_import(
        &host,
        9233,
        Place::Box {
            junction: mvb.junction,
            turn: mvb.turn,
            offset_m: 1.0,
        },
        0.0,
        &[],
    );
    let cold_over = make_import(
        &host,
        9232,
        Place::Road {
            segment: from_a_seg,
            direction: from_a_dir,
            lane: from_a_no,
            offset_m: flen_a + 0.8 - back,
        },
        0.0,
        &[to_a_seg],
    );
    let mut b = core(&net, &host, 1, true);
    let c1 = b.clock();
    b.take_over(c1, &[conflict_blocker, cold_over]);
    assert!(b.set_host_moved(TripId(9233)));
    b.begin_frame(&[], &[]);
    b.advance(SimDuration(2_000_000));
    hb.clear();
    b.handback(&mut hb);
    let hc = hb
        .iter()
        .find(|h| h.trip == TripId(9232))
        .expect("cold car");
    assert!(!hc.released, "cold standing over-line car has no right");
    assert_eq!(hc.place, cold_over.place, "cold over-line car stays put");
}

/// Live-450 Anomaly #3: `set_route` while front is in a box accepts matching exit updates (both
/// from `from_lane` and from `Place::Box`), refuses genuine exit mismatches (CONTRACT 23.16 /
/// 23.30), and preserves handback + two-leg route skip across a multi-inlet plain join.
#[test]
fn set_route_in_box_and_multi_inlet_plain_join() {
    use traffic_core::state::Phase;
    // Part 1: matching vs mismatched `set_route` while front is in a box.
    let (net, day) = city();
    let host = EmbHost::new(&net, day);
    let mut a = core(&net, &host, 1, true);
    let (ma, _mb) = conflicting_movements(&a.net);
    let mva = a.net.movements[ma as usize];
    let veh = host.trips()[0].vehicle;
    let back = veh.front_m;
    let flen_a = a.net.lanes[mva.from_lane as usize].length;
    let (from_a_seg, from_a_dir, from_a_no) = lane_coords(&a.net, mva.from_lane);
    let to_a_node = a.net.lanes[mva.to_lane as usize].node;
    let to_a_seg = a.net.node_segment[to_a_node as usize];
    // Find two distinct outgoing segments from `to_a_node` and another exit segment from `from_a`.
    let (ea, eb) = (
        a.net.edge_offsets[to_a_node as usize] as usize,
        a.net.edge_offsets[to_a_node as usize + 1] as usize,
    );
    let next_from_exit: Vec<u32> = a.net.edge_to[ea..eb]
        .iter()
        .map(|&n| a.net.node_segment[n as usize])
        .collect();
    assert!(!next_from_exit.is_empty(), "exit node has outgoing edge");
    let other_exit_seg = a
        .net
        .movements_of_lane(mva.from_lane)
        .iter()
        .map(|&m| {
            let to = a.net.movements[m as usize].to_lane;
            a.net.node_segment[a.net.lanes[to as usize].node as usize]
        })
        .find(|&s| s != to_a_seg && !next_from_exit.contains(&s))
        .expect("another exit segment from from_a");

    // Car A: front 1.0 m into box `ma`, host position on `from_a`.
    let rec_a = make_import(
        &host,
        9241,
        Place::Road {
            segment: from_a_seg,
            direction: from_a_dir,
            lane: from_a_no,
            offset_m: flen_a + 1.0 - back,
        },
        1.5,
        &[to_a_seg],
    );
    // Car B: host position directly in `Place::Box(ma)`.
    let rec_b = make_import(
        &host,
        9242,
        Place::Box {
            junction: mva.junction,
            turn: mva.turn,
            offset_m: 1.0,
        },
        1.5,
        &[next_from_exit[0]],
    );
    let c0 = a.clock();
    a.take_over(c0, &[rec_a, rec_b]);
    let mut r_match = embedded::Route::default();
    r_match.next[..2].copy_from_slice(&[to_a_seg, next_from_exit[0]]);
    r_match.len = 2;
    assert!(
        a.set_route(TripId(9241), &r_match),
        "matching exit from from_lane while front is in box must succeed"
    );
    let mut r_box = embedded::Route::default();
    r_box.next[0] = *next_from_exit.last().unwrap();
    r_box.len = 1;
    assert!(
        a.set_route(TripId(9242), &r_box),
        "downstream update from Place::Box must succeed"
    );
    let mut r_bad = embedded::Route::default();
    r_bad.next[0] = other_exit_seg;
    r_bad.len = 1;
    assert!(
        !a.set_route(TripId(9241), &r_bad),
        "mismatched box exit must be refused (CONTRACT 23.16 / 23.30)"
    );

    // Part 2: multi-inlet plain join before a short road feeding a box.
    // On a 3x2 grid, junction (1,0) has two incoming roads (from (0,0) and (1,1)) into the
    // short road segment heading east to (2,0). Mark the eastbound through turn at (1,0) as a
    // zero-length plain join and shorten the road from (1,0) to (2,0) to 1.0 m.
    let g = grid(4, 2, 100.0, 1, &[], false);
    // Locate the three collinear eastbound segments along y=0: (0,0)->(1,0)->(2,0)->(3,0).
    let seg_between = |a_j: u32, b_j: u32| -> (u32, Direction) {
        for s in &g.net.segments {
            if s.junction_a.0 == a_j && s.junction_b.0 == b_j {
                return (s.id.0, Direction::AToB);
            }
            if s.junction_a.0 == b_j && s.junction_b.0 == a_j {
                return (s.id.0, Direction::BToA);
            }
        }
        panic!("no segment between {a_j} and {b_j}");
    };
    let (j0, j1, j2, j3) = (0u32, 1u32, 2u32, 3u32);
    let (s0, d0) = seg_between(j0, j1);
    let (s1, d1) = seg_between(j1, j2);
    let (s2, _d2) = seg_between(j2, j3);
    let mut lengths = embedded::LaneLengths::default();
    lengths.roads.push(embedded::RoadLaneLength {
        segment: s1,
        direction: d1,
        lane: 0,
        length_m: 1.0,
    });
    let j1_spec = g.net.junctions.iter().find(|j| j.id.0 == j1).unwrap();
    let join_turn = j1_spec
        .turns
        .iter()
        .position(|t| t.from_segment.0 == s0 && t.to_segment.0 == s1 && t.from_lane == 0)
        .expect("through turn at j1");
    lengths.turns.push(embedded::TurnLength {
        junction: j1,
        turn: join_turn as u32,
        length_m: 0.0,
    });
    let mut core = Core::new(
        Config {
            tick_s: 0.1,
            max_vehicles: 4,
            ..Config::default()
        },
        Rules::lane3(SignalKind::Pressure),
    );
    core.build_embedded(&g.net, &lengths);
    let n0 = traffic_core::net::Net::node_of(s0 as usize, d0);
    let up_lane = core.net.lane_of(n0, 0);
    let up_len = core.net.lanes[up_lane as usize].length;
    let n1 = traffic_core::net::Net::node_of(s1 as usize, d1);
    let mid_lane = core.net.lane_of(n1, 0);
    let distinct_inlets = core
        .net
        .movements_into(mid_lane)
        .iter()
        .filter(|&&m| {
            let fn_ = core.net.lanes[core.net.movements[m as usize].from_lane as usize].node;
            core.net.node_segment[fn_ as usize] != s1
        })
        .count();
    assert!(
        distinct_inlets > 1,
        "mid_lane must have >1 distinct incoming segment (got {distinct_inlets}) so emb_before_plain_join alone is ambiguous"
    );

    let mut route = embedded::Route::default();
    route.next[..2].copy_from_slice(&[s1, s2]);
    route.len = 2;
    let mut vtype = trip(0, 0, &[0], 6.0).vehicle;
    vtype.front_m = 3.0;
    // Start 2.5 m before the end of s0 (front carried across j1's zero-length plain join onto
    // the 1.0 m short road `mid_lane` with `rear_mov == j1_turn`) and advance into the box at j2.
    let car = embedded::VehicleImport {
        key: embedded::VehicleKey { slot: 0, stamp: 1 },
        trip: TripId(0),
        vehicle: vtype,
        place: Place::Road {
            segment: s0,
            direction: d0,
            lane: 0,
            offset_m: up_len - 2.5,
        },
        speed_m_s: 2.0,
        route,
        entering: false,
    };
    core.take_over(core.clock(), &[car]);
    for _ in 0..10 {
        core.begin_frame(&[], &[]);
        core.advance(SimDuration(100_000));
        let v = core
            .veh
            .iter()
            .find(|v| v.phase == Phase::Driving)
            .expect("car driving");
        let l = &core.net.lanes[v.lane as usize];
        if l.is_box() && core.net.movements[l.movement as usize].from_lane == mid_lane && v.s > 0.2
        {
            break;
        }
    }
    let v = core
        .veh
        .iter()
        .find(|v| v.phase == Phase::Driving)
        .expect("car driving");
    assert!(
        core.net.lanes[v.lane as usize].is_box(),
        "front in box at j2"
    );
    let box_mov = core.net.lanes[v.lane as usize].movement;
    assert_eq!(
        core.net.movements[box_mov as usize].from_lane, mid_lane,
        "front must be in j2 box (out of mid_lane), not j1 box"
    );
    assert!(v.s < vtype.front_m - 1.0, "host pos still on s0: s={}", v.s);

    let mut out = Vec::new();
    core.handback(&mut out);
    assert!(
        matches!(
            out[0].place,
            Place::Road {
                segment,
                direction,
                lane: 0,
                offset_m
            } if segment == s0 && direction == d0 && offset_m >= 0.0
        ),
        "expected handback on upstream s0 across multi-inlet plain join, got {:?}",
        out[0].place
    );
    assert!(out[0].released);
    assert!(
        core.set_route(car.trip, &route),
        "two-leg route from s0 across multi-inlet plain join must be accepted"
    );
}

fn assert_conflict_and_split_tables_bit_exact(
    reused: &traffic_core::net::Net,
    fresh: &traffic_core::net::Net,
    label: &str,
) {
    assert_eq!(
        reused.movements.len(),
        fresh.movements.len(),
        "{label}: movement count mismatch"
    );
    for (m, (rm, fm)) in reused
        .movements
        .iter()
        .zip(fresh.movements.iter())
        .enumerate()
    {
        assert_eq!(rm.conf_off, fm.conf_off, "{label}: mov {m} conf_off");
        assert_eq!(rm.conf_len, fm.conf_len, "{label}: mov {m} conf_len");
    }
    assert_eq!(reused.conflicts, fresh.conflicts, "{label}: conflicts IDs");
    assert_eq!(
        reused.conflict_at.len(),
        fresh.conflict_at.len(),
        "{label}: conflict_at len"
    );
    for (i, (&ra, &fa)) in reused
        .conflict_at
        .iter()
        .zip(fresh.conflict_at.iter())
        .enumerate()
    {
        assert_eq!(
            ra.to_bits(),
            fa.to_bits(),
            "{label}: conflict_at[{i}] bits ({ra} vs {fa})"
        );
    }
    assert_eq!(
        reused.mov_split_off, fresh.mov_split_off,
        "{label}: mov_split_off"
    );
    assert_eq!(
        reused.mov_split.len(),
        fresh.mov_split.len(),
        "{label}: mov_split len"
    );
    for (i, (&rs, &fs)) in reused
        .mov_split
        .iter()
        .zip(fresh.mov_split.iter())
        .enumerate()
    {
        assert_eq!(
            rs.to_bits(),
            fs.to_bits(),
            "{label}: mov_split[{i}] bits ({rs} vs {fs})"
        );
    }
}

fn stretched_lane_lengths(
    net: &Network,
    road_scale: f32,
    turn_scale: f32,
) -> embedded::LaneLengths {
    let mut roads = Vec::new();
    for (si, seg) in net.segments.iter().enumerate() {
        for (dir, lanes) in [
            (Direction::AToB, &seg.lanes_a_to_b),
            (Direction::BToA, &seg.lanes_b_to_a),
        ] {
            for k in 0..lanes.len() {
                roads.push(embedded::RoadLaneLength {
                    segment: si as u32,
                    direction: dir,
                    lane: k as u8,
                    length_m: 120.0 * road_scale + k as f32 * 0.5,
                });
            }
        }
    }
    let mut turns = Vec::new();
    for (ji, j) in net.junctions.iter().enumerate() {
        for ti in 0..j.turns.len() {
            turns.push(embedded::TurnLength {
                junction: ji as u32,
                turn: ti as u32,
                length_m: 18.0 * turn_scale + (ti % 5) as f32 * 0.25,
            });
        }
    }
    embedded::LaneLengths { roads, turns }
}

/// E16 warm-rebuild conflict/split reuse: verifies bit-exact offsets, rebased movement IDs, and
/// float bits against a fresh uncached `Core::build_embedded` across host `LaneLengths`
/// stretching, segment/junction reorders, turn reorders, geometry edits, lane edits, added/removed
/// turns, and `NetParams` parameter changes.
#[test]
fn warm_rebuild_reuses_conflicts_and_splits_bit_exactly() {
    let (base, _) = city();
    let total_juncs = base.junctions.len() as u32;
    let make_fresh = |cfg: Config, net: &Network, lengths: &embedded::LaneLengths| -> Core {
        let mut f = Core::new(cfg, Rules::lane3(SignalKind::Pressure));
        f.build_embedded(net, lengths);
        assert_eq!(f.net.reused_conflict_junctions, 0);
        assert_eq!(f.net.reused_split_lanes, 0);
        f
    };

    let base_cfg = Config {
        tick_s: 1.0,
        threads: 1,
        max_vehicles: 1024,
        ..Config::default()
    };
    let mut c = Core::new(base_cfg, Rules::lane3(SignalKind::Pressure));
    let len_a = stretched_lane_lengths(&base, 1.35, 1.45);
    c.build_embedded(&base, &len_a);
    assert_eq!(
        c.net.reused_conflict_junctions, 0,
        "cold build must not reuse"
    );
    assert_eq!(c.net.reused_split_lanes, 0, "cold build must not reuse");

    // 1) Host LaneLengths stretching: `old` was stretched by `len_a`, now rebuild with `len_b`.
    let len_b = stretched_lane_lengths(&base, 0.75, 0.80);
    c.build_embedded(&base, &len_b);
    let fresh = make_fresh(base_cfg, &base, &len_b);
    assert_eq!(c.net.reused_conflict_junctions, total_juncs);
    assert!(c.net.reused_split_lanes > 0);
    assert_conflict_and_split_tables_bit_exact(&c.net, &fresh.net, "lane_lengths_stretch");

    // 2) Full segment + junction reorder (all movement indices change; stable IDs match).
    let mut reordered = base.clone();
    reordered.segments.reverse();
    reordered.junctions.reverse();
    let len_re = stretched_lane_lengths(&reordered, 1.25, 1.15);
    c.build_embedded(&reordered, &len_re);
    let fresh = make_fresh(base_cfg, &reordered, &len_re);
    assert_eq!(c.net.reused_conflict_junctions, total_juncs);
    assert!(c.net.reused_split_lanes > 0);
    assert_conflict_and_split_tables_bit_exact(&c.net, &fresh.net, "segment_and_junction_reorder");

    // Reset to `base` with stretching.
    c.build_embedded(&base, &len_a);

    // 3) Reorder turns inside a single multi-turn junction (must fall back for that junction only).
    let mut turn_reordered = base.clone();
    let rj = turn_reordered
        .junctions
        .iter()
        .position(|j| j.turns.len() >= 4)
        .expect("multi-turn junction");
    turn_reordered.junctions[rj].turns.reverse();
    c.build_embedded(&turn_reordered, &len_a);
    let fresh = make_fresh(base_cfg, &turn_reordered, &len_a);
    assert_eq!(c.net.reused_conflict_junctions, total_juncs - 1);
    assert_conflict_and_split_tables_bit_exact(&c.net, &fresh.net, "turn_reorder");

    // Reset to `base` with stretching.
    c.build_embedded(&base, &len_a);

    // 4) Single-segment geometry edit (tiny 1e-4 perturbation on 1 segment + its 2 endpoint juncs).
    let mut geom_edited = base.clone();
    let seg_i = geom_edited
        .segments
        .iter()
        .position(|s| s.junction_a != s.junction_b)
        .expect("interior segment");
    let seg_id = geom_edited.segments[seg_i].id;
    let (ja, jb) = (
        geom_edited.segments[seg_i].junction_a,
        geom_edited.segments[seg_i].junction_b,
    );
    geom_edited.segments[seg_i].curve.points[1].x += 0.1;
    for j in &mut geom_edited.junctions {
        if j.id == ja || j.id == jb {
            if let Some(t) = j
                .turns
                .iter_mut()
                .find(|t| t.from_segment == seg_id || t.to_segment == seg_id)
            {
                t.curve.points[1].x += 1e-4;
            }
        }
    }
    c.build_embedded(&geom_edited, &len_a);
    let fresh = make_fresh(base_cfg, &geom_edited, &len_a);
    assert_eq!(c.net.reused_conflict_junctions, total_juncs - 2);
    assert_conflict_and_split_tables_bit_exact(&c.net, &fresh.net, "single_seg_geom_edit");

    // Reset to `base` with stretching.
    c.build_embedded(&base, &len_a);

    // 5) Lane edit: drop outer lane on one segment (changes from_lane/to_lane validity at endpoints).
    let mut lane_edited = base.clone();
    lane_edited.segments[seg_i].lanes_a_to_b.pop();
    lane_edited.segments[seg_i].lanes_b_to_a.pop();
    let len_lane = stretched_lane_lengths(&lane_edited, 1.1, 1.2);
    c.build_embedded(&lane_edited, &len_lane);
    let fresh = make_fresh(base_cfg, &lane_edited, &len_lane);
    assert_eq!(c.net.reused_conflict_junctions, total_juncs - 2);
    assert_conflict_and_split_tables_bit_exact(&c.net, &fresh.net, "lane_count_edit");

    // Reset to `base` with stretching.
    c.build_embedded(&base, &len_a);

    // 6) Added & removed turns on two distinct junctions.
    let mut turn_edited = base.clone();
    let mut multi: Vec<usize> = turn_edited
        .junctions
        .iter()
        .enumerate()
        .filter(|(_, j)| j.turns.len() >= 4)
        .map(|(i, _)| i)
        .take(2)
        .collect();
    assert_eq!(multi.len(), 2);
    let (ja_i, jb_i) = (multi.remove(0), multi.remove(0));
    turn_edited.junctions[ja_i].turns.pop();
    let mut extra = turn_edited.junctions[jb_i].turns[0].clone();
    extra.curve.points[1].y += 0.25;
    turn_edited.junctions[jb_i].turns.push(extra);
    let len_te = stretched_lane_lengths(&turn_edited, 1.05, 1.15);
    c.build_embedded(&turn_edited, &len_te);
    let fresh = make_fresh(base_cfg, &turn_edited, &len_te);
    assert_eq!(c.net.reused_conflict_junctions, total_juncs - 2);
    assert_conflict_and_split_tables_bit_exact(&c.net, &fresh.net, "add_remove_turns");

    // Reset to `base` with stretching.
    c.build_embedded(&base, &len_a);

    // 7a) Parameter change: `conflict_distance_m` changes -> conflicts recompute, splits reuse.
    let mut cfg_cd = base_cfg;
    cfg_cd.net.conflict_distance_m += 0.35;
    c.cfg.net.conflict_distance_m = cfg_cd.net.conflict_distance_m;
    c.build_embedded(&base, &len_a);
    let fresh = make_fresh(cfg_cd, &base, &len_a);
    assert_eq!(c.net.reused_conflict_junctions, 0);
    assert!(c.net.reused_split_lanes > 0);
    assert_conflict_and_split_tables_bit_exact(&c.net, &fresh.net, "param_conflict_distance");

    // 7b) Parameter change: `split_width_m` changes -> splits recompute, conflicts reuse.
    let mut cfg_sw = cfg_cd;
    cfg_sw.net.split_width_m += 0.25;
    c.cfg.net.split_width_m = cfg_sw.net.split_width_m;
    c.build_embedded(&base, &len_a);
    let fresh = make_fresh(cfg_sw, &base, &len_a);
    assert_eq!(c.net.reused_conflict_junctions, total_juncs);
    assert_eq!(c.net.reused_split_lanes, 0);
    assert_conflict_and_split_tables_bit_exact(&c.net, &fresh.net, "param_split_width");

    // 7c) Parameter change: `box_subdivisions` changes -> both recompute.
    let mut cfg_sub = cfg_sw;
    cfg_sub.net.box_subdivisions += 4;
    c.cfg.net.box_subdivisions = cfg_sub.net.box_subdivisions;
    c.build_embedded(&base, &len_a);
    let fresh = make_fresh(cfg_sub, &base, &len_a);
    assert_eq!(c.net.reused_conflict_junctions, 0);
    assert_eq!(c.net.reused_split_lanes, 0);
    assert_conflict_and_split_tables_bit_exact(&c.net, &fresh.net, "param_box_subdivisions");
}

/// Real Riverbend (`vectors/day_a_busiest_hour.tcv`: 429 segments, 377 junctions, 4,436 movements)
/// bit-exact conflict/split reuse check across host `LaneLengths`, reorder, geometry edit, and
/// turn removal on the largest (52-movement) junction.
#[test]
fn warm_rebuild_reuse_bit_exact_on_riverbend() {
    use std::path::PathBuf;
    let path =
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../vectors/day_a_busiest_hour.tcv");
    let bytes = std::fs::read(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    let vec = traffic_contract::vectors::read(&bytes).expect("read day_a_busiest_hour.tcv");
    let road_only = Network {
        road_types: vec.network.road_types.clone(),
        segments: vec.network.segments.clone(),
        junctions: vec.network.junctions.clone(),
        lots: Vec::new(),
        buildings: Vec::new(),
        seat_groups: Vec::new(),
        destinations: Vec::new(),
    };
    let lengths = &vec.lengths;
    let total_juncs = road_only.junctions.len() as u32;
    let cfg = Config {
        tick_s: 2.0,
        threads: 1,
        max_vehicles: 64,
        ..Config::default()
    };

    let mut c = Core::new(cfg, Rules::lane3(SignalKind::Pressure));
    c.build_embedded(&road_only, lengths);
    assert_eq!(c.net.reused_conflict_junctions, 0);

    // 1) Reorder segments + junctions on full Riverbend after host LaneLengths stretching.
    let mut reordered = road_only.clone();
    reordered.segments.reverse();
    reordered.junctions.reverse();
    c.build_embedded(&reordered, &embedded::LaneLengths::default());
    let mut fresh = Core::new(cfg, Rules::lane3(SignalKind::Pressure));
    fresh.build_embedded(&reordered, &embedded::LaneLengths::default());
    assert_eq!(c.net.reused_conflict_junctions, total_juncs);
    assert_conflict_and_split_tables_bit_exact(&c.net, &fresh.net, "riverbend_reorder");

    // 2) Single-segment geometry edit back from reordered -> edited seg 0 (2 junctions changed).
    let mut edited = road_only.clone();
    let seg_id = edited.segments[0].id;
    let (j0, j1) = (edited.segments[0].junction_a, edited.segments[0].junction_b);
    edited.segments[0].curve.points[1].x += 0.10;
    for j in &mut edited.junctions {
        if j.id == j0 || j.id == j1 {
            for t in &mut j.turns {
                if t.from_segment == seg_id || t.to_segment == seg_id {
                    t.curve.points[1].x += 0.05;
                }
            }
        }
    }
    c.build_embedded(&edited, lengths);
    let mut fresh = Core::new(cfg, Rules::lane3(SignalKind::Pressure));
    fresh.build_embedded(&edited, lengths);
    assert_eq!(c.net.reused_conflict_junctions, total_juncs - 2);
    assert_conflict_and_split_tables_bit_exact(&c.net, &fresh.net, "riverbend_single_edit");

    // 3) Remove one turn from the largest junction (52 movements) while keeping others unchanged.
    let mut big_edit = edited.clone();
    let max_j = big_edit
        .junctions
        .iter()
        .enumerate()
        .max_by_key(|(_, j)| j.turns.len())
        .map(|(i, _)| i)
        .unwrap();
    big_edit.junctions[max_j].turns.pop();
    c.build_embedded(&big_edit, lengths);
    let mut fresh = Core::new(cfg, Rules::lane3(SignalKind::Pressure));
    fresh.build_embedded(&big_edit, lengths);
    assert_eq!(c.net.reused_conflict_junctions, total_juncs - 1);
    assert_conflict_and_split_tables_bit_exact(&c.net, &fresh.net, "riverbend_max_junc_pop");
}

/// Verifies Lever B (2D AABB conflict culling + `pos_at`/`pt_seg_dist2` in `split_along`)
/// produces bit-exact `conflicts`, `conflict_at`, and `mov_split` tables vs the naive
/// `seg_dist2`/`point_at` reference across all 377 junctions and 4,436 movements of Riverbend.
#[test]
fn naive_conflicts_and_splits_match_riverbend_bit_exactly() {
    use std::path::PathBuf;
    let path =
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../vectors/day_a_busiest_hour.tcv");
    let bytes = std::fs::read(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    let vec = traffic_contract::vectors::read(&bytes).expect("read day_a_busiest_hour.tcv");
    let road_only = Network {
        road_types: vec.network.road_types.clone(),
        segments: vec.network.segments.clone(),
        junctions: vec.network.junctions.clone(),
        lots: Vec::new(),
        buildings: Vec::new(),
        seat_groups: Vec::new(),
        destinations: Vec::new(),
    };
    let p = traffic_core::net::NetParams::default();
    let n = traffic_core::net::Net::build(&road_only, &p);

    let naive_seg_dist2 = |a0: [f32; 3], a1: [f32; 3], b0: [f32; 3], b1: [f32; 3]| -> f32 {
        let cross = |o: [f32; 3], q: [f32; 3], r: [f32; 3]| {
            (q[0] - o[0]) * (r[1] - o[1]) - (q[1] - o[1]) * (r[0] - o[0])
        };
        let d1 = cross(a0, a1, b0);
        let d2 = cross(a0, a1, b1);
        let d3 = cross(b0, b1, a0);
        let d4 = cross(b0, b1, a1);
        if ((d1 > 0.0 && d2 < 0.0) || (d1 < 0.0 && d2 > 0.0))
            && ((d3 > 0.0 && d4 < 0.0) || (d3 < 0.0 && d4 > 0.0))
        {
            return 0.0;
        }
        let pt = |q: [f32; 3], s0: [f32; 3], s1: [f32; 3]| {
            let d = [s1[0] - s0[0], s1[1] - s0[1], s1[2] - s0[2]];
            let l2 = d[0] * d[0] + d[1] * d[1];
            let t = if l2 > 0.0 {
                (((q[0] - s0[0]) * d[0] + (q[1] - s0[1]) * d[1]) / l2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let x = s0[0] + d[0] * t - q[0];
            let y = s0[1] + d[1] * t - q[1];
            x * x + y * y
        };
        pt(a0, b0, b1)
            .min(pt(a1, b0, b1))
            .min(pt(b0, a0, a1))
            .min(pt(b1, a0, a1))
    };

    // 1) Naive conflicts + conflict_at across all 377 junctions.
    let cd2 = p.conflict_distance_m * p.conflict_distance_m;
    let mut ref_conflicts = Vec::with_capacity(n.conflicts.len());
    let mut ref_conflict_at = Vec::with_capacity(n.conflict_at.len());
    for j in &n.junctions {
        for a in j.mov_off..j.mov_off + j.mov_len {
            let conf_off = ref_conflicts.len() as u32;
            for b in j.mov_off..j.mov_off + j.mov_len {
                if a == b {
                    continue;
                }
                let (ma, mb) = (n.movements[a as usize], n.movements[b as usize]);
                if ma.from_lane == mb.from_lane {
                    continue;
                }
                let (pa, _) = n.lane_pts(ma.lane);
                let (pb, pbs) = n.lane_pts(mb.lane);
                let mut at = None;
                'outer: for (i, y) in pb.windows(2).enumerate() {
                    for x in pa.windows(2) {
                        if naive_seg_dist2(x[0], x[1], y[0], y[1]) < cd2 {
                            at = Some(pbs[i]);
                            break 'outer;
                        }
                    }
                }
                if at.is_none() && ma.to_lane == mb.to_lane {
                    at = Some(n.lanes[mb.lane as usize].length);
                }
                if let Some(at) = at {
                    ref_conflicts.push(b);
                    ref_conflict_at.push(at);
                }
            }
            assert_eq!(
                n.movements[a as usize].conf_off, conf_off,
                "mov {a} conf_off"
            );
            assert_eq!(
                n.movements[a as usize].conf_len,
                ref_conflicts.len() as u32 - conf_off,
                "mov {a} conf_len"
            );
        }
    }
    assert_eq!(
        n.conflicts, ref_conflicts,
        "conflicts IDs differ from naive"
    );
    assert_eq!(n.conflict_at.len(), ref_conflict_at.len());
    for (i, (&got, &want)) in n.conflict_at.iter().zip(ref_conflict_at.iter()).enumerate() {
        assert_eq!(
            got.to_bits(),
            want.to_bits(),
            "conflict_at[{i}] bit mismatch ({got} vs {want})"
        );
    }

    // 2) Naive mov_split across all road lanes.
    let naive_split_along = |a: u32, b: u32, width: f32| -> f32 {
        let la = n.movements[a as usize].lane;
        let (pb, _) = n.lane_pts(n.movements[b as usize].lane);
        let dist = |s: f32| {
            let (q, _) = n.point_at(la, s);
            pb.windows(2)
                .map(|w| naive_seg_dist2(q, q, w[0], w[1]))
                .fold(f32::INFINITY, f32::min)
                .sqrt()
        };
        let len = n.lanes[la as usize].length;
        let step = 0.25;
        let steps = (len / step).ceil().max(1.0) as usize;
        let mut lo = 0.0;
        for k in 1..=steps {
            let s = (k as f32 * step).min(len);
            if dist(s) >= width {
                let mut hi = s;
                for _ in 0..8 {
                    let mid = 0.5 * (lo + hi);
                    if dist(mid) >= width {
                        hi = mid;
                    } else {
                        lo = mid;
                    }
                }
                return hi;
            }
            lo = s;
        }
        len
    };
    let mut ref_split = Vec::with_capacity(n.mov_split.len());
    let mut ref_split_off = vec![0u32; n.movements.len()];
    for l in 0..n.lanes.len() as u32 {
        let movs = n.movements_of_lane(l);
        for &a in movs {
            ref_split_off[a as usize] = ref_split.len() as u32;
            for &b in movs {
                let s = if a == b {
                    0.0
                } else {
                    naive_split_along(a, b, p.split_width_m)
                };
                ref_split.push(s);
            }
        }
    }
    assert_eq!(
        n.mov_split_off, ref_split_off,
        "mov_split_off differs from naive"
    );
    assert_eq!(n.mov_split.len(), ref_split.len());
    for (i, (&got, &want)) in n.mov_split.iter().zip(ref_split.iter()).enumerate() {
        assert_eq!(
            got.to_bits(),
            want.to_bits(),
            "mov_split[{i}] bit mismatch ({got} vs {want})"
        );
    }
}

/// E17: verifies `begin_frame` sorted-cursor lookup, `SavedRoute` comparison, and
/// `RouteMemo::stop_thresh` fast path agree bit-for-bit across reversed/out-of-order/unknown
/// `RouteUpdate` streams and stop-offset edits.
#[test]
fn begin_frame_route_memo_and_cursor_match_uncached() {
    let (net, day) = city();
    let mut host = EmbHost::new(&net, day);
    let mut core_a = core(&net, &host, 1, true);
    let mut core_b = core(&net, &host, 1, true);
    let mut inp_a = FrameIn::default();
    let mut inp_b = FrameIn::default();
    let mut out_a = FrameOut::default();
    let mut out_b = FrameOut::default();
    let mut hb_prev: Vec<Handback> = Vec::new();

    // Run 40 frames: core_a gets normal ascending routes, core_b gets reversed routes with
    // unknown TripIds interleaved every 5th frame (exercising cursor fallback + binary search
    // + RouteMemo / SavedRoute hits & misses).
    for f in 0..40usize {
        let t = f as f64 * FRAME_S;
        host.frame_input(t, FRAME_S, &hb_prev, &mut inp_a);
        inp_b.t = inp_a.t;
        inp_b.dt = inp_a.dt;
        inp_b.lights = inp_a.lights.clone();
        inp_b.routes = inp_a.routes.clone();
        inp_b.taken = inp_a.taken.clone();
        if f % 2 == 1 {
            inp_b.routes.reverse();
        }
        if f % 5 == 0 {
            inp_b.routes.insert(
                0,
                embedded::RouteUpdate {
                    trip: TripId(u32::MAX - 1),
                    route: embedded::Route::default(),
                },
            );
            inp_b.routes.push(embedded::RouteUpdate {
                trip: TripId(u32::MAX - 2),
                route: embedded::Route::default(),
            });
        }
        run_frame(
            &mut core_a,
            &inp_a,
            Drive::Ticks,
            TICK_US,
            &mut host,
            &mut out_a,
            &mut |_| {},
        );
        run_frame(
            &mut core_b,
            &inp_b,
            Drive::Ticks,
            TICK_US,
            &mut Replay(&out_a.put_log),
            &mut out_b,
            &mut |_| {},
        );
        host.on_reports(&out_a.reports);
        assert_eq!(
            out_a.hb, out_b.hb,
            "frame {f}: reversed/unknown RouteUpdates must match ascending bit-for-bit"
        );
        assert_eq!(out_a.reports, out_b.reports, "frame {f}: reports mismatch");
        std::mem::swap(&mut hb_prev, &mut out_a.hb);
    }

    // Mutate only `stop.offset_m` on vehicles that have a stop, and verify both cores
    // invalidate `RouteMemo` and produce identical handback on the next frame.
    let t = 40.0 * FRAME_S;
    host.frame_input(t, FRAME_S, &hb_prev, &mut inp_a);
    let mut edited = 0usize;
    for u in &mut inp_a.routes {
        if let Some(st) = &mut u.route.stop {
            st.offset_m = (st.offset_m - 1.5).max(1.0);
            edited += 1;
            if edited >= 10 {
                break;
            }
        }
    }
    assert!(edited > 0, "expected vehicles with stops");
    inp_b.t = inp_a.t;
    inp_b.dt = inp_a.dt;
    inp_b.lights = inp_a.lights.clone();
    inp_b.routes = inp_a.routes.clone();
    inp_b.routes.reverse();
    run_frame(
        &mut core_a,
        &inp_a,
        Drive::Ticks,
        TICK_US,
        &mut host,
        &mut out_a,
        &mut |_| {},
    );
    run_frame(
        &mut core_b,
        &inp_b,
        Drive::Ticks,
        TICK_US,
        &mut Replay(&out_a.put_log),
        &mut out_b,
        &mut |_| {},
    );
    assert_eq!(
        out_a.hb, out_b.hb,
        "stop-offset edit must match bit-for-bit"
    );
}

/// E16 Mechanism A (Option A1): a standing `EMB_OVER_LINE` vehicle on a road lane must not
/// teleport into its granted box onto or ahead of a vehicle already inside the box; it defers
/// entry while keeping its grant (`released == true`) and enters cleanly once the box clears.
#[test]
fn over_line_vehicle_waits_for_box_leader_without_teleport_overlap() {
    use traffic_core::state::{flag, Phase};
    let (net, day) = city();
    let host = EmbHost::new(&net, day);
    let mut a = core(&net, &host, 1, true);
    let (ma, _mb) = conflicting_movements(&a.net);
    let mva = a.net.movements[ma as usize];
    let flen = a.net.lanes[mva.from_lane as usize].length;
    let (fseg, fdir, fno) = lane_coords(&a.net, mva.from_lane);
    let to_seg = a.net.node_segment[a.net.lanes[mva.to_lane as usize].node as usize];

    // Motorcycle L already inside box `ma` (front at ~2.2 m, rear clear of `from_lane`).
    let mut moto = host.trips()[0].vehicle;
    moto.length_m = 2.24;
    moto.front_m = 1.93;
    let mut rec_l = make_import(
        &host,
        9301,
        Place::Box {
            junction: mva.junction,
            turn: mva.turn,
            offset_m: 0.35,
        },
        0.2,
        &[],
    );
    rec_l.vehicle = moto;

    // Car F spawned at the literal end of `from_lane` (like `EmbHost`'s lot connector on lane
    // 1039 in frame 2798): `EMB_OVER_LINE` with excess `front_m = 4.14 m > L.s = 2.28 m`.
    let mut car_ty = host.trips()[0].vehicle;
    car_ty.length_m = 5.91;
    car_ty.front_m = 4.14;
    let mut rec_f = make_import(
        &host,
        9302,
        Place::Road {
            segment: fseg,
            direction: fdir,
            lane: fno,
            offset_m: flen,
        },
        0.0,
        &[to_seg],
    );
    rec_f.vehicle = car_ty;
    rec_f.entering = true;

    let c0 = a.clock();
    a.take_over(c0, &[rec_l]);
    a.begin_frame(&[], &[]);
    a.put(&rec_f).expect("put over-line car F");

    let mut deferred_while_released = false;
    let mut entered_cleanly = false;
    let mut hb = Vec::new();
    for tick in 0..25 {
        if tick > 0 {
            a.begin_frame(&[], &[]);
        }
        a.advance(SimDuration(2_000_000));
        a.check_invariants()
            .unwrap_or_else(|e| panic!("tick {tick}: invariant failed: {e}"));
        let il = (0..a.veh.len())
            .find(|&i| a.veh[i].phase == Phase::Driving && a.veh[i].trip.trip == TripId(9301));
        let if_ = (0..a.veh.len())
            .find(|&i| a.veh[i].phase == Phase::Driving && a.veh[i].trip.trip == TripId(9302))
            .expect("F driving");
        let vf = a.veh[if_];
        hb.clear();
        a.handback(&mut hb);
        let hf = hb.iter().find(|h| h.trip == TripId(9302)).expect("F in hb");
        if vf.lane == mva.from_lane && vf.ncommit > 0 {
            assert!(
                hf.released,
                "deferred over-line car must keep released=true"
            );
            deferred_while_released = true;
        }
        if vf.lane == mva.lane {
            assert_eq!(
                vf.flags & flag::EMB_OVER_LINE,
                0,
                "EMB_OVER_LINE clears upon box entry"
            );
            if let Some(il) = il {
                let vl = a.veh[il];
                if vl.lane == mva.lane {
                    assert!(
                        vl.s - vl.trip.vehicle.length_m >= vf.s - 1e-3,
                        "F must never jump ahead of or overlap L: L={} F={}",
                        vl.s,
                        vf.s
                    );
                }
            }
            entered_cleanly = true;
            break;
        }
    }
    assert!(
        deferred_while_released,
        "F should defer crossing while L occupies the box entrance"
    );
    assert!(
        entered_cleanly,
        "F should enter box ma cleanly once L clears the excess distance"
    );
}

/// E16 Mechanism A (short `0.50 m` box): when an `EMB_OVER_LINE` vehicle's excess exceeds a
/// short box's length (`excess > 0.50 m`) and the leader has already exited the box onto
/// `to_lane`, it defers without teleport-overlapping onto `to_lane` and enters once clear.
#[test]
fn over_line_vehicle_waits_across_short_box_and_enters_cleanly() {
    use traffic_core::state::Phase;
    let g = grid(3, 1, 100.0, 1, &[], false);
    let mut lengths = embedded::LaneLengths::default();
    let j1 = &g.net.junctions[1];
    let turn = j1
        .turns
        .iter()
        .position(|t| {
            t.from_segment == SegmentId(0) && t.to_segment == SegmentId(1) && t.from_lane == 0
        })
        .expect("through turn at j1");
    lengths.turns.push(embedded::TurnLength {
        junction: j1.id.0,
        turn: turn as u32,
        length_m: 0.5,
    });
    let mut c = Core::new(
        Config {
            tick_s: 1.0,
            max_vehicles: 8,
            ..Config::default()
        },
        Rules::lane3(SignalKind::Pressure),
    );
    c.build_embedded(&g.net, &lengths);
    let from_lane = c.net.lane_of(0, 0);
    let to_lane = c.net.lane_of(2, 0);
    let flen = c.net.lanes[from_lane as usize].length;
    let mut vtype = trip(0, 0, &[0], 5.78).vehicle;
    vtype.front_m = 3.96;

    // Leader L starts on `to_lane` with front at `s = 1.0 + 3.96 = 4.96 m` (rear at `-0.82 m`
    // in the `0.50 m` box, which is empty once L is on `to_lane`!).
    let r_empty = embedded::Route::default();
    let rec_l = embedded::VehicleImport {
        key: embedded::VehicleKey { slot: 1, stamp: 1 },
        trip: TripId(1),
        vehicle: vtype,
        place: Place::Road {
            segment: 1,
            direction: Direction::AToB,
            lane: 0,
            offset_m: 1.0,
        },
        speed_m_s: 1.5,
        route: r_empty,
        entering: false,
    };
    let mut r_f = embedded::Route::default();
    r_f.next[0] = 1;
    r_f.len = 1;
    // Standing `EMB_OVER_LINE` follower F at `offset_m = flen` (`excess = 3.96 > 0.50`, would
    // immediately spill onto `to_lane` at `s = 3.46 m`, overlapping L's rear!).
    let rec_f = embedded::VehicleImport {
        key: embedded::VehicleKey { slot: 2, stamp: 1 },
        trip: TripId(2),
        vehicle: vtype,
        place: Place::Road {
            segment: 0,
            direction: Direction::AToB,
            lane: 0,
            offset_m: flen,
        },
        speed_m_s: 0.0,
        route: r_f,
        entering: true,
    };

    let clk = c.clock();
    c.take_over(clk, &[rec_l]);
    c.begin_frame(&[], &[]);
    c.put(&rec_f).expect("put over-line F");

    let mut deferred = false;
    let mut reached_exit = false;
    for tick in 0..20 {
        if tick > 0 {
            c.begin_frame(&[], &[]);
        }
        c.advance(SimDuration(1_000_000));
        c.check_invariants()
            .unwrap_or_else(|e| panic!("tick {tick}: invariant failed: {e}"));
        let vf = c
            .veh
            .iter()
            .find(|v| v.phase == Phase::Driving && v.trip.trip == TripId(2))
            .expect("F driving");
        if vf.lane == from_lane && vf.ncommit > 0 {
            deferred = true;
        }
        if vf.lane == to_lane {
            reached_exit = true;
            break;
        }
    }
    assert!(
        deferred,
        "F should defer crossing short box while L occupies to_lane entrance"
    );
    assert!(
        reached_exit,
        "F must not stall: it should cross short box onto to_lane once L clears"
    );
}

/// E16 Mechanism B: across a `0.50 m` short box (`from_lane -> 0.50 m box -> to_lane`),
/// `emb_tail_overlaps` and `emb_exempt_partners` must also check `r.from_lane` so host-induced
/// tail overlaps stay exempt both when `relocate -> Kept` pulls a leader back onto `to_lane`
/// and when an exempt leader exits the short box onto `to_lane` while its tail still overhangs
/// `from_lane`.
#[test]
fn short_box_tail_overlap_exemption_spans_entry_lane() {
    use traffic_core::state::Phase;
    let g = grid(3, 1, 100.0, 1, &[], false);
    let mut lengths = embedded::LaneLengths::default();
    let j1 = &g.net.junctions[1];
    let turn = j1
        .turns
        .iter()
        .position(|t| {
            t.from_segment == SegmentId(0) && t.to_segment == SegmentId(1) && t.from_lane == 0
        })
        .expect("through turn at j1");
    lengths.turns.push(embedded::TurnLength {
        junction: j1.id.0,
        turn: turn as u32,
        length_m: 0.5,
    });
    let mut vtype = trip(0, 0, &[0], 8.0).vehicle;
    vtype.front_m = 5.0;
    let mut r_go = embedded::Route::default();
    r_go.next[0] = 1;
    r_go.len = 1;

    // Case 1 (`#10` f3616): `relocate -> Kept` pulls leader L back onto `to_lane` with
    // `driven = 0.5 + s < len` while follower F is near the end of `from_lane`.
    {
        let mut c = Core::new(
            Config {
                tick_s: 1.0,
                max_vehicles: 8,
                ..Config::default()
            },
            Rules::lane3(SignalKind::Pressure),
        );
        c.build_embedded(&g.net, &lengths);
        let from_lane = c.net.lane_of(0, 0);
        let to_lane = c.net.lane_of(2, 0);
        let flen = c.net.lanes[from_lane as usize].length;

        // L starts at `flen - 3.5` (`front = flen + 1.5`, carried through the `0.50 m` box onto
        // `to_lane` at `s = 1.0 m`); F starts at `flen - 14.5` (`front = flen - 9.5`), so after
        // one 4 s frame L is well onto `to_lane` (`s ~ 9 m`) and F is ~1 m from `from_lane`'s end.
        let rec_l = embedded::VehicleImport {
            key: embedded::VehicleKey { slot: 1, stamp: 1 },
            trip: TripId(1),
            vehicle: vtype,
            place: Place::Road {
                segment: 0,
                direction: Direction::AToB,
                lane: 0,
                offset_m: flen - 3.5,
            },
            speed_m_s: 2.0,
            route: r_go,
            entering: false,
        };
        let rec_f = embedded::VehicleImport {
            key: embedded::VehicleKey { slot: 2, stamp: 1 },
            trip: TripId(2),
            vehicle: vtype,
            place: Place::Road {
                segment: 0,
                direction: Direction::AToB,
                lane: 0,
                offset_m: flen - 14.5,
            },
            speed_m_s: 2.0,
            route: r_go,
            entering: false,
        };
        let clk = c.clock();
        c.take_over(clk, &[rec_l, rec_f]);
        let mut hb = Vec::new();
        c.handback(&mut hb);
        let start_l = hb
            .iter()
            .find(|h| h.trip == TripId(1))
            .expect("L in hb")
            .place;
        c.begin_frame(&[], &[]);
        c.advance(SimDuration(4_000_000));
        c.check_invariants().expect("before relocate");
        let vl = c
            .veh
            .iter()
            .find(|v| v.phase == Phase::Driving && v.trip.trip == TripId(1))
            .expect("L driving");
        let vf = c
            .veh
            .iter()
            .find(|v| v.phase == Phase::Driving && v.trip.trip == TripId(2))
            .expect("F driving");
        assert_eq!(vl.lane, to_lane, "L on to_lane before relocate");
        assert_eq!(vf.lane, from_lane, "F still on from_lane before relocate");
        assert!(
            flen - vf.s < 4.0,
            "F should be near from_lane end: dist={}",
            flen - vf.s
        );
        // Pull L back to `start_l` (`Relocated::Kept` on `to_lane`, tail overhanging `from_lane`
        // across the `0.50 m` box onto F).
        let mut rel = rec_l;
        rel.place = start_l;
        rel.speed_m_s = 1.0;
        let res = c.relocate(&rel);
        assert_eq!(res, Ok(embedded::Relocated::Kept));
        c.begin_frame(&[], &[]);
        c.advance(SimDuration(1_000_000));
        c.check_invariants()
            .expect("relocate-kept tail overlap across 0.50 m box must be exempt");
        assert!(
            c.emb_overlap_exempt(TripId(1)) && c.emb_overlap_exempt(TripId(2)),
            "both overlapping partners across 0.50 m box must be exempt"
        );
    }

    // Case 2 (`#3` f3086 / `#9` f3574): leader L placed overlapping F near the end of
    // `from_lane`, then drives through the `0.50 m` box onto `to_lane`; exemption must stay
    // active on `to_lane` until L's tail clears F on `from_lane`, then clear cleanly.
    {
        let mut c = Core::new(
            Config {
                tick_s: 1.0,
                max_vehicles: 8,
                ..Config::default()
            },
            Rules::lane3(SignalKind::Pressure),
        );
        c.build_embedded(&g.net, &lengths);
        let from_lane = c.net.lane_of(0, 0);
        let to_lane = c.net.lane_of(2, 0);
        let flen = c.net.lanes[from_lane as usize].length;

        let rec_f = embedded::VehicleImport {
            key: embedded::VehicleKey { slot: 2, stamp: 1 },
            trip: TripId(2),
            vehicle: vtype,
            place: Place::Road {
                segment: 0,
                direction: Direction::AToB,
                lane: 0,
                offset_m: flen - 8.5,
            },
            speed_m_s: 0.0,
            route: r_go,
            entering: false,
        };
        let rec_l = embedded::VehicleImport {
            key: embedded::VehicleKey { slot: 1, stamp: 1 },
            trip: TripId(1),
            vehicle: vtype,
            place: Place::Road {
                segment: 0,
                direction: Direction::AToB,
                lane: 0,
                offset_m: flen - 5.2,
            },
            speed_m_s: 0.0,
            route: r_go,
            entering: false,
        };
        let clk = c.clock();
        c.take_over(clk, &[rec_f]);
        c.begin_frame(&[], &[]);
        c.put(&rec_l).expect("put overlapping L near lane end");

        let mut saw_to_lane_exempt = false;
        let mut saw_cleared = false;
        for tick in 0..25 {
            if tick > 0 {
                c.begin_frame(&[], &[]);
            }
            c.advance(SimDuration(1_000_000));
            c.check_invariants()
                .unwrap_or_else(|e| panic!("tick {tick}: invariant failed: {e}"));
            let vl = c
                .veh
                .iter()
                .find(|v| v.phase == Phase::Driving && v.trip.trip == TripId(1))
                .expect("L driving");
            let vf = c
                .veh
                .iter()
                .find(|v| v.phase == Phase::Driving && v.trip.trip == TripId(2))
                .expect("F driving");
            if vl.lane == to_lane && vf.lane == from_lane {
                let gap = flen - vf.s + (0.5 + vl.s) - vtype.length_m;
                if gap < -1e-3 {
                    assert!(
                        c.emb_overlap_exempt(TripId(1)),
                        "L must stay exempt on to_lane while tail still overlaps F on from_lane (gap={gap})"
                    );
                    saw_to_lane_exempt = true;
                } else if !c.emb_overlap_exempt(TripId(1)) {
                    saw_cleared = true;
                    break;
                }
            }
        }
        assert!(
            saw_to_lane_exempt,
            "test must cover L on to_lane with tail still overlapping F across 0.50 m box"
        );
        assert!(
            saw_cleared,
            "exemption must clear once L's tail clears F on from_lane"
        );
    }
}

/// A vehicle driving naturally across a zero-length (`no_length`) bend/plain
/// join must never jump backward on `from_lane` or teleport from `Road(to_lane, 0.0)` back onto
/// `from_lane` when its front leaves the box onto `to_lane`. Until 23.44 the box kept its curve
/// (here 1 m and 5 m); since 23.44 a host's 0 makes it 1 mm whatever was given before it, so the
/// phase that broke (the position inside a long box, handed back at `to_lane` 0) cannot arise, and
/// what is guarded is the crossing itself: the position on `from_lane` while the front is already
/// past the join, then `to_lane`, never backward.
#[test]
fn no_length_bend_driven_handback_never_goes_backward() {
    use traffic_core::state::Phase;
    // A positive length given before the 0: 1.0 m (< front_m 3.0 m) and 5.0 m (> front_m).
    for box_geom_m in [1.0f32, 5.0f32] {
        let g = grid(3, 1, 100.0, 1, &[], false);
        let j1 = &g.net.junctions[1];
        let turn = j1
            .turns
            .iter()
            .position(|t| {
                t.from_segment == SegmentId(0) && t.to_segment == SegmentId(1) && t.from_lane == 0
            })
            .expect("through turn at j1");
        let mut lengths = embedded::LaneLengths::default();
        // Set positive length first, then mark zero-length (`TurnLength { length_m: 0.0 }`):
        // mirrors a host bend whose polyline has non-zero geometric length `box_geom_m`.
        lengths.turns.push(embedded::TurnLength {
            junction: j1.id.0,
            turn: turn as u32,
            length_m: box_geom_m,
        });
        lengths.turns.push(embedded::TurnLength {
            junction: j1.id.0,
            turn: turn as u32,
            length_m: 0.0,
        });
        let mut core = Core::new(
            Config {
                tick_s: 0.2,
                max_vehicles: 4,
                ..Config::default()
            },
            Rules::lane3(SignalKind::Pressure),
        );
        core.build_embedded(&g.net, &lengths);
        // 23.44: the host's 0, given last, makes the box a turn in place (1 mm).
        let exit = core.net.lane_of(2, 0);
        let bend = core
            .net
            .movements_of_lane(core.net.lane_of(0, 0))
            .iter()
            .map(|&m| &core.net.movements[m as usize])
            .find(|m| m.to_lane == exit)
            .expect("the bend's box")
            .lane;
        assert_eq!(
            core.net.lanes[bend as usize].length, 0.001,
            "box_geom={box_geom_m}"
        );
        let up_lane = core.net.lane_of(0, 0);
        let up_len = core.net.lanes[up_lane as usize].length;
        let mut route = embedded::Route::default();
        route.next[0] = 1;
        route.len = 1;
        let mut vtype = trip(0, 0, &[0], 6.0).vehicle;
        vtype.front_m = 3.0;
        let car = embedded::VehicleImport {
            key: embedded::VehicleKey { slot: 0, stamp: 1 },
            trip: TripId(7),
            vehicle: vtype,
            place: Place::Road {
                segment: 0,
                direction: Direction::AToB,
                lane: 0,
                offset_m: up_len - 4.0,
            },
            speed_m_s: 1.5,
            route,
            entering: false,
        };
        core.take_over(core.clock(), &[car]);
        assert!(core.reports().is_empty(), "{:?}", core.reports());

        let mut prev_seg = 0u32;
        let mut prev_off = up_len - 4.0;
        let mut saw_exit_under_back = false;
        let mut out = Vec::new();
        for f in 0..80 {
            core.begin_frame(&[], &[]);
            core.advance(SimDuration(200_000));
            out.clear();
            core.handback(&mut out);
            assert_eq!(out.len(), 1);
            let Place::Road {
                segment, offset_m, ..
            } = out[0].place
            else {
                panic!(
                    "box_geom={box_geom_m} f={f}: unexpected non-road place {:?}",
                    out[0].place
                );
            };
            let v = core.veh.iter().find(|v| v.phase == Phase::Driving).unwrap();
            let l = &core.net.lanes[v.lane as usize];
            if !l.is_box() && l.node == 2 && v.s < vtype.front_m {
                saw_exit_under_back = true;
            }
            // Monotonic across segment and offset: never teleport seg 1 -> seg 0, never decrease
            // offset on the same segment.
            assert!(
                segment >= prev_seg,
                "box_geom={box_geom_m} f={f}: teleported back from seg {prev_seg} ({prev_off}) to seg {segment} ({offset_m})"
            );
            if segment == prev_seg {
                assert!(
                    offset_m >= prev_off - 1e-5,
                    "box_geom={box_geom_m} f={f}: backward handback on seg {segment}: {prev_off} -> {offset_m}"
                );
            }
            prev_seg = segment;
            prev_off = offset_m;
            if segment == 1 && offset_m > 2.0 {
                break;
            }
        }
        assert!(
            saw_exit_under_back,
            "box_geom={box_geom_m}: never observed exit lane with v.s < front_m"
        );
        assert_eq!(
            prev_seg, 1,
            "box_geom={box_geom_m}: never reached exit segment"
        );
    }
}

/// A standing vehicle imported without a grant at exact `v.s == lane.length`
/// (`offset_m = lane_len - front_m`) must not be clamped backward by 0.01 m on the next tick.
#[test]
fn line_clamp_at_exact_lane_length_does_not_move_backward() {
    let g = grid(2, 2, 100.0, 1, &[(1, 0)], false);
    let mut core = Core::new(
        Config {
            tick_s: 2.0,
            max_vehicles: 4,
            ..Config::default()
        },
        Rules::lane3(SignalKind::Pressure),
    );
    core.build_embedded(&g.net, &embedded::LaneLengths::default());
    // Find a signalled junction and a road lane approaching it.
    let sig_j = core
        .net
        .junctions
        .iter()
        .position(|j| j.signal != traffic_core::rules::NONE)
        .expect("a signalled junction") as u32;
    let (seg, dir, lane_ix) = (0..g.net.segments.len())
        .find_map(|si| {
            for dir in [Direction::AToB, Direction::BToA] {
                let node = traffic_core::net::Net::node_of(si, dir);
                let l = core.net.lane_of(node, 0);
                if l != traffic_core::rules::NONE && core.net.lanes[l as usize].junction == sig_j {
                    return Some((si as u32, dir, l));
                }
            }
            None
        })
        .expect("lane approaching signalled junction");
    let lane_len = core.net.lanes[lane_ix as usize].length;
    let next_seg = core
        .net
        .movements_of_lane(lane_ix)
        .iter()
        .map(|&m| {
            core.net.node_segment
                [core.net.lanes[core.net.movements[m as usize].to_lane as usize].node as usize]
        })
        .next()
        .unwrap();
    let mut route = embedded::Route::default();
    route.next[0] = next_seg;
    route.len = 1;
    let mut vtype = trip(0, 0, &[0], 5.0).vehicle;
    vtype.front_m = 2.5;
    let start_off = lane_len - vtype.front_m;
    let car = embedded::VehicleImport {
        key: embedded::VehicleKey { slot: 0, stamp: 1 },
        trip: TripId(11),
        vehicle: vtype,
        place: Place::Road {
            segment: seg,
            direction: dir,
            lane: 0,
            offset_m: start_off,
        },
        speed_m_s: 0.0,
        route,
        entering: false,
    };
    core.take_over(core.clock(), &[car]);
    // Hold the signalled junction all-red so the vehicle holds no grant.
    let lights: Vec<_> = (0..g.net.junctions[sig_j as usize].approaches.len() as u32)
        .map(|approach| embedded::ApproachLight {
            junction: sig_j,
            approach,
            light: Light::Red,
            timer_s: 30.0,
        })
        .collect();
    core.begin_frame(&lights, &[]);
    core.advance(SimDuration(2_000_000));
    let mut out = Vec::new();
    core.handback(&mut out);
    assert_eq!(out.len(), 1);
    let Place::Road { offset_m, .. } = out[0].place else {
        panic!("expected road place, got {:?}", out[0].place);
    };
    assert!(
        offset_m >= start_off - 1e-6,
        "standing vehicle at exact lane.length moved backward: {start_off} -> {offset_m}"
    );
    assert_eq!(core.output().stats.line_clamps, 0);
}

/// E16 audit (Bugs 3A & 3B): across two 1 mm plain joins separated by a short road
/// (`seg 0 -> 1mm -> seg 1 (1.0 m) -> 1mm -> seg 2`), with the vehicle front on road `seg 2`
/// (`!is_box()`), `emb_back_along` must reach `seg 0` (never stop inside the first 1 mm box with a
/// negative offset) and `set_route` must skip both covered legs without `RouteNotFromSegment`.
#[test]
fn set_route_and_handback_two_short_plain_joins_on_road_front() {
    use traffic_core::state::Phase;
    let g = grid(5, 1, 100.0, 1, &[], false);
    let mut lengths = embedded::LaneLengths::default();
    lengths.roads.push(embedded::RoadLaneLength {
        segment: 1,
        direction: Direction::AToB,
        lane: 0,
        length_m: 1.0,
    });
    for (j_ix, from_s, to_s) in [(1usize, 0u32, 1u32), (2usize, 1u32, 2u32)] {
        let j = &g.net.junctions[j_ix];
        let turn = j
            .turns
            .iter()
            .position(|t| t.from_segment.0 == from_s && t.to_segment.0 == to_s && t.from_lane == 0)
            .expect("through turn");
        lengths.turns.push(embedded::TurnLength {
            junction: j.id.0,
            turn: turn as u32,
            length_m: 0.001,
        });
    }
    let mut core = Core::new(
        Config {
            tick_s: 0.1,
            max_vehicles: 4,
            ..Config::default()
        },
        Rules::lane3(SignalKind::Pressure),
    );
    core.build_embedded(&g.net, &lengths);
    let up_len = core.net.lanes[core.net.lane_of(0, 0) as usize].length;
    let mut route = embedded::Route::default();
    route.next[..3].copy_from_slice(&[1, 2, 3]);
    route.len = 3;
    let mut vtype = trip(0, 0, &[0], 6.0).vehicle;
    vtype.front_m = 3.0;
    let car = embedded::VehicleImport {
        key: embedded::VehicleKey { slot: 0, stamp: 1 },
        trip: TripId(19),
        vehicle: vtype,
        place: Place::Road {
            segment: 0,
            direction: Direction::AToB,
            lane: 0,
            offset_m: up_len - 1.5,
        },
        speed_m_s: 2.0,
        route,
        entering: false,
    };
    core.take_over(core.clock(), &[car]);
    assert!(
        core.reports().is_empty(),
        "take_over reports: {:?}",
        core.reports()
    );
    // Confirm front was carried onto road segment 2 (not a box), with v.s < front_m - 1.0.
    let v = core.veh.iter().find(|v| v.phase == Phase::Driving).unwrap();
    let cur = &core.net.lanes[v.lane as usize];
    assert!(
        !cur.is_box(),
        "front must be on road seg 2, got box {:?}",
        cur
    );
    assert_eq!(core.net.node_segment[cur.node as usize], 2);

    // Advance one tick so `given_at` no longer short-circuits `emb_back_along`.
    core.begin_frame(&[], &[]);
    core.advance(SimDuration(100_000));
    let mut out = Vec::new();
    core.handback(&mut out);
    assert_eq!(out.len(), 1);
    match out[0].place {
        Place::Road {
            segment, offset_m, ..
        } => {
            assert_eq!(
                segment, 0,
                "expected upstream road seg 0, got {:?}",
                out[0].place
            );
            assert!(
                offset_m > up_len - 1.5 && offset_m < up_len,
                "offset {offset_m} must advance smoothly on seg 0 (up_len={up_len})"
            );
        }
        p => panic!("expected Place::Road on seg 0, got {p:?} (negative box offset regression!)"),
    }
    assert!(
        core.set_route(car.trip, &route),
        "set_route on road seg 2 with host on seg 0 must skip [1, 2]"
    );
    assert_eq!(core.emb_stats().not_from_segment, 0);
    assert_eq!(core.emb_stats().not_from_box_exit, 0);
}

/// Importing a moving vehicle across a multi-inlet zero-length plain join and
/// a short road directly into the next box in a single `emb_front_of` call must preserve the
/// plain-join `rear_mov` so `take_over`, `handback`, and `set_route` do not fail with
/// `RouteNotFromSegment`.
#[test]
fn import_across_multi_inlet_plain_join_into_next_box_preserves_route_and_handback() {
    use traffic_core::state::Phase;
    let g = grid(4, 2, 100.0, 1, &[], false);
    let seg_between = |a_j: u32, b_j: u32| -> (u32, Direction) {
        for s in &g.net.segments {
            if s.junction_a.0 == a_j && s.junction_b.0 == b_j {
                return (s.id.0, Direction::AToB);
            }
            if s.junction_a.0 == b_j && s.junction_b.0 == a_j {
                return (s.id.0, Direction::BToA);
            }
        }
        panic!("no segment between {a_j} and {b_j}");
    };
    let (s0, d0) = seg_between(0, 1);
    let (s1, d1) = seg_between(1, 2);
    let (s2, _d2) = seg_between(2, 3);
    let mut lengths = embedded::LaneLengths::default();
    lengths.roads.push(embedded::RoadLaneLength {
        segment: s1,
        direction: d1,
        lane: 0,
        length_m: 1.0,
    });
    let j1_spec = g.net.junctions.iter().find(|j| j.id.0 == 1).unwrap();
    let join_turn = j1_spec
        .turns
        .iter()
        .position(|t| t.from_segment.0 == s0 && t.to_segment.0 == s1 && t.from_lane == 0)
        .expect("through turn at j1");
    lengths.turns.push(embedded::TurnLength {
        junction: 1,
        turn: join_turn as u32,
        length_m: 0.0,
    });
    let mut core = Core::new(
        Config {
            tick_s: 0.1,
            max_vehicles: 4,
            ..Config::default()
        },
        Rules::lane3(SignalKind::Pressure),
    );
    core.build_embedded(&g.net, &lengths);
    let up_len = core.net.lanes[core
        .net
        .lane_of(traffic_core::net::Net::node_of(s0 as usize, d0), 0)
        as usize]
        .length;
    let mut route = embedded::Route::default();
    route.next[..2].copy_from_slice(&[s1, s2]);
    route.len = 2;
    let mut vtype = trip(0, 0, &[0], 6.0).vehicle;
    vtype.front_m = 3.0;
    // Offset `up_len - 1.5` with `front_m = 3.0` carries 1.5 m past `s0`: across the zero-length
    // multi-inlet plain join at j1, across the 1.0 m road `s1`, and 0.5 m into the j2 box.
    let car = embedded::VehicleImport {
        key: embedded::VehicleKey { slot: 0, stamp: 1 },
        trip: TripId(23),
        vehicle: vtype,
        place: Place::Road {
            segment: s0,
            direction: d0,
            lane: 0,
            offset_m: up_len - 1.5,
        },
        speed_m_s: 2.0,
        route,
        entering: false,
    };
    core.take_over(core.clock(), &[car]);
    assert_eq!(
        core.emb_stats().not_from_segment,
        0,
        "take_over emitted RouteNotFromSegment: {:?}",
        core.reports()
    );
    let v = core.veh.iter().find(|v| v.phase == Phase::Driving).unwrap();
    assert!(
        core.net.lanes[v.lane as usize].is_box(),
        "front must be in j2 box"
    );
    assert_ne!(
        v.rear_mov,
        traffic_core::rules::NONE,
        "plain-join rear_mov must be preserved"
    );

    core.begin_frame(&[], &[]);
    core.advance(SimDuration(100_000));
    let mut out = Vec::new();
    core.handback(&mut out);
    match out[0].place {
        Place::Road {
            segment,
            direction,
            offset_m,
            ..
        } => {
            assert_eq!((segment, direction), (s0, d0));
            assert!(
                offset_m > up_len - 1.5,
                "expected forward progress, got {offset_m}"
            );
        }
        p => panic!("expected Road on s0, got {p:?}"),
    }
    assert!(core.set_route(car.trip, &route));
    assert_eq!(core.emb_stats().not_from_segment, 0);
    assert_eq!(core.emb_stats().not_from_box_exit, 0);
}

/// The host's live drives (23.26): `why(trip)` names, after a frame and without allocating,
/// what the step knows of a trip. Two vehicles on a long lane, H ahead of F. Would prove it
/// wrong: a held vehicle not held, handed back or equal to its hand-back; F's leader not H;
/// a host-moved H handed back, or its last hand-back not the frame boundary before it was
/// host-moved; a trip taken off or dropped without that event; an unknown trip answered.
#[test]
fn why_names_what_the_step_knows_of_a_trip() {
    use embedded::{TripEventKind, TripRequest};
    let (net, day) = city();
    let host = EmbHost::new(&net, day);
    let (seg, direction, len) = long_lane(&host);
    let mut a = core(&net, &host, 2, true);
    let h_at = len * 0.6;
    let h = road_import(&host, 7001, seg, direction, h_at, 0.0);
    let f = road_import(&host, 7002, seg, direction, (h_at - 60.0).max(1.0), 8.0);
    let c = a.clock();
    a.take_over(c, &[h, f]);
    let mut out = Vec::new();
    let frame = |a: &mut Core, out: &mut Vec<Handback>| {
        a.begin_frame(&[], &[]);
        a.advance(SimDuration((FRAME_S * 1e6) as u64));
        out.clear();
        a.handback(out);
    };
    for _ in 0..3 {
        frame(&mut a, &mut out);
    }
    assert!(a.why(TripId(9999)).is_none(), "an unknown trip");
    let wf = a.why(TripId(7002)).expect("F held");
    assert!(wf.held && wf.handed_back && wf.handback_equals_now && !wf.host_moved);
    assert_eq!(wf.last_handback_at, Some(a.clock().now));
    let hbf = out.iter().find(|x| x.trip.0 == 7002).unwrap();
    assert_eq!(wf.place, hbf.place);
    assert_eq!(wf.speed_m_s.to_bits(), hbf.speed_m_s.to_bits());
    let (lt, gap) = wf.leader.expect("F follows H");
    assert_eq!(lt, TripId(7001));
    assert!(gap > 0.0, "gap {gap}");
    println!("F: {wf:?}");
    // The host moves H itself from the next boundary on.
    let boundary = a.clock().now;
    let fr = *out.iter().find(|x| x.trip.0 == 7002).unwrap();
    let hr = *out.iter().find(|x| x.trip.0 == 7001).unwrap();
    let mut h2 = h;
    h2.place = hr.place;
    h2.speed_m_s = 1.5;
    let mut f2 = f;
    f2.place = fr.place;
    f2.speed_m_s = fr.speed_m_s;
    let c = a.clock();
    a.take_over(c, &[h2, f2]);
    assert!(a.set_host_moved(TripId(7001)));
    for _ in 0..2 {
        frame(&mut a, &mut out);
    }
    let wh = a.why(TripId(7001)).expect("H held");
    println!("H: {wh:?}");
    assert!(wh.held && wh.host_moved && !wh.handed_back);
    assert_eq!(wh.last_handback_at, Some(boundary), "its last hand-back");
    assert!(!wh.handback_equals_now, "given another speed since");
    assert_eq!(wh.speed_m_s, 1.5);
    assert!(matches!(
        a.why(TripId(7002)).unwrap().request,
        TripRequest::None(_) | TripRequest::Granted { .. } | TripRequest::Refused { .. }
    ));
    // Taken off: the event, nothing held.
    a.take_off(TripId(7001));
    let wh = a.why(TripId(7001)).expect("remembered");
    assert!(!wh.held);
    assert_eq!(wh.last_event.unwrap().kind, TripEventKind::TakenOff);
    // A take-over without F's record drops it.
    frame(&mut a, &mut out);
    let c = a.clock();
    a.take_over(c, &[]);
    let wf = a.why(TripId(7002)).expect("remembered");
    assert!(!wf.held);
    assert_eq!(wf.last_event.unwrap().kind, TripEventKind::Dropped);
}

/// E19 across a mid-session rebuild (the host's road edit, `docs/e16/live_network.md` 2.2):
/// with the step's own routes on and vehicles driving, `build_embedded` on a network where a
/// segment some routes name ahead is removed and one is added (the same road under a new id,
/// so every route through the old one is cut). No panic; the planner's tables are rebuilt on
/// the new network; every vehicle whose route was cut plans again by itself within the
/// tick's budget and is handed back as any change; within 20 frames every vehicle with a stop
/// has no plan pending and its last handed-back list is joined segment to segment in the new
/// network; the host's checks of 23.32 (h) stay 0; no allocation in the frames after.
#[test]
fn own_routes_across_a_mid_session_rebuild() {
    use std::collections::HashMap;
    use traffic_contract::embedded::RouteHandback;
    use traffic_core::state::{flag, Phase};

    let (net, day) = city();
    let mut host = EmbHost::new(&net, day);
    host.own_routes = true;
    let cfg = Config {
        tick_s: 1.0,
        threads: 1,
        max_vehicles: 4096,
        ..Config::default()
    };
    let mut c = Core::new(cfg, Rules::lane3(SignalKind::Pressure));
    c.set_own_routes(12);
    c.build_embedded(&net, &host.lane_lengths());
    let (mut fin, mut out) = (FrameIn::default(), FrameOut::default());
    let mut prev: Vec<Handback> = Vec::new();
    // The segments the route hand-backs name beyond the place's and the next.
    let mut named: HashMap<u32, u32> = HashMap::new();
    for f in 0..80u64 {
        host.frame_input(f as f64 * FRAME_S, FRAME_S, &prev, &mut fin);
        run_frame(
            &mut c,
            &fin,
            Drive::Ticks,
            TICK_US,
            &mut host,
            &mut out,
            &mut |_| {},
        );
        host.on_reports(&out.reports);
        host.own_frame_end(&out.hb, &out.route_hb);
        if f >= 60 {
            for r in &out.route_hb {
                for &sg in r.segments().iter().skip(2) {
                    *named.entry(sg).or_default() += 1;
                }
            }
        }
        std::mem::swap(&mut prev, &mut out.hb);
    }
    // The edit: the segment the route hand-backs named most ahead (the vehicles on it are
    // dropped by the rebuild, as the host drops them).
    let mut cand: Vec<(u32, u32)> = named.iter().map(|(&sg, &n)| (n, sg)).collect();
    cand.sort_unstable_by(|a, b| b.cmp(a));
    let &(times, gone) = cand.first().expect("a segment named ahead");
    assert!(times >= 5, "segment {gone} named {times} times");
    let old_id = net.segments[gone as usize].id;
    let new_id = SegmentId(net.segments.iter().map(|x| x.id.0).max().unwrap() + 1);
    let mut edited = net.clone();
    let mut copy = edited.segments.remove(gone as usize);
    copy.id = new_id;
    edited.segments.push(copy);
    for j in &mut edited.junctions {
        for l in &mut j.legs {
            if l.segment == old_id {
                l.segment = new_id;
            }
        }
        for a in &mut j.approaches {
            if a.segment == old_id {
                a.segment = new_id;
            }
        }
        for t in &mut j.turns {
            if t.from_segment == old_id {
                t.from_segment = new_id;
            }
            if t.to_segment == old_id {
                t.to_segment = new_id;
            }
        }
    }
    for l in &mut edited.lots {
        for k in &mut l.connectors {
            for r in [&mut k.entry_road, &mut k.exit_road] {
                if r.segment == old_id {
                    r.segment = new_id;
                }
            }
        }
    }
    for b in &mut edited.buildings {
        if let Some(cb) = b.curb.as_mut().filter(|cb| cb.segment == old_id) {
            cb.segment = new_id;
        }
    }
    for g in &mut edited.seat_groups {
        if g.curb.segment == old_id {
            g.curb.segment = new_id;
        }
    }
    let lengths = EmbHost::new(&edited, city().1).lane_lengths();
    let before = c.emb_stats();
    c.build_embedded(&edited, &lengths);
    let cut = c.emb_stats().own_rebuild_cut - before.own_rebuild_cut;
    println!(
        "segment {gone} (named {times} times ahead) removed and re-added as {}; routes cut: {cut}",
        new_id.0
    );
    assert!(cut > 0, "no route was cut");
    c.check_invariants().unwrap();

    // The frames after, driven by hand (the mock host knows the old network only).
    let n_seg = edited.segments.len();
    let joined = |a: u32, b: u32| {
        let (x, y) = (&edited.segments[a as usize], &edited.segments[b as usize]);
        [x.junction_a, x.junction_b]
            .iter()
            .any(|j| *j == y.junction_a || *j == y.junction_b)
    };
    let mut hb: Vec<Handback> = Vec::with_capacity(4096);
    let mut rh: Vec<RouteHandback> = Vec::with_capacity(4096);
    let mut last: HashMap<u32, RouteHandback> = HashMap::with_capacity(4096);
    let mut handed_first = 0usize;
    let mut allocations = 0u64;
    let mut settled_at = None;
    for f in 0..20u64 {
        // Frame 0 may grow what the new network sized afresh; from frame 1 on, nothing.
        let count = f >= 1;
        COUNTED.with(|x| x.set(0));
        COUNT_HERE.with(|x| x.set(count));
        c.begin_frame(&[], &[]);
        c.advance(SimDuration((FRAME_S * 1e6) as u64));
        hb.clear();
        c.handback(&mut hb);
        rh.clear();
        c.route_changes(&mut rh);
        COUNT_HERE.with(|x| x.set(false));
        allocations += COUNTED.with(|x| x.get());
        c.check_invariants()
            .unwrap_or_else(|e| panic!("frame {f} after the rebuild: {e}"));
        if f == 0 {
            handed_first = rh.len();
        }
        for r in &rh {
            for &sg in r.segments() {
                assert!(
                    (sg as usize) < n_seg,
                    "frame {f}: segment {sg} out of range"
                );
            }
            for w in r.segments().windows(2) {
                assert!(
                    joined(w[0], w[1]),
                    "frame {f}: {:?} not joined",
                    r.segments()
                );
            }
            last.insert(r.trip.0, *r);
        }
        let pending = c
            .veh
            .iter()
            .filter(|v| {
                v.phase == Phase::Driving
                    && v.flags & flag::EMB_STOP != 0
                    && v.flags & flag::NEEDS_PLAN != 0
            })
            .count();
        if pending == 0 && settled_at.is_none() {
            settled_at = Some(f);
        }
    }
    let s = c.emb_stats();
    println!(
        "after the rebuild: route hand-backs in the first frame {handed_first} of {} vehicles; no plan pending from frame {settled_at:?}; plans {}; allocations from frame 1 on {allocations}",
        hb.len(),
        s.own_plans - before.own_plans
    );
    assert!(settled_at.is_some(), "plans still pending after 20 frames");
    assert!(handed_first > 0);
    assert_eq!(
        s.own_out_short_not_at_stop,
        before.own_out_short_not_at_stop
    );
    assert_eq!(s.own_out_first_not_here, before.own_out_first_not_here);
    assert_eq!(
        allocations, 0,
        "allocations in the frames after the rebuild"
    );
    for v in c
        .veh
        .iter()
        .filter(|v| v.phase == Phase::Driving && v.flags & flag::EMB_STOP != 0)
    {
        assert!(
            last.contains_key(&v.trip.trip.0),
            "trip {:?} never handed back its route after the rebuild",
            v.trip.trip
        );
    }
}

/// CONTRACT 23.33 (corrected), the host's put of a vehicle where it cannot stop behind what
/// stands ahead (as measured on the reference drive: a vehicle put 0.04 m behind a standing
/// leader at 1.19 m/s, its stopping distance about 5.7 m, and one behind it that relied on it
/// braking at its type's figure). H stands host-moved on a long lane; in one frame the host
/// puts P 0.04 m behind H's rear at the speed it stops from in 5 m, and F 0.35 m behind P's
/// rear (as 2672 behind 506 on the drive, 0.33 m) at the speed it stops from in 1.5 m. P is brought to rest at once (counted) and F is judged
/// against where P really stops. Would prove it wrong: F's front past P's rear in any frame
/// after, or nothing counted.
#[test]
fn a_vehicle_put_where_it_cannot_stop_is_brought_to_rest() {
    use traffic_core::state::Phase;
    let (net, day) = city();
    let host = EmbHost::new(&net, day);
    let (seg, direction, len) = long_lane(&host);
    let mut a = core(&net, &host, 2, true);
    let ty = host.trips()[0].vehicle;
    let (hl, b) = (ty.length_m, ty.braking_m_s2);
    let h_at = len * 0.6;
    let p_at = h_at - hl - 0.04;
    let f_at = p_at - hl - 0.35;
    let c = a.clock();
    a.take_over(c, &[road_import(&host, 7101, seg, direction, h_at, 0.0)]);
    assert!(a.set_host_moved(TripId(7101)));
    let slot = |a: &Core, t: u32| {
        (0..a.veh.len())
            .find(|&i| a.veh[i].phase == Phase::Driving && a.veh[i].trip.trip.0 == t)
            .unwrap_or_else(|| panic!("trip {t} is not on the road"))
    };
    a.begin_frame(&[], &[]);
    a.advance(SimDuration((FRAME_S * 1e6) as u64));
    let before = a.emb_stats().put_rested;
    a.begin_frame(&[], &[]);
    let p = road_import(&host, 7102, seg, direction, p_at, (2.0 * b * 5.0).sqrt());
    let f = road_import(&host, 7103, seg, direction, f_at, (2.0 * b * 1.5).sqrt());
    assert_eq!(a.put(&p), Ok(()));
    assert_eq!(a.put(&f), Ok(()));
    for frame in 0..8 {
        a.advance(SimDuration((FRAME_S * 1e6) as u64));
        let (pi, fi) = (slot(&a, 7102), slot(&a, 7103));
        if a.veh[fi].lane == a.veh[pi].lane {
            assert!(
                a.veh[fi].s <= a.veh[pi].s - hl + 1e-3,
                "frame {frame}: F at {} past P's rear at {}",
                a.veh[fi].s,
                a.veh[pi].s - hl
            );
        }
        a.begin_frame(&[], &[]);
    }
    assert!(
        a.emb_stats().put_rested > before,
        "P was not brought to rest"
    );
}

/// CONTRACT 23.33 (completed, 0.95): nothing that a vehicle behind the asker in its lane's
/// order holds is held against the asker. A row of three junctions on one-lane roads, the
/// road between the last two 3 m long (shorter than the vehicles); the exit beyond holds room
/// for one vehicle only, before H, standing host-moved. B comes up to the first junction and
/// is granted through both (it cannot stand on the 3 m road), the room beyond promised to it.
/// Then the host puts A on the 3 m road at its line, ahead of B, asking for the same exit.
/// A is granted on the room promised to B (counted), and reaches the exit. Would prove it
/// wrong: A refused for room to the end, B standing behind it (the order inverted: neither
/// goes), an invariant failed, or nothing counted.
#[test]
fn room_promised_to_a_vehicle_behind_is_not_held_against_the_asker() {
    use traffic_core::state::Phase;
    let g = grid_at(&[0.0, 100.0, 127.0, 227.0], &[0.0], 1, &[], false);
    let mut c = Core::new(
        Config {
            tick_s: 1.0,
            max_vehicles: 8,
            ..Config::default()
        },
        Rules::lane3(SignalKind::Pressure),
    );
    c.build_embedded(&g.net, &embedded::LaneLengths::default());
    let short = c.net.lane_of(2, 0);
    let exit = c.net.lane_of(4, 0);
    assert!(
        c.net.lanes[short as usize].length < 4.0,
        "the road between is short"
    );
    let vtype = trip(0, 0, &[0], 5.78).vehicle;
    let need = vtype.length_m + c.p.s_queue;
    let flen = c.net.lanes[c.net.lane_of(0, 0) as usize].length;
    let slen = c.net.lanes[short as usize].length;
    let import = |t: u32, segment: u32, offset_m: f32, speed_m_s: f32, next: &[u32]| {
        let mut route = embedded::Route::default();
        for (k, &s) in next.iter().enumerate() {
            route.next[k] = s;
            route.len = (k + 1) as u8;
        }
        embedded::VehicleImport {
            key: embedded::VehicleKey { slot: t, stamp: 1 },
            trip: TripId(t),
            vehicle: vtype,
            place: Place::Road {
                segment,
                direction: Direction::AToB,
                lane: 0,
                offset_m,
            },
            speed_m_s,
            route,
            entering: false,
        }
    };
    let slot = |c: &Core, t: u32| {
        (0..c.veh.len())
            .find(|&i| c.veh[i].phase == Phase::Driving && c.veh[i].trip.trip.0 == t)
            .unwrap_or_else(|| panic!("trip {t} is not on the road"))
    };
    // H's rear 1.5 promises into the exit (a place is the point `front_m` behind the front):
    // room for B, not for B and A.
    let h = import(1, 2, 1.5 * need + vtype.length_m - vtype.front_m, 0.0, &[]);
    let b = import(2, 0, flen - 30.0, 4.0, &[1, 2]);
    let clk = c.clock();
    c.take_over(clk, &[h, b]);
    assert!(c.set_host_moved(TripId(1)));
    let mut granted = false;
    for _ in 0..20 {
        c.begin_frame(&[], &[]);
        c.advance(SimDuration(1_000_000));
        let bi = slot(&c, 2);
        if c.veh[bi].ncommit >= 2 {
            granted = true;
            break;
        }
    }
    assert!(granted, "B was not granted through both junctions");
    let bi = slot(&c, 2);
    assert_eq!(
        c.veh[bi].lane,
        c.net.lane_of(0, 0),
        "B is still before its line"
    );
    let before = c.behind_grants;
    c.begin_frame(&[], &[]);
    assert_eq!(
        c.put(&import(3, 1, slen - 0.3 - vtype.front_m, 0.0, &[2])),
        Ok(())
    );
    let mut reached = false;
    for frame in 0..30 {
        c.advance(SimDuration(1_000_000));
        c.check_invariants()
            .unwrap_or_else(|e| panic!("frame {frame}: invariant failed: {e}"));
        if c.veh[slot(&c, 3)].lane == exit {
            reached = true;
            break;
        }
        c.begin_frame(&[], &[]);
    }
    assert!(
        reached,
        "A, ahead of B, was held for the room promised to B"
    );
    assert!(
        c.behind_grants[1] > before[1],
        "the grant on room promised behind was not counted"
    );
}

/// A follower behind vehicles the host put one inside the other (the mock day's frame 9912,
/// lane 689): L, 12.1 m long, stands with its front at 114.00 (rear 101.90); S, 2.2 m long,
/// stands inside it with its front at 111.58 (both host-moved, both carrying the host's
/// mark, 18.12); F, 5.8 m long, comes up behind at 8 m/s. The next front ahead of F is S's,
/// but the rear F can reach is L's: F keeps its gap to 101.90, not to S's rear at 109.38.
/// Would prove it wrong: F's front past L's rear in any frame, F not standing by the end, or
/// the invariant check failing.
#[test]
fn a_follower_keeps_its_gap_to_the_rearmost_rear_of_a_host_made_overlap() {
    use traffic_core::state::Phase;
    let (net, day) = city();
    let host = EmbHost::new(&net, day);
    let (seg, direction, len) = long_lane(&host);
    let mut a = core(&net, &host, 2, true);
    let base = host.trips()[0].vehicle;
    let ty = |length_m: f32| {
        let mut t = base;
        t.length_m = length_m;
        t.front_m = t.front_m.min(length_m * 0.5);
        t
    };
    let shift = (len - 120.0).max(0.0);
    let (l_front, s_front, f_front) = (114.00 + shift, 111.58 + shift, 60.0 + shift);
    let rec = |t: u32, vehicle: VehicleType, front: f32, speed_m_s: f32| {
        let mut r = road_import(&host, t, seg, direction, front - vehicle.front_m, speed_m_s);
        r.vehicle = vehicle;
        r
    };
    let (tl, ts, tf) = (ty(12.1), ty(2.2), ty(5.8));
    let c = a.clock();
    a.take_over(
        c,
        &[
            rec(7201, tl, l_front, 0.0),
            rec(7202, ts, s_front, 0.0),
            rec(7203, tf, f_front, 8.0),
        ],
    );
    assert!(a.set_host_moved(TripId(7201)));
    assert!(a.set_host_moved(TripId(7202)));
    let slot = |a: &Core, t: u32| {
        (0..a.veh.len())
            .find(|&i| a.veh[i].phase == Phase::Driving && a.veh[i].trip.trip.0 == t)
            .unwrap_or_else(|| panic!("trip {t} is not on the road"))
    };
    let l_rear = l_front - 12.1;
    for frame in 0..20 {
        a.begin_frame(&[], &[]);
        a.advance(SimDuration((FRAME_S * 1e6) as u64));
        a.check_invariants()
            .unwrap_or_else(|e| panic!("frame {frame}: invariant failed: {e}"));
        let f = &a.veh[slot(&a, 7203)];
        assert!(
            f.s <= l_rear,
            "frame {frame}: F's front at {} past L's rear at {l_rear}",
            f.s
        );
    }
    let f = &a.veh[slot(&a, 7203)];
    assert!(f.v < 0.1, "F is still moving at {}", f.v);
    assert!(
        f.s > l_rear - 4.0,
        "F stopped at {}, far short of L's rear at {l_rear}",
        f.s
    );
}
