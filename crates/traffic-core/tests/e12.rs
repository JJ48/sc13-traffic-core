//! E12 (CONTRACT 23.19, 23.21 a): the host holds vehicles the step moved and gives them back a
//! new place without a take-over (`relocate`), and takes many off in one call
//! (`take_off_many`). Step A is told by `take_off` and `put`, step B by the new calls, over the
//! E11 city's held frames, with a mock host that each frame holds a third of the vehicles at
//! the place they had at the frame's start (one frame's travel back):
//! - held where that place is on another lane, segment or box, B's frames equal A's (the
//!   contract: such a vehicle is built anew, as `take_off` and `put`);
//! - held back along its own lane, B keeps the vehicle's history and A loses it: counted;
//! - B's calls allocate nothing in steady state, and B is the same on 1 and 4 threads.
//!
//! And `StepParams::lane_changes` off: no vehicle is handed back in another lane of the
//! segment it was given on.
mod common;
#[path = "../../traffic-bench/examples/e1/host.rs"]
mod host;

use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};

use common::*;
use host::*;
use traffic_contract::embedded::{EmbeddedStep, Handback, Relocated, VehicleImport};
use traffic_contract::*;
use traffic_core::rules::{Rules, SignalKind};
use traffic_core::{Config, Core};

struct Counting;
static COUNT: AtomicU64 = AtomicU64::new(0);
static ON: AtomicBool = AtomicBool::new(false);
/// The tests of this file one at a time: the allocation counter is global.
static SERIAL: std::sync::Mutex<()> = std::sync::Mutex::new(());
/// Which third of the vehicles the host holds (a measure of the spread: `E12_SALT`).
fn salt() -> u64 {
    std::env::var("E12_SALT")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(0)
}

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
/// Vehicles the host removes each frame (in one call for B).
const REMOVED: usize = 2;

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

/// S11 (a): `StepParams::host_conflict_give_back` for the cores built (the tests hold
/// `SERIAL`).
static GIVE_BACK: AtomicBool = AtomicBool::new(true);

fn core(net: &Network, host: &EmbHost, threads: usize, lane_changes: bool) -> Core {
    let mut c = Core::new(
        Config {
            tick_s: 1.0,
            threads,
            max_vehicles: 4096,
            ..Config::default()
        },
        Rules::lane3(SignalKind::Pressure),
    );
    c.p.lane_changes = lane_changes;
    c.p.host_conflict_give_back = GIVE_BACK.load(Ordering::SeqCst);
    c.build_embedded(net, &host.lane_lengths());
    c
}

/// The road lane of a place (segment, direction, lane), or `None` in a box.
fn road_lane(p: Place) -> Option<(u32, Direction, u8)> {
    match p {
        Place::Road {
            segment,
            direction,
            lane,
            ..
        } => Some((segment, direction, lane)),
        _ => None,
    }
}

fn find(hb: &[Handback], trip: TripId) -> Option<&Handback> {
    hb.binary_search_by_key(&trip.0, |h| h.trip.0)
        .ok()
        .map(|k| &hb[k])
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Hold {
    /// Held where the frame's start place is on another lane, segment or box.
    Elsewhere,
    /// Held back along its own lane.
    Back,
}

/// The vehicles the host holds after a frame: a third of those handed back (by trip and
/// frame), at their place at the frame's start (`start`), if `mode` takes it.
fn held(start: &[Handback], hb: &[Handback], k: u64, mode: Hold, out: &mut Vec<Handback>) {
    out.clear();
    for h in hb {
        if !(u64::from(h.trip.0.wrapping_mul(2_654_435_761)) + k + salt()).is_multiple_of(3) {
            continue;
        }
        let Some(s) = find(start, h.trip) else {
            continue;
        };
        let same = road_lane(s.place).is_some() && road_lane(s.place) == road_lane(h.place);
        if same == (mode == Hold::Back) {
            out.push(*s);
        }
    }
}

#[derive(Debug, Default)]
struct Run {
    frames: u64,
    /// 23.27 (e): vehicles held elsewhere by the host's lists that `relocate` keeps.
    same_front: u64,
    /// 23.27 (e): of B's kept, those put back before the line of the box it was in.
    unentered_b: u64,
    mismatches: u64,
    first_bad: Option<u64>,
    held: u64,
    kept: u64,
    rebuilt: u64,
    removed: u64,
    /// Held vehicles that had stood before (s > 0): those whose standing time B / A kept.
    stood: u64,
    stood_kept_b: u64,
    stood_kept_a: u64,
    /// Held vehicles holding grants: those that held them after the call in B / A (B's
    /// before its next phase re-tests them), and B's re-tests that gave grants back.
    granted: u64,
    granted_kept_b: u64,
    granted_given_back_b: u64,
    granted_kept_a: u64,
    gave_back_b: u64,
    behind_gave_back_b: u64,
    overlapping_b: u64,
    stood_green: u64,
    stood_green_kept_b: u64,
    red_a: u64,
    red_b: u64,
    allocations: u64,
    /// Frames after which B's / A's invariants did not hold (`check_invariants`; 18.12: every
    /// overlap a place given by `put` or `relocate` makes is exempt until it clears). Shown
    /// with `E12_SHOW=1`.
    invariant_frames: u64,
    invariant_frames_a: u64,
    /// S11 (a): A's / B's grants found conflicting with a box the host had just placed a
    /// vehicle in, given back and kept (driven through: the host's, 18.12).
    host_gave_back_a: u64,
    host_kept_a: u64,
    host_gave_back_b: u64,
    host_kept_b: u64,
    host_kept_inside_b: u64,
    /// S11 (diagnostics): B's holders of held conflicts (`EmbStats::conflict_refusals` on).
    holders_b: [u64; 8],
    holder_frames_b: [u64; 4],
    holder_standing_frames_b: [u64; 4],
    digests: Vec<u64>,
}

fn run(threads: usize, mode: Hold) -> Run {
    let (net, day) = city();
    let mut host = EmbHost::new(&net, day);
    let (mut fin, mut fin_b, mut ow, mut oa, mut ob) = (
        FrameIn::default(),
        FrameIn::default(),
        FrameOut::default(),
        FrameOut::default(),
        FrameOut::default(),
    );
    let mut w = core(&net, &host, threads, true);
    let mut hb: Vec<Handback> = Vec::with_capacity(4096);
    let mut f0 = 0u64;
    while hb.len() < TAKEN_OVER {
        assert!(f0 < 2000, "the city never held {TAKEN_OVER} vehicles");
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
    let imports: Vec<VehicleImport> = hb.iter().map(|h| host.import_of(h)).collect();
    let mut a = core(&net, &host, threads, true);
    let mut b = core(&net, &host, threads, true);
    a.take_over(w.clock(), &imports);
    b.take_over(w.clock(), &imports);
    let mut r = Run::default();
    let (mut start_a, mut start_b) = (Vec::with_capacity(4096), Vec::with_capacity(4096));
    let mut hb_b = hb.clone();
    let (mut held_a, mut held_b) = (Vec::with_capacity(4096), Vec::with_capacity(4096));
    let mut gone: Vec<TripId> = Vec::with_capacity(REMOVED);
    let mut same_front: Vec<TripId> = Vec::with_capacity(4096);
    let mut recs: Vec<VehicleImport> = Vec::with_capacity(4096);
    for k in 0..FRAMES {
        let t = (f0 + k) as f64 * FRAME_S;
        let warm = k >= 20;
        if k > 0 {
            // The host's removals: A one by one, B in one call.
            gone.clear();
            for j in 0..REMOVED {
                if hb.len() > REMOVED {
                    let g = hb[(k as usize * 7919 + j * 104_729) % hb.len()].trip;
                    if !gone.contains(&g) {
                        gone.push(g);
                    }
                }
            }
            for &g in &gone {
                a.take_off(g);
            }
            ON.store(warm, Ordering::SeqCst);
            b.take_off_many(&gone);
            ON.store(false, Ordering::SeqCst);
            r.removed += gone.len() as u64;
            hb.retain(|h| !gone.contains(&h.trip));
            hb_b.retain(|h| !gone.contains(&h.trip));
            // The held vehicles, each step's own: A by `take_off` and `put`, B by `relocate`.
            held(&start_a, &hb, k, mode, &mut held_a);
            held(&start_b, &hb_b, k, mode, &mut held_b);
            held_a.retain(|h| !gone.contains(&h.trip));
            held_b.retain(|h| !gone.contains(&h.trip));
            if mode == Hold::Elsewhere {
                // 23.27 (e): a vehicle the host lists elsewhere whose front is on the lane the
                // step has it on (a box position carried onto the exit lane, a lane position
                // before the line of the box the step has its front in) is the same vehicle,
                // kept by `relocate`: not a case of this comparison (counted).
                same_front.clear();
                for h in &held_b {
                    if b.emb_relocate_keeps(&host.import_of(h)) {
                        same_front.push(h.trip);
                    }
                }
                r.same_front += same_front.len() as u64;
                held_a.retain(|h| !same_front.contains(&h.trip));
                held_b.retain(|h| !same_front.contains(&h.trip));
            }
            for h in &held_a {
                let rec = host.import_of(h);
                let before = a.emb_history(h.trip);
                a.take_off(h.trip);
                let _ = a.put(&rec);
                if let (Some(x), Some(y)) = (before, a.emb_history(h.trip)) {
                    r.stood_kept_a += u64::from(x.0 > 0.0 && y.0 == x.0);
                    r.granted_kept_a += u64::from(x.1 > 0 && y.1 > 0);
                }
            }
            recs.clear();
            // B's vehicles the host still has (B may still drive one A delivered: the host
            // released its key, and a record under another key is another vehicle, 18.11).
            recs.extend(
                held_b
                    .iter()
                    .map(|h| host.import_of(h))
                    .filter(|x| x.key.stamp != 0),
            );
            for rec in &recs {
                let before = b.emb_history(rec.trip);
                ON.store(warm, Ordering::SeqCst);
                let gb0 = b.emb_stats().entries_given_back;
                let res = b.relocate(rec);
                let given_back = b.emb_stats().entries_given_back > gb0;
                ON.store(false, Ordering::SeqCst);
                r.held += 1;
                match res {
                    Ok(Relocated::Kept) => r.kept += 1,
                    Ok(Relocated::Rebuilt) => r.rebuilt += 1,
                    Err(_) => {}
                }
                if let (Some(x), Some(y)) = (before, b.emb_history(rec.trip)) {
                    r.stood += u64::from(x.0 > 0.0);
                    r.stood_kept_b += u64::from(x.0 > 0.0 && y.0 == x.0);
                    r.granted += u64::from(x.1 > 0);
                    r.granted_kept_b += u64::from(x.1 > 0 && y.1 > 0);
                    // 23.37 (a): held before the line of the box the step had it in, it holds
                    // nothing there.
                    r.granted_given_back_b += u64::from(x.1 > 0 && y.1 == 0 && given_back);
                    r.stood_green += u64::from(x.2);
                    r.stood_green_kept_b += u64::from(x.2 && y.2);
                }
            }
        }
        // The frame's inputs: A's from the host; B's lights the same, its routes from its own
        // places (in `Hold::Elsewhere` the same as A's).
        host.frame_input(t, FRAME_S, &hb, &mut fin);
        fin_b.t = fin.t;
        fin_b.dt = fin.dt;
        fin_b.lights.clone_from(&fin.lights);
        fin_b.taken.clone_from(&fin.taken);
        fin_b.routes.clear();
        host.routes_for(&hb_b, &mut fin_b.routes);
        start_a.clear();
        start_b.clear();
        a.handback(&mut start_a);
        b.handback(&mut start_b);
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
        r.digests.push(hb_digest(&ob.hb));
        // B's own state's invariants (in `Hold::Elsewhere` B is A: `put`'s own, counted).
        if let Err(e) = b.check_invariants() {
            if std::env::var_os("E12_SHOW").is_some() {
                eprintln!("B frame {k}: {e}");
            }
            r.invariant_frames += 1;
        }
        if let Err(e) = a.check_invariants() {
            if std::env::var_os("E12_SHOW").is_some() {
                eprintln!("A frame {k}: {e}");
            }
            r.invariant_frames_a += 1;
        }
        host.on_reports(&oa.reports);
        std::mem::swap(&mut hb, &mut oa.hb);
        std::mem::swap(&mut hb_b, &mut ob.hb);
        r.frames += 1;
    }
    ON.store(false, Ordering::SeqCst);
    r.allocations = COUNT.swap(0, Ordering::SeqCst);
    let s = b.emb_stats();
    r.unentered_b = s.relocated_unentered;
    r.gave_back_b = s.relocated_gave_back;
    r.behind_gave_back_b = s.relocated_behind_gave_back;
    r.overlapping_b = s.relocated_overlapping;
    r.host_gave_back_b = s.host_conflict_gave_back;
    r.host_kept_b = s.host_conflict_kept;
    r.host_kept_inside_b = s.host_conflict_kept_inside;
    r.holders_b = [
        s.conflict_refusals,
        s.holder_box[0],
        s.holder_box[1],
        s.holder_rear,
        s.holder_line[0],
        s.holder_line[1],
        s.holder_line_replaced,
        s.holder_elsewhere,
    ];
    r.holder_frames_b = s.holder_line_frames;
    r.holder_standing_frames_b = s.holder_line_standing_frames;
    r.host_gave_back_a = a.emb_stats().host_conflict_gave_back;
    r.host_kept_a = a.emb_stats().host_conflict_kept;
    r.red_a = a.output().stats.red_crossings;
    r.red_b = b.output().stats.red_crossings;
    r
}

impl Run {
    fn show(&self) -> String {
        let mut c = format!("{self:?}");
        if let Some(k) = c.find(", digests") {
            c.truncate(k);
        }
        c
    }
}

#[test]
fn held_elsewhere_equals_take_off_and_put() {
    let _g = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    for threads in [1, 4] {
        let r = run(threads, Hold::Elsewhere);
        println!("elsewhere, {threads} thread(s): {}", r.show());
        assert_eq!(r.frames, FRAMES);
        assert_eq!(
            r.mismatches,
            0,
            "a frame differs (first {:?}): {}",
            r.first_bad,
            r.show()
        );
        assert_eq!(r.kept, 0, "{}", r.show());
        assert!(r.rebuilt >= 1000 && r.removed >= 500, "{}", r.show());
        assert_eq!(r.allocations, 0, "{}", r.show());
        // 18.12 holds for `put` (A) and for B: no frame fails the invariants.
        assert_eq!(r.invariant_frames, 0, "{}", r.show());
        assert_eq!(r.invariant_frames_a, 0, "{}", r.show());
    }
}

#[test]
fn held_back_keeps_history() {
    let _g = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    let r1 = run(1, Hold::Back);
    let r4 = run(4, Hold::Back);
    println!("back, 1 thread: {}", r1.show());
    println!("back, 4 threads: {}", r4.show());
    assert_eq!(r1.digests, r4.digests, "B differs between 1 and 4 threads");
    let r = r1;
    // S11 (diagnostics): who holds the conflicts that refuse requests; every holder before
    // its line is in one bucket of the frames it held, and so is every standing one.
    let h = r.holders_b;
    println!(
        "back, held conflicts: refusals {} box moving {} standing {} rear {} before the line moving {} standing {} (re-placed {}) elsewhere {}; frames held 1 / 2-4 / 5-16 / 17+: all {:?} standing {:?}",
        h[0], h[1], h[2], h[3], h[4], h[5], h[6], h[7], r.holder_frames_b, r.holder_standing_frames_b
    );
    assert!(h[0] > 0, "no refusal for a held conflict");
    assert_eq!(r.holder_frames_b.iter().sum::<u64>(), h[4] + h[5]);
    assert_eq!(r.holder_standing_frames_b.iter().sum::<u64>(), h[5]);
    assert!(h[6] <= h[4] + h[5]);
    assert_eq!(r.frames, FRAMES);
    assert_eq!(r.allocations, 0, "allocations");
    assert_eq!(r4.allocations, 0, "allocations (4 threads)");
    // The thing built: B keeps what A loses.
    let s = r.show();
    assert!(r.kept >= 10_000 && r.rebuilt == 0, "{s}");
    assert!(r.stood >= 1000 && r.stood_kept_b == r.stood, "{s}");
    assert_eq!(r.stood_kept_a, 0, "{s}");
    // Grants: kept by the call; the next phase's re-test gives back only those that no longer
    // fit.
    assert!(
        r.granted >= 100 && r.granted_kept_b + r.granted_given_back_b == r.granted,
        "{s}"
    );
    // 23.27 (e): a vehicle the host holds before the line of the box the step had its front
    // in goes back onto that lane, its history kept; 23.37 (a): holding nothing in that box.
    assert!(r.gave_back_b < r.granted + r.unentered_b, "{s}");
    assert_eq!(r.granted_kept_a, 0, "{s}");
    assert!(
        r.stood_green > 0 && r.stood_green_kept_b == r.stood_green,
        "{s}"
    );
    // 18.12 holds with either call: no frame fails the invariants.
    assert_eq!(r.invariant_frames, 0, "{s}");
    assert_eq!(r.invariant_frames_a, 0, "{s}");
    // A and B do differ (the comparison can fail).
    assert!(r.mismatches > 0, "{s}");
}

/// `lane_changes` off: over the held frames no vehicle is handed back in another lane of the
/// segment and direction it was given on (its place at the frame's start); with it on, some
/// are (the control).
fn lane_moves(lane_changes: bool) -> (u64, u64, u64) {
    let (net, day) = city();
    let mut host = EmbHost::new(&net, day);
    let (mut fin, mut out) = (FrameIn::default(), FrameOut::default());
    let mut s = core(&net, &host, 1, lane_changes);
    let mut hb: Vec<Handback> = Vec::with_capacity(4096);
    let mut start: Vec<Handback> = Vec::with_capacity(4096);
    let (mut moved, mut same_road, mut reported) = (0u64, 0u64, 0u64);
    let mut f = 0u64;
    let mut on_road = 0;
    while f < FRAMES + 200 {
        host.frame_input(f as f64 * FRAME_S, FRAME_S, &hb, &mut fin);
        start.clear();
        s.handback(&mut start);
        run_frame(
            &mut s,
            &fin,
            Drive::Ticks,
            TICK_US,
            &mut host,
            &mut out,
            &mut |_| {},
        );
        host.on_reports(&out.reports);
        reported += out
            .reports
            .iter()
            .filter(|x| x.kind == embedded::ReportKind::CannotContinue)
            .count() as u64;
        for h in &out.hb {
            let Some(g) = find(&start, h.trip) else {
                continue;
            };
            if let (Some(a), Some(b)) = (road_lane(g.place), road_lane(h.place)) {
                if (a.0, a.1) == (b.0, b.1) {
                    same_road += 1;
                    moved += u64::from(a.2 != b.2);
                }
            }
        }
        on_road = on_road.max(out.hb.len());
        std::mem::swap(&mut hb, &mut out.hb);
        f += 1;
    }
    assert!(on_road >= TAKEN_OVER, "{on_road}");
    (moved, same_road, reported)
}

#[test]
fn lane_changes_off_keeps_every_lane() {
    let _g = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    let off = lane_moves(false);
    let on = lane_moves(true);
    println!("lane changes off: (moved, same road, cannot continue) {off:?}; on: {on:?}");
    assert!(off.1 > 100_000, "{off:?}");
    assert_eq!(off.0, 0, "{off:?}");
    assert!(on.0 > 0, "the control: {on:?}");
}

/// S11 (a): a grant conflicting with a box the host has just placed a vehicle in is given back
/// where its holder can still stop. The E12 mock host holds a third of the vehicles each frame
/// at their place at the frame's start elsewhere (another lane or a box), by `take_off` and
/// `put` (A) and by `relocate` (B, rebuilt); the same run with the give-back off is the count
/// before: every such grant kept. After, only those whose holder could no longer stop are
/// kept; A and B stay equal frame by frame.
#[test]
fn host_conflicts_given_back() {
    let _g = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    GIVE_BACK.store(false, Ordering::SeqCst);
    let before = run(1, Hold::Elsewhere);
    GIVE_BACK.store(true, Ordering::SeqCst);
    let after = run(1, Hold::Elsewhere);
    println!("host conflicts, before: {}", before.show());
    println!("host conflicts, after: {}", after.show());
    for r in [&before, &after] {
        assert_eq!(r.mismatches, 0, "{}", r.show());
        assert_eq!(r.allocations, 0, "{}", r.show());
        assert_eq!(r.invariant_frames, 0, "{}", r.show());
    }
    assert_eq!(before.host_gave_back_b, 0, "{}", before.show());
    assert!(before.host_kept_b > 0, "{}", before.show());
    assert!(after.host_gave_back_b > 0, "{}", after.show());
    assert!(after.host_kept_b < before.host_kept_b, "{}", after.show());
    assert_eq!(
        after.host_gave_back_a,
        after.host_gave_back_b,
        "{}",
        after.show()
    );
}

/// E14: a waiting vehicle (one holding no grant) that the host holds back along its lane every
/// frame loses nothing: only a grant given and given back by E14 loses its place in the
/// order, so with E14 on and off every frame is the same and E14 gives nothing back.
#[test]
fn held_back_without_a_grant_loses_nothing() {
    let _g = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    let (net, day) = city();
    let mut host = EmbHost::new(&net, day);
    let (mut fin, mut ow, mut o_on, mut o_off) = (
        FrameIn::default(),
        FrameOut::default(),
        FrameOut::default(),
        FrameOut::default(),
    );
    let mut w = core(&net, &host, 1, true);
    let mut hb: Vec<Handback> = Vec::with_capacity(4096);
    let mut f0 = 0u64;
    while hb.len() < TAKEN_OVER {
        assert!(f0 < 2000, "the city never held {TAKEN_OVER} vehicles");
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
    let imports: Vec<VehicleImport> = hb.iter().map(|h| host.import_of(h)).collect();
    let mut on = core(&net, &host, 1, true);
    let mut off = core(&net, &host, 1, true);
    assert!(on.p.held_back_give_back);
    off.p.held_back_give_back = false;
    on.take_over(w.clock(), &imports);
    off.take_over(w.clock(), &imports);
    let (mut start, mut held_v) = (Vec::with_capacity(4096), Vec::with_capacity(4096));
    let (mut held_n, mut kept) = (0u64, 0u64);
    for k in 0..200u64 {
        if k > 0 {
            held(&start, &hb, k, Hold::Back, &mut held_v);
            // No grant and no right now (23.28: not crossing a line either).
            held_v.retain(|h| {
                on.emb_history(h.trip).is_some_and(|x| x.1 == 0)
                    && find(&hb, h.trip).is_some_and(|x| !x.released)
            });
            for h in &held_v {
                let rec = host.import_of(h);
                if rec.key.stamp == 0 {
                    continue;
                }
                held_n += 1;
                let a = on.relocate(&rec);
                let b = off.relocate(&rec);
                assert_eq!(a, b, "frame {k}");
                kept += u64::from(matches!(a, Ok(Relocated::Kept)));
            }
        }
        host.frame_input((f0 + k) as f64 * FRAME_S, FRAME_S, &hb, &mut fin);
        start.clear();
        on.handback(&mut start);
        run_frame(
            &mut on,
            &fin,
            Drive::Ticks,
            TICK_US,
            &mut host,
            &mut o_on,
            &mut |_| {},
        );
        run_frame(
            &mut off,
            &fin,
            Drive::Ticks,
            TICK_US,
            &mut Replay(&o_on.put_log),
            &mut o_off,
            &mut |_| {},
        );
        assert!(
            o_on.hb == o_off.hb,
            "frame {k}: E14 changed a frame without a grant held back"
        );
        host.on_reports(&o_on.reports);
        std::mem::swap(&mut hb, &mut o_on.hb);
    }
    println!("held back without a grant: {held_n} relocations, {kept} kept");
    assert!(kept > 1000, "{kept}");
    assert_eq!(on.emb_stats().held_back_gave_back, 0);
}
