//! A mock host for the embedded mode (CONTRACT.md section 12): it keeps what 12.1 gives the
//! host and drives a step through `EmbeddedStep`. Shared by the bench's `e1_embedded`
//! example and the core's `embedded` test (included by `#[path]`).
//!
//! - **Trips and seats:** created at their times; a trip is for the first of its ids with a
//!   free seat in the host's own book against the recorded free seats (15.4: a replayed drop
//!   takes no seat away, it stops new takings), the seat group of that id nearest by
//!   free-flow time, not in its own building (15.1). No seat for an hour: cancelled.
//! - **The lots** as the full mode builds them (`Net::build` with lots on): a building's
//!   queue is released onto its exit curves by the full mode's release rule
//!   (`rules::lot::choose_exit`); a curve is driven at the lot speed; the vehicle at its end
//!   is put on the road at the connector's point (the step's insertion rule decides; a
//!   refusal waits for the next frame). A building without a lot puts its queue's head at
//!   its kerb. An arrival drives its entry curve (its length at the lot speed) and is then
//!   delivered; its seat goes back to the book.
//! - **Routes** by free-flow time, from a table per target node (the costs do not change),
//!   sent for every vehicle every frame (cached per vehicle while its node is the same).
//! - **Signals** on a fixed cycle per junction: group 0 green, yellow, group 1 green, yellow,
//!   with the dataset's recorded durations (30 s and 4 s where none is recorded), no
//!   all-red, every junction starting at time 0; read once per frame.
#![allow(dead_code)]

use std::cmp::Reverse;
use std::collections::{BinaryHeap, HashMap, VecDeque};
use std::time::Instant;

use traffic_contract::embedded::{
    Advanced, ApproachDemand, ApproachLight, EmbeddedStep, Handback, LaneLengths, Report,
    ReportKind, RoadLaneLength, Route, RouteHandback, RouteUpdate, Stop, TurnLength, VehicleImport,
    VehicleKey, MAX_NEXT, STOP_REACH_PRESENT,
};
use traffic_contract::{
    Direction, Light, Network, Place, SimDuration, SimTime, TrafficStep, TripId, TripSpec,
};
use traffic_core::net::{Net, NetParams};
use traffic_core::rules::lot::{choose_exit, ExitView, ReleaseParams};
use traffic_core::rules::route::{free_edge_s, MeasuredTimes};
use traffic_core::rules::NONE;
use traffic_core::rules::{CostTable, LiveView, PlanScratch, PlanSource, RoutePlanner, Traversal};

/// CONTRACT 23.31, the host's answer (2026-12-08): the junctions whose lights the host may
/// give to the step, listed at the build: a signal record, every approach under an ordinary
/// signal with a group, and both groups with an approach. All-way stops, yields, rail
/// crossings and nodes without a signal record stay the host's.
pub fn own_signal_junctions(network: &Network) -> Vec<u32> {
    use traffic_contract::Control;
    network
        .junctions
        .iter()
        .enumerate()
        .filter(|(_, j)| {
            j.signal.is_some()
                && !j.approaches.is_empty()
                && j.approaches
                    .iter()
                    .all(|a| a.control == Control::Signal && a.signal_group.is_some())
                && (0..2u8).all(|g| {
                    j.approaches
                        .iter()
                        .any(|a| a.signal_group.map(|x| x.min(1)) == Some(g))
                })
        })
        .map(|(k, _)| k as u32)
        .collect()
}

/// The day as the host gets it.
pub struct HostDay {
    pub trips: Vec<TripSpec>,
    pub created_s: Vec<f64>,
    pub initial_free: Vec<u32>,
    /// (time, seat group index, free seats), in time order.
    pub seat_events: Vec<(f64, u32, u32)>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TripPhase {
    NotYet,
    /// Waiting at its origin for a seat.
    NoSeat,
    /// In its building's queue, seat held.
    Queued,
    /// On an exit curve (its lot lane).
    OnExit,
    /// The step's.
    OnRoad,
    Delivered,
    Cancelled,
}

#[derive(Clone, Copy, Debug)]
struct SigCycle {
    green: [f64; 2],
    yellow: [f64; 2],
}

/// How the host drives the step (12.12).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Drive {
    /// One `advance` with the frame's time; the host puts its new vehicles before it.
    Ticks,
    /// `advance` called `k` times with a `k`-th of the frame's time each; the host runs its
    /// lot code (puts) before each call.
    Split(u32),
    /// One tick at a time in three phases. `each_tick`: the host puts before every tick
    /// (else before the first only); `between`: it puts between decide and move instead of
    /// before decide.
    Phases { each_tick: bool, between: bool },
}

/// The host's inputs of one frame that do not depend on the step's answers.
#[derive(Default)]
pub struct FrameIn {
    pub t: f64,
    pub dt: SimDuration,
    pub lights: Vec<ApproachLight>,
    pub routes: Vec<RouteUpdate>,
    /// E20 (CONTRACT 23.34 (b)): the arrivals the host takes, after `begin_frame`.
    pub taken: Vec<TripId>,
}

/// Where the vehicles put inside a frame come from: the live host, or a replay of what it
/// put for another step.
pub trait PutSource {
    /// The vehicles to put at put round `round` (frame time `t`).
    fn puts(&mut self, round: usize, t: f64, out: &mut Vec<VehicleImport>);
    /// The step's answers to them.
    fn results(&mut self, puts: &[VehicleImport], ok: &[bool], t: f64);
}

/// Replays a frame's put rounds (as recorded in a `FrameOut`).
pub struct Replay<'a>(pub &'a [(usize, Vec<VehicleImport>)]);

impl PutSource for Replay<'_> {
    fn puts(&mut self, round: usize, _t: f64, out: &mut Vec<VehicleImport>) {
        if let Some((_, p)) = self.0.iter().find(|(r, _)| *r == round) {
            out.extend_from_slice(p);
        }
    }
    fn results(&mut self, _: &[VehicleImport], _: &[bool], _: f64) {}
}

/// What one step gave back for a frame.
#[derive(Default, Clone, PartialEq)]
pub struct FrameOut {
    /// The put rounds that put anything: round, vehicles, the step's answers.
    pub put_log: Vec<(usize, Vec<VehicleImport>)>,
    pub put_ok: Vec<bool>,
    pub advanced: Vec<Advanced>,
    pub hb: Vec<Handback>,
    /// E19: the route hand-back of the frame (the step's own routes).
    pub route_hb: Vec<RouteHandback>,
    pub reports: Vec<Report>,
    pub demands: Vec<ApproachDemand>,
    /// Per tick of the frame (the phases driver only): red crossings and hard brakes.
    pub tick_red: Vec<u64>,
    pub tick_hard: Vec<u64>,
    /// Wall time of the step's own calls (the host's code not included), ns: the whole
    /// frame; `begin_frame`; the puts; the hand-back; per tick (the phases driver), decide,
    /// move and commit.
    pub step_ns: u64,
    pub begin_ns: u64,
    pub put_ns: u64,
    pub handback_ns: u64,
    pub phase_ns: Vec<[u64; 3]>,
    /// E20: the arrivals `arrival_taken` took.
    pub taken_ok: u64,
}

/// Runs one frame on a step. `gate(true)` / `gate(false)` are called around the step's own
/// calls, so that an allocation counter can watch the step alone.
pub fn run_frame<S: EmbeddedStep + TrafficStep>(
    step: &mut S,
    input: &FrameIn,
    drive: Drive,
    tick_us: u64,
    src: &mut dyn PutSource,
    out: &mut FrameOut,
    gate: &mut dyn FnMut(bool),
) {
    out.put_log.clear();
    out.put_ok.clear();
    out.advanced.clear();
    out.hb.clear();
    out.route_hb.clear();
    out.reports.clear();
    out.demands.clear();
    out.tick_red.clear();
    out.tick_hard.clear();
    out.phase_ns.clear();
    out.put_ns = 0;
    let ns = |t: Instant| t.elapsed().as_nanos() as u64;
    let t = Instant::now();
    gate(true);
    step.begin_frame(&input.lights, &input.routes);
    // E20: the arrivals reported in the last frame are taken now.
    out.taken_ok = 0;
    for &trip in &input.taken {
        out.taken_ok += u64::from(step.arrival_taken(trip));
    }
    gate(false);
    out.begin_ns = ns(t);
    let mut run_ns = 0u64;
    let mut buf = Vec::new();
    #[allow(clippy::too_many_arguments)]
    fn put_round<S: EmbeddedStep>(
        step: &mut S,
        src: &mut dyn PutSource,
        gate: &mut dyn FnMut(bool),
        buf: &mut Vec<VehicleImport>,
        round: usize,
        t: f64,
        out: &mut FrameOut,
    ) {
        buf.clear();
        src.puts(round, t, buf);
        if buf.is_empty() {
            return;
        }
        let k0 = out.put_ok.len();
        for p in buf.iter() {
            let t = Instant::now();
            gate(true);
            let r = step.put(p).is_ok();
            gate(false);
            out.put_ns += t.elapsed().as_nanos() as u64;
            out.put_ok.push(r);
        }
        src.results(buf, &out.put_ok[k0..], t);
        out.put_log.push((round, buf.clone()));
    }
    let t0 = input.t;
    let tick_s = tick_us as f64 / 1e6;
    match drive {
        Drive::Ticks => {
            put_round(step, src, gate, &mut buf, 0, t0, out);
            let t = Instant::now();
            gate(true);
            let a = step.advance(input.dt);
            gate(false);
            run_ns += ns(t);
            out.advanced.push(a);
        }
        Drive::Split(k) => {
            let k = k.max(1) as u64;
            let mut left = input.dt.0;
            for j in 0..k {
                let part = if j + 1 == k { left } else { input.dt.0 / k };
                let t = t0 + (input.dt.0 - left) as f64 / 1e6;
                left -= part;
                put_round(step, src, gate, &mut buf, j as usize, t, out);
                let t = Instant::now();
                gate(true);
                let a = step.advance(SimDuration(part));
                gate(false);
                run_ns += ns(t);
                out.advanced.push(a);
            }
        }
        Drive::Phases { each_tick, between } => {
            let c = step.clock();
            let n = (c.carry.0 + input.dt.0) / tick_us;
            gate(true);
            step.frame_ticks_left(n as u32);
            gate(false);
            let s0 = step.output().stats;
            let (mut red, mut hard) = (s0.red_crossings, s0.hard_brakes);
            for k in 0..n {
                let t = t0 + k as f64 * tick_s;
                let puts_now = each_tick || k == 0;
                if puts_now && !between {
                    put_round(step, src, gate, &mut buf, k as usize, t, out);
                }
                let t1 = Instant::now();
                gate(true);
                step.tick_decide();
                gate(false);
                let d = ns(t1);
                if puts_now && between {
                    put_round(step, src, gate, &mut buf, k as usize, t, out);
                }
                let t2 = Instant::now();
                gate(true);
                step.tick_move();
                gate(false);
                let m = ns(t2);
                let t3 = Instant::now();
                gate(true);
                step.tick_commit();
                gate(false);
                let c = ns(t3);
                out.phase_ns.push([d, m, c]);
                run_ns += d + m + c;
                let s = step.output().stats;
                out.tick_red.push(s.red_crossings - red);
                out.tick_hard.push(s.hard_brakes - hard);
                (red, hard) = (s.red_crossings, s.hard_brakes);
            }
            out.advanced.push(Advanced {
                ticks: n as u32,
                time: SimDuration(n * tick_us),
                now: step.clock().now,
                ..Advanced::default()
            });
        }
    }
    let t = Instant::now();
    // The hand-back fills the host's own list (its room is the host's): not counted, as
    // before E19. E19's route hand-back is counted (23.26): the step's own work there must
    // not allocate; the host gives its list room for one record per vehicle handed back.
    step.handback(&mut out.hb);
    out.route_hb.reserve(out.hb.len());
    gate(true);
    step.route_changes(&mut out.route_hb);
    gate(false);
    out.handback_ns = ns(t);
    out.step_ns = out.begin_ns + out.put_ns + run_ns + out.handback_ns;
    out.reports.extend_from_slice(step.reports());
    out.demands.extend_from_slice(step.demands());
}

/// A bit-exact digest of hand-back records.
pub fn hb_digest(hb: &[Handback]) -> u64 {
    let mut h = 0xcbf2_9ce4_8422_2325u64;
    let mut eat = |x: u64| {
        h ^= x;
        h = h.wrapping_mul(0x0100_0000_01b3);
    };
    for r in hb {
        eat(r.key.packed());
        eat(r.trip.0 as u64);
        match r.place {
            Place::Road {
                segment,
                direction,
                lane,
                offset_m,
            } => {
                eat(1);
                eat(segment as u64);
                eat(direction.index() as u64);
                eat(lane as u64);
                eat(offset_m.to_bits() as u64);
            }
            Place::Box {
                junction,
                turn,
                offset_m,
            } => {
                eat(2);
                eat(junction as u64);
                eat(turn as u64);
                eat(offset_m.to_bits() as u64);
            }
            _ => eat(3),
        }
        eat(r.speed_m_s.to_bits() as u64);
        eat(u64::from(r.released));
    }
    h
}

impl PutSource for EmbHost {
    fn puts(&mut self, _round: usize, t: f64, out: &mut Vec<VehicleImport>) {
        self.joins(t, out);
    }
    fn results(&mut self, puts: &[VehicleImport], ok: &[bool], t: f64) {
        self.put_results(puts, ok, t);
    }
}

/// Diagnostics of one exit curve: (lot lane, curve length, vehicles on it, the head's ready
/// time).
pub type ExitDiag = (u32, f32, usize, f64);

pub struct EmbHost {
    pub net: Net,
    day_trips: Vec<TripSpec>,
    index: HashMap<u32, u32>,
    pub created_s: Vec<f64>,
    seat_events: Vec<(f64, u32, u32)>,
    next_trip: usize,
    next_seat_event: usize,
    pub phase: Vec<TripPhase>,
    building: Vec<u32>,
    seat: Vec<u32>,
    target: Vec<u32>,
    stop: Vec<Option<Stop>>,
    /// Its entry curve's driving time (0 at a kerb), seconds.
    entry_s: Vec<f64>,
    retry_s: Vec<f64>,
    /// When it was put on the road, and when it was delivered (seconds).
    pub put_s: Vec<f64>,
    pub end_s: Vec<f64>,
    free: Vec<u32>,
    taken: Vec<u32>,
    /// Per building: trips queued with a seat.
    queue: Vec<VecDeque<u32>>,
    /// Per lot lane (exit curve): trips on it, when each was released onto it and when it
    /// reaches its end.
    on_exit: Vec<VecDeque<(u32, f64, f64)>>,
    last_release: Vec<f64>,
    tables: HashMap<u32, Vec<f32>>,
    /// Per trip: the node its cached route starts from (and whether past its stop there).
    route_key: Vec<(u32, bool)>,
    route_cache: Vec<Route>,
    /// Ladder rung 1 (`--replan`): the host plans anew a vehicle at rest (`Replan`).
    pub replan: Option<Replan>,
    /// The time, s from midnight, at which every signal's cycle starts with group 0 green
    /// (the embedded day's rung 2; 0: midnight, as before).
    pub cycle_origin_s: f64,
    /// Per trip: its re-planned path (nodes, from the node it was planned on to its target),
    /// followed while the vehicle is on it; empty: the free-flow table.
    replan_path: Vec<Vec<u32>>,
    sigs: Vec<Option<SigCycle>>,
    /// (junction, approach, group) of every signalled approach.
    sig_apps: Vec<(u32, u32, u8)>,
    release: ReleaseParams,
    lot_speed: f64,
    pub cancelled_no_seat: u64,
    pub cancelled_no_route: u64,
    pub refused_puts: u64,
    /// 18.11: per trip, its vehicle's key (slot and creation stamp; stamp 0: none). The
    /// host's slots are reused (last freed, first taken).
    vkey: Vec<VehicleKey>,
    vfree: Vec<u32>,
    vnext: u32,
    stamp: u32,
    /// Per node: the vehicles on its kerb lane as the host knows them (the last hand-back
    /// and the puts since): (front offset, speed, length, braking).
    kerb_occ: HashMap<u32, Vec<(f32, f32, f32, f32)>>,
    /// Lot launches held by the launch test of 18.12.
    pub lot_held: u64,
    /// E3a: the host launches nothing while this many of its vehicles are on the roads
    /// (`usize::MAX`: no cap); the vehicles on the roads now; launches held by the cap.
    pub road_cap: usize,
    pub on_road: usize,
    pub cap_held: u64,
    /// E19 (CONTRACT 23.32): the routes are the step's own: the host sends none after a
    /// vehicle's put (its stop does not change in this host), keeps the next segments the
    /// step hands back in its own record (`own_rec`, from the node `own_node`), and shifts
    /// the record itself at each change of segment.
    pub own_routes: bool,
    /// E19 (23.32 (h), 26.4): each seat group's road types (those of the first destination
    /// that has it; every type when none has it), built once.
    group_types: Vec<u64>,
    own_rec: Vec<Route>,
    own_node: Vec<u32>,
    /// E19, 23.32 (g): changes of segment seen at a frame's end: onto the record's first next
    /// segment; further along it (several segments in a frame); onto one the record did not
    /// name, and of those in a box.
    pub own_shift: u64,
    pub own_shift_far: u64,
    pub own_unnamed: u64,
    pub own_unnamed_box: u64,
    /// E20 (CONTRACT 23.34): the step holds its arrivals (`set_hold_arrivals`; the host's
    /// stops then reach 10 m before a lot's connector and 0 at a kerb): the host takes each
    /// one frame after its first report (`arrival_taken`), except, with `never_take_pct`,
    /// that share of trips (by trip), never taken. Without: the vehicle has left the step at
    /// its report (as before E20; every stop of the step's own reach).
    pub hold_arrivals: bool,
    pub never_take_pct: u32,
    /// E20 (a measure): every stop's reach, m, in place of the host's (10 / 0); `None`: the
    /// host's.
    pub reach_all: Option<f32>,
    /// E20: the arrivals reported and not yet taken, with the frames left until the host
    /// takes them.
    take_next: Vec<(TripId, u32)>,
    /// L2 (2026-12-08, a measure): the host takes each arrival `take_after` frames after its
    /// first report (1: the next frame, the default); with `take_tail` `(n, w)`, one arrival
    /// in `n` (by trip) only after `w` frames.
    pub take_after: u32,
    pub take_tail: Option<(u32, u32)>,
    /// L2 (2026-12-08, a measure of the live host's stops, 23.38): a stop of a seat group
    /// reached from either direction (15.5) is given in direction 0 of its segment, at the
    /// same place on the road (the offset's share of the kerb lane mirrored): 1, every such
    /// stop; 2, only when the trip's path from its start is longer than 12 segments (beyond
    /// the host's record). 0: the group's own direction (the default).
    pub stop_dir0: u8,
    /// CONTRACT 23.38 (e): every stop of a seat group the dataset marks as reached from
    /// either direction (15.5, `SeatGroup::either_direction`) is given with
    /// `either_direction` (lots' stops too, 23.38 (b)).
    pub stop_either: bool,
    /// Per seat group (`Net`'s order, the dataset's): marked as reached from either
    /// direction; per segment index: a marked group's segment.
    pub group_either: Vec<bool>,
    pub seg_marked: Vec<bool>,
    /// Stops so moved to direction 0.
    pub stops_dir0: u64,
    /// E20: the trips taken in the last frame, whose keys are freed at the next: a host
    /// still holds the vehicle's key in the frame it takes the arrival (its record of that
    /// frame's take-over names it).
    free_next: Vec<usize>,
    /// E20: arrivals given to `arrival_taken`; arrivals never taken (`never_take_pct`).
    pub arrivals_taken: u64,
    pub arrivals_untaken: u64,
    /// L2 (2026-12-08, a measure of the live host, CONTRACT 23.39 (a)): a share of the
    /// vehicles (per mille, by trip; one share for those put from a lot's exit, one for the
    /// others) is put
    /// with no stop and the first `DELAY_STUB` segments of its route, and given its stop
    /// `frames` frames after its put by a route update (`set_route`): the stop and the host's
    /// route from where the vehicle stands, its first `DELAY_STUB` segments. `None`: every
    /// stop given at the put (the default).
    pub delayed_stop: Option<DelayedStop>,
    /// Per trip: its last put was without its stop; the node it was put on.
    delayed_put: Vec<bool>,
    delayed_node: Vec<u32>,
    /// The vehicles put without their stop, with the frames left until it is given.
    delayed: Vec<(TripId, u32)>,
    /// Vehicles put without their stop; stops given later; of those, given again a frame
    /// later because the vehicle had no place in the last hand-back.
    pub delayed_puts: u64,
    pub delayed_given: u64,
    pub delayed_late: u64,
    /// L2: the vehicles reported `RouteEnded`: per trip in a run of reports in consecutive
    /// frames, its first and last report (s); the trips ever reported; the most in one frame;
    /// the longest run (s, first to last report); this frame's.
    re_run: HashMap<u32, (f64, f64)>,
    /// L2 (2026-12-08, a measure of the live host, CONTRACT 23.39 (c)): a stop given with
    /// `either_direction` is named again by the host in the direction the step's route
    /// hand-back ends in, when that is the other one, at the point abreast (the offset's share
    /// of the kerb lane mirrored), in the host's next route update; the trips so due; stops
    /// so named again, and of them those of a trip whose arrival the host had (held, not yet
    /// taken or taken in the same frame).
    pub flip_either: bool,
    flip_next: Vec<usize>,
    /// L2 (2026-12-08, a measure of the live host's lots): a vehicle whose arrival at a lot's
    /// stop the host takes is put back at once where it stood, at rest, host-moved (23.5), for
    /// `lot_in_frames` frames, then taken off (its key held meanwhile); 0: it leaves at the
    /// take (the default, the host's own program). Taken this frame (trip index, place).
    pub lot_in_frames: u32,
    obst_new: Vec<(usize, Place)>,
    /// The vehicles the host moves itself on the lanes: (trip index, frames left, place,
    /// speed).
    obst: Vec<(usize, u32, Place, f32)>,
    /// L2 (2026-12-08, the host completing an arrival): every arrival reported in a frame is
    /// taken off after that frame and put back at once where the hand-back has it, host-moved
    /// (23.5), for `arr_moved_frames` frames, then taken off (its key held meanwhile; the
    /// host's take does not take it again); at rest, or with `arr_moved_speed` at the speed
    /// the hand-back gives (the mock does not move it: it keeps its place with that speed).
    /// 0: none (the default).
    pub arr_moved_frames: u32,
    /// L2 (the mock against its recording): per trip, the node (segment direction) of its
    /// recorded last place (`NONE`: none, or not given); the seat chosen there first when it
    /// can be (`choose_seats`). Choices made there, and those that fell back to the usual
    /// choice.
    pub rec_last: Vec<u32>,
    pub rec_hit: u64,
    pub rec_miss: u64,
    pub rec_full: u64,
    /// L2: `rec_last` only where a group there has a free seat (else the usual choice).
    pub rec_free_only: bool,
    /// L2 (the recorded path as the host's route): per trip, the nodes of its recorded path
    /// (gaps filled by the fewest segments; empty: none). Such a vehicle is put with no stop
    /// and the path from where it is as its route, `MAX_NEXT` segments at a time, refilled
    /// as it advances; its stop is given when it is `rec_near` segments or fewer from the
    /// path's end, or when it leaves the path. Per trip: the stop withheld now; its place in
    /// the path.
    pub rec_path: Vec<Vec<u32>>,
    pub rec_near: usize,
    rec_on: Vec<bool>,
    rec_pos: Vec<u32>,
    /// Put on their path; put off it (the usual route); stops given near the end; given on
    /// leaving the path; route refills.
    pub rec_path_puts: u64,
    pub rec_path_missed: u64,
    pub rec_path_given: u64,
    pub rec_path_left: u64,
    pub rec_path_refills: u64,
    pub arr_moved_speed: bool,
    arr_new: Vec<TripId>,
    arr_held: Vec<u32>,
    /// L2: arrivals so put (and refused: not in the hand-back, put or `set_host_moved`
    /// failed).
    pub arr_moved_put: u64,
    pub arr_moved_refused: u64,
    /// L2: a share of the vehicles put from a lot's exit (per mille, by trip) is held at its
    /// join point, at rest and host-moved, for a time drawn by trip, then put again there:
    /// `(per mille, a, b, c)`, with `c` 0 uniformly between `a` and `b` s, else from a
    /// log-normal law of median `a` s and 90th percentile `b` s, cut at `c` s. `None`: none
    /// held (the default).
    pub lot_out: Option<(u32, f64, f64, f64)>,
    /// L2: with `c` above 0, the law's quantiles at even steps (the bench computes them).
    pub lot_out_q: Vec<f64>,
    /// L2 (the host's own program and its fixed adapter): a held pull-out waits off the road,
    /// in its lot (its launch is later by the hold, the lot lane's queue behind it waits),
    /// and then joins as an ordinary launch; no vehicle stands on the lane for it. Per trip:
    /// its hold was drawn; launches so held, and their seconds summed.
    pub lot_out_off: bool,
    /// L2 (the host's fixed adapter, its three steps): a lot's vehicle is launched after a
    /// frame's last advance (`lot_joins`), when the lane is clear ahead of its join point and
    /// upstream (the launch test of 18.12: a vehicle behind blocks if it could not stop before
    /// the point), from the frame's own hand-back; it is put there at rest, host-moved, for
    /// `lot_join_frames` frames (it drives its pull-out curve), then put again as an ordinary
    /// vehicle at the lot's speed. 0: the launch as before (the default).
    pub lot_join_frames: u32,
    /// L2: the speed the launched vehicle is given to the step at, m/s, while host-moved at
    /// its join point (0: at rest, as the live host gives it).
    pub lot_join_speed: f32,
    /// L2: the launch of `lot_joins` given to the step as an ordinary vehicle (not entering,
    /// not host-moved) at `lot_join_speed`, in the frame its gap test passes.
    pub lot_join_moving: bool,
    joining_after: bool,
    /// L2 (CONTRACT 23.40 (e)): the host takes a reported arrival only under the live
    /// host's conditions (`take_ok`), and otherwise leaves the vehicle with the step and
    /// tries again at the next frame; the trip is delivered when it is taken. Per trip: its
    /// last report's time (s, the step's clock); reported and waiting; refusals by reason
    /// (not on its stop's segment and direction or past it; too far or a leader in the gap;
    /// a kerb stop at rest more than 4 m short; a lot's stop from an inner lane; no place in
    /// the hand-back), summed over frames.
    pub take_live: bool,
    /// L2: with `take_live`, the condition as first given (wrongly): a lot's stop only from
    /// the kerb lane. Off: any lane, abreast (19.1), as the host's side corrected it.
    pub take_live_kerb_lane: bool,
    /// L2: with `take_live`, the conditions as first read (misread): the distance from the
    /// vehicle's position (not its front), and a vehicle more than 1.5 m past the point
    /// refused. Off: the host's measure (`take_ok`).
    pub take_live_past_refused: bool,
    arr_at: Vec<f64>,
    arr_wait: Vec<bool>,
    /// Refusals by reason, in frames: 0 on another segment (or past, misread); 1 too far or
    /// a vehicle in the gap; 2 a kerb stop at rest more than 4 m short; 3 a lot's stop from
    /// an inner lane (`take_live_kerb_lane`); 4 in a junction's box; 5 no place (not in the
    /// hand-back, or in a lot).
    pub take_refused: [u64; 6],
    /// Per trip: the frames its arrival was refused, and the last reason; the most frames
    /// any taken arrival waited, and the arrivals taken after three or more refusals.
    arr_tries: Vec<u32>,
    arr_why: Vec<u8>,
    pub take_tries_max: u32,
    pub take_late3: u64,
    out_waited: Vec<bool>,
    pub lot_wait_n: u64,
    pub lot_wait_s: f64,
    held_new: Vec<(VehicleImport, u32)>,
    held: Vec<(VehicleImport, u32)>,
    /// L2: obstacles put (and refused: put or `set_host_moved` failed); pull-outs held (and
    /// refused), and the frames they were held in all.
    pub lot_in_put: u64,
    pub lot_in_refused: u64,
    pub lot_out_held: u64,
    pub lot_out_refused: u64,
    pub lot_out_frames: u64,
    /// L2: frames seen by `lot_obstacles` (for the pull-outs held at once, on the mean).
    pub lot_frames: u64,
    pub flips: u64,
    pub flips_held: u64,
    re_frame: Vec<u32>,
    pub re_trips: std::collections::HashSet<u32>,
    /// L2: `RouteEnded` reports summed over the frames (one a frame while it stands).
    pub re_reports: u64,
    pub re_most: usize,
    pub re_longest_s: f64,
}

/// `--delayed-stop P,H[,lots|kind]` (see `EmbHost::delayed_stop`): per mille of the vehicles
/// put from a lot's exit, and of the others. `frames` 0 (`first-junction`): the stop is given
/// in the frame after the vehicle's first hand-back in a box or off the node it was put on
/// (its front entered its first junction), the live host's rule.
#[derive(Clone, Copy, Debug)]
pub struct DelayedStop {
    pub lot_per_mille: u32,
    pub per_mille: u32,
    pub frames: u32,
}

/// The live host's route for a vehicle put without its stop: its first segments.
pub const DELAY_STUB: usize = 12;

fn dir_of(node: u32) -> Direction {
    if node.is_multiple_of(2) {
        Direction::AToB
    } else {
        Direction::BToA
    }
}

impl EmbHost {
    pub fn new(network: &Network, day: HostDay) -> Self {
        let net = Net::build(
            network,
            &NetParams {
                lots: true,
                ..NetParams::default()
            },
        );
        let n = day.trips.len();
        let groups = net.group_node.len();
        let mut group_types = vec![u64::MAX; groups];
        let mut seen = vec![false; groups];
        for d in 0..net.dest_offsets.len().saturating_sub(1) {
            let m = net.dest_mask.get(d).copied().unwrap_or(u64::MAX);
            for &g in
                &net.dest_groups[net.dest_offsets[d] as usize..net.dest_offsets[d + 1] as usize]
            {
                if let Some(x) = seen.get_mut(g as usize).filter(|x| !**x) {
                    *x = true;
                    group_types[g as usize] = m;
                }
            }
        }
        let mut free = day.initial_free.clone();
        free.resize(groups, 0);
        let mut sigs = Vec::new();
        let mut sig_apps = Vec::new();
        for (j, jn) in network.junctions.iter().enumerate() {
            sigs.push(jn.signal.map(|h| SigCycle {
                green: [0, 1].map(|g| h[g].green_s.map_or(30.0, |x| x as f64).max(1.0)),
                yellow: [0, 1].map(|g| h[g].yellow_s.map_or(4.0, |x| x as f64).max(0.0)),
            }));
            if jn.signal.is_none() {
                continue;
            }
            for (a, ap) in jn.approaches.iter().enumerate() {
                if let Some(g) = ap.signal_group {
                    sig_apps.push((j as u32, a as u32, g.min(1)));
                }
            }
        }
        let building = day
            .trips
            .iter()
            .map(|t| net.building_index(t.origin.0))
            .collect();
        let index = day
            .trips
            .iter()
            .enumerate()
            .map(|(k, t)| (t.trip.0, k as u32))
            .collect();
        let mut seg_marked = vec![false; net.segment_ids.len()];
        for g in network.seat_groups.iter().filter(|g| g.either_direction) {
            if let Some(k) = net
                .segment_ids
                .iter()
                .position(|&id| id == g.curb.segment.0)
            {
                seg_marked[k] = true;
            }
        }
        EmbHost {
            index,
            building,
            created_s: day.created_s,
            seat_events: day.seat_events,
            next_trip: 0,
            next_seat_event: 0,
            phase: vec![TripPhase::NotYet; n],
            seat: vec![NONE; n],
            target: vec![NONE; n],
            stop: vec![None; n],
            entry_s: vec![0.0; n],
            retry_s: vec![0.0; n],
            put_s: vec![f64::NAN; n],
            end_s: vec![f64::NAN; n],
            taken: vec![0; groups],
            free,
            queue: vec![VecDeque::new(); net.building_node.len()],
            on_exit: vec![VecDeque::new(); net.lot_lanes.len()],
            last_release: vec![f64::NEG_INFINITY; net.lot_lanes.len()],
            tables: HashMap::new(),
            route_key: vec![(NONE, false); n],
            route_cache: vec![Route::default(); n],
            replan: None,
            cycle_origin_s: 0.0,
            replan_path: vec![Vec::new(); n],
            sigs,
            sig_apps,
            release: ReleaseParams::default(),
            lot_speed: NetParams::default().lot_speed_m_s as f64,
            cancelled_no_seat: 0,
            cancelled_no_route: 0,
            refused_puts: 0,
            vkey: vec![VehicleKey::default(); n],
            vfree: Vec::new(),
            vnext: 0,
            stamp: 0,
            kerb_occ: HashMap::new(),
            lot_held: 0,
            road_cap: usize::MAX,
            on_road: 0,
            cap_held: 0,
            own_routes: false,
            group_types,
            own_rec: vec![Route::default(); n],
            own_node: vec![NONE; n],
            own_shift: 0,
            own_shift_far: 0,
            own_unnamed: 0,
            own_unnamed_box: 0,
            hold_arrivals: true,
            never_take_pct: 0,
            reach_all: None,
            take_next: Vec::new(),
            take_after: 1,
            take_tail: None,
            stop_dir0: 0,
            stop_either: false,
            group_either: network
                .seat_groups
                .iter()
                .map(|g| g.either_direction)
                .collect(),
            seg_marked,
            stops_dir0: 0,
            free_next: Vec::new(),
            arrivals_taken: 0,
            arrivals_untaken: 0,
            delayed_stop: None,
            delayed_put: vec![false; n],
            delayed_node: vec![NONE; n],
            delayed: Vec::new(),
            delayed_puts: 0,
            delayed_given: 0,
            delayed_late: 0,
            re_run: HashMap::new(),
            flip_either: false,
            flip_next: Vec::new(),
            lot_in_frames: 0,
            obst_new: Vec::new(),
            obst: Vec::new(),
            arr_moved_frames: 0,
            rec_last: Vec::new(),
            rec_hit: 0,
            rec_miss: 0,
            rec_full: 0,
            rec_free_only: false,
            rec_path: Vec::new(),
            rec_near: 3,
            rec_on: vec![false; n],
            rec_pos: vec![0; n],
            rec_path_puts: 0,
            rec_path_missed: 0,
            rec_path_given: 0,
            rec_path_left: 0,
            rec_path_refills: 0,
            arr_moved_speed: false,
            arr_new: Vec::new(),
            arr_held: Vec::new(),
            arr_moved_put: 0,
            arr_moved_refused: 0,
            lot_out: None,
            held_new: Vec::new(),
            held: Vec::new(),
            lot_in_put: 0,
            lot_in_refused: 0,
            lot_out_held: 0,
            lot_out_refused: 0,
            lot_out_frames: 0,
            lot_frames: 0,
            lot_out_q: Vec::new(),
            lot_out_off: false,
            lot_join_frames: 0,
            lot_join_speed: 0.0,
            lot_join_moving: false,
            joining_after: false,
            take_live: false,
            take_live_kerb_lane: false,
            arr_at: vec![0.0; n],
            arr_tries: vec![0; n],
            arr_why: vec![0; n],
            arr_wait: vec![false; n],
            take_refused: [0; 6],
            take_live_past_refused: false,
            take_tries_max: 0,
            take_late3: 0,
            out_waited: vec![false; n],
            lot_wait_n: 0,
            lot_wait_s: 0.0,
            flips: 0,
            flips_held: 0,
            re_frame: Vec::new(),
            re_trips: Default::default(),
            re_reports: 0,
            re_most: 0,
            re_longest_s: 0.0,
            day_trips: day.trips,
            net,
        }
    }

    /// Replaces every recorded green duration (a check of the fixed cycle's effect).
    pub fn set_green(&mut self, green_s: f64) {
        for c in self.sigs.iter_mut().flatten() {
            c.green = [green_s; 2];
        }
    }

    pub fn trips(&self) -> &[TripSpec] {
        &self.day_trips
    }

    pub fn index_of(&self, t: TripId) -> usize {
        self.index[&t.0] as usize
    }

    /// The stop the host gave a trip (`None`: none yet).
    pub fn stop_for(&self, t: TripId) -> Option<Stop> {
        self.stop[self.index_of(t)]
    }

    /// The host's record of a trip's route (with the step's own routes, as the step last
    /// handed it back, shifted to the segment the vehicle is on).
    pub fn record_of(&self, t: TripId) -> Route {
        self.own_rec[self.index_of(t)]
    }

    /// CONTRACT 12.10: the lane lengths as this host computes them (here its own build of
    /// the geometry, the same as the step's).
    pub fn lane_lengths(&self) -> LaneLengths {
        let mut l = LaneLengths::default();
        let net = &self.net;
        for node in 0..net.node_lanes.len() as u32 {
            for k in 0..net.node_lanes[node as usize] {
                let lane = net.lane_of(node, k);
                l.roads.push(RoadLaneLength {
                    segment: net.node_segment[node as usize],
                    direction: dir_of(node),
                    lane: k,
                    length_m: net.lanes[lane as usize].length,
                });
            }
        }
        for m in &net.movements {
            l.turns.push(TurnLength {
                junction: m.junction,
                turn: m.turn,
                length_m: net.lanes[m.lane as usize].length,
            });
        }
        l
    }

    /// Seconds from the start of each node to the start of node `target` (free flow).
    fn ensure_table(&mut self, target: u32) {
        if self.tables.contains_key(&target) {
            return;
        }
        let g = self.net.graph();
        let mut d = vec![f32::INFINITY; g.node_count()];
        let mut heap = BinaryHeap::new();
        d[target as usize] = 0.0;
        heap.push(Reverse((0u32, target)));
        while let Some(Reverse((bits, u))) = heap.pop() {
            let du = f32::from_bits(bits);
            if du > d[u as usize] {
                continue;
            }
            for &e in g.in_edge_list(u) {
                let w = g.edge_from[e as usize];
                let nd = du + free_edge_s(&g, e as usize);
                if nd < d[w as usize] {
                    d[w as usize] = nd;
                    heap.push(Reverse((nd.to_bits(), w)));
                }
            }
        }
        self.tables.insert(target, d);
    }

    /// The node a trip starts on: its building's first exit's road, or its kerb.
    fn start_node(&self, b: u32) -> u32 {
        if b == NONE {
            return NONE;
        }
        match self.net.exits_of(b).first() {
            Some(&e) => self.net.lot_lanes[e as usize].join_node,
            None => self.net.building_node[b as usize],
        }
    }

    /// The stop of seat group `g` (its lot's entry connector, or its kerb) and the entry
    /// curve's driving time.
    fn stop_of(&self, g: u32) -> (Stop, f64) {
        let e = self.net.group_entry[g as usize];
        let (node, off, entry) = if e != NONE {
            let ll = self.net.lot_lanes[e as usize];
            let len = self.net.lanes[ll.lane as usize].length as f64;
            (ll.join_node, ll.join_off, len / self.lot_speed)
        } else {
            (
                self.net.group_node[g as usize],
                self.net.group_offset[g as usize],
                0.0,
            )
        };
        // E20 (CONTRACT 23.34): the host's reach: 10 m before a lot's connector, 0 at a kerb.
        let reach_before_m = if !self.hold_arrivals {
            STOP_REACH_PRESENT
        } else if let Some(r) = self.reach_all {
            r
        } else if e != NONE {
            10.0
        } else {
            0.0
        };
        // E19 (CONTRACT 23.32 (h), 26.4): the road types of the destination the group is of
        // (the first that has it; every type when it has none).
        let road_types = self
            .group_types
            .get(g as usize)
            .copied()
            .unwrap_or(u64::MAX);
        (
            Stop {
                segment: self.net.node_segment[node as usize],
                direction: dir_of(node),
                offset_m: off,
                road_types,
                reach_before_m,
                either_direction: false,
            },
            entry,
        )
    }

    /// Trips created and seats changed up to `t`.
    pub fn inputs_until(&mut self, t: f64) {
        while self.next_trip < self.day_trips.len() && self.created_s[self.next_trip] <= t {
            let k = self.next_trip;
            self.phase[k] = TripPhase::NoSeat;
            self.retry_s[k] = self.created_s[k];
            self.next_trip += 1;
        }
        while self.next_seat_event < self.seat_events.len()
            && self.seat_events[self.next_seat_event].0 <= t
        {
            let (_, g, n) = self.seat_events[self.next_seat_event];
            if let Some(f) = self.free.get_mut(g as usize) {
                *f = n;
            }
            self.next_seat_event += 1;
        }
    }

    /// Seat choices for the trips waiting without a seat, in trip order.
    pub fn choose_seats(&mut self, t: f64) {
        for k in 0..self.next_trip {
            if self.phase[k] != TripPhase::NoSeat || self.retry_s[k] > t {
                continue;
            }
            let spec = self.day_trips[k];
            let b = self.building[k];
            let start = self.start_node(b);
            if start == NONE {
                self.phase[k] = TripPhase::Cancelled;
                self.cancelled_no_route += 1;
                continue;
            }
            let mut pick: Option<(u32, f32, u32)> = None;
            let mut any_reachable = false;
            // L2 (`rec_last`): the recorded last segment direction first: a free seat group
            // of its candidates there (the first id that has one; the nearest by time).
            let want = self.rec_last.get(k).copied().unwrap_or(NONE);
            let mut pick_rec: Option<(u32, (bool, f32), u32)> = None;
            if want != NONE {
                for cand in spec.candidates.iter().take(spec.candidate_count as usize) {
                    let d = self.net.dest_index(cand.0);
                    if d == NONE {
                        continue;
                    }
                    let (a, z) = (
                        self.net.dest_offsets[d as usize] as usize,
                        self.net.dest_offsets[d as usize + 1] as usize,
                    );
                    for gi in a..z {
                        let g = self.net.dest_groups[gi];
                        if self.net.group_building[g as usize] == b {
                            continue;
                        }
                        let (st, _) = self.stop_of(g);
                        let node = Net::node_of(st.segment as usize, st.direction);
                        let either = self.group_either.get(g as usize).copied().unwrap_or(false);
                        if node != want && !(either && node / 2 == want / 2) {
                            continue;
                        }
                        self.ensure_table(node);
                        let time = self.tables[&node][start as usize];
                        if !time.is_finite() {
                            continue;
                        }
                        any_reachable = true;
                        // A free group first; a full one there rather than another place.
                        let full = self.taken[g as usize] >= self.free[g as usize];
                        if full && self.rec_free_only {
                            continue;
                        }
                        let key = (full, time);
                        if pick_rec.is_none_or(|(_, bk, _)| key < bk) {
                            pick_rec = Some((g, key, d));
                        }
                    }
                    if pick_rec.is_some() {
                        break;
                    }
                }
                if let Some((g, (full, time), d)) = pick_rec {
                    pick = Some((g, time, d));
                    self.rec_full += u64::from(full);
                }
                if pick.is_some() {
                    self.rec_hit += 1;
                } else {
                    self.rec_miss += 1;
                }
            }
            let usual = if pick.is_some() {
                0
            } else {
                spec.candidate_count as usize
            };
            for cand in spec.candidates.iter().take(usual) {
                let d = self.net.dest_index(cand.0);
                if d == NONE {
                    continue;
                }
                let (a, z) = (
                    self.net.dest_offsets[d as usize] as usize,
                    self.net.dest_offsets[d as usize + 1] as usize,
                );
                for gi in a..z {
                    let g = self.net.dest_groups[gi];
                    if self.net.group_building[g as usize] == b {
                        continue;
                    }
                    let (st, _) = self.stop_of(g);
                    let node = Net::node_of(st.segment as usize, st.direction);
                    self.ensure_table(node);
                    let time = self.tables[&node][start as usize];
                    if !time.is_finite() {
                        continue;
                    }
                    any_reachable = true;
                    if self.taken[g as usize] >= self.free[g as usize] {
                        continue;
                    }
                    if pick.is_none_or(|(_, bt, _)| time < bt) {
                        pick = Some((g, time, d));
                    }
                }
                if pick.is_some() {
                    break;
                }
            }
            match pick {
                Some((g, _, d)) => {
                    self.taken[g as usize] += 1;
                    self.seat[k] = g;
                    let (mut st, entry) = self.stop_of(g);
                    // E19 (23.32 (h), 26.4): the road types of the id the trip goes to.
                    st.road_types = self
                        .net
                        .dest_mask
                        .get(d as usize)
                        .copied()
                        .unwrap_or(u64::MAX);
                    st.either_direction = self.stop_either
                        && self.group_either.get(g as usize).copied().unwrap_or(false);
                    if self.stop_dir0 > 0
                        && st.direction == Direction::BToA
                        && self.net.group_node2[g as usize] != NONE
                    {
                        let n1 = Net::node_of(st.segment as usize, Direction::BToA);
                        let far = self.stop_dir0 == 1
                            || self.table_path(n1, start, MAX_NEXT + 2).len() > MAX_NEXT + 1;
                        if far {
                            let n0 = Net::node_of(st.segment as usize, Direction::AToB);
                            let kerb = |n: u32| {
                                let l = self.net.lane_of(n, self.net.node_lanes[n as usize] - 1);
                                self.net.lanes[l as usize].length
                            };
                            let (l1, l0) = (kerb(n1), kerb(n0));
                            st.offset_m = ((1.0 - st.offset_m / l1.max(1e-3)) * l0).clamp(0.0, l0);
                            st.direction = Direction::AToB;
                            self.stops_dir0 += 1;
                        }
                    }
                    self.stop[k] = Some(st);
                    self.entry_s[k] = entry;
                    self.target[k] = Net::node_of(st.segment as usize, st.direction);
                    self.phase[k] = TripPhase::Queued;
                    self.queue[b as usize].push_back(k as u32);
                }
                None if !any_reachable => {
                    self.phase[k] = TripPhase::Cancelled;
                    self.cancelled_no_route += 1;
                }
                None if t - self.created_s[k] > 3600.0 => {
                    self.phase[k] = TripPhase::Cancelled;
                    self.cancelled_no_seat += 1;
                }
                None => self.retry_s[k] = t + 60.0,
            }
        }
    }

    /// The full mode's release rule onto the exit curves, over the frame `[t, t + dt)`.
    pub fn release(&mut self, t: f64, dt: f64) {
        for b in 0..self.queue.len() {
            if self.queue[b].is_empty() {
                continue;
            }
            let exits = self.net.exits_of(b as u32);
            if exits.is_empty() {
                continue; // a kerb: its queue's head is offered by `joins`
            }
            let exits: Vec<u32> = exits.to_vec();
            let mut tr = t;
            while let Some(&k) = self.queue[b].front() {
                let len = self.day_trips[k as usize].vehicle.length_m;
                let views: Vec<ExitView> = exits
                    .iter()
                    .map(|&e| {
                        // As the full mode: unbounded if empty, else to the rear of the last
                        // one on it (driven at the lot speed, queued behind those ahead).
                        let ll = self.net.lot_lanes[e as usize];
                        let cl = self.net.lanes[ll.lane as usize].length as f64;
                        let q = &self.on_exit[e as usize];
                        let mut free = f64::INFINITY;
                        let mut ahead = 0.0;
                        for &(x, rel, _) in q {
                            let len = self.day_trips[x as usize].vehicle.length_m as f64;
                            let s = ((tr - rel) * self.lot_speed).min(cl - ahead).max(0.0);
                            free = free.min(s - len);
                            ahead += len + self.release.start_gap_m as f64;
                        }
                        ExitView {
                            on_curve: q.len() as u16,
                            start_free_m: free as f32,
                            since_release_s: (tr - self.last_release[e as usize]) as f32,
                        }
                    })
                    .collect();
                match choose_exit(&self.release, &views, len) {
                    Ok(x) => {
                        let e = exits[x] as usize;
                        let ll = self.net.lot_lanes[e];
                        let cl = self.net.lanes[ll.lane as usize].length as f64;
                        self.queue[b].pop_front();
                        self.last_release[e] = tr;
                        // On the curve in order, each no earlier than the one ahead.
                        let ahead = self.on_exit[e].back().map_or(f64::MIN, |&(_, _, r)| r);
                        let ready = (tr + cl / self.lot_speed).max(ahead + 1.0);
                        self.on_exit[e].push_back((k, tr, ready));
                        self.phase[k as usize] = TripPhase::OnExit;
                    }
                    Err(traffic_contract::Hold::Release) => {
                        tr += self.release.headway_s as f64;
                        if tr >= t + dt {
                            break;
                        }
                    }
                    Err(_) => break,
                }
            }
        }
    }

    /// The vehicles to put on the road at frame time `t`: the head of each exit curve that
    /// has reached its end, and the queue's head of each kerb building.
    pub fn joins(&mut self, t: f64, out: &mut Vec<VehicleImport>) {
        let room = self.road_cap.saturating_sub(self.on_road);
        let lots = (self.lot_join_frames == 0 && !self.lot_join_moving) || self.joining_after;
        for e in 0..self.on_exit.len() {
            if !lots {
                break;
            }
            if let Some(&(k, _, ready)) = self.on_exit[e].front() {
                if ready <= t && self.lot_out_off && !self.out_waited[k as usize] {
                    // Held off the road: the launch comes later by the hold.
                    self.out_waited[k as usize] = true;
                    if let Some(secs) = self.hold_of(self.day_trips[k as usize].trip) {
                        if let Some(f) = self.on_exit[e].front_mut() {
                            f.2 = ready + secs;
                        }
                        self.lot_wait_n += 1;
                        self.lot_wait_s += secs;
                        continue;
                    }
                }
                if ready <= t {
                    if out.len() >= room {
                        self.cap_held += 1;
                        continue;
                    }
                    let ll = self.net.lot_lanes[e];
                    let r = self.import_at(k, ll.join_node, ll.join_off, true);
                    if self.lot_room(&r) {
                        out.push(r);
                    } else {
                        self.lot_held += 1;
                    }
                }
            }
        }
        for b in 0..self.queue.len() {
            if self.joining_after {
                break;
            }
            if !self.net.exits_of(b as u32).is_empty() {
                continue;
            }
            if let Some(&k) = self.queue[b].front() {
                if out.len() >= room {
                    self.cap_held += 1;
                    continue;
                }
                let (node, off) = (self.net.building_node[b], self.net.building_offset[b]);
                let r = self.import_at(k, node, off, false);
                out.push(r);
            }
        }
    }

    /// CONTRACT 18.12, the host's launch from a lot: room only ahead of the join point (the
    /// vehicle, a gap of 2 m and 10 m clear of every vehicle); a vehicle upstream blocks
    /// only if its stopping distance reaches the point. Nothing behind is tested.
    fn lot_room(&self, r: &VehicleImport) -> bool {
        let Place::Road {
            segment,
            direction,
            offset_m: off,
            ..
        } = r.place
        else {
            return true;
        };
        let Some(occ) = self
            .kerb_occ
            .get(&Net::node_of(segment as usize, direction))
        else {
            return true;
        };
        let len = r.vehicle.length_m;
        let (lo, hi) = (off - len, off + 2.0 + 10.0);
        occ.iter().all(|&(s, v, l, b)| {
            if s - l < hi && s > lo {
                return false;
            }
            s > lo || v * v / (2.0 * b.max(1e-3)) < lo - s
        })
    }

    fn import_at(&mut self, k: u32, node: u32, off: f32, from_lot: bool) -> VehicleImport {
        let spec = self.day_trips[k as usize];
        let lanes = self.net.node_lanes[node as usize];
        let lane = self.net.lane_of(node, lanes - 1);
        let ll = self.net.lanes[lane as usize].length;
        let off = off.max(spec.vehicle.length_m + 1.1).min(ll);
        let mut route = self.route_from(k, node, off, false);
        let ku = k as usize;
        // L2 (`delayed_stop`): put without its stop, with the first segments of its route.
        self.delayed_put[ku] = self.delayed_stop.is_some_and(|d| {
            let share = if from_lot {
                d.lot_per_mille
            } else {
                d.per_mille
            };
            // A stop on the segment it is put on (no junction before it): given at the put.
            route.len > 0 && (spec.trip.0.wrapping_mul(3_266_489_917) >> 9) % 1000 < share
        });
        if self.delayed_put[ku] {
            route.stop = None;
            route.len = route.len.min(DELAY_STUB as u8);
        }
        self.rec_on[ku] = false;
        if self.rec_path.get(ku).is_some_and(|x| !x.is_empty()) {
            let at = self.rec_path[ku]
                .iter()
                .position(|&n| n == node)
                .or_else(|| self.rec_connect(ku, node));
            match at {
                Some(p) if self.rec_path[ku].len() - 1 - p > self.rec_near => {
                    self.delayed_put[ku] = false;
                    self.rec_on[ku] = true;
                    self.rec_pos[ku] = p as u32;
                    route = self.rec_route(ku, p);
                    self.rec_path_puts += 1;
                }
                _ => self.rec_path_missed += 1,
            }
        }
        if self.own_routes {
            // E19: the route given is the step's start; the record starts from it.
            self.own_rec[ku] = route;
            self.own_node[ku] = node;
        }
        if self.vkey[ku].stamp == 0 {
            let slot = self.vfree.pop().unwrap_or_else(|| {
                self.vnext += 1;
                self.vnext - 1
            });
            self.stamp += 1;
            self.vkey[ku] = VehicleKey {
                slot,
                stamp: self.stamp,
            };
        }
        VehicleImport {
            key: self.vkey[ku],
            trip: spec.trip,
            vehicle: spec.vehicle,
            place: Place::Road {
                segment: self.net.node_segment[node as usize],
                direction: dir_of(node),
                lane: lanes - 1,
                offset_m: off,
            },
            speed_m_s: 0.0,
            route,
            entering: true,
        }
    }

    /// The step took or refused the vehicles put at frame time `t`.
    pub fn put_results(&mut self, puts: &[VehicleImport], ok: &[bool], t: f64) {
        for (p, &ok) in puts.iter().zip(ok) {
            if !ok {
                self.refused_puts += 1;
                continue;
            }
            let k = self.index_of(p.trip);
            if self.phase[k] == TripPhase::OnExit
                && !self.lot_out_off
                && self.lot_join_frames == 0
                && !self.lot_join_moving
            {
                if let Some(secs) = self.hold_of(p.trip) {
                    let frames = (secs / 8.0).ceil().max(1.0) as u32;
                    self.held_new.push((*p, frames));
                }
            }
            if let (true, Some(d)) = (self.delayed_put[k], self.delayed_stop) {
                if let Place::Road {
                    segment, direction, ..
                } = p.place
                {
                    self.delayed_node[k] = Net::node_of(segment as usize, direction);
                }
                self.delayed.push((p.trip, d.frames.max(1)));
                self.delayed_puts += 1;
            }
            // `TRACE_PUTS=trip,trip,...`: the place the host gives a traced trip (bench).
            static TRACE: std::sync::OnceLock<Vec<u32>> = std::sync::OnceLock::new();
            let traced = TRACE.get_or_init(|| {
                std::env::var("TRACE_PUTS")
                    .map(|x| x.split(',').filter_map(|y| y.parse().ok()).collect())
                    .unwrap_or_default()
            });
            if traced.contains(&p.trip.0) {
                let from = if self.phase[k] == TripPhase::OnExit {
                    let e = self
                        .on_exit
                        .iter()
                        .position(|q| q.front().is_some_and(|&(x, _, _)| x as usize == k));
                    match e {
                        Some(e) => {
                            let ll = self.net.lot_lanes[e];
                            format!(
                                "a lot's exit curve (lot lane {e}, join node {} at {:.2} m)",
                                ll.join_node, ll.join_off
                            )
                        }
                        None => "a lot's exit curve (not found)".to_string(),
                    }
                } else {
                    let b = self.building[k] as usize;
                    format!(
                        "the kerb of building {b} (node {} at {:.2} m)",
                        self.net.building_node[b], self.net.building_offset[b]
                    )
                };
                if let Place::Road {
                    segment,
                    direction,
                    lane,
                    offset_m,
                } = p.place
                {
                    let node = Net::node_of(segment as usize, direction);
                    let l = self.net.lane_of(node, lane);
                    eprintln!(
                        "PUT {t:.0} trip {} from {from}: segment {segment} {direction:?} lane {lane} (length {:.2} m) offset_m {offset_m:.2}, vehicle length {:.2} front_m {:.2}: front at {:.2} m",
                        p.trip.0,
                        self.net.lanes[l as usize].length,
                        p.vehicle.length_m,
                        p.vehicle.front_m,
                        offset_m + p.vehicle.front_m
                    );
                }
            }
            if self.phase[k] == TripPhase::OnExit {
                for q in &mut self.on_exit {
                    if q.front().is_some_and(|&(x, _, _)| x as usize == k) {
                        q.pop_front();
                        break;
                    }
                }
            } else {
                let b = self.building[k] as usize;
                if self.queue[b].front() == Some(&(k as u32)) {
                    self.queue[b].pop_front();
                }
            }
            self.phase[k] = TripPhase::OnRoad;
            self.on_road += 1;
            self.put_s[k] = t;
            if let Place::Road {
                segment,
                direction,
                offset_m,
                ..
            } = p.place
            {
                self.kerb_occ
                    .entry(Net::node_of(segment as usize, direction))
                    .or_default()
                    .push((offset_m, 0.0, p.vehicle.length_m, p.vehicle.braking_m_s2));
            }
        }
    }

    /// The route of trip `k` from `node` (offset `s` on it; `in_box`: heading to it through
    /// a box): toward its target by the table, at most `MAX_NEXT` segments.
    pub fn route_from(&mut self, k: u32, node: u32, s: f32, in_box: bool) -> Route {
        let ku = k as usize;
        let target = self.target[ku];
        let stop = self.stop[ku];
        if target == NONE {
            return Route::default();
        }
        let passed = node == target && !in_box && stop.is_some_and(|st| s > st.offset_m + 1.0);
        if self.route_key[ku] == (node, passed) {
            return self.route_cache[ku];
        }
        let mut r = Route {
            stop,
            ..Route::default()
        };
        if node != target && !self.replan_path[ku].is_empty() {
            match self.replan_path[ku].iter().position(|&n| n == node) {
                Some(p) => {
                    for &n in self.replan_path[ku][p + 1..].iter().take(MAX_NEXT) {
                        r.next[r.len as usize] = self.net.node_segment[n as usize];
                        r.len += 1;
                    }
                    self.route_key[ku] = (node, passed);
                    self.route_cache[ku] = r;
                    return r;
                }
                None => self.replan_path[ku].clear(),
            }
        }
        if node != target || passed {
            self.ensure_table(target);
            let t = &self.tables[&target];
            let g = self.net.graph();
            let mut cur = node;
            let mut first = true;
            while (first || cur != target) && (r.len as usize) < MAX_NEXT {
                first = false;
                let mut best = (f32::INFINITY, NONE);
                for e in g.out_edges(cur) {
                    let to = g.edge_to[e];
                    let c = free_edge_s(&g, e) + t[to as usize];
                    if c < best.0 {
                        best = (c, to);
                    }
                }
                if best.1 == NONE {
                    break;
                }
                cur = best.1;
                r.next[r.len as usize] = self.net.node_segment[cur as usize];
                r.len += 1;
            }
        }
        self.route_key[ku] = (node, passed);
        self.route_cache[ku] = r;
        r
    }

    /// Ladder rung 1: switch the host's re-planning on.
    pub fn enable_replan(&mut self) {
        let g = self.net.graph();
        self.replan = Some(Replan::new(&g, self.day_trips.len()));
    }

    /// Ladder rung 1 (`Replan`): the frame's traversals and census into the cost table,
    /// then a new route for every vehicle at rest long enough.
    fn replan_frame(&mut self, t: f64, dt: f64, hb: &[Handback]) {
        let Some(mut rp) = self.replan.take() else {
            return;
        };
        let g = self.net.graph();
        rp.nv.fill(0);
        rp.ns.fill(0);
        rp.no.fill(0.0);
        rp.due.clear();
        for h in hb {
            let k = self.index_of(h.trip);
            // The node whose stop line it has not crossed yet, and whether on its road.
            let (node, off, on_road) = match h.place {
                Place::Road {
                    segment,
                    direction,
                    offset_m,
                    ..
                } => (Net::node_of(segment as usize, direction), offset_m, true),
                Place::Box { .. } => {
                    let (n, _, _) = self.node_of_place(h.place);
                    (n, 0.0, false)
                }
                _ => continue,
            };
            if node == NONE {
                continue;
            }
            let prev = rp.on_node[k];
            if prev != node {
                // Crossed `prev`'s stop line within the last frame (first seen past it now).
                if prev != NONE {
                    if rp.cross_edge[k] != NONE {
                        rp.planner.record(
                            &g,
                            &mut rp.costs,
                            Traversal {
                                edge: rp.cross_edge[k],
                                seconds: (t - rp.crossed_t[k]) as f32,
                            },
                        );
                        rp.samples += 1;
                    }
                    rp.cross_edge[k] = g
                        .out_edges(prev)
                        .find(|&e| g.edge_to[e] == node)
                        .map_or(NONE, |e| e as u32);
                } else {
                    rp.cross_edge[k] = NONE;
                }
                rp.crossed_t[k] = t;
                rp.on_node[k] = node;
                rp.road_since[k] = f64::NAN;
            }
            if on_road {
                if rp.road_since[k].is_nan() {
                    rp.road_since[k] = t;
                }
                let n = node as usize;
                rp.nv[n] = rp.nv[n].saturating_add(1);
                if h.speed_m_s < rp.standing_speed {
                    rp.ns[n] = rp.ns[n].saturating_add(1);
                }
                rp.no[n] = rp.no[n].max((t - rp.road_since[k]) as f32);
            }
            if h.speed_m_s < rp.standing_speed {
                if rp.stand_since[k].is_nan() {
                    rp.stand_since[k] = t;
                }
                if t - rp.stand_since[k] >= rp.stand_s - 1e-6
                    && t - rp.last_plan[k] >= rp.every_s - 1e-6
                {
                    rp.due.push((k as u32, node, off));
                }
            } else {
                rp.stand_since[k] = f64::NAN;
            }
        }
        let live = LiveView {
            vehicles: &rp.nv,
            standing: &rp.ns,
            oldest_s: &rp.no,
            target_demand: &rp.td,
        };
        let planner = rp.planner;
        planner.refresh(&g, &live, &mut rp.costs, dt as f32);
        let due = std::mem::take(&mut rp.due);
        for &(k, node, off) in &due {
            let ku = k as usize;
            rp.last_plan[ku] = t;
            let target = self.target[ku];
            if target == NONE || node == target {
                continue;
            }
            rp.replans += 1;
            self.ensure_table(target);
            let g = self.net.graph();
            let src = PlanSource {
                node,
                offset_m: off,
                cost_s: 0.0,
                first_edges: &[],
                mask: u64::MAX,
            };
            planner.search(&g, &rp.costs, &mut rp.scratch, &src);
            let stop_off = self.stop[ku].map_or(0.0, |st| st.offset_m);
            let len = planner.path(
                &g,
                &rp.costs,
                &mut rp.scratch,
                target,
                stop_off,
                &mut rp.buf,
            );
            if len < 2 || rp.buf[0] != node {
                rp.failed += 1;
                continue;
            }
            let new = &rp.buf[..len];
            // The route it follows now, from this node.
            let old: Vec<u32> =
                if let Some(p) = self.replan_path[ku].iter().position(|&n| n == node) {
                    self.replan_path[ku][p..].to_vec()
                } else {
                    self.table_path(target, node, len + MAX_NEXT)
                };
            if old.as_slice() != new {
                rp.changed += 1;
            }
            self.replan_path[ku].clear();
            self.replan_path[ku].extend_from_slice(new);
            self.route_key[ku] = (NONE, false);
        }
        rp.due = due;
        self.replan = Some(rp);
    }

    /// The free-flow table's path from `node` toward `target` (at most `max` nodes).
    fn table_path(&self, target: u32, node: u32, max: usize) -> Vec<u32> {
        let t = &self.tables[&target];
        let g = self.net.graph();
        let mut out = vec![node];
        let mut cur = node;
        while cur != target && out.len() < max {
            let mut best = (f32::INFINITY, NONE);
            for e in g.out_edges(cur) {
                let to = g.edge_to[e];
                let c = free_edge_s(&g, e) + t[to as usize];
                if c < best.0 {
                    best = (c, to);
                }
            }
            if best.1 == NONE {
                break;
            }
            cur = best.1;
            out.push(cur);
        }
        out
    }

    /// The node a hand-back place is on or heading to through its box, the offset on it,
    /// and whether in a box.
    pub fn node_of_place(&self, p: Place) -> (u32, f32, bool) {
        match p {
            Place::Road {
                segment,
                direction,
                offset_m,
                ..
            } => (Net::node_of(segment as usize, direction), offset_m, false),
            Place::Box { junction, turn, .. } => {
                let j = &self.net.junctions[junction as usize];
                let m = (j.mov_off..j.mov_off + j.mov_len)
                    .find(|&m| self.net.movements[m as usize].turn == turn);
                match m {
                    Some(m) => {
                        let to = self.net.movements[m as usize].to_lane;
                        (self.net.lanes[to as usize].node, 0.0, true)
                    }
                    None => (NONE, 0.0, true),
                }
            }
            _ => (NONE, 0.0, false),
        }
    }

    /// The routes of every vehicle the step holds, from its hand-back.
    pub fn routes_for(&mut self, hb: &[Handback], out: &mut Vec<RouteUpdate>) {
        if self.own_routes {
            // E19 (23.32 (d), (g)): the host's own new routes for the step's vehicles stop.
            return;
        }
        for h in hb {
            let k = self.index_of(h.trip) as u32;
            let (node, s, in_box) = self.node_of_place(h.place);
            if node == NONE {
                continue;
            }
            let route = self.route_from(k, node, s, in_box);
            out.push(RouteUpdate {
                trip: h.trip,
                route,
            });
        }
    }

    /// A vehicle as a take-over record built from its hand-back record and the host's own
    /// data (type, route and stop): the round trip of 12.3.
    pub fn import_of(&mut self, h: &Handback) -> VehicleImport {
        let k = self.index_of(h.trip);
        let (node, s, in_box) = self.node_of_place(h.place);
        let route = if node == NONE {
            Route::default()
        } else if self.own_routes && self.own_node[k] != NONE {
            // E19: the host's record, as the step last handed it back (shifted).
            self.own_rec[k]
        } else {
            self.route_from(k as u32, node, s, in_box)
        };
        VehicleImport {
            key: self.vkey[k],
            trip: h.trip,
            vehicle: self.day_trips[k].vehicle,
            place: h.place,
            speed_m_s: h.speed_m_s,
            route,
            entering: false,
        }
    }

    /// E19 (CONTRACT 23.32 (c), (g)): the frame's end with the step's own routes: each
    /// vehicle's record shifted to the segment it is on now (a change of segment onto one the
    /// record did not name is counted), then the step's route hand-back written into it.
    pub fn own_frame_end(&mut self, hb: &[Handback], routes: &[RouteHandback]) {
        if !self.own_routes {
            return;
        }
        for h in hb {
            let k = self.index_of(h.trip);
            let (node, _, in_box) = self.node_of_place(h.place);
            if node == NONE {
                continue;
            }
            let prev = self.own_node[k];
            if prev != NONE && prev != node {
                let sg = self.net.node_segment[node as usize];
                let r = &mut self.own_rec[k];
                let n = r.len as usize;
                match r.next[..n].iter().position(|&x| x == sg) {
                    Some(p) if p < 4 => {
                        r.next.copy_within(p + 1..n, 0);
                        r.len = (n - p - 1) as u8;
                        self.own_shift += 1;
                        self.own_shift_far += u64::from(p > 0);
                    }
                    _ => {
                        self.own_unnamed += 1;
                        self.own_unnamed_box += u64::from(in_box);
                        if std::env::var("E19_DEBUG").is_ok() && self.own_unnamed <= 12 {
                            eprintln!(
                                "E19 unnamed: trip {} from node {prev} to {node} (seg {sg}) place {:?} v {:.2} rel {} record {:?}",
                                h.trip.0,
                                h.place,
                                h.speed_m_s,
                                h.released,
                                r.next_segments()
                            );
                        }
                    }
                }
            }
            self.own_node[k] = node;
        }
        // 23.32 (h): the list starts with the place's segment (a box: the one it came from,
        // then the exit); the record holds the segments after the node it keeps.
        let in_box: HashMap<u32, bool> = hb
            .iter()
            .map(|h| (h.trip.0, matches!(h.place, Place::Box { .. })))
            .collect();
        for r in routes {
            let k = self.index_of(r.trip);
            let skip = if in_box.get(&r.trip.0) == Some(&true) {
                2
            } else {
                1
            };
            let segs = r.segments();
            let tail = &segs[skip.min(segs.len())..];
            let rec = &mut self.own_rec[k];
            rec.next[..tail.len()].copy_from_slice(tail);
            rec.len = tail.len() as u8;
        }
        if self.flip_either {
            self.flip_scan(hb, routes);
        }
    }

    /// L2 (`flip_either`): the stops given with `either_direction` whose route hand-back
    /// ends (shorter than the record: at the stop) in the other direction of the stop's
    /// segment, named again in that direction at the point abreast.
    fn flip_scan(&mut self, hb: &[Handback], routes: &[RouteHandback]) {
        let place: HashMap<u32, Place> = hb.iter().map(|h| (h.trip.0, h.place)).collect();
        for r in routes {
            let k = self.index_of(r.trip);
            let Some(mut st) = self.stop[k] else {
                continue;
            };
            let segs = r.segments();
            if !st.either_direction || segs.is_empty() || segs.len() >= 12 {
                continue;
            }
            let Some(&Place::Road {
                segment, direction, ..
            }) = place.get(&r.trip.0)
            else {
                continue;
            };
            let mut cur = Net::node_of(segment as usize, direction);
            if self.net.node_segment[cur as usize] != segs[0] {
                continue;
            }
            let g = self.net.graph();
            let mut ok = true;
            for &sg in &segs[1..] {
                match g
                    .out_edges(cur)
                    .map(|e| g.edge_to[e])
                    .find(|&to| self.net.node_segment[to as usize] == sg)
                {
                    Some(to) => cur = to,
                    None => {
                        ok = false;
                        break;
                    }
                }
            }
            if !ok || self.net.node_segment[cur as usize] != st.segment {
                continue;
            }
            let to_dir = dir_of(cur);
            if to_dir == st.direction {
                continue;
            }
            let from = Net::node_of(st.segment as usize, st.direction);
            let kerb = |n: u32| {
                let l = self.net.lane_of(n, self.net.node_lanes[n as usize] - 1);
                self.net.lanes[l as usize].length
            };
            let (lf, lt) = (kerb(from), kerb(cur));
            st.offset_m = ((1.0 - st.offset_m / lf.max(1e-3)) * lt).clamp(0.0, lt);
            st.direction = to_dir;
            self.stop[k] = Some(st);
            self.target[k] = cur;
            self.route_key[k] = (NONE, false);
            self.own_rec[k].stop = Some(st);
            self.flips += 1;
            self.flips_held += u64::from(self.phase[k] == TripPhase::Delivered);
            self.flip_next.push(k);
        }
    }

    /// The lights at frame time `t` (12.1).
    pub fn lights(&self, t: f64, out: &mut Vec<ApproachLight>) {
        for &(j, a, g) in &self.sig_apps {
            let Some(c) = self.sigs[j as usize] else {
                continue;
            };
            let cycle = c.green[0] + c.yellow[0] + c.green[1] + c.yellow[1];
            let x = (t - self.cycle_origin_s).rem_euclid(cycle);
            let g0 = (0.0, c.green[0], c.green[0] + c.yellow[0]);
            let g1 = (g0.2, g0.2 + c.green[1], cycle);
            let (gs, ys, ye) = if g == 0 { g0 } else { g1 };
            let (light, left) = if x >= gs && x < ys {
                (Light::Green, ys - x)
            } else if x >= ys && x < ye {
                (Light::Yellow, ye - x)
            } else {
                (Light::Red, (gs - x).rem_euclid(cycle))
            };
            out.push(ApproachLight {
                junction: j,
                approach: a,
                light,
                timer_s: left as f32,
            });
        }
    }

    /// The step's reports of a frame.
    pub fn on_reports(&mut self, reports: &[Report]) {
        self.re_frame.clear();
        for r in reports {
            let k = self.index_of(r.trip);
            if r.kind == ReportKind::RouteEnded {
                let at = r.at.as_secs_f64();
                self.re_run.entry(r.trip.0).or_insert((at, at)).1 = at;
                self.re_frame.push(r.trip.0);
                self.re_trips.insert(r.trip.0);
                self.re_reports += 1;
            }
            if r.kind == ReportKind::ReachedStop && self.take_live && self.hold_arrivals {
                // 23.40 (e): taken (and delivered) only when the host's conditions hold.
                self.arr_at[k] = r.at.as_secs_f64();
                if self.phase[k] != TripPhase::Delivered && !self.arr_wait[k] {
                    self.arr_wait[k] = true;
                    self.take_next.push((r.trip, 1));
                }
                continue;
            }
            if r.kind == ReportKind::ReachedStop {
                // E20: reported again each frame until taken: counted once.
                if self.phase[k] == TripPhase::Delivered {
                    continue;
                }
                let g = self.seat[k];
                if g != NONE {
                    self.taken[g as usize] -= 1;
                }
                if self.phase[k] == TripPhase::OnRoad {
                    self.on_road -= 1;
                }
                self.phase[k] = TripPhase::Delivered;
                self.own_node[k] = NONE;
                self.end_s[k] = r.at.as_secs_f64() + self.entry_s[k];
                if !self.hold_arrivals {
                    self.vfree.push(self.vkey[k].slot);
                    self.vkey[k] = VehicleKey::default();
                } else if self.never_take_pct > 0
                    && (r.trip.0.wrapping_mul(2_654_435_761) >> 8) % 100 < self.never_take_pct
                {
                    self.arrivals_untaken += 1;
                } else {
                    let w = match self.take_tail {
                        Some((n, w)) if (r.trip.0.wrapping_mul(2_246_822_519) >> 7) % n == 0 => w,
                        _ => self.take_after,
                    };
                    self.take_next.push((r.trip, w.max(1)));
                    if self.arr_moved_frames > 0 {
                        self.arr_new.push(r.trip);
                    }
                }
            }
            // RouteEnded / RouteNotFromSegment: the next frame's route is planned again
            // from where it stands (the host sends every vehicle's route every frame).
        }
        // L2: the runs of `RouteEnded` reports that ended (no report this frame).
        self.re_frame.sort_unstable();
        self.re_most = self.re_most.max(self.re_frame.len());
        let (frame, longest) = (&self.re_frame, &mut self.re_longest_s);
        self.re_run.retain(|t, &mut (a, b)| {
            let on = frame.binary_search(t).is_ok();
            if !on {
                *longest = longest.max(b - a);
            }
            on
        });
    }

    /// L2 (`lot_join_frames`): the lots' launches of a frame, after its last advance (before
    /// the next `begin_frame`), tested on that frame's hand-back `hb`, put at rest and
    /// host-moved at their join points; `t`: the next frame's time.
    pub fn lot_joins<S: EmbeddedStep>(&mut self, step: &mut S, hb: &[Handback], t: f64) {
        if self.lot_join_frames == 0 && !self.lot_join_moving {
            return;
        }
        self.kerb_from(hb);
        // The host knows the vehicles it moves itself (not in the hand-back): at rest where
        // it put them.
        for (r, _) in &self.held {
            if let Place::Road {
                segment,
                direction,
                lane,
                offset_m,
            } = r.place
            {
                let node = Net::node_of(segment as usize, direction);
                if lane + 1 == self.net.node_lanes[node as usize] {
                    let ty = r.vehicle;
                    self.kerb_occ.entry(node).or_default().push((
                        offset_m,
                        0.0,
                        ty.length_m,
                        ty.braking_m_s2,
                    ));
                }
            }
        }
        // And those it moves on the lanes (pull-ins, arrivals being completed).
        for &(k, _, place, speed) in &self.obst {
            if let Place::Road {
                segment,
                direction,
                lane,
                offset_m,
            } = place
            {
                let node = Net::node_of(segment as usize, direction);
                if lane + 1 == self.net.node_lanes[node as usize] {
                    let ty = self.day_trips[k].vehicle;
                    self.kerb_occ.entry(node).or_default().push((
                        offset_m,
                        speed,
                        ty.length_m,
                        ty.braking_m_s2,
                    ));
                }
            }
        }
        self.joining_after = true;
        let mut v = Vec::new();
        self.joins(t, &mut v);
        self.joining_after = false;
        for r in &mut v {
            r.speed_m_s = self.lot_join_speed;
        }
        if self.lot_join_moving {
            for r in &mut v {
                r.entering = false;
            }
            let ok: Vec<bool> = v.iter().map(|r| step.put(r).is_ok()).collect();
            self.put_results(&v, &ok, t);
            self.lot_out_held += ok.iter().filter(|&&x| x).count() as u64;
            return;
        }
        let ok: Vec<bool> = v
            .iter()
            .map(|r| step.put(r).is_ok() && step.set_host_moved(r.trip))
            .collect();
        self.put_results(&v, &ok, t);
        let speed = self.lot_speed as f32;
        for (r, ok) in v.into_iter().zip(ok) {
            if ok {
                let mut r = r;
                r.speed_m_s = speed;
                r.entering = false;
                self.held.push((r, self.lot_join_frames));
                self.lot_out_held += 1;
            } else {
                self.lot_out_refused += 1;
            }
        }
    }

    /// L2 (23.40 (e)): the live host's conditions for taking trip `k`'s reported arrival, on
    /// its hand-back record `h`, as the host's side gave them from its code: `dist`, from
    /// the vehicle's front (its position plus `front_m`) to the stop's point as given, in
    /// the vehicle's own lane; taken whenever `dist <= 1.5` m (no lower bound, no other
    /// test); beyond that, within (speed x 8 s + 4 m, kept between 6 and 20 m) with no
    /// vehicle between its front and the point. A vehicle in a box is not taken that frame.
    /// `Err(reason)`: the index of `take_refused`.
    fn take_ok(&self, k: usize, h: Option<&Handback>, hb: &[Handback]) -> Result<(), usize> {
        let (Some(h), Some(st)) = (h, self.stop[k]) else {
            return Err(5);
        };
        let (segment, direction, lane, offset_m) = match h.place {
            Place::Road {
                segment,
                direction,
                lane,
                offset_m,
            } => (segment, direction, lane, offset_m),
            Place::Box { .. } => return Err(4),
            _ => return Err(5),
        };
        if segment != st.segment || (direction != st.direction && !st.either_direction) {
            return Err(0);
        }
        let node = Net::node_of(segment as usize, direction);
        let mut stop_off = st.offset_m;
        if direction != st.direction {
            // The point abreast in the other direction.
            let from = Net::node_of(segment as usize, st.direction);
            let kerb = |n: u32| {
                let l = self.net.lane_of(n, self.net.node_lanes[n as usize] - 1);
                self.net.lanes[l as usize].length
            };
            stop_off =
                ((1.0 - stop_off / kerb(from).max(1e-3)) * kerb(node)).clamp(0.0, kerb(node));
        }
        let ty = self.day_trips[k].vehicle;
        let front = if self.take_live_past_refused {
            offset_m
        } else {
            offset_m + ty.front_m
        };
        let d = stop_off - front;
        if self.take_live_past_refused && d < -1.5 {
            return Err(0);
        }
        let lot = self.seat[k] != NONE && self.net.group_entry[self.seat[k] as usize] != NONE;
        if lot && self.take_live_kerb_lane && lane + 1 != self.net.node_lanes[node as usize] {
            return Err(3);
        }
        if d <= 1.5 {
            return Ok(());
        }
        let v = h.speed_m_s;
        let reach = (v * 8.0 + 4.0).clamp(6.0, 20.0);
        if d > reach {
            return Err(1);
        }
        // The nearest rear ahead in its lane (a hand-back place is one `front_m` behind the
        // front: the rear is `length_m - front_m` behind it).
        let leader = hb
            .iter()
            .filter_map(|o| match o.place {
                Place::Road {
                    segment: s2,
                    direction: d2,
                    lane: l2,
                    offset_m: x,
                } if s2 == segment && d2 == direction && l2 == lane && x > offset_m => {
                    let t = self.day_trips[self.index_of(o.trip)].vehicle;
                    Some(if self.take_live_past_refused {
                        x - t.length_m
                    } else {
                        x + t.front_m - t.length_m
                    })
                }
                _ => None,
            })
            .fold(f32::INFINITY, f32::min);
        let gap_needed = if self.take_live_past_refused {
            d + 0.25
        } else {
            d
        };
        if leader - front < gap_needed {
            return Err(1);
        }
        if !lot && v < 0.1 && d > 4.0 {
            return Err(2);
        }
        Ok(())
    }

    /// L2 (`lot_join_frames`): the places of the launched vehicles host-moved now (segment,
    /// direction, lane, offset).
    pub fn join_held(&self) -> Vec<(u32, Direction, u8, f32)> {
        self.held
            .iter()
            .filter_map(|(r, _)| match r.place {
                Place::Road {
                    segment,
                    direction,
                    lane,
                    offset_m,
                } => Some((segment, direction, lane, offset_m)),
                _ => None,
            })
            .collect()
    }

    /// L2 (`take_live`): the arrivals waiting now by their last refusal's reason, and the
    /// most frames one of them has waited.
    pub fn waiting_by_reason(&self) -> ([usize; 6], u32) {
        let mut n = [0; 6];
        let mut most = 0;
        for k in 0..self.arr_wait.len() {
            if self.arr_wait[k] {
                n[self.arr_why[k] as usize] += 1;
                most = most.max(self.arr_tries[k]);
            }
        }
        (n, most)
    }

    /// L2 (`take_live`): the arrivals reported and not taken now.
    pub fn arrivals_waiting(&self) -> usize {
        self.arr_wait.iter().filter(|&&x| x).count()
    }

    /// L2 (`lot_out`): the hold drawn for a trip pulling out (`None`: not held).
    fn hold_of(&self, trip: TripId) -> Option<f64> {
        let (pm, a, b, c) = self.lot_out?;
        let x = trip.0.wrapping_mul(2_654_435_761);
        if (x >> 9) % 1000 >= pm {
            return None;
        }
        let u = ((x >> 19) % 1000) as f64 / 1000.0;
        Some(if self.lot_out_q.is_empty() {
            a + u * (b - a)
        } else {
            // The law's quantiles (`lot_out_q`), at a second draw by trip.
            let y = trip.0.wrapping_mul(3_266_489_917).rotate_left(13);
            let q = &self.lot_out_q;
            q[(y as usize) % q.len()].min(c)
        })
    }

    /// L2 (`arr_moved_frames`): after a frame's reports (`on_reports`), its new arrivals,
    /// where the frame's hand-back `hb` has them: taken off and put back host-moved.
    pub fn arr_holds<S: EmbeddedStep>(&mut self, step: &mut S, hb: &[Handback]) {
        for trip in std::mem::take(&mut self.arr_new) {
            let k = self.index_of(trip);
            let Some(h) = hb.iter().find(|h| h.trip == trip) else {
                self.arr_moved_refused += 1;
                continue;
            };
            let speed = if self.arr_moved_speed {
                h.speed_m_s
            } else {
                0.0
            };
            step.take_off(trip);
            let spec = self.day_trips[k];
            self.stamp += 1;
            self.vkey[k].stamp = self.stamp;
            let r = VehicleImport {
                key: self.vkey[k],
                trip,
                vehicle: spec.vehicle,
                place: h.place,
                speed_m_s: speed,
                route: Route::default(),
                entering: false,
            };
            if step.put(&r).is_ok() && step.set_host_moved(trip) {
                self.obst.push((k, self.arr_moved_frames, h.place, speed));
                self.arr_held.push(trip.0);
                self.arr_moved_put += 1;
            } else {
                // Not put: the host's take next frame finds it gone (as a take of a vehicle
                // taken off) and frees its key.
                step.take_off(trip);
                self.arr_moved_refused += 1;
            }
        }
    }

    /// L2 (`lot_in_frames`, `lot_out`): after a frame's last advance, the host's lot vehicles
    /// on the lanes: pull-ins put back where they stood and pull-outs held at their join
    /// point (both at rest, host-moved), and those whose time is up taken off or put again.
    pub fn lot_obstacles<S: EmbeddedStep>(&mut self, step: &mut S) {
        self.lot_frames += 1;
        let mut obst = std::mem::take(&mut self.obst);
        obst.retain_mut(|(k, left, _, _)| {
            *left -= 1;
            if *left > 0 {
                return true;
            }
            step.take_off(self.day_trips[*k].trip);
            self.vfree.push(self.vkey[*k].slot);
            self.vkey[*k] = VehicleKey::default();
            false
        });
        for (k, place) in std::mem::take(&mut self.obst_new) {
            let spec = self.day_trips[k];
            self.stamp += 1;
            self.vkey[k].stamp = self.stamp;
            let r = VehicleImport {
                key: self.vkey[k],
                trip: spec.trip,
                vehicle: spec.vehicle,
                place,
                speed_m_s: 0.0,
                route: Route::default(),
                entering: false,
            };
            if step.put(&r).is_ok() && step.set_host_moved(spec.trip) {
                obst.push((k, self.lot_in_frames, place, 0.0));
                self.lot_in_put += 1;
            } else {
                step.take_off(spec.trip);
                self.vfree.push(self.vkey[k].slot);
                self.vkey[k] = VehicleKey::default();
                self.lot_in_refused += 1;
            }
        }
        self.obst = obst;
        let mut held = std::mem::take(&mut self.held);
        held.retain_mut(|(r, left)| {
            *left -= 1;
            self.lot_out_frames += 1;
            if *left > 0 {
                return true;
            }
            let k = self.index_of(r.trip);
            if self.phase[k] == TripPhase::OnRoad {
                if self.own_routes {
                    r.route = self.own_rec[k];
                }
                let _ = step.relocate(r);
            }
            false
        });
        for (mut r, frames) in std::mem::take(&mut self.held_new) {
            r.speed_m_s = 0.0;
            r.entering = false;
            if step.relocate(&r).is_ok() && step.set_host_moved(r.trip) {
                held.push((r, frames));
                self.lot_out_held += 1;
            } else {
                self.lot_out_refused += 1;
            }
        }
        self.held = held;
    }

    /// L2: the vehicles reported `RouteEnded` in the last frame, and the longest run with
    /// the open runs counted to their last report.
    pub fn route_ended_now(&self) -> (usize, f64) {
        let open = self.re_run.values().map(|&(a, b)| b - a);
        (self.re_frame.len(), open.fold(self.re_longest_s, f64::max))
    }

    /// L2 (`rec_path`): set trip `k`'s recorded path from its raw nodes, the gaps filled by
    /// the fewest segments of the host's graph (cut where no way is found).
    pub fn rec_path_set(&mut self, k: usize, raw: &[u32]) {
        if self.rec_path.len() <= k {
            self.rec_path
                .resize(self.day_trips.len().max(k + 1), Vec::new());
        }
        let g = self.net.graph();
        let mut out: Vec<u32> = Vec::new();
        for &n in raw {
            let Some(&last) = out.last() else {
                out.push(n);
                continue;
            };
            if last == n {
                continue;
            }
            // Breadth first from `last` to `n`.
            let mut prev: HashMap<u32, u32> = HashMap::new();
            let mut q = VecDeque::from([last]);
            prev.insert(last, NONE);
            while let Some(x) = q.pop_front() {
                if x == n {
                    break;
                }
                for e in g.out_edges(x) {
                    let y = g.edge_to[e];
                    if let std::collections::hash_map::Entry::Vacant(v) = prev.entry(y) {
                        v.insert(x);
                        q.push_back(y);
                    }
                }
            }
            if !prev.contains_key(&n) {
                break;
            }
            let mut way = vec![n];
            let mut x = prev[&n];
            while x != last {
                way.push(x);
                x = prev[&x];
            }
            way.reverse();
            out.extend(way);
        }
        self.rec_path[k] = out;
    }

    /// L2 (the mock against its recording): the trips created and waiting at their origin
    /// now (no seat yet, or in their building's queue), whose start is node `a`, node `b`,
    /// or another; and of all of them, those with no seat yet.
    pub fn waiting_at_origin(&self, a: u32, b: u32) -> [u32; 4] {
        let mut n = [0; 4];
        for k in 0..self.next_trip {
            if !matches!(self.phase[k], TripPhase::NoSeat | TripPhase::Queued) {
                continue;
            }
            n[3] += u32::from(self.phase[k] == TripPhase::NoSeat);
            let s = self.start_node(self.building[k]);
            n[if s == a {
                0
            } else if s == b {
                1
            } else {
                2
            }] += 1;
        }
        n
    }

    /// L2 (`rec_path`): a vehicle put on a node off its recorded path: the fewest segments
    /// from there to the nearest node of the path (at most `MAX_NEXT`), made the path's
    /// start; `Some(0)`, or `None` when none is found.
    fn rec_connect(&mut self, k: usize, node: u32) -> Option<usize> {
        let g = self.net.graph();
        let on: HashMap<u32, usize> = self.rec_path[k]
            .iter()
            .enumerate()
            .rev()
            .map(|(i, &n)| (n, i))
            .collect();
        let mut prev: HashMap<u32, (u32, usize)> = HashMap::new();
        let mut q = VecDeque::from([node]);
        prev.insert(node, (NONE, 0));
        let mut hit = None;
        while let Some(x) = q.pop_front() {
            if let Some(&i) = on.get(&x) {
                hit = Some((x, i));
                break;
            }
            let d = prev[&x].1;
            if d >= MAX_NEXT {
                continue;
            }
            for e in g.out_edges(x) {
                let y = g.edge_to[e];
                if let std::collections::hash_map::Entry::Vacant(v) = prev.entry(y) {
                    v.insert((x, d + 1));
                    q.push_back(y);
                }
            }
        }
        let (m, i) = hit?;
        let mut way = vec![m];
        let mut x = prev[&m].0;
        while x != NONE {
            way.push(x);
            x = prev[&x].0;
        }
        way.reverse();
        way.extend_from_slice(&self.rec_path[k][i + 1..]);
        self.rec_path[k] = way;
        Some(0)
    }

    /// L2 (`rec_path`): trip `k`'s route without a stop from place `p` of its path.
    fn rec_route(&self, k: usize, p: usize) -> Route {
        let mut r = Route::default();
        for &n in self.rec_path[k][p + 1..].iter().take(MAX_NEXT) {
            r.next[r.len as usize] = self.net.node_segment[n as usize];
            r.len += 1;
        }
        r
    }

    /// L2 (`rec_path`): the route updates of this frame for the vehicles on their recorded
    /// path: refilled when the vehicle has advanced; the stop given near the end or off it.
    fn rec_routes(&mut self, hb_prev: &[Handback], out: &mut Vec<RouteUpdate>) {
        if self.rec_path.is_empty() {
            return;
        }
        for h in hb_prev {
            let k = self.index_of(h.trip);
            if !self.rec_on[k] {
                continue;
            }
            let (node, s, in_box) = self.node_of_place(h.place);
            if node == NONE {
                continue;
            }
            let from = self.rec_pos[k] as usize;
            let path = &self.rec_path[k];
            let found = path[from..]
                .iter()
                .position(|&n| n == node)
                .map(|x| x + from);
            let route = match found {
                Some(p) if path.len() - 1 - p > self.rec_near => {
                    if p == from {
                        continue;
                    }
                    self.rec_pos[k] = p as u32;
                    self.rec_path_refills += 1;
                    self.rec_route(k, p)
                }
                Some(_) => {
                    self.rec_on[k] = false;
                    self.rec_path_given += 1;
                    self.route_from(k as u32, node, s, in_box)
                }
                None => {
                    self.rec_on[k] = false;
                    self.rec_path_left += 1;
                    self.route_from(k as u32, node, s, in_box)
                }
            };
            if self.own_routes {
                self.own_rec[k] = route;
                self.own_node[k] = node;
            }
            out.push(RouteUpdate {
                trip: h.trip,
                route,
            });
        }
    }

    /// L2 (`delayed_stop`): the stops due this frame, as route updates from where each
    /// vehicle stands in the last hand-back (one with no place there is given it a frame
    /// later).
    fn delayed_routes(&mut self, hb_prev: &[Handback], out: &mut Vec<RouteUpdate>) {
        if self.delayed.is_empty() {
            return;
        }
        let mut due: HashMap<u32, ()> = HashMap::new();
        if self.delayed_stop.is_some_and(|d| d.frames == 0) {
            // The live host's rule: the frame after the front entered the first junction.
            let pend: HashMap<u32, ()> = self.delayed.iter().map(|(t, _)| (t.0, ())).collect();
            for h in hb_prev {
                if !pend.contains_key(&h.trip.0) {
                    continue;
                }
                let (node, _, in_box) = self.node_of_place(h.place);
                let n0 = self.delayed_node[self.index_of(h.trip)];
                if in_box || (node != NONE && node != n0) {
                    due.insert(h.trip.0, ());
                }
            }
            for (trip, left) in &mut self.delayed {
                *left = if due.contains_key(&trip.0) { 0 } else { 1 };
            }
        } else {
            for (trip, left) in &mut self.delayed {
                *left = left.saturating_sub(1);
                if *left == 0 {
                    due.insert(trip.0, ());
                }
            }
        }
        if due.is_empty() {
            return;
        }
        let mut given = Vec::new();
        for h in hb_prev {
            if !due.contains_key(&h.trip.0) {
                continue;
            }
            let k = self.index_of(h.trip);
            let (node, s, in_box) = self.node_of_place(h.place);
            if node == NONE {
                continue;
            }
            let mut route = self.route_from(k as u32, node, s, in_box);
            route.len = route.len.min(DELAY_STUB as u8);
            if self.own_routes {
                self.own_rec[k] = route;
                self.own_node[k] = node;
            }
            out.push(RouteUpdate {
                trip: h.trip,
                route,
            });
            given.push(h.trip.0);
        }
        self.delayed_given += given.len() as u64;
        self.delayed_late += (due.len() - given.len()) as u64;
        let mut delayed = std::mem::take(&mut self.delayed);
        delayed.retain_mut(|(trip, left)| {
            if *left > 0 {
                return true;
            }
            // Not given (no place in the hand-back): again next frame, while the step has it.
            let on = self.phase[self.index_of(*trip)] == TripPhase::OnRoad;
            *left = 1;
            on && !given.contains(&trip.0)
        });
        self.delayed = delayed;
    }

    /// The host's frame input at frame time `t` (its puts come by `PutSource`).
    pub fn frame_input(&mut self, t: f64, dt: f64, hb_prev: &[Handback], f: &mut FrameIn) {
        f.t = t;
        f.dt = SimDuration::from_secs_f64(dt);
        f.lights.clear();
        f.routes.clear();
        // E20: the arrivals reported in the last frame, taken one frame late; their keys
        // are freed at the frame after (the vehicle left the step in the frame it was taken).
        for k in std::mem::take(&mut self.free_next) {
            self.vfree.push(self.vkey[k].slot);
            self.vkey[k] = VehicleKey::default();
        }
        f.taken.clear();
        let mut waiting = std::mem::take(&mut self.take_next);
        let live: HashMap<u32, usize> = if self.take_live {
            hb_prev
                .iter()
                .enumerate()
                .map(|(i, h)| (h.trip.0, i))
                .collect()
        } else {
            HashMap::new()
        };
        waiting.retain_mut(|(trip, left)| {
            *left -= 1;
            if *left > 0 {
                return true;
            }
            let k = self.index_of(*trip);
            if self.take_live {
                if let Err(why) = self.take_ok(k, live.get(&trip.0).map(|&i| &hb_prev[i]), hb_prev)
                {
                    if std::env::var("L2_TAKE_DEBUG").is_ok() && self.take_refused[why] < 8 {
                        eprintln!(
                            "TAKEDBG why {why} trip {} place {:?} v {:?} stop {:?}",
                            trip.0,
                            live.get(&trip.0).map(|&i| hb_prev[i].place),
                            live.get(&trip.0).map(|&i| hb_prev[i].speed_m_s),
                            self.stop[k]
                        );
                    }
                    self.take_refused[why] += 1;
                    self.arr_tries[k] += 1;
                    self.arr_why[k] = why as u8;
                    *left = 1;
                    return true;
                }
                // Taken: the trip is delivered now.
                self.arr_wait[k] = false;
                self.take_tries_max = self.take_tries_max.max(self.arr_tries[k]);
                self.take_late3 += u64::from(self.arr_tries[k] >= 3);
                let g = self.seat[k];
                if g != NONE {
                    self.taken[g as usize] -= 1;
                }
                if self.phase[k] == TripPhase::OnRoad {
                    self.on_road -= 1;
                }
                self.phase[k] = TripPhase::Delivered;
                self.own_node[k] = NONE;
                self.end_s[k] = self.arr_at[k] + self.entry_s[k];
            }
            if let Some(i) = self.arr_held.iter().position(|&x| x == trip.0) {
                // `arr_moved_frames`: already off the step's own vehicles, host-moved where it
                // stood; `lot_obstacles` takes it off when its frames are up.
                self.arr_held.swap_remove(i);
                self.arrivals_taken += 1;
                return false;
            }
            let lot = self.seat[k] != NONE && self.net.group_entry[self.seat[k] as usize] != NONE;
            let place = (self.lot_in_frames > 0 && lot)
                .then(|| hb_prev.iter().find(|h| h.trip == *trip))
                .flatten();
            match place {
                Some(h) => self.obst_new.push((k, h.place)),
                None => self.free_next.push(k),
            }
            self.arrivals_taken += 1;
            f.taken.push(*trip);
            false
        });
        self.take_next = waiting;
        self.inputs_until(t);
        self.choose_seats(t);
        self.release(t, dt);
        self.lights(t, &mut f.lights);
        if self.replan.is_some() {
            self.replan_frame(t, dt, hb_prev);
        }
        self.routes_for(hb_prev, &mut f.routes);
        self.delayed_routes(hb_prev, &mut f.routes);
        self.rec_routes(hb_prev, &mut f.routes);
        for k in std::mem::take(&mut self.flip_next) {
            f.routes.push(RouteUpdate {
                trip: self.day_trips[k].trip,
                route: self.own_rec[k],
            });
        }
        self.kerb_from(hb_prev);
    }

    /// The vehicles on each node's kerb lane as the host knows them from a hand-back.
    fn kerb_from(&mut self, hb_prev: &[Handback]) {
        for v in self.kerb_occ.values_mut() {
            v.clear();
        }
        for h in hb_prev {
            if let Place::Road {
                segment,
                direction,
                lane,
                offset_m,
            } = h.place
            {
                let node = Net::node_of(segment as usize, direction);
                if lane + 1 == self.net.node_lanes[node as usize] {
                    let ty = self.day_trips[self.index_of(h.trip)].vehicle;
                    self.kerb_occ.entry(node).or_default().push((
                        offset_m,
                        h.speed_m_s,
                        ty.length_m,
                        ty.braking_m_s2,
                    ));
                }
            }
        }
    }

    /// Diagnostics: the buildings with the longest queues: (building, queued, its exits as
    /// (lot lane, curve length, vehicles on it, the head's ready time)).
    pub fn queue_report(&self, n: usize) -> Vec<(u32, usize, Vec<ExitDiag>)> {
        let mut v: Vec<_> = (0..self.queue.len())
            .filter(|&b| !self.queue[b].is_empty())
            .map(|b| {
                let ex = self
                    .net
                    .exits_of(b as u32)
                    .iter()
                    .map(|&e| {
                        let ll = self.net.lot_lanes[e as usize];
                        let q = &self.on_exit[e as usize];
                        (
                            e,
                            self.net.lanes[ll.lane as usize].length,
                            q.len(),
                            q.front().map_or(f64::NAN, |x| x.2),
                        )
                    })
                    .collect();
                (b as u32, self.queue[b].len(), ex)
            })
            .collect();
        v.sort_by_key(|x| std::cmp::Reverse(x.1));
        v.truncate(n);
        v
    }

    pub fn waiting(&self) -> usize {
        self.phase
            .iter()
            .filter(|p| matches!(p, TripPhase::NoSeat | TripPhase::Queued | TripPhase::OnExit))
            .count()
    }

    pub fn created(&self) -> usize {
        self.next_trip
    }

    pub fn now(t: f64) -> SimTime {
        SimTime((t * 1e6).round() as u64)
    }
}

/// Ladder rung 1: the host plans a new route for a vehicle at rest `stand_s` (from its
/// place, at the costs of the moment) and again every `every_s` while it stands. The costs
/// are the stand-alone planner's own (`MeasuredTimes` with its default parameters): its
/// cost table, fed with traversals (stop line to stop line, timed here by the frame in which
/// the vehicle is first seen past each line) and refreshed every frame from a census of the
/// hand-backs per node (vehicles, standing under 0.05 m/s, the longest time on the node);
/// its own search and path.
pub struct Replan {
    pub stand_s: f64,
    pub every_s: f64,
    pub standing_speed: f32,
    planner: MeasuredTimes,
    costs: CostTable,
    scratch: PlanScratch,
    buf: Vec<u32>,
    on_node: Vec<u32>,
    cross_edge: Vec<u32>,
    crossed_t: Vec<f64>,
    road_since: Vec<f64>,
    stand_since: Vec<f64>,
    last_plan: Vec<f64>,
    nv: Vec<u16>,
    ns: Vec<u16>,
    no: Vec<f32>,
    td: Vec<u16>,
    due: Vec<(u32, u32, f32)>,
    /// Traversals recorded; re-plans made, of them with a route other than the one held,
    /// and without a path.
    pub samples: u64,
    pub replans: u64,
    pub changed: u64,
    pub failed: u64,
}

impl Replan {
    pub fn new(g: &traffic_core::rules::RoadGraph, trips: usize) -> Self {
        let planner = MeasuredTimes::default();
        let (nodes, edges) = (g.node_count(), g.edge_count());
        let mut costs = CostTable {
            edge_s: vec![f32::NAN; edges],
            node_s: vec![f32::NAN; nodes],
            ..CostTable::default()
        };
        planner.init_costs(g, &mut costs);
        Self {
            stand_s: 600.0,
            every_s: 600.0,
            standing_speed: 0.05,
            planner,
            costs,
            scratch: PlanScratch::new(nodes, edges),
            buf: vec![NONE; nodes + 1],
            on_node: vec![NONE; trips],
            cross_edge: vec![NONE; trips],
            crossed_t: vec![f64::NAN; trips],
            road_since: vec![f64::NAN; trips],
            stand_since: vec![f64::NAN; trips],
            last_plan: vec![f64::NEG_INFINITY; trips],
            nv: vec![0; nodes],
            ns: vec![0; nodes],
            no: vec![0.0; nodes],
            td: vec![0; nodes],
            due: Vec::new(),
            samples: 0,
            replans: 0,
            changed: 0,
            failed: 0,
        }
    }
}
