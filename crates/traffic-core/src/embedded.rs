//! The embedded mode (CONTRACT.md section 12): the same core, driven by a host that keeps
//! the trips, the launches, the routes, the destinations and seats, the signals and the lots.
//!
//! **The record and the cache (12.3, 18.2, 18.10, 18.11).** The hand-back record is a
//! vehicle's place, speed and the host's key; the host adds its type, route and stop. Beside
//! it the step keeps its own state per vehicle (the cache): the grants with their room, the box
//! its rear is still in, the stand and arrival clocks. Going on from frame to frame, nothing is
//! derived again. A take-over keeps a vehicle's state when its record equals what was handed
//! out, field for field, at the step's own clock; any other record is taken from the record
//! alone, and at the next frame's start (after its lights) only those vehicles have their
//! grants decided again ([`Core::emb_settle_some`]: the vehicles that can no longer stop
//! before their line first). Taken from the record alone, a lane vehicle whose offset is less
//! than its length holds every movement into its lane until its offset reaches its length
//! (18.10).
//!
//! With the cache off ([`Core::emb_set_cache`], a measure) every frame starts from the
//! record alone ([`Core::emb_settle`]): everything is derived again from the places, speeds,
//! routes and stops, so a take-over from the records and going on give the same next frame.
//!
//! **Lane changes inside one call (12.7):** the lane changes at once in the state; the drawn
//! sideways offset reaches 0 by the window's last tick (`Emb::win_last`: the call's last tick,
//! or the frame's for the three-phase driver).

use traffic_contract::embedded::{
    Advanced, ApproachDemand, ApproachLight, Clock, EmbeddedStep, ExitLanesError, FailedCall,
    Handback, HandbackRest, LaneLengths, NoRequest, PlaceError, RefusedBy, Relocated, Report,
    ReportKind, Route, RouteUpdate, SignalCallError, StepFailure, StepRecord, TripEvent,
    TripEventKind, TripRequest, TripWhy, VehicleImport, VehicleSpeed, FAILURE_MESSAGE_BYTES,
    MAX_NEXT, STOP_REACH_PRESENT, WHY_EVENTS,
};
use traffic_contract::{
    BuildingId, Direction, GroupState, Hold, Host, Light, Network, Place, RequestFlags,
    SeatGroupId, SignalView, SimDuration, SimTime, TripId, TripSpec,
};

use std::any::Any;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::atomic::Ordering;
use std::sync::PoisonError;

use crate::follow::{self, Ctx};
use crate::junction;
use crate::net::Net;
use crate::pool::SyncPtr;
use crate::rng;
use crate::rules::NONE;
use crate::state::{
    flag, DriveKey, ExitTable, Next, Phase, Veh, CLASSIC_COMMITS, MAX_COMMITS, REAR_UP_MAX,
    ROUTE_MAX,
};
use crate::Core;

/// Most lane ends behind a vehicle's front its rear may not have passed (`emb_tail_chain`):
/// three from its box and `rear_mov`, and a box and its entry lane for each upstream rear hold.
const TAIL_MAX: usize = 3 + 2 * REAR_UP_MAX;

/// The embedded mode's counters (measures).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct EmbStats {
    pub frames: u64,
    /// CONTRACT 23.35 (c), counted at each frame's end: vehicles handed back at rest though
    /// they held a speed, because the host gave them after the frame's last tick (its own
    /// re-placings), and because no tick of the frame changed their place (should be 0).
    pub handback_rest_given: u64,
    pub handback_rest_unmoved: u64,
    /// Lane changes, and those drawn faster than the usual sideways speed because the
    /// window had too few ticks left (12.7). None is refused or delayed for it.
    pub lane_changes: u64,
    pub lane_changes_fast: u64,
    /// Vehicles with a sideways offset at a frame boundary (12.7: must stay 0).
    pub lat_at_boundary: u64,
    /// At a frame's settle: vehicles whose grants differ from what they held before it, and
    /// those that held one and hold none after.
    pub grants_changed: u64,
    pub grants_lost: u64,
    /// At a settle: requests of vehicles that could no longer stop before their line that
    /// were refused anyway (they brake hard or stop at the line).
    pub committed_refused: u64,
    pub reached: u64,
    pub route_ended: u64,
    pub not_from_segment: u64,
    /// E18: routes given for a vehicle in a box that do not start from its exit (23.16).
    pub not_from_box_exit: u64,
    pub not_placed: u64,
    /// 18.12, the host's puts, all accepted: those the full mode's insertion rule would have
    /// held, by its reason (one insertion per lane and tick, room promised to vehicles
    /// coming, a vehicle at the point, one approaching: no room behind).
    pub no_room_launch_limit: u64,
    pub no_room_promised: u64,
    pub no_room_occupied: u64,
    pub no_room_approaching: u64,
    /// 18.12: puts and take-over records that overlap another vehicle (the host's); the
    /// vehicles exempt from the overlap checker at a frame boundary (summed over frames).
    pub puts_overlapping: u64,
    pub takeover_overlapping: u64,
    pub exempt_at_boundary: u64,
    /// 18.17: puts refused for coming outside a frame.
    pub puts_outside_frame: u64,
    /// 18.20: the times the waiting puts were inserted (one list rebuild each).
    pub put_flushes: u64,
    /// 18.7: "cannot continue" reports.
    pub cannot_continue: u64,
    pub reports_dropped: u64,
    /// Approaches of one signal group that showed different lights in one frame (the most
    /// restrictive was used).
    pub light_disagreements: u64,
    /// Lights carried on inside a frame by their timers (green to yellow, yellow to red).
    pub lights_projected: u64,
    /// Hard brakes planned at a frame's first tick, by the vehicle's state then: holding a
    /// grant; a line ahead without one (refused at the settle); a line ahead without one (no
    /// request made); no line ahead (a leader).
    pub first_tick_hard: [u64; 4],
    /// 18.19: every hard brake, by tick of the frame (the 8th: the 8th and later) and by what
    /// changed for the vehicle at the frame's boundary, the first that applies: its route; its
    /// light at the boundary; a put, a placed or an exempt vehicle (itself or the one ahead);
    /// its light carried on by its timer inside the frame; nothing (`HARD_CAUSES`).
    pub hard_cause: [[u64; 5]; 8],
    /// The first hard brakes of the class "nothing" in a frame's first tick: (trip, tick).
    pub hard_nothing: [(u32, u64); 8],
    pub hard_nothing_n: u32,
    /// Requests refused (every tick and settle round), by why: light, conflict held, gap,
    /// room beyond, the movement beyond a short exit lane; the first five of the others, the
    /// last five of the settle's committed ones.
    pub refused_why: [u64; 10],
    /// Take-overs (18.2, 18.11): records that kept the step's state (hits), records taken
    /// from the record alone (misses), and vehicles the step held that had no record.
    pub cache_hits: u64,
    pub cache_misses: u64,
    pub cache_dropped: u64,
    /// Routes refreshed that differ from the one held (beyond extending a cut one), and the
    /// grants given back for them.
    pub routes_changed: u64,
    pub grants_trimmed: u64,
    /// Vehicles given the conservative rear of 18.10.
    pub rear_unknown: u64,
    /// Upstream rear holds held again by a kept relocation back (its rear back
    /// in a box further back it had left; `emb_move_back`).
    pub rear_up_held_again: u64,
    /// Upstream rear holds given up with their rear still in their box, every
    /// slot (`REAR_UP_MAX`) genuinely held (`Core::hold_rear_up`'s last resort; 0 for a chain
    /// the grant budget allows).
    pub rear_up_evicted: u64,
    /// E7 (19.5 and 19.7 completed for puts): grants given back because a put landed ahead.
    pub put_give_backs: u64,
    /// 23.5: vehicles marked host-moved.
    pub host_moved: u64,
    /// E12 (23.19): `relocate` calls that kept the vehicle and that built it anew; of the kept,
    /// those that overlap another at their new place (18.12), those that gave their own grants
    /// back (all or from one on), and the vehicles behind that gave theirs back.
    pub relocated_kept: u64,
    pub relocated_rebuilt: u64,
    pub relocated_overlapping: u64,
    /// CONTRACT 23.33: grants to a vehicle the host put over its line with no right, whose
    /// movement's conflicts were held only by the rears of vehicles behind it in its lane
    /// (a conflict the host made); and the frames such a vehicle ended still in a box
    /// conflict or an overlap (the overlaps those grants left).
    pub behind_grants: u64,
    pub behind_left: u64,
    /// CONTRACT 23.33 (corrected): vehicles the host put or moved where they could not stop
    /// behind what stands ahead, brought to rest at once.
    pub put_rested: u64,
    pub relocated_gave_back: u64,
    pub relocated_behind_gave_back: u64,
    /// S11 (a): grants conflicting with a box the host had just placed a vehicle in, given
    /// back (the holder could still stop) and kept (it could not: the host's, 18.12).
    pub host_conflict_gave_back: u64,
    pub host_conflict_kept: u64,
    /// Of `host_conflict_kept`: the holder was already in that movement's box, its rear was,
    /// or (out of a lane too short to stand in) it was past the line before; the rest could
    /// not stop.
    pub host_conflict_kept_inside: u64,
    /// S11 (diagnostics): requests refused because a conflicting movement is held (the
    /// grant test's 2), and per such refusal each vehicle holding a held conflicting movement:
    /// in its box (`[moving, standing]`), only its rear in the box, or before its line with
    /// the grant (`[moving, standing]`); the occupancy found in none of these (a chain's
    /// grant held further back). Cumulative: a frame's totals are the difference across it.
    pub conflict_refusals: u64,
    pub holder_box: [u64; 2],
    pub holder_rear: u64,
    pub holder_line: [u64; 2],
    pub holder_elsewhere: u64,
    /// Of the holders before their line: re-placed by the host since the last frame's ticks
    /// (`put`, `relocate` kept or rebuilt); and by the frames each has held that grant
    /// without entering, this frame counted (1, 2 to 4, 5 to 16, 17 or more), of all and of
    /// the standing.
    pub holder_line_replaced: u64,
    pub holder_line_frames: [u64; 4],
    pub holder_line_standing_frames: [u64; 4],
    /// E14 (`StepParams::held_back_give_back`): vehicles `relocate` kept behind where the step
    /// had them that gave back their first grant (and the grants after it) because they could
    /// stop for it; of those, granted again within 1, 2 to 4, 5 to 16, 17 or more frames (this
    /// frame counted). Also in `relocated_gave_back`.
    pub held_back_gave_back: u64,
    pub held_back_regranted: [u64; 4],
    /// 23.27 (a), (g): records whose front, carried `front_m` forward, stayed past a road
    /// lane's line, standing (imported where they are, no right); was carried out of a box
    /// onto its exit lane; across a plain node onto the next lane; moving past its line into
    /// the box of the movement its route takes (23.24: it cannot stop).
    pub import_over_line: u64,
    pub import_box_to_exit: u64,
    pub import_plain_node: u64,
    pub import_moving_into_box: u64,
    /// 23.27 (e): `relocate` calls kept across a lane's end (the host's position on another
    /// lane or box than the front: on the lane with the front in the box, or in a box with
    /// the front beyond it); and of the kept, those the host held with the front before the
    /// line of the box the step had it in (put back onto that lane, holding nothing in that box: 23.37 (a)).
    pub relocated_across_end: u64,
    pub relocated_unentered: u64,
    /// CONTRACT 23.37 (c): entries given back (the host gave a vehicle back with its front on
    /// the lane before the line of the box the step had it in, or standing past that line,
    /// behind where the step had it: it then holds nothing in that box), and of them those
    /// given back again (the second time or later on the same lane).
    pub entries_given_back: u64,
    pub entries_given_back_again: u64,
    /// E19 (CONTRACT 23.32), the step's own routes: plans made for vehicles with a stop, and
    /// of them those that changed the segment beyond the junction ahead; plans that wanted to
    /// change it and kept it because the vehicle could reach that box within one frame
    /// (23.32 (g)); turn choices and looks held back so; changes of it let through for a
    /// vehicle at its line whose lane does not reach the segment named (it then waited for
    /// the hand-back); its requests withheld meanwhile (per tick).
    pub own_plans: u64,
    pub own_next_changed: u64,
    pub own_plan_held: u64,
    pub own_turn_held: u64,
    /// E19: plans dropped at their apply because a right was granted (or a node passed)
    /// after they were built; the vehicle plans again.
    pub own_plan_stale: u64,
    pub own_free_next: u64,
    /// E19: new stops from the host (planned at once), routes sent for the step's vehicles
    /// that named no new stop (ignored), plans that found no way to the stop, and the route
    /// hand-back records given.
    pub own_new_stops: u64,
    pub own_routes_ignored: u64,
    pub own_unreachable: u64,
    pub own_routes_out: u64,
    /// E19, CONTRACT 23.32 (h), the host's checks of the hand-back (both must stay 0): lists
    /// shorter than the record that do not end in the stop's segment and direction; lists
    /// whose first segment is not the one of the hand-back place (a box place: the segment
    /// it came from). And plans whose stop lies on a road closed to the trip (v1.0: reached
    /// from a closed road only).
    pub own_out_short_not_at_stop: u64,
    pub own_out_first_not_here: u64,
    pub own_stop_closed: u64,
    /// v1.0: plans made from a road closed to the trip (where the host put the vehicle, 26.6),
    /// over the fewest closed roads out of it.
    pub own_start_closed: u64,
    /// E20 (CONTRACT 23.34 (e)), with the arrivals held: at the last frame boundary, the
    /// vehicles held at their stop that the host has not taken; the most at any boundary; the
    /// longest any was held untaken at a boundary (simulated microseconds since its first
    /// report).
    pub at_stop_now: u64,
    pub at_stop_max: u64,
    pub at_stop_longest_us: u64,
    /// E20: arrivals the host took (`arrival_taken`); reports of a vehicle still held at its
    /// stop at a frame's start (not in `reached`); stops the step completed (it drove the
    /// vehicle the last of the way to its point and stood it there: a reach of 0 in the next
    /// frame, or within one tick's move); vehicles never reported because they were past
    /// their point by more than one tick's move when first on its lane's stretch (rule 3).
    pub arrivals_taken: u64,
    pub reached_again: u64,
    pub stops_completed: u64,
    pub past_stop: u64,
    /// E20: of `arrivals_taken`, those whose vehicle the step no longer held at its stop when
    /// the host took it (its arrival was history the host's record did not carry: a record
    /// moved, by the host's writer, where the arrival is not inferred again); taken all the
    /// same (23.34 (b): the host's word ends the trip in the step).
    pub arrivals_taken_unheld: u64,
    /// E19: vehicles whose route a mid-session `build_embedded` cut (a segment of it gone or
    /// no longer joined), asked to plan again by themselves.
    pub own_rebuild_cut: u64,
    /// E19 (23.33's report): applied plans whose route goes round a loop on a segment whose
    /// lanes are shorter than the vehicle (both of its directions on the route).
    pub own_short_loops: u64,
    /// The cost item (2026-12-08): take-overs, and the misses whose vehicle kept the plan the
    /// step held for its trip (the same stop, its place still on it).
    pub take_overs: u64,
    pub own_plans_kept: u64,
    /// CONTRACT 23.38 (c): arrivals at a stop whose segment the vehicle had driven in the
    /// other direction since the stop was given (it passed it and came back), and those of
    /// them on a segment the dataset marks as reached from either direction (15.5); not
    /// counted there: those that were in that other direction of it when the stop was given
    /// (placed there, or given the stop there), all and on marked segments.
    pub own_pass_back: u64,
    pub own_pass_back_marked: u64,
    pub own_pass_back_start: u64,
    pub own_pass_back_start_marked: u64,
    /// CONTRACT 23.38 (a): applied plans to a stop given with `either_direction` that end at
    /// the point abreast in the other direction (not the one the host named).
    pub own_plans_across: u64,
    /// CONTRACT 23.38 (f): `route_again` calls taken (the trip's route is given again).
    pub own_routes_again: u64,
    /// CONTRACT 23.39 (a): stops given to a vehicle of the step's that had none (from then on
    /// one the step plans).
    pub own_stops_given_later: u64,
    /// CONTRACT 23.40 (c): at each frame's start, the vehicles reported within their reach in
    /// an earlier frame, not taken, and not standing at their point (they drive on to it by
    /// the ordinary rules), summed over frames; those taken before the frame's first tick are
    /// not counted. And the times a vehicle stood short of its point, held, was let drive on
    /// because the way to its point had come free (23.40 (b)).
    pub reach_not_taken: u64,
    pub stand_short_freed: u64,
    /// CONTRACT 23.41 (a): at each frame's start, the vehicles held at their stop whose stop's
    /// point lies beyond their lane's end (reached at the lane's end: they cannot come nearer),
    /// summed over frames; those taken before the frame's first tick are not counted.
    pub at_stop_beyond_lane: u64,
}

/// E20 (CONTRACT 23.34): a vehicle's arrival at its stop (`Emb::arr`). Not reported yet.
pub(crate) const ARR_NONE: u8 = 0;
/// Reported within its reach (above 0); driven by the ordinary rules to its point (23.40 (a):
/// behind its leader, to the kerb lane when an ordinary lane change is free), in this frame and,
/// not taken, in every later one; the step stands it at its point once there (or within one
/// tick's move of it).
pub(crate) const ARR_DRIVING: u8 = 1;
/// Reported at a reach of 0 in this frame: moved no further until the next frame's first
/// tick, which completes the stop.
pub(crate) const ARR_FROZEN: u8 = 2;
/// At rest at its point, or short of it where its way was blocked (or past it where it stopped).
/// Short of it, it drives on (`ARR_DRIVING`) once the way is free (23.40 (b)).
pub(crate) const ARR_STANDING: u8 = 3;
/// Past its point by more than one tick's move, never reported (counted once).
pub(crate) const ARR_PASSED: u8 = 4;
/// E20: a reported vehicle slower than `standing_speed` this near its point (m) is stood
/// at it (the law closes the last of a gap ever more slowly); and one stopped this near it
/// behind the vehicle ahead stands at its stop.
const STOP_SNAP_M: f32 = 0.5;
/// CONTRACT 23.39 (c): a stop reachable from either direction (23.38) given again with its
/// two points, in either order, each within this of the point held (m), is the same stop. The
/// host's arithmetic of the point abreast (27.13, the shares of the two kerb lanes' lengths)
/// rounds otherwise than the step's: in `f32` well under a millimetre on a kilometre's lane.
/// 0.05 m is the host writer's stop margin. A constant, not a `StepParams` field: the host
/// pins the parameters' digest.
const STOP_PAIR_TOL_M: f32 = 0.05;
/// CONTRACT 23.44: the length of a box whose movement the host gives no length (0 or less):
/// the dataset's own form for a turn in place, a bend or a turn back of 1 mm. A constant, as
/// above: the host pins the parameters' digest.
pub(crate) const IN_PLACE_M: f32 = 0.001;

/// E19: the next segments last handed back for a vehicle (or given with it by the host):
/// the node of its hand-back place then (for a box place, its exit's), and the segments.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct SentRoute {
    pub(crate) base: u32,
    pub(crate) len: u8,
    pub(crate) segs: [u32; MAX_NEXT],
}

impl Default for SentRoute {
    fn default() -> Self {
        Self {
            base: NONE,
            len: 0,
            segs: [NONE; MAX_NEXT],
        }
    }
}

/// `why`: what a trip was last handed back with, and when.
#[derive(Clone, Copy, Debug)]
pub(crate) struct HbLast {
    trip: u32,
    at: SimTime,
    lane: u32,
    s: f32,
    v: f32,
}

/// The embedded mode's state (sized at `build_embedded`).
#[derive(Debug, Default)]
pub struct Emb {
    pub on: bool,
    /// E18 (CONTRACT 23.31): the junctions given by `set_own_signals`, read at each
    /// `build_embedded`.
    own_want: Vec<u32>,
    /// Per signal: its lights are the step's own (23.31 (a)); whether any is.
    pub(crate) own: Vec<bool>,
    pub(crate) own_any: bool,
    /// The host put or took a vehicle since the lists were built.
    pub lists_dirty: bool,
    /// The last tick of the lane-change window (CONTRACT 12.7).
    pub win_last: u64,
    /// The first tick of the current frame.
    pub frame_tick: u64,
    /// Per junction: its approaches' nodes, `app_node[app_off[j] .. app_off[j + 1]]` in the
    /// order of the network's `approaches` (`NONE`: not on the network).
    /// 23.7: per lane, a box whose movement the host gives with no length (a bend, a turn back
    /// at a dead end): a vehicle in it is handed back on its exit lane at offset 0. 23.44: such
    /// a box is `IN_PLACE_M` long, not its curve.
    no_length: Vec<bool>,
    app_off: Vec<u32>,
    app_node: Vec<u32>,
    /// Per node: the (junction, approach) it is, or `(NONE, NONE)`.
    node_app: Vec<(u32, u32)>,
    node_demand: Vec<bool>,
    demands: Vec<ApproachDemand>,
    reports: Vec<Report>,
    /// `why` (diagnostics): the last `WHY_EVENTS` events of all trips (a ring; `why_head`
    /// is the next to overwrite once full).
    why_ring: Vec<(u32, TripEvent)>,
    why_head: usize,
    /// `why`: per trip held at the last frame boundary, in trip order, what it was last
    /// handed back with (a host-moved vehicle keeps the entry of its last hand-back); and the
    /// spare buffer the next boundary's list is built in.
    hb_last: Vec<HbLast>,
    hb_spare: Vec<HbLast>,
    /// The tick of the last boundary `hb_last` was taken at (`u64::MAX`: none).
    hb_tick: u64,
    /// CONTRACT 23.35, per slot: the last tick that changed its place (a move or a lane
    /// change), the tick count when the host last gave it (a take-over from the record, a
    /// `put`, a `relocate`), and the last tick its result was computed (`why`).
    pub(crate) moved_tick: Vec<u64>,
    given_tick: Vec<u64>,
    pub(crate) eval_tick: Vec<u64>,
    /// Per signal and group: a light was given in this frame.
    light_set: Vec<[bool; 2]>,
    /// Per slot: the grants before the settle (measures).
    snap: Vec<([u32; MAX_COMMITS], u8)>,
    /// Per lane: the nearest last-exit candidate of the settle (metres driven, trip).
    exit_best: Vec<(f32, u32)>,
    /// Per slot: compute its request in the settle's next round; its grants before it.
    ask: Vec<bool>,
    tmp: Vec<u8>,
    /// (trip, slot) sorted, for take-overs.
    import_order: Vec<(u32, u32)>,
    /// Vehicles exempt from the overlap checker now (`flag::EMB_HOST_OVERLAP`).
    pub(crate) exempt: u32,
    /// 18.2: the cache is not used (a measure: every frame from the record alone).
    pub no_cache: bool,
    /// Per slot: the host's key (18.11), packed.
    pub(crate) key: Vec<u64>,
    /// (key, slot) sorted, for a take-over.
    key_ix: Vec<(u64, u32)>,
    /// Per slot: kept by the take-over under way.
    hit: Vec<bool>,
    /// Per slot: its grants are decided again at the next frame's start; any such slot.
    pend: Vec<bool>,
    pend_any: bool,
    /// Ticks ran since the last frame's reports started.
    ran: bool,
    /// Every vehicle is decided again at the next frame's start (a take-over without hits).
    settle_all: bool,
    /// Mid-session `build_embedded` kept live vehicles; the next `emb_settle` marks any
    /// overlaps created by shortened lane lengths exempt (18.12).
    rebuild_settle: bool,
    /// 18.19 (measures): per signal and group, the light changed at this frame's boundary /
    /// was carried on by its timer in this frame; the lights before the boundary; per slot,
    /// its route changed at the boundary.
    light_changed: Vec<[bool; 2]>,
    light_proj: Vec<[bool; 2]>,
    light_prev: Vec<[Light; 2]>,
    route_new: Vec<bool>,
    /// E6: per slot, the route last given in `begin_frame` and what the held route was
    /// computed from (`RouteMemo`): the same route again from the same inputs changes nothing.
    route_last: Vec<SavedRoute>,
    route_memo: Vec<RouteMemo>,
    /// E8: per slot, the host's exit-lane table (valid with `flag::EMB_EXIT_TABLE`).
    pub exit: Vec<ExitTable>,
    /// 18.17: between `begin_frame` and the next take-over or `begin_frame`.
    in_frame: bool,
    /// 18.21: the number the next vehicle the host gives gets (`Veh::given`).
    given_next: u64,
    /// 18.20: the puts placed and not yet in the lane lists, in the order given; per slot,
    /// whether it waits there.
    put_list: Vec<u32>,
    put_wait: Vec<bool>,
    /// E12: per slot, its odometer at the current frame's first tick (or at its placement
    /// after it): `relocate`'s measure of what the step moved it in the last frame; taken at
    /// the first tick after `begin_frame`.
    pub(crate) odo_mark: Vec<f64>,
    pub(crate) mark_due: bool,
    /// E12: the vehicles kept by `relocate` since the last phase, settled with the puts.
    moved_list: Vec<u32>,
    /// S11 (a): the slots placed by the host since the last test of the grants against them
    /// (puts, take-over records); per movement, the test's number when a placed vehicle is in
    /// its box (or its rear).
    placed: Vec<u32>,
    mov_mark: Vec<u32>,
    /// S11 (diagnostics): per slot, the tick of its last placement by the host (`put`,
    /// `relocate`; `u64::MAX`: none); the first grant it held before its line at the last
    /// frame boundaries and at how many of them in a row.
    placed_tick: Vec<u64>,
    hold_mov: Vec<u32>,
    hold_n: Vec<u16>,
    /// Per slot: in `placed` (each slot once: the list is bounded by the slots, CONTRACT
    /// 23.26); in `moved_list` (1), and moved behind where the step had it (2).
    placed_in: Vec<bool>,
    moved_mark: Vec<u8>,
    /// E14: per slot, its grant was given back held back by the host: its next request is
    /// ordered after every other of its class at its junction (it asks again now), once;
    /// the frame of that give-back (`u64::MAX`: none pending), for the count of re-grants.
    pub(crate) regiven: Vec<bool>,
    pub(crate) regiven_frame: Vec<u64>,
    /// CONTRACT 23.37: per slot, the entries the host gave back (`back_n`) and the lane it
    /// gave it back on (`back_lane`); the count holds while the vehicle is on that lane.
    pub(crate) back_n: Vec<u16>,
    pub(crate) back_lane: Vec<u32>,
    /// 23.27: per slot, the lane and offset (bits) of the front where the host last gave the
    /// vehicle, and the place it gave (handed back as given while the front stays there).
    given_at: Vec<(u32, u32)>,
    pub(crate) given_place: Vec<Place>,
    /// 23.7, 23.27: per slot, a zero-length plain-join movement skipped directly by
    /// `emb_front_of` (without traversing its geometric box length), or `NONE` when the
    /// vehicle drove through the box in `tick_move`.
    pub(crate) plain_mov: Vec<u32>,
    mov_gen: u32,
    /// Per road lane: the movements into it that a rear not known holds,
    /// `into_movs[into_off[l] .. into_off[l + 1]]`.
    pub(crate) into_off: Vec<u32>,
    pub(crate) into_movs: Vec<u32>,
    /// E19 (CONTRACT 23.32 (a), (h)): the host's record length as last given (0: the routes
    /// are the host's; read by `build_embedded`), and as built: the routes of vehicles with a
    /// stop are the step's own, handed back `record_len` segments long.
    pub own_routes_set: u8,
    pub own_routes: bool,
    pub record_len: u8,
    /// E19: per slot (with own routes only), the segments last handed back, and the road
    /// types of its stop (23.32 (h)).
    pub(crate) route_sent: Vec<SentRoute>,
    pub(crate) mask: Vec<u64>,
    /// CONTRACT 23.38: per slot (with own routes only), its stop given with
    /// `either_direction` ([`StopAlt`]), and the directions of its stop's segment it has
    /// driven since the stop was given (bit `node & 1`; the one it was in when given, bit
    /// `2 + (node & 1)` as well).
    pub(crate) stop2: Vec<StopAlt>,
    pub(crate) passed: Vec<u8>,
    /// CONTRACT 23.38 (c): per segment index, a seat group on it is reached from either
    /// direction (15.5).
    pub(crate) seg_either: Vec<bool>,
    /// The cost item (2026-12-08): per take-over record, the plan of the vehicle of its trip
    /// the take-over let go (a miss), valid for the take-over numbered `keep_stamp`.
    pub(crate) keep: Vec<crate::own_routes::KeptPlan>,
    pub(crate) keep_stamp: u64,
    /// E19: the ticks of the last whole frame (the hold of 23.32 (g) looks one frame ahead).
    pub(crate) frame_len: u64,
    /// E20 (CONTRACT 23.34): the arrivals are not held (`set_hold_arrivals(false)`; read by
    /// `build_embedded`), and as built: held.
    hold_off_set: bool,
    pub(crate) hold: bool,
    /// E20: per slot, its stop's reach (`Stop::reach_before_m`), its arrival (`ARR_*`), and
    /// the tick and time of its first report.
    pub(crate) reach: Vec<f32>,
    pub(crate) arr: Vec<u8>,
    pub(crate) arr_tick: Vec<u64>,
    pub(crate) arr_at: Vec<SimTime>,
    /// E20: the tick of the last frame start whose reports were made (a second `begin_frame`
    /// with no tick between reports nothing again).
    at_stop_reported: Option<u64>,
    /// E20: where in `reports` the last frame start's reports of held vehicles are (the tick,
    /// from, to): `arrival_taken` before that frame's first tick withdraws its trip's.
    again: (u64, usize, usize),
    pub stats: EmbStats,
}

/// A host route as the step holds it (see `Core::emb_route_calc`).
#[derive(Clone, Copy)]
pub(crate) struct RouteCalc {
    nodes: [u32; ROUTE_MAX],
    len: usize,
    /// The route starts at its segment.
    pub(crate) ok: bool,
    cut: bool,
    stop: bool,
    dest_node: u32,
    dest_off: f32,
    /// E20: the stop's reach (`STOP_REACH_PRESENT` without a stop).
    reach: f32,
    /// CONTRACT 23.38 (a): with `either_direction` (and the step's own routes), the front's
    /// offset of the point abreast on `dest_node ^ 1`.
    alt: Option<f32>,
}

/// CONTRACT 23.38 (a): a vehicle's stop given with `either_direction`: the front's offsets of
/// the host's point and of the point abreast in the other direction, and the one its
/// `dest_node`/`dest_off` are now (0 the host's, 1 the other; [`StopAlt::NO`]: a stop of
/// one direction, the vehicle's own `dest_node`/`dest_off` only).
#[derive(Clone, Copy, Debug)]
pub(crate) struct StopAlt {
    pub(crate) host_off: f32,
    pub(crate) alt_off: f32,
    pub(crate) side: u8,
}

impl StopAlt {
    pub(crate) const NO: u8 = u8::MAX;
}

impl Default for StopAlt {
    fn default() -> Self {
        Self {
            host_off: 0.0,
            alt_off: 0.0,
            side: Self::NO,
        }
    }
}

/// 23.27 (a): a host position carried forward to the front (`Core::emb_front_of`).
#[derive(Clone, Copy)]
struct Carried {
    lane: u32,
    s: f32,
    /// The movement the rear is in, where the front was carried out of a box or across a
    /// plain node; else `NONE`.
    rear: u32,
    /// The front stays past a road lane's line (23.27 (g)).
    over: bool,
    /// Carried across a plain node (23.7) onto the lane the route takes.
    plain: bool,
    /// The zero-length plain-join movement skipped by `emb_front_of`, or `NONE`.
    plain_mov: u32,
}

/// `relocate`'s test (`Core::emb_keeps`).
enum Keeps {
    /// The same vehicle: its slot, its front, and whether the host's position is on another
    /// lane than the front (23.27 (e): across a lane's end).
    Kept(usize, Carried, bool),
    /// The same vehicle, the host holding its front before the line of the box the step had
    /// it in (23.27 (e)): it goes back onto that lane holding nothing in that box (23.37 (a)): `relocate` gives
    /// back what `Core::emb_unenter` puts back. Wherever on that lane, at rest or moving.
    Unentered(usize, Carried),
    No,
}

/// What an `EMB_OVER_LINE` vehicle finds where it would enter its box (`Core::emb_over_line`).
#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum OverLine {
    /// Nothing there.
    Clear,
    /// Only vehicles the host has behind it (CONTRACT 23.33): it goes, past them.
    Passes,
    /// A vehicle it would overlap or jump ahead of: it waits.
    Blocked,
}

/// Why a vehicle is exempt from the overlap checker (18.12).
#[derive(Clone, Copy)]
enum Overlap {
    Put,
    TakeOver,
    NoRoomBehind,
    Relocated,
    Behind,
}

/// Places equal to the bit (offsets compared by their bits).
impl Emb {
    /// The held route of slot `i` was written by someone else: the memo no longer holds.
    pub(crate) fn route_forget(&mut self, i: usize) {
        if let Some(m) = self.route_memo.get_mut(i) {
            m.valid = false;
        }
    }

    /// Diagnostics (E16): exact heap capacity in bytes owned by `Emb`.
    pub(crate) fn heap_bytes(&self) -> usize {
        fn b<T>(v: &Vec<T>) -> usize {
            v.capacity() * std::mem::size_of::<T>()
        }
        b(&self.no_length)
            + b(&self.app_off)
            + b(&self.app_node)
            + b(&self.node_app)
            + b(&self.node_demand)
            + b(&self.demands)
            + b(&self.reports)
            + b(&self.why_ring)
            + b(&self.hb_last)
            + b(&self.hb_spare)
            + b(&self.moved_tick)
            + b(&self.given_tick)
            + b(&self.eval_tick)
            + b(&self.light_set)
            + b(&self.snap)
            + b(&self.exit_best)
            + b(&self.ask)
            + b(&self.tmp)
            + b(&self.import_order)
            + b(&self.key)
            + b(&self.key_ix)
            + b(&self.hit)
            + b(&self.pend)
            + b(&self.light_changed)
            + b(&self.light_proj)
            + b(&self.light_prev)
            + b(&self.route_new)
            + b(&self.route_last)
            + b(&self.route_memo)
            + b(&self.exit)
            + b(&self.put_list)
            + b(&self.put_wait)
            + b(&self.odo_mark)
            + b(&self.moved_list)
            + b(&self.own_want)
            + b(&self.own)
            + b(&self.placed)
            + b(&self.mov_mark)
            + b(&self.placed_tick)
            + b(&self.hold_mov)
            + b(&self.hold_n)
            + b(&self.placed_in)
            + b(&self.moved_mark)
            + b(&self.regiven)
            + b(&self.regiven_frame)
            + b(&self.back_n)
            + b(&self.back_lane)
            + b(&self.given_at)
            + b(&self.given_place)
            + b(&self.plain_mov)
            + b(&self.into_off)
            + b(&self.into_movs)
            + b(&self.route_sent)
            + b(&self.mask)
            + b(&self.stop2)
            + b(&self.passed)
            + b(&self.seg_either)
            + b(&self.keep)
    }
}

/// What a held route was computed from (`Emb::route_memo`).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct RouteMemo {
    valid: bool,
    passed: bool,
    skip: u8,
    pos: u8,
    len: u8,
    lane: u32,
    /// `stop_here + 1.0` when `lane` is a road lane of `route.stop`'s node; `+inf` otherwise
    /// (when `+inf`, `passed_here` does not affect `emb_route_calc`).
    stop_thresh: f32,
}

/// Compact cache-line-aligned copy of a host [`Route`] (`len`, `stop`, and `next[0..13]` all sit
/// in the first 64 bytes so unchanged-route checks touch one cache line for typical routes).
#[derive(Clone, Copy, Debug)]
struct SavedRoute {
    len: u8,
    has_stop: bool,
    stop_dir: u8,
    stop_seg: u32,
    stop_off_bits: u32,
    stop_reach_bits: u32,
    next: [u32; MAX_NEXT],
}

impl Default for SavedRoute {
    fn default() -> Self {
        Self {
            len: 0,
            has_stop: false,
            stop_dir: 0,
            stop_seg: 0,
            stop_off_bits: 0,
            stop_reach_bits: 0,
            next: [u32::MAX; MAX_NEXT],
        }
    }
}

impl SavedRoute {
    #[inline]
    fn from_route(r: &Route) -> Self {
        let mut out = Self {
            len: r.len,
            has_stop: false,
            stop_dir: 0,
            stop_seg: 0,
            stop_off_bits: 0,
            stop_reach_bits: 0,
            next: [u32::MAX; MAX_NEXT],
        };
        if let Some(st) = r.stop {
            out.has_stop = true;
            out.stop_dir = st.direction.index() as u8;
            out.stop_seg = st.segment;
            out.stop_off_bits = st.offset_m.to_bits();
            out.stop_reach_bits = st.reach_before_m.to_bits();
        }
        let n = (r.len as usize).min(MAX_NEXT);
        out.next[..n].copy_from_slice(&r.next[..n]);
        out
    }

    #[inline]
    fn matches(&self, r: &Route) -> bool {
        if self.len != r.len {
            return false;
        }
        match r.stop {
            None => {
                if self.has_stop {
                    return false;
                }
            }
            Some(st) => {
                if !self.has_stop
                    || self.stop_seg != st.segment
                    || self.stop_dir != st.direction.index() as u8
                    || self.stop_off_bits != st.offset_m.to_bits()
                    || self.stop_reach_bits != st.reach_before_m.to_bits()
                {
                    return false;
                }
            }
        }
        let n = (r.len as usize).min(MAX_NEXT);
        self.next[..n] == r.next[..n]
    }
}

fn same_place(a: Place, b: Place) -> bool {
    match (a, b) {
        (
            Place::Road {
                segment: s1,
                direction: d1,
                lane: l1,
                offset_m: o1,
            },
            Place::Road {
                segment: s2,
                direction: d2,
                lane: l2,
                offset_m: o2,
            },
        ) => s1 == s2 && d1 == d2 && l1 == l2 && o1.to_bits() == o2.to_bits(),
        (
            Place::Box {
                junction: j1,
                turn: t1,
                offset_m: o1,
            },
            Place::Box {
                junction: j2,
                turn: t2,
                offset_m: o2,
            },
        ) => j1 == j2 && t1 == t2 && o1.to_bits() == o2.to_bits(),
        _ => false,
    }
}

/// The host of the embedded mode is never asked (the hand-over is the host's, 12.9).
struct NoHost;
impl Host for NoHost {
    fn accepts(&mut self, _now: SimTime, _trip: TripId, _g: SeatGroupId) -> bool {
        true
    }
}

fn restrictive(l: Light) -> u8 {
    match l {
        Light::Green => 0,
        Light::Yellow => 1,
        Light::Red => 2,
    }
}

/// Resets `v` to `len` copies of `val`, reusing its allocation when possible.
#[inline]
fn reset_vec<T: Clone>(v: &mut Vec<T>, len: usize, val: T) {
    if v.len() == len {
        v.fill(val);
    } else {
        v.clear();
        v.resize(len, val);
    }
}

/// Clears `v` and ensures it has capacity for at least `min_cap` elements without shrinking.
#[inline]
fn reset_cap<T>(v: &mut Vec<T>, min_cap: usize) {
    v.clear();
    if v.capacity() < min_cap {
        v.reserve_exact(min_cap);
    }
}

impl Core {
    pub fn emb_stats(&self) -> EmbStats {
        self.emb.stats
    }

    /// CONTRACT 18.2: with `false` the step keeps no cache and starts every frame from the
    /// record alone (a measure; the contract's mode keeps the cache).
    pub fn emb_set_cache(&mut self, on: bool) {
        self.emb.no_cache = !on;
    }

    /// E12 (diagnostics): the history of the vehicle of `trip` the step holds: how long it
    /// has stood (s), how many grants it holds, and whether it stood through its green.
    pub fn emb_history(&self, trip: TripId) -> Option<(f32, u8, bool)> {
        let i = self.emb_find(trip.0)?;
        let v = &self.veh[i];
        Some((v.stand_s, v.ncommit, v.flags & flag::STOOD_GREEN != 0))
    }

    /// E15 (diagnostics): `relocate` would keep the vehicle of `r` (the same vehicle by 23.19
    /// and 23.27 (e)) rather than build it anew.
    #[doc(hidden)]
    pub fn emb_relocate_keeps(&self, r: &VehicleImport) -> bool {
        !matches!(self.emb_keeps(r), Keeps::No)
    }

    /// The slot holding `trip` (binary search in the processing order, sorted by trip id).
    fn emb_find(&self, trip: u32) -> Option<usize> {
        let veh = &self.veh;
        let k = self
            .lists
            .order
            .partition_point(|&x| veh[x as usize].trip.trip.0 < trip);
        let &i = self.lists.order.get(k)?;
        (self.veh[i as usize].trip.trip.0 == trip && self.veh[i as usize].phase == Phase::Driving)
            .then_some(i as usize)
    }

    /// Fast slot lookup for ascending `TripId` streams (as `handback` produces): checks a short
    /// sequential window from `*cursor` before falling back to binary search.
    #[inline]
    fn emb_find_cursor(&self, trip: u32, cursor: &mut usize) -> Option<usize> {
        let order = &self.lists.order;
        let n = order.len();
        let veh = &self.veh;
        let mut k = *cursor;
        let end = (k + 8).min(n);
        while k < end {
            let i = order[k] as usize;
            let t = veh[i].trip.trip.0;
            if t == trip {
                *cursor = k + 1;
                return (veh[i].phase == Phase::Driving).then_some(i);
            }
            if t > trip {
                break;
            }
            k += 1;
        }
        let k = order.partition_point(|&x| veh[x as usize].trip.trip.0 < trip);
        let &i = order.get(k)?;
        let i = i as usize;
        if veh[i].trip.trip.0 == trip {
            *cursor = k + 1;
            (veh[i].phase == Phase::Driving).then_some(i)
        } else {
            *cursor = k;
            None
        }
    }

    /// The movement of turn `turn` of junction `junction`, or `NONE`.
    pub(crate) fn emb_mov(&self, junction: u32, turn: u32) -> u32 {
        let Some(j) = self.net.junctions.get(junction as usize) else {
            return NONE;
        };
        (j.mov_off..j.mov_off + j.mov_len)
            .find(|&m| self.net.movements[m as usize].turn == turn)
            .unwrap_or(NONE)
    }

    /// The lane and offset of a place on the network.
    fn emb_lane_of(&self, place: Place) -> Option<(u32, f32)> {
        let (lane, s) = match place {
            Place::Road {
                segment,
                direction,
                lane,
                offset_m,
            } => {
                if segment as usize >= self.net.segment_ids.len() {
                    return None;
                }
                let node = Net::node_of(segment as usize, direction);
                if lane >= self.net.node_lanes[node as usize] {
                    return None;
                }
                (self.net.lane_of(node, lane), offset_m)
            }
            Place::Box {
                junction,
                turn,
                offset_m,
            } => {
                let m = self.emb_mov(junction, turn);
                if m == NONE {
                    return None;
                }
                (self.net.movements[m as usize].lane, offset_m)
            }
            _ => return None,
        };
        if lane == NONE || !s.is_finite() {
            return None;
        }
        let l = &self.net.lanes[lane as usize];
        // 23.6, 23.10: on a road lane any offset is accepted, before its start (the body
        // reaching into the box behind, 18.10) and beyond its stop value (past the line, as
        // the host has at a dead end's turn back). A box keeps its own length.
        (!l.is_box() || (s >= 0.0 && s <= l.length)).then_some((lane, s))
    }

    /// 23.27: how far the host's position lies behind the front (the pose's own point).
    pub(crate) fn emb_back_m(ty: &traffic_contract::VehicleType) -> f32 {
        if ty.front_m > 0.0 && ty.front_m < ty.length_m {
            ty.front_m
        } else {
            ty.length_m * 0.5
        }
    }

    /// 23.27 (a), the import: the front of a vehicle whose host position is `s` on `lane`,
    /// carried `back` metres forward along its path: through a box onto its exit lane; out of
    /// a road lane into `via` (the step's own box of a vehicle `relocate` finds there), across
    /// a plain node (a movement of no length, 23.7) onto the lane its route takes, or, if it
    /// is `moving` (past its line and unable to stop, 23.24), into the box of the movement its
    /// route takes. A standing front past a road lane's line stays there (23.27 (g): imported
    /// where it is, no right). Returns the lane, the offset, the movement its rear is in (or
    /// `NONE`), and whether the front stays past the line.
    fn emb_front_of(
        &self,
        lane: u32,
        s: f32,
        back: f32,
        route: &Route,
        via: u32,
        moving: bool,
    ) -> Carried {
        let mut c = Carried {
            lane,
            s: s + back,
            rear: NONE,
            over: false,
            plain: false,
            plain_mov: NONE,
        };
        // The route's segments are the host's from its position: one per road lane's end.
        let mut ends = 0usize;
        for _ in 0..4 {
            let l = self.net.lanes[c.lane as usize];
            if c.s <= l.length {
                break;
            }
            if l.is_box() {
                c.rear = l.movement;
                c.s -= l.length;
                c.lane = self.net.movements[l.movement as usize].to_lane;
                continue;
            }
            let (m, plain) = if via != NONE && self.net.movements[via as usize].from_lane == c.lane
            {
                (via, false)
            } else {
                self.emb_route_mov(c.lane, route, ends)
            };
            ends += 1;
            if m == NONE || !(plain || moving || m == via) {
                c.over = true;
                break;
            }
            c.s -= l.length;
            if plain {
                c.rear = m;
                c.lane = self.net.movements[m as usize].to_lane;
                c.plain = true;
                c.plain_mov = m;
            } else {
                // Keep a recorded plain join when a short road after it carries the front
                // straight into the next box (matches `tick_move`, which retains `rear_mov`
                // while inside the box).
                if !c.plain {
                    c.rear = NONE;
                }
                c.lane = self.net.movements[m as usize].lane;
            }
        }
        c
    }

    /// The movement out of road lane `lane` toward the `k`-th segment of `route` (the step's
    /// own choice among several), and whether it has no length (23.7); `NONE` if none.
    fn emb_route_mov(&self, lane: u32, route: &Route, k: usize) -> (u32, bool) {
        let Some(&seg) = route.next_segments().get(k) else {
            return (NONE, false);
        };
        let toward = |m: &u32| {
            let mv = &self.net.movements[*m as usize];
            self.net.node_segment[self.net.lanes[mv.to_lane as usize].node as usize] == seg
        };
        let movs = self.net.movements_of_lane(lane);
        let Some(&first) = movs.iter().find(|m| toward(m)) else {
            return (NONE, false);
        };
        if let Some(&m) = movs.iter().find(|m| {
            toward(m)
                && self
                    .emb
                    .no_length
                    .get(self.net.movements[**m as usize].lane as usize)
                    == Some(&true)
        }) {
            return (m, true);
        }
        let next = self.net.lanes[self.net.movements[first as usize].to_lane as usize].node;
        let m = follow::choose_movement(&self.net, lane, next, NONE);
        (if m == NONE { first } else { m }, false)
    }

    /// 23.27 (a), the hand-back: the host's position of vehicle `i`, `back` metres behind its
    /// front along the path it came by: its lane; before the lane's start, the box it came
    /// through; before that, the lane it left. Where the way back is not known (18.10's rear
    /// taken from a record) it stays on its lane, before the start (23.10).
    fn emb_back_along(&self, i: usize) -> (u32, f32) {
        let (lane, s, _) = self.emb_back_trace(i);
        (lane, s)
    }

    /// [`Self::emb_back_along`] plus any intermediate road node stepped past between the
    /// vehicle's current node and the returned host lane (`NONE` when at most one leg separates
    /// them).
    pub(crate) fn emb_back_trace(&self, i: usize) -> (u32, f32, u32) {
        let v = &self.veh[i];
        let (mut lane, mut s) = (v.lane, v.s - Self::emb_back_m(&v.trip.vehicle));
        if s >= 0.0 {
            return (lane, s, NONE);
        }
        let mut cur_node = NONE;
        let mut mid_node = NONE;
        // Up to 5 steps so two box+road hops across a short road never terminate inside a box
        // with a negative offset (`Box -> R1 -> M1 -> R0` or `R2 -> M2 -> R1 -> M1 -> R0`).
        for step in 0..5 {
            if s >= 0.0 {
                break;
            }
            let l = &self.net.lanes[lane as usize];
            let prev = if l.is_box() {
                self.net.movements[l.movement as usize].from_lane
            } else if step == 0 {
                let prev_box = if v.prev_lane != NONE {
                    v.prev_lane
                } else if v.rear_mov != NONE {
                    self.net.movements[v.rear_mov as usize].lane
                } else {
                    NONE
                };
                self.emb_previous_box(i, lane, prev_box)
            } else {
                // The front has crossed a short road into the next box or road. Follow a
                // recorded plain join first (works even when the short road has multiple inlets),
                // else an unambiguous plain join (e.g. after a cold import).
                let via_plain = if v.rear_mov != NONE {
                    let prev = self.net.movements[v.rear_mov as usize].lane;
                    if self.emb.no_length[prev as usize]
                        || self.net.lanes[prev as usize].length <= 0.001
                    {
                        self.emb_previous_box(i, lane, prev)
                    } else {
                        NONE
                    }
                } else {
                    NONE
                };
                if via_plain != NONE {
                    via_plain
                } else {
                    self.emb_before_plain_join(i, lane)
                }
            };
            if prev == NONE {
                break;
            }
            // Do not step into a box on the final iteration where we could not exit it if still
            // negative (a box handback offset must stay >= 0).
            if step == 4 && self.net.lanes[prev as usize].is_box() {
                break;
            }
            if step > 0 && !l.is_box() && l.node != NONE && mid_node == NONE {
                if cur_node == NONE {
                    let cur = &self.net.lanes[v.lane as usize];
                    cur_node = if cur.is_box() {
                        self.net.lanes[self.net.movements[cur.movement as usize].to_lane as usize]
                            .node
                    } else {
                        cur.node
                    };
                }
                if l.node != cur_node {
                    mid_node = l.node;
                }
            }
            lane = prev;
            s += self.net.lanes[prev as usize].length;
        }
        (lane, s, mid_node)
    }

    /// An earlier box can still carry the reference point after a lane change on its
    /// exit road. For a zero-length plain join: skip directly to `from_lane` only when
    /// `emb_front_of` skipped the box on import (`Emb::plain_mov`); when the vehicle drove
    /// through the box in `tick_move`, step into `prev` so its geometric length is restored
    /// without a backward handback jump.
    fn emb_previous_box(&self, i: usize, lane: u32, prev: u32) -> u32 {
        if prev == NONE || !self.net.lanes[prev as usize].is_box() {
            return NONE;
        }
        let box_lane = &self.net.lanes[prev as usize];
        let movement = &self.net.movements[box_lane.movement as usize];
        let zero_length = self.emb.no_length[prev as usize];
        let same_road =
            self.net.lanes[movement.to_lane as usize].node == self.net.lanes[lane as usize].node;
        if zero_length && same_road {
            if self.emb.plain_mov[i] == box_lane.movement {
                movement.from_lane
            } else {
                prev
            }
        } else if movement.to_lane == lane || (same_road && box_lane.length <= 0.001) {
            prev
        } else {
            NONE
        }
    }

    /// The movement history only reaches back one box. Across a second, plain join the
    /// incoming movement must be unambiguous. The dataset encodes some joins as 1 mm turns.
    fn emb_before_plain_join(&self, i: usize, lane: u32) -> u32 {
        let node = self.net.lanes[lane as usize].node;
        let mut incoming = self.net.movements_into(lane).iter().filter_map(|&m| {
            let movement = &self.net.movements[m as usize];
            let from = self.net.lanes[movement.from_lane as usize].node;
            (self.net.node_segment[from as usize] != self.net.node_segment[node as usize])
                .then_some(movement)
        });
        let Some(movement) = incoming.next() else {
            return NONE;
        };
        if incoming.next().is_some() {
            return NONE;
        }
        let box_lane = movement.lane as usize;
        if self.emb.no_length[box_lane] {
            if self.emb.plain_mov[i] == self.net.lanes[box_lane].movement {
                movement.from_lane
            } else {
                movement.lane
            }
        } else if self.net.lanes[box_lane].length <= 0.001 {
            movement.lane
        } else {
            NONE
        }
    }

    /// The place of `s` on `lane` (12.3, 12.8).
    fn emb_place_at(&self, lane: u32, s: f32) -> Place {
        let l = &self.net.lanes[lane as usize];
        if l.is_box() && self.emb.no_length.get(lane as usize) == Some(&true) {
            // 23.7: a movement of no length is never a place handed back: its exit lane at 0.
            let to = self.net.movements[l.movement as usize].to_lane;
            let t = &self.net.lanes[to as usize];
            Place::Road {
                segment: self.net.node_segment[t.node as usize],
                direction: if t.node.is_multiple_of(2) {
                    Direction::AToB
                } else {
                    Direction::BToA
                },
                lane: t.lane_no,
                offset_m: 0.0,
            }
        } else if l.is_box() {
            let m = &self.net.movements[l.movement as usize];
            Place::Box {
                junction: m.junction,
                turn: m.turn,
                offset_m: s,
            }
        } else if l.node != NONE {
            Place::Road {
                segment: self.net.node_segment[l.node as usize],
                direction: if l.node.is_multiple_of(2) {
                    Direction::AToB
                } else {
                    Direction::BToA
                },
                lane: l.lane_no,
                offset_m: s,
            }
        } else {
            Place::Nowhere
        }
    }

    /// CONTRACT 23.35 (a): why vehicle `i`'s hand-back is at rest, if it is: the host gave it
    /// and no tick has run since, or no tick of the frame changed its place.
    fn emb_rest(&self, i: usize) -> HandbackRest {
        if self.emb.given_tick[i] == self.ticks {
            HandbackRest::GivenAfterLastTick
        } else if self.emb.moved_tick[i] <= self.emb.frame_tick {
            HandbackRest::NotMoved
        } else {
            HandbackRest::Moved
        }
    }

    /// CONTRACT 23.35 (a): the speed vehicle `i` is handed back with: its own if a tick of the
    /// frame moved it, else 0 (it keeps its own and drives from it at the next tick).
    fn emb_hb_speed(&self, i: usize) -> f32 {
        if self.emb_rest(i) == HandbackRest::Moved {
            self.veh[i].v
        } else {
            0.0
        }
    }

    /// 23.5: a host-moved vehicle is the host's; not handed back.
    fn emb_handed_back(&self, i: usize) -> bool {
        let v = &self.veh[i];
        v.phase == Phase::Driving && v.flags & flag::EMB_HOST_MOVED == 0
    }

    /// 23.42 (b): slot `i`'s host key, as given at its placement.
    fn emb_key_of(&self, i: usize) -> traffic_contract::embedded::VehicleKey {
        traffic_contract::embedded::VehicleKey {
            slot: (self.emb.key[i] >> 32) as u32,
            stamp: self.emb.key[i] as u32,
        }
    }

    fn emb_handback_of(&self, i: usize) -> Handback {
        Handback {
            key: self.emb_key_of(i),
            trip: self.veh[i].trip.trip,
            place: self.emb_place_of(i),
            speed_m_s: self.emb_hb_speed(i),
            released: self.emb_released(i),
        }
    }

    /// 23.28: vehicle `i` holds a right to cross for its next movement and its position is not
    /// in that box: its front is past the line (in the box or beyond it, its position still on
    /// the lane it left), or it holds the grant of the movement out of its lane.
    fn emb_released(&self, i: usize) -> bool {
        let v = &self.veh[i];
        if v.lane == NONE {
            return false;
        }
        let (pl, _) = self.emb_back_along(i);
        if self.net.lanes[pl as usize].is_box() {
            return false;
        }
        pl != v.lane
            || (v.ncommit > 0 && self.net.movements[v.commits[0] as usize].from_lane == v.lane)
    }

    /// Puts the records of `run` (vehicles at one place, in the lane's order) into the
    /// places they hold in `hb` (sorted by trip id), in that order. A run longer than 8
    /// keeps the trip order.
    fn emb_handback_equals(&self, run: &[u32], hb: &mut [Handback]) {
        let mut at = [0usize; 8];
        let mut who = [0usize; 8];
        let mut n = 0;
        for &x in run {
            let x = x as usize;
            if !self.emb_handed_back(x) {
                continue;
            }
            if n == at.len() {
                return;
            }
            match hb.binary_search_by_key(&self.veh[x].trip.trip.0, |h| h.trip.0) {
                Ok(k) => {
                    at[n] = k;
                    who[n] = x;
                    n += 1;
                }
                Err(_) => return,
            }
        }
        at[..n].sort_unstable();
        for k in 0..n {
            hb[at[k]] = self.emb_handback_of(who[k]);
        }
    }

    /// Vehicle `i`'s place (12.3, 12.8): the host's position (23.27). A vehicle still where
    /// the host gave it (its front not moved by a bit) is handed back at the very place given,
    /// so that export, import, export is bit-identical and a vehicle the host keeps where it
    /// is (23.27 (g)) comes back unchanged.
    pub(crate) fn emb_place_of(&self, i: usize) -> Place {
        let v = &self.veh[i];
        if v.lane == NONE {
            return Place::Nowhere;
        }
        if self.emb.given_at[i] == (v.lane, v.s.to_bits()) {
            return self.emb.given_place[i];
        }
        let (lane, s) = self.emb_back_along(i);
        self.emb_place_at(lane, s)
    }

    /// Slot `i` stands where the host gave it, at `place`.
    fn emb_mark_given(&mut self, i: usize, place: Place) {
        self.emb.given_at[i] = (self.veh[i].lane, self.veh[i].s.to_bits());
        self.emb.given_place[i] = place;
    }

    /// A route not taken (12.4): E18, under a name of its own for a vehicle in a box, whose
    /// exit is fixed (23.16).
    fn emb_route_refused(&mut self, i: usize) {
        let kind = if self.net.lanes[self.veh[i].lane as usize].is_box() {
            ReportKind::RouteNotFromBoxExit
        } else {
            ReportKind::RouteNotFromSegment
        };
        self.emb_report(i, kind);
    }

    /// E18 (CONTRACT 23.31 (a)): which signals are the step's own after a build. One that
    /// becomes its own at this build (by the host's junction id) starts as the full mode's
    /// does: the controller's reset.
    fn emb_build_own(&mut self, old_own: &[u32]) {
        let sigs = self.sig.len();
        let mut own = std::mem::take(&mut self.emb.own);
        own.clear();
        own.resize(sigs, false);
        for &j in &self.emb.own_want {
            if let Some(jn) = self.net.junctions.get(j as usize) {
                if jn.signal != NONE {
                    own[jn.signal as usize] = true;
                }
            }
        }
        for (s, &o) in own.iter().enumerate() {
            if o {
                let id = self.net.junction_ids[self.net.signals[s] as usize];
                if !old_own.contains(&id) {
                    self.rules.signals.reset(&mut self.sig[s]);
                }
            }
        }
        self.emb.own_any = own.iter().any(|&o| o);
        self.emb.own = own;
    }

    /// E18: the signal of junction `junction` if its lights are the step's own.
    fn emb_own_signal(&self, junction: u32, group: u8) -> Result<usize, SignalCallError> {
        let s = self
            .net
            .junctions
            .get(junction as usize)
            .map_or(NONE, |j| j.signal);
        if s == NONE {
            return Err(SignalCallError::NotASignal);
        }
        if group > 1 {
            return Err(SignalCallError::NoSuchGroup);
        }
        if !self.emb.own.get(s as usize).copied().unwrap_or(false) {
            return Err(SignalCallError::HostsLights);
        }
        Ok(s as usize)
    }

    pub(crate) fn emb_report(&mut self, i: usize, kind: ReportKind) {
        // 23.5: a host-moved vehicle is never reported.
        if self.veh[i].flags & flag::EMB_HOST_MOVED != 0 {
            return;
        }
        match kind {
            ReportKind::ReachedStop => {
                self.emb.stats.reached += 1;
                self.emb_pass_count(i);
            }
            ReportKind::RouteEnded => self.emb.stats.route_ended += 1,
            ReportKind::RouteNotFromSegment => self.emb.stats.not_from_segment += 1,
            ReportKind::RouteNotFromBoxExit => self.emb.stats.not_from_box_exit += 1,
            ReportKind::NotPlaced(_) => self.emb.stats.not_placed += 1,
            ReportKind::CannotContinue => self.emb.stats.cannot_continue += 1,
        }
        let r = Report {
            key: self.emb_key_of(i),
            trip: self.veh[i].trip.trip,
            kind,
            place: self.emb_place_of(i),
            speed_m_s: self.veh[i].v,
            at: self.event_clock.1,
        };
        self.emb_push_report(r);
    }

    fn emb_push_report(&mut self, r: Report) {
        self.emb_event(
            r.trip.0,
            TripEvent {
                kind: TripEventKind::Report(r.kind),
                place: r.place,
                speed_m_s: r.speed_m_s,
                at: r.at,
            },
        );
        if self.emb.reports.len() < self.emb.reports.capacity() {
            self.emb.reports.push(r);
        } else {
            self.emb.stats.reports_dropped += 1;
        }
    }

    /// `why`: remembers an event of `trip` in the ring (the oldest goes once it is full).
    fn emb_event(&mut self, trip: u32, e: TripEvent) {
        let ring = &mut self.emb.why_ring;
        if ring.capacity() == 0 {
            return;
        }
        if ring.len() < ring.capacity() {
            ring.push((trip, e));
        } else {
            ring[self.emb.why_head] = (trip, e);
            self.emb.why_head = (self.emb.why_head + 1) % ring.len();
        }
    }

    /// `why`: an event of vehicle `i` at its place and speed now.
    fn emb_event_of(&mut self, i: usize, kind: TripEventKind) {
        let e = TripEvent {
            kind,
            place: self.emb_place_of(i),
            speed_m_s: self.veh[i].v,
            at: self.now(),
        };
        self.emb_event(self.veh[i].trip.trip.0, e);
    }

    /// `why`: the newest event of `trip` the ring holds.
    fn emb_last_event(&self, trip: u32) -> Option<TripEvent> {
        let ring = &self.emb.why_ring;
        let n = ring.len();
        // Newest first: the entry before `why_head` (the last pushed while filling).
        let newest = if n < ring.capacity() {
            n
        } else {
            self.emb.why_head + n
        };
        (1..=n)
            .map(|k| &ring[(newest - k) % n])
            .find(|e| e.0 == trip)
            .map(|e| e.1)
    }

    /// `why`: at a frame boundary (before a take-over or `begin_frame` changes anything),
    /// what each held vehicle was handed back with at the frame's end; a host-moved one keeps
    /// the entry of its last hand-back. Once per boundary.
    fn emb_note_handback(&mut self) {
        if self.emb.hb_tick == self.ticks || self.emb.hb_last.capacity() == 0 {
            return;
        }
        self.emb.hb_tick = self.ticks;
        let at = self.now();
        let mut out = std::mem::take(&mut self.emb.hb_spare);
        out.clear();
        let prev = &self.emb.hb_last;
        let mut p = 0;
        let (mut rest_given, mut rest_unmoved) = (0u64, 0u64);
        for &i in &self.lists.order {
            let v = &self.veh[i as usize];
            if v.phase != Phase::Driving || out.len() == out.capacity() {
                continue;
            }
            let t = v.trip.trip.0;
            while p < prev.len() && prev[p].trip < t {
                p += 1;
            }
            if v.flags & flag::EMB_HOST_MOVED == 0 {
                let rest = self.emb_rest(i as usize);
                // 23.35 (c): at rest though it held a speed, by cause.
                if v.v > 0.0 {
                    match rest {
                        HandbackRest::GivenAfterLastTick => rest_given += 1,
                        HandbackRest::NotMoved => rest_unmoved += 1,
                        HandbackRest::Moved => {}
                    }
                }
                out.push(HbLast {
                    trip: t,
                    at,
                    lane: v.lane,
                    s: v.s,
                    v: if rest == HandbackRest::Moved {
                        v.v
                    } else {
                        0.0
                    },
                });
            } else if p < prev.len() && prev[p].trip == t {
                out.push(prev[p]);
            }
        }
        self.emb.hb_spare = std::mem::replace(&mut self.emb.hb_last, out);
        self.emb.stats.handback_rest_given += rest_given;
        self.emb.stats.handback_rest_unmoved += rest_unmoved;
    }

    /// `why`: the vehicle ahead of `i` in its lane and the gap from `i`'s front to its rear.
    fn emb_lane_leader(&self, i: usize) -> Option<(TripId, f32)> {
        let v = &self.veh[i];
        let items = self.lists.lane(v.lane);
        let pos = (self.lists.list_pos[i] as usize).min(items.len());
        items[..pos]
            .iter()
            .rev()
            .map(|&x| &self.veh[x as usize])
            .find(|u| u.lane == v.lane && u.phase == Phase::Driving)
            .map(|u| (u.trip.trip, u.s - u.trip.vehicle.length_m - v.s))
    }

    /// `why`: vehicle `i`'s request at the junction ahead as the last tick decided it.
    fn emb_request_of(&self, i: usize) -> TripRequest {
        let v = &self.veh[i];
        let m = self.next[i].req_mov;
        if m != NONE {
            let junction = self.net.movements[m as usize].junction;
            let (t, code) = self.grant_why[i];
            let by = match code {
                0 if t != u64::MAX && t + 1 == self.ticks => {
                    return TripRequest::Granted { junction }
                }
                0 => RefusedBy::Room,
                1 => RefusedBy::Light,
                2 => RefusedBy::ConflictHeld,
                3 => RefusedBy::Gap,
                4 => RefusedBy::Room,
                _ => RefusedBy::ShortExit,
            };
            if t == u64::MAX || t + 1 != self.ticks {
                return TripRequest::Undecided { junction };
            }
            return TripRequest::Refused { junction, by };
        }
        let ix_f = v.route_pos as usize + v.ncommit as usize;
        if ix_f + 1 >= v.route_len as usize {
            return TripRequest::None(NoRequest::RouteEnds);
        }
        if v.ncommit >= self.p.max_commits.min(CLASSIC_COMMITS as u8) {
            return TripRequest::None(NoRequest::HoldsGrants);
        }
        let ln = &self.net.lanes[v.lane as usize];
        if v.ncommit == 0
            && !ln.is_box()
            && ln.node != NONE
            && self.net.node_control[ln.node as usize] == traffic_contract::Control::AllWayStop
            && v.flags & flag::STOPPED_AT_LINE == 0
            && self.emb_lane_leader(i).is_none()
        {
            return TripRequest::None(NoRequest::StopFirst);
        }
        if v.ncommit == 0 && self.emb_lane_leader(i).is_some() {
            return TripRequest::None(NoRequest::BehindLeader);
        }
        TripRequest::None(NoRequest::NotNearLine)
    }

    /// CONTRACT 12.1: a demand on the approach `node` (once per frame).
    pub(crate) fn emb_demand(&mut self, node: u32) {
        let n = node as usize;
        if n >= self.emb.node_app.len() || self.emb.node_demand[n] {
            return;
        }
        let (junction, approach) = self.emb.node_app[n];
        if junction == NONE {
            return;
        }
        self.emb.node_demand[n] = true;
        if self.emb.demands.len() < self.emb.demands.capacity() {
            self.emb.demands.push(ApproachDemand { junction, approach });
        }
    }

    /// CONTRACT 12.4, 12.9: vehicle `i` reached its stop: reported, and it leaves the step
    /// (the arrivals not held, E20).
    pub(crate) fn emb_arrive(&mut self, i: usize) {
        self.emb_report(i, ReportKind::ReachedStop);
        self.end_vehicle(i);
    }

    /// The slots of vehicles that left the step in this tick are free again (the host
    /// holds nothing of them in the step).
    pub(crate) fn emb_free_ended(&mut self) {
        while let Some(i) = self.ended.pop() {
            let i = i as usize;
            self.emb_forget_slot(i);
            self.veh[i].phase = Phase::Free;
            self.out.views[i] = Default::default();
            self.free_slots.push(i as u32);
        }
    }

    fn emb_speed_factor(&self, trip: u32) -> f32 {
        // Hashed from the seed and the trip alone: a take-over draws the same.
        self.p.speed_factor_min
            + (1.0 - self.p.speed_factor_min)
                * rng::unit(self.cfg.seed, trip as u64, 0, rng::purpose::SPEED_FACTOR)
    }

    /// Vehicle `i`'s route from the host's (its current node first), as it would hold it.
    pub(crate) fn emb_route_calc(&self, i: usize, route: &Route) -> RouteCalc {
        let v = &self.veh[i];
        let cur = &self.net.lanes[v.lane as usize];
        let cur_node = if cur.is_box() {
            self.net.lanes[self.net.movements[cur.movement as usize].to_lane as usize].node
        } else {
            cur.node
        };
        let mut c = RouteCalc {
            nodes: [NONE; ROUTE_MAX],
            len: 1,
            ok: true,
            cut: false,
            stop: false,
            dest_node: NONE,
            dest_off: 0.0,
            reach: STOP_REACH_PRESENT,
            alt: None,
        };
        c.nodes[0] = cur_node;
        let mut prev = cur_node;
        let segs = route.next_segments();
        let skip = usize::from(self.emb_route_skips(i, route));
        for &seg in &segs[skip..] {
            if c.len >= ROUTE_MAX {
                c.cut = true;
                break;
            }
            let (a, b) = (
                self.net.edge_offsets[prev as usize] as usize,
                self.net.edge_offsets[prev as usize + 1] as usize,
            );
            let Some(nn) = self.net.edge_to[a..b]
                .iter()
                .copied()
                .find(|&n| self.net.node_segment[n as usize] == seg)
            else {
                c.ok = c.len > 1;
                break;
            };
            c.nodes[c.len] = nn;
            c.len += 1;
            prev = nn;
        }
        if let Some(st) = route.stop {
            if (st.segment as usize) < self.net.segment_ids.len() {
                c.dest_node = Net::node_of(st.segment as usize, st.direction);
                // 23.27 (a): the host's stop is where its position stops; the front is ahead.
                let back = Self::emb_back_m(&v.trip.vehicle);
                c.dest_off = st.offset_m + back;
                c.stop = true;
                c.reach = st.reach_before_m;
                if st.either_direction && self.emb.own_routes {
                    c.alt = self.emb_across(c.dest_node, st.offset_m).map(|o| o + back);
                }
                // The route ends at the stop's first occurrence ahead (on its current node
                // only if not passed yet, abreast in `v.lane`, 19.1).
                let stop_here = self.emb_stop_on_lane(c.dest_node, st.offset_m, back, v.lane);
                let passed_here = cur.is_box() || v.s > stop_here + 1.0;
                if let Some(k) = (0..c.len)
                    .find(|&k| c.nodes[k] == c.dest_node && (k > 0 || !passed_here || cur.is_box()))
                {
                    c.len = k + 1;
                    c.cut = false;
                }
            }
        }
        c
    }

    /// 19.1, 23.27 (a): the host's stop `offset_m` (given in the kerb lane of `dest_node`,
    /// 12.2) mapped abreast onto road lane `lane`, plus `back` (`front_m`).
    fn emb_stop_on_lane(&self, dest_node: u32, offset_m: f32, back: f32, lane: u32) -> f32 {
        let cur = &self.net.lanes[lane as usize];
        if cur.is_box() || cur.node != dest_node {
            return offset_m + back;
        }
        let lanes = self.net.node_lanes[dest_node as usize];
        if lanes == 0 {
            return offset_m + back;
        }
        let ref_lane = self.net.lane_of(dest_node, lanes - 1);
        if self.net.lanes[ref_lane as usize].length == cur.length {
            offset_m + back
        } else {
            self.net.abreast(ref_lane, lane, offset_m) + back
        }
    }

    /// 23.27 (a): skip the legs between the host's road position and the step's
    /// front. Normally there is one. A short road after a plain join can be wholly
    /// behind the front while the host's position is still on the preceding road.
    fn emb_route_skips(&self, i: usize, route: &Route) -> u8 {
        let Some((&first, rest)) = route.next_segments().split_first() else {
            return 0;
        };
        let v = &self.veh[i];
        // When `v.s >= back`, `emb_back_along` stays on `v.lane` (`host_node == cur_node`), so
        // there is never a leg to skip.
        if v.s >= Self::emb_back_m(&v.trip.vehicle) {
            return 0;
        }
        let cur = &self.net.lanes[v.lane as usize];
        let cur_node = if cur.is_box() {
            self.net.lanes[self.net.movements[cur.movement as usize].to_lane as usize].node
        } else {
            cur.node
        };
        if cur_node == NONE {
            return 0;
        }
        let cur_seg = self.net.node_segment[cur_node as usize];
        if first != cur_seg && rest.first() != Some(&cur_seg) {
            return 0;
        }
        let (host_lane, offset, mid_node) = self.emb_back_trace(i);
        let host = &self.net.lanes[host_lane as usize];
        let host_node = if host.is_box() {
            self.net.lanes[self.net.movements[host.movement as usize].to_lane as usize].node
        } else {
            host.node
        };
        if host_node == cur_node {
            return 0;
        }
        if first == cur_seg {
            return 1;
        }
        if mid_node != NONE
            && mid_node != host_node
            && mid_node != cur_node
            && offset >= 0.0
            && first == self.net.node_segment[mid_node as usize]
        {
            return 2;
        }
        0
    }

    /// What `emb_route_calc` reads of vehicle `i` besides the route (its lane, the passed test
    /// of a stop on its current road node, the skip of 23.27), and the held route's position
    /// and length.
    fn emb_route_inputs(&self, i: usize, route: &Route) -> RouteMemo {
        let v = &self.veh[i];
        let cur = &self.net.lanes[v.lane as usize];
        let (stop_thresh, passed) = match route.stop {
            Some(st) if !cur.is_box() && (st.segment as usize) < self.net.segment_ids.len() => {
                let dn = Net::node_of(st.segment as usize, st.direction);
                if cur.node == dn {
                    let back = Self::emb_back_m(&v.trip.vehicle);
                    let thresh = self.emb_stop_on_lane(dn, st.offset_m, back, v.lane) + 1.0;
                    (thresh, v.s > thresh)
                } else {
                    (f32::INFINITY, false)
                }
            }
            _ => (f32::INFINITY, false),
        };
        RouteMemo {
            valid: true,
            passed,
            skip: self.emb_route_skips(i, route),
            pos: v.route_pos,
            len: v.route_len,
            lane: v.lane,
            stop_thresh,
        }
    }

    pub(crate) fn emb_route_remember(&mut self, i: usize, route: &Route) {
        self.emb.route_memo[i] = self.emb_route_inputs(i, route);
        self.emb.route_last[i] = SavedRoute::from_route(route);
    }

    /// The held route was changed other than by the last `begin_frame`'s calculation.
    pub(crate) fn emb_route_forget(&mut self, i: usize) {
        self.emb.route_forget(i);
    }

    #[inline]
    fn emb_route_unchanged(&self, i: usize, route: &Route) -> bool {
        let m = self.emb.route_memo[i];
        if !m.valid {
            return false;
        }
        let v = &self.veh[i];
        if m.lane != v.lane || m.pos != v.route_pos || m.len != v.route_len {
            return false;
        }
        if (v.s > m.stop_thresh) != m.passed {
            return false;
        }
        let skip = if v.s >= Self::emb_back_m(&v.trip.vehicle) {
            0
        } else {
            self.emb_route_skips(i, route)
        };
        if m.skip != skip {
            return false;
        }
        self.emb.route_last[i].matches(route)
    }

    /// How a route compares with the one vehicle `i` holds: 0 the same, 1 extends a held
    /// route that was cut, 2 differs.
    fn emb_route_cmp(&self, i: usize, c: &RouteCalc) -> u8 {
        let v = &self.veh[i];
        let (pos, len) = (v.route_pos as usize, v.route_len as usize);
        let held = &self.routes[i][pos.min(len)..len];
        let cut = v.flags & flag::ROUTE_CUT != 0;
        let stop = v.flags & flag::EMB_STOP != 0;
        if !c.ok
            || stop != c.stop
            || !self.emb_same_stop(i, c.dest_node, c.dest_off, c.alt)
            || self.emb.reach.get(i).map_or(c.reach, |r| *r).to_bits() != c.reach.to_bits()
        {
            return 2;
        }
        if c.len == held.len() && c.cut == cut && c.nodes[..c.len] == *held {
            0
        } else if cut && c.len > held.len() && c.nodes[..held.len()] == *held {
            1
        } else {
            2
        }
    }

    fn emb_apply_route(&mut self, i: usize, c: &RouteCalc) {
        // E20 (23.34 (c)): another stop (or none): the vehicle held at its stop drives on.
        // Without a stop it is not the step's to plan (23.32 (h)): its own plan is dropped.
        if !c.stop && self.emb.own_routes {
            self.veh[i].flags &= !(flag::NEEDS_PLAN | flag::REROUTE | flag::EDIT_REPLAN);
        }
        let v = &self.veh[i];
        let same = c.stop
            && v.flags & flag::EMB_STOP != 0
            && self.emb_same_stop(i, c.dest_node, c.dest_off, c.alt);
        if !same {
            self.emb_arr_clear(i);
        }
        if let Some(r) = self.emb.reach.get_mut(i) {
            *r = c.reach;
        }
        self.emb_route_forget(i);
        self.routes[i][..c.len].copy_from_slice(&c.nodes[..c.len]);
        let w = &mut self.veh[i];
        let mut flags = w.flags & !(flag::EMB_STOP | flag::ROUTE_CUT);
        if c.stop {
            flags |= flag::EMB_STOP;
        }
        if c.cut {
            flags |= flag::ROUTE_CUT;
        }
        w.route_len = c.len as u8;
        w.route_pos = 0;
        w.dest_node = c.dest_node;
        w.dest_off = c.dest_off;
        w.flags = flags;
        self.drive_keys[i] = DriveKey::STALE;
        // CONTRACT 23.38: the host's point until a plan picks (`own_apply`).
        self.emb_set_stop2(i, c.dest_off, if c.stop { c.alt } else { None });
        if !same {
            self.emb_pass_reset(i);
        }
    }

    /// CONTRACT 23.38 (a): the offset on the kerb lane of `node ^ 1` abreast of `off` on the
    /// kerb lane of `node` (the host's measure): that lane's length less `off`, each in its
    /// own measure (27.13); `None` where the other direction has no lanes.
    pub(crate) fn emb_across(&self, node: u32, off: f32) -> Option<f32> {
        let net = &self.net;
        let other = node ^ 1;
        if node == NONE || other as usize >= net.node_lanes.len() {
            return None;
        }
        let (na, nb) = (
            net.node_lanes[node as usize],
            net.node_lanes[other as usize],
        );
        if na == 0 || nb == 0 {
            return None;
        }
        let la = net.lanes[net.lane_of(node, na - 1) as usize].length;
        let lb = net.lanes[net.lane_of(other, nb - 1) as usize].length;
        let b = if la == lb {
            lb - off
        } else {
            (1.0 - off / la.max(1e-3)) * lb
        };
        Some(b.clamp(0.0, lb))
    }

    /// CONTRACT 23.38: whether vehicle `i`'s stop is the one given (the host's point `dn`,
    /// `doff`, and the point abreast `alt` with `either_direction`). Without the flag on
    /// either side, its own `dest_node`/`dest_off` as before; with it on both, the two points
    /// as a pair without order (23.39 (c), `emb_same_pair`).
    pub(crate) fn emb_same_stop(&self, i: usize, dn: u32, doff: f32, alt: Option<f32>) -> bool {
        let v = &self.veh[i];
        let held = self.emb.stop2.get(i).copied().unwrap_or_default();
        match (held.side == StopAlt::NO, alt) {
            (true, None) => v.dest_node == dn && v.dest_off.to_bits() == doff.to_bits(),
            (false, Some(a)) => {
                self.emb_same_pair(&self.emb_stop_pair(i), &[(dn, doff), (dn ^ 1, a)])
            }
            _ => false,
        }
    }

    /// CONTRACT 23.39 (c): two stops reachable from either direction (each its two points)
    /// are the same stop: the same two points, in either order, each offset within
    /// `STOP_PAIR_TOL_M`.
    pub(crate) fn emb_same_pair(&self, a: &[(u32, f32); 2], b: &[(u32, f32); 2]) -> bool {
        let near =
            |x: (u32, f32), y: (u32, f32)| x.0 == y.0 && (x.1 - y.1).abs() <= STOP_PAIR_TOL_M;
        a[1].0 != NONE
            && b[1].0 != NONE
            && ((near(a[0], b[0]) && near(a[1], b[1])) || (near(a[0], b[1]) && near(a[1], b[0])))
    }

    /// CONTRACT 23.38: vehicle `i`'s stop is now the host's point (`doff`, the front's) and,
    /// with `alt`, the point abreast in the other direction.
    pub(crate) fn emb_set_stop2(&mut self, i: usize, doff: f32, alt: Option<f32>) {
        if let Some(x) = self.emb.stop2.get_mut(i) {
            *x = match alt {
                Some(a) => StopAlt {
                    host_off: doff,
                    alt_off: a,
                    side: 0,
                },
                None => StopAlt::default(),
            };
        }
    }

    /// CONTRACT 23.38: vehicle `i`'s two points (the host's first; `[1].0 == NONE`: none).
    pub(crate) fn emb_stop_pair(&self, i: usize) -> [(u32, f32); 2] {
        let v = &self.veh[i];
        match self.emb.stop2.get(i) {
            Some(x) if x.side != StopAlt::NO && v.dest_node != NONE => {
                let hn = if x.side == 0 {
                    v.dest_node
                } else {
                    v.dest_node ^ 1
                };
                [(hn, x.host_off), (hn ^ 1, x.alt_off)]
            }
            _ => [(NONE, 0.0); 2],
        }
    }

    /// CONTRACT 23.38 (c): a new stop for vehicle `i`: of its segment's directions, the one it
    /// is on (its place's node) counts as driven.
    pub(crate) fn emb_pass_reset(&mut self, i: usize) {
        if self.emb.passed.is_empty() {
            return;
        }
        let v = &self.veh[i];
        let mut bits = 0u8;
        if v.dest_node != NONE && v.lane != NONE && v.phase == Phase::Driving {
            let l = &self.net.lanes[v.lane as usize];
            let node = if l.is_box() {
                self.net.lanes[self.net.movements[l.movement as usize].to_lane as usize].node
            } else {
                l.node
            };
            if node != NONE && node >> 1 == v.dest_node >> 1 {
                bits = 5 << (node & 1);
            }
        }
        if let Some(p) = self.emb.passed.get_mut(i) {
            *p = bits;
        }
    }

    /// CONTRACT 23.38 (c): vehicle `i` enters `node` (its box toward it).
    #[inline]
    pub(crate) fn emb_pass_mark(&mut self, i: usize, node: u32) {
        let d = self.veh[i].dest_node;
        if let Some(p) = self.emb.passed.get_mut(i) {
            if d != NONE && node != NONE && node >> 1 == d >> 1 {
                *p |= 1 << (node & 1);
            }
        }
    }

    /// CONTRACT 23.38 (c): vehicle `i` reached its stop: counted if it drove the stop's
    /// segment in the other direction since the stop was given.
    fn emb_pass_count(&mut self, i: usize) {
        let d = self.veh[i].dest_node;
        let Some(p) = self.emb.passed.get_mut(i) else {
            return;
        };
        let other = 1u8 << ((d ^ 1) & 1);
        let back = d != NONE && *p & other != 0;
        let start = *p & (other << 2) != 0;
        *p = 0;
        if back {
            let marked = self.emb.seg_either.get((d >> 1) as usize) == Some(&true);
            let st = &mut self.emb.stats;
            if start {
                st.own_pass_back_start += 1;
                st.own_pass_back_start_marked += u64::from(marked);
            } else {
                st.own_pass_back += 1;
                st.own_pass_back_marked += u64::from(marked);
            }
        }
    }

    /// Sets vehicle `i`'s route from the host's (its current node first). Returns false if
    /// the route does not start at its segment (then it keeps only its current node).
    fn emb_set_route(&mut self, i: usize, route: &Route) -> bool {
        let c = self.emb_route_calc(i, route);
        self.emb_apply_route(i, &c);
        c.ok
    }

    /// Gives back vehicle `i`'s grants from the first one that leaves its route (a refreshed
    /// route); returns how many.
    fn emb_trim_grants(&mut self, i: usize) -> u8 {
        let v = self.veh[i];
        let rt = &self.routes[i];
        let base = v.route_pos as usize;
        let mut keep = 0usize;
        while keep < v.ncommit as usize {
            let k = base + keep + 1;
            let to = self.net.movements[v.commits[keep] as usize].to_lane;
            if k >= v.route_len as usize || self.net.lanes[to as usize].node != rt[k] {
                break;
            }
            keep += 1;
        }
        let len = junction::promise_m(&self.p, &v);
        for &m in &v.commits[keep..v.ncommit as usize] {
            self.release_mov(m);
            let to = self.net.movements[m as usize].to_lane as usize;
            self.lists.reserved[to] = (self.lists.reserved[to] - len).max(0.0);
        }
        let n = v.ncommit - keep as u8;
        let w = &mut self.veh[i];
        for c in &mut w.commits[keep..] {
            *c = NONE;
        }
        w.ncommit = keep as u8;
        n
    }

    /// A route given for vehicle `i` (a take-over's record or a frame's refresh). With the
    /// cache (`full` false): the same route changes nothing, an extension of a cut one is
    /// taken, any other is taken and the grants that leave it are given back, the vehicle
    /// then decided again at the frame's start.
    pub(crate) fn emb_refresh_route(&mut self, i: usize, c: &RouteCalc, full: bool) {
        let cmp = self.emb_route_cmp(i, c);
        if self.emb.own_routes && self.veh[i].flags & flag::EMB_STOP != 0 && c.stop {
            // E19 (23.32 (d)): handled by `own_route_given` before; never applied here (a
            // route without a stop is: the vehicle keeps the host's routes from now on).
            return;
        }
        self.emb.route_new[i] = cmp >= 2;
        if !full {
            match cmp {
                0 => return,
                1 => {
                    self.emb_apply_route(i, c);
                    return;
                }
                _ => {}
            }
        }
        self.emb_apply_route(i, c);
        if !c.ok {
            self.emb_route_refused(i);
        }
        if !full {
            self.emb.stats.routes_changed += 1;
            let n = self.emb_trim_grants(i);
            if n > 0 {
                self.emb.stats.grants_trimmed += n as u64;
                self.emb.pend[i] = true;
                self.emb.pend_any = true;
            }
        }
    }

    /// The reports of a frame start with the first call after the last frame's ticks (a
    /// take-over or `begin_frame`).
    fn emb_reports_start(&mut self) {
        if self.emb.ran {
            self.emb.ran = false;
            self.emb.reports.clear();
        }
    }

    /// 18.10: every movement into road lane `lane` held (`add`) or let go by a vehicle whose
    /// rear is in the box behind by a movement the step does not know.
    pub(crate) fn emb_rear_hold(&mut self, lane: u32, add: bool) {
        let l = lane as usize;
        if l + 1 >= self.emb.into_off.len() {
            return;
        }
        for k in self.emb.into_off[l]..self.emb.into_off[l + 1] {
            let m = self.emb.into_movs[k as usize] as usize;
            let o = &mut self.lists.occupants[m];
            *o = if add {
                o.saturating_add(1)
            } else {
                o.saturating_sub(1)
            };
        }
    }

    /// Places one vehicle from an import (no grants; its bookkeeping is the settle's, or
    /// `emb_book_one` for a put inside a frame).
    fn emb_place(&mut self, r: &VehicleImport, given: u64) -> Result<usize, PlaceError> {
        if self.emb_find(r.trip.0).is_some() {
            return Err(PlaceError::Duplicate);
        }
        let (hl, hs) = self.emb_lane_of(r.place).ok_or(PlaceError::Unknown)?;
        if !(r.speed_m_s.is_finite() && r.speed_m_s >= 0.0) {
            return Err(PlaceError::Unknown);
        }
        // 23.27 (a): the front, carried along the record's path.
        let moving = r.speed_m_s >= self.p.standing_speed;
        let c = self.emb_front_of(hl, hs, Self::emb_back_m(&r.vehicle), &r.route, NONE, moving);
        let (lane, s) = (c.lane, c.s);
        let len = r.vehicle.length_m;
        let Some(slot) = self.free_slots.pop() else {
            return Err(PlaceError::Duplicate);
        };
        let i = slot as usize;
        let type_ix = self.type_index(r.vehicle.id);
        let sf = self.emb_speed_factor(r.trip.0);
        self.next[i] = Next::idle();
        self.drive_keys[i] = DriveKey::STALE;
        // 23.35: given now, not moved or computed since.
        self.emb.given_tick[i] = self.ticks;
        self.emb.moved_tick[i] = 0;
        self.emb.eval_tick[i] = u64::MAX;
        self.veh[i] = Veh {
            phase: Phase::Driving,
            trip: TripSpec {
                trip: r.trip,
                origin: BuildingId(u32::MAX),
                vehicle: r.vehicle,
                candidates: Default::default(),
                candidate_count: 0,
                start: Default::default(),
                start_on: None,
            },
            type_ix,
            at: self.now(),
            lane,
            s,
            v: r.speed_m_s,
            rear_mov: NONE,
            speed_factor: sf,
            created_tick: self.ticks,
            launch_tick: self.ticks,
            launch_s: s,
            node_tick: self.ticks,
            cross_tick: self.ticks,
            given,
            ..Veh::default()
        };
        if c.rear != NONE {
            // Carried out of a box or across a plain node: the box it came through is known.
            let is_box = self.net.lanes[lane as usize].is_box();
            if is_box {
                let from =
                    self.net.movements[self.net.lanes[lane as usize].movement as usize].from_lane;
                self.veh[i].prev_lane = from;
                if s + self.net.lanes[from as usize].length < len {
                    self.veh[i].rear_mov = c.rear;
                }
            } else {
                self.veh[i].prev_lane = self.net.movements[c.rear as usize].lane;
                if s < len {
                    self.veh[i].rear_mov = c.rear;
                }
            }
            if c.plain {
                self.emb.stats.import_plain_node += 1;
            } else {
                self.emb.stats.import_box_to_exit += 1;
            }
        } else if !self.net.lanes[lane as usize].is_box() && (s < 0.0 || (!r.entering && s < len)) {
            // 18.10: taken from the record alone, a lane vehicle shorter on its lane than its
            // length has its rear in the box behind; before the lane's start (23.10) always.
            self.veh[i].flags |= flag::EMB_REAR_UNKNOWN;
            self.emb.stats.rear_unknown += 1;
        }
        if lane != hl && (c.rear == NONE || self.net.lanes[lane as usize].is_box()) {
            self.emb.stats.import_moving_into_box += 1;
        }
        if c.over {
            // 23.27 (g): its front past its line, where the host stopped it: no right, not
            // moved back; it asks as a head at the line asks.
            self.veh[i].flags |= flag::EMB_OVER_LINE;
            self.emb.stats.import_over_line += 1;
        }
        self.emb.plain_mov[i] = c.plain_mov;
        self.emb_mark_given(i, r.place);
        self.emb.key[i] = r.key.packed();
        self.emb.pend[i] = false;
        self.emb.ask[i] = false;
        self.emb.hit[i] = false;
        self.emb.route_new[i] = false;
        self.emb.exit[i] = ExitTable::default();
        self.emb.regiven[i] = false;
        self.emb.regiven_frame[i] = u64::MAX;
        self.emb.back_n[i] = 0;
        self.emb.back_lane[i] = NONE;
        self.emb.odo_mark[i] = 0.0;
        self.emb.placed_tick[i] = self.ticks;
        self.emb.hold_mov[i] = NONE;
        self.emb.hold_n[i] = 0;
        self.s13_seen[i] = (NONE, NONE);
        self.req_since[i] = u64::MAX;
        self.req_last[i] = u64::MAX;
        self.cross_reach[i] = (u64::MAX, NONE);
        self.grant_why[i] = (u64::MAX, 0);
        self.gb_cut[i] = u8::MAX;
        if let Some(p) = self.red_probe.get_mut(i) {
            *p = None;
        }
        if let Some(h) = self.hard_prev.get_mut(i) {
            *h = false;
        }
        self.lists.list_pos[i] = u32::MAX;
        self.pose_fresh[i] = true;
        self.insert_order(slot);
        let ok = self.emb_set_route(i, &r.route);
        // E19 (23.32 (b)): with its own routes and a stop, the route given is a start only.
        if !ok && !self.own_planned(&self.veh[i]) {
            self.emb_route_refused(i);
        }
        self.own_placed(i, &r.route);
        Ok(i)
    }

    /// Overlap of vehicle `i` with another on its lane, or with the rear of the vehicle that
    /// left the lane last (the lists must be current).
    fn emb_overlaps(&self, i: usize) -> bool {
        let me = &self.veh[i];
        let eps = 1e-3;
        if let Some((le, driven)) = self.lists.exit_leader(&self.veh, me.lane) {
            let lv = &self.veh[le as usize];
            let len = lv.trip.vehicle.length_m;
            let gap = self.net.lanes[me.lane as usize].length - me.s + driven - len;
            if le as usize != i && driven >= 0.0 && driven < len && gap < -eps {
                return true;
            }
        }
        for &x in self.lists.lane(me.lane) {
            let x = x as usize;
            if x == i || self.veh[x].phase != Phase::Driving || self.veh[x].lane != me.lane {
                continue;
            }
            let o = &self.veh[x];
            let (front, back) = if o.s >= me.s { (o, me) } else { (me, o) };
            if front.s - front.trip.vehicle.length_m - back.s < -eps {
                return true;
            }
        }
        false
    }

    /// The box bookkeeping of one vehicle put inside a frame (the settle does it for all at
    /// the frame's start).
    fn emb_book_one(&mut self, i: usize) {
        let v = self.veh[i];
        let l = self.net.lanes[v.lane as usize];
        let res = junction::promise_m(&self.p, &v);
        if l.is_box() {
            self.lists.occupants[l.movement as usize] += 1;
            let to = self.net.movements[l.movement as usize].to_lane as usize;
            self.lists.reserved[to] += res;
            // 18.18: its rear is on its entry lane's end by the difference: it is that lane's
            // last vehicle out if it is the nearest (as the settle derives it).
            let len = v.trip.vehicle.length_m;
            if v.s < len {
                let from = self.net.movements[l.movement as usize].from_lane;
                let nearer = self
                    .lists
                    .exit_leader(&self.veh, from)
                    .is_none_or(|(x, d)| {
                        (v.s, v.trip.trip.0) < (d, self.veh[x as usize].trip.trip.0)
                    });
                if nearer {
                    let f = from as usize;
                    self.lists.last_exit[f] = i as u32;
                    self.lists.last_exit_odo[f] = v.odo - v.s as f64;
                    self.lists.last_exit_trip[f] = v.trip.trip.0;
                    self.lists.last_exit_given[f] = v.given;
                    self.lists.last_exit_mov[f] = l.movement;
                }
            }
        }
        if v.rear_mov != NONE {
            self.lists.occupants[v.rear_mov as usize] += 1;
        }
        if v.flags & flag::EMB_REAR_UNKNOWN != 0 {
            self.emb_rear_hold(v.lane, true);
        }
        self.veh[i].prev_lane = self.emb_prev_lane(&v);
        self.lists.insert_tick[v.lane as usize] = self.ticks;
    }

    /// 18.20: the waiting puts into the lane lists, with one rebuild; then, in the order
    /// given, each is classified (18.12: where the full mode's insertion rule would hold it,
    /// no room behind or overlapping, it is the host's and exempt from the overlap checker
    /// until it has been clear of every other) and booked. The puts after it in the list are
    /// hidden while it is classified, so that each sees what it would have seen alone.
    pub(crate) fn emb_flush_puts(&mut self) {
        if self.emb.put_list.is_empty() {
            if !self.emb.moved_list.is_empty() {
                self.rebuild_lists();
                self.emb.lists_dirty = false;
                self.emb_settle_moved();
            }
            if !self.emb.placed.is_empty() {
                if self.emb.lists_dirty {
                    self.rebuild_lists();
                    self.emb.lists_dirty = false;
                }
                self.emb_host_conflicts();
            }
            return;
        }
        self.emb.stats.put_flushes += 1;
        self.rebuild_lists();
        self.emb.lists_dirty = false;
        for k in 0..self.emb.put_list.len() {
            let i = self.emb.put_list[k] as usize;
            self.veh[i].phase = Phase::Free;
        }
        for k in 0..self.emb.put_list.len() {
            let i = self.emb.put_list[k] as usize;
            self.emb.put_wait[i] = false;
            let (lane, s, len) = (
                self.veh[i].lane,
                self.veh[i].s,
                self.veh[i].trip.vehicle.length_m,
            );
            let held = if self.net.lanes[lane as usize].is_box() {
                None
            } else {
                self.road_room(lane, s, len).err().map(|e| e.0)
            };
            self.veh[i].phase = Phase::Driving;
            let st = &mut self.emb.stats;
            match held {
                Some(Hold::LaunchLimit) => st.no_room_launch_limit += 1,
                Some(Hold::Promised) => st.no_room_promised += 1,
                Some(Hold::StartOccupied) => st.no_room_occupied += 1,
                Some(_) => st.no_room_approaching += 1,
                None => {}
            }
            if self.emb_overlaps(i) {
                self.emb_exempt(i, Overlap::Put);
                self.emb_exempt_partners(i);
            } else if held.is_some() {
                self.emb_exempt(i, Overlap::NoRoomBehind);
            }
            self.emb_book_one(i);
            self.emb_mark_placed(i);
            // 18.12 for a box put: its rear on its entry lane's end (booked just now as that
            // lane's last out) over a vehicle on that lane is the host's overlap too.
            if self.emb_tail_overlaps(i) {
                if self.veh[i].flags & flag::EMB_HOST_OVERLAP == 0 {
                    self.emb_exempt(i, Overlap::Put);
                }
                self.emb_exempt_partners(i);
            }
            // A box put while a conflicting movement's box holds a vehicle: the host's too.
            if self.veh[i].flags & flag::EMB_HOST_OVERLAP == 0 && self.emb_box_conflict(i) {
                self.emb_exempt(i, Overlap::Put);
            }
            self.emb_give_back_behind_put(i);
        }
        for k in 0..self.emb.put_list.len() {
            self.emb_rest_as_needed(self.emb.put_list[k] as usize);
        }
        self.emb.put_list.clear();
        self.emb_settle_moved();
        self.emb_host_conflicts();
    }

    /// S11 (a): the grants that conflict with a box a vehicle placed by the host since the last
    /// test is in (its body or its rear) are tested again: given back from that movement on
    /// where the holder can still stop before its line, else kept and counted as the host's.
    /// The lists are current.
    pub(crate) fn emb_host_conflicts(&mut self) {
        if self.emb.placed.is_empty() {
            return;
        }
        self.emb.mov_gen = self.emb.mov_gen.wrapping_add(1);
        if self.emb.mov_gen == 0 {
            self.emb.mov_mark.fill(0);
            self.emb.mov_gen = 1;
        }
        let gen = self.emb.mov_gen;
        let mut any = false;
        for k in 0..self.emb.placed.len() {
            let v = &self.veh[self.emb.placed[k] as usize];
            if v.phase != Phase::Driving {
                continue;
            }
            let l = &self.net.lanes[v.lane as usize];
            for m in [if l.is_box() { l.movement } else { NONE }, v.rear_mov]
                .into_iter()
                .chain(v.rear_up_movs())
            {
                if m != NONE {
                    self.emb.mov_mark[m as usize] = gen;
                    any = true;
                }
            }
            // An upstream rear hold of a rear not known holds every movement into its lane.
            for r in v.rear_ups() {
                let li = r.lane as usize;
                if r.lane != NONE && li + 1 < self.emb.into_off.len() {
                    for x in self.emb.into_off[li]..self.emb.into_off[li + 1] {
                        self.emb.mov_mark[self.emb.into_movs[x as usize] as usize] = gen;
                        any = true;
                    }
                }
            }
            // 18.10: an unknown rear holds every movement into its road lane (`emb_rear_hold`).
            if v.flags & flag::EMB_REAR_UNKNOWN != 0 && !l.is_box() {
                let li = v.lane as usize;
                if li + 1 < self.emb.into_off.len() {
                    for x in self.emb.into_off[li]..self.emb.into_off[li + 1] {
                        self.emb.mov_mark[self.emb.into_movs[x as usize] as usize] = gen;
                        any = true;
                    }
                }
            }
        }
        self.emb_clear_placed();
        if !any {
            return;
        }
        // Off: the grants are kept, and counted (the count before S11).
        let give = self.p.host_conflict_give_back;
        let tau = self.tick_s();
        for k in 0..self.lists.order.len() {
            let x = self.lists.order[k] as usize;
            if self.veh[x].phase != Phase::Driving || self.veh[x].ncommit == 0 {
                continue;
            }
            match self.host_conflict_cut(x, gen, tau) {
                Some((c, true)) if give => {
                    self.give_back_commits(x, c);
                    self.emb.stats.host_conflict_gave_back += 1;
                }
                Some((c, can)) => {
                    self.emb.stats.host_conflict_kept += 1;
                    if !can && c == usize::MAX {
                        self.emb.stats.host_conflict_kept_inside += 1;
                    }
                }
                None => {}
            }
        }
    }

    /// S11 (a): vehicle `x`'s first grant that conflicts with a marked box (`Emb::mov_mark`
    /// equal to `gen`): the grant to give back from, and whether `x` can still stop before
    /// its line (as [`Core::give_back_from`] measures the way: a grant out of a lane too short
    /// to stand in clear of the box behind goes with the one before it, or is kept).
    fn host_conflict_cut(&self, x: usize, gen: u32, tau: f32) -> Option<(usize, bool)> {
        let v = &self.veh[x];
        let lane = &self.net.lanes[v.lane as usize];
        let mut dist = lane.length - v.s;
        if lane.is_box() {
            let to = self.net.movements[lane.movement as usize].to_lane;
            dist += self.net.lanes[to as usize].length;
        }
        for c in 0..v.ncommit as usize {
            let m = v.commits[c];
            if c > 0 {
                let prev = &self.net.movements[v.commits[c - 1] as usize];
                dist += self.net.lanes[prev.lane as usize].length
                    + self.net.lanes[prev.to_lane as usize].length;
            }
            // Flow pack: a marked conflict whose holders have all still gone by its
            // clear point (`junction::conflicts_cleared`, the test the grant was given on) does
            // not cut it; one the host moved back short of that point does.
            let flow = self.flow_on();
            let mm = &self.net.movements[m as usize];
            let hit = (mm.conf_off as usize..(mm.conf_off + mm.conf_len) as usize).any(|e| {
                self.emb.mov_mark[self.net.conflicts[e] as usize] == gen
                    && !(flow
                        && junction::conflict_entry_cleared(&self.net, &self.lists, &self.veh, e))
            });
            if !hit {
                continue;
            }
            // Already in that movement's box (or its rear): nothing to give back.
            // (`usize::MAX`: kept, and counted as inside.)
            if c == 0 && ((lane.is_box() && lane.movement == m) || v.rear_mov == m) {
                return Some((usize::MAX, false));
            }
            let from = self.net.movements[m as usize].from_lane;
            if c > 0 && !junction::stands_clear(&self.net, &self.p, v, from) {
                let prev = &self.net.movements[v.commits[c - 1] as usize];
                let d_prev = dist
                    - self.net.lanes[prev.lane as usize].length
                    - self.net.lanes[from as usize].length;
                // Past the line before it already (in that box, or its rear): kept.
                let pm = v.commits[c - 1];
                let inside = c == 1 && ((lane.is_box() && lane.movement == pm) || v.rear_mov == pm);
                if inside {
                    return Some((usize::MAX, false));
                }
                return Some((c - 1, junction::can_stop(&self.p, v, d_prev, tau)));
            }
            return Some((c, junction::can_stop(&self.p, v, dist, tau)));
        }
        None
    }

    /// A slot freed without `take_off` (ended, dropped by a take-over): what E14 and S11's
    /// count hold of it goes. Its entries in `placed` and `moved_list` stay, marked, until
    /// those lists are next cleared (a vehicle placed in the slot meanwhile is placed anyway;
    /// the marks keep each list to one entry per slot).
    fn emb_forget_slot(&mut self, i: usize) {
        if self.veh[i].flags & flag::EMB_HOST_OVERLAP != 0 {
            self.veh[i].flags &= !flag::EMB_HOST_OVERLAP;
            self.emb.exempt = self.emb.exempt.saturating_sub(1);
        }
        if self.emb.moved_mark[i] != 0 {
            self.emb.moved_mark[i] = 1;
        }
        self.emb.regiven[i] = false;
        self.emb.regiven_frame[i] = u64::MAX;
        self.emb.hold_mov[i] = NONE;
        self.emb.hold_n[i] = 0;
        self.emb.given_at[i] = (NONE, 0);
        self.emb.plain_mov[i] = NONE;
        self.emb_arr_clear(i);
        if let Some(r) = self.emb.reach.get_mut(i) {
            *r = STOP_REACH_PRESENT;
        }
        if let Some(x) = self.emb.stop2.get_mut(i) {
            *x = StopAlt::default();
        }
    }

    /// E20: vehicle `i` is no longer held at its stop (another stop, or it leaves).
    pub(crate) fn emb_arr_clear(&mut self, i: usize) {
        if let Some(a) = self.emb.arr.get_mut(i) {
            *a = ARR_NONE;
            self.emb.arr_tick[i] = u64::MAX;
        }
        self.veh[i].flags &= !flag::EMB_PARKED;
    }

    /// E20 (CONTRACT 23.34), the arrivals held: vehicle `i` (with a stop, not host-moved)
    /// after this tick's move. Not reported yet: reported when its front is within its
    /// stop's reach before the point (a reach of 0: when its next move at its speed would
    /// reach the point, or it stands short of it with nothing between; the step's own reach:
    /// as before E20), never when past the point by more than this tick's move. Reported:
    /// stood at its point once there (or within one tick's move of it).
    pub(crate) fn emb_stop_tick(&mut self, i: usize) {
        let a = self.emb.arr[i];
        match a {
            ARR_PASSED => return,
            ARR_STANDING => {
                self.emb_stand_short_free(i);
                return;
            }
            ARR_FROZEN => {
                // 23.34, a reach of 0: not taken by this frame's start: the step completes it.
                if self.emb.frame_tick > self.emb.arr_tick[i] {
                    self.emb_complete_stop(i, f32::INFINITY);
                }
                return;
            }
            _ => {}
        }
        let v = self.veh[i];
        if !crate::tick::on_stop_stretch(&self.net, &v) {
            return;
        }
        let so = junction::stop_on(&self.net, &self.p, &v, v.lane);
        let tau = self.tick_s();
        if a == ARR_DRIVING {
            // 23.40 (a): reported (in this frame or, not taken, an earlier one): it goes on by
            // the ordinary rules and is stood at its point once there.
            if v.s + v.v * tau >= so || (v.v < self.p.standing_speed && so - v.s <= STOP_SNAP_M) {
                self.emb_complete_stop(i, f32::INFINITY);
            }
            return;
        }
        let reach = self.emb.reach[i];
        let present = reach < 0.0;
        // Rule 3: past by more than this tick's move (the step's own reach: by 1 m).
        let past = if present {
            1.0
        } else {
            self.next[i].ds.max(0.0)
        };
        if v.s > so + past {
            self.emb.arr[i] = ARR_PASSED;
            self.emb.stats.past_stop += 1;
            return;
        }
        let reached = if present {
            crate::tick::at_curb(&self.net, &self.p, &v, self.lists.list_pos[i] == 0)
        } else if reach == 0.0 {
            self.emb_reach0_reached(i, so, tau)
        } else {
            v.s >= so - reach
        };
        if !reached {
            return;
        }
        self.emb_report(i, ReportKind::ReachedStop);
        self.emb.arr_tick[i] = self.ticks;
        self.emb.arr_at[i] = self.event_clock.1;
        if reach == 0.0 {
            // It moves no further in this frame: handed back short of its point with its speed.
            self.emb.arr[i] = ARR_FROZEN;
            self.veh[i].flags |= flag::EMB_PARKED;
            self.drive_keys[i] = DriveKey::STALE;
        } else {
            self.emb.arr[i] = ARR_DRIVING;
            if v.s + v.v * tau >= so || (v.v < self.p.standing_speed && so - v.s <= STOP_SNAP_M) {
                self.emb_complete_stop(i, f32::INFINITY);
            }
        }
    }

    /// CONTRACT 23.41 (a): how far beyond vehicle `i`'s front its stop's point lies, m, when
    /// that point (abreast in its lane, 19.1) is beyond its lane's end and 19.9 stands it at
    /// the lane's end instead; 0 otherwise (not on its stop's stretch, the point within the
    /// lane, or only the short-lane clamp of 19.9: 23.41 (c)).
    pub(crate) fn emb_stop_beyond_lane_m(&self, i: usize) -> f32 {
        let v = &self.veh[i];
        if !self.p.stop_short_lane
            || v.flags & flag::EMB_STOP == 0
            || !crate::tick::on_stop_stretch(&self.net, v)
        {
            return 0.0;
        }
        let point = junction::stop_abreast(&self.net, v, v.lane);
        if point > self.net.lanes[v.lane as usize].length {
            (point - v.s).max(0.0)
        } else {
            0.0
        }
    }

    /// CONTRACT 23.40 (b): vehicle `i`, held standing short of its point (stood behind the
    /// vehicle ahead), drives on to it (`ARR_DRIVING`, by the ordinary rules) once the way is
    /// free: no vehicle ahead in its lane within its queue gap of where it stands, beyond
    /// `STOP_SNAP_M`. At its point it stays.
    fn emb_stand_short_free(&mut self, i: usize) {
        let v = self.veh[i];
        if !crate::tick::on_stop_stretch(&self.net, &v) {
            return;
        }
        let so = junction::stop_on(&self.net, &self.p, &v, v.lane);
        if so - v.s <= STOP_SNAP_M {
            return;
        }
        if self
            .emb_lane_leader(i)
            .is_some_and(|(_, gap)| gap - self.p.s_queue <= STOP_SNAP_M)
        {
            return;
        }
        self.emb.arr[i] = ARR_DRIVING;
        self.veh[i].flags &= !flag::EMB_PARKED;
        self.drive_keys[i] = DriveKey::STALE;
        self.emb.stats.stand_short_freed += 1;
    }

    /// E20, a reach of 0: vehicle `i`'s next move at its speed would reach its point `so`, or
    /// it stands short of it (within the step's own reach) with nothing between.
    fn emb_reach0_reached(&self, i: usize, so: f32, tau: f32) -> bool {
        let v = &self.veh[i];
        v.s + v.v * tau >= so
            || (v.v < self.p.standing_speed
                && v.s >= so - crate::tick::lot_reach_m(&self.p)
                && self
                    .emb_lane_leader(i)
                    .is_none_or(|(_, gap)| gap >= so - v.s - STOP_SNAP_M))
    }

    /// E20 (18.24: the arrival is history, not in the record): vehicle `i` taken over from its
    /// record alone is held at its stop if its place and speed say the step had held it:
    /// standing at its point (within `STOP_SNAP_M` before it, at most 1 m past it), or within
    /// its reach (a reach of 0: its next move at its speed reaches the point; the step's own
    /// reach: as before E20). Reported at the frame's start, as a vehicle the cache kept; not
    /// again in a tick. One past its point is not reported (counted in `past_stop`).
    fn emb_arr_infer(&mut self, i: usize) {
        if !self.emb.hold || self.emb.arr[i] != ARR_NONE {
            return;
        }
        let v = self.veh[i];
        if v.phase != Phase::Driving
            || v.flags & flag::EMB_STOP == 0
            || v.flags & flag::EMB_HOST_MOVED != 0
            || !crate::tick::on_stop_stretch(&self.net, &v)
        {
            return;
        }
        let so = junction::stop_on(&self.net, &self.p, &v, v.lane);
        let tau = self.tick_s();
        let reach = self.emb.reach[i];
        // At a reach of 0 the step stands it at the point itself (short of it: not yet).
        let short = if reach == 0.0 { 0.0 } else { STOP_SNAP_M };
        let standing = v.v == 0.0 && v.s >= so - short && v.s <= so + 1.0;
        let state = if standing {
            ARR_STANDING
        } else if reach < 0.0 {
            if crate::tick::at_curb(&self.net, &self.p, &v, self.lists.list_pos[i] == 0) {
                ARR_DRIVING
            } else {
                ARR_NONE
            }
        } else if v.s > so + v.v * tau {
            ARR_PASSED
        } else if reach == 0.0 {
            if self.emb_reach0_reached(i, so, tau) {
                ARR_FROZEN
            } else {
                ARR_NONE
            }
        } else if v.s >= so - reach {
            ARR_DRIVING
        } else {
            ARR_NONE
        };
        if state == ARR_NONE {
            return;
        }
        self.emb.arr[i] = state;
        if state == ARR_PASSED {
            self.emb.stats.past_stop += 1;
            return;
        }
        // Before this frame: a reach of 0 is completed at the next frame's first tick.
        self.emb.arr_tick[i] = self.ticks.saturating_sub(1);
        self.emb.arr_at[i] = self.now();
        if state != ARR_DRIVING {
            self.veh[i].flags |= flag::EMB_PARKED;
        }
    }

    /// E20: vehicle `i`, reported, is driven the last of the way to its point (by at most
    /// `max_m`, never into the vehicle ahead, never back) and stands there, at rest until the
    /// host takes it or gives it a new stop: short of its point if blocked or farther than
    /// `max_m`.
    fn emb_complete_stop(&mut self, i: usize, max_m: f32) {
        let v = self.veh[i];
        let so = junction::stop_on(&self.net, &self.p, &v, v.lane);
        let mut target = so.min(v.s + max_m);
        // Behind the vehicle ahead: its queue gap, at least the standing gap the law keeps
        // (23.23), as the host's writer expects.
        if let Some((_, gap)) = self.emb_lane_leader(i) {
            target = target.min(v.s + (gap - self.p.s_queue).max(0.0));
        }
        let target = target.max(v.s);
        let w = &mut self.veh[i];
        w.odo += f64::from(target - w.s);
        w.s = target;
        w.v = 0.0;
        self.drive_keys[i] = DriveKey::STALE;
        self.emb.stats.stops_completed += 1;
        self.emb.arr[i] = ARR_STANDING;
        self.veh[i].flags |= flag::EMB_PARKED;
    }

    /// E20 (23.34 (a), (e)): at a frame's start, each vehicle held at its stop is reported
    /// again, and counted.
    fn emb_at_stop_frame(&mut self) {
        if self.emb.at_stop_reported == Some(self.ticks) {
            return;
        }
        self.emb.at_stop_reported = Some(self.ticks);
        let lo = self.emb.reports.len();
        let now = self.event_clock.1;
        let mut n = 0u64;
        for k in 0..self.lists.order.len() {
            let i = self.lists.order[k] as usize;
            let a = self.emb.arr[i];
            if self.veh[i].phase != Phase::Driving
                || !(ARR_DRIVING..=ARR_STANDING).contains(&a)
                || self.veh[i].flags & flag::EMB_HOST_MOVED != 0
            {
                continue;
            }
            n += 1;
            let held = now.0.saturating_sub(self.emb.arr_at[i].0);
            let st = &mut self.emb.stats;
            // 23.40 (c): reported in an earlier frame, not taken, not at its point.
            st.reach_not_taken += u64::from(a == ARR_DRIVING);
            // 23.41 (a): its stop's point beyond its lane's end.
            let beyond = self.emb_stop_beyond_lane_m(i) > 0.0;
            let st = &mut self.emb.stats;
            st.at_stop_beyond_lane += u64::from(beyond);
            st.at_stop_longest_us = st.at_stop_longest_us.max(held);
            st.reached_again += 1;
            let r = Report {
                key: self.emb_key_of(i),
                trip: self.veh[i].trip.trip,
                kind: ReportKind::ReachedStop,
                place: self.emb_place_of(i),
                speed_m_s: self.veh[i].v,
                at: now,
            };
            self.emb_push_report(r);
        }
        self.emb.again = (self.ticks, lo, self.emb.reports.len());
        self.emb.stats.at_stop_now = n;
        self.emb.stats.at_stop_max = self.emb.stats.at_stop_max.max(n);
    }

    /// Slot `i` into `placed`, once (CONTRACT 23.26: bounded by the slots whatever the calls).
    fn emb_mark_placed(&mut self, i: usize) {
        if !self.emb.placed_in[i] {
            self.emb.placed_in[i] = true;
            self.emb.placed.push(i as u32);
        }
    }

    fn emb_clear_placed(&mut self) {
        for k in 0..self.emb.placed.len() {
            let i = self.emb.placed[k] as usize;
            self.emb.placed_in[i] = false;
        }
        self.emb.placed.clear();
    }

    /// S11 (diagnostics): request `mov` of slot `me` refused because a conflicting movement
    /// is held: who holds each held one (`EmbStats::holder_box` and after).
    pub(crate) fn emb_tally_holders(&mut self, me: usize, mov: u32) {
        let sp = self.p.standing_speed;
        let mut st = self.emb.stats;
        st.conflict_refusals += 1;
        for &c in self.net.conflicts_of(mov) {
            let n = u64::from(self.lists.occupants[c as usize]);
            if n == 0 {
                continue;
            }
            let cm = self.net.movements[c as usize];
            let mut found = 0u64;
            for &x in self.lists.lane(cm.lane) {
                let xv = &self.veh[x as usize];
                if x as usize != me && xv.phase == Phase::Driving && xv.lane == cm.lane {
                    st.holder_box[usize::from(xv.v < sp)] += 1;
                    found += 1;
                }
            }
            for &x in self.lists.lane(cm.to_lane) {
                let xv = &self.veh[x as usize];
                if x as usize != me
                    && xv.phase == Phase::Driving
                    && xv.lane == cm.to_lane
                    && xv.rear_mov == c
                {
                    st.holder_rear += 1;
                    found += 1;
                }
            }
            for &x in self.lists.lane(cm.from_lane) {
                let x = x as usize;
                let xv = &self.veh[x];
                if x == me
                    || xv.phase != Phase::Driving
                    || xv.lane != cm.from_lane
                    || !xv.commits[..xv.ncommit as usize].contains(&c)
                {
                    continue;
                }
                found += 1;
                let standing = xv.v < sp;
                st.holder_line[usize::from(standing)] += 1;
                if self.emb.placed_tick[x] != u64::MAX
                    && self.emb.placed_tick[x] >= self.emb.frame_tick
                {
                    st.holder_line_replaced += 1;
                }
                let frames = if self.emb.hold_mov[x] == xv.commits[0] {
                    u32::from(self.emb.hold_n[x]) + 1
                } else {
                    1
                };
                let b = match frames {
                    0..=1 => 0,
                    2..=4 => 1,
                    5..=16 => 2,
                    _ => 3,
                };
                st.holder_line_frames[b] += 1;
                if standing {
                    st.holder_line_standing_frames[b] += 1;
                }
            }
            st.holder_elsewhere += n.saturating_sub(found);
        }
        self.emb.stats = st;
    }

    /// E12: the vehicles `relocate` kept since the last phase, with the lists current: an
    /// overlap at the new place is the host's (18.12); the grants that no longer fit are
    /// given back (the step's own give-back test from the new place; the grant at the lane's
    /// junction if a vehicle now ahead holds none and it can still stop); the vehicles now
    /// behind it give back as behind a put.
    fn emb_settle_moved(&mut self) {
        let tau = self.tick_s();
        for k in 0..self.emb.moved_list.len() {
            let i = self.emb.moved_list[k] as usize;
            let behind = self.emb.moved_mark[i] == 2;
            self.emb.moved_mark[i] = 0;
            if self.veh[i].phase != Phase::Driving {
                continue;
            }
            if self.emb_tail_overlaps(i) || self.emb_overlaps(i) {
                self.emb_exempt(i, Overlap::Relocated);
                self.emb_exempt_partners(i);
            } else if self.emb_box_conflict(i) {
                self.emb_exempt(i, Overlap::Relocated);
            }
            let v = self.veh[i];
            if v.ncommit > 0 {
                let lane = v.lane;
                let length = self.net.lanes[lane as usize].length;
                let here = self.net.movements[v.commits[0] as usize].from_lane == lane;
                let stops = here && junction::can_stop(&self.p, &v, length - v.s, tau);
                // E14: held back by the host, it did not make the move its first grant was
                // for: given back if it can stop, and it asks again from now.
                let held_back = stops && behind && self.p.held_back_give_back;
                let cut = if held_back || (stops && self.ungranted_ahead(i, lane)) {
                    0
                } else {
                    self.give_back_from(i, tau)
                };
                if cut != u8::MAX {
                    self.give_back_commits(i, cut as usize);
                    self.emb.stats.relocated_gave_back += 1;
                }
                if held_back {
                    self.emb.stats.held_back_gave_back += 1;
                    self.emb.regiven[i] = true;
                    self.emb.regiven_frame[i] = self.emb.stats.frames;
                    // At an all-way stop the order is the tick it stopped at the line: now.
                    let node = self.net.lanes[lane as usize].node as usize;
                    if self.net.node_control[node] == traffic_contract::Control::AllWayStop {
                        self.veh[i].stop_tick = self.ticks;
                    }
                }
            }
            let n = self.give_back_behind_join(i);
            self.emb.stats.relocated_behind_gave_back += u64::from(n);
        }
        // With every give-back made, those that cannot stop where they were put are brought
        // to rest (in the order of the list: a vehicle's rest is seen by the ones after it).
        for k in 0..self.emb.moved_list.len() {
            self.emb_rest_as_needed(self.emb.moved_list[k] as usize);
        }
        self.emb.moved_list.clear();
    }

    /// E16 (Option A1): whether an `EMB_OVER_LINE` vehicle (`excess = v.s - lane.length`)
    /// crossing from `from_lane` via movement `m` would overlap or jump ahead of a vehicle already
    /// in `mv.lane` (or, across a short box with `excess >= blen`, in `mv.to_lane`), including one
    /// that exited `from_lane` via `m` earlier in the same tick. A vehicle the host has behind it
    /// (CONTRACT 23.33, `follow::host_behind`) does not block it.
    pub(crate) fn emb_over_line(&self, i: usize, from_lane: u32, m: u32, excess: f32) -> OverLine {
        const EPS: f32 = 1e-3;
        let mv = self.net.movements[m as usize];
        let blen = self.net.lanes[mv.lane as usize].length;
        let mut found = OverLine::Clear;
        // Vehicle `x`, its front `front` past the point where vehicle `i`'s front is `at` past.
        let mut hit = |x: usize, front: f32, at: f32| {
            if x == i || front - self.veh[x].trip.vehicle.length_m >= at + EPS {
                return false;
            }
            let given = &self.emb.given_place;
            let behind = follow::host_behind(&self.net, given, &self.veh, i, x, front - at);
            if behind {
                found = OverLine::Passes;
            }
            !behind
        };
        let mut hits_lane = |l: u32, at: f32| {
            self.lists.lane(l).iter().any(|&x| {
                let o = &self.veh[x as usize];
                o.phase == Phase::Driving && o.lane == l && hit(x as usize, o.s, at)
            })
        };
        if hits_lane(mv.lane, excess) || excess >= blen && hits_lane(mv.to_lane, excess - blen) {
            return OverLine::Blocked;
        }
        if self.lists.last_exit_mov[from_lane as usize] == m {
            if let Some((le, driven)) = self.lists.exit_leader(&self.veh, from_lane) {
                if driven >= 0.0 && hit(le as usize, driven, excess) {
                    return OverLine::Blocked;
                }
            }
        }
        found
    }

    /// CONTRACT 23.33: vehicle `i` has entered its box from past its line, past a vehicle the host
    /// has behind it: if the two overlap in the step's lists it is a conflict the host made, as
    /// 18.12's, until each is clear.
    pub(crate) fn emb_passed(&mut self, i: usize) {
        if self.emb_overlaps(i) || self.emb_tail_overlaps(i) {
            self.emb_exempt(i, Overlap::NoRoomBehind);
            self.emb_exempt_partners(i);
        }
    }

    /// The predecessor lanes vehicle `v`'s tail may still overhang (as `emb_settle` takes
    /// them): from a box, its entry lane (and, when `rear_mov` is set, the earlier box and its
    /// entry lane); from a road lane with `rear_mov`, the box behind and that box's entry lane
    /// (for short boxes whose length is smaller than the vehicle); then, each box held by an
    /// upstream rear hold (`Veh::rear_up`) further back along that chain, and its entry lane.
    fn emb_tail_lanes(&self, v: &Veh) -> [u32; TAIL_MAX] {
        let mut out = [NONE; TAIL_MAX];
        for (o, (lane, _, _)) in out.iter_mut().zip(self.emb_tail_chain(v)) {
            *o = lane;
        }
        out
    }

    /// The lane ends behind vehicle `v`'s front its rear may not have passed, back from its
    /// front, each with how far its front is past that end and the movement it left that lane
    /// by (F2 step 3B'), `NONE` past the last: from a box, its entry lane, then (with
    /// `rear_mov`) the box behind and its entry lane; from a road lane with `rear_mov`, the box
    /// behind and its entry lane; then, back along the chain, each box an upstream rear hold
    /// holds (the box whose exit lane is the last lane so far) and its entry lane, while the
    /// front is less than its length past the last.
    fn emb_tail_chain(&self, v: &Veh) -> [(u32, f32, u32); TAIL_MAX] {
        let mut c = [(NONE, 0.0f32, NONE); TAIL_MAX];
        let l = &self.net.lanes[v.lane as usize];
        let (mut n, mut road, mut d) = if l.is_box() {
            let m = self.net.movements[l.movement as usize];
            c[0] = (m.from_lane, v.s, l.movement);
            if v.rear_mov == NONE {
                return c;
            }
            let r = self.net.movements[v.rear_mov as usize];
            let d = v.s + self.net.lanes[m.from_lane as usize].length;
            c[1] = (r.lane, d, v.rear_mov);
            let d = d + self.net.lanes[r.lane as usize].length;
            c[2] = (r.from_lane, d, v.rear_mov);
            (3, r.from_lane, d)
        } else if v.rear_mov != NONE {
            let r = self.net.movements[v.rear_mov as usize];
            c[0] = (r.lane, v.s, v.rear_mov);
            let d = v.s + self.net.lanes[r.lane as usize].length;
            c[1] = (r.from_lane, d, v.rear_mov);
            (2, r.from_lane, d)
        } else {
            return c;
        };
        // The upstream rear holds: the box before that road lane, and so on back.
        let len = v.trip.vehicle.length_m;
        while n + 2 <= TAIL_MAX && d < len {
            let Some(u) = v
                .rear_up_movs()
                .find(|&u| self.net.movements[u as usize].to_lane == road)
            else {
                break;
            };
            let um = self.net.movements[u as usize];
            let db = d + self.net.lanes[road as usize].length;
            c[n] = (um.lane, db, u);
            let dr = db + self.net.lanes[um.lane as usize].length;
            c[n + 1] = (um.from_lane, dr, u);
            n += 2;
            road = um.from_lane;
            d = dr;
        }
        c
    }

    /// The tail of vehicle `i` over a vehicle on any lane behind it, `i` being the last out of
    /// that lane: in a box, its rear on the entry lane's end (a put or take-over in the box);
    /// on a road lane, its rear in the box behind it or (across a short box) on that box's entry
    /// lane.
    fn emb_tail_overlaps(&self, i: usize) -> bool {
        let v = &self.veh[i];
        let len = v.trip.vehicle.length_m;
        for from in self.emb_tail_lanes(v) {
            if from == NONE {
                continue;
            }
            let Some((le, driven)) = self.lists.exit_leader(&self.veh, from) else {
                continue;
            };
            if le as usize != i || !(driven >= 0.0 && driven < len) {
                continue;
            }
            let length = self.net.lanes[from as usize].length;
            if self.lists.lane(from).iter().any(|&x| {
                let o = &self.veh[x as usize];
                x as usize != i
                    && o.phase == Phase::Driving
                    && o.lane == from
                    && length - o.s + driven - len < -1e-3
            }) {
                return true;
            }
        }
        false
    }

    /// E12, 23.27 (e): vehicle `trip` is held and `r`'s place, carried to the front along the
    /// path (into the step's own box across its lane's end, out of a box onto its exit lane),
    /// is on the lane the step has its front on, no further ahead than it is and no further
    /// back than at the frame's first tick (`Emb::odo_mark`), by 1 mm (23.17).
    fn emb_keeps(&self, r: &VehicleImport) -> Keeps {
        let Some(i) = self.emb_find(r.trip.0) else {
            return Keeps::No;
        };
        let v = &self.veh[i];
        if self.emb.put_wait[i]
            || r.entering
            || v.flags & flag::EMB_HOST_MOVED != 0
            || self.emb.key[i] != r.key.packed()
            || !crate::same_vehicle_type(&v.trip.vehicle, &r.vehicle)
            || !(r.speed_m_s.is_finite() && r.speed_m_s >= 0.0)
        {
            return Keeps::No;
        }
        let Some((hl, hs)) = self.emb_lane_of(r.place) else {
            return Keeps::No;
        };
        let cur = &self.net.lanes[v.lane as usize];
        let via = if cur.is_box() { cur.movement } else { NONE };
        let moving = r.speed_m_s >= self.p.standing_speed;
        let back = Self::emb_back_m(&v.trip.vehicle);
        // CONTRACT 23.37 (a): the step has its front in a box and the host gives it back with
        // its front on the lane that box is entered from, at or before the line, at rest or
        // moving: the same vehicle, wherever on that lane (its history stands); `relocate`
        // takes from it everything it held in that box. Its front is not carried past the
        // line here: a front given before the line is where the host holds it.
        if via != NONE {
            let from = self.net.movements[via as usize].from_lane;
            let c0 = self.emb_front_of(hl, hs, back, &r.route, NONE, false);
            if c0.lane == from && !c0.over && c0.s <= v.s + self.net.lanes[from as usize].length {
                return Keeps::Unentered(i, c0);
            }
        }
        let c = self.emb_front_of(hl, hs, back, &r.route, via, moving);
        // The step's front in the measure of the lane `c` is on: its own lane, or, the host
        // holding its front before a line the step had it past, the lane it entered its box
        // from (23.27 (e): the same vehicle).
        let unenter = c.lane != v.lane;
        let front = if !unenter {
            v.s
        } else if via != NONE && c.lane == self.net.movements[via as usize].from_lane {
            v.s + self.net.lanes[c.lane as usize].length
        } else {
            return Keeps::No;
        };
        const EPS: f32 = 1e-3;
        let moved = (v.odo - self.emb.odo_mark[i]).max(0.0) as f32;
        // 23.27 (e), 23.28: a vehicle whose front is already inside a box and stays inside that
        // same box when held back on its entry lane keeps its box place rather than being rebuilt
        // without `via` (which at speed 0 would evict it from the box into `EMB_OVER_LINE` with
        // `released == false`).
        let kept_in_box =
            cur.is_box() && !unenter && hl != c.lane && c.s > 0.0 && c.s <= front + EPS;
        if !kept_in_box && !(c.s <= front + EPS && c.s >= front - moved - EPS) {
            Keeps::No
        } else if unenter {
            Keeps::Unentered(i, c)
        } else {
            Keeps::Kept(i, c, hl != c.lane)
        }
    }

    /// 23.27 (e): vehicle `i`, whose front the step has in a box, back onto the lane it
    /// entered the box from, as before it crossed the line (the inverse of the crossing in
    /// `tick_move`): the box's grant first again (with `Net::commit_budget` held, the last one is
    /// given back for it), its route one node back, its front at the same point in the lane's
    /// measure (beyond its length; `emb_move_back` then puts it where the host holds it). The
    /// grant still counts in the box's occupancy and the exit lane's room, as it did.
    fn emb_unenter(&mut self, i: usize) {
        let v = self.veh[i];
        let m = self.net.lanes[v.lane as usize].movement;
        let from = self.net.movements[m as usize].from_lane;
        let most = self.net.commit_budget();
        if v.ncommit as usize >= most {
            self.give_back_commits(i, most - 1);
        }
        let n = self.veh[i].ncommit as usize;
        let w = &mut self.veh[i];
        w.commits.copy_within(0..n, 1);
        w.commits[0] = m;
        w.ncommit += 1;
        w.s += self.net.lanes[from as usize].length;
        w.lane = from;
        if w.route_pos > 0 {
            w.route_pos -= 1;
        } else {
            // The route was rebased on the box's exit at the frame's start (the node it is on
            // first): the lane's own node goes in front again, else its next node would be the
            // one beyond the exit and it would never ask for the box (23.37: it must ask). A
            // full route drops its last node and is marked cut, as a plan that long is.
            let len = w.route_len as usize;
            if len >= ROUTE_MAX {
                w.flags |= flag::ROUTE_CUT;
            }
            w.route_len = (len + 1).min(ROUTE_MAX) as u8;
            let r = &mut self.routes[i];
            r.copy_within(0..len.min(ROUTE_MAX - 1), 1);
            r[0] = self.net.lanes[from as usize].node;
        }
        // The box behind the lane is known only while its rear is still in it.
        w.prev_lane = if w.rear_mov != NONE {
            self.net.movements[w.rear_mov as usize].lane
        } else {
            NONE
        };
        if self.lists.last_exit[from as usize] == i as u32 {
            self.lists.last_exit[from as usize] = NONE;
        }
    }

    /// CONTRACT 23.37 (c): vehicle `i`, back on its lane, had its entry given back once more
    /// (the count starts again on another lane).
    fn emb_count_given_back(&mut self, i: usize) {
        let lane = self.veh[i].lane;
        if self.emb.back_lane[i] != lane {
            self.emb.back_lane[i] = lane;
            self.emb.back_n[i] = 0;
        }
        self.emb.back_n[i] = self.emb.back_n[i].saturating_add(1);
        self.emb.stats.entries_given_back += 1;
        if self.emb.back_n[i] >= 2 {
            self.emb.stats.entries_given_back_again += 1;
        }
    }

    /// CONTRACT 23.37 (c): the entries the host gave back of vehicle `i` on the lane it is on.
    fn emb_gave_back_n(&self, i: usize) -> u16 {
        match self.emb.back_lane.get(i) {
            Some(&l) if l == self.veh[i].lane => self.emb.back_n[i],
            _ => 0,
        }
    }

    /// CONTRACT 23.37 (b): vehicle `i`'s entry was given back twice or more on its lane: it
    /// asks after the other requests at its junction.
    pub(crate) fn emb_gave_back_twice(&self, i: usize) -> bool {
        self.emb_gave_back_n(i) >= 2
    }

    /// CONTRACT 23.37 (a'): vehicle `i`'s entry was given back once on its lane: it asks in the
    /// place it had, before the other requests at its junction.
    pub(crate) fn emb_gave_back_once(&self, i: usize) -> bool {
        self.emb_gave_back_n(i) == 1
    }

    /// E12: the held vehicle `i` with its front at `at` (`r`'s place carried, on the lane it
    /// is on), its history kept.
    fn emb_move_back(&mut self, i: usize, r: &VehicleImport, at: Carried) {
        let s = at.s;
        // E14: behind where the step had it (by more than 1 mm, 23.17's tolerance).
        let behind = s < self.veh[i].s - 1e-3;
        // E20: given a place by the host, a vehicle held at its stop is driven to it again.
        if self
            .emb
            .arr
            .get(i)
            .is_some_and(|&a| a == ARR_FROZEN || a == ARR_STANDING)
        {
            self.emb.arr[i] = ARR_DRIVING;
            self.veh[i].flags &= !flag::EMB_PARKED;
        }
        let w = &mut self.veh[i];
        w.odo -= f64::from(w.s - s);
        w.s = s;
        w.v = r.speed_m_s;
        // 23.27 (g): a front the host keeps past the line stays there.
        if at.over {
            w.flags |= flag::EMB_OVER_LINE;
        } else {
            w.flags &= !flag::EMB_OVER_LINE;
        }
        let (lane, len, prev, rear) = (w.lane, w.trip.vehicle.length_m, w.prev_lane, w.rear_mov);
        // Its rear back in the box behind: the movement it came by holds again (carried out of a
        // box, `at.rear`, else the box lane it left, `prev_lane`); not known, 18.10's conservative
        // rear, as a record taken alone.
        if s < len && rear == NONE && !self.net.lanes[lane as usize].is_box() {
            let m = if at.rear != NONE && self.net.movements[at.rear as usize].to_lane == lane {
                at.rear
            } else {
                let pl = (prev != NONE).then(|| self.net.lanes[prev as usize]);
                match pl {
                    Some(l)
                        if l.is_box()
                            && self.net.movements[l.movement as usize].to_lane == lane =>
                    {
                        l.movement
                    }
                    _ => NONE,
                }
            };
            if m != NONE {
                self.veh[i].rear_mov = m;
                self.lists.occupants[m as usize] += 1;
                self.emb_mark_placed(i);
            } else if self.veh[i].flags & flag::EMB_REAR_UNKNOWN == 0 {
                self.veh[i].flags |= flag::EMB_REAR_UNKNOWN;
                self.emb.stats.rear_unknown += 1;
                self.emb_rear_hold(lane, true);
                self.emb_mark_placed(i);
            }
        }
        // Flow pack, `upstream_rear_hold`: put back far enough that its rear is
        // again in a box further back whose upstream rear hold was let go since (its rear had
        // left it), that box holds again: every kept record (`Veh::rear_up`, not held) whose
        // odometer is still ahead of its own. Kept is on the lane it holds, no further back
        // than at the frame's start, so a record kept is of the chain behind that lane (the
        // odometer measures it); none is kept with the flow pack off.
        if behind && self.upstream_rear_hold() {
            let v = self.veh[i];
            for k in 0..REAR_UP_MAX {
                let u = v.rear_up[k];
                // Already held as the vehicle's own rear: a box record by `rear_mov`, a lane
                // record (rear not known) by the rear-unknown hold on that lane just above. A
                // lane record never matches `rear_mov` (`NONE == NONE` is no hold).
                let own = if u.mov != NONE {
                    u.mov == v.rear_mov
                } else {
                    v.flags & flag::EMB_REAR_UNKNOWN != 0 && u.lane == v.lane
                };
                if v.rear_up_is_held(k) || u.is_empty() || v.odo >= u.at || own {
                    continue;
                }
                if u.mov != NONE {
                    self.lists.occupants[u.mov as usize] += 1;
                }
                if u.lane != NONE {
                    self.emb_rear_hold(u.lane, true);
                }
                self.veh[i].rear_up_held |= 1 << k;
                self.emb.stats.rear_up_held_again += 1;
            }
        }
        // Flow pack: held back with its body in a box or its rear in one (a rear
        // movement, or a rear not known), its rear is now short of where it was. A grant given
        // since because its rear had gone by a conflict's clear point
        // (`junction::conflicts_cleared`) may no longer hold: the conflicting grants are tested
        // again with the placed vehicles' (`emb_host_conflicts`, which keeps those still clear).
        if behind && self.flow_on() {
            let v = &self.veh[i];
            if self.net.lanes[v.lane as usize].is_box()
                || v.rear_mov != NONE
                || v.has_rear_up()
                || v.flags & flag::EMB_REAR_UNKNOWN != 0
            {
                self.emb_mark_placed(i);
            }
        }
        if at.plain_mov != NONE {
            self.emb.plain_mov[i] = at.plain_mov;
        } else if !self.net.lanes[lane as usize].is_box() && s >= len {
            self.emb.plain_mov[i] = NONE;
        }
        self.emb_mark_given(i, r.place);
        self.emb.given_tick[i] = self.ticks;
        self.next[i] = Next::idle();
        self.drive_keys[i] = DriveKey::STALE;
        self.pose_fresh[i] = true;
        // The record's route, as a cache hit's (18.14); E19: only a stop for the step's own.
        if !self.own_route_given(i, &r.route) {
            let c = self.emb_route_calc(i, &r.route);
            self.emb_refresh_route(i, &c, false);
            if c.ok {
                self.emb_route_remember(i, &r.route);
            }
        }
        if self.emb.moved_mark[i] == 0 {
            self.emb.moved_list.push(i as u32);
        }
        self.emb.moved_mark[i] = self.emb.moved_mark[i].max(1 + u8::from(behind));
        self.emb.placed_tick[i] = self.ticks;
        self.emb.lists_dirty = true;
        self.emb.stats.relocated_kept += 1;
    }

    /// Takes slot `i` off (the order is compacted by the caller).
    fn emb_take_off_slot(&mut self, i: usize) {
        if self.emb.put_wait[i] {
            // Put and taken off before it was inserted: nothing of it is booked.
            self.emb.put_wait[i] = false;
            self.emb.put_list.retain(|&x| x as usize != i);
        } else {
            self.release_road(i);
        }
        if self.emb.moved_mark[i] != 0 {
            self.emb.moved_mark[i] = 0;
            self.emb.moved_list.retain(|&x| x as usize != i);
        }
        if self.emb.placed_in[i] {
            self.emb.placed_in[i] = false;
            self.emb.placed.retain(|&x| x as usize != i);
        }
        self.emb.regiven[i] = false;
        self.emb.regiven_frame[i] = u64::MAX;
        self.emb.back_n[i] = 0;
        self.emb.back_lane[i] = NONE;
        self.emb.hold_mov[i] = NONE;
        self.emb.hold_n[i] = 0;
        self.emb.route_new[i] = false;
        self.emb.given_at[i] = (NONE, 0);
        self.emb.plain_mov[i] = NONE;
        self.emb_arr_clear(i);
        self.s13_seen[i] = (NONE, NONE);
        if self.veh[i].flags & flag::EMB_HOST_OVERLAP != 0 {
            self.veh[i].flags &= !flag::EMB_HOST_OVERLAP;
            self.emb.exempt = self.emb.exempt.saturating_sub(1);
        }
        let ask = self.veh[i].ask_lane;
        if ask != NONE && self.lists.let_in[ask as usize].slot == i as u32 {
            self.lists.let_in[ask as usize] = crate::state::LetIn::NONE;
        }
        self.veh[i].phase = Phase::Free;
        self.out.views[i] = Default::default();
        self.free_slots.push(i as u32);
        self.emb.lists_dirty = true;
    }

    /// 19.5 and 19.7 completed for puts (E7): a vehicle behind put `i` on its road lane
    /// holding a grant at the lane's junction gives it back at once if it can still stop
    /// before its line, and asks again behind the head ([`Core::give_back_behind_join`], one
    /// function with the full mode's joins, CONTRACT 19.11). The lists are current (the flush
    /// rebuilt them with every put in).
    fn emb_give_back_behind_put(&mut self, i: usize) {
        let n = self.give_back_behind_join(i);
        self.emb.stats.put_give_backs += u64::from(n);
    }

    /// CONTRACT 23.33: vehicle `i` was granted under 23.33's exemption: exempt as a conflict
    /// the host made (18.12), counted.
    pub(crate) fn emb_behind_granted(&mut self, i: usize) {
        self.veh[i].flags |= flag::EMB_BEHIND_GRANT;
        self.emb_exempt(i, Overlap::Behind);
    }

    /// CONTRACT 23.33 (corrected): a vehicle the host put where it cannot stop behind what
    /// stands ahead (the step's following would clamp its travel this tick, its own braking
    /// and the hard cap both too little) is brought to rest at once: its speed becomes 0,
    /// so the vehicle behind it is judged against where it really stops from the tick it is
    /// put, not against a stop at its type's braking. A conflict the host made, counted.
    fn emb_rest_as_needed(&mut self, i: usize) {
        use crate::state::why;
        let v = &self.veh[i];
        // E20 (23.34): a vehicle held at its stop is not driven; its speed is the report's.
        if v.phase != Phase::Driving || v.v <= 0.0 || v.flags & flag::EMB_PARKED != 0 {
            return;
        }
        let nx = follow::drive(&self.ctx(), i);
        // Clamped by a standing vehicle ahead (on its lane or beyond); a clamp at its line or
        // its stop is not this case (a vehicle over its line with no right is E14's and 23.33's
        // first part: brought to rest, it could stop, and would no longer be let on).
        let by = nx.hard_why & !why::CLAMP;
        if nx.hard_why & why::CLAMP == 0
            || (by != why::LEAD_LANE_STANDING && by != why::LEAD_BEYOND_STANDING)
        {
            return;
        }
        self.veh[i].v = 0.0;
        self.emb.stats.put_rested += 1;
    }

    /// 18.12: vehicle `i` is placed where the host put it, overlapping another or with no
    /// room behind: exempt from the overlap checker until it has been clear of every other.
    /// Counted as an overlapping put or take-over record if `count` says so.
    fn emb_exempt(&mut self, i: usize, count: Overlap) {
        if self.veh[i].flags & flag::EMB_HOST_OVERLAP == 0 {
            self.veh[i].flags |= flag::EMB_HOST_OVERLAP;
            self.emb.exempt += 1;
        }
        match count {
            Overlap::Put => self.emb.stats.puts_overlapping += 1,
            Overlap::TakeOver => self.emb.stats.takeover_overlapping += 1,
            Overlap::Relocated => self.emb.stats.relocated_overlapping += 1,
            Overlap::Behind => self.emb.stats.behind_grants += 1,
            Overlap::NoRoomBehind => {}
        }
    }

    /// Vehicle `i` in a box (or with its rear in one) while a movement conflicting with that
    /// box's is in use (a vehicle or a rear in its box, or a grant of it: `Lists::occupants`):
    /// a placement by the host; 18.12 exempts it, and `check_invariants` does not count it in
    /// the conflict test until it is clear.
    fn emb_box_conflict(&self, i: usize) -> bool {
        let v = &self.veh[i];
        let l = &self.net.lanes[v.lane as usize];
        // Check both the box the front is in and `rear_mov` (matching `check_invariants`):
        // a vehicle that crosses a short road into a second box still holds `rear_mov` in the
        // first box until its rear clears.
        // The upstream rear holds (`rear_up`) too: a long vehicle's rear still in earlier boxes.
        [if l.is_box() { l.movement } else { NONE }, v.rear_mov]
            .into_iter()
            .chain(v.rear_up_movs())
            .filter(|&m| m != NONE)
            .any(|m| {
                self.net
                    .conflicts_of(m)
                    .iter()
                    .any(|&c| self.lists.occupants[c as usize] > 0)
            })
    }

    /// 18.12 for both vehicles of an overlap the host's placement of `i` made (as a take-over
    /// marks both): every vehicle `i` overlaps on its lane, the last one out ahead of it
    /// whose tail is over it, and those on the lane behind under its own tail are exempt
    /// too, until each has been clear of every other. A vehicle that must stop at once for
    /// the host's placement is not counted against the one that then closes up behind it.
    fn emb_exempt_partners(&mut self, i: usize) {
        let me = self.veh[i];
        let eps = 1e-3;
        let mark = |c: &mut Self, x: usize| {
            if x != i && c.veh[x].flags & flag::EMB_HOST_OVERLAP == 0 {
                c.veh[x].flags |= flag::EMB_HOST_OVERLAP;
                c.emb.exempt += 1;
            }
        };
        let length = self.net.lanes[me.lane as usize].length;
        if let Some((le, driven)) = self.lists.exit_leader(&self.veh, me.lane) {
            let len = self.veh[le as usize].trip.vehicle.length_m;
            if driven >= 0.0 && driven < len && length - me.s + driven - len < -eps {
                mark(self, le as usize);
            }
        }
        let (a, b) = (
            self.lists.lane_off[me.lane as usize] as usize,
            self.lists.lane_off[me.lane as usize + 1] as usize,
        );
        for k in a..b {
            let x = self.lists.lane_items[k] as usize;
            let o = self.veh[x];
            if x == i || o.phase != Phase::Driving || o.lane != me.lane {
                continue;
            }
            let (front, back) = if o.s >= me.s { (&o, &me) } else { (&me, &o) };
            if front.s - front.trip.vehicle.length_m - back.s < -eps {
                mark(self, x);
            }
        }
        // Under its own tail, on each predecessor lane behind it (its entry lane from a box,
        // or the box behind a road lane and that box's entry lane across a short box), when it
        // is that lane's last out.
        let len = me.trip.vehicle.length_m;
        for from in self.emb_tail_lanes(&me) {
            if from == NONE {
                continue;
            }
            let Some((le, driven)) = self.lists.exit_leader(&self.veh, from) else {
                continue;
            };
            if le as usize != i || !(driven >= 0.0 && driven < len) {
                continue;
            }
            let flen = self.net.lanes[from as usize].length;
            let (a, b) = (
                self.lists.lane_off[from as usize] as usize,
                self.lists.lane_off[from as usize + 1] as usize,
            );
            for k in a..b {
                let x = self.lists.lane_items[k] as usize;
                let o = self.veh[x];
                if x != i
                    && o.phase == Phase::Driving
                    && o.lane == from
                    && flen - o.s + driven - len < -eps
                {
                    mark(self, x);
                }
            }
        }
    }

    /// After the lists are built: the exempt vehicles clear of the vehicles beside them on
    /// their lane (ahead and behind), and with their tail clear of the lane behind them
    /// (`Core::emb_tail_overlaps`: a vehicle put overlapping its follower that has since
    /// driven into the box ahead is not yet clear of it), count again.
    pub(crate) fn emb_clear_exempt(&mut self) {
        if self.emb.exempt == 0 {
            return;
        }
        for k in 0..self.lists.order.len() {
            let i = self.lists.order[k] as usize;
            let v = &self.veh[i];
            if v.flags & flag::EMB_HOST_OVERLAP == 0 {
                continue;
            }
            let behind = v.flags & flag::EMB_BEHIND_GRANT != 0;
            if v.phase == Phase::Driving
                && (self.emb_overlaps(i) || self.emb_tail_overlaps(i) || self.emb_box_conflict(i))
            {
                if behind {
                    self.emb.stats.behind_left += 1;
                }
                continue;
            }
            // 23.33: the conflict the host made lasts while the vehicle crosses the chain it
            // was granted (between two boxes of it, it may be clear for a moment).
            if behind
                && v.phase == Phase::Driving
                && (v.ncommit > 0
                    || v.rear_mov != NONE
                    || v.has_rear_up()
                    || self.net.lanes[v.lane as usize].is_box())
            {
                continue;
            }
            self.veh[i].flags &= !(flag::EMB_HOST_OVERLAP | flag::EMB_BEHIND_GRANT);
            self.emb.exempt -= 1;
        }
    }

    /// 18.12: the vehicle of `trip` is exempt from the overlap checker (it was put or taken
    /// over overlapping another and has not been clear of every other since).
    pub fn emb_overlap_exempt(&self, trip: TripId) -> bool {
        self.emb_find(trip.0)
            .is_some_and(|i| self.veh[i].flags & flag::EMB_HOST_OVERLAP != 0)
    }

    /// The lane its rear may still be on: the road lane before its box, or the box behind it.
    fn emb_prev_lane(&self, v: &Veh) -> u32 {
        let l = &self.net.lanes[v.lane as usize];
        if l.is_box() {
            self.net.movements[l.movement as usize].from_lane
        } else if v.rear_mov != NONE {
            self.net.movements[v.rear_mov as usize].lane
        } else {
            NONE
        }
    }

    /// The settle at a frame's start: everything but the vehicles' places, speeds, rear boxes,
    /// routes and stops is derived again from them (see the module docs).
    pub(crate) fn emb_settle(&mut self) {
        self.sync_chain_budget();
        let n = self.lists.order.len();
        let tick = self.ticks;
        let p = self.p;
        self.emb.stats.frames += 1;
        let forget = self.emb.no_cache;
        // ---- per vehicle
        for k in 0..n {
            let i = self.lists.order[k] as usize;
            self.emb.pend[i] = false;
            if forget && self.veh[i].phase == Phase::Driving {
                // From the record alone (18.10): the box behind is not known.
                let w = &mut self.veh[i];
                w.rear_mov = NONE;
                w.clear_rear_up();
                let l = &self.net.lanes[w.lane as usize];
                if !l.is_box() && w.s < w.trip.vehicle.length_m {
                    w.flags |= flag::EMB_REAR_UNKNOWN;
                }
                self.emb.plain_mov[i] = NONE;
            }
            let v = self.veh[i];
            self.emb.snap[i] = (v.commits, v.ncommit);
            if v.phase != Phase::Driving {
                continue;
            }
            if v.lat != 0.0 {
                self.emb.stats.lat_at_boundary += 1;
            }
            let prev_lane = self.emb_prev_lane(&v);
            let sf = self.emb_speed_factor(v.trip.trip.0);
            // The route from its current node (the host refreshes it; one not refreshed
            // keeps what is still ahead).
            let pos = v.route_pos as usize;
            let len = v.route_len as usize;
            if pos > 0 && pos < len {
                self.routes[i].copy_within(pos..len, 0);
            }
            self.emb_route_forget(i);
            let w = &mut self.veh[i];
            if pos > 0 {
                w.route_len = (len - pos.min(len)).max(1) as u8;
            }
            w.route_pos = 0;
            w.commits = [NONE; MAX_COMMITS];
            w.ncommit = 0;
            w.flags &= !(flag::DENIED
                | flag::STOPPED_AT_LINE
                | flag::EMB_END_SEEN
                | flag::EDIT_GRANT
                | flag::RELEASED
                | flag::RELEASED_BEHIND
                | flag::RTOR_GRANT);
            w.lat = 0.0;
            w.odo = 0.0;
            w.stop_tick = 0;
            w.frontier = NONE;
            w.node_tick = tick;
            w.cross_tick = tick;
            w.cross_edge = NONE;
            w.stand_s = 0.0;
            w.prev_lane = prev_lane;
            w.speed_factor = sf;
            // CONTRACT 27.10's history: none from the record alone.
            w.ask_lane = NONE;
            w.ask_done_node = NONE;
            w.answer = NONE;
            w.let_node = NONE;
            self.next[i] = Next::idle();
            self.drive_keys[i] = DriveKey::STALE;
        }
        // ---- the box bookkeeping and the last vehicles out of each lane
        self.lists.occupants.fill(0);
        self.lists.reserved.fill(0.0);
        self.lists.incoming.fill(0.0);
        self.lists.merge_front.fill(f32::INFINITY);
        self.lists.let_in.fill(crate::state::LetIn::NONE);
        self.lists.insert_tick.fill(u64::MAX);
        self.lists.last_exit.fill(NONE);
        self.lists.last_exit_odo.fill(0.0);
        self.lists.last_exit_trip.fill(u32::MAX);
        self.lists.last_exit_given.fill(0);
        self.lists.last_exit_mov.fill(NONE);
        self.emb.exit_best.fill((f32::INFINITY, u32::MAX));
        for k in 0..n {
            let i = self.lists.order[k] as usize;
            let v = self.veh[i];
            if v.phase != Phase::Driving {
                continue;
            }
            let res = junction::promise_m(&p, &v);
            let l = self.net.lanes[v.lane as usize];
            if l.is_box() {
                self.lists.occupants[l.movement as usize] += 1;
                let to = self.net.movements[l.movement as usize].to_lane as usize;
                self.lists.reserved[to] += res;
            }
            if v.rear_mov != NONE {
                self.lists.occupants[v.rear_mov as usize] += 1;
            }
            if v.flags & flag::EMB_REAR_UNKNOWN != 0 {
                self.emb_rear_hold(v.lane, true);
            }
            // The upstream rear holds (a long vehicle's rear still in boxes further back).
            for r in v.rear_ups() {
                if r.mov != NONE {
                    self.lists.occupants[r.mov as usize] += 1;
                }
                if r.lane != NONE {
                    self.emb_rear_hold(r.lane, true);
                }
            }
            // The lane ends behind its front that its rear has not passed, how far its front
            // is past each, and the movement it left each by (F2 step 3B').
            let len = v.trip.vehicle.length_m;
            for (lane, d, mov) in self.emb_tail_chain(&v) {
                if lane == NONE || d >= len {
                    continue;
                }
                let key = (d, v.trip.trip.0);
                let best = &mut self.emb.exit_best[lane as usize];
                if key.0 < best.0 || (key.0 == best.0 && key.1 < best.1) {
                    *best = key;
                    self.lists.last_exit[lane as usize] = i as u32;
                    self.lists.last_exit_odo[lane as usize] = -(d as f64);
                    self.lists.last_exit_trip[lane as usize] = v.trip.trip.0;
                    self.lists.last_exit_given[lane as usize] = v.given;
                    self.lists.last_exit_mov[lane as usize] = mov;
                }
            }
        }
        self.rebuild_lists();
        self.emb.lists_dirty = false;
        if self.emb.rebuild_settle {
            self.emb.rebuild_settle = false;
            for k in 0..n {
                let i = self.lists.order[k] as usize;
                if self.veh[i].phase != Phase::Driving {
                    continue;
                }
                if self.emb_overlaps(i) || self.emb_tail_overlaps(i) || self.emb_box_conflict(i) {
                    if self.veh[i].flags & flag::EMB_HOST_OVERLAP == 0 {
                        self.veh[i].flags |= flag::EMB_HOST_OVERLAP;
                        self.emb.exempt += 1;
                    }
                    self.emb_exempt_partners(i);
                }
            }
        }
        // ---- standing at an all-way stop line (arrivals of this frame), the frontiers
        for k in 0..n {
            let i = self.lists.order[k] as usize;
            let v = self.veh[i];
            if v.phase != Phase::Driving {
                continue;
            }
            let lane = self.net.lanes[v.lane as usize];
            let w = &mut self.veh[i];
            if !lane.is_box() && v.v < p.standing_speed && lane.length - v.s < p.stop_zone_m {
                w.flags |= flag::STOPPED_AT_LINE;
                w.stop_tick = tick;
            }
            w.frontier = self.net.lanes[follow::frontier_lane(&self.net, w) as usize].junction;
            self.emb.ask[i] = true;
        }
        // ---- the grants, decided again: rounds of requests at each vehicle's frontier
        self.emb_grant_rounds();
        for k in 0..n {
            let i = self.lists.order[k] as usize;
            self.next[i] = Next::idle();
            self.drive_keys[i] = DriveKey::STALE;
            self.emb.ask[i] = false;
        }
        // ---- the insertion envelopes
        let mut inc = std::mem::take(&mut self.lists.incoming);
        {
            let cells = std::cell::Cell::from_mut(&mut inc[..]).as_slice_of_cells();
            let raise = |l: usize, x: f32| {
                if x > cells[l].get() {
                    cells[l].set(x);
                }
            };
            for k in 0..n {
                let i = self.lists.order[k] as usize;
                if self.veh[i].phase == Phase::Driving {
                    self.envelope(&self.veh[i], &raise);
                }
            }
        }
        self.lists.incoming = inc;
        // ---- measures: grants that changed at the frame boundary
        for k in 0..n {
            let i = self.lists.order[k] as usize;
            let v = &self.veh[i];
            let (c, nc) = self.emb.snap[i];
            if nc != v.ncommit || c[..nc as usize] != v.commits[..v.ncommit as usize] {
                self.emb.stats.grants_changed += 1;
                if nc > 0 && v.ncommit == 0 {
                    self.emb.stats.grants_lost += 1;
                }
            }
        }
        // 23.33 (corrected): every vehicle was placed from its record: those that cannot stop
        // behind what stands ahead, with their grants decided again, are brought to rest.
        for k in 0..n {
            self.emb_rest_as_needed(self.lists.order[k] as usize);
        }
        self.emb.pend_any = false;
        self.emb.settle_all = false;
        // S11 (a): the hits' grants against the boxes of the vehicles taken from the record.
        self.emb_host_conflicts();
    }

    /// The frame's start with the cache: only the vehicles marked (taken over from the record
    /// alone, or whose refreshed route left their grants) have their grants decided again,
    /// with the lights of this frame; everything else is kept.
    pub(crate) fn emb_settle_some(&mut self) {
        self.sync_chain_budget();
        if self.emb.lists_dirty {
            self.rebuild_lists();
            self.emb.lists_dirty = false;
        }
        // S11 (a): the hits' kept grants against the boxes of the vehicles taken from the record.
        self.emb_host_conflicts();
        let n = self.lists.order.len();
        let tick = self.ticks;
        let p = self.p;
        for k in 0..n {
            let i = self.lists.order[k] as usize;
            self.emb.ask[i] = false;
            if !self.emb.pend[i] || self.veh[i].phase != Phase::Driving {
                self.emb.pend[i] = false;
                continue;
            }
            let lane = self.net.lanes[self.veh[i].lane as usize];
            let w = &mut self.veh[i];
            if w.flags & flag::STOPPED_AT_LINE == 0
                && !lane.is_box()
                && w.v < p.standing_speed
                && lane.length - w.s < p.stop_zone_m
            {
                w.flags |= flag::STOPPED_AT_LINE;
                w.stop_tick = tick;
            }
            w.frontier = self.net.lanes[follow::frontier_lane(&self.net, w) as usize].junction;
            self.emb.ask[i] = true;
        }
        self.emb_grant_rounds();
        // 23.33 (corrected): a record placed where it cannot stop behind what stands ahead,
        // with its grants decided again.
        for k in 0..n {
            let i = self.lists.order[k] as usize;
            if self.emb.pend[i] {
                self.emb_rest_as_needed(i);
            }
        }
        for k in 0..n {
            let i = self.lists.order[k] as usize;
            if self.emb.pend[i] {
                self.emb.pend[i] = false;
                self.next[i] = Next::idle();
                self.drive_keys[i] = DriveKey::STALE;
            }
            self.emb.ask[i] = false;
        }
        self.emb.pend_any = false;
    }

    /// Rounds of requests at the frontier of each vehicle asked for (`Emb::ask`), each round
    /// served at once; a vehicle granted asks again at its next frontier.
    fn emb_grant_rounds(&mut self) {
        let n = self.lists.order.len();
        for _round in 0..self.net.commit_budget() {
            self.emb_settle_requests();
            if self.reqs.is_empty() {
                break;
            }
            for k in 0..self.reqs.len() {
                let i = self.reqs[k].veh as usize;
                self.emb.tmp[i] = self.veh[i].ncommit;
            }
            // Requests of vehicles that cannot stop before their line are class 3: served
            // first at their junction, the light not asked (going on, they would hold it).
            self.serve_requests();
            for k in 0..n {
                let i = self.lists.order[k] as usize;
                self.emb.ask[i] = false;
            }
            let mut any = false;
            for k in 0..self.reqs.len() {
                let r = self.reqs[k];
                let i = r.veh as usize;
                let grew = self.veh[i].ncommit > self.emb.tmp[i];
                if grew {
                    any = true;
                    self.emb.ask[i] = true;
                    let w = &mut self.veh[i];
                    w.frontier =
                        self.net.lanes[follow::frontier_lane(&self.net, w) as usize].junction;
                } else if r.class == 3 {
                    self.emb.stats.committed_refused += 1;
                }
            }
            if !any {
                break;
            }
        }
    }

    /// One round of the settle's requests: each vehicle asked for computes its decision
    /// (in parallel, without moving) and its request at its frontier goes to `reqs`.
    fn emb_settle_requests(&mut self) {
        let n = self.lists.order.len();
        let per = self.p.chunk.max(1);
        {
            let next = SyncPtr::new(&mut self.next);
            let ctx = Ctx {
                net: &self.net,
                veh: &self.veh,
                routes: &self.routes,
                lists: &self.lists,
                p: &self.p,
                law: &*self.rules.following,
                tick_s: self.cfg.tick_s as f32,
                tick: self.ticks,
                exits: &self.emb.exit,
                given_place: &self.emb.given_place,
                audit: None,
                classes: None,
                flow_off: !self.flow_on(),
                sig: &self.sig,
                rules: self.lane_rules(),
            };
            let (order, ask) = (&self.lists.order, &self.emb.ask);
            self.pool.run(n.div_ceil(per), &|c, _w| {
                for &i in &order[c * per..(c * per + per).min(n)] {
                    let i = i as usize;
                    if !ask[i] || ctx.veh[i].phase != Phase::Driving {
                        continue;
                    }
                    // SAFETY: each slot appears once in `order`.
                    let nx = unsafe { next.get(i) };
                    *nx = follow::drive(&ctx, i);
                    // A request from where it stands (no move in a settle).
                    nx.ds = 0.0;
                }
            });
        }
        if self.p.join_chain {
            self.clear_request_etas();
        }
        self.reqs.clear();
        let tau = self.tick_s();
        for k in 0..n {
            let i = self.lists.order[k] as usize;
            if !self.emb.ask[i] {
                continue;
            }
            if let Some(mut r) = self.request_of(i, self.veh[i].ncommit) {
                if !junction::can_stop(&self.p, &self.veh[i], r.dist, tau) {
                    r.class = 3;
                }
                if self.reqs.len() < self.reqs.capacity() {
                    self.reqs.push(r);
                }
            }
        }
    }

    /// Builds the embedded mode's maps from the network (allocates on first build or growth;
    /// reuses and scrubs existing per-slot buffers across warm rebuilds).
    fn emb_build_maps(&mut self, network: &Network, preserve_keys: bool) {
        let mut seg_index = std::collections::HashMap::with_capacity(network.segments.len());
        for (k, s) in network.segments.iter().enumerate() {
            seg_index.insert(s.id.0, k);
        }
        let nodes = self.net.node_lanes.len();
        let e = &mut self.emb;
        reset_cap(&mut e.app_off, network.junctions.len() + 1);
        e.app_node.clear();
        reset_vec(&mut e.node_app, nodes, (NONE, NONE));
        e.app_off.push(0);
        for (j, jn) in network.junctions.iter().enumerate() {
            for (a, ap) in jn.approaches.iter().enumerate() {
                let node = match seg_index.get(&ap.segment.0) {
                    Some(&si) => {
                        let dir = match ap.end {
                            traffic_contract::SegmentEnd::B => Direction::AToB,
                            traffic_contract::SegmentEnd::A => Direction::BToA,
                        };
                        Net::node_of(si, dir)
                    }
                    None => NONE,
                };
                e.app_node.push(node);
                if node != NONE && (node as usize) < nodes {
                    e.node_app[node as usize] = (j as u32, a as u32);
                }
            }
            e.app_off.push(e.app_node.len() as u32);
        }
        let n = self.veh.len();
        let sigs = self.sig.len();
        let lanes = self.net.lanes.len();
        let movs_len = self.net.movements.len();
        reset_vec(&mut e.node_demand, nodes, false);
        reset_cap(&mut e.demands, e.app_node.len());
        reset_cap(&mut e.reports, 2 * n + 1024);
        reset_cap(&mut e.why_ring, WHY_EVENTS);
        e.why_head = 0;
        reset_cap(&mut e.hb_last, n);
        reset_cap(&mut e.hb_spare, n);
        e.hb_tick = u64::MAX;
        reset_vec(&mut e.moved_tick, n, 0);
        reset_vec(&mut e.given_tick, n, u64::MAX);
        reset_vec(&mut e.eval_tick, n, u64::MAX);
        reset_vec(&mut e.light_set, sigs, [false; 2]);
        reset_vec(&mut e.snap, n, ([NONE; MAX_COMMITS], 0));
        reset_vec(&mut e.ask, n, false);
        reset_vec(&mut e.tmp, n, 0);
        reset_vec(&mut e.exit_best, lanes, (f32::INFINITY, u32::MAX));
        reset_cap(&mut e.import_order, n);
        reset_vec(&mut e.hit, n, false);
        if preserve_keys && e.key.len() == n {
            for &i in &self.lists.order {
                let i = i as usize;
                if self.veh[i].phase == Phase::Driving {
                    e.hit[i] = true;
                }
            }
            for i in 0..n {
                if !e.hit[i] {
                    e.key[i] = 0;
                } else {
                    e.hit[i] = false;
                }
            }
        } else {
            reset_vec(&mut e.key, n, 0);
        }
        reset_cap(&mut e.key_ix, n);
        reset_vec(&mut e.pend, n, false);
        e.pend_any = false;
        e.in_frame = false;
        e.exempt = 0;
        e.given_next = 1;
        reset_vec(&mut e.light_changed, sigs, [false; 2]);
        reset_vec(&mut e.light_proj, sigs, [false; 2]);
        reset_vec(&mut e.light_prev, sigs, [Light::Red; 2]);
        reset_vec(&mut e.route_new, n, false);
        reset_vec(&mut e.route_last, n, SavedRoute::default());
        reset_vec(&mut e.route_memo, n, RouteMemo::default());
        reset_vec(&mut e.exit, n, ExitTable::default());
        reset_cap(&mut e.put_list, n);
        reset_vec(&mut e.put_wait, n, false);
        reset_vec(&mut e.odo_mark, n, 0.0);
        e.mark_due = false;
        reset_cap(&mut e.moved_list, n);
        reset_cap(&mut e.placed, n);
        reset_vec(&mut e.mov_mark, movs_len, 0);
        reset_vec(&mut e.placed_tick, n, u64::MAX);
        reset_vec(&mut e.placed_in, n, false);
        reset_vec(&mut e.moved_mark, n, 0);
        reset_vec(&mut e.regiven, n, false);
        reset_vec(&mut e.regiven_frame, n, u64::MAX);
        reset_vec(&mut e.back_n, n, 0);
        reset_vec(&mut e.back_lane, n, NONE);
        reset_vec(&mut e.given_at, n, (NONE, 0));
        reset_vec(&mut e.given_place, n, Place::Nowhere);
        reset_vec(&mut e.plain_mov, n, NONE);
        // E20: a rebuild that keeps the vehicles keeps their arrivals.
        if !preserve_keys || e.arr.len() != n {
            reset_vec(&mut e.reach, n, STOP_REACH_PRESENT);
            reset_vec(&mut e.arr, n, ARR_NONE);
            reset_vec(&mut e.arr_tick, n, u64::MAX);
            reset_vec(&mut e.arr_at, n, SimTime(0));
        }
        reset_vec(&mut e.hold_mov, n, NONE);
        reset_vec(&mut e.hold_n, n, 0);
        e.mov_gen = 0;
        e.settle_all = false;
        e.rebuild_settle = false;
        // The movements into each road lane (18.10). A turn back in place (no length, 23.44) is
        // not one of them where the lane has another way in: a rear not known is not taken to be
        // in a turn its vehicle hardly ever made, which would shut the way through beside it. By
        // the road, not `TurnKind`: the kind is read off the curve, and one of 1 mm has none.
        let net = &self.net;
        let road = |l: u32| net.node_segment[net.lanes[l as usize].node as usize];
        let back = |m: &crate::net::Movement| {
            e.no_length[m.lane as usize] && road(m.from_lane) == road(m.to_lane)
        };
        let mut other_way = vec![false; lanes];
        for m in net.movements.iter().filter(|m| !back(m)) {
            other_way[m.to_lane as usize] = true;
        }
        let held = |m: &crate::net::Movement| !(back(m) && other_way[m.to_lane as usize]);
        reset_vec(&mut e.into_off, lanes + 1, 0);
        for m in net.movements.iter().filter(|m| held(m)) {
            e.into_off[m.to_lane as usize + 1] += 1;
        }
        for l in 0..lanes {
            e.into_off[l + 1] += e.into_off[l];
        }
        let mut fill = e.into_off.clone();
        reset_vec(&mut e.into_movs, movs_len, NONE);
        for (k, m) in net.movements.iter().enumerate().filter(|(_, m)| held(m)) {
            let at = &mut fill[m.to_lane as usize];
            e.into_movs[*at as usize] = k as u32;
            *at += 1;
        }
    }

    /// CONTRACT 12.10: lane `l` is `len` metres long (its polyline is stretched to it). A length
    /// of 0 or less is not applied here; 23.44's `IN_PLACE_M` is.
    fn emb_set_length(&mut self, l: u32, len: f32) {
        if l == NONE || !(len.is_finite() && len > 0.0) {
            return;
        }
        let lane = self.net.lanes[l as usize];
        let (a, c) = (lane.pt_off as usize, lane.pt_len as usize);
        if c == 0 {
            return;
        }
        let old = self.net.pts_s[a + c - 1];
        if old > 0.0 {
            let k = len / old;
            for x in &mut self.net.pts_s[a..a + c] {
                *x *= k;
            }
        }
        self.net.pts_s[a + c - 1] = len;
        self.net.lanes[l as usize].length = len;
    }

    /// 18.19 (measures): the hard brakes planned at this tick, by what changed for the vehicle
    /// at the frame's boundary (see `EmbStats::hard_cause`), plus `first_tick_hard` when
    /// `first_tick` is true. Scans only chunks marked in `hard_chunks` (unless `all_chunks` is
    /// set when chunk count exceeds the bitmask capacity).
    pub(crate) fn emb_hard_tally(
        &mut self,
        first_tick: bool,
        hard_chunks: &[u64; 16],
        all_chunks: bool,
        per: usize,
    ) {
        let n = self.lists.order.len();
        if n == 0 {
            return;
        }
        let t = (self.ticks.saturating_sub(self.emb.frame_tick)).min(7) as usize;
        let f0 = self.emb.frame_tick;
        let mut visit_chunk = |c: usize| {
            let start = c * per;
            let end = (start + per).min(n);
            for k in start..end {
                let i = self.lists.order[k] as usize;
                let nx = &self.next[i];
                if !nx.hard || self.veh[i].phase != Phase::Driving {
                    continue;
                }
                let v = &self.veh[i];
                if first_tick {
                    let fc = if v.ncommit > 0 {
                        0
                    } else if nx.req_mov != NONE && v.flags & flag::DENIED != 0 {
                        1
                    } else if nx.req_mov != NONE {
                        2
                    } else {
                        3
                    };
                    self.emb.stats.first_tick_hard[fc] += 1;
                }
                let lane = v.lane as usize;
                // Its approach's signal group, if its lane is a signalled approach.
                let light = if self.net.lanes[lane].is_box() {
                    None
                } else {
                    let node = self.net.lanes[lane].node;
                    self.emb
                        .node_app
                        .get(node as usize)
                        .and_then(|&(j, _)| self.net.junctions.get(j as usize))
                        .filter(|j| j.signal != NONE)
                        .map(|j| {
                            (
                                j.signal as usize,
                                self.net.node_group[node as usize] as usize,
                            )
                        })
                };
                let pos = self.lists.list_pos[i] as usize;
                let ahead = if pos > 0 && pos != u32::MAX as usize {
                    Some(self.lists.lane(v.lane)[pos - 1])
                } else {
                    self.lists.exit_leader(&self.veh, v.lane).map(|x| x.0)
                };
                let placed =
                    |u: &Veh| u.created_tick >= f0 || u.flags & flag::EMB_HOST_OVERLAP != 0;
                let c = if self.emb.route_new[i] {
                    0
                } else if light.is_some_and(|(s, g)| self.emb.light_changed[s][g]) {
                    1
                } else if placed(v) || ahead.is_some_and(|a| placed(&self.veh[a as usize])) {
                    2
                } else if light.is_some_and(|(s, g)| self.emb.light_proj[s][g]) {
                    3
                } else {
                    4
                };
                let st = &mut self.emb.stats;
                st.hard_cause[t][c] += 1;
                if c == 4 && t == 0 && (st.hard_nothing_n as usize) < st.hard_nothing.len() {
                    st.hard_nothing[st.hard_nothing_n as usize] = (v.trip.trip.0, self.ticks);
                    st.hard_nothing_n += 1;
                }
            }
        };
        if all_chunks {
            for c in 0..n.div_ceil(per) {
                visit_chunk(c);
            }
        } else {
            for (word_ix, &word) in hard_chunks.iter().enumerate() {
                let mut w = word;
                while w != 0 {
                    let bit = w.trailing_zeros() as usize;
                    visit_chunk((word_ix << 6) | bit);
                    w &= w - 1;
                }
            }
        }
    }

    /// Inside a frame the host's lights are carried on by their timers toward the restrictive
    /// side only: a green whose time is up shows yellow (its end unknown until the host's next
    /// frame), a yellow whose time is up shows red; a red stays red until the host says green.
    pub(crate) fn emb_project_lights(&mut self) {
        let tau = self.tick_s();
        for s in 0..self.sig.len() {
            for g in 0..2 {
                if !self.emb.light_set[s][g] {
                    continue;
                }
                let st = &mut self.sig[s];
                st.timers[g] -= tau;
                if st.timers[g] > 1e-4 {
                    continue;
                }
                match st.lights[g] {
                    Light::Green => {
                        st.lights[g] = Light::Yellow;
                        st.timers[g] = f32::INFINITY;
                        self.emb.stats.lights_projected += 1;
                        self.emb.light_proj[s][g] = true;
                    }
                    Light::Yellow => {
                        st.lights[g] = Light::Red;
                        st.timers[g] = f32::INFINITY;
                        self.emb.stats.lights_projected += 1;
                        self.emb.light_proj[s][g] = true;
                    }
                    Light::Red => st.timers[g] = 0.0,
                }
            }
        }
    }

    /// 18.2, 18.11: marks the vehicles whose record equals what was handed out (`Emb::hit`,
    /// and the top bit of the record's index in `ord`); returns how many.
    fn emb_match(&mut self, vehicles: &[VehicleImport], ord: &mut [(u32, u32)]) -> usize {
        let mut ix = std::mem::take(&mut self.emb.key_ix);
        ix.clear();
        for &i in &self.lists.order {
            self.emb.hit[i as usize] = false;
            if self.veh[i as usize].phase == Phase::Driving {
                ix.push((self.emb.key[i as usize], i));
            }
        }
        ix.sort_unstable();
        let mut hits = 0;
        for e in ord.iter_mut() {
            let r = &vehicles[e.1 as usize];
            let key = r.key.packed();
            let at = ix.partition_point(|x| x.0 < key);
            let Some(&(k, slot)) = ix.get(at) else {
                continue;
            };
            let i = slot as usize;
            // 23.5: no cache entry for a vehicle the host moved.
            if k != key
                || self.emb.hit[i]
                || r.entering
                || self.veh[i].flags & flag::EMB_HOST_MOVED != 0
            {
                continue;
            }
            let v = &self.veh[i];
            if v.trip.trip != r.trip
                || !crate::same_vehicle_type(&v.trip.vehicle, &r.vehicle)
                || self.emb_hb_speed(i).to_bits() != r.speed_m_s.to_bits()
                || !same_place(self.emb_place_of(i), r.place)
            {
                continue;
            }
            // The route is not in the hand-back record: one that differs from the route held
            // is a refreshed route, as at a frame's start.
            if !self.own_route_given(i, &r.route) {
                let c = self.emb_route_calc(i, &r.route);
                self.emb_refresh_route(i, &c, false);
            }
            // E8: a table holds until the vehicle is next taken over.
            self.veh[i].flags &= !flag::EMB_EXIT_TABLE;
            self.emb.hit[i] = true;
            e.1 |= 1 << 31;
            hits += 1;
        }
        self.emb.key_ix = ix;
        hits
    }

    /// A take-over without a hit: every vehicle from the record alone, decided again at the
    /// next frame's start.
    fn emb_take_all(&mut self, clock: Clock, vehicles: &[VehicleImport], ord: &[(u32, u32)]) {
        // Every grant is decided again from the records: nothing placed to test against.
        self.emb_clear_placed();
        // The step's own vehicles go.
        let mut rp = 0;
        for k in 0..self.lists.order.len() {
            let i = self.lists.order[k] as usize;
            if self.veh[i].phase == Phase::Driving {
                self.emb.stats.cache_dropped += 1;
                // Both in trip order: one walk finds the records.
                let t = self.veh[i].trip.trip.0;
                while rp < ord.len() && ord[rp].0 < t {
                    rp += 1;
                }
                if rp == ord.len() || ord[rp].0 != t {
                    self.emb_event_of(i, TripEventKind::Dropped);
                } else {
                    self.own_save_plan(i, (ord[rp].1 & !(1 << 31)) as usize);
                }
            }
            self.emb_forget_slot(i);
            self.veh[i].phase = Phase::Free;
            self.out.views[i] = Default::default();
        }
        self.emb.exempt = 0;
        self.lists.order.clear();
        self.ended.clear();
        self.free_slots.clear();
        self.free_slots.extend((0..self.veh.len() as u32).rev());
        self.ticks = clock.now.0 / self.tick_us;
        self.acc_us = clock.carry.0;
        self.stats.ticks = self.ticks;
        self.event_clock = (self.ticks, self.now());
        // 18.21: given in the records' order.
        let base = self.emb.given_next;
        self.emb.given_next += vehicles.len() as u64;
        for &(_, k) in ord {
            let k = k & !(1 << 31);
            let r = &vehicles[k as usize];
            self.emb.stats.cache_misses += 1;
            let placed = self.emb_place(r, base + k as u64);
            if let Ok(i) = placed {
                self.own_keep_plan(i, k as usize);
            }
            if let Err(e) = placed {
                self.emb.stats.not_placed += 1;
                self.emb_push_report(Report {
                    key: r.key,
                    trip: r.trip,
                    kind: ReportKind::NotPlaced(e),
                    place: r.place,
                    speed_m_s: r.speed_m_s,
                    at: self.now(),
                });
            }
        }
        // Overlaps: the one behind is refused.
        self.rebuild_lists();
        if self.emb.hold {
            for k in 0..self.lists.order.len() {
                self.emb_arr_infer(self.lists.order[k] as usize);
            }
        }
        for k in 0..self.lists.order.len() {
            let i = self.lists.order[k] as usize;
            let pos = self.lists.list_pos[i] as usize;
            let lane = self.veh[i].lane;
            if pos == 0 {
                continue;
            }
            let a = self.lists.lane(lane)[pos - 1] as usize;
            let (av, bv) = (&self.veh[a], &self.veh[i]);
            if av.s - av.trip.vehicle.length_m - bv.s < -1e-3 {
                // 18.12: the host's places are taken as they are.
                self.emb_exempt(i, Overlap::TakeOver);
                if self.veh[a].flags & flag::EMB_HOST_OVERLAP == 0 {
                    self.veh[a].flags |= flag::EMB_HOST_OVERLAP;
                    self.emb.exempt += 1;
                }
            }
        }
        self.emb.lists_dirty = true;
        self.emb.settle_all = true;
        for k in 0..self.lists.order.len() {
            let i = self.lists.order[k] as usize;
            self.pose_fresh[i] = true;
        }
    }

    /// A take-over with hits (at the step's own clock): the hits keep everything, the step's
    /// other vehicles are let go, the other records are placed from the record alone and
    /// decided again at the next frame's start.
    fn emb_take_some(&mut self, vehicles: &[VehicleImport], ord: &[(u32, u32)]) {
        let held = self
            .lists
            .order
            .iter()
            .filter(|&&i| self.veh[i as usize].phase == Phase::Driving)
            .count();
        let hits = ord.iter().filter(|e| e.1 & (1 << 31) != 0).count();
        if hits == ord.len() && hits == held {
            // Every record a hit, nothing else held: the state is kept as it is.
            self.emb.stats.cache_hits += hits as u64;
            return;
        }
        let mut rp = 0;
        for k in 0..self.lists.order.len() {
            let i = self.lists.order[k] as usize;
            if self.veh[i].phase == Phase::Driving && !self.emb.hit[i] {
                self.emb.stats.cache_dropped += 1;
                // Both in trip order: one walk finds the records.
                let t = self.veh[i].trip.trip.0;
                while rp < ord.len() && ord[rp].0 < t {
                    rp += 1;
                }
                if rp == ord.len() || ord[rp].0 != t {
                    self.emb_event_of(i, TripEventKind::Dropped);
                } else {
                    self.own_save_plan(i, (ord[rp].1 & !(1 << 31)) as usize);
                }
                if self.veh[i].flags & flag::EMB_HOST_OVERLAP != 0 {
                    self.veh[i].flags &= !flag::EMB_HOST_OVERLAP;
                    self.emb.exempt = self.emb.exempt.saturating_sub(1);
                }
                let ask = self.veh[i].ask_lane;
                if ask != NONE && self.lists.let_in[ask as usize].slot == i as u32 {
                    self.lists.let_in[ask as usize] = crate::state::LetIn::NONE;
                }
                self.release_road(i);
                self.emb_forget_slot(i);
                self.veh[i].phase = Phase::Free;
                self.out.views[i] = Default::default();
                self.free_slots.push(i as u32);
            }
        }
        self.compact_order();
        // 18.21: the misses are given in the records' order, after every vehicle held; a hit
        // keeps the number it had.
        let base = self.emb.given_next;
        self.emb.given_next += vehicles.len() as u64;
        for &(_, k) in ord {
            if k & (1 << 31) != 0 {
                self.emb.stats.cache_hits += 1;
                continue;
            }
            let r = &vehicles[k as usize];
            self.emb.stats.cache_misses += 1;
            match self.emb_place(r, base + k as u64) {
                Ok(i) => {
                    self.emb.hit[i] = false;
                    self.own_keep_plan(i, k as usize);
                    self.emb.pend[i] = true;
                    // S11 (a): the hits keep their grants; tested against it at the settle.
                    self.emb_mark_placed(i);
                }
                Err(e) => {
                    self.emb.stats.not_placed += 1;
                    self.emb_push_report(Report {
                        key: r.key,
                        trip: r.trip,
                        kind: ReportKind::NotPlaced(e),
                        place: r.place,
                        speed_m_s: r.speed_m_s,
                        at: self.now(),
                    });
                }
            }
        }
        // 18.12: the host's places are taken as they are; overlaps are exempt.
        // Only the misses placed above are booked here; a cache hit whose grants were trimmed in
        // `emb_match` also has `pend[i]` set (for `emb_settle_some`), and is already booked.
        self.rebuild_lists();
        let mut placed = 0usize;
        for k in 0..self.lists.order.len() {
            let i = self.lists.order[k] as usize;
            if !self.emb.pend[i] || self.emb.hit[i] {
                continue;
            }
            placed += 1;
            self.emb_arr_infer(i);
            if self.emb_overlaps(i) {
                self.emb_exempt(i, Overlap::TakeOver);
            }
            self.emb_book_one(i);
            self.pose_fresh[i] = true;
        }
        self.emb.pend_any |= placed > 0;
        self.emb.lists_dirty = true;
    }

    /// E17: rebuilds the stand-alone [`traffic_contract::StepOutput`] (`output::build`) for
    /// the current embedded state. Embedded mode skips this per frame while
    /// [`crate::StepParams::emb_poses`] is false (hosts consume [`EmbeddedStep::handback`]);
    /// call this before [`traffic_contract::TrafficStep::output`] for a one-shot snapshot of
    /// `vehicles`, lists, `census` or `signals`.
    pub fn emb_build_output(&mut self) {
        let alpha = self.acc_us as f32 / self.tick_us as f32;
        crate::output::build(self, alpha.min(1.0));
    }
}

/// The embedded interface's bodies; [`EmbeddedStep`] calls them under the guard of 23.43.
impl Core {
    fn emb_build_embedded(&mut self, network: &Network, lengths: &LaneLengths) {
        // CONTRACT 12.9: the lots are the host's.
        self.cfg.net.lots = false;
        let was_on = self.emb.on;
        let old_given_next = if was_on {
            self.emb_free_ended();
            self.emb.given_next.max(1)
        } else {
            1
        };
        // E18: the junctions of its own before this build, by the host's junction id.
        let old_own: Vec<u32> = if was_on {
            (0..self.emb.own.len().min(self.net.signals.len()))
                .filter(|&s| self.emb.own[s])
                .map(|s| self.net.junction_ids[self.net.signals[s] as usize])
                .collect()
        } else {
            Vec::new()
        };
        crate::edit::rebuild_as(self, network, true);
        for r in &lengths.roads {
            if r.segment as usize >= self.net.segment_ids.len() {
                continue;
            }
            let node = Net::node_of(r.segment as usize, r.direction);
            if r.lane < self.net.node_lanes[node as usize] {
                let l = self.net.lane_of(node, r.lane);
                self.emb_set_length(l, r.length_m);
            }
        }
        self.emb.no_length.clear();
        self.emb.no_length.resize(self.net.lanes.len(), false);
        for t in &lengths.turns {
            let m = self.emb_mov(t.junction, t.turn);
            if m != NONE {
                let l = self.net.movements[m as usize].lane;
                if l != NONE && t.length_m.is_finite() && t.length_m <= 0.0 {
                    // CONTRACT 23.44: no length from the host is a turn in place, the
                    // dataset's own form for one (1 mm), never the curve.
                    self.emb_set_length(l, IN_PLACE_M);
                    self.emb.no_length[l as usize] = true;
                } else {
                    self.emb_set_length(l, t.length_m);
                }
            }
        }
        self.emb_build_maps(network, was_on);
        // E19 (23.32 (a)): the switch as last given.
        let was_own = was_on && self.emb.own_routes;
        self.emb.own_routes = self.emb.own_routes_set > 0;
        self.emb.record_len = self.emb.own_routes_set.min(MAX_NEXT as u8);
        // E20 (23.34): the switch as last given.
        self.emb.hold = !self.emb.hold_off_set;
        if self.emb.own_routes {
            let n = self.veh.len();
            // The segments last handed back are the old network's indices: after any build
            // every vehicle's segments are handed back again (as a change, 23.32 (h)).
            self.emb.route_sent.clear();
            self.emb.route_sent.resize(n, SentRoute::default());
            if self.emb.keep.len() != n {
                self.emb.keep.clear();
                self.emb.keep.resize(n, Default::default());
            }
            if !was_own || self.emb.mask.len() != n {
                self.emb.mask.clear();
                self.emb.mask.resize(n, u64::MAX);
            }
            // CONTRACT 23.38: kept by slot (its offsets and side need no node of the old
            // network: the node is the vehicle's `dest_node`, remapped by the rebuild).
            if !was_own || self.emb.stop2.len() != n {
                self.emb.stop2.clear();
                self.emb.stop2.resize(n, StopAlt::default());
                self.emb.passed.clear();
                self.emb.passed.resize(n, 0);
            }
            self.emb.seg_either.clear();
            self.emb
                .seg_either
                .resize(self.net.segment_ids.len(), false);
            for g in network.seat_groups.iter().filter(|g| g.either_direction) {
                if let Some(k) = self
                    .net
                    .segment_ids
                    .iter()
                    .position(|&id| id == g.curb.segment.0)
                {
                    self.emb.seg_either[k] = true;
                }
            }
        } else {
            self.emb.route_sent = Vec::new();
            self.emb.mask = Vec::new();
            self.emb.keep = Vec::new();
            self.emb.stop2 = Vec::new();
            self.emb.passed = Vec::new();
            self.emb.seg_either = Vec::new();
        }
        self.emb_build_own(&old_own);
        self.emb.exempt = 0;
        if was_on {
            self.emb.given_next = old_given_next;
            for k in 0..self.lists.order.len() {
                let i = self.lists.order[k] as usize;
                let v = self.veh[i];
                if v.phase != Phase::Driving {
                    continue;
                }
                let l = self.net.lanes[v.lane as usize];
                let s = if l.is_box() {
                    v.s.clamp(0.0, (l.length - 0.01).max(0.0))
                } else if v.flags & flag::EMB_OVER_LINE == 0 {
                    v.s.min(l.length)
                } else {
                    v.s
                };
                self.veh[i].s = s;
                if !l.is_box() && v.rear_mov != NONE && s >= v.trip.vehicle.length_m {
                    self.release_mov(v.rear_mov);
                    self.veh[i].rear_mov = NONE;
                }
                if !l.is_box() && s >= v.trip.vehicle.length_m {
                    self.release_rear_up(i, false);
                }
                if !l.is_box() && v.flags & flag::EMB_REAR_UNKNOWN != 0 {
                    if s >= v.trip.vehicle.length_m {
                        self.veh[i].flags &= !flag::EMB_REAR_UNKNOWN;
                    } else {
                        self.emb_rear_hold(v.lane, true);
                    }
                }
                if self.veh[i].flags & flag::EMB_HOST_OVERLAP != 0 {
                    self.emb.exempt += 1;
                }
                self.pose_fresh[i] = true;
            }
            // Any surviving vehicle is settled anew at the next `begin_frame` against the new
            // topology, lane lengths and lights (`emb_settle` rebuilds `last_exit`, `incoming`,
            // `frontier` and grants).
            self.emb.settle_all = !self.lists.order.is_empty();
            self.emb.rebuild_settle = self.emb.settle_all;
            self.rebuild_lists();
            // If the host's new lane lengths shortened a lane and clamped vehicles into overlap,
            // mark the overlapping pair exempt (18.12) until they separate.
            for k in 0..self.lists.order.len() {
                let i = self.lists.order[k] as usize;
                let pos = self.lists.list_pos[i] as usize;
                if pos == 0 || pos == u32::MAX as usize {
                    continue;
                }
                let lane = self.veh[i].lane;
                let a = self.lists.lane(lane)[pos - 1] as usize;
                let (av, bv) = (&self.veh[a], &self.veh[i]);
                if av.s - av.trip.vehicle.length_m - bv.s < -1e-3 {
                    for x in [a, i] {
                        if self.veh[x].flags & flag::EMB_HOST_OVERLAP == 0 {
                            self.veh[x].flags |= flag::EMB_HOST_OVERLAP;
                            self.emb.exempt += 1;
                        }
                    }
                }
            }
        }
        // 23.27 (d): a vehicle without a right stands with its front the host's margin short
        // of its line. The law sees the line its standing distance less the slack further on,
        // so that it closes up to the margin and the slack (closing up to the margin itself
        // overshoots it within a 2 s tick: hard brakes at the line); the safety cap and the
        // room clamp keep the margin.
        let g0 = follow::law_standing_gap(&*self.rules.following, self.cfg.tick_s as f32);
        // S12 (CONTRACT 23.23): when embedded mode configures a larger standing gap (e.g. the
        // host's 3.0 m) than the stand-alone default `s_queue` (2.0 m), keep `s_queue` at least
        // that standing gap so voluntary lane changes and queue checks stay consistent with it.
        if g0 > self.p.s_queue + 1e-3 {
            self.p.s_queue = g0;
        }
        self.p.line_margin_m = self.p.emb_line_margin_m;
        self.p.line_law_extra_m = (g0 - self.p.emb_line_slack_m).max(0.0);
        // `can_stop` checks `dist - line_margin_m >= v^2/(2b) + stop_eps_m`; a vehicle braking
        // on the law's stopping curve toward `line_margin_m + emb_line_slack_m` must still count
        // as able to stop (23.24), so the float-rounding slack stays below `emb_line_slack_m`.
        self.p.stop_eps_m = self.p.stop_eps_m.min(0.25 * self.p.emb_line_slack_m);
        if self.p.stand_law {
            self.p.stand_clear_m = self.p.line_margin_m + g0 - self.p.line_law_extra_m;
        }
        self.emb.on = true;
        self.emb.lists_dirty = !was_on;
        self.emb.win_last = u64::MAX;
    }

    fn emb_take_over(&mut self, clock: Clock, vehicles: &[VehicleImport]) {
        self.emb_note_handback();
        self.emb_flush_puts();
        self.emb.in_frame = false;
        self.emb_reports_start();
        // In trip order, so that the slots and the reports do not depend on the records'.
        // The cost item: a number for the plans kept from the vehicles this take-over lets go.
        self.emb.keep_stamp += 1;
        self.emb.stats.take_overs += 1;
        let mut ord = std::mem::take(&mut self.emb.import_order);
        ord.clear();
        ord.extend(
            vehicles
                .iter()
                .enumerate()
                .map(|(k, r)| (r.trip.0, k as u32)),
        );
        ord.sort_unstable();
        let hits = if !self.emb.no_cache && clock == self.emb_clock() {
            self.emb_match(vehicles, &mut ord)
        } else {
            0
        };
        if hits == 0 {
            self.emb_take_all(clock, vehicles, &ord);
        } else {
            self.emb_take_some(vehicles, &ord);
        }
        self.emb.import_order = ord;
        self.audit.take_pending = true;
    }

    fn emb_begin_frame(&mut self, lights: &[ApproachLight], routes: &[RouteUpdate]) {
        self.emb_note_handback();
        // The last frame's puts after its ticks (12.12: the host's lot code after the call).
        self.emb_flush_puts();
        self.emb.in_frame = true;
        self.emb.mark_due = true;
        self.event_clock = (self.ticks, self.now());
        self.emb_reports_start();
        if self.ticks > self.emb.frame_tick {
            self.emb.frame_len = self.ticks - self.emb.frame_tick;
        }
        self.emb.frame_tick = self.ticks;
        self.audit.take_frame = std::mem::take(&mut self.audit.take_pending);
        // A route's end is reported once per frame while so (12.4).
        for k in 0..self.lists.order.len() {
            let i = self.lists.order[k] as usize;
            let v = &mut self.veh[i];
            let m = if v.phase == Phase::Driving && v.ncommit > 0 {
                let c0 = v.commits[0];
                if self.net.movements[c0 as usize].from_lane == v.lane {
                    c0
                } else {
                    NONE
                }
            } else {
                NONE
            };
            if m != NONE && self.emb.hold_mov[i] == m {
                self.emb.hold_n[i] = self.emb.hold_n[i].saturating_add(1);
            } else if m != NONE || self.emb.hold_mov[i] != NONE {
                self.emb.hold_mov[i] = m;
                self.emb.hold_n[i] = u16::from(m != NONE);
            }
            let flags = v.flags;
            // E19: the route changes of the last frame have been handed back.
            if flags & (flag::EMB_END_SEEN | flag::EMB_ROUTE_HOLD) != 0 {
                v.flags = flags & !(flag::EMB_END_SEEN | flag::EMB_ROUTE_HOLD);
            }
            if self.emb.route_new[i] {
                self.emb.route_new[i] = false;
            }
            if flags & flag::EMB_HOST_OVERLAP != 0 {
                self.emb.stats.exempt_at_boundary += 1;
            }
        }
        for k in 0..self.emb.demands.len() {
            let d = self.emb.demands[k];
            let node =
                self.emb.app_node[(self.emb.app_off[d.junction as usize] + d.approach) as usize];
            self.emb.node_demand[node as usize] = false;
        }
        self.emb.demands.clear();
        self.out.events.clear();
        self.events_seen = 0;
        self.tick_hashes.clear();
        for s in 0..self.sig.len() {
            // E18: what a signal of its own has not seen yet is kept for its controller.
            if self.emb.own_any && self.emb.own[s] {
                continue;
            }
            self.sig_req[s] = Default::default();
            self.sig_end[s] = [false; 2];
            self.sig_presence[s] = [false; 2];
        }
        // CONTRACT 12.1: the lights of this frame, per approach, onto the approach's group.
        for s in 0..self.sig.len() {
            self.emb.light_prev[s] = [self.sig[s].lights[0], self.sig[s].lights[1]];
        }
        self.emb.light_proj.fill([false; 2]);
        self.emb.light_set.fill([false; 2]);
        for l in lights {
            let Some(&[off, end]) = self.emb.app_off.windows(2).nth(l.junction as usize) else {
                continue;
            };
            if l.approach >= end - off {
                continue;
            }
            let node = self.emb.app_node[(off + l.approach) as usize];
            let sj = self
                .net
                .junctions
                .get(l.junction as usize)
                .map_or(NONE, |j| j.signal);
            if node == NONE || sj == NONE {
                continue;
            }
            // E18 (CONTRACT 23.31 (a)): the lights of a junction of its own are the step's.
            if self.emb.own_any && self.emb.own[sj as usize] {
                continue;
            }
            let (s, g) = (sj as usize, self.net.node_group[node as usize] as usize);
            let st = &mut self.sig[s];
            if self.emb.light_set[s][g] {
                if st.lights[g] != l.light {
                    self.emb.stats.light_disagreements += 1;
                    if restrictive(l.light) > restrictive(st.lights[g]) {
                        st.lights[g] = l.light;
                        st.timers[g] = l.timer_s;
                    }
                }
            } else {
                self.emb.light_set[s][g] = true;
                st.lights[g] = l.light;
                st.timers[g] = l.timer_s;
            }
        }
        for s in 0..self.sig.len() {
            for g in 0..2 {
                self.emb.light_changed[s][g] = self.sig[s].lights[g] != self.emb.light_prev[s][g];
            }
        }
        let full = self.emb.no_cache || self.emb.settle_all;
        let mut cursor = 0usize;
        for u in routes {
            let Some(i) = self.emb_find_cursor(u.trip.0, &mut cursor) else {
                continue;
            };
            // E6: the route given last time, from the same inputs, to a route held as then
            // computed: the calculation would give the same and the comparison "the same".
            if !full && self.emb_route_unchanged(i, &u.route) {
                if self.emb.route_new[i] {
                    self.emb.route_new[i] = false;
                }
                continue;
            }
            // E19 (23.32 (d)): for a vehicle the step plans, only a new stop.
            if self.own_route_given(i, &u.route) {
                continue;
            }
            // The route replaces the one held from its current node on.
            let c = self.emb_route_calc(i, &u.route);
            self.emb_refresh_route(i, &c, full);
            // The held route is now `c` (applied, or already equal); remembered when valid.
            if c.ok {
                self.emb_route_remember(i, &u.route);
            }
        }
        if full {
            self.emb_settle();
        } else if self.emb.pend_any {
            self.emb_settle_some();
        }
        self.emb.win_last = u64::MAX;
        // E20: after the frame's routes (a new stop is no longer at its stop).
        if self.emb.hold {
            self.emb_at_stop_frame();
        }
    }

    fn emb_put(&mut self, vehicle: &VehicleImport) -> Result<(), PlaceError> {
        if !self.emb.in_frame {
            // 18.17: the error value is the answer (a report would be lost at begin_frame).
            self.emb.stats.puts_outside_frame += 1;
            return Err(PlaceError::OutsideFrame);
        }
        // 18.12: accepted wherever its place exists. 18.20: it waits for the next phase,
        // which inserts the tick's puts into the lane lists at once (`emb_flush_puts`).
        // 18.21: given after every vehicle before it.
        let given = self.emb.given_next;
        self.emb.given_next += 1;
        let res = self.emb_place(vehicle, given).map(|i| {
            self.emb.put_wait[i] = true;
            self.emb.put_list.push(i as u32);
            self.audit.inserted(i, self.ticks, crate::audit::ev::PUT);
        });
        if let Err(e) = res {
            self.emb.stats.not_placed += 1;
            self.emb_push_report(Report {
                key: vehicle.key,
                trip: vehicle.trip,
                kind: ReportKind::NotPlaced(e),
                place: vehicle.place,
                speed_m_s: vehicle.speed_m_s,
                at: self.now(),
            });
        }
        self.emb.lists_dirty = true;
        res
    }

    fn emb_take_off(&mut self, trip: TripId) {
        if let Some(i) = self.emb_find(trip.0) {
            self.emb_event_of(i, TripEventKind::TakenOff);
            self.emb_take_off_slot(i);
            self.compact_order();
        }
    }

    fn emb_take_off_many(&mut self, trips: &[TripId]) {
        // The order is sorted by trip with the slots taken off still in it (Free): each is
        // found as before, and the order is compacted once.
        let mut any = false;
        for t in trips {
            if let Some(i) = self.emb_find(t.0) {
                self.emb_event_of(i, TripEventKind::TakenOff);
                self.emb_take_off_slot(i);
                any = true;
            }
        }
        if any {
            self.compact_order();
        }
    }

    fn emb_relocate(&mut self, vehicle: &VehicleImport) -> Result<Relocated, PlaceError> {
        if !self.emb.in_frame {
            // As `put` (18.17), and the vehicle is not taken off.
            self.emb.stats.puts_outside_frame += 1;
            return Err(PlaceError::OutsideFrame);
        }
        match self.emb_keeps(vehicle) {
            Keeps::Kept(i, at, across) => {
                self.emb_move_back(i, vehicle, at);
                self.emb.stats.relocated_across_end += u64::from(across);
                return Ok(Relocated::Kept);
            }
            Keeps::Unentered(i, at) => {
                self.emb_unenter(i);
                // CONTRACT 23.37 (a): it holds nothing in that box (its grant, the box's
                // occupancy, the room promised beyond, and every grant after it are given
                // back); a head waiting at its line, it asks again by the ordinary tests.
                self.give_back_commits(i, 0);
                self.emb_move_back(i, vehicle, at);
                self.emb.stats.relocated_unentered += 1;
                self.emb_count_given_back(i);
                return Ok(Relocated::Kept);
            }
            Keeps::No => {}
        }
        self.emb.stats.relocated_rebuilt += 1;
        self.emb_take_off(vehicle.trip);
        self.emb_put(vehicle).map(|()| Relocated::Rebuilt)
    }

    fn emb_set_route_entry(&mut self, trip: TripId, route: &Route) -> bool {
        let Some(i) = self.emb_find(trip.0) else {
            return false;
        };
        // E19 (23.32 (d)): for a vehicle the step plans, only a new stop.
        if self.own_route_given(i, route) {
            return true;
        }
        // E11: as a cache hit's changed route (`emb_match`): the grants that leave it are
        // given back and the vehicle is settled again at the next `begin_frame`.
        let c = self.emb_route_calc(i, route);
        self.emb_refresh_route(i, &c, false);
        if c.ok {
            self.emb_route_remember(i, route);
        }
        self.drive_keys[i] = DriveKey::STALE;
        c.ok
    }

    fn emb_set_own_routes(&mut self, record_len: u8) {
        self.emb.own_routes_set = record_len;
    }

    fn emb_set_hold_arrivals(&mut self, on: bool) {
        self.emb.hold_off_set = !on;
    }

    fn emb_step_record(&self) -> Option<StepRecord> {
        let own = self.emb.own.iter().filter(|&&o| o).count() as u32;
        Some(self.host_record(own, self.emb.own_routes_set, !self.emb.hold_off_set))
    }

    fn emb_arrival_taken(&mut self, trip: TripId) -> bool {
        let Some(i) = self.emb_find(trip.0) else {
            return false;
        };
        // 23.34 (b): the host's word ends the trip in the step, whether or not the step still
        // holds the arrival (a record the host moved loses it, as all history); a vehicle
        // given without a stop is the host's to take off.
        if self.veh[i].flags & flag::EMB_STOP == 0 {
            return false;
        }
        if !self
            .emb
            .arr
            .get(i)
            .is_some_and(|a| (ARR_DRIVING..=ARR_STANDING).contains(a))
        {
            self.emb.stats.arrivals_taken_unheld += 1;
        }
        self.emb.stats.arrivals_taken += 1;
        // Taken before this frame's first tick: its report of this frame's start is withdrawn
        // (a trip taken is not reported again). Taken later, or before `begin_frame`, the
        // reports already made stand.
        let (t, lo, mut hi) = self.emb.again;
        if t == self.ticks {
            // 23.40 (c): taken before the frame's first tick: not counted as not taken.
            if self.emb.arr.get(i) == Some(&ARR_DRIVING) {
                self.emb.stats.reach_not_taken -= 1;
            }
            // 23.41 (a): nor as held beyond its lane's end.
            if self
                .emb
                .arr
                .get(i)
                .is_some_and(|a| (ARR_DRIVING..=ARR_STANDING).contains(a))
                && self.emb_stop_beyond_lane_m(i) > 0.0
            {
                self.emb.stats.at_stop_beyond_lane -= 1;
            }
            let mut k = lo;
            while k < hi.min(self.emb.reports.len()) {
                let r = &self.emb.reports[k];
                if r.trip == trip && r.kind == ReportKind::ReachedStop {
                    self.emb.reports.remove(k);
                    hi -= 1;
                    self.emb.stats.reached_again -= 1;
                } else {
                    k += 1;
                }
            }
            self.emb.again.2 = hi;
        }
        self.emb_take_off(trip);
        true
    }

    fn emb_route_changes(&mut self, out: &mut Vec<traffic_contract::embedded::RouteHandback>) {
        self.own_route_changes(out);
    }

    fn emb_route_again(&mut self, trip: TripId) -> bool {
        match self.emb_find(trip.0) {
            Some(i) => self.own_route_again(i),
            None => false,
        }
    }

    /// 12.12 and 23.42 (d): serves at most `max_ticks` whole ticks of the carry and `delta`;
    /// of the whole ticks beyond, keeps up to `max_carry_ticks` and drops the rest.
    fn emb_advance(
        &mut self,
        delta: SimDuration,
        max_ticks: u32,
        max_carry_ticks: u32,
    ) -> Advanced {
        let t0 = std::time::Instant::now();
        self.times = Default::default();
        self.acc_us += delta.0;
        let whole = self.acc_us / self.tick_us;
        let n = whole.min(u64::from(max_ticks));
        let carried = (whole - n).min(u64::from(max_carry_ticks));
        let drop = whole - n - carried;
        self.acc_us -= drop * self.tick_us;
        if n > 0 {
            self.emb.win_last = self.ticks + n - 1;
        }
        let mut host = NoHost;
        for k in 0..n {
            self.tick_decide();
            self.tick_move(&mut host);
            self.tick_commit(self.p.emb_poses && k + 2 >= n);
            if self.cfg.record_tick_hashes && self.tick_hashes.len() < self.tick_hashes.capacity() {
                let h = self.state_hash();
                self.tick_hashes.push((self.ticks, h));
            }
        }
        self.acc_us -= n * self.tick_us;
        if n > 0 {
            self.emb.ran = true;
        }
        self.times.ticks = n as u32;
        if self.p.emb_poses {
            let tp = std::time::Instant::now();
            self.emb_build_output();
            self.times.poses_ns += tp.elapsed().as_nanos() as u64;
        }
        self.times.total_ns = t0.elapsed().as_nanos() as u64;
        Advanced {
            ticks: n as u32,
            time: SimDuration(n * self.tick_us),
            now: self.now(),
            carried_ticks: carried as u32,
            dropped: SimDuration(drop * self.tick_us),
        }
    }

    fn emb_frame_ticks_left(&mut self, ticks: u32) {
        self.emb.win_last = self.ticks + (ticks.max(1) as u64) - 1;
    }

    fn emb_tick_decide(&mut self) {
        Core::tick_decide(self);
    }

    fn emb_tick_move(&mut self) {
        Core::tick_move(self, &mut NoHost);
    }

    fn emb_tick_commit(&mut self) -> u64 {
        // The output reads the poses of the frame's last two ticks only, as in `advance`: a
        // pose taken before them is overwritten unread. `self.ticks` is the tick committed now.
        let pose = self.p.emb_poses
            && (self.emb.win_last == u64::MAX || self.ticks + 2 > self.emb.win_last);
        Core::tick_commit(self, pose);
        self.emb.ran = true;
        if self.cfg.record_tick_hashes && self.tick_hashes.len() < self.tick_hashes.capacity() {
            let h = self.state_hash();
            self.tick_hashes.push((self.ticks, h));
        }
        if self.p.emb_poses && self.ticks > self.emb.win_last {
            // The frame's last tick: the output for drawing.
            self.emb_build_output();
        }
        self.ticks
    }

    fn emb_handback(&self, out: &mut Vec<Handback>) {
        let start = out.len();
        for &i in &self.lists.order {
            let i = i as usize;
            if self.emb_handed_back(i) {
                out.push(self.emb_handback_of(i));
            }
        }
        // 18.21: vehicles at an equal place are handed back in the order the host gave them
        // (the lane's order among equals), so that a take-over from these records, which
        // gives them in the records' order, keeps it. Elsewhere the order is by trip id.
        let (off, items) = (&self.lists.lane_off, &self.lists.lane_items);
        for &l in &self.lists.occupied[..self.lists.occupied_len] {
            let it = &items[off[l as usize] as usize..off[l as usize + 1] as usize];
            let mut k = 0;
            while k < it.len() {
                let s0 = self.veh[it[k] as usize].s.to_bits();
                let mut e = k + 1;
                while e < it.len() && self.veh[it[e] as usize].s.to_bits() == s0 {
                    e += 1;
                }
                if e - k > 1 {
                    self.emb_handback_equals(&it[k..e], &mut out[start..]);
                }
                k = e;
            }
        }
    }

    fn emb_why(&self, trip: TripId) -> Option<TripWhy> {
        let last_event = self.emb_last_event(trip.0);
        let Some(i) = self.emb_find(trip.0) else {
            return last_event.map(|e| TripWhy {
                held: false,
                last_event: Some(e),
                place: Place::Nowhere,
                speed_m_s: 0.0,
                own_speed_m_s: 0.0,
                stood_s: 0.0,
                rest: HandbackRest::Moved,
                asleep: false,
                ticks_since_evaluated: u64::MAX,
                host_moved: false,
                host_overlap: false,
                rear_unknown: false,
                released: false,
                handed_back: false,
                last_handback_at: None,
                handback_equals_now: false,
                leader: None,
                grants: 0,
                request: TripRequest::None(NoRequest::NotNearLine),
                at_stop_since: None,
                driving_on_to_stop: false,
                stop_beyond_lane_m: 0.0,
                entries_given_back: 0,
            });
        };
        let v = &self.veh[i];
        let host_moved = v.flags & flag::EMB_HOST_MOVED != 0;
        // 23.35 is about hand-backs: a host-moved vehicle is not handed back, so its speed is
        // its own (the host's, as given).
        let hb_speed = if host_moved {
            v.v
        } else {
            self.emb_hb_speed(i)
        };
        let eval = self.emb.eval_tick[i];
        let (last_handback_at, handback_equals_now) = if !host_moved {
            (Some(self.now()), true)
        } else {
            let hb = &self.emb.hb_last;
            let k = hb.partition_point(|e| e.trip < trip.0);
            match hb.get(k).filter(|e| e.trip == trip.0) {
                Some(e) => (
                    Some(e.at),
                    e.lane == v.lane
                        && e.s.to_bits() == v.s.to_bits()
                        && e.v.to_bits() == hb_speed.to_bits(),
                ),
                None => (None, false),
            }
        };
        Some(TripWhy {
            held: true,
            last_event,
            place: self.emb_place_of(i),
            speed_m_s: hb_speed,
            own_speed_m_s: v.v,
            stood_s: v.stand_s,
            rest: self.emb_rest(i),
            asleep: !host_moved && eval != self.ticks,
            ticks_since_evaluated: if eval == u64::MAX {
                u64::MAX
            } else {
                self.ticks.saturating_sub(eval)
            },
            host_moved,
            host_overlap: v.flags & flag::EMB_HOST_OVERLAP != 0,
            rear_unknown: v.flags & flag::EMB_REAR_UNKNOWN != 0,
            released: self.emb_released(i),
            handed_back: !host_moved,
            last_handback_at,
            handback_equals_now,
            leader: self.emb_lane_leader(i),
            grants: v.ncommit,
            request: self.emb_request_of(i),
            at_stop_since: (ARR_DRIVING..=ARR_STANDING)
                .contains(&self.emb.arr[i])
                .then(|| self.emb.arr_at[i]),
            driving_on_to_stop: self.emb.arr[i] == ARR_DRIVING
                && self.emb.arr_tick[i] < self.emb.frame_tick,
            stop_beyond_lane_m: self.emb_stop_beyond_lane_m(i),
            entries_given_back: self.emb_gave_back_n(i),
        })
    }

    fn emb_speeds(&self, out: &mut Vec<VehicleSpeed>) {
        for &i in &self.lists.order {
            let i = i as usize;
            let v = &self.veh[i];
            // As the hand-back: a host-moved vehicle is not given.
            if v.phase != Phase::Driving || v.flags & flag::EMB_HOST_MOVED != 0 {
                continue;
            }
            out.push(VehicleSpeed {
                key: traffic_contract::embedded::VehicleKey {
                    slot: (self.emb.key[i] >> 32) as u32,
                    stamp: self.emb.key[i] as u32,
                },
                trip: v.trip.trip,
                speed_m_s: self.emb_hb_speed(i),
            });
        }
    }

    fn emb_set_host_moved(&mut self, trip: TripId) -> bool {
        let Some(i) = self.emb_find(trip.0) else {
            return false;
        };
        if self.veh[i].phase != Phase::Driving {
            return false;
        }
        self.veh[i].flags |= flag::EMB_HOST_MOVED;
        // Never reported: what its import reported is withdrawn.
        self.emb.reports.retain(|r| r.trip != trip);
        self.emb.stats.host_moved += 1;
        true
    }

    fn emb_set_own_signals(&mut self, junctions: &[u32]) {
        self.emb.own_want.clear();
        self.emb.own_want.extend_from_slice(junctions);
    }

    fn emb_own_signals(&self, out: &mut Vec<SignalView>) {
        if !self.emb.own_any {
            return;
        }
        for s in 0..self.sig.len() {
            if !self.emb.own[s] {
                continue;
            }
            let st = &self.sig[s];
            // CONTRACT 23.20, 23.31 (c): the green's time left, and no number otherwise.
            let group = |g: usize| GroupState {
                light: st.lights[g],
                timer_s: if st.lights[g] == Light::Green {
                    st.timers[g]
                } else {
                    f32::NAN
                },
            };
            out.push(SignalView {
                junction: self.net.signals[s],
                groups: [group(0), group(1)],
                requests: self.sig_req[s],
                box_hold: self.sig_hold[s],
            });
        }
    }

    fn emb_own_signal_request(
        &mut self,
        junction: u32,
        group: u8,
        flags: RequestFlags,
    ) -> Result<(), SignalCallError> {
        let s = self.emb_own_signal(junction, group)?;
        self.sig_req[s][group as usize].0 |= flags.0;
        Ok(())
    }

    fn emb_own_signal_end_now(&mut self, junction: u32, group: u8) -> Result<(), SignalCallError> {
        let s = self.emb_own_signal(junction, group)?;
        self.sig_end[s][group as usize] = true;
        Ok(())
    }

    fn emb_own_box_hold(&mut self, junction: u32, hold: bool) -> Result<(), SignalCallError> {
        let s = self.emb_own_signal(junction, 0)?;
        self.sig_hold[s] = hold;
        Ok(())
    }

    fn emb_set_exit_lanes(
        &mut self,
        trip: TripId,
        exits: &[Option<u8>],
    ) -> Result<(), ExitLanesError> {
        let Some(i) = self.emb_find(trip.0) else {
            return Err(ExitLanesError::NotOnRoad);
        };
        let v = &self.veh[i];
        let lane = &self.net.lanes[v.lane as usize];
        if v.flags & flag::EMB_HOST_MOVED != 0 || lane.is_box() || lane.node == NONE {
            return Err(ExitLanesError::NotOnRoad);
        }
        if exits.iter().all(Option::is_none) {
            self.veh[i].flags &= !flag::EMB_EXIT_TABLE;
            return Ok(());
        }
        let from = lane.node;
        let pos = v.route_pos as usize;
        if pos + 1 >= v.route_len as usize || self.routes[i][pos] != from {
            return Err(ExitLanesError::NoNextMovement);
        }
        let to = self.routes[i][pos + 1];
        let net = &self.net;
        let (lanes_from, lanes_to) = (net.node_lanes[from as usize], net.node_lanes[to as usize]);
        let mut t = ExitTable {
            from,
            to,
            ..ExitTable::default()
        };
        for (k, x) in exits.iter().enumerate() {
            let Some(x) = *x else {
                continue;
            };
            let entry = k.min(u8::MAX as usize) as u8;
            if k >= lanes_from as usize || k >= t.mov.len() {
                return Err(ExitLanesError::NoSuchLane { entry });
            }
            let m = if x < lanes_to {
                let tl = net.lane_of(to, x);
                net.movements_of_lane(net.lane_of(from, entry))
                    .iter()
                    .copied()
                    .find(|&m| net.movements[m as usize].to_lane == tl)
                    .unwrap_or(NONE)
            } else {
                NONE
            };
            if m == NONE {
                return Err(ExitLanesError::NoSuchMovement { entry, exit: x });
            }
            t.mov[k] = m;
        }
        // A grant made before the table is kept: one into another exit lane refuses it.
        for &m in &v.commits[..v.ncommit as usize] {
            let mv = &net.movements[m as usize];
            let fl = &net.lanes[mv.from_lane as usize];
            if fl.node != from {
                continue;
            }
            let want = t.mov[fl.lane_no as usize];
            if want != NONE && want != m {
                return Err(ExitLanesError::Granted {
                    entry: fl.lane_no,
                    exit: net.lanes[mv.to_lane as usize].lane_no,
                });
            }
        }
        self.emb.exit[i] = t;
        self.veh[i].flags |= flag::EMB_EXIT_TABLE;
        Ok(())
    }

    fn emb_reports(&self) -> &[Report] {
        &self.emb.reports
    }

    fn emb_demands(&self) -> &[ApproachDemand] {
        &self.emb.demands
    }

    fn emb_clock(&self) -> Clock {
        Clock {
            now: self.now(),
            carry: SimDuration(self.acc_us),
        }
    }
}

/// CONTRACT 23.43: the guard round every entry point of the embedded interface. A panic
/// inside the step (in the caller's part or, carried by the pool, a worker's) is caught
/// here; from then on the step is failed and refuses everything that would read or change
/// its state until `build_embedded`. Nothing here allocates unless a panic happened.
impl Core {
    /// CONTRACT 23.43 (d): ends and joins the workers. It may be called twice and in any
    /// state (`&mut self`: never during a pass); afterwards the step runs on the calling
    /// thread alone, with the same bits. The join is bounded by one spin period (100 µs) or
    /// one wake-up per worker. A host calls it on its own disable path while the library is
    /// still loaded, never from the loader's callback at unload.
    pub fn stop_workers(&mut self) {
        self.pool.stop_workers();
    }

    /// Speed C2 (opt-in, set-up only: it starts the workers again): each of the step's
    /// workers held to a physical core of its own (`Pool::new_pinned`; Windows). The bits are
    /// the same: which worker runs a chunk changes nothing. Returns the workers held (0: none
    /// could be, or no workers, or they were stopped: [`Core::stop_workers`] stays in force).
    pub fn pin_workers(&mut self) -> usize {
        if self.pool.running() == 0 {
            return 0;
        }
        let threads = self.pool.threads();
        // The old workers end before the new ones start.
        self.pool.stop_workers();
        self.pool = crate::pool::Pool::new_pinned(threads);
        self.pool.pinned()
    }

    /// Track 2e+: where [`Core::pin_workers`] put the step's workers (the primary L3 domain:
    /// its size, cores and logical processors; the union of the workers' masks). All 0 when
    /// they are not pinned.
    pub fn pin_info(&self) -> crate::pool::topo::PlaceInfo {
        self.pool.place_info()
    }

    fn is_failed(&self) -> bool {
        self.failed.load(Ordering::Acquire)
    }

    /// Records the caught panic `p` in `call`; the first one only.
    fn fail(&self, call: FailedCall, p: &(dyn Any + Send)) {
        let in_worker = self.pool.take_panic_in_worker();
        let text: &str = if let Some(s) = p.downcast_ref::<&str>() {
            s
        } else if let Some(s) = p.downcast_ref::<String>() {
            s
        } else {
            ""
        };
        let mut n = text.len().min(FAILURE_MESSAGE_BYTES);
        while !text.is_char_boundary(n) {
            n -= 1;
        }
        let mut message = [0u8; FAILURE_MESSAGE_BYTES];
        message[..n].copy_from_slice(&text.as_bytes()[..n]);
        let mut f = self.failure.lock().unwrap_or_else(PoisonError::into_inner);
        if f.is_none() {
            *f = Some(StepFailure {
                call,
                tick: self.ticks,
                in_worker,
                message,
                message_len: n as u8,
            });
        }
        self.failed.store(true, Ordering::Release);
    }

    /// Runs `f` unless the step has failed; a panic in it fails the step. `refused` is the
    /// answer of a failed step.
    fn guard<R>(
        &mut self,
        call: FailedCall,
        refused: impl FnOnce(&Core) -> R,
        f: impl FnOnce(&mut Core) -> R,
    ) -> R {
        if self.is_failed() {
            return refused(self);
        }
        match catch_unwind(AssertUnwindSafe(|| f(self))) {
            Ok(r) => r,
            Err(p) => {
                self.fail(call, &*p);
                refused(self)
            }
        }
    }

    /// [`Core::guard`] for the entry points that read only.
    fn guard_ref<R>(
        &self,
        call: FailedCall,
        refused: impl FnOnce(&Core) -> R,
        f: impl FnOnce(&Core) -> R,
    ) -> R {
        if self.is_failed() {
            return refused(self);
        }
        match catch_unwind(AssertUnwindSafe(|| f(self))) {
            Ok(r) => r,
            Err(p) => {
                self.fail(call, &*p);
                refused(self)
            }
        }
    }
}

impl EmbeddedStep for Core {
    fn build_embedded(&mut self, network: &Network, lengths: &LaneLengths) {
        // 23.43 (b): a build clears the failure.
        self.failed.store(false, Ordering::Release);
        *self.failure.lock().unwrap_or_else(PoisonError::into_inner) = None;
        let _ = self.pool.take_panic_in_worker();
        self.guard(
            FailedCall::BuildEmbedded,
            |_| (),
            |c| c.emb_build_embedded(network, lengths),
        );
    }

    fn take_over(&mut self, clock: Clock, vehicles: &[VehicleImport]) {
        self.guard(
            FailedCall::TakeOver,
            |_| (),
            |c| c.emb_take_over(clock, vehicles),
        );
    }

    fn begin_frame(&mut self, lights: &[ApproachLight], routes: &[RouteUpdate]) {
        self.guard(
            FailedCall::BeginFrame,
            |_| (),
            |c| c.emb_begin_frame(lights, routes),
        );
    }

    fn put(&mut self, vehicle: &VehicleImport) -> Result<(), PlaceError> {
        self.guard(
            FailedCall::Put,
            |_| Err(PlaceError::Failed),
            |c| c.emb_put(vehicle),
        )
    }

    fn take_off(&mut self, trip: TripId) {
        self.guard(FailedCall::TakeOff, |_| (), |c| c.emb_take_off(trip));
    }

    fn take_off_many(&mut self, trips: &[TripId]) {
        self.guard(FailedCall::TakeOff, |_| (), |c| c.emb_take_off_many(trips));
    }

    fn relocate(&mut self, vehicle: &VehicleImport) -> Result<Relocated, PlaceError> {
        self.guard(
            FailedCall::Relocate,
            |_| Err(PlaceError::Failed),
            |c| c.emb_relocate(vehicle),
        )
    }

    fn set_route(&mut self, trip: TripId, route: &Route) -> bool {
        self.guard(
            FailedCall::SetRoute,
            |_| false,
            |c| c.emb_set_route_entry(trip, route),
        )
    }

    fn set_own_routes(&mut self, record_len: u8) {
        self.guard(
            FailedCall::Other,
            |_| (),
            |c| c.emb_set_own_routes(record_len),
        );
    }

    fn set_hold_arrivals(&mut self, on: bool) {
        self.guard(FailedCall::Other, |_| (), |c| c.emb_set_hold_arrivals(on));
    }

    fn step_record(&self) -> Option<StepRecord> {
        self.guard_ref(FailedCall::Other, |_| None, |c| c.emb_step_record())
    }

    fn arrival_taken(&mut self, trip: TripId) -> bool {
        self.guard(
            FailedCall::ArrivalTaken,
            |_| false,
            |c| c.emb_arrival_taken(trip),
        )
    }

    fn route_changes(&mut self, out: &mut Vec<traffic_contract::embedded::RouteHandback>) {
        let start = out.len();
        let ok = self.guard(
            FailedCall::RouteChanges,
            |_| false,
            |c| {
                c.emb_route_changes(out);
                true
            },
        );
        if !ok {
            out.truncate(start);
        }
    }

    fn route_again(&mut self, trip: TripId) -> bool {
        self.guard(
            FailedCall::RouteAgain,
            |_| false,
            |c| c.emb_route_again(trip),
        )
    }

    fn advance(&mut self, delta: SimDuration) -> Advanced {
        self.advance_at_most(delta, u32::MAX, u32::MAX)
    }

    fn advance_at_most(
        &mut self,
        delta: SimDuration,
        max_ticks: u32,
        max_carry_ticks: u32,
    ) -> Advanced {
        self.guard(
            FailedCall::Advance,
            |c| Advanced {
                ticks: 0,
                time: SimDuration(0),
                now: c.now(),
                carried_ticks: 0,
                dropped: SimDuration(0),
            },
            |c| c.emb_advance(delta, max_ticks, max_carry_ticks),
        )
    }

    fn frame_ticks_left(&mut self, ticks: u32) {
        self.guard(FailedCall::Other, |_| (), |c| c.emb_frame_ticks_left(ticks));
    }

    fn tick_decide(&mut self) {
        self.guard(FailedCall::TickDecide, |_| (), |c| c.emb_tick_decide());
    }

    fn tick_move(&mut self) {
        self.guard(FailedCall::TickMove, |_| (), |c| c.emb_tick_move());
    }

    fn tick_commit(&mut self) -> u64 {
        self.guard(FailedCall::TickCommit, |c| c.ticks, |c| c.emb_tick_commit())
    }

    fn handback(&self, out: &mut Vec<Handback>) {
        let start = out.len();
        let ok = self.guard_ref(
            FailedCall::Handback,
            |_| false,
            |c| {
                c.emb_handback(out);
                true
            },
        );
        if !ok {
            out.truncate(start);
        }
    }

    fn why(&self, trip: TripId) -> Option<TripWhy> {
        self.guard_ref(FailedCall::Other, |_| None, |c| c.emb_why(trip))
    }

    fn speeds(&self, out: &mut Vec<VehicleSpeed>) {
        let start = out.len();
        let ok = self.guard_ref(
            FailedCall::Speeds,
            |_| false,
            |c| {
                c.emb_speeds(out);
                true
            },
        );
        if !ok {
            out.truncate(start);
        }
    }

    fn set_host_moved(&mut self, trip: TripId) -> bool {
        self.guard(FailedCall::Other, |_| false, |c| c.emb_set_host_moved(trip))
    }

    fn set_own_signals(&mut self, junctions: &[u32]) {
        self.guard(
            FailedCall::Other,
            |_| (),
            |c| c.emb_set_own_signals(junctions),
        );
    }

    fn own_signals(&self, out: &mut Vec<SignalView>) {
        let start = out.len();
        let ok = self.guard_ref(
            FailedCall::Other,
            |_| false,
            |c| {
                c.emb_own_signals(out);
                true
            },
        );
        if !ok {
            out.truncate(start);
        }
    }

    fn own_signal_request(
        &mut self,
        junction: u32,
        group: u8,
        flags: RequestFlags,
    ) -> Result<(), SignalCallError> {
        self.guard(
            FailedCall::Other,
            |_| Err(SignalCallError::HostsLights),
            |c| c.emb_own_signal_request(junction, group, flags),
        )
    }

    fn own_signal_end_now(&mut self, junction: u32, group: u8) -> Result<(), SignalCallError> {
        self.guard(
            FailedCall::Other,
            |_| Err(SignalCallError::HostsLights),
            |c| c.emb_own_signal_end_now(junction, group),
        )
    }

    fn own_box_hold(&mut self, junction: u32, hold: bool) -> Result<(), SignalCallError> {
        self.guard(
            FailedCall::Other,
            |_| Err(SignalCallError::HostsLights),
            |c| c.emb_own_box_hold(junction, hold),
        )
    }

    fn set_exit_lanes(&mut self, trip: TripId, exits: &[Option<u8>]) -> Result<(), ExitLanesError> {
        self.guard(
            FailedCall::Other,
            |_| Err(ExitLanesError::Unsupported),
            |c| c.emb_set_exit_lanes(trip, exits),
        )
    }

    /// While failed: nothing (what was lent may be half written).
    fn reports(&self) -> &[Report] {
        if self.is_failed() {
            return &[];
        }
        self.emb_reports()
    }

    /// While failed: nothing.
    fn demands(&self) -> &[ApproachDemand] {
        if self.is_failed() {
            return &[];
        }
        self.emb_demands()
    }

    fn clock(&self) -> Clock {
        self.emb_clock()
    }

    fn failure(&self) -> Option<StepFailure> {
        if !self.is_failed() {
            return None;
        }
        *self.failure.lock().unwrap_or_else(PoisonError::into_inner)
    }
}
