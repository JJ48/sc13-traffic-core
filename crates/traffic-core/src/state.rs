//! The step's state: flat arrays sized once (construction and rebuild), never grown in
//! steady state (CONTRACT.md 5.2).
//!
//! Vehicles live in slots ([`Veh`], indexed by `VehicleSlot`). Every serial pass goes over
//! [`Lists::order`] (the live slots sorted by trip id), never over slot numbers, so slot
//! reuse (which depends on how frames fall) cannot change results.

use std::cmp::Ordering;

use traffic_contract::{Hold, SimTime, TripSpec, MAX_CANDIDATES};

use crate::rules::{Choice, NONE};

/// Most nodes a stored route holds; a longer route is cut and planned again on the way.
pub const ROUTE_MAX: usize = 32;
/// Most junctions a vehicle may hold grants for at once (ahead of it, in order): the room of
/// [`Veh::commits`], and the flow pack's budget ([`crate::net::Net::commit_budget`]).
/// A route through four lanes in a row too short to stand in (LV J832, J368)
/// needs five grants at once to reach a lane it can stand in; with four it was granted by
/// none and waited at its line for good.
pub const MAX_COMMITS: usize = 8;
/// The budget with the flow pack off: four, bit for bit as before the flow pack's budget.
pub const CLASSIC_COMMITS: usize = 4;
/// Most upstream rear holds a vehicle keeps at once (`Veh::rear_up`): with `rear_mov` (the box
/// its front is in or has just left), a vehicle's body can span up to `REAR_UP_MAX + 1` boxes
/// at once. The flow pack's budget of `MAX_COMMITS` (8) grants lets a 14 m
/// bus through a chain of 5 to 8 short boxes (0.5 m boxes after 2 m links) with its rear
/// still in the first; with three slots the fourth box back was let go (`hold_rear_up`'s
/// eviction) with the rear still in it. `MAX_COMMITS - 1` slots plus `rear_mov` cover every
/// box of the longest chain the budget grants (fixed size, no heap).
pub const REAR_UP_MAX: usize = MAX_COMMITS - 1;
const _: () = assert!(REAR_UP_MAX + 1 == MAX_COMMITS && REAR_UP_MAX <= 8);

/// One upstream rear hold (under the flow pack): a box further back than
/// `rear_mov`'s that the vehicle's rear has not left yet (`mov`), or every movement into a
/// road lane while its rear, not known, may still be in the box before it (`lane`, 18.10),
/// until its odometer reaches `at`. Exactly one of `mov` and `lane` is set in a record; a
/// record stays in its slot after its hold is let go (`Veh::rear_up_held`) so that a vehicle
/// the host puts back on its lane (a kept relocation, E12) holds that box again while its rear
/// is back in it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RearUp {
    /// The `odo` at which its rear has left that box.
    pub at: f64,
    pub mov: u32,
    pub lane: u32,
}

impl RearUp {
    pub const EMPTY: RearUp = RearUp {
        at: 0.0,
        mov: NONE,
        lane: NONE,
    };

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.mov == NONE && self.lane == NONE
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Phase {
    #[default]
    Free,
    /// Known, its time not yet come.
    Scheduled,
    /// At its origin: choosing a seat, or waiting for room at the curb.
    Waiting,
    /// On a road lane or a box lane.
    Driving,
    /// On a lot curve (CONTRACT 14): leaving its origin's lot, or entering its destination's.
    InLot,
    /// Ended; the record stays readable until the host removes the trip.
    Ended,
}

/// Flags of a vehicle.
pub mod flag {
    /// A plan job is wanted (choose a seat and a route, or a route only).
    pub const NEEDS_PLAN: u32 = 1;
    /// The plan is a re-route: keep the seat.
    pub const REROUTE: u32 = 2;
    /// It stood at an all-way stop line (and may request).
    pub const STOPPED_AT_LINE: u32 = 8;
    /// Planning after a road edit: no route means hand-over at once or cancel (4.5).
    pub const EDIT_REPLAN: u32 = 16;
    /// The route stored is cut short (longer than ROUTE_MAX).
    pub const ROUTE_CUT: u32 = 32;
    /// A plan job is assigned this tick.
    pub const PLANNING: u32 = 64;
    /// Its last turn choice was read from a table (measures only).
    pub const TABLED: u32 = 256;
    /// Its request at the frontier was refused last tick (the law brakes for the line).
    pub const DENIED: u32 = 128;
    /// It holds a grant through a signal that the last road edit reset.
    pub const EDIT_GRANT: u32 = 512;
    /// The embedded mode (CONTRACT 12.2): `dest_node` / `dest_off` is the host's stop.
    pub const EMB_STOP: u32 = 1024;
    /// The embedded mode: its route's end was reported in this frame.
    pub const EMB_END_SEEN: u32 = 2048;
    /// The embedded mode, taken from the record alone (CONTRACT 18.10): its offset is less
    /// than its length and its rear is in the box behind by a movement the step does not know;
    /// it holds every movement into its lane until its offset reaches its length.
    pub const EMB_REAR_UNKNOWN: u32 = 4096;
    /// The embedded mode (CONTRACT 18.12): put or taken over overlapping another; the overlap
    /// checker counts it again once it has been clear of every other.
    pub const EMB_HOST_OVERLAP: u32 = 8192;
    /// It gave a grant back since its last grant (diagnostics: the hard-brake tally).
    pub const GAVE_BACK: u32 = 4;
    /// It stood on a signal approach while its group was green and has not moved on a green
    /// since, nor been granted (`StepParams::left_release`).
    pub const STOOD_GREEN: u32 = 16384;
    /// Its grant at the signal ahead was given by the release at the green's end; it keeps it
    /// whatever the light shows, until its front crosses the line.
    pub const RELEASED: u32 = 32768;
    /// The released grant was given beyond `stop_zone_m` of the line (a left behind the
    /// head): it is kept only while the yellow lasts.
    pub const RELEASED_BEHIND: u32 = 65536;
    /// It stood within `stop_zone_m` of the line as its lane's head (first in the lane's list)
    /// while its group was green, and has not moved on a green since, nor been granted: the
    /// head the all-red may release (CONTRACT 16.2: behind the head is behind the line).
    pub const STOOD_AT_LINE: u32 = 131072;
    /// A bench's measuring breaker (J6): its next grant skips the room tests (never set
    /// by the step itself).
    pub const BREAK: u32 = 262144;
    /// CONTRACT 23.5: the host moves it itself (`EmbeddedStep::set_host_moved`): an obstacle
    /// at its place and speed until it is next imported; never moved, reported or handed
    /// back by the step.
    pub const EMB_HOST_MOVED: u32 = 524288;
    /// E8: the host gave its exit lanes for the next movement (`Emb::exit`).
    pub const EMB_EXIT_TABLE: u32 = 1048576;
    /// CONTRACT 22.3: the trip starts at its building's kerb (`TripStart::Kerb`).
    pub const KERB_START: u32 = 2097152;
    /// CONTRACT 19.11: joined a road lane from a lot or a kerb this tick; the vehicles behind
    /// it holding a grant at the lane's junction are looked at in the commit.
    pub const JOINED: u32 = 4194304;
    /// CONTRACT 26.6: the trip's lot has no exit its set admits; it starts at its given
    /// first place (`Veh::start_node`, `Veh::start_off`), as from the kerb.
    pub const GIVEN_START: u32 = 8388608;
    /// CONTRACT 22.14 (K17): it gave a crossing up (17.3's bound, or it reached the point
    /// not in the innermost lane); it plans to the lot's own side.
    pub const NO_CROSS: u32 = 16777216;
    /// K20 (CONTRACT 19.11 for a lane change): with `JOINED`, the join of this tick is a lane
    /// change (its give-backs are counted apart).
    pub const LC_JOINED: u32 = 33554432;
    /// CONTRACT 23.27 (g): imported with its front past its road lane's line, where the host
    /// stopped it, holding no right. It stays where it is until it is granted (it asks as a
    /// head at the line), and standing it can stop (`junction::can_stop`): it never enters on
    /// a light that changed while it waited. Cleared when it enters its box.
    pub const EMB_OVER_LINE: u32 = 67108864;
    /// CONTRACT 16.6: its grant at the signal ahead was given as a right turn on red
    /// (`StepParams::right_turn_on_red`); kept while accelerating across the line unless a
    /// box hold is set.
    pub const RTOR_GRANT: u32 = 134217728;
    /// E19 (CONTRACT 23.32 (g)): the embedded mode with the step's own routes: the segment
    /// beyond the junction ahead was changed while it could reach that box within the frame
    /// (allowed only to a vehicle whose lane does not reach the segment named before); it
    /// asks for no movement out of its lane until the change is handed back (the next
    /// `begin_frame`).
    pub const EMB_ROUTE_HOLD: u32 = 268435456;
    /// E19: its next plan may change the segment beyond the junction ahead though it can reach
    /// that box within the frame (it stands at its line in a lane that does not reach the
    /// segment named, or as a head with no way on, CONTRACT 27.8).
    pub const EMB_FREE_NEXT: u32 = 536870912;
    /// E20 (CONTRACT 23.34): held at its stop (`Emb::arr`): the step moves it no further. In
    /// the frame of a first report at a reach of 0 it keeps its speed (it is handed back
    /// short of its point, moving); standing at its point, at rest. Cleared by a new stop or
    /// a place the host gives.
    pub const EMB_PARKED: u32 = 1073741824;
    /// CONTRACT 23.33: granted, over its line where the host put it with no right, a
    /// movement whose conflicts were held only by the rears of vehicles behind it in its own
    /// lane's order (a conflict the host made, exempt as 18.12's: `EMB_HOST_OVERLAP`).
    pub const EMB_BEHIND_GRANT: u32 = 2147483648;
}

/// E8: a vehicle's exit-lane table (`EmbeddedStep::set_exit_lanes`): per lane of direction
/// `from`, the movement into the node `to` it takes, or `NONE`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ExitTable {
    pub from: u32,
    pub to: u32,
    pub mov: [u32; 4],
}

impl Default for ExitTable {
    fn default() -> Self {
        Self {
            from: u32::MAX,
            to: u32::MAX,
            mov: [u32::MAX; 4],
        }
    }
}

/// One vehicle record. Positions are of the vehicle's front, along its lane.
///
/// E9: laid out by hand, aligned to a cache line: what the passes and the leader reads use
/// lies in the first two lines (`hot_fields_in_two_lines` pins it); the rest is cold.
#[derive(Clone, Copy, Debug)]
#[repr(C, align(64))]
pub struct Veh {
    // ---- line 1: motion and the grants
    pub phase: Phase,
    pub ncommit: u8,
    pub route_len: u8,
    /// Index in the route of the node it is on (or heading to, while in a box).
    pub route_pos: u8,
    pub flags: u32,
    pub lane: u32,
    pub s: f32,
    pub v: f32,
    /// The first junction ahead it holds no grant for (`NONE`: none on the path).
    pub frontier: u32,
    /// A movement whose box its rear has not left yet (holds the conflict), or `NONE`.
    pub rear_mov: u32,
    /// The lane its rear may still be on.
    pub prev_lane: u32,
    /// Granted movements ahead, in path order.
    pub commits: [u32; MAX_COMMITS],
    /// The curb it drives to: node and offset (from the seat group).
    pub dest_node: u32,
    /// The driver's speed factor (hashed from seed, trip and launch tick).
    pub speed_factor: f32,
    /// Seat group held, or `NONE`.
    pub seat: u32,

    // ---- line 2 (the eight grants fill line 1): the curb, the speed factor, the seat, the drawn
    // offset, the trip (its vehicle type; its candidates and start, cold, run into line 3)
    /// Sideways offset for drawing after a lane change, metres to the right; decays to 0.
    pub lat: f32,
    pub trip: TripSpec,

    // ---- cold, by alignment (no padding)
    pub node_tick: u64,
    pub at: SimTime,
    /// Tick the seat was taken (seats are given back latest first when the host lowers them).
    pub seat_tick: u64,
    /// Metres driven since launch (for gaps to a vehicle that left the lane ahead).
    pub odo: f64,
    /// The upstream rear holds (under the flow pack): the boxes further back than
    /// `rear_mov`'s its rear has not left yet (a vehicle longer than the short roads and boxes
    /// ahead of them: its front left a later box while its rear was still in an earlier one),
    /// or, for a rear not known (18.10, `flag::EMB_REAR_UNKNOWN`), the road lane whose every
    /// movement in stays held after its front has gone on into a box. Each is held as
    /// `rear_mov` holds its own while its bit is set in `rear_up_held`, until `odo` reaches
    /// its `at` (whatever lane its front is on then); each slot is let go on its own. Fixed
    /// size, no heap: up to `REAR_UP_MAX` at once.
    pub rear_up: [RearUp; REAR_UP_MAX],
    /// Tick it reads its turn times again (same frontier).
    pub turn_tick: u64,
    /// Tick of its last change of mind on this trip (`u64::MAX`: none).
    pub change_tick: u64,
    /// First tick it may look at its turn again standing first at a stop line.
    pub look_tick: u64,
    pub created_tick: u64,
    pub launch_tick: u64,
    /// Tick its front last crossed a stop line, and the edge it took there.
    pub cross_tick: u64,
    pub plan_tick: u64,
    /// Tick it first stood at an all-way stop line (first come, first served).
    pub stop_tick: u64,
    /// Next tick a waiting vehicle may try to choose a seat again.
    pub retry_tick: u64,
    /// Tick it first asked for the plan it waits for (`u64::MAX`: none). Jobs are served
    /// first come, first served (ties: trip id).
    pub plan_ask: u64,
    /// The embedded mode (CONTRACT 18.21): when the host gave it, counted from 1 (a take-over
    /// in the records' order, then the puts in theirs; a cache hit keeps its own). The full
    /// mode gives none (0), so its ties go by trip id as before.
    pub given: u64,
    /// Candidates as destination indices (`NONE`: unknown id).
    pub cand: [u32; MAX_CANDIDATES],
    /// Origin building index.
    pub origin: u32,
    /// Seat group that refused it last (left out of the next choice), or `NONE`.
    pub exclude: u32,
    /// CONTRACT 27.8: the movements of lane `head_skip_lane` (bit `q`: its `q`-th) a plan of
    /// its from that lane found without a way on (left out of its next plan there); bit 31:
    /// its lane's "no movement has a way on" was counted.
    pub head_skip: u32,
    pub head_skip_lane: u32,
    /// CONTRACT 27.8 with the head-check fix: where a plan of its from `head_skip_lane` led
    /// along a chain of exit lanes too short to stand in to one with no movement toward the
    /// route's next node, that lane (`NONE`: none) and its place in the chain (1: the lane its
    /// lane's movement enters); its next plan there starts beyond that lane.
    pub head_far_lane: u32,
    pub head_far_depth: u8,
    /// CONTRACT 27.8, a measure only (not in the state's digest): the tick its first plan as a
    /// head under 27.8 was taken (`u64::MAX`: none).
    pub head_plan_tick: u64,
    /// CONTRACT 27.10, as the asker: the lane it asks to be let into (`NONE`: none), the
    /// tick it began to ask, where the light of its approach stands (0 asked in a green, 1 a light
    /// not green seen since, 2 in a green begun since: its end lapses the ask), and the
    /// node it asked on until its ask lapsed (it asks there no more).
    pub ask_lane: u32,
    pub ask_tick: u64,
    pub ask_green: u8,
    pub ask_done_node: u32,
    /// CONTRACT 27.10, as the answerer: the vehicle it holds back for (`NONE`: none) and the
    /// node it let one in on (it answers there no more).
    pub answer: u32,
    pub let_node: u32,
    pub dest_off: f32,
    /// Seconds stood without a break (speed below the standing threshold). Housekeeping's
    /// alone (not the drive's): cold since the eight grants fill line 1.
    pub stand_s: f32,
    /// The committed turn's time to go when it committed at its frontier (the turn rule's
    /// hysteresis), seconds.
    pub turn_seen_s: f32,
    /// The turn its last change of mind left, and the node it was at (reversals).
    pub prev_turn: u32,
    pub prev_turn_node: u32,
    /// Where the launch put its front (measures).
    pub launch_s: f32,
    pub cross_edge: u32,
    /// CONTRACT 26.6 (`flag::GIVEN_START`): the node and offset it starts at.
    pub start_node: u32,
    pub start_off: f32,
    /// Index of the census type (into `Lists::types`).
    pub type_ix: u16,
    pub ncand: u8,
    pub refusals: u8,
    /// Index in the route of the frontier node whose turn it last chose (`u8::MAX`: none).
    pub turn_ix: u8,
    /// Bit `k`: `rear_up[k]` is held (counted in the occupancy); clear, the slot is free (its
    /// record, if any, kept for a kept relocation back).
    pub rear_up_held: u8,
    /// `lane_flow::ROLL`: it plans again from the lane it is in though it is not at the line
    /// (its turn given up while driving), and how many turns it gave up so on this trip.
    pub roll: bool,
    pub missed: u8,
    /// Ticks it held back its request before the last seam of its road
    /// (`net::SEAM_HOLD_TICKS`); 0 again once no seam is ahead.
    pub seam_hold: u8,
    /// Waiting at its origin: why the last tick did not launch it (measures).
    pub hold: Hold,
}

/// The order along a lane, front first (CONTRACT 18.21): the vehicle furthest along first;
/// at one offset, the first given by the host; then the lower trip id.
#[inline]
pub fn front_first(a: &Veh, b: &Veh) -> Ordering {
    b.s.total_cmp(&a.s).then(given_first(a, b))
}

/// Between vehicles equal in place: the first given by the host, then the lower trip id.
#[inline]
pub fn given_first(a: &Veh, b: &Veh) -> Ordering {
    a.given
        .cmp(&b.given)
        .then(a.trip.trip.0.cmp(&b.trip.trip.0))
}

impl Default for Veh {
    fn default() -> Self {
        Self {
            phase: Phase::Free,
            flags: 0,
            trip: TripSpec {
                trip: Default::default(),
                origin: Default::default(),
                vehicle: Default::default(),
                candidates: Default::default(),
                candidate_count: 0,
                start: Default::default(),
                start_on: None,
            },
            cand: [NONE; MAX_CANDIDATES],
            ncand: 0,
            origin: NONE,
            type_ix: 0,
            at: SimTime(0),
            seat: NONE,
            seat_tick: 0,
            exclude: NONE,
            refusals: 0,
            dest_node: NONE,
            dest_off: 0.0,
            lane: NONE,
            s: 0.0,
            v: 0.0,
            odo: 0.0,
            prev_lane: NONE,
            commits: [NONE; MAX_COMMITS],
            ncommit: 0,
            rear_mov: NONE,
            rear_up: [RearUp::EMPTY; REAR_UP_MAX],
            rear_up_held: 0,
            frontier: NONE,
            lat: 0.0,
            speed_factor: 1.0,
            route_len: 0,
            route_pos: 0,
            turn_ix: u8::MAX,
            turn_tick: 0,
            change_tick: u64::MAX,
            turn_seen_s: f32::INFINITY,
            prev_turn: NONE,
            prev_turn_node: NONE,
            look_tick: 0,
            created_tick: 0,
            launch_tick: 0,
            launch_s: 0.0,
            cross_tick: 0,
            cross_edge: NONE,
            start_node: NONE,
            start_off: 0.0,
            node_tick: 0,
            plan_tick: 0,
            stand_s: 0.0,
            stop_tick: 0,
            retry_tick: 0,
            plan_ask: u64::MAX,
            head_skip: 0,
            head_skip_lane: NONE,
            head_far_lane: NONE,
            head_far_depth: 0,
            head_plan_tick: u64::MAX,
            ask_lane: NONE,
            ask_tick: 0,
            ask_green: 0,
            ask_done_node: NONE,
            answer: NONE,
            let_node: NONE,
            roll: false,
            missed: 0,
            seam_hold: 0,
            hold: Hold::None,
            given: 0,
        }
    }
}

impl Veh {
    /// Whether upstream rear hold slot `k` is held.
    #[inline]
    pub fn rear_up_is_held(&self, k: usize) -> bool {
        self.rear_up_held & (1 << k) != 0
    }

    /// Whether it holds any upstream rear hold.
    #[inline]
    pub fn has_rear_up(&self) -> bool {
        self.rear_up_held != 0
    }

    /// The upstream rear holds held now.
    #[inline]
    pub fn rear_ups(&self) -> impl Iterator<Item = &RearUp> + '_ {
        self.rear_up
            .iter()
            .enumerate()
            .filter(|&(k, _)| self.rear_up_is_held(k))
            .map(|(_, r)| r)
    }

    /// The boxes (movements) its upstream rear holds hold now.
    #[inline]
    pub fn rear_up_movs(&self) -> impl Iterator<Item = u32> + '_ {
        self.rear_ups().map(|r| r.mov).filter(|&m| m != NONE)
    }

    /// Whether an upstream rear hold holds movement `m` (`false` for `NONE`).
    #[inline]
    pub fn holds_rear_up(&self, m: u32) -> bool {
        m != NONE && self.rear_up_movs().any(|x| x == m)
    }

    /// The odometer at which the first of its upstream rear holds is let go (infinite: none
    /// held).
    #[inline]
    pub fn rear_up_next_at(&self) -> f64 {
        self.rear_ups().fold(f64::INFINITY, |a, r| a.min(r.at))
    }

    /// A network edit: each held upstream rear hold's box and lane mapped to the new network
    /// (`mov`, `lane`: `NONE` for one gone); a hold with nothing left is dropped, and the
    /// records not held are forgotten (their odometers measure the old network).
    pub fn remap_rear_up(&mut self, mov: impl Fn(u32) -> u32, lane: impl Fn(u32) -> u32) {
        for k in 0..REAR_UP_MAX {
            let r = &mut self.rear_up[k];
            if self.rear_up_held & (1 << k) != 0 {
                r.mov = if r.mov != NONE { mov(r.mov) } else { NONE };
                r.lane = if r.lane != NONE { lane(r.lane) } else { NONE };
                if !r.is_empty() {
                    continue;
                }
            }
            *r = RearUp::EMPTY;
            self.rear_up_held &= !(1 << k);
        }
    }

    /// Forgets every upstream rear hold record (the count is the caller's).
    #[inline]
    pub fn clear_rear_up(&mut self) {
        self.rear_up = [RearUp::EMPTY; REAR_UP_MAX];
        self.rear_up_held = 0;
    }
}

/// Everything the compute phase reads for a vehicle with a leader on its own lane, apart from
/// what does not change between road edits (the network, the rules, its trip's type): its
/// own place and plan, and its leader's place, speed and frontier. Equal keys and a standing
/// result mean the same result again (the vehicle sleeps until something in front moves).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct DriveKey {
    pub trip: u32,
    pub lane: u32,
    pub s: u32,
    pub v: u32,
    pub lat: u32,
    pub flags: u32,
    pub ncommit: u8,
    pub route_pos: u8,
    pub plan_tick: u64,
    pub lead: u32,
    pub lead_trip: u32,
    pub lead_s: u32,
    pub lead_v: u32,
    pub lead_frontier: u32,
    /// The merge spot of its lane (`Lists::merge_front`), bits.
    pub merge: u32,
    /// CONTRACT 22.14 (K17): the metres to the crossing in use ahead on its lane, bits.
    pub cross: u32,
    /// CONTRACT 27.10: its lane's let-in (`Lists::let_in`): the asker and its front, bits.
    pub let_slot: u32,
    pub let_end: u32,
}

impl DriveKey {
    /// A key no vehicle has (after a road edit, at a launch).
    pub const STALE: DriveKey = DriveKey {
        trip: u32::MAX,
        lane: NONE,
        s: 0,
        v: 0,
        lat: 0,
        flags: 0,
        ncommit: 0,
        route_pos: 0,
        plan_tick: u64::MAX,
        lead: NONE,
        lead_trip: u32::MAX,
        lead_s: 0,
        lead_v: 0,
        lead_frontier: NONE,
        merge: 0,
        cross: 0,
        let_slot: NONE,
        let_end: 0,
    };
}

/// CONTRACT 27.10 (and, parked, 22.13): a vehicle to be let into a lane ahead of the first
/// vehicle of that lane behind its front.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LetIn {
    pub slot: u32,
    /// Its front's distance to the lane's end, m.
    pub to_end: f32,
    pub len: f32,
}

impl LetIn {
    pub const NONE: LetIn = LetIn {
        slot: NONE,
        to_end: 0.0,
        len: 0.0,
    };
}

/// What housekeeping decides for one driving vehicle (applied after all are decided).
#[derive(Clone, Copy, Debug, Default)]
pub struct Housekept {
    pub flags: u32,
    pub stop_tick: u64,
    pub frontier: u32,
    /// `tick::HK_*` bits.
    pub mark: u8,
    /// `lane_flow::ROLL`: it gives its turn up now, while driving.
    pub roll: bool,
    /// A turn given up that counts toward `lane_flow::MISS_MAX`.
    pub miss: bool,
}

/// What the compute phase decides for one vehicle in one tick (read by the commit).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Next {
    pub v: f32,
    /// Metres to move this tick.
    pub ds: f32,
    /// Lane change: -1 to the lane below, +1 to the lane above, 0 none.
    pub lc: i8,
    /// It had to brake harder than its type allows.
    pub hard: bool,
    /// Diagnostics: what made the brake hard (`why::*`, plus `why::CLAMP` when the travel
    /// bound did); 0 when not hard.
    pub hard_why: u8,
    /// Request at the frontier: the movement wanted (`NONE`: no request).
    pub req_mov: u32,
    /// Metres to the frontier stop line, and the estimated seconds to reach it.
    pub req_dist: f32,
    pub req_eta: f32,
    /// The lane change it wanted (-1, 0, +1), whether or not it was safe.
    pub want: i8,
    /// Its result read the lanes beside it (27.3), which its `DriveKey` does not hold: it
    /// may not be skipped while it stands.
    pub watch: bool,
    /// It holds back its request before the last seam of its road, this tick (counted in
    /// `Veh::seam_hold`).
    pub held: bool,
    /// K17 (CONTRACT 22.14): a crossing in use was within its request distance (a wall): 0
    /// none, 1 on the crosser's own lane, 2 on a lane it crosses.
    pub cross_wall: u8,
    /// CONTRACT 27.10: the lane it asks to be let into (`NONE`: none), and the asker it
    /// holds back for (`NONE`: none).
    pub ask: u32,
    pub answer: u32,
}

impl Next {
    /// The result of a vehicle that stands, asks nothing and wants no lane change: while its
    /// inputs (`DriveKey`) do not change, the compute phase would give the same again.
    pub fn idles(&self) -> bool {
        self.v == 0.0
            && self.ds == 0.0
            && self.lc == 0
            && self.want == 0
            && !self.watch
            && !self.hard
            && self.req_mov == NONE
    }

    /// Stands, moves nothing, requests nothing.
    pub const fn idle() -> Next {
        Next {
            v: 0.0,
            ds: 0.0,
            lc: 0,
            hard: false,
            hard_why: 0,
            req_mov: NONE,
            req_dist: 0.0,
            req_eta: 0.0,
            want: 0,
            watch: false,
            held: false,
            cross_wall: 0,
            ask: NONE,
            answer: NONE,
        }
    }
}

/// The causes of a hard brake (`Next::hard_why`, diagnostics only).
pub mod why {
    /// The stop line at the end of its grants (the frontier).
    pub const LINE: u8 = 1;
    /// The vehicle ahead on its own lane, moving; standing.
    pub const LEAD_LANE: u8 = 2;
    pub const LEAD_LANE_STANDING: u8 = 3;
    /// The vehicle ahead beyond its lane (in the box, on the exit lane or further), moving;
    /// standing.
    pub const LEAD_BEYOND: u8 = 4;
    pub const LEAD_BEYOND_STANDING: u8 = 5;
    /// A second candidate ahead (another vehicle that left a lane on its path).
    pub const OTHER: u8 = 6;
    /// Its stop at a lot connector, or a keep-clear spot.
    pub const STOP: u8 = 7;
    /// Added when the travel bound (the position clamp) made it hard.
    pub const CLAMP: u8 = 16;
}

/// One plan job (bounded number per tick; CONTRACT.md 5.2 and a flat cost per tick).
#[derive(Clone, Copy, Debug)]
pub struct PlanJob {
    pub veh: u32,
    /// The node and offset the search starts from, and the seconds until the vehicle is there.
    pub node: u32,
    pub offset: f32,
    pub cost_s: f32,
    /// Restrict the first edge to the movements of this lane (`NONE`: any lane).
    pub from_lane: u32,
    /// CONTRACT 19.6: bit `q` set: leave out the `q`-th movement of `from_lane`.
    pub skip_movs: u32,
    /// Keep this seat group (re-route) instead of choosing (`NONE`: choose).
    pub keep_group: u32,
    /// CONTRACT 22.11: a second start, across the road (`NONE`: none); the earlier arrival
    /// wins.
    pub node2: u32,
    pub offset2: f32,
    pub result: Choice,
    /// The side the seat group is reached at: 0 its own, 1 the other (CONTRACT 15.5).
    pub side: u8,
    pub route: [u32; ROUTE_MAX],
    pub route_len: u8,
    /// The planner's work for this job (`PlanScratch::work`), for measures.
    pub work: u64,
    /// CONTRACT 26.4: the route was searched again under the chosen id's own set of road
    /// types (the first search's, under its candidates' union, left it), for measures.
    pub remask: bool,
    /// CONTRACT 26.4: the chosen ids left out because their own set does not reach them
    /// (the trip fell back to the next id), for measures.
    pub fallback: u8,
    /// CONTRACT 26.6: it starts from a lot exit's join point, which its set must admit too
    /// (a kerb start's own node is never checked).
    pub lot_src: bool,
    /// CONTRACT 27.8: the plan of a head left out movements with no way on.
    pub head: bool,
    /// CONTRACT 27.8, a plan from beyond a chain of short exit lanes: the nodes of the lanes
    /// before `from_lane` on it (the vehicle's own first), put before the route found from
    /// `node`; `npre` of them (0: none).
    pub pre: [u32; MAX_COMMITS],
    pub npre: u8,
    /// E19 (CONTRACT 23.32): the embedded mode's own route of a vehicle with a stop: planned
    /// to its stop's point (`Veh::dest_node`, `Veh::dest_off`), not to a seat.
    pub point: bool,
    /// E19, 23.32 (g): the nodes of its held route kept as they are (its own first: through
    /// the rights it holds, and the node beyond the junction ahead when it can reach that box
    /// within one frame), put before the route found from `node`; `nfix` of them.
    pub fix: [u32; MAX_COMMITS + 1],
    pub nfix: u8,
    /// E19: where the vehicle would plan from without the hold (`NONE`: no hold), to count a
    /// change held back: the frontier's node, the offset on it and the lane whose movements
    /// the first edge is restricted to.
    pub free_node: u32,
    pub free_offset: f32,
    pub free_from_lane: u32,
    /// E19: the plan changes the segment beyond the junction ahead of a vehicle that can reach
    /// that box within one frame: it then asks for no movement until the change is handed
    /// back (`flag::EMB_ROUTE_HOLD`).
    pub entry_hold: bool,
    /// E19 (out): the plan without the hold would have changed the node kept.
    pub held: bool,
    /// E19 (CONTRACT 23.32 (h)): the road types of its stop (`Stop::road_types`).
    pub mask: u64,
    /// v1.0 (out): its stop lies on a road closed to it (`RoadGraph::open`).
    pub stop_closed: bool,
    /// v1.0 (out): planned from a road closed to it, over the fewest closed roads out of it.
    pub start_closed: bool,
    /// CONTRACT 23.38 (a): a stop reached from either direction: the host's point and the
    /// point abreast in the other direction (node, front's offset); `stops[1].0 == NONE`:
    /// the vehicle's own `dest_node`/`dest_off` only. The plan ends at the cheaper one, and
    /// `side` says which (out).
    pub stops: [(u32, f32); 2],
}

impl Default for PlanJob {
    fn default() -> Self {
        Self {
            veh: NONE,
            node: NONE,
            offset: 0.0,
            cost_s: 0.0,
            from_lane: NONE,
            skip_movs: 0,
            keep_group: NONE,
            node2: NONE,
            offset2: 0.0,
            result: Choice::Unreachable,
            side: 0,
            route: [NONE; ROUTE_MAX],
            route_len: 0,
            work: 0,
            remask: false,
            fallback: 0,
            lot_src: false,
            head: false,
            pre: [NONE; MAX_COMMITS],
            npre: 0,
            point: false,
            fix: [NONE; MAX_COMMITS + 1],
            nfix: 0,
            free_node: NONE,
            free_offset: 0.0,
            free_from_lane: NONE,
            entry_hold: false,
            held: false,
            mask: u64::MAX,
            stop_closed: false,
            start_closed: false,
            stops: [(NONE, 0.0); 2],
        }
    }
}

/// A grant request gathered in the commit.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Request {
    pub junction: u32,
    /// Priority class (higher goes first; see `crate::junction`).
    pub class: u8,
    /// Sort key within a class: eta, or the tick it stopped at an all-way stop (`f64` keeps
    /// single-tick integer precision up to 2^53 ticks in multi-day/multi-year sessions).
    pub key: f64,
    pub trip: u32,
    pub veh: u32,
    pub mov: u32,
    pub dist: f32,
    pub eta: f32,
    /// CONTRACT 23.37 (b): an entry the host gave back twice or more: asked after every other
    /// request at its junction this tick, and its request sets no gap for the others.
    pub last: bool,
    /// CONTRACT 23.37 (a'): an entry the host gave back once: asked before every other request
    /// at its junction this tick (the place it had), by the ordinary tests.
    pub first: bool,
}

impl Lists {
    /// The vehicle whose front left `lane` last, if it still drives that trip, and the metres
    /// it drove since.
    pub fn exit_leader(&self, veh: &[Veh], lane: u32) -> Option<(u32, f32)> {
        let l = self.last_exit[lane as usize];
        if l == NONE {
            return None;
        }
        let v = &veh[l as usize];
        // E12: the same placement too (a trip taken off and put again may get its old slot).
        if v.phase != Phase::Driving
            || v.trip.trip.0 != self.last_exit_trip[lane as usize]
            || v.given != self.last_exit_given[lane as usize]
        {
            return None;
        }
        let driven = (v.odo - self.last_exit_odo[lane as usize]) as f32;
        (driven >= 0.0).then_some((l, driven))
    }
}

/// The lists the step keeps: per lane an ordered list (front first), the processing order,
/// per lane and per movement the box bookkeeping.
#[derive(Debug, Default)]
pub struct Lists {
    /// Live slots (Waiting, Driving, InLot), sorted by trip id.
    pub order: Vec<u32>,
    /// Per lane: `lane_items[lane_off[l] .. lane_off[l + 1]]`, front first (by offset,
    /// then trip id). Rebuilt every tick.
    pub lane_off: Vec<u32>,
    pub lane_items: Vec<u32>,
    /// Per lane: the fill cursor of the list rebuild.
    pub fill_cur: Vec<u32>,
    /// The lanes with a vehicle, ascending, in `occupied[..occupied_len]` (as long as the
    /// lanes); from the last rebuild.
    pub occupied: Vec<u32>,
    pub occupied_len: usize,
    /// Per slot: position in its lane's list (valid while Driving).
    pub list_pos: Vec<u32>,
    /// Per lane: the vehicle whose front left it last, and its odometer then.
    pub last_exit: Vec<u32>,
    pub last_exit_odo: Vec<f64>,
    /// The trip of `last_exit` (a slot can be reused by another trip).
    pub last_exit_trip: Vec<u32>,
    /// Its `Veh::given` then (E12).
    pub last_exit_given: Vec<u64>,
    /// The movement `last_exit` left the lane by (a box lane: its own movement), or `NONE`
    /// (F2 step 3B', CONTRACT 24.6).
    pub last_exit_mov: Vec<u32>,
    /// Per road lane: metres at its start promised to vehicles granted into it.
    pub reserved: Vec<f32>,
    /// Per road lane: metres past its start that a vehicle granted into it (or in a box
    /// leading to it) may need to stop, from the last tick's grants. Nothing is inserted
    /// (launch, lane change) closer to the start than this.
    pub incoming: Vec<f32>,
    /// Per road lane: where a vehicle waiting to join from a lot needs the lane clear, as the
    /// furthest front position of a vehicle yielding to it (`INFINITY`: none), from the last
    /// tick's commit.
    pub merge_front: Vec<f32>,
    /// CONTRACT 27.10, per road lane: the vehicle asking to be let into it (from the last
    /// tick's commit), its front's distance to the lane's end and its length.
    pub let_in: Vec<LetIn>,
    /// Per lane: tick and source of the last insertion (lane change or launch).
    pub insert_tick: Vec<u64>,
    pub insert_src: Vec<u32>,
    /// CONTRACT 22.9 (`join_turn`), per road lane: the last tick a join into it waited
    /// (`u64::MAX`: none), and whose turn it is while one waits (0 the road's, 1 the join's).
    pub join_wait: Vec<u64>,
    pub join_turn: Vec<u8>,
    /// CONTRACT 22.10 (`turn_first_tick`), per road lane: the oldest first tick of the joins
    /// waiting for it; the last tick a road request into it waited and the oldest first tick
    /// of those (`u64::MAX`: none). With it, `join_turn` is the side served last while both
    /// wait (0 none, 1 the road, 2 the join).
    pub join_first: Vec<u64>,
    pub road_wait: Vec<u64>,
    pub road_first: Vec<u64>,
    /// Per movement: vehicles that hold it (granted, in its box, or rear still in it).
    pub occupants: Vec<u16>,
    /// Per node, from the last list rebuild: vehicles, standing vehicles, oldest seconds.
    pub node_vehicles: Vec<u16>,
    pub node_standing: Vec<u16>,
    pub node_oldest: Vec<f32>,
    /// Census types seen (ids), in first-seen order.
    pub types: Vec<u32>,
}

#[cfg(test)]
mod layout {
    use super::*;
    use std::mem::offset_of;

    /// E9: the fields the passes and the leader reads use lie in `Veh`'s first two cache
    /// lines, and the record starts a line.
    #[test]
    fn hot_fields_in_two_lines() {
        assert_eq!(std::mem::align_of::<Veh>(), 64);
        let line1 = [
            ("phase", offset_of!(Veh, phase)),
            ("ncommit", offset_of!(Veh, ncommit)),
            ("route_len", offset_of!(Veh, route_len)),
            ("route_pos", offset_of!(Veh, route_pos)),
            ("flags", offset_of!(Veh, flags)),
            ("lane", offset_of!(Veh, lane)),
            ("s", offset_of!(Veh, s)),
            ("v", offset_of!(Veh, v)),
            ("frontier", offset_of!(Veh, frontier)),
            ("rear_mov", offset_of!(Veh, rear_mov)),
            ("prev_lane", offset_of!(Veh, prev_lane)),
            ("commits", offset_of!(Veh, commits) + 4 * (MAX_COMMITS - 1)),
        ];
        // With eight grants the commits fill line 1; the three fields after
        // them open line 2 (`stand_s`, the housekeeping's alone, went cold).
        let line2 = [
            ("dest_node", offset_of!(Veh, dest_node)),
            ("speed_factor", offset_of!(Veh, speed_factor)),
            ("seat", offset_of!(Veh, seat)),
            ("trip", offset_of!(Veh, trip.trip)),
            ("length", offset_of!(Veh, trip.vehicle.length_m)),
            (
                "acceleration",
                offset_of!(Veh, trip.vehicle.acceleration_m_s2),
            ),
            ("braking", offset_of!(Veh, trip.vehicle.braking_m_s2)),
            ("top speed", offset_of!(Veh, trip.vehicle.top_speed_m_s)),
            ("lat", offset_of!(Veh, lat)),
        ];
        println!(
            "size {} line 1 {line1:?} line 2 {line2:?}",
            std::mem::size_of::<Veh>()
        );
        for (name, o) in line1 {
            assert!(o + 4 <= 64, "{name} at {o}");
        }
        for (name, o) in line2 {
            assert!((64..128).contains(&o) && o + 4 <= 128, "{name} at {o}");
        }
    }
}
