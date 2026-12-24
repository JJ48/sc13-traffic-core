//! `CONTRACT.md` section 12, the embedded mode, in code: the host keeps the trips, the
//! launches, the routes, the destinations and seats, the signals and the lots (12.1); the step
//! moves the vehicles it is handed.
//!
//! - 12.2, the take-over and a new vehicle: [`VehicleImport`] (its type, segment or box, lane,
//!   offset, speed, its next segments and its stop's point: [`Route`], [`Stop`]).
//! - 12.3 and 12.8, the hand-back at every frame boundary: [`Handback`].
//! - 12.4, the per-frame reports: [`Report`].
//! - 12.10, the lane lengths at the import of the network: [`LaneLengths`].
//! - 12.11, the time advanced: [`Advanced`]; the step's clock for a take-over: [`Clock`].
//! - 12.1, the lights read per approach once per frame ([`ApproachLight`]) and the demand the
//!   step may set ([`ApproachDemand`]).
//! - 12.12, the two drivers: the methods of [`EmbeddedStep`].
//!
//! Index rule as in the crate: segments, junctions and turns by their index in the
//! [`crate::Network`] vectors (`Place` already is so).

use crate::{
    Direction, Light, Network, Place, RequestFlags, SignalView, SimDuration, SimTime, TripId,
    VehicleType,
};

/// CONTRACT 23.36 (b): what the step runs, as a host reads it once after a build
/// ([`EmbeddedStep::step_record`])
/// and writes it to its log. The fields name what a host could set differently; the digests
/// cover everything the step runs on: `rules_digest` the six rules with all their
/// parameters, `params_digest` the step's own parameters, `config_digest` the tick and the
/// geometry's parameters, and `digest` those three with the switches `own_routes` and
/// `hold_arrivals`. Two steps built the same way give the same `digest` on every platform
/// and thread count; the host's own choices (`own_signals`, `threads`, `max_vehicles`,
/// `seed`) are shown and are not in it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StepRecord {
    /// The step's crate and version.
    pub core: &'static str,
    /// The signal controller's name (its type).
    pub signals: &'static str,
    /// The controller's timing, s (NaN for a controller without one fixed timing).
    pub min_green_s: f32,
    pub max_green_s: f32,
    pub yellow_s: f32,
    pub all_red_s: f32,
    pub gap_s: f32,
    /// What counts as presence on a group's approaches (the step's parameter `gap_queue`).
    pub gap_queue: u8,
    /// The tick, s.
    pub tick_s: f64,
    /// The jam spacing of the queue, m (the step's `s_queue`).
    pub s_queue_m: f32,
    /// The shortest lane a lot joins into, m.
    pub lot_min_lane_m: f32,
    /// The signalled junctions whose lights are the step's own after the build.
    pub own_signals: u32,
    /// The routes' switch as given (0: the host's; else the host's record length, 23.32 (h)).
    pub own_routes: u8,
    /// The arrivals held until the host takes them (23.34).
    pub hold_arrivals: bool,
    pub threads: u32,
    pub max_vehicles: u32,
    pub seed: u64,
    pub rules_digest: u64,
    pub params_digest: u64,
    pub config_digest: u64,
    pub digest: u64,
}

impl core::fmt::Display for StepRecord {
    /// One line for the host's log.
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(
            f,
            "{}: signals {} (min green {} s, max green {} s, yellow {} s, all-red {} s, gap {} s, \
             gap_queue {}); tick {} s; s_queue {} m; lot_min_lane {} m; own signals {}, own \
             routes {}, hold arrivals {}; threads {}, max vehicles {}, seed {}; digest {:016x} \
             (rules {:016x}, params {:016x}, config {:016x})",
            self.core,
            self.signals,
            self.min_green_s,
            self.max_green_s,
            self.yellow_s,
            self.all_red_s,
            self.gap_s,
            self.gap_queue,
            self.tick_s,
            self.s_queue_m,
            self.lot_min_lane_m,
            self.own_signals,
            self.own_routes,
            self.hold_arrivals,
            self.threads,
            self.max_vehicles,
            self.seed,
            self.digest,
            self.rules_digest,
            self.params_digest,
            self.config_digest
        )
    }
}

/// Most next segments a route holds; a longer route is cut (the host refreshes it every
/// frame, so a cut route does not end before the next refresh).
pub const MAX_NEXT: usize = 31;

/// 12.10: one road lane's length as the host computes it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RoadLaneLength {
    /// Index into `Network::segments`.
    pub segment: u32,
    pub direction: Direction,
    pub lane: u8,
    pub length_m: f32,
}

/// 12.10: one turning curve's length (a box lane) as the host computes it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TurnLength {
    /// Index into `Network::junctions`, and into that junction's `turns`.
    pub junction: u32,
    pub turn: u32,
    pub length_m: f32,
}

/// 12.10: the lengths the step uses instead of the geometry's. A lane not listed keeps the
/// length the step computes from the curve.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct LaneLengths {
    pub roads: Vec<RoadLaneLength>,
    pub turns: Vec<TurnLength>,
}

/// A movement through a box: the turning curve `turn` of junction `junction` (12.8).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct BoxRef {
    pub junction: u32,
    pub turn: u32,
}

/// 12.2: the point of a vehicle's stop: in the kerb lane (the highest lane number) of
/// `direction` on `segment`, `offset_m` from the lane's start. The vehicle stops there and
/// is reported (12.4, 12.9).
// OPEN (12.2): the contract says "the point of its stop"; the lane (the kerb lane) and the
// offset along it are this step's reading.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Stop {
    pub segment: u32,
    pub direction: Direction,
    pub offset_m: f32,
    /// E19 (CONTRACT 23.32 (h), 26.4): the road types the trip's vehicle may use on its way
    /// to this stop, bit `k` for `Network::road_types[k]` (`u64::MAX`: every type). Read only
    /// when the routes are the step's own.
    pub road_types: u64,
    /// E20 (CONTRACT 23.34): how far before its point the host takes the arrival, m: the
    /// vehicle is reported from the tick its front is within this many metres before the
    /// point (in any lane, moving or standing), and never once it is past the point by more
    /// than one tick's move. 0: reported in the tick before its move would reach the point
    /// (it then moves no further in that frame, and the step completes the stop at the next
    /// frame's first tick if the host has not taken it). [`STOP_REACH_PRESENT`] (a stop
    /// recorded before E20): the step's reach before E20 (within `max(stand_clear_m + 0.5,
    /// 3)` m before the point, at most 1 m past it, slower than 1 m/s).
    pub reach_before_m: f32,
    /// CONTRACT 23.38 (a): the stop may be reached from either direction of `segment` (15.5:
    /// the segments the dataset marks). The stop is then also the point abreast of it in the
    /// other direction: that direction's kerb lane's length less `offset_m`, in each lane's
    /// own measure (27.13). The step's own route (23.32) ends at whichever point is cheaper
    /// from where the vehicle is; it is delivered, held (23.34) and reached (`reach_before_m`)
    /// at the point of the direction it arrives in, and the route it hands back ends in that
    /// direction. `false`: `direction` is the only one.
    pub either_direction: bool,
}

/// E20: [`Stop::reach_before_m`] of a stop recorded before E20: the step's own reach.
pub const STOP_REACH_PRESENT: f32 = -1.0;

/// 12.1, 12.2: the host's route: the segments after the one the vehicle is on (for a
/// vehicle in a box: after the box's exit segment), in order, and its stop if it has one.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Route {
    /// Indices into `Network::segments`; `len` of them are valid.
    pub next: [u32; MAX_NEXT],
    pub len: u8,
    pub stop: Option<Stop>,
}

impl Default for Route {
    fn default() -> Self {
        Self {
            next: [u32::MAX; MAX_NEXT],
            len: 0,
            stop: None,
        }
    }
}

impl Route {
    pub fn next_segments(&self) -> &[u32] {
        &self.next[..self.len as usize]
    }
}

/// 18.11: the host's vehicle: its slot (reused by the host) and the vehicle's creation stamp.
/// Never the slot alone.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct VehicleKey {
    pub slot: u32,
    pub stamp: u32,
}

impl VehicleKey {
    pub fn packed(self) -> u64 {
        ((self.slot as u64) << 32) | self.stamp as u64
    }
}

/// 12.2: a vehicle the step takes over, or a new one the host puts on a segment or in a box.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VehicleImport {
    /// 18.11: the host's vehicle (its slot and creation stamp); the step's cache is keyed by
    /// it.
    pub key: VehicleKey,
    pub trip: TripId,
    pub vehicle: VehicleType,
    /// `Place::Road` or `Place::Box`; a lot is not the step's (12.9).
    pub place: Place,
    pub speed_m_s: f32,
    pub route: Route,
    /// The host puts this vehicle on the road now (a launch from its lot or the kerb); else it
    /// is a take-over of a vehicle already moving. 18.12: either is accepted wherever its place
    /// exists, with no room behind it or even overlapping another; the followers brake as
    /// hard as they need, and such places are counted as the host's.
    pub entering: bool,
}

/// 12.3, 12.8: a vehicle as the step hands it back at a frame boundary. Taking over from
/// it gives the same vehicle: export, import, export is bit-identical.
///
/// 18.10: a vehicle whose front is on a lane is a lane vehicle at its offset, even if its
/// rear is still in the box behind (the step keeps that in its cache, 18.2). Taken over
/// without a cache entry, a lane vehicle whose offset is less than its length holds every
/// movement into its lane until its offset reaches its length.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Handback {
    pub key: VehicleKey,
    pub trip: TripId,
    /// Segment, direction, lane and offset of the host's position (23.27: the point
    /// `front_m` behind the vehicle's front along the path it came by); or its box
    /// (movement) and the offset along that movement's curve.
    pub place: Place,
    pub speed_m_s: f32,
    /// 23.28: the vehicle holds a right to cross for its next movement: true from the tick
    /// the right is given until its position (`place`) is in the box or the right is given
    /// back; true for a vehicle whose front is past its line and cannot stop.
    pub released: bool,
}

/// Why a vehicle could not be placed (12.4). 18.12: never for room.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum PlaceError {
    /// The segment, lane, box or offset is not on the network (or a lot place), or the
    /// speed is not a finite number at least 0.
    Unknown,
    /// The step holds this trip already, or has no free slot.
    Duplicate,
    /// 18.17: put outside a frame (before the first `begin_frame`, or after a take-over and
    /// before the next `begin_frame`). Not reported: the error value is the answer.
    OutsideFrame,
    /// 23.43 (b): the step has failed (a panic inside it); refused until `build_embedded`.
    Failed,
}

/// 23.43 (c): which entry point of the embedded interface a panic was caught in.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum FailedCall {
    BuildEmbedded,
    TakeOver,
    BeginFrame,
    Put,
    TakeOff,
    Relocate,
    SetRoute,
    ArrivalTaken,
    RouteAgain,
    Advance,
    TickDecide,
    TickMove,
    TickCommit,
    Handback,
    Speeds,
    RouteChanges,
    /// Another entry point (the settings, the host-moved mark, the signals' calls).
    Other,
}

/// 23.43 (c): the length of [`StepFailure::message`].
pub const FAILURE_MESSAGE_BYTES: usize = 96;

/// 23.43 (c): the step failed: where, when, on which thread's part, and the first bytes of
/// the panic's message (UTF-8, cut at a character boundary) when it was a string.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct StepFailure {
    pub call: FailedCall,
    /// The step's tick count when it failed (the tick being run, for a tick's entry points).
    pub tick: u64,
    /// In a worker's part of a parallel pass (false: on the calling thread).
    pub in_worker: bool,
    pub message: [u8; FAILURE_MESSAGE_BYTES],
    pub message_len: u8,
}

impl StepFailure {
    /// The message's first bytes, as text.
    pub fn message(&self) -> &str {
        std::str::from_utf8(&self.message[..self.message_len as usize]).unwrap_or("")
    }
}

/// E12: what [`EmbeddedStep::relocate`] did with a vehicle.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Relocated {
    /// The same vehicle at its new place: its history kept.
    Kept,
    /// Taken off and put: built anew from the record.
    Rebuilt,
}

/// E8: a vehicle's speed now ([`EmbeddedStep::speeds`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VehicleSpeed {
    pub key: VehicleKey,
    pub trip: TripId,
    pub speed_m_s: f32,
}

/// E8: why [`EmbeddedStep::set_exit_lanes`] refused a table. Nothing is set when refused.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ExitLanesError {
    /// The step takes no exit-lane tables (the trait's default).
    Unsupported,
    /// The step does not hold the trip on a road lane: not held, in a box, or host-moved.
    NotOnRoad,
    /// Its route names no segment after its present one: it has no next movement.
    NoNextMovement,
    /// Entry `entry` is beyond the lanes of the vehicle's present direction.
    NoSuchLane { entry: u8 },
    /// The network has no movement from entry lane `entry` of the present direction into lane
    /// `exit` of the route's next segment.
    NoSuchMovement { entry: u8, exit: u8 },
    /// The vehicle already holds a grant from entry lane `entry` into another exit lane
    /// (`exit`, the one it holds): a grant made before the table is kept.
    Granted { entry: u8, exit: u8 },
}

/// E18 (CONTRACT 23.31 (d)): why a call on a junction's signal was refused. Nothing is set
/// when refused.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum SignalCallError {
    /// No such junction, or it has no signal.
    NotASignal,
    /// A group other than 0 and 1.
    NoSuchGroup,
    /// The junction's lights are the host's (23.31 (a)): the host's own controller takes the
    /// call. Also every call to a step without its own signals (the trait's default).
    HostsLights,
}

/// 12.4: what the step reports in a frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ReportKind {
    /// It reached its stop. The host does the hand-over (12.9). E20 (CONTRACT 23.34), with
    /// the arrivals held ([`EmbeddedStep::set_hold_arrivals`], the default): it stays the
    /// step's, stands at its stop and is reported again at every `begin_frame` until the host
    /// takes it ([`EmbeddedStep::arrival_taken`]) or gives it a new stop. Without: it has left
    /// the step.
    ReachedStop,
    /// Its route ended and it is not at its stop: it stands at the next stop line. Reported
    /// once per frame while so.
    RouteEnded,
    /// The route given does not start at its segment (the first next segment cannot be
    /// reached from it): the route is dropped; reported once per route given.
    RouteNotFromSegment,
    /// E18, CONTRACT 23.16: a route given for a vehicle in a box does not start from its
    /// box's exit (a box vehicle's exit is fixed): the route is dropped and the vehicle
    /// keeps its exit as its route's end; reported once per route given. The host gives the
    /// new route again once the vehicle is on a lane, or one that begins at the exit.
    RouteNotFromBoxExit,
    /// It could not be placed and is not the step's.
    NotPlaced(PlaceError),
    /// 18.7: it stands at its line in a lane that does not reach its next segment, with no
    /// lane change left to it (it stood there `StepParams::wrong_lane_wait_s`). It stays the
    /// step's and stands until the host gives it a route it can follow. 18.16: reported again
    /// at every further such wait while it stands.
    CannotContinue,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Report {
    /// 23.42 (b): the host's key of the vehicle, as given at its placement (for `NotPlaced`:
    /// the key of the import refused).
    pub key: VehicleKey,
    pub trip: TripId,
    pub kind: ReportKind,
    /// Its place and speed when reported (for `ReachedStop`: where it stopped).
    pub place: Place,
    pub speed_m_s: f32,
    /// The end of the tick it happened in (the frame's start for reports made there).
    pub at: SimTime,
}

/// Diagnostics (23.26, the host's live drives): how many past events [`EmbeddedStep::why`]
/// remembers, over all trips (a ring: the oldest is forgotten first).
pub const WHY_EVENTS: usize = 4096;

/// What happened to a trip that the step remembers (diagnostics).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum TripEventKind {
    /// A report the step made (12.4).
    Report(ReportKind),
    /// The host took it off ([`EmbeddedStep::take_off`] or `take_off_many`).
    TakenOff,
    /// A take-over had no record for it: it was dropped (12.2), nothing reported.
    Dropped,
}

/// One remembered event of a trip.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TripEvent {
    pub kind: TripEventKind,
    /// Its place and speed then.
    pub place: Place,
    pub speed_m_s: f32,
    /// The end of the tick it happened in (the frame's start for events at a boundary).
    pub at: SimTime,
}

/// Why a request at the junction ahead was refused at the last tick: the first test that
/// refused it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RefusedBy {
    /// The light (or the signal's box hold, or the end of a green it cannot use).
    Light,
    /// A conflicting movement is held.
    ConflictHeld,
    /// The gap in a stream it yields to (or a standing head it lets go first, 16.5).
    Gap,
    /// The room beyond its exit (or a vehicle ahead in its lane not yet granted, 19.5; a
    /// ring of full lanes, 19.6; a join's turn, 22.9).
    Room,
    /// The movement beyond an exit lane too short to stand in (20.1).
    ShortExit,
}

/// Why a vehicle made no request at the junction ahead at the last tick.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NoRequest {
    /// Its route has no next segment (it is on its route's last segment).
    RouteEnds,
    /// It holds as many grants ahead as it may.
    HoldsGrants,
    /// A vehicle ahead of it stands before the same line.
    BehindLeader,
    /// An all-way stop: it has not yet stopped at the line.
    StopFirst,
    /// It is not yet within its request distance of the line (or no junction ends the lane).
    NotNearLine,
}

/// Its request at the junction ahead, as last decided.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TripRequest {
    /// Granted at the last tick (it may go), for the movement through `junction`
    /// (index into `Network::junctions`).
    Granted { junction: u32 },
    /// Refused at the last tick.
    Refused { junction: u32, by: RefusedBy },
    /// Asked, and not decided at the last tick.
    Undecided { junction: u32 },
    /// No request.
    None(NoRequest),
}

/// CONTRACT 23.35 (a): why a vehicle is handed back at rest though it holds a speed (or is
/// not).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HandbackRest {
    /// A tick of the frame changed its place: handed back with its speed.
    Moved,
    /// The host gave it (a take-over, `put` or `relocate`) and no tick has run since.
    GivenAfterLastTick,
    /// No tick of the frame changed its place.
    NotMoved,
}

/// What the step knows of one trip after a frame, for a host asking why it does not move
/// (diagnostics; [`EmbeddedStep::why`]). No allocation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TripWhy {
    /// The step holds it (on a lane or in a box). When false, only `last_event` is known.
    pub held: bool,
    /// The trip's last remembered event (`None` if it fell out of the ring of
    /// [`WHY_EVENTS`] or there was none).
    pub last_event: Option<TripEvent>,
    /// Held: its place and speed now (as the hand-back gives them, 23.35), the step's own
    /// speed (from which it drives on), and the seconds it has stood.
    pub place: Place,
    pub speed_m_s: f32,
    pub own_speed_m_s: f32,
    pub stood_s: f32,
    /// 23.35 (a): why the hand-back's speed is what it is (diagnostics).
    pub rest: HandbackRest,
    /// E17: its result was not computed again at the last tick (nothing it reads changed).
    pub asleep: bool,
    /// Ticks since its result was last computed (`u64::MAX`: never since it was given).
    pub ticks_since_evaluated: u64,
    /// 23.5: host-moved: the step neither moves it nor hands it back.
    pub host_moved: bool,
    /// 18.12: put over another vehicle by the host, exempt from the overlap tests until
    /// apart.
    pub host_overlap: bool,
    /// 18.10: its rear is in a box behind by a movement the step does not know.
    pub rear_unknown: bool,
    /// 23.28: it holds a right to cross (the hand-back's `released`).
    pub released: bool,
    /// It is in the hand-back now (held and not host-moved).
    pub handed_back: bool,
    /// The step's clock at the end of the last frame in which it was handed back
    /// (now if `handed_back`); `None` if never since the step remembers it.
    pub last_handback_at: Option<SimTime>,
    /// Its place and speed now are, to the bit, those of that hand-back.
    pub handback_equals_now: bool,
    /// The vehicle ahead in its lane and the gap from its front to that vehicle's rear, m.
    pub leader: Option<(TripId, f32)>,
    /// Grants it holds ahead.
    pub grants: u8,
    /// Its request at the junction ahead.
    pub request: TripRequest,
    /// E20 (CONTRACT 23.34 (e)): held at its stop, untaken, since the end of this tick (its
    /// first report); `None` if not.
    pub at_stop_since: Option<SimTime>,
    /// CONTRACT 23.40 (c): reported within its reach in an earlier frame, not taken, and not
    /// standing at its point yet: it drives on to it by the ordinary rules (behind its leader,
    /// to the kerb lane when an ordinary lane change is free).
    pub driving_on_to_stop: bool,
    /// CONTRACT 23.41 (a): on its stop's stretch, how far beyond its front the stop's point
    /// lies, m, where that point is beyond its lane's end (the step stands it at the lane's
    /// end: it has arrived there and cannot come nearer); 0 where it does not.
    pub stop_beyond_lane_m: f32,
    /// CONTRACT 23.37 (c): the times the host has given back its entry into the box ahead of
    /// its lane (its front put back before that box's line, or standing past it, while the
    /// step had it in the box); 0 if none. From 2 on it asks after the junction's other
    /// requests (23.37 (b)).
    pub entries_given_back: u16,
}

/// 12.11: what a call advanced.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Advanced {
    /// Whole ticks advanced.
    pub ticks: u32,
    /// Their simulated time (`ticks` × the tick).
    pub time: SimDuration,
    /// The step's time after the call (the last tick boundary).
    pub now: SimTime,
    /// 23.42 (d): the whole ticks beyond the cap still carried to the next call (0 from
    /// `advance`).
    pub carried_ticks: u32,
    /// 23.42 (d): the time of the whole ticks beyond the carry bound, dropped (never served).
    pub dropped: SimDuration,
}

/// The step's clock: the time of its last tick boundary, and the part of the host's deltas
/// not yet advanced (less than a tick, plus the whole ticks a capped call carries, 23.42
/// (d)). A take-over starts from it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Clock {
    pub now: SimTime,
    pub carry: SimDuration,
}

/// 12.1: an approach's light and timer as the host's signals show it this frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ApproachLight {
    /// Index into `Network::junctions`, and into that junction's `approaches`.
    pub junction: u32,
    pub approach: u32,
    pub light: Light,
    /// Seconds left in this light.
    pub timer_s: f32,
}

/// 12.1: the step asks for green on an approach (a vehicle waits at its line on red).
/// Collected from the start of a frame; each approach once.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct ApproachDemand {
    pub junction: u32,
    pub approach: u32,
}

/// 12.1: the host's route for a vehicle the step holds, refreshed (once per frame).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RouteUpdate {
    pub trip: TripId,
    pub route: Route,
}

/// E19 (CONTRACT 23.32 (c), (g), (h)): a vehicle's segments as the step's own planner has
/// them, for the host's record: `segments[0]` is the segment of its hand-back place (for a
/// place in a box: the segment it came from, then the box's exit segment, both frozen), then
/// the next ones in order, without gaps, at most the host's record length (given with
/// `EmbeddedStep::set_own_routes`). Shorter than that, the list ends in the stop's segment,
/// entered in the stop's direction; of full length it is the start of such a path.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RouteHandback {
    pub key: VehicleKey,
    pub trip: TripId,
    pub len: u8,
    /// Indices into `Network::segments`; the first `len` are valid, the rest `u32::MAX`.
    pub next: [u32; MAX_NEXT],
}

impl Default for RouteHandback {
    fn default() -> Self {
        Self {
            key: VehicleKey::default(),
            trip: TripId(0),
            len: 0,
            next: [u32::MAX; MAX_NEXT],
        }
    }
}

impl RouteHandback {
    pub fn segments(&self) -> &[u32] {
        &self.next[..self.len as usize]
    }
}

/// The step as the host drives it in the embedded mode (section 12). The same core as
/// [`crate::TrafficStep`] (12.6).
///
/// A frame: the host takes vehicles off and puts new ones on ([`EmbeddedStep::take_off`],
/// [`EmbeddedStep::put`]), then [`EmbeddedStep::begin_frame`] with the lights and the routes,
/// then either driver of 12.12, then reads [`EmbeddedStep::handback`],
/// [`EmbeddedStep::reports`] and [`EmbeddedStep::demands`].
///
/// - Whole ticks: [`EmbeddedStep::advance`], once or several times with parts of the frame's
///   time (the host's lot code may run in between and put or take vehicles).
/// - Three phases per tick: [`EmbeddedStep::frame_ticks_left`] at the frame's first tick
///   (how many ticks the frame has), then per tick [`EmbeddedStep::tick_decide`],
///   [`EmbeddedStep::tick_move`], [`EmbeddedStep::tick_commit`]; the host may put or take a
///   vehicle between any two of them (at the tick's time).
///
/// Hard limits as for `TrafficStep`: no allocation in steady state (`build_embedded` and
/// `take_over` may allocate), deterministic for a seed and the same frames, independent of
/// the threads.
pub trait EmbeddedStep {
    /// 12.10: (re)build from the network, with the host's lane lengths. Lots are the host's.
    fn build_embedded(&mut self, network: &Network, lengths: &LaneLengths);

    /// 12.2, 12.3: take over every vehicle from records at a frame boundary. The clock is the
    /// one the records were made at. 18.2, 18.11: a record equal field for field to what the
    /// step handed out for that key, at the step's own clock, keeps the step's state for that
    /// vehicle (its cache); any other record is taken from the record alone, and the step's
    /// vehicles without a record are dropped.
    fn take_over(&mut self, clock: Clock, vehicles: &[VehicleImport]);

    /// The start of a frame: the lights of this frame and the routes refreshed. The
    /// frame's reports and demands start here.
    fn begin_frame(&mut self, lights: &[ApproachLight], routes: &[RouteUpdate]);

    /// 12.2, 12.12: put a vehicle on a segment or in a box now, inside a frame: after
    /// `begin_frame` (18.17), between two `advance` calls or after the last, or between two
    /// phases of a tick. A frame lasts until the next take-over or `begin_frame`. 18.12: every
    /// put whose place exists is accepted; a refusal for its place is reported, a put outside
    /// a frame is refused with `PlaceError::OutsideFrame` only. 18.20: puts are gathered and
    /// inserted into the lane lists once, at the next phase.
    fn put(&mut self, vehicle: &VehicleImport) -> Result<(), PlaceError>;

    /// The host takes a vehicle off now. A trip the step does not hold is a no-op.
    /// E11 (the host ended its trip or removed it, the vehicles held over several frames): it
    /// leaves the step at once, its grants, the box it occupies, the room promised beyond and
    /// a rear hold given back, as when a take-over has no record for it; nothing is reported.
    fn take_off(&mut self, trip: TripId);

    /// E12 (CONTRACT 23.19): the host takes many vehicles off at once; the same as
    /// [`EmbeddedStep::take_off`] for each trip in turn (a trip not held, or named twice, is a
    /// no-op), with the step's order put right once at the end. The default calls `take_off`
    /// for each.
    fn take_off_many(&mut self, trips: &[TripId]) {
        for &t in trips {
            self.take_off(t);
        }
    }

    /// E12 (CONTRACT 23.19): a vehicle the step holds, given a new place without a take-over,
    /// with the record `put` takes (its key, trip and type as held; `entering` false).
    ///
    /// - [`Relocated::Kept`]: the record's place is on the road lane the step holds the
    ///   vehicle on, no further ahead than the step has it now and no further back than it was
    ///   at the start of the step's last frame (its offset then less the 1 mm of 23.17); that
    ///   is, put back along its own lane by at most what the step moved it since the last
    ///   frame's first tick (the step's own hand-back before that frame). It is the same
    ///   vehicle: its place and speed are the record's, everything else is kept (how long it
    ///   has stood, its waits, that it stood at its line or through its green, its grants and
    ///   the room promised with them). The grants that no longer fit are given back at once:
    ///   those the step's own give-back test returns from its new place, and the grant at its
    ///   lane's junction if a vehicle now ahead of it on the lane holds none and it can still
    ///   stop. Vehicles now behind it that hold a grant at the lane's junction and can still
    ///   stop give it back, as behind a put. A vehicle it now overlaps (a follower that had
    ///   closed up behind it) is not moved: the overlap is the host's (18.12) and counted.
    /// - [`Relocated::Rebuilt`]: anything else (another lane, another segment, a box, further
    ///   ahead, further back, a vehicle not held, host-moved or put and not yet inserted):
    ///   exactly `take_off` and `put` of the record, as a take-over's record with no cache hit.
    ///
    /// When `put` may be called; not between a tick's `tick_decide` and `tick_move` (a kept
    /// vehicle moved there does not move in that tick). The default is `take_off` and `put`.
    fn relocate(&mut self, vehicle: &VehicleImport) -> Result<Relocated, PlaceError> {
        self.take_off(vehicle.trip);
        self.put(vehicle).map(|()| Relocated::Rebuilt)
    }

    /// E11: the host re-planned a vehicle the step holds, without a take-over: `route`
    /// replaces its route from its current segment on, as a take-over's record with a changed
    /// route does at a cache hit (18.14): the grants and the room that leave the new route are
    /// given back at once, and the vehicle is decided again at the next `begin_frame`
    /// (called inside a frame, it asks again at its next tick). At a frame boundary (before
    /// `begin_frame`) or between two `advance` calls or two ticks; not between a tick's
    /// `tick_decide` and `tick_move` (a vehicle that loses its grant there stops at its line).
    /// Returns whether the step holds the trip and the route starts at the vehicle's segment
    /// (otherwise it keeps only its current segment and `ReportKind::RouteNotFromSegment` is
    /// reported, as for a frame's route). Added in E11; the default (a step without it)
    /// takes nothing and returns false: the host then gives the route with the next
    /// `begin_frame`.
    fn set_route(&mut self, trip: TripId, route: &Route) -> bool {
        let _ = (trip, route);
        false
    }

    /// CONTRACT 23.5: the host moves this vehicle itself (it is listed on a lane while it
    /// drives a curve out of or into a lot). Called after the vehicle's `take_over` or `put`;
    /// until the vehicle is next taken over or put, it is an obstacle at its given place and
    /// speed: the step never moves it, never reports it, keeps no cache entry for it and does
    /// not hand it back. Returns whether the step holds the trip. Added in E7; the default
    /// (a step without host-moved vehicles) holds none.
    fn set_host_moved(&mut self, trip: TripId) -> bool {
        let _ = trip;
        false
    }

    /// E8: the host's exit lanes for this vehicle's next movement. `exits[k]` is the lane of
    /// the route's next segment that the vehicle takes when it commits from lane `k` of its
    /// present direction; `None` (or an entry past the slice): the step chooses among the
    /// network's movements as without a table. Called after the vehicle's `take_over` or
    /// `put`, inside a frame; the table holds until the vehicle leaves that direction (its
    /// front enters the box), is next taken over or put, or until another call replaces it
    /// (an empty slice clears it). It is used only while the vehicle
    /// asks from its present direction toward the route's next segment named at the call. A
    /// vehicle that changes lane before it commits takes the exit of the lane it is then in.
    /// Added in E8; the default (a step without tables) refuses with
    /// [`ExitLanesError::Unsupported`].
    fn set_exit_lanes(&mut self, trip: TripId, exits: &[Option<u8>]) -> Result<(), ExitLanesError> {
        let _ = (trip, exits);
        Err(ExitLanesError::Unsupported)
    }

    /// E19, CONTRACT 23.32 (a): the routes are the host's (`record_len` 0, the default) or
    /// the step's own, the host's record holding `record_len` segments (at most [`MAX_NEXT`];
    /// 23.32 (h): 12). Read by the next [`EmbeddedStep::build_embedded`] and by every later
    /// one until given again. With its own routes (23.32 (b), (d), (g), (h)): a vehicle the
    /// host gives with a stop is planned to that stop by the full mode's planner and planned
    /// again as the full mode does; a route the host gives with it is its start only, and a
    /// route the host sends later is taken only as a new stop (planned to at once, a box
    /// vehicle from its fixed exit). The segment beyond the junction ahead is not changed for
    /// a vehicle that can reach that junction's box within one frame or holds a right there,
    /// except for one standing at its line in a lane that does not reach that segment: it may
    /// change it, and then does not enter the box before the frame's end (the change is
    /// handed back first). A vehicle given without a stop keeps the host's routes. The
    /// default (a step without its own routes) takes nothing.
    fn set_own_routes(&mut self, record_len: u8) {
        let _ = record_len;
    }

    /// E20 (CONTRACT 23.34): whether a vehicle that reached its stop stays the step's, standing
    /// at its stop and handed back at rest in every frame after, until the host takes the
    /// arrival ([`EmbeddedStep::arrival_taken`]) or gives it a new stop (`true`, the step's
    /// default), or leaves the step in the tick it is reported (`false`, as before E20). Read
    /// by the next [`EmbeddedStep::build_embedded`]. The default (a step without the switch)
    /// takes nothing.
    fn set_hold_arrivals(&mut self, on: bool) {
        let _ = on;
    }

    /// E20 (CONTRACT 23.34 (b)): the host has taken the arrival of `trip`: its vehicle leaves
    /// the step now, as by [`EmbeddedStep::take_off`], whether or not the step still holds it
    /// at its stop (a record the host moved loses that, as all history; counted as
    /// `arrivals_taken_unheld`). Valid at any point of the host's order, as `take_off` is:
    /// the host's place is after `begin_frame`, with its relocations and puts, before
    /// `advance`; there the frame start's report of that trip is withdrawn (not in
    /// `reports`, not in `reached_again`). Before `begin_frame`, between two `advance` calls,
    /// or after `advance` for a trip first reported in that very frame, the vehicle leaves
    /// all the same and the reports already made stand (its first report counts in
    /// `reached`). Returns `true` if a vehicle given with a stop was held for `trip`; `false`
    /// (nothing done) for a trip the step does not hold, or one given without a stop (the
    /// host's to `take_off`). The default takes nothing.
    fn arrival_taken(&mut self, trip: TripId) -> bool {
        let _ = trip;
        false
    }

    /// E19, CONTRACT 23.32 (c), (g), (h): the segments ([`RouteHandback`]) of every vehicle
    /// the step plans for whose segments changed since the last call, or whose hand-back place
    /// is on another segment than at the last call (each time it enters a new segment), and of
    /// every vehicle new to the step (a put, a take-over record not kept from its cache) in its
    /// first frame, in trip order; called once after each frame, after
    /// [`EmbeddedStep::handback`]. Appends to `out` (no allocation once `out` holds them). The
    /// default (a step without its own routes) appends none.
    fn route_changes(&mut self, out: &mut Vec<RouteHandback>) {
        let _ = out;
    }

    /// CONTRACT 23.38 (f): the host could not write `trip`'s route (its writer refused it, or
    /// its own record was overwritten) and asks for it again: the next
    /// [`EmbeddedStep::route_changes`] gives that trip's whole route once more, changed or not.
    /// One call per trip; no allocation. Returns `true` if the step plans that trip's route
    /// (23.32); `false` (nothing done) otherwise. The default does nothing.
    fn route_again(&mut self, trip: TripId) -> bool {
        let _ = trip;
        false
    }

    /// E18, CONTRACT 23.31 (a): the signalled junctions whose lights are the step's own, by
    /// index into `Network::junctions`. Read by the next [`EmbeddedStep::build_embedded`] and
    /// by every later one until given again (an empty slice: every junction the host's, the
    /// default). A junction without a signal is passed over. For a junction of its own the
    /// step runs its controller at every tick, as in the full mode (its rule and timing, the
    /// pair coupling included), and ignores what `begin_frame` gives for it; one that becomes
    /// its own at a build starts as the full mode's does. The groups are the host's
    /// (23.31 (b)). The default (a step without its own signals) takes nothing.
    fn set_own_signals(&mut self, junctions: &[u32]) {
        let _ = junctions;
    }

    /// E18, CONTRACT 23.31 (c): every junction of its own, in junction order, as it stands
    /// now (after a frame: at its end): each group's colour and timer as the full mode shows
    /// them, except that a timer is the green's time left while green (the latest it can
    /// end; the controller may end it earlier once the other group waits) and NaN on yellow
    /// and red (23.20); both groups red is the step's all-red. `requests` are those set and
    /// not yet seen by the controller, `box_hold` as set. Appends to `out` (no allocation once
    /// `out` holds them). The default appends none.
    fn own_signals(&self, out: &mut Vec<SignalView>) {
        let _ = out;
    }

    /// CONTRACT 23.36 (b): what the step runs (the host's constructor's record): read once after
    /// [`EmbeddedStep::build_embedded`] and written to the host's log, so that a host and the
    /// mock host can see they run the same rules and parameters ([`StepRecord`]). No
    /// allocation, no cost per frame. The default (a step without it) gives `None`.
    fn step_record(&self) -> Option<StepRecord> {
        None
    }

    /// E18, CONTRACT 23.31 (d), 6.3: request flags on group `group` of junction `junction`
    /// (an index into `Network::junctions`), a junction of the step's own. Read at the next
    /// tick, as the full mode reads a request at the first tick of its next call; a request
    /// not yet seen is kept across a frame's start. Refused for a junction that is the host's.
    fn own_signal_request(
        &mut self,
        junction: u32,
        group: u8,
        flags: RequestFlags,
    ) -> Result<(), SignalCallError> {
        let _ = (junction, group, flags);
        Err(SignalCallError::HostsLights)
    }

    /// E18, CONTRACT 23.31 (d), 6.4: "end this green now" on a group of a junction of the
    /// step's own; read at the next tick. Refused for a junction that is the host's.
    fn own_signal_end_now(&mut self, junction: u32, group: u8) -> Result<(), SignalCallError> {
        let _ = (junction, group);
        Err(SignalCallError::HostsLights)
    }

    /// E18, CONTRACT 23.31 (d), 6.3: the box hold set or released on a junction of the
    /// step's own; it holds from the next tick until released. Refused for a junction that is
    /// the host's.
    fn own_box_hold(&mut self, junction: u32, hold: bool) -> Result<(), SignalCallError> {
        let _ = (junction, hold);
        Err(SignalCallError::HostsLights)
    }

    /// E8: each vehicle's speed now, for the vehicles [`EmbeddedStep::handback`] gives and
    /// in its order, without their places: for a host that runs a frame in several pieces
    /// (several `advance` calls, or ticks of the three-phase driver) and needs the speeds at
    /// each piece's end. The speed is that after the last whole tick advanced (the carried
    /// rest of a piece moves no vehicle). Appends to `out`. Added in E8; the default (a step
    /// without it) appends none: the host then reads the speeds from `handback`.
    fn speeds(&self, out: &mut Vec<VehicleSpeed>) {
        let _ = out;
    }

    /// 12.12, whole ticks: advance by `delta` (all the whole ticks it allows; the rest is
    /// carried); 12.11: what was advanced.
    fn advance(&mut self, delta: SimDuration) -> Advanced;

    /// 23.42 (d): as [`EmbeddedStep::advance`], serving at most `max_ticks` whole ticks; the
    /// whole ticks beyond are carried to the next call up to `max_carry_ticks` in all, and
    /// what exceeds that is dropped ([`Advanced::carried_ticks`], [`Advanced::dropped`]). The
    /// rest under one tick is carried as by `advance`. The default (a step without the cap):
    /// `advance`.
    fn advance_at_most(
        &mut self,
        delta: SimDuration,
        max_ticks: u32,
        max_carry_ticks: u32,
    ) -> Advanced {
        let _ = (max_ticks, max_carry_ticks);
        self.advance(delta)
    }

    /// 12.12, one tick in three phases: the ticks this frame still has, this one included
    /// (12.7: a lane change ends within the frame).
    fn frame_ticks_left(&mut self, ticks: u32);
    fn tick_decide(&mut self);
    fn tick_move(&mut self);
    /// Ends the tick; returns its index (1 for the first tick).
    fn tick_commit(&mut self) -> u64;

    /// 12.3: every vehicle the step holds, in trip order.
    fn handback(&self, out: &mut Vec<Handback>);

    /// 12.4: the reports since `begin_frame`, in the order they happened.
    fn reports(&self) -> &[Report];

    /// 12.1: the approaches the step asked green for since `begin_frame`.
    fn demands(&self) -> &[ApproachDemand];

    /// Diagnostics, callable after a frame without allocating (23.26): what the step knows of
    /// `trip` (whether it holds it, its last event, its state and what binds it); `None` if
    /// it neither holds it nor remembers an event of it. Added for the host's live drives;
    /// the default knows nothing.
    fn why(&self, trip: TripId) -> Option<TripWhy> {
        let _ = trip;
        None
    }

    fn clock(&self) -> Clock;

    /// 23.43 (c): `Some` once a panic inside the step was caught, until `build_embedded`;
    /// a host reads it after every `advance` and hand-back. The default (a step without it):
    /// `None`.
    fn failure(&self) -> Option<StepFailure> {
        None
    }
}
