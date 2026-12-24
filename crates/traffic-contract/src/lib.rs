//! `CONTRACT.md` (version 0.1) in code: plain types and one interface, no logic.
//!
//! - Section 2, what the host gives: [`Network`] (with [`Segment`], [`Junction`], [`Turn`],
//!   [`Lot`], [`Building`], [`Destination`], [`SeatGroup`]), [`TripSpec`], the frame's
//!   [`SimDuration`].
//! - Section 3, what the step leaves: [`StepOutput`].
//! - Section 4, the calls between step and host: the methods of [`TrafficStep`], the
//!   callback trait [`Host`], and [`Event`].
//! - Section 5, the hard limits: documented on [`TrafficStep`].
//! - Section 6, the signals: [`Light`], [`GroupState`], [`RequestFlags`], [`SignalView`].
//!
//! Units: metres and simulated seconds (section 1, section 2.5). Times inside the step are
//! integer microseconds of simulated time ([`SimTime`]) so that tick boundaries never
//! depend on float rounding.
//!
//! Index rule: the step's output lists are indexed by a record's position in the
//! [`Network`] vectors ("index"), not by its id. Ids are the host's.
//!
//! Points the contract does not settle are marked `OPEN:` and listed in the milestone report.
//!
//! - Section 12, the embedded mode: the module [`embedded`].

pub mod embedded;
pub mod vectors;

// ---------------------------------------------------------------------------------------
// Time
// ---------------------------------------------------------------------------------------

/// A point of simulated time, in microseconds since the step was created.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct SimTime(pub u64);

/// A span of simulated time, in microseconds.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct SimDuration(pub u64);

impl SimDuration {
    pub const fn from_micros(us: u64) -> Self {
        Self(us)
    }
    /// Rounds to the nearest microsecond. Section 2.4: the host passes a simulated delta.
    // OPEN: the host's delta type and precision (f32 seconds? an integer clock?). Here it is
    // rounded to whole microseconds once, at the boundary.
    pub fn from_secs_f64(s: f64) -> Self {
        Self((s * 1_000_000.0).round().max(0.0) as u64)
    }
    pub fn as_secs_f64(self) -> f64 {
        self.0 as f64 / 1_000_000.0
    }
}

impl SimTime {
    pub fn as_secs_f64(self) -> f64 {
        self.0 as f64 / 1_000_000.0
    }
    pub fn plus(self, d: SimDuration) -> SimTime {
        SimTime(self.0 + d.0)
    }
}

// ---------------------------------------------------------------------------------------
// Ids (the host's)
// ---------------------------------------------------------------------------------------

macro_rules! id {
    ($(#[$m:meta])* $name:ident, $t:ty) => {
        $(#[$m])*
        #[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
        pub struct $name(pub $t);
    };
}

id!(SegmentId, u32);
id!(JunctionId, u32);
id!(RoadTypeId, u32);
id!(BuildingId, u32);
id!(LotShapeId, u32);
id!(
    /// Section 2.3: a destination id stands for a set of buildings (here: of seat groups).
    DestinationId,
    u32
);
id!(
    /// A block of seats in one building, reached from one place on the road.
    /// CONTRACT 0.3, 2.3: seats are counted per seat group; a building can have several.
    SeatGroupId,
    u32
);
id!(TripId, u32);
id!(VehicleTypeId, u32);
id!(
    /// The step's handle on a vehicle record. Stable from `add_trip` until the record is
    /// released (section 4.4: not reused before the host's cleanup).
    VehicleSlot,
    u32
);

// ---------------------------------------------------------------------------------------
// Geometry
// ---------------------------------------------------------------------------------------

/// A world point. `x`, `y` span the ground plane, `z` is the height.
// OPEN: `z` up is the dataset's inference (data/README.md), not a contract statement.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vec3 {
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

/// A cubic Bézier curve with 4 control points.
// OPEN: the contract says "a centre-line curve"; its form is taken from the dataset
// (cubic Bézier, parameter t in [0, 1], not a distance).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Curve {
    pub points: [Vec3; 4],
}

/// A drawn pose (section 3.1).
// OPEN: which point of the vehicle the pose names. Here: the vehicle's reference point
// (`VehicleType::front_m` behind its front), heading = atan2(dy, dx) in radians.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Pose {
    pub position: Vec3,
    pub heading: f32,
}

// ---------------------------------------------------------------------------------------
// Section 2.1: the road network
// ---------------------------------------------------------------------------------------

/// A segment's two ends. The centre-line curve runs from `A` (t = 0) to `B` (t = 1).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum SegmentEnd {
    A,
    B,
}

/// A direction of travel on a segment.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Direction {
    AToB,
    BToA,
}

impl Direction {
    /// 0 for `AToB`, 1 for `BToA`: the second half of a segment-direction index
    /// (`segment index * 2 + direction.index()`).
    pub fn index(self) -> usize {
        match self {
            Direction::AToB => 0,
            Direction::BToA => 1,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct RoadType {
    pub id: RoadTypeId,
    pub lane_width_m: f32,
    /// Lane `i` lies `first_lane_offset_m + lane_width_m * (i + 0.5)` to the right of the
    /// centre line, seen in the direction of travel (traffic drives on the right).
    // OPEN: the lane geometry and the driving side are the dataset's, not the contract's.
    pub first_lane_offset_m: f32,
    /// OPEN (contract 9.7): not known; `None` means a vehicle's own top speed is the limit.
    pub free_speed_m_s: Option<f32>,
    /// Section 26.1: whether vehicles may use segments of this type. `false`: the step never
    /// routes a vehicle over such a segment, launches one onto it or delivers one on it; a
    /// kerb point or lot connector given on it is moved to the nearest segment that admits
    /// vehicles.
    pub vehicles: bool,
}

/// One lane of one direction of a segment.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LaneSpec {
    /// 0 is the innermost lane (nearest the centre line), as in the dataset.
    // OPEN: lane numbering (innermost or curb first) is not fixed by the contract.
    pub lane: u8,
    /// Centre-line parameter where the lane begins after the junction behind.
    pub start_param: f32,
    /// Centre-line parameter where the lane ends (its stop line) before the junction ahead.
    pub stop_param: f32,
}

/// Section 2.1. A segment: a centre-line curve, a length, 1 to 4 lanes per direction, a road type.
#[derive(Clone, Debug, PartialEq)]
pub struct Segment {
    pub id: SegmentId,
    pub junction_a: JunctionId,
    pub junction_b: JunctionId,
    pub curve: Curve,
    /// Length of the centre line.
    pub length_m: f32,
    /// Metres from t = 0 at t = 0.0, 0.1, ... 1.0 (11 samples). Linear between samples.
    pub arc_length_at_param: [f32; 11],
    pub road_type: RoadTypeId,
    /// 1 to 4 lanes; empty for a one-way segment's missing direction.
    // OPEN: whether one-way segments exist (the dataset has none).
    pub lanes_a_to_b: Vec<LaneSpec>,
    pub lanes_b_to_a: Vec<LaneSpec>,
}

/// Section 2.1. The control type of one approach.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Control {
    Signal,
    AllWayStop,
    Yield,
    /// The approach has priority over yield and stop approaches. In the dataset's
    /// vocabulary, unused in the test city.
    Priority,
    /// The contract's "uncontrolled merge".
    Merge,
    /// No control record: bends, dead ends, the map's edge.
    // OPEN: the contract lists four control types; the dataset has legs with none.
    /// Treated as `Merge`.
    Uncontrolled,
}

/// A segment end that meets a junction.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Leg {
    pub segment: SegmentId,
    pub end: SegmentEnd,
    /// Direction in which the segment leaves the junction, atan2(dy, dx), degrees.
    pub heading_deg: f32,
}

/// An incoming segment end and its control.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Approach {
    pub segment: SegmentId,
    pub end: SegmentEnd,
    pub control: Control,
    /// Section 6.1: for `Control::Signal`, the group (0 or 1) this approach belongs to.
    pub signal_group: Option<u8>,
}

/// Section 6.1: a signalled junction has two groups. Recorded timings are information only.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SignalTimingHint {
    pub green_s: Option<f32>,
    pub yellow_s: Option<f32>,
}

/// One turning curve through a junction's box: one per movement and lane (section 2.1).
#[derive(Clone, Debug, PartialEq)]
pub struct Turn {
    pub from_segment: SegmentId,
    /// The direction that arrives at the junction.
    pub from_direction: Direction,
    pub from_lane: u8,
    pub to_segment: SegmentId,
    /// The direction that leaves the junction.
    pub to_direction: Direction,
    pub to_lane: u8,
    /// Runs from the centre of `from_lane` at its stop line to the centre of `to_lane` at its start.
    pub curve: Curve,
    pub length_m: f32,
}

/// Section 2.1. A junction joins segment ends and has a box with one turning curve per
/// movement and lane.
// OPEN: the contract says 2 to 6 segments; the dataset also has 1-leg junctions (dead ends,
// the map's edge) with U-turn curves.
#[derive(Clone, Debug, PartialEq)]
pub struct Junction {
    pub id: JunctionId,
    pub position: Vec3,
    pub legs: Vec<Leg>,
    /// Incoming segment ends. A leg with no entry here is `Control::Uncontrolled`.
    pub approaches: Vec<Approach>,
    /// `Some` when the junction is signalled (section 6).
    pub signal: Option<[SignalTimingHint; 2]>,
    /// Allowed movements: every turn listed may be driven.
    // OPEN: the dataset lists geometric connections, not permissions (forbidden turns unknown).
    pub turns: Vec<Turn>,
}

// ---------------------------------------------------------------------------------------
// Section 2.2: the lots
// ---------------------------------------------------------------------------------------

/// A point where a lot curve meets a road.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RoadPoint {
    pub segment: SegmentId,
    /// Centre-line parameter.
    pub param: f32,
}

#[derive(Clone, Debug, PartialEq)]
pub struct LotCurve {
    /// Its two end nodes; curves that share a node connect there.
    pub nodes: [u16; 2],
    pub connector: u16,
    pub curve: Curve,
    pub length_m: f32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LotConnector {
    /// The curve cars arrive on, and the end of it at the road.
    pub entry_curve: u16,
    pub entry_road: RoadPoint,
    /// The curve cars leave on, and the end of it at the road.
    pub exit_curve: u16,
    pub exit_road: RoadPoint,
    /// False for connectors that do not serve cars.
    pub serves_cars: bool,
}

/// Section 2.2. One building's lot, placed in world coordinates.
// OPEN: the contract says buildings share a lot shape placed through the building's
// transform; the dataset gives every lot already placed. `shape` keeps the sharing visible.
#[derive(Clone, Debug, PartialEq)]
pub struct Lot {
    pub building: BuildingId,
    pub shape: LotShapeId,
    pub nodes: Vec<Vec3>,
    pub curves: Vec<LotCurve>,
    pub connectors: Vec<LotConnector>,
}

/// Where a vehicle meets the curb: the right-hand curb of `direction` on `segment`.
// OPEN: how the dataset's `side` and `end` map to a direction of travel is not checked.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CurbAccess {
    pub segment: SegmentId,
    pub direction: Direction,
    /// Centre-line parameter of the curb point.
    pub param: f32,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Building {
    pub id: BuildingId,
    /// Index into `Network::lots`; `None`: vehicles appear and vanish at the curb.
    pub lot: Option<u32>,
    /// Where vehicles of trips from this building appear when they start at the curb.
    // OPEN: the contract gives no curb point for an origin building.
    pub curb: Option<CurbAccess>,
}

// ---------------------------------------------------------------------------------------
// Section 2.3: destinations and seats
// ---------------------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SeatGroup {
    pub id: SeatGroupId,
    pub building: BuildingId,
    /// Where a vehicle arriving for these seats meets the road.
    pub curb: CurbAccess,
    /// Section 15.5: the seats may be reached from either direction at `curb.param` (the
    /// dataset's `stop_from_either_direction`), not only from `curb.direction`.
    pub either_direction: bool,
}

/// Section 2.3. A destination id stands for a set of seat groups (of buildings).
/// The highway exit is an ordinary destination.
#[derive(Clone, Debug, PartialEq)]
pub struct Destination {
    pub id: DestinationId,
    /// Indices into `Network::seat_groups`.
    pub seat_groups: Vec<u32>,
    /// Section 26.4: the road types a vehicle bound for this id may travel on. Empty: every
    /// road type that admits vehicles (`RoadType::vehicles`).
    pub road_types: Vec<RoadTypeId>,
}

/// Everything fixed between two road edits (section 2.1 to 2.3, without the trips).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Network {
    pub road_types: Vec<RoadType>,
    pub segments: Vec<Segment>,
    pub junctions: Vec<Junction>,
    pub lots: Vec<Lot>,
    pub buildings: Vec<Building>,
    pub seat_groups: Vec<SeatGroup>,
    pub destinations: Vec<Destination>,
}

// ---------------------------------------------------------------------------------------
// Section 2.3: trips
// ---------------------------------------------------------------------------------------

/// Section 2.3: a vehicle type (length, acceleration, braking, top speed), in simulated
/// seconds (section 2.5).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct VehicleType {
    pub id: VehicleTypeId,
    pub length_m: f32,
    /// From the reference point to the front.
    pub front_m: f32,
    pub acceleration_m_s2: f32,
    pub braking_m_s2: f32,
    pub top_speed_m_s: f32,
}

pub const MAX_CANDIDATES: usize = 6;

/// Section 2.3: a trip as the host creates it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TripSpec {
    pub trip: TripId,
    pub origin: BuildingId,
    /// Where the trip starts follows from the building (CONTRACT 0.2, 10.3: its lot when the
    /// lot has an exit joining a road, else the kerb). Milestone 1 starts every trip at the
    /// kerb.
    pub vehicle: VehicleType,
    /// Ordered candidates, most preferred first; `candidate_count` of them are valid (1 to 6).
    pub candidates: [DestinationId; MAX_CANDIDATES],
    pub candidate_count: u8,
    /// Section 22.3: where the trip starts, when the host says it.
    pub start: TripStart,
    /// Section 22.11: the segment and direction of the trip's first sighting on a road, when
    /// the host (or the dataset) gives it: the trip starts in that direction where its start
    /// place meets that segment.
    pub start_on: Option<(SegmentId, Direction)>,
}

/// Section 22.3: a trip's start place as the host gives it. Which connector of a lot it uses
/// stays the step's (14.7).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum TripStart {
    /// Not given: its own building's lot if it has one, else its kerb.
    #[default]
    Own,
    /// At its origin building's kerb, although the building may have a lot.
    Kerb,
    /// From the lot of this building (its own or another's).
    Lot(BuildingId),
}

// ---------------------------------------------------------------------------------------
// Section 6: the signals
// ---------------------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum Light {
    #[default]
    Red,
    Green,
    Yellow,
}

/// Section 6.2: the state of one group as readers see it (the previous frame's).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct GroupState {
    pub light: Light,
    /// Seconds of simulated time left in this light. Section 6.4: a client may set it to 0
    /// to mean "end this now" (through [`TrafficStep::signal_end_now`]).
    pub timer_s: f32,
}

/// Section 6.3: request flags of one group.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub struct RequestFlags(pub u8);

impl RequestFlags {
    /// A waiting vehicle or train asks for green.
    pub const DEMAND: u8 = 1;
    /// A pedestrian's call: asks that group to turn red (CONTRACT 0.3, 6.3).
    pub const PED_CALL: u8 = 2;
    /// Pre-emption by an emergency vehicle: green for this group as soon as possible.
    pub const PREEMPT: u8 = 4;

    pub fn has(self, f: u8) -> bool {
        self.0 & f != 0
    }
}

/// Section 6: one signalled junction as readers see it.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SignalView {
    /// Index into `Network::junctions`.
    pub junction: u32,
    pub groups: [GroupState; 2],
    /// Flags set and not yet seen by the controller.
    pub requests: [RequestFlags; 2],
    /// Section 6.3: the box hold, set and released by the rail system only.
    // OPEN: per junction or per group; and what "respect" means. Here: per junction, and
    // while it is set the controller ends any green and keeps both groups red.
    pub box_hold: bool,
}

// ---------------------------------------------------------------------------------------
// Section 3: what the step leaves after every call
// ---------------------------------------------------------------------------------------

/// The state of a vehicle record.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum VehicleState {
    /// The slot holds no trip.
    #[default]
    Free,
    /// The trip is known but its time (`at`) has not come yet.
    Scheduled,
    /// Waiting at its origin: no seat yet, or no room at the curb.
    WaitingAtOrigin,
    OnRoad,
    InBox,
    InLot,
    /// The trip ended during or before this call (delivered, cancelled or removed). The
    /// record stays readable until the host's cleanup (section 4.4).
    Ended,
}

/// Where a vehicle is committed (section 3.1, the dataset's "committed place").
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum Place {
    #[default]
    Nowhere,
    Road {
        /// Index into `Network::segments`.
        segment: u32,
        direction: Direction,
        lane: u8,
        /// Metres of the vehicle's front from the lane's start.
        offset_m: f32,
    },
    Box {
        /// Index into `Network::junctions`.
        junction: u32,
        /// Index into that junction's `turns`.
        turn: u32,
        offset_m: f32,
    },
    /// Section 14: on a lot curve. A curve is driven in two directions (entering the lot
    /// from the road, leaving it toward the road); `offset_m` is the front's distance along
    /// the direction driven, from where the curve is entered.
    Lot {
        /// Index into `Network::lots`.
        lot: u32,
        /// Index into that lot's `curves`.
        curve: u16,
        /// Leaving the lot (on its way to the road), or entering it.
        leaving: bool,
        offset_m: f32,
    },
    /// Section 22.14: on a left across the road into a lot, the step's own curve from the
    /// far direction's innermost lane to the lot's entry curve. `crossing` indexes the
    /// step's crossings (in the full mode; the embedded mode has none, 12.9).
    Crossing { crossing: u32, offset_m: f32 },
}

/// Section 14.5: the index of a lot curve's list in `StepOutput::lot_lists`: the curves of
/// all lots numbered in order (lot by lot, curve by curve), two lists per curve, entering
/// (`2k`) and leaving (`2k + 1`).
pub fn lot_list_index(lots: &[Lot], lot: u32, curve: u16, leaving: bool) -> usize {
    let before: usize = lots[..lot as usize].iter().map(|l| l.curves.len()).sum();
    2 * (before + curve as usize) + leaving as usize
}

/// Not host-facing (measures): why a vehicle is not launched yet, or why it stands.
/// The step sets it at every tick for every live vehicle; `None` for a vehicle that moves.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum Hold {
    #[default]
    None = 0,
    // ---- waiting at its origin
    /// Its seat and route are not chosen yet (a plan job is queued or running).
    Planning = 1,
    /// No candidate had a free seat at its last try; it tries again later.
    NoSeat = 2,
    /// The launch rule's own limit: something entered its start lane in this tick already.
    LaunchLimit = 3,
    /// Room in the start lane is promised to vehicles granted into it, or they may need it
    /// to stop.
    Promised = 4,
    /// A vehicle stands at the start point (the one ahead is closer than the spacing).
    StartOccupied = 5,
    /// A vehicle approaching the start point could not stop behind it.
    Approaching = 6,
    /// Its building's queue is released at a limited rate (the release rule of a lot).
    Release = 7,
    /// Every exit of its building's lot is full at its start.
    ExitFull = 8,
    // ---- driving, standing
    /// Behind a vehicle on its own lane or curve.
    Leader = 16,
    /// At a stop line whose signal group is not green.
    Red = 17,
    /// At a stop line, its group green or no signal, without a grant (no room beyond the
    /// box, a conflicting vehicle, priority).
    NoGrant = 18,
    /// In a junction box, its exit without room.
    BoxExit = 19,
    /// At the end of a lot's exit curve, the road without room at the connector.
    Merge = 20,
    /// At its kerb or at the end of a lot's entry curve (a hand-over refused or due).
    Arrival = 21,
    /// Standing, none of the above.
    Other = 22,
}

/// One vehicle record as the host reads it, indexed by [`VehicleSlot`].
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct VehicleView {
    pub trip: TripId,
    pub state: VehicleState,
    pub vehicle_type: VehicleTypeId,
    /// Interpolated between the last two ticks (section 8.1). Valid when on the road, in a
    /// box or in a lot.
    pub pose: Pose,
    pub place: Place,
    pub speed_m_s: f32,
    /// The seat group it holds a seat in, if any (section 4.1).
    pub seat: Option<SeatGroupId>,
    /// Its type's length (for overlap checks by readers that do not hold the trip).
    pub length_m: f32,
    /// Not host-facing (measures): why it is not launched or stands (`Hold::None`: moving).
    pub hold: Hold,
    /// Not host-facing (measures): the road lane it waits to enter next, if it waits at a
    /// stop line or in a box (`Place::Road` with offset 0), else `Place::Nowhere`.
    pub wants: Place,
}

/// An entry of an ordered list. Section 3.2: a vehicle that left during the call leaves a
/// dead entry until the next call compacts the list.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ListEntry {
    pub slot: VehicleSlot,
    pub alive: bool,
}

/// Lists in one flat array: list `i` is `entries[offsets[i] .. offsets[i + 1]]`, front first.
#[derive(Clone, Copy, Debug)]
pub struct OrderedLists<'a> {
    pub offsets: &'a [u32],
    pub entries: &'a [ListEntry],
}

impl<'a> OrderedLists<'a> {
    pub fn len(&self) -> usize {
        self.offsets.len().saturating_sub(1)
    }
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }
    pub fn list(&self, i: usize) -> &'a [ListEntry] {
        &self.entries[self.offsets[i] as usize..self.offsets[i + 1] as usize]
    }
}

/// Section 3.3: the number of vehicles, and a list per vehicle type.
#[derive(Clone, Copy, Debug)]
pub struct Census<'a> {
    /// Vehicles on the network (roads, boxes, lots), counted after the call.
    pub vehicles: u32,
    /// Trips known to the step and not yet on the network.
    pub waiting: u32,
    /// The vehicle types seen; list `i` of `by_type` holds the vehicles of `types[i]`.
    pub types: &'a [VehicleTypeId],
    pub by_type: OrderedLists<'a>,
}

/// Why a trip was cancelled (section 4.3).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum CancelReason {
    /// No candidate destination can be reached.
    NoRoute,
    /// No candidate had a free seat for longer than the waiting limit.
    NoSeat,
    /// The origin cannot launch a vehicle (no curb on the network).
    NoOrigin,
    /// After a road edit the vehicle had no route and its destination refused it (4.5).
    EditNoRoute,
    /// Refused too often at arrival.
    Refused,
}

/// Section 3.5: the events of section 4, in the order they happened during the call.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Event {
    /// 4.1: a vehicle committed to a seat group and took a seat.
    SeatTaken {
        trip: TripId,
        seat_group: SeatGroupId,
    },
    /// 4.1: a seat was given back (the vehicle gave up, the host lowered the seats, a
    /// hand-over, a removal, a road edit).
    SeatReturned {
        trip: TripId,
        seat_group: SeatGroupId,
    },
    /// 4.2: the host refused the hand-over.
    Refused {
        trip: TripId,
        seat_group: SeatGroupId,
    },
    /// 4.2: delivered (the host's `finished`). Follows `SeatReturned`.
    Delivered {
        trip: TripId,
        seat_group: SeatGroupId,
    },
    /// 4.3: the trip cannot be served (the host's `failed`); the host removes it later in
    /// the same frame.
    Cancelled { trip: TripId, reason: CancelReason },
}

/// Section 3.5: an event with the simulated time of the tick it happened in (the tick's
/// end), and that tick's index (1 for the first tick; 0 for a road edit between calls).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TimedEvent {
    pub at: SimTime,
    pub tick: u64,
    pub event: Event,
}

/// Counters the step keeps for measurement (not in the contract; read by harnesses).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct StepStats {
    pub ticks: u64,
    pub vehicles_on_network: u32,
    pub waiting_at_origin: u32,
    /// Section 8.2 (CONTRACT 0.3): re-routes for a jam (the re-route rule asked for them).
    pub reroutes: u64,
    /// Re-plans of a vehicle standing at a lane end that cannot reach its next road (not
    /// a jam re-route).
    pub replans_wrong_lane: u64,
    /// Plan jobs (seat choice and route search) waiting at the last tick, after the tick's
    /// jobs were taken.
    pub plans_waiting: u32,
    /// Plan jobs run since the start.
    pub plans_served: u64,
    /// The longest a job served in the last call waited, simulated seconds.
    pub plan_wait_max_s: f32,
    /// Section 8.2: vehicles standing (speed ~0) longer than 5 simulated minutes, now.
    pub standing_over_5min: u32,
    /// Section 8.2: vehicles removed to clear a jam. Always 0 by design; a defect if not.
    pub jam_removals: u64,
    /// Ticks in which a vehicle had to brake harder than its type allows (apart from
    /// `hard_brakes_after_edit`).
    pub hard_brakes: u64,
    /// Hard brakes in the first seconds after a road edit (the step's `edit_settle_s`): the
    /// rebuild places vehicles on the new geometry, which the host forced.
    pub hard_brakes_after_edit: u64,
    /// Grants through a light no longer green, given back while the vehicle could stop.
    pub grants_given_back: u64,
    /// Fronts that crossed a signal's stop line while their group showed red, per tick
    /// (apart from `red_crossings_by_edit`).
    pub red_crossings: u64,
    /// Crossings on red forced by a road edit: the grant was held through a signal that the
    /// rebuild reset (its approaches changed), while the vehicle could no longer stop.
    pub red_crossings_by_edit: u64,
    /// Fronts that crossed a signal's stop line while their group showed yellow.
    pub yellow_crossings: u64,
    /// Fronts of left turns released at the green's end (`StepParams::left_release`) that
    /// crossed their line in the all-red: counted here, not in `red_crossings`.
    pub released_all_red_entries: u64,
    /// CONTRACT 20.4: fronts that crossed a signal's stop line on red out of a lane the vehicle
    /// cannot stand in (22.6), so committed to the movement beyond it by a grant given on
    /// green: "committed entries after the green", counted here, not in `red_crossings`.
    pub committed_after_green_entries: u64,
    /// CONTRACT 16.6: right turns from the kerb lane granted and entered on red
    /// (`StepParams::right_turn_on_red`): counted here, not in `red_crossings`.
    pub right_turns_on_red: u64,
    /// Fronts of a T-junction's mainline that crossed their line on red under Continuous Green
    /// T: a straight or right that no movement out of the stem crosses or merges with, no box
    /// hold set. Counted here, not in `red_crossings`; 0 with the flow pack off.
    pub cgt_entries: u64,
    /// Vehicle-ticks standing in a box whose exit has less room than the vehicle needs. With the
    /// flow pack on, not across a plain seam between two roads (CONTRACT 23.45).
    pub box_blocked_ticks: u64,
    /// The same, counted only when what is ahead of it stands too (the vehicle ahead of it
    /// in the box, else the exit lane's last vehicle): a vehicle crawling behind a moving
    /// leader is not blocked.
    pub box_blocked_standing_ticks: u64,
    /// Ticks in which a vehicle reached a stop line without a grant and was held there
    /// (the position clamp of the commit; the speed law should prevent it).
    pub line_clamps: u64,
    /// Vehicles standing inside a junction box longer than the step's limit, now.
    pub box_stands: u32,
    /// The longest a vehicle on the network has stood without a break, seconds, now.
    pub max_standing_s: f32,
    /// Section 14: vehicles on lot curves now, and the longest one of them has stood
    /// without a break, seconds.
    pub on_lot_curves: u32,
    pub lot_max_standing_s: f32,
    /// Section 4.5: vehicles placed again at the curb by the last road edit.
    pub relaunched_by_edit: u64,
    /// Vehicle-ticks whose compute result was reused: standing behind a leader, nothing it
    /// reads had changed (a cost measure; the result is the same as computing it).
    pub slept: u64,
    /// Vehicle-ticks computed (driving vehicles, slept or not).
    pub driven: u64,
    /// Events dropped because the event buffer was full.
    pub events_dropped: u64,
    pub delivered: u64,
    pub cancelled: u64,
    pub refused: u64,
    pub removed_by_host: u64,
}

/// Section 3: everything the step leaves after a call. Borrowed from the step.
#[derive(Clone, Copy, Debug)]
pub struct StepOutput<'a> {
    pub now: SimTime,
    /// Section 3.1: per slot.
    pub vehicles: &'a [VehicleView],
    /// Section 3.2: per segment direction (`segment index * 2 + direction.index()`).
    pub segment_lists: OrderedLists<'a>,
    /// Section 3.2: per junction box (junction index).
    pub box_lists: OrderedLists<'a>,
    /// Section 14.5: per lot curve and direction (`lot_list_index`), front first.
    pub lot_lists: OrderedLists<'a>,
    /// Section 14.5: per building (index into `Network::buildings`), the trips waiting in its
    /// queue in the order they will be released (first released first). A building without
    /// a lot has an empty queue (its trips wait at the kerb, `VehicleState::WaitingAtOrigin`).
    pub building_queues: OrderedLists<'a>,
    /// Section 3.3.
    pub census: Census<'a>,
    /// Section 3.4 and 6.2: one per signalled junction, in the junctions' order in the
    /// network.
    pub signals: &'a [SignalView],
    /// Section 3.5: the events of the call (and of a road edit before it), in order.
    pub events: &'a [TimedEvent],
    /// Section 4.1: taken seats per seat group index.
    pub book: &'a [u32],
    pub stats: StepStats,
    /// Not in the contract (for cost breakdowns): wall-clock nanoseconds the call spent per
    /// phase of the step's own design, by name. Empty if the step does not measure.
    pub phase_ns: &'a [(&'static str, u64)],
}

/// Not host-facing: how a step was built (the bench reads it to label its numbers).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StepConfig {
    /// The fixed tick, simulated seconds.
    pub tick_s: f64,
    pub seed: u64,
    pub threads: usize,
    pub max_vehicles: usize,
}

/// Section 3.6, for tests only: sees the state at every tick boundary of a call.
/// `out` is built as at the end of a call that ended at this tick (`out.now` is the tick's
/// end and `out.stats.ticks` its index); `out.events` are the call's events so far.
pub trait TickObserver {
    fn tick(&mut self, out: &StepOutput<'_>);
}

// ---------------------------------------------------------------------------------------
// Section 5.3: switching off
// ---------------------------------------------------------------------------------------

/// A vehicle as the host's own per-vehicle record would hold it at a frame boundary.
// OPEN (contract 9.3): which fields survive a switch-off in the middle of a turn, a lane
// change or a lot. This is the step's proposal.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VehicleRecord {
    pub trip: TripSpec,
    pub state: VehicleState,
    pub place: Place,
    pub speed_m_s: f32,
    pub seat: Option<SeatGroupId>,
}

// ---------------------------------------------------------------------------------------
// Section 4: the calls
// ---------------------------------------------------------------------------------------

/// The host's side of the calls in section 4 that need an answer.
pub trait Host {
    /// Section 4.2, first step of the hand-over: does `seat_group`'s building accept this
    /// vehicle now? It may refuse. `now` is the tick's time.
    fn accepts(&mut self, now: SimTime, trip: TripId, seat_group: SeatGroupId) -> bool;
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StepError {
    /// All vehicle slots are taken (fixed memory, section 5.2).
    Full,
    /// An id the current network does not know.
    UnknownId,
    /// The input queue is full.
    QueueFull,
    /// A host call is out of order (e.g. times going backwards).
    BadInput,
}

/// The one interface: the step as the host drives it.
///
/// Section 5 (hard limits): builds for `i686-pc-windows-msvc`; no heap allocation in
/// `step`, `add_trip`, `remove_trip`, `set_free_seats` and the signal calls in steady state
/// (`rebuild` and `import_records` may allocate); deterministic for a seed and independent
/// of the number of threads.
///
/// The host's own inputs (trips, removals, seats) carry the simulated time `at` at which the
/// host made them. The step applies such an input at the first tick that starts at or after
/// `at` (at once if `at` is past), so the state at every tick boundary does not depend on
/// how the host's frames fall. Requests from other systems to the signals (sections 6.3,
/// 6.4) carry no time: they are read once per frame and count as arriving at the first
/// tick of the next call (section 6.2).
// OPEN: the contract has no time on the host's inputs. Without it an input lands on
// whichever tick follows the frame, and section 8.1's bit-identical tick state cannot hold
// across frame rates for any day with trips.
pub trait TrafficStep {
    /// Section 4.5: (re)build from a network. The first call builds; later calls are road
    /// edits between two calls.
    fn rebuild(&mut self, network: &Network);

    /// Section 2.3: a new trip. Returns the slot whose record will describe it.
    fn add_trip(&mut self, at: SimTime, trip: &TripSpec) -> Result<VehicleSlot, StepError>;

    /// Sections 4.3 and 4.4: the host removes a trip. A live trip ends at `at` (no event).
    /// An ended trip (delivered or cancelled) keeps its record readable until the host
    /// removes it; that removal frees the record at once. Removing a slot that holds no
    /// trip, or one out of range, is a no-op.
    fn remove_trip(&mut self, at: SimTime, slot: VehicleSlot) -> Result<(), StepError>;

    /// Section 2.3 / 4.1: the host changes a seat group's free seats.
    fn set_free_seats(&mut self, at: SimTime, seat_group: u32, free: u32) -> Result<(), StepError>;

    /// Section 6.3: set request flags (any of DEMAND, PED_CALL, PREEMPT) on a group.
    /// `junction` is a junction index in the network.
    fn signal_request(
        &mut self,
        junction: u32,
        group: u8,
        flags: RequestFlags,
    ) -> Result<(), StepError>;

    /// Section 6.4: a client sets a group's timer to zero ("end this now").
    fn signal_end_now(&mut self, junction: u32, group: u8) -> Result<(), StepError>;

    /// Section 6.3: the rail system sets or releases the box hold.
    fn set_box_hold(&mut self, junction: u32, hold: bool) -> Result<(), StepError>;

    /// Section 2.4: advance by the frame's simulated delta. Calls `host.accepts` for
    /// hand-overs; leaves everything in [`TrafficStep::output`].
    fn step(&mut self, delta: SimDuration, host: &mut dyn Host);

    /// Section 3.6, for tests: `step`, showing `observer` the state at every tick boundary
    /// of the call. The default shows the frame end only.
    fn step_observed(
        &mut self,
        delta: SimDuration,
        host: &mut dyn Host,
        observer: &mut dyn TickObserver,
    ) {
        self.step(delta, host);
        observer.tick(&self.output());
    }

    /// Not host-facing: how the step was built.
    fn config(&self) -> StepConfig;

    /// Section 3: what the last call left.
    fn output(&self) -> StepOutput<'_>;

    /// Section 5.3: the state as host records, at a frame boundary.
    fn export_records(&self, out: &mut Vec<VehicleRecord>);

    /// Section 5.3: take over from host records at a frame boundary. Records that cannot
    /// be placed wait at their origin.
    fn import_records(&mut self, records: &[VehicleRecord]) -> Result<(), StepError>;
}
