//! The rules ("each traffic rule is a small function with its parameters in one
//! table; a rule does not reach into another rule's state").
//!
//! Each rule is a trait with a small read-only input and, where it keeps state, a state
//! record the step owns and only that rule writes. The step calls the rules; the rules do
//! not call each other. All times are simulated seconds (CONTRACT.md 2.5), all lengths metres.
//!
//! | rule | trait | input | state it writes |
//! |---|---|---|---|
//! | following | [`FollowingLaw`] | [`FollowInput`] | none |
//! | signal timing | [`SignalController`] | [`SignalInputs`] | [`SignalState`] |
//! | route cost and route | [`RoutePlanner`] | [`RoadGraph`], [`LiveView`], [`PlanSource`] | [`CostTable`], [`PlanScratch`] |
//! | destination choice and the seat | [`DestinationChooser`] | [`ChooseQuery`], [`SeatView`] | the book, through `take_seat` only |
//! | re-route on a jam | [`RerouteRule`] | [`RerouteInput`] | none |
//! | the turn at a junction | [`TurnChoice`] | [`TurnQuery`] | none (the vehicle's committed turn is the step's) |
//!
//! Lane change and right of way are the step's own (`crate::junction`, `crate::lanes`).
//!
//! Threads: `FollowingLaw::next_speed`, `RoutePlanner::search/arrival/path`,
//! `DestinationChooser::choose` and `RerouteRule::wants_reroute` run in the parallel compute
//! phase and must be pure functions of their inputs (and of the scratch they are given,
//! which they must fully reset). Everything taking `&mut` of shared state runs in the
//! serial commit.

use traffic_contract::{Light, RequestFlags};

pub mod actuated;
pub mod cross;
pub mod destination;
pub mod following;
pub mod lane_use;
pub mod lot;
pub mod pressure;
pub mod recorded;
pub mod reroute;
pub mod route;
pub mod route_table;
pub mod route_target;
pub mod signal_core;
pub mod standin;
#[cfg(test)]
pub(crate) mod test_alloc;
pub mod turn;

/// "No index": a missing node, edge, seat group, vehicle.
pub const NONE: u32 = u32::MAX;

// =======================================================================================
// Following (CONTRACT.md 8.1, 8.3)
// =======================================================================================

/// What a following law may see of one vehicle in one tick.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FollowInput {
    /// The tick, seconds.
    pub tick_s: f32,
    /// Own speed now.
    pub v: f32,
    /// The speed it may drive here (top speed, curve, the slower lane ahead), already
    /// including the driver's own factor.
    pub v_desired: f32,
    /// Own type: acceleration and braking (positive numbers).
    pub accel: f32,
    pub braking: f32,
    /// Distance from own front to the obstacle ahead (the leader's rear, or a stop line);
    /// `f32::INFINITY` if none within the horizon.
    pub gap: f32,
    /// The obstacle's speed (0 for a stop line).
    pub v_lead: f32,
    /// The leader's braking (positive), for laws that assume what the leader can do.
    pub lead_braking: f32,
}

/// A car-following law: the speed at the end of the tick.
///
/// The step bounds what the law returns: acceleration by `accel`, braking by `braking`,
/// and travel by what the leader can guarantee under its own braking (the safety cap in
/// `crate::follow`). A law therefore cannot make vehicles overlap; it decides only how
/// they drive inside the safe set.
// Second law (8.3, the follower rule) will need the leader's position a fixed time
// earlier: that is an interface change (a short position history per vehicle).
pub trait FollowingLaw: Sync + Send + core::fmt::Debug {
    fn next_speed(&self, input: &FollowInput) -> f32;
    /// CONTRACT 24.1 (`StepParams::free_accel`): the speed the law asks for because of the
    /// obstacle alone, without its own free-road reduction (with no obstacle, `v + accel·τ`).
    /// The step takes the smaller of this and the host's free gain
    /// ([`following::free_speed`]). By default the whole law.
    fn obstacle_speed(&self, input: &FollowInput) -> f32 {
        self.next_speed(input)
    }
}

// =======================================================================================
// Signals (CONTRACT.md 6)
// =======================================================================================

/// Where a signalled junction is in its cycle.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum SignalPhase {
    /// Group `0` or `1` is green.
    #[default]
    Green0,
    Green1,
    /// Group `0` or `1` is yellow.
    Yellow0,
    Yellow1,
    /// Both red; the next group to turn green is `next`.
    AllRed {
        next: u8,
    },
}

/// The state of one signalled junction. The step owns it; only the controller writes it.
/// Section 6.2: vehicles and other readers see `lights` and `timers` as the controller left
/// them in the previous update.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SignalState {
    pub phase: SignalPhase,
    /// Seconds since `phase` began.
    pub in_phase_s: f32,
    pub lights: [Light; 2],
    /// Section 6.2: the countdown per group, seconds left in its light.
    pub timers: [f32; 2],
    /// Requests the controller has seen and keeps until it serves them (section 6.3).
    pub latched: [RequestFlags; 2],
    /// Seconds since a vehicle was last present on an approach of the group.
    pub since_presence_s: [f32; 2],
    /// The controller's own numbers (e.g. a pressure integral). Free for its use.
    pub aux: [f32; 4],
}

/// What a controller sees in one update.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SignalInputs {
    /// Seconds since the last update (the tick).
    pub dt_s: f32,
    /// Flags set since the last update: by vehicles of the step (DEMAND from a vehicle
    /// waiting or approaching on red) and by host clients. The step clears them after the
    /// update: the controller has seen them and must latch what it needs.
    pub requests: [RequestFlags; 2],
    /// Section 6.4: a client set the group's timer to zero since the last update.
    pub end_now: [bool; 2],
    /// Section 6.3: the box hold. The controller must respect it: while it is set no group
    /// may be green or turn green.
    pub box_hold: bool,
    /// A vehicle is approaching an approach of the group within detection distance.
    pub presence: [bool; 2],
    /// Vehicles standing (waiting) on the group's approaches.
    pub queue: [u16; 2],
    /// Vehicles standing on the lanes the group's movements feed (for pressure: a group's
    /// claim is the queue it would release minus the queue it would feed, CONTRACT.md 8.3).
    pub feed: [u16; 2],
    /// The junction's recorded timing per group (the dataset's `signal_groups`, CONTRACT 6.1,
    /// 25.2), green and yellow, s; `None` where the record has none. Information only: a
    /// controller may ignore it ([`recorded::Recorded`] runs it).
    pub recorded_green_s: [Option<f32>; 2],
    pub recorded_yellow_s: [Option<f32>; 2],
    /// Capacity-aware dischargeable pressure per group (zero when downstream is blocked).
    pub pressure: [f32; 2],
    /// Whether `pressure` was populated by the step (false in synthetic unit tests).
    pub pressure_valid: bool,
    /// Whether the intersection box has zero vehicles or active grants inside it (enables 0 s all-red).
    pub box_empty: bool,
}

/// A signal controller (section 6). Must keep: at most one group green; a yellow between
/// two greens; both red while `box_hold`.
pub trait SignalController: Sync + Send + core::fmt::Debug {
    /// Section 6.5: a road rebuild resets the junction: one group green with a full timer,
    /// the other red, no requests.
    fn reset(&self, state: &mut SignalState);
    /// Runs once per tick, after the vehicles (CONTRACT 0.2, 6.2: the controller's own clock
    /// is the step's ticks; what other systems read is published once per frame). Vehicles
    /// read the state the previous tick left.
    fn update(&self, state: &mut SignalState, input: &SignalInputs);
    /// The controller's name for the step's record
    /// ([`traffic_contract::embedded::StepRecord`]).
    fn name(&self) -> &'static str {
        "custom"
    }
    /// Its one timing for every junction, if it has one (for the step's record).
    fn timing(&self) -> Option<signal_core::SignalTiming> {
        None
    }
}

// =======================================================================================
// Routes (CONTRACT.md 8.1: routes by travel times the step measures itself)
// =======================================================================================

/// The road graph as a planner sees it. Nodes are segment directions
/// (`segment index * 2 + direction`); a node with 0 lanes does not exist. Edges are the
/// movements between two nodes through a junction (all lanes together), stored by
/// `from` node: the edges of node `n` are `edge_offsets[n] .. edge_offsets[n + 1]`.
#[derive(Clone, Copy, Debug)]
pub struct RoadGraph<'a> {
    pub node_length_m: &'a [f32],
    /// Lanes of the node; 0 = the node does not exist.
    pub node_lanes: &'a [u8],
    /// The speed a vehicle may reach on the node when free (CONTRACT.md 9.7: until road
    /// types carry a free speed, a typical top speed).
    pub node_free_speed: &'a [f32],
    pub edge_offsets: &'a [u32],
    pub edge_from: &'a [u32],
    pub edge_to: &'a [u32],
    /// Junction index the edge goes through.
    pub edge_junction: &'a [u32],
    /// Length of the (shortest) turning curve of the edge.
    pub edge_box_length_m: &'a [f32],
    /// The edges arriving at a node: `in_edges[in_offsets[n] .. in_offsets[n + 1]]`.
    pub in_offsets: &'a [u32],
    pub in_edges: &'a [u32],
    /// CONTRACT 26.4: per node, the bit of its road type (0: closed to every vehicle). Empty:
    /// every node admits every mask.
    pub node_bit: &'a [u64],
    /// v1.0: per node closed to every vehicle (`node_lanes` 0), the lanes it has all the same,
    /// for a vehicle that is on such a road to leave it by (0: an open node). Empty: none.
    pub closed_lanes: &'a [u8],
}

/// v1.0: what a route pays, s, for each road closed to the trip's road types that it goes on
/// over, and for each closed to every vehicle: more than any route of a day (as
/// `RouteParams::turn_back_penalty_s`), so a vehicle on a closed road leaves it over the
/// fewest closed roads there are, over those no vehicle belongs on last.
pub const CLOSED_HOP_S: [f32; 2] = [100_000.0, 800_000.0];

impl RoadGraph<'_> {
    /// v1.0: whether node `n` is open to a route under `mask`: there, not closed to vehicles
    /// (CONTRACT 26.1) and of a road type the mask has (26.4).
    #[inline]
    pub fn open(&self, n: usize, mask: u64) -> bool {
        self.node_lanes[n] != 0 && self.admits(n, mask)
    }

    /// v1.0: whether a vehicle can be on node `n` at all, closed or not.
    #[inline]
    pub fn exists(&self, n: usize) -> bool {
        self.node_lanes[n] != 0 || self.closed_lanes.get(n).is_some_and(|&l| l != 0)
    }

    /// v1.0: what a route under `mask` pays for entering node `to`, s, from a node that is open
    /// to it or not (`from_open`); `None`: it may not. **No route goes from an open road onto a
    /// closed one.** From a closed road, where the host has put the vehicle, it goes on over
    /// closed roads to an open one, at [`CLOSED_HOP_S`] each.
    #[inline]
    pub fn entry_s(&self, from_open: bool, to: usize, mask: u64) -> Option<f32> {
        if self.open(to, mask) {
            Some(0.0)
        } else if from_open || !self.exists(to) {
            None
        } else {
            Some(CLOSED_HOP_S[usize::from(self.node_lanes[to] == 0)])
        }
    }

    /// Whether a route under `mask` may enter node `n` (CONTRACT 26.4).
    #[inline]
    pub fn admits(&self, n: usize, mask: u64) -> bool {
        self.node_bit.get(n).is_none_or(|&b| b & mask != 0)
    }

    pub fn node_count(&self) -> usize {
        self.node_length_m.len()
    }
    pub fn edge_count(&self) -> usize {
        self.edge_to.len()
    }
    pub fn out_edges(&self, node: u32) -> core::ops::Range<usize> {
        self.edge_offsets[node as usize] as usize..self.edge_offsets[node as usize + 1] as usize
    }
    pub fn in_edge_list(&self, node: u32) -> &[u32] {
        &self.in_edges
            [self.in_offsets[node as usize] as usize..self.in_offsets[node as usize + 1] as usize]
    }
}

/// The planner's cost numbers. The step owns the table (sized at rebuild: one entry per
/// edge, one per node, `aux` free); only the planner writes it, in the serial commit.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct CostTable {
    /// Seconds from a vehicle's front crossing the stop line at the end of `edge_from`
    /// to its front crossing the stop line at the end of `edge_to`.
    pub edge_s: Vec<f32>,
    pub node_s: Vec<f32>,
    /// The planner's own numbers: at least one entry per edge. The step sizes `edge_s` and
    /// `node_s` at a rebuild; the planner sizes `aux` and `aux_idx` in `init_costs` (the
    /// only place it may allocate) and keeps them in step with `edge_s`.
    pub aux: Vec<f32>,
    /// The planner's own integers (e.g. which table a node's tables live in).
    pub aux_idx: Vec<u32>,
    /// The planner's long-run numbers per edge (its habit, CONTRACT 13), the same count
    /// per edge: edge `e` owns `habit[e * k..(e + 1) * k]`, `k = habit.len() / edges`. At a
    /// rebuild the step carries each edge's block over by edge identity (a new edge's
    /// block is NaN); the planner sizes it in `init_costs` and fills the NaN blocks.
    pub habit: Vec<f32>,
}

/// One measured traversal: a vehicle took `edge` and then drove `edge_to(edge)` to its stop
/// line, in `seconds` (from crossing one stop line to crossing the next).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Traversal {
    pub edge: u32,
    pub seconds: f32,
}

/// What the network looks like now, per node, for refreshing costs (e.g. a sealed jam
/// never produces a traversal, so its cost must come from here).
#[derive(Clone, Copy, Debug)]
pub struct LiveView<'a> {
    /// Vehicles on the node.
    pub vehicles: &'a [u16],
    /// Vehicles standing on the node.
    pub standing: &'a [u16],
    /// The longest time a vehicle now on the node has been on it, seconds.
    pub oldest_s: &'a [f32],
    /// Vehicles (on the network or waiting at their origin) whose seat lies on the node:
    /// the demand for a table toward it.
    pub target_demand: &'a [u16],
}

/// Where a search starts: a vehicle on `node` at `offset_m` from its start, `cost_s` from
/// now. If `first_edges` is not empty the route must leave `node` by one of them (a vehicle
/// too near the stop line to change lane).
#[derive(Clone, Copy, Debug)]
pub struct PlanSource<'a> {
    pub node: u32,
    pub offset_m: f32,
    pub cost_s: f32,
    pub first_edges: &'a [u32],
    /// CONTRACT 26.4: the road types this job's route may use, as bits of
    /// `RoadGraph::node_bit` (`u64::MAX`: every type the graph sees). The source node itself
    /// is never checked: the vehicle is on it.
    pub mask: u64,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct HeapItem {
    pub cost: f32,
    pub node: u32,
}

/// Working memory of one plan job, one per worker thread, sized at rebuild. A planner may
/// use the fields as it likes but must not rely on what a previous job left.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PlanScratch {
    /// Per node.
    pub cost: Vec<f32>,
    /// Per node.
    pub parent_edge: Vec<u32>,
    /// Per node.
    pub stamp: Vec<u32>,
    pub generation: u32,
    /// Capacity: edges + nodes + 1 (no growth during a search).
    pub heap: Vec<HeapItem>,
    /// Track 2f: the resumable search's heap (`route::MeasuredTimes`), each item kept as its
    /// order key (`route::heap_key`: the cost's order, then the node), so a compare is one
    /// load. Capacity as `heap`.
    pub kheap: Vec<u64>,
    /// The source of the last search.
    pub source_node: u32,
    pub source_offset_m: f32,
    pub source_cost_s: f32,
    /// The source's `first_edges` of the last search (capacity 16, no growth): an arrival
    /// through an edge out of the source node must use one of them.
    pub source_first_edges: Vec<u32>,
    /// The planner's own: e.g. the target a targeted search runs toward now.
    pub target: u32,
    /// Work done in this job (heap pops plus relaxations), for measurement.
    pub work: u64,
    /// The steady cost (E19, 2026-12-08): the one node the caller will ask `arrival` and `path`
    /// for after this search (`None`: any node). A planner that searches the whole graph may
    /// stop once every node no costlier than it is settled: its label and its way are then
    /// final, the same bits as the whole search. Set by the caller for one search; the
    /// search takes it.
    pub stop_at: Option<u32>,
    /// CONTRACT 23.38: a second node the caller will ask for with `stop_at` (`NONE`: none):
    /// the search then stops only once both are settled. Set and taken with `stop_at`.
    pub stop_also: u32,
    /// The planner's own: a search that `arrival` and `path` resume (see [`Resume`]).
    pub resume: Resume,
    /// Track 2f: set by the step only while its plan jobs run (the cost table cannot change
    /// then): a planner may keep the search this scratch holds for a job whose source is the
    /// same (see `route::MeasuredTimes::search`). False everywhere else.
    pub reuse: bool,
    /// Track 2f: the `generation` of the search a planner may keep (0: none). Any other
    /// search moves `generation` on, so it no longer matches.
    pub keyed_gen: u32,
}

/// A search left part-way, resumed by `arrival` and `path` until the node they ask for is
/// settled (`route::MeasuredTimes`). Its pops are a prefix of the whole search's, in the
/// same order, so every settled label and way has the whole search's bits.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Resume {
    /// The search can go on (its heap is not empty and it is under `max_settled`).
    pub active: bool,
    /// The next node to settle is the source's first (its out-edges are restricted).
    pub first: bool,
    /// Nodes settled so far.
    pub settled: u32,
    /// The source's road types (`PlanSource::mask`).
    pub mask: u64,
    /// The source's own cost (`PlanSource::cost_s`), for the horizon.
    pub cost_s: f32,
}

impl PlanScratch {
    pub fn new(nodes: usize, edges: usize) -> Self {
        Self {
            cost: vec![f32::INFINITY; nodes],
            parent_edge: vec![NONE; nodes],
            stamp: vec![0; nodes],
            generation: 0,
            heap: Vec::with_capacity(edges + nodes + 1),
            kheap: Vec::with_capacity(edges + nodes + 1),
            source_node: NONE,
            source_offset_m: 0.0,
            source_cost_s: 0.0,
            source_first_edges: Vec::with_capacity(16),
            target: NONE,
            work: 0,
            stop_at: None,
            stop_also: NONE,
            resume: Resume::default(),
            reuse: false,
            keyed_gen: 0,
        }
    }
}

/// Working memory of one part of the planner's background work (e.g. a table being
/// rebuilt), kept across ticks. The step keeps `RoutePlanner::refresh_parts` of them, sized
/// at rebuild by `RoutePlanner::refresh_scratch`, and gives part `p` always the same one,
/// whatever the number of threads.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct RefreshScratch {
    /// Per node.
    pub values: Vec<f32>,
    /// Per node.
    pub stamp: Vec<u32>,
    pub generation: u32,
    /// Capacity: edges + nodes + 1.
    pub heap: Vec<HeapItem>,
    /// The planner's own: what this part is building (`NONE`: nothing).
    pub task: u32,
    /// The planner's own: the build is complete and waits for `refresh_commit`.
    pub finished: bool,
    /// Work done in the last call (heap pops plus relaxations), for measurement.
    pub work: u64,
}

impl RefreshScratch {
    pub fn new(nodes: usize, edges: usize) -> Self {
        Self {
            values: vec![f32::INFINITY; nodes],
            stamp: vec![0; nodes],
            generation: 0,
            heap: Vec::with_capacity(edges + nodes + 1),
            task: NONE,
            finished: false,
            work: 0,
        }
    }
}

/// Route cost and route search.
pub trait RoutePlanner: Sync + Send + core::fmt::Debug {
    /// At rebuild: fill the table for a new graph. The step has sized it (one `edge_s` per
    /// edge, one `node_s` per node) and carried the previous numbers over by edge and node
    /// identity; entries that are new hold NaN and the planner must fill them.
    fn init_costs(&self, graph: &RoadGraph, table: &mut CostTable);
    /// Serial: a measured traversal.
    fn record(&self, graph: &RoadGraph, table: &mut CostTable, sample: Traversal);
    /// Serial, once per tick: fold in what the network looks like now.
    fn refresh(&self, graph: &RoadGraph, live: &LiveView, table: &mut CostTable, dt_s: f32);
    /// CONTRACT 26.4: whether the search keeps to `PlanSource::mask` (the road types of the
    /// trip's destination ids). A planner that does not may not be used with sets on
    /// (`Core::sets_unapplied`).
    fn applies_sets(&self) -> bool {
        false
    }
    /// Parallel: start a job from `source` (reset the scratch). A planner may search the
    /// whole graph here and answer `arrival` and `path` from its labels, or search nothing
    /// yet and search toward each target `arrival` asks for.
    fn search(
        &self,
        graph: &RoadGraph,
        table: &CostTable,
        scratch: &mut PlanScratch,
        source: &PlanSource,
    );
    /// Seconds from now to reach `offset_m` on `node` (a curb), `f32::INFINITY` if not
    /// reachable. A point on the source node behind the source needs a loop. May search.
    fn arrival(
        &self,
        graph: &RoadGraph,
        table: &CostTable,
        scratch: &mut PlanScratch,
        node: u32,
        offset_m: f32,
    ) -> f32;
    /// Speed C: whether `arrival` at `node` is known now, with no more search (its labels
    /// final). Default: always (a planner that answers every arrival at once).
    fn arrival_known(
        &self,
        _graph: &RoadGraph,
        _table: &CostTable,
        _scratch: &PlanScratch,
        _node: u32,
    ) -> bool {
        true
    }
    /// Speed C: searches a step further, so that more arrivals are known and the bounds of the
    /// others rise. False if it cannot (the search has ended, or the planner does not resume
    /// one). Default: false.
    fn advance(&self, _graph: &RoadGraph, _table: &CostTable, _scratch: &mut PlanScratch) -> bool {
        false
    }
    /// A lower bound of `arrival` without searching, so a chooser can leave out targets
    /// that cannot win. `f32::INFINITY` only if `arrival` is too. Default: the source's
    /// own cost (always valid, prunes nothing).
    fn arrival_bound(
        &self,
        _graph: &RoadGraph,
        _table: &CostTable,
        scratch: &PlanScratch,
        _node: u32,
        _offset_m: f32,
    ) -> f32 {
        scratch.source_cost_s
    }
    /// The nodes from the source node (first) to `node` (last) for the arrival above,
    /// written to `out`. Returns how many were written; if the route is longer than `out`,
    /// writes its first `out.len()` nodes and returns `out.len()` (the step plans again
    /// when it gets there). 0 if not reachable. May search.
    fn path(
        &self,
        graph: &RoadGraph,
        table: &CostTable,
        scratch: &mut PlanScratch,
        node: u32,
        offset_m: f32,
        out: &mut [u32],
    ) -> usize;

    /// How many parts of background work the planner runs per tick (a constant of its
    /// parameters, never of the threads). Default: none.
    fn refresh_parts(&self) -> usize {
        0
    }
    /// Parallel, once per tick, part `part` of `refresh_parts()`: bounded work that may
    /// read the table and write only its own scratch (e.g. one table's rebuild, resumed
    /// where the last tick left it).
    fn refresh_part(
        &self,
        _graph: &RoadGraph,
        _table: &CostTable,
        _scratch: &mut RefreshScratch,
        _part: usize,
        _dt_s: f32,
    ) {
    }
    /// Serial, once per tick, after `refresh`: fold the finished parts into the table and
    /// give the parts their next task.
    fn refresh_commit(
        &self,
        _graph: &RoadGraph,
        _live: &LiveView,
        _table: &mut CostTable,
        _parts: &mut [RefreshScratch],
    ) {
    }
    /// The time to go from `node`'s stop line through each of its out-edges (in
    /// `graph.out_edges(node)` order, written to `out[k]`) to `offset_m` on `target`;
    /// `f32::INFINITY` for a turn that cannot reach it. A handful of reads. False (and `out`
    /// untouched) if the planner keeps no table toward `target`: the vehicle keeps its route.
    fn turn_times(
        &self,
        _graph: &RoadGraph,
        _table: &CostTable,
        _node: u32,
        _target: u32,
        _offset_m: f32,
        _out: &mut [f32],
    ) -> bool {
        false
    }
    /// The route after taking edge `first`: `edge_to(first)`, then the best next node at
    /// every junction, to `target`, written to `out`. Returns the count (`out.len()` if
    /// cut); 0 if the planner keeps no table toward `target`.
    fn table_route(
        &self,
        _graph: &RoadGraph,
        _table: &CostTable,
        _first: u32,
        _target: u32,
        _offset_m: f32,
        _out: &mut [u32],
    ) -> usize {
        0
    }
}

/// What a chooser may ask of the planner for one job: a cheap lower bound, and the
/// arrival itself (which may search).
pub trait Arrivals {
    fn bound(&self, node: u32, offset_m: f32) -> f32;
    fn arrival(&mut self, node: u32, offset_m: f32) -> f32;
    /// Speed C: whether `arrival(node, _)` is known now without more search. Default: always.
    fn known(&self, _node: u32) -> bool {
        true
    }
    /// Speed C: search a step further; false if nothing more can be searched. Default: false.
    fn advance(&mut self) -> bool {
        false
    }
}

/// [`Arrivals`] from a planner and its job's scratch.
pub struct PlanArrivals<'a, 'g> {
    pub planner: &'a dyn RoutePlanner,
    pub graph: &'a RoadGraph<'g>,
    pub table: &'a CostTable,
    pub scratch: &'a mut PlanScratch,
}

impl Arrivals for PlanArrivals<'_, '_> {
    fn bound(&self, node: u32, offset_m: f32) -> f32 {
        self.planner
            .arrival_bound(self.graph, self.table, self.scratch, node, offset_m)
    }
    fn arrival(&mut self, node: u32, offset_m: f32) -> f32 {
        self.planner
            .arrival(self.graph, self.table, self.scratch, node, offset_m)
    }
    fn known(&self, node: u32) -> bool {
        self.planner
            .arrival_known(self.graph, self.table, self.scratch, node)
    }
    fn advance(&mut self) -> bool {
        self.planner.advance(self.graph, self.table, self.scratch)
    }
}

/// [`Arrivals`] from two functions (tests, simple callers).
pub struct FnArrivals<B: Fn(u32, f32) -> f32, A: FnMut(u32, f32) -> f32> {
    pub bound: B,
    pub arrival: A,
}

impl<B: Fn(u32, f32) -> f32, A: FnMut(u32, f32) -> f32> Arrivals for FnArrivals<B, A> {
    fn bound(&self, node: u32, offset_m: f32) -> f32 {
        (self.bound)(node, offset_m)
    }
    fn arrival(&mut self, node: u32, offset_m: f32) -> f32 {
        (self.arrival)(node, offset_m)
    }
}

// =======================================================================================
// Destination choice and the seat (CONTRACT.md 2.3, 4.1)
// =======================================================================================

/// The destinations and the book, read-only.
#[derive(Clone, Copy, Debug)]
pub struct SeatView<'a> {
    /// Destination index -> its seat groups: `dest_groups[dest_offsets[d] .. dest_offsets[d + 1]]`.
    pub dest_offsets: &'a [u32],
    pub dest_groups: &'a [u32],
    /// Per seat group: the node and offset of its curb (`NONE` node: not on the network).
    pub group_node: &'a [u32],
    pub group_offset_m: &'a [f32],
    /// Per seat group reached from either direction (CONTRACT 15.5): the node and offset
    /// on the other side (`NONE` node, or empty: one side only).
    pub group_node2: &'a [u32],
    pub group_offset2_m: &'a [f32],
    /// Per seat group: its building's index (empty: not known).
    pub group_building: &'a [u32],
    /// Per seat group: seats taken in the book, and the host's free seats.
    pub taken: &'a [u32],
    pub free: &'a [u32],
    /// CONTRACT 22.14 (K17): per seat group, the crossing its other side is reached by
    /// (`NONE`, or empty: none), and per crossing its price now, seconds (added to an arrival
    /// on that side).
    pub group_cross: &'a [u32],
    pub cross_price_s: &'a [f32],
    /// K18: per seat group, the turn back its far side is reached by (`NONE`, or empty:
    /// none), and per seat group that turn's price now, seconds (added to an arrival at the
    /// far direction's stop line).
    pub group_turn: &'a [u32],
    pub turn_price_s: &'a [f32],
    /// This trip gave a crossing up (17.3's bound, or not in the innermost lane): a seat
    /// group's crossed side is closed to it.
    pub no_cross: bool,
    /// Node whose K18 turn-back edge is skipped for this job (e.g. by `ring_skips`), or `NONE`:
    /// seat groups whose far side is this node via `group_turn` cannot use side 1.
    pub no_turn_at: u32,
}

impl SeatView<'_> {
    /// The places a seat group is reached at: its own side, and the other side where
    /// allowed (`NONE` node: none).
    pub fn sides(&self, g: u32) -> [(u32, f32); 2] {
        let gi = g as usize;
        let crossed = self.group_cross.get(gi).copied().unwrap_or(NONE) != NONE;
        let turn_blocked = self.no_turn_at != NONE
            && self.group_turn.get(gi).copied().unwrap_or(NONE) != NONE
            && self.group_node2.get(gi).copied().unwrap_or(NONE) == self.no_turn_at;
        [
            (self.group_node[gi], self.group_offset_m[gi]),
            if (crossed && self.no_cross) || turn_blocked {
                (NONE, 0.0)
            } else {
                (
                    self.group_node2.get(gi).copied().unwrap_or(NONE),
                    self.group_offset2_m.get(gi).copied().unwrap_or(0.0),
                )
            },
        ]
    }

    /// CONTRACT 22.14 (K17): what reaching side `side` of seat group `g` costs beyond the
    /// arrival at its place: the crossing's price on a crossed side, else 0.
    pub fn side_extra_s(&self, g: u32, side: usize) -> f32 {
        if side == 0 {
            return 0.0;
        }
        match self.group_cross.get(g as usize).copied() {
            Some(c) if c != NONE => self.cross_price_s.get(c as usize).copied().unwrap_or(0.0),
            _ => match self.group_turn.get(g as usize).copied() {
                Some(e) if e != NONE => self.turn_price_s.get(g as usize).copied().unwrap_or(0.0),
                _ => 0.0,
            },
        }
    }

    pub fn groups_of(&self, dest: u32) -> &[u32] {
        &self.dest_groups[self.dest_offsets[dest as usize] as usize
            ..self.dest_offsets[dest as usize + 1] as usize]
    }
}

#[derive(Clone, Copy, Debug)]
pub struct ChooseQuery<'a> {
    /// The trip's candidates as destination indices, most preferred first (`NONE` for an
    /// id the network does not know).
    pub candidates: &'a [u32],
    /// A seat group to leave out (one that just refused the vehicle), or `NONE`.
    pub exclude: u32,
    /// The seat group the vehicle holds now, or `NONE`. Its seat counts as free for it.
    pub held: u32,
    /// The trip's origin building index, or `NONE`.
    pub origin: u32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Choice {
    Seat {
        group: u32,
        arrival_s: f32,
    },
    /// Some candidate is reachable but none has a free seat now.
    NoFreeSeat,
    /// No candidate is reachable.
    Unreachable,
}

/// Destination choice over the ordered candidates, and the seat taken when the vehicle
/// commits (CONTRACT.md 8.1).
pub trait DestinationChooser: Sync + Send + core::fmt::Debug {
    /// Parallel: choose. `arrivals` answers for this vehicle's job (seconds,
    /// `f32::INFINITY` if unreachable); its `bound` lets the chooser skip seat groups that
    /// cannot win without searching toward them.
    fn choose(&self, query: &ChooseQuery, seats: &SeatView, arrivals: &mut dyn Arrivals) -> Choice;
    /// Serial, the commit: take a seat in `group` if the book allows (section 4.1: the
    /// count of taken seats must not exceed the free seats). True if taken.
    fn take_seat(&self, taken: &mut u32, free: u32) -> bool {
        if *taken < free {
            *taken += 1;
            true
        } else {
            false
        }
    }
}

// =======================================================================================
// Re-route on a jam (CONTRACT.md 8.2)
// =======================================================================================

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RerouteInput {
    /// Seconds the vehicle has stood (speed below the standing threshold) without a break.
    pub standing_s: f32,
    /// Seconds since its route was last planned.
    pub since_plan_s: f32,
    /// Seconds it has been on its current node.
    pub on_node_s: f32,
    /// The planner's current cost of the node it is on (seconds), for comparison.
    pub node_cost_s: f32,
    /// True if it holds a grant through the junction ahead (it can no longer turn off).
    pub committed: bool,
}

/// When a vehicle should plan again (section 8.2: vehicles are re-routed where a route exists).
pub trait RerouteRule: Sync + Send + core::fmt::Debug {
    fn wants_reroute(&self, input: &RerouteInput) -> bool;
}

// =======================================================================================
// The turn at a junction (CONTRACT.md 8.1: routes by measured times; the choice
// among the permitted turns)
// =======================================================================================

/// One permitted turn and its time to go: the turn's own measured time plus the table's
/// time beyond it, seconds (`f32::INFINITY`: it cannot reach the target).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TurnOption {
    pub edge: u32,
    pub time_s: f32,
}

/// What a turn choice may see of one vehicle at one junction.
#[derive(Clone, Copy, Debug)]
pub struct TurnQuery<'a> {
    /// The permitted turns out of the node, with their times to go.
    pub options: &'a [TurnOption],
    /// Index in `options` of the turn the vehicle is committed to now (`NONE`: none).
    pub committed: u32,
    /// Index in `options` of the turn back onto the segment it has just left (`NONE`).
    pub back: u32,
    /// Seconds since its last change of mind on this trip (`f32::INFINITY`: none yet).
    pub since_change_s: f32,
    /// The committed turn's time to go when the vehicle committed to it at this junction
    /// (`f32::INFINITY`: it reaches the junction's decision now, nothing seen yet).
    pub committed_seen_s: f32,
    /// A hash of the seed and the trip, fixed for the trip: a rule draws its per-vehicle
    /// numbers from it.
    pub trip_hash: u64,
}

/// When the step asks a turn choice. A vehicle is always asked at a new frontier junction
/// (the first ahead it holds no grant for: about when it enters a segment).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TurnTiming {
    /// Ask again this often while the frontier stays the same and the vehicle can still
    /// change lanes for another turn, seconds (`f32::INFINITY`: never).
    pub reconsider_s: f32,
    /// Ask the first vehicle standing at a stop line (no grant yet), at most once per this
    /// many seconds, among the turns its lane permits (`f32::INFINITY`: never).
    pub stop_look_s: f32,
}

impl Default for TurnTiming {
    fn default() -> Self {
        Self {
            reconsider_s: 16.0,
            stop_look_s: f32::INFINITY,
        }
    }
}

/// The choice among the permitted turns at a junction. Pure: the step keeps what the
/// vehicle committed to and when it last changed its mind.
pub trait TurnChoice: Sync + Send + core::fmt::Debug {
    /// Index in `query.options` of the turn to take; `query.committed` keeps the current
    /// one. `NONE` only if no option can reach the target.
    fn choose(&self, query: &TurnQuery) -> u32;
    /// When the step asks.
    fn timing(&self) -> TurnTiming {
        TurnTiming::default()
    }
}

/// The set of rules a step runs with. Chosen at construction.
pub struct Rules {
    pub following: Box<dyn FollowingLaw>,
    pub signals: Box<dyn SignalController>,
    pub planner: Box<dyn RoutePlanner>,
    pub chooser: Box<dyn DestinationChooser>,
    pub reroute: Box<dyn RerouteRule>,
    pub turns: Box<dyn TurnChoice>,
}

/// Which signal controller [`Rules::lane3`] runs (CONTRACT.md 8.3, the second swap). The
/// default is the actuated controller with its own default timing, a maximum green of 180 s
/// (CONTRACT 25.1, [`actuated::MAX_GREEN_S`]): the one place the default signal rule lives.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum SignalKind {
    #[default]
    Actuated,
    Pressure,
    /// The recorded cycle per junction (CONTRACT 25.2): the host's own timing.
    Recorded,
}

impl Rules {
    /// Lane 3's rules: the chosen signal controller, routes by measured times, the choice
    /// by travel time and free seats, the re-route on a jam; the standard following law.
    pub fn lane3(signals: SignalKind) -> Self {
        Self {
            following: Box::new(following::Idm::default()),
            signals: match signals {
                SignalKind::Actuated => Box::new(actuated::Actuated::default()),
                SignalKind::Pressure => Box::new(pressure::Pressure::default()),
                SignalKind::Recorded => Box::new(recorded::Recorded::default()),
            },
            planner: Box::new(route::MeasuredTimes::default()),
            chooser: Box::new(destination::TimeAndSeats::default()),
            reroute: Box::new(reroute::JamReroute::default()),
            turns: Box::new(turn::Hysteresis::default()),
        }
    }

    /// Milestone 2a: lane 3's rules with the given planner and turn choice.
    pub fn lane3_with(
        signals: SignalKind,
        planner: Box<dyn RoutePlanner>,
        turns: Box<dyn TurnChoice>,
    ) -> Self {
        Self {
            planner,
            turns,
            ..Self::lane3(signals)
        }
    }

    /// Milestone 2a's choice: tables toward the busiest targets, landmarks on the current
    /// costs for the rest, the turn choice with per-trip hysteresis.
    pub fn lane3_tables(signals: SignalKind) -> Self {
        Self::lane3_with(
            signals,
            Box::new(route_table::Tabled::default()),
            // The default turn rule.
            Box::new(turn::Hysteresis::earlier_drawn()),
        )
    }

    /// The stand-ins until the real rules land (fixed-time signals, shortest-length routes,
    /// the first candidate with a free seat, a re-route after standing long) and the
    /// standard following law.
    pub fn standin() -> Self {
        Self {
            following: Box::new(following::Idm::default()),
            signals: Box::new(standin::FixedTime::default()),
            planner: Box::new(standin::ShortestLength),
            chooser: Box::new(standin::FirstWithSeat),
            reroute: Box::new(standin::StandTooLong::default()),
            turns: Box::new(turn::Hysteresis::default()),
        }
    }
}
