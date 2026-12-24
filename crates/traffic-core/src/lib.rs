//! The fixed-tick traffic step (CONTRACT.md 8.1).
//!
//! - [`net`]: the network as the step drives it (lanes, movements, conflicts, the graph).
//! - [`state`]: the flat arrays (vehicles, lane lists, box bookkeeping).
//! - [`rules`]: the rule interfaces and their implementations.
//! - [`follow`]: the compute phase of one vehicle (path, leader, law, safety cap, request,
//!   lane change).
//! - [`junction`]: right of way and the grants (the commit's junction part).
//! - `tick`: one tick (compute phase on the pool, then the serial commit).
//! - `output`: what a call leaves (poses, lists, census, signal views).
//! - `edit`: the road edit (section 4.5).
//!
//! Time: the host's deltas feed an integer accumulator of microseconds; the tick runs while
//! a whole tick is in it. The state at a tick boundary depends only on the inputs and their
//! times, never on how frames fall.

#[doc(hidden)]
pub mod audit;
pub mod classes;
mod follow;
pub mod host;
pub mod junction;
pub mod lanes;
mod math;
pub mod net;
pub mod pool;
pub mod rng;
pub mod rules;
pub mod state;

mod edit;
mod embedded;
mod output;
mod own_routes;
mod tick;

#[cfg(test)]
extern crate self as traffic_core;
#[cfg(test)]
mod audit_r2_tests;
#[cfg(test)]
mod audit_r4_tests;
#[cfg(test)]
mod cgt_tests;
#[cfg(test)]
mod plan_pace_tests;
#[cfg(test)]
mod rear_hold_tests;
#[cfg(test)]
mod road_type_tests;

pub use embedded::EmbStats;

use std::time::Instant;

use traffic_contract::{
    CancelReason, Event, Host, Network, Pose, RequestFlags, SeatGroupId, SimDuration, SimTime,
    StepConfig, StepError, StepOutput, StepStats, TickObserver, TimedEvent, TrafficStep, TripSpec,
    VehicleRecord, VehicleSlot, VehicleState, VehicleTypeId,
};

use net::{Net, NetParams};
use pool::Pool;
use rules::{CostTable, PlanScratch, RefreshScratch, Rules, SignalState, NONE};
use state::{
    flag, DriveKey, Lists, Next, Phase, PlanJob, RearUp, Request, Veh, REAR_UP_MAX, ROUTE_MAX,
};

/// Flow pack: the factor on a vehicle type's own acceleration while the flow pack runs
/// (`StepParams::flow_pack`). The dataset's types accelerate at 0.021-0.090 m/s² (semis and
/// streetcars 0.021-0.035, buses and box trucks 0.050-0.062, the common car 0.0625-0.0764,
/// the fast cars 0.0764-0.0902): 72 s from rest to 5 m/s for the common car, so a queue
/// leaving a red never reached its speed on most links and a signal's discharge was set by it.
/// A floor of 0.21 m/s² for every type drove a semi as fast as a car and every car of
/// the city at one figure, so a green's queue left in lockstep; a factor keeps the classes and
/// each car's own spread. 3x puts the common car near 0.21 (24 s to 5 m/s).
pub const FLOW_ACCEL_SCALE: f32 = 3.0;

/// The flow pack's factor stops at this acceleration (m/s²): a type above it keeps
/// its own, one below is raised by [`FLOW_ACCEL_SCALE`] to at most this (0.30, still below
/// the braking the step uses). The fastest dataset car (0.0902) drives at 0.2706.
pub const FLOW_ACCEL_CAP: f32 = 0.30;

/// The least acceleration, m/s², the step drives or measures a stopping envelope with (the
/// floor `follow` has always put on it): a type's figure below it, zero, negative or not finite
/// (NaN, infinite) reads as this.
pub const MIN_ACCEL: f32 = 1e-4;

/// A vehicle type's acceleration as the step reads it: `a_raw` itself when it is finite and at
/// least [`MIN_ACCEL`] (bit for bit: every dataset type), else [`MIN_ACCEL`]. A malformed
/// figure (`<= 0`, NaN, `+inf`) can then never make a speed, a stopping distance or an
/// envelope NaN, infinite or negative.
#[inline]
pub fn sane_accel(a_raw: f32) -> f32 {
    if a_raw.is_finite() && a_raw >= MIN_ACCEL {
        a_raw
    } else {
        MIN_ACCEL
    }
}

/// The acceleration, m/s², the step drives a vehicle of type acceleration `a_raw`
/// with: `a_raw` itself with the flow pack off (bit for bit), else `a_raw` times
/// [`FLOW_ACCEL_SCALE`] up to [`FLOW_ACCEL_CAP`], never below `a_raw` (a type already at or
/// above the cap keeps its own). Applied where the acceleration is read, never stored: the
/// vehicle's type (`TripSpec::vehicle`) stays as the host gave it, so a host that re-imports
/// or hands back the step's vehicle gets the same value again.
///
/// Either way the figure is read through [`sane_accel`] first: the result is always finite and
/// at least [`MIN_ACCEL`] (a malformed `a_raw` drives at that floor, never NaN, `+inf` or
/// negative), and a well-formed one is unchanged bit for bit.
#[inline]
pub fn flow_accel(flow_on: bool, a_raw: f32) -> f32 {
    let a = sane_accel(a_raw);
    if flow_on {
        (a * FLOW_ACCEL_SCALE).min(a.max(FLOW_ACCEL_CAP))
    } else {
        a
    }
}

/// Whether the host's vehicle type `b` is the one the step holds, `a` (the embedded mode's
/// keep and hand-back tests): field for field as `==` compares them, except that a figure NaN
/// in both is the same figure. The step stores the host's type unchanged (a malformed
/// acceleration included, read through [`sane_accel`]), so a vehicle given back with the type
/// it was given is the same vehicle; with `==` alone a NaN figure never equals itself and the
/// vehicle would be rebuilt at every frame.
#[inline]
pub fn same_vehicle_type(
    a: &traffic_contract::VehicleType,
    b: &traffic_contract::VehicleType,
) -> bool {
    let f = |x: f32, y: f32| x == y || (x.is_nan() && y.is_nan());
    a.id == b.id
        && f(a.length_m, b.length_m)
        && f(a.front_m, b.front_m)
        && f(a.acceleration_m_s2, b.acceleration_m_s2)
        && f(a.braking_m_s2, b.braking_m_s2)
        && f(a.top_speed_m_s, b.top_speed_m_s)
}

/// Construction parameters.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Config {
    /// The fixed tick in simulated seconds (CONTRACT.md 8.1: 1 s or 2 s; 0.5 s as a check).
    pub tick_s: f64,
    /// Vehicle slots (trips known at once: scheduled, waiting, driving, ended-not-freed).
    pub max_vehicles: usize,
    /// Threads for the compute phase, the caller's included (1 = no workers).
    pub threads: usize,
    pub seed: u64,
    /// Keep a hash of the state at every tick boundary of the last call (for tests).
    pub record_tick_hashes: bool,
    pub net: NetParams,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            tick_s: 1.0,
            max_vehicles: 16_384,
            threads: 1,
            seed: 1,
            record_tick_hashes: false,
            net: NetParams::default(),
        }
    }
}

/// N2 (NEMA 8-phase dual ring): one signal's arms and ring state. `arms[g]`: group `g`'s two
/// opposing approach nodes (`armed` only on a 4-way of two such groups, one approach of
/// two lanes or more).
#[derive(Clone, Copy, Debug)]
pub(crate) struct NemaSig {
    pub(crate) arms: [[u32; 2]; 2],
    pub(crate) armed: bool,
    /// The group whose green the ring runs in, plus 1 (0: none).
    pub(crate) grp: u8,
    /// 0 dual through `2+6`; 1 dual left `1+5`; 2 arm 0 alone `1+6`; 3 arm 1 alone `5+2`.
    pub(crate) stage: u8,
    /// A protected sub-phase was entered in this green (leading order: once per green).
    pub(crate) used: bool,
    /// A protected sub-phase was ever entered here.
    pub(crate) hit: bool,
    /// Scope C: the warrant is on.
    pub(crate) ema_on: bool,
    pub(crate) stage_s: f32,
    pub(crate) cool_s: f32,
    pub(crate) ema: f32,
}

impl Default for NemaSig {
    fn default() -> Self {
        Self {
            arms: [[crate::rules::NONE; 2]; 2],
            armed: false,
            grp: 0,
            stage: 0,
            used: false,
            hit: false,
            ema_on: false,
            stage_s: 0.0,
            cool_s: 0.0,
            ema: 0.0,
        }
    }
}

impl Core {
    /// Vehicle `v`'s acceleration as the step drives it ([`flow_accel`]).
    #[inline]
    pub(crate) fn accel_of(&self, v: &Veh) -> f32 {
        flow_accel(self.flow_on(), v.trip.vehicle.acceleration_m_s2)
    }

    /// The flow pack runs (`StepParams::flow_pack`; auto: not in the embedded mode).
    #[inline]
    pub fn flow_on(&self) -> bool {
        match self.p.flow_pack {
            1 => true,
            2 => false,
            _ => !self.emb.on,
        }
    }

    /// The lane-flow rules in force ([`lane_flow`]; none without the flow pack).
    #[inline]
    pub(crate) fn lane_rules(&self) -> u8 {
        if self.flow_on() {
            self.lane_flow
        } else {
            0
        }
    }

    /// The network's copy of [`Self::flow_on`] (`Net::flow_chains`), which
    /// the chain and way-on checks read ([`Net::commit_budget`]), set again before the step
    /// reads the network (each tick, each embedded settle, after a rebuild).
    #[inline]
    pub(crate) fn sync_chain_budget(&mut self) {
        self.net.flow_chains = self.flow_on();
        self.net.needed_exit = self.lane_rules() & lane_flow::ENTER != 0;
    }

    /// N2: (signals armed for the dual ring, signals that entered a protected sub-phase).
    pub fn nema_signals(&self) -> (usize, usize) {
        (
            self.nema.iter().filter(|n| n.armed).count(),
            self.nema.iter().filter(|n| n.hit).count(),
        )
    }
}

/// The parameters of the step's own rules (right of way, lane change, launch, waiting
/// limits), simulated seconds and metres (CONTRACT.md 2.5).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StepParams {
    /// CONTRACT 22.14 (K17): the left across the road into a lot (built when
    /// `NetParams::cross_left` is on).
    pub cross: rules::cross::CrossParams,
    /// Spacing the safety cap keeps between standing vehicles, metres.
    pub s_min: f32,
    /// Room promised in an exit lane per vehicle beyond its length: the gap the following rule
    /// leaves when it stops in a queue (about 1.75 m measured at a 2 s tick), metres.
    pub s_queue: f32,
    /// The hard floor of a gap after a tick, metres.
    pub s_hard: f32,
    /// Behind a vehicle the host put overlapping others (18.12's mark), the follower keeps its
    /// gap to the rearmost rear among the vehicles ahead that overlap one another, not to its
    /// leader's rear alone (2026-12-08, the mock day's frame 9912). Off: the leader's rear.
    pub host_overlap_rear: bool,
    /// Slack in "can still stop before the line" (float rounding), metres.
    pub stop_eps_m: f32,
    /// An exit lane shorter than a vehicle plus this cannot hold it clear of the box it
    /// came through (its law stops a standstill gap and `line_margin_m` before the next
    /// line: 2.3 m measured): it is granted only with the movement beyond it, metres.
    pub stand_clear_m: f32,
    /// Vehicles stop this far before a stop line, metres.
    pub line_margin_m: f32,
    /// CONTRACT 16.7 (b): a vehicle that holds a right at the yellow but will not be over its
    /// line before the red stops for it, braking up to this multiple of its type's figure.
    pub stop_brake_bound: f32,
    /// How far ahead a vehicle looks for a leader, metres.
    pub horizon_m: f32,
    /// A vehicle requests its frontier junction when a refusal still lets it stop braking
    /// at this share of its braking.
    pub request_braking_share: f32,
    pub request_margin_m: f32,
    /// Speed floor for arrival estimates, m/s.
    pub eta_min_speed: f32,
    /// Share of braking used to slow for a curve ahead.
    pub curve_braking_share: f32,
    /// A vehicle may change lane again once drawn within this of its lane, metres.
    pub lane_change_settle_m: f32,
    /// Sideways speed of a drawn lane change, m/s.
    pub lateral_speed: f32,
    /// "At the stop line" (all-way stop, yellow), metres.
    pub stop_zone_m: f32,
    /// Below this a vehicle stands, m/s.
    pub standing_speed: f32,
    /// A lower-priority movement goes only if no conflicting higher-priority vehicle
    /// arrives within this, seconds (a minor vehicle needs ~30 s to clear a box from rest).
    pub gap_accept_s: f32,
    /// Bench switches for J4b (the bisect from the loose side), all on by default (the
    /// rules as they are). `rule_room`: the room test beyond the exit and the chaining over
    /// an exit lane too short to stand on. `rule_conflicts_signal`: conflicts between
    /// movements, and the gap rule, at signalled nodes. `rule_conflicts_other`: the same at
    /// yields, stops, merges and the rest (off: a yield is free, a stop is a stop and go).
    pub rule_room: bool,
    pub rule_conflicts_signal: bool,
    pub rule_conflicts_other: bool,
    /// A vehicle at a stop line in a lane with no movement to its route plans again after this.
    pub wrong_lane_wait_s: f32,
    /// E19 (23.32 (g)): with the step's own routes, a vehicle at rest that re-routes for a
    /// jam may change the node beyond the junction ahead even within a frame's reach of its
    /// box; it then asks for no movement until the change has been handed back.
    pub own_jam_free_next: bool,
    /// A waiting trip with no free seat tries again after this.
    pub seat_retry_s: f32,
    /// A trip that finds no free seat for this long is cancelled.
    pub max_wait_s: f32,
    /// A replay of a recorded day (CONTRACT 15.4): a drop of the host's free seats below the
    /// seats taken takes none away (counted in `ChoiceStats::replay_kept`); it only stops
    /// new takings. Off: rule 4.1, for a real host.
    pub replay_seats: bool,
    /// When on (default off), a moving vehicle re-routing due to congestion may switch to a
    /// faster free seat group among its candidate pool using live routed travel times
    /// (matching live `VSTOP_COST=time` dynamic sink re-selection).
    pub vstop_time_rechoose: bool,
    /// Refusals at one seat group before the vehicle chooses again.
    pub max_refusals: u8,
    /// Entering on yellow (CONTRACT 16.2): on yellow, a vehicle within `stop_zone_m` of the
    /// line that can still stop is also granted if, accelerating from its speed, its front
    /// crosses the line before the yellow ends and its rear leaves the box at most
    /// `yellow_clear_s` after. Off: only a vehicle that cannot stop enters on yellow.
    pub yellow_entry: bool,
    /// The time after the yellow before a conflicting movement can enter (the all-red the
    /// junction can count on; 0 without an all-red), seconds. Used by `yellow_entry`.
    pub yellow_clear_s: f32,
    /// Grants a vehicle holds ahead at most (1 to `state::CLASSIC_COMMITS`). A grant through a
    /// lane too short to stand in clear of the box may still take one more.
    pub max_commits: u8,
    /// Plan jobs per tick (bounds the cost of a tick).
    pub plan_budget: usize,
    /// E19 (23.32 (b)): with the step's own routes in the embedded mode, plan jobs per tick
    /// (at most `plan_budget`); the vehicles that asked first go first, and of those the
    /// nearest their line. A vehicle waiting for its plan drives on the route it was given.
    pub own_plan_budget: usize,
    /// Hard brakes this soon after a road edit are counted apart (the rebuild places vehicles
    /// on the new geometry: offsets clamped, grants dropped, signals reset), seconds.
    pub edit_settle_s: f32,
    /// Standing in a box longer than this counts as a box stand (safety measure), seconds.
    pub box_stand_s: f32,
    /// CONTRACT.md 8.2 measure: standing longer than this, seconds.
    pub long_stand_s: f32,
    /// Drivers' speed factors are uniform in `[speed_factor_min, 1]`.
    pub speed_factor_min: f32,
    /// Below this speed a vehicle keeps clear of the spot where one waits to join from a
    /// lot (CONTRACT 14.8: a lot's exit feeds a queue at the rate the queue moves), m/s.
    pub yield_speed_m_s: f32,
    /// CONTRACT 17.1 (lane 3's S3), on by default since I1: the room test of a grant counts the room
    /// the vehicle will find even if every vehicle ahead on the exit lane brakes as hard as
    /// it can from now on (`junction::room_found`): a moving one where its rear stops, a
    /// standing one where it is, each promised one with its length and `s_queue`. Off: each
    /// vehicle where it is now, so a follower waits until its leader's rear is its own length
    /// and `s_queue` into the exit lane.
    pub exit_room_ahead: bool,
    /// CONTRACT 17.3 at a yield, form (a), lane 3's S4; 0 = off, 300 by default since I1. A head that has stood this
    /// long within `stop_zone_m` of its line where it yields without a light or a stop (a
    /// yield line, or a left from a priority road: `junction::at_yield`) asks as class 3,
    /// above the priority road, for its one crossing: the priority road's vehicles not yet
    /// granted leave it their gap (`junction::yield_lifted`), seconds.
    pub yield_lift_s: f32,
    /// E9 / E17: the embedded mode computes the vehicles' poses (the frame's last two ticks)
    /// and rebuilds the stand-alone [`traffic_contract::StepOutput`] (`output::build`) at each
    /// frame boundary. Off by default: the host draws from `handback()` and reads no pose or
    /// `StepOutput` views/lists (call [`Core::emb_build_output`] for a one-shot snapshot); on
    /// for a host (or a mock host's pictures) that does. The full mode always computes both.
    pub emb_poses: bool,
    /// E12 (CONTRACT 23.21 a): vehicles change lane inside a segment (on by default). Off: no
    /// vehicle changes lane inside a segment for any reason (not for its next movement, not
    /// round a holding queue, not when it asks or is asked to be let over: it neither wants,
    /// asks nor commits a change); a vehicle whose lane does not reach its next node stands at
    /// its line and is reported `CannotContinue` after `wrong_lane_wait_s` (18.7, 18.16). A
    /// vehicle the host gives in another lane is taken as given. For the embedded mode, whose
    /// host writes no lane change yet.
    pub lane_changes: bool,
    /// S11 (a), CONTRACT 18.12 with 23.19: a grant that conflicts with a box the host has just
    /// placed a vehicle in (a `put`, a `relocate` rebuilt, a take-over record; its body or its
    /// rear in the box) is tested again when the placement is taken in, and given back where
    /// its holder can still stop before that movement's line; where it cannot, it is kept and
    /// counted as the host's. On by default; off, the grant is kept (as before S11).
    pub host_conflict_give_back: bool,
    /// E14, CONTRACT 23.19 (the host's place is the truth): a vehicle `relocate` kept behind
    /// where the step had it did not make the move its first grant was for. It gives that
    /// grant back, with the grants after it, if it can stop for it (one that cannot keeps
    /// them); its next request is ordered after every other of its class at the junction
    /// (and at an all-way stop it stopped at the line now): it asks again from then. A vehicle
    /// kept at its own place keeps everything. On by default; off, as before E14.
    pub held_back_give_back: bool,
    /// CONTRACT 23.27 (d), the embedded mode only (`build_embedded` puts it into
    /// `line_margin_m`; the stand-alone step keeps its own): a vehicle without a right stands
    /// with its front this far short of its line, the host's number, metres. The law's line
    /// term is then given its standing distance less `emb_line_slack_m` beyond it
    /// (`line_law_extra_m`), so that the vehicle closes up to it; the room clamp keeps it from
    /// passing it.
    pub emb_line_margin_m: f32,
    /// The embedded mode only: how much short of the margin the law stops a vehicle for its
    /// line, metres. Under S12 (the following law stops at `jam_spacing_m` without overshoot),
    /// `0.004` leaves waiting heads 0.05 m short of the stop value (`p50` 0.05 m, `p95` 0.05 m)
    /// with 0 crossings on red and no rise in hard brakes (0.004 m stays well above f32 rounding
    /// so the room clamp does not fire, and above `stop_eps_m` clamped to a quarter of it).
    /// 0.004 by default (0.75 before S12).
    pub emb_line_slack_m: f32,
    /// Added to the gap the following law sees to a line and to a point stop (not to the safety
    /// cap or the room clamp), metres. 0 stand-alone; in the embedded mode the law's standing distance less
    /// `emb_line_slack_m`.
    pub line_law_extra_m: f32,
    // Rules that were switches until I2 (on by default since I1) and are now always on; the
    // switches went with I2, the rules stay:
    // - CONTRACT 19.1 (0.18; lane 1's K2f, `kerb_any_lane`): a vehicle is delivered at its
    //   stop's offset in the lane it is in. The stop is a braking target at that offset in
    //   every lane of the direction (19.8: so through a lane change too). It prefers the kerb
    //   lane: a vehicle whose stop is on its next segment asks for the movement that enters it
    //   in the kerb lane (and for the approach lane that has one); on the last segment it
    //   changes toward the kerb lane when an ordinary lane change is free. It never waits for
    //   the kerb lane. Deliveries out of the kerb lane are counted (`Core::kerb_out_deliveries`).
    // - CONTRACT 19.2 (K1b, `kerb_stop_box`): the stop on the lane beyond a box is a braking
    //   target from before the box, in whichever lane the box leads to (19.8), and a kerb
    //   point nearer the lane's start than the vehicle's length is reached at the first place
    //   where its rear is clear (`junction::stop_off`).
    // - CONTRACT 19.4 (K1c, `no_turn_back`): `rules::route::RouteParams::turn_back_penalty_s`.
    // - CONTRACT 19.5 (K1d, `promise_head_first`): no grant (and so no room promised) to a
    //   vehicle while a vehicle ahead of it on the same lane, bound for the same junction,
    //   holds none.
    // - CONTRACT 19.7 (K2h, `give_back_behind`): when a vehicle gives back its grant at the
    //   junction of its lane, the vehicles behind it on that lane give back their grants for
    //   the same junction too (those that can still stop before its line); they ask again
    //   behind it.
    // - CONTRACT 20.1 (K3j, `short_chain_all`): a grant into an exit lane too short
    //   to stand in clear of the box goes on through as many short lanes as there are, to the
    //   first lane where the whole vehicle can stand with its rear clear of the box behind it;
    //   all the chain's movements are granted together or none (at most
    //   `Net::commit_budget` grants held at once).
    // - CONTRACT 20.2 (K3k, `claim_if_granted`): a request claims the gap lower classes must
    //   leave only if it would itself be granted now: its light, its room, its conflicts and
    //   19.5's head first, for every movement of its chain. The gaps of its own chain are not
    //   tested there (they are what is being claimed this tick).
    /// CONTRACT 22.2 (lane 1's K5n), on by default since I2: a road vehicle holds back for a refused
    /// join only at or behind the kept-clear spot (`Lists::merge_front`), never past it by a
    /// tolerance; and the join's spacing test passes a vehicle standing at or behind the
    /// spot, computed from the same numbers. Off: it holds back up to 0.01 m past the spot.
    pub merge_exact: bool,
    /// CONTRACT 24.1 (F1), on by default since I4 (24.4): a vehicle that no leader, line or stop holds gains
    /// exactly its type's acceleration toward its target speed (`rules::following::free_speed`;
    /// a turn's speed lowers the target); the following law's own reduction applies only to
    /// what a leader, a line or a stop asks for (`FollowingLaw::obstacle_speed`). Off: the
    /// law's whole result, as before.
    pub free_accel: bool,
    /// CONTRACT 24.5 (F2), on by default: a lot's vehicle joins the road at the speed it has at
    /// its curve's end, when it can also stop at its own braking behind the vehicle ahead of its
    /// point and before the lane's end; it is not set to rest. Off: put on the road standing.
    pub lot_join_speed: bool,
    /// CONTRACT 24.6, first clause, with 11.9 (F2 step 3A), on: a vehicle on its lane, within
    /// `horizon_m` of the lane's end, follows a vehicle on the shared start of another movement
    /// out of its lane, as it does once in its box. Its own next movement comes from the record
    /// (the exit-lane table, else the route's next node and its lane), never from a grant.
    /// Off: 11.9 in the box only.
    pub shared_on_lane: bool,
    /// CONTRACT 22.1 (K5o), on by default since I2: a join from a lot or a kerb into a lane the
    /// vehicle cannot stand in (shorter than its length and `s_min`) is the start of a chain
    /// as in 20.1: the vehicle is put on the lane only with the movement out of it and the
    /// room beyond granted at once, all or none, the lane empty and nothing promised in it.
    /// (The connectors on such lanes are kept by `NetParams::lot_min_lane_m` 0.)
    pub join_chain: bool,
    /// CONTRACT 22.3 (K5p), on by default since I2: a trip starts where the host says
    /// (`TripSpec::start`): at its building's kerb, or from the given building's lot. Off:
    /// its own building's lot if it has one, else its kerb.
    pub start_as_given: bool,
    /// CONTRACT 22.5 (K6s), on by default since I2: a chain's request is a request at every junction
    /// of the chain; each signal on it is called, however many short lanes ahead. Off: the
    /// signal of the first short lane's node only.
    pub chain_calls_all: bool,
    /// CONTRACT 22.4 (K6t), on by default since I2, with `join_chain`: a join into a short lane counts
    /// the room as 17.1 does instead of wanting the lane empty: it may be granted behind
    /// vehicles moving out of the lane (holding their grant) whose stopping places leave the
    /// lane, the vehicle put a spacing behind the nearest of them.
    pub join_room: bool,
    /// CONTRACT 22.6 as corrected in 0.28 (K7u2), on by default since I2: a vehicle cannot stand in a
    /// lane when, stopped where the following law stops it for the lane's line, its rear is
    /// not clear of the box behind. On, [`Core::with_params`] sets `stand_clear_m` to
    /// `line_margin_m` plus the law's standing distance ([`follow::law_standing_gap`]). (I2:
    /// 22.6 as written in 0.26, `stand_exact`, was proven wrong and is removed.)
    pub stand_law: bool,
    /// CONTRACT 22.9 (K7t2), on by default since I2, with `join_chain`: a join into a short lane takes
    /// its turn. While a join waits for a lane, the requests from the road into that lane and
    /// the join are served one from each in turn (the road's first): after a road vehicle is
    /// granted into the lane, no other is until the join has gone.
    pub join_turn: bool,
    /// CONTRACT 19.9 (K8w), on by default since I2: a stop on a lane shorter than the vehicle (19.2's
    /// place with the rear clear past the lane's end) is the lane's line, where the following
    /// law stops it; the vehicle turns in or is delivered there, its rear in the box behind
    /// ([`junction::stop_on`]).
    pub stop_short_lane: bool,
    /// CONTRACT 22.11 (K10y), on by default since I3: a trip starts in the direction its route needs.
    /// A lot's or a kerb's start may join either direction of its segment: its own side's
    /// kerb lane, or across the road the other direction's innermost lane. The direction of
    /// the trip's first sighting (`TripSpec::start_on`) is taken where it is one of the two;
    /// otherwise both are planned and the earlier arrival wins.
    pub start_direction: bool,
    /// K19's reading (off by default): with `start_direction`, a trip that starts from a lot
    /// still joins its exit's own side only (the near direction); kerb starts keep 22.11.
    pub lot_exit_near: bool,
    /// CONTRACT 22.10 (K8x), off by default, with `join_turn`: a request keeps the tick it was
    /// first made while unserved. While a join and the road both wait for a lane, the side that
    /// went last waits for the other; else the older request goes first.
    pub turn_first_tick: bool,
    /// CONTRACT 19.6, on by default (S7's landing): a ring of full lanes is not closed from outside. A
    /// request that would take the last room of its exit lane is refused when the walk from
    /// that lane's head, through lanes with no room, comes back to it within four steps and
    /// the asker's own lane is not on that ring; a standing head planning again does not
    /// choose a movement whose chain of waits leads back to its own lane.
    pub ring_guard: bool,
    /// CONTRACT 19.6 (corrected 2026-12-08): the longest vehicle's length, metres, for when
    /// a grant is walked (`junction::ring_walk_due`): the room it leaves is less than this and
    /// the standing gap. 12.1: the dataset's longest vehicle is 12.09 m (22.6).
    pub ring_longest_m: f32,
    /// CONTRACT 19.11, on by default (S7's landing): a vehicle that joins a road lane from a lot or a kerb
    /// ahead of a vehicle holding a grant at that lane's junction makes the holder no longer
    /// the head; the holder, if it can still stop before its line, gives its grants and the
    /// room promised with them back at once and asks again behind the new head (as the
    /// embedded mode's puts, E7: one function serves both, `Core::give_back_behind_join`).
    pub join_give_back: bool,
    /// K20 (CONTRACT 19.11 for a lane change), on by default: a vehicle that changes into a road
    /// lane ahead
    /// of a vehicle holding a grant at that lane's junction makes the holder no longer the
    /// head, as a join does: the holder gives back if it can still stop before its line
    /// (`Core::give_back_behind_join`); if it cannot, the lane change is refused
    /// (`follow::lane_change_refusal` 7). With it, 19.11 is completed for every join: a
    /// holder not yet on the lane (before it, or in the box onto it) that holds a grant out of
    /// the lane gives that grant back too, if it can still stop before its line.
    pub lane_change_give_back: bool,
    /// CONTRACT 16.5, on by default (S7's landing): between yielding approaches of equal rank (the same
    /// class; a yield line or a left from a priority road, `junction::at_yield`), a head
    /// standing at its line is served before a vehicle of a conflicting approach that has not
    /// reached its line; among standing heads the first to stop at its line goes, at the same
    /// tick the lower trip number.
    pub standing_first: bool,
    /// The share of its acceleration a released left is counted with in its reach time
    /// (`junction::released`): the following law's start is slower than the vehicle can.
    /// 0.6: at 0.8 one released head in 1,126 (signal2, 10 seeds) crossed after the all-red
    /// (lane 3's S5).
    pub release_start_accel_share: f32,
    /// CONTRACT 16.2 as 25.2 reads it (0.47), off until benched: a left released at the
    /// green's end from the line (the lane's head) may enter when its rear will be clear of
    /// the box before a vehicle of a crossing movement can reach the left's curve
    /// (`junction::crossing_arrival`), in the yellow and, while that holds, after it. Off:
    /// before the crossing group's green, its front over the line.
    pub release_rear_clear: bool,
    /// The share of its acceleration a released left is counted with over the whole way
    /// until its rear clears the box (`release_rear_clear`). 0.75: released heads that went
    /// undisturbed on j1 took 28 s for 19 to 21 m at about 0.065 m/s² (between 0.6, 31 s,
    /// and 1.0, 24 s); the start's slower share (`release_start_accel_share`) is for its
    /// first metres only.
    pub release_clear_accel_share: f32,
    /// CONTRACT 22.8, on by default since S10's lock (lane 2: junctions 237 and 214 with the
    /// lane plan, day c, ran in anti-phase at their maximum greens): two signals joined by an exit lane shorter than
    /// `couple_below_m` are coupled. Each has a through group, the group of the short
    /// segment's own approach. A coupled signal ends its through green only while its partner
    /// shows its through green, so the two cross greens never run together and each runs
    /// inside the partner's through green; a signal waiting to serve its cross group calls
    /// its partner's through group. Ends forced by a box hold, an end-now or a pre-emption
    /// are not held.
    pub signal_coupling: bool,
    /// The exit lanes that couple two signals (`signal_coupling`): shorter than this, metres,
    /// read when the network is built. 12.1: the dataset's longest vehicle is 12.09 m (22.6,
    /// without the standing gap); only segment 259's lanes (7.67 to 7.69 m) qualify.
    pub couple_below_m: f32,
    /// S14 (CONTRACT 20.4): maximum seconds a signal may hold its green past a non-forced end
    /// so vehicles already unstoppably committed to a short-lane chain (`!stops_clear`) clear
    /// its stop line on green (`0.0`: off). While held (or near `max_green_s` with the cross
    /// group waiting), new short-lane chain grants through that green are gated off so the
    /// short lane drains monotonically without starving the cross group. Stand-alone only.
    pub chain_hold_max_s: f32,
    /// CONTRACT 17.3 at a signal, form (a), lane 3's S5; on by default since I1. The release at the
    /// green's end: a left (or U-turn) that stood on its approach through the green
    /// (`flag::STOOD_GREEN`) may be granted on yellow, though it could still stop, once its
    /// conflicts are clear; the one at the line (within `stop_zone_m`) also in the all-red.
    /// A released grant is not given back for the light; the cross movement waits for it
    /// through the ordinary conflict (`junction::released`).
    pub left_release: bool,
    /// CONTRACT 25.2 (a), lane 3; on by default (T = 20 s, followers off). The green's end for a starved left: while a
    /// left (or U-turn) head stands at its line (within `stop_zone_m`, the lane's first
    /// vehicle, no grant held) having stood through its green (`flag::STOOD_GREEN`, as the
    /// release reads it), and its group's light is green with less than `left_green_end_s`
    /// left by the light's timer (`SignalState::timers`: the controller's own, or in the
    /// embedded mode the host's `ApproachLight::timer_s`; a timer that is not finite, or not
    /// above 0, leaves the rule off), the movements of the same green that conflict with its
    /// movement are not granted to a vehicle that can still stop, and such a vehicle gives
    /// back a grant for them it has not used. The box empties, and the head is granted by the
    /// ordinary tests (`junction::released` in the yellow). Once one such head of a lane is
    /// granted, the lane's next head is not protected again until its light has left green
    /// (unless `left_green_end_followers`).
    pub left_green_end: bool,
    /// The green left, s, below which `left_green_end` acts.
    pub left_green_end_s: f32,
    /// `left_green_end`: the lane's next left heads are protected too, in the same green.
    pub left_green_end_followers: bool,
    /// N2 (NEMA 8-phase dual ring, 4-way multi-lane signals): how the ring's sub-phases
    /// inside the green group's barrier are ordered; it runs only with the flow pack on
    /// (`flow_pack`). 0 off (plain 2-phase); 1 leading dual left
    /// `(1+5) -> (1+6 | 5+2) -> (2+6)`; 2 lagging lefts, through first
    /// `(2+6) -> (1+6 | 5+2) -> (1+5)`; 3 (the default) free order: the
    /// legal pair with the most dischargeable pressure (stay bonus, dwell).
    pub nema_order: u8,
    /// Flow pack (P1 dischargeable max-pressure signals, N1 spillback-gated CGT, N2
    /// NEMA dual ring, the exp1b ring breaker, B1 v2 keep-clear and B3 pre-short-link
    /// lane choice): 0 auto (on stand-alone, off in the embedded mode, so the embedded
    /// golden vectors keep their hashes); 1 on (a live host turns it on); 2 off.
    pub flow_pack: u8,
    /// N2: which signals may enter protected sub-phases. 0 (A) every armed 4-way multi-lane
    /// signal; 1 (B) live warrant: a blocked left head with at least 2 dischargeable lefts
    /// against at least 2 opposing throughs; 2 (C) an EMA (10 min) of left x opposing-through
    /// contention over an on/off threshold (time-of-day adaptive).
    pub nema_scope: u8,
    /// N2: an arm's left needs protection with at least this many dischargeable lefts near
    /// its line (or, from 2 up, a left head standing blocked at its line for 4 s).
    pub nema_min_left: u8,
    /// S10 (CONTRACT 25.1), lane 3; 1 by default since S10's landing (0 off; 2 measured, not
    /// adopted). An actuated green does not
    /// end on a gap while vehicles of its group stand on its approaches and can be served by
    /// it: besides the requests (presence as before), 1 counts any vehicle standing on the
    /// group's approach nodes (`SignalInputs::queue`); 2 counts a lane of those nodes only
    /// while it is served: its first vehicle holds a grant or moves, or the vehicle that last
    /// left it is still in a box. Only on the group's green; the maximum green and the forced
    /// ends are the controller's as before.
    pub gap_queue: u8,
    /// CONTRACT 16.6 (S8 row c, on by default): right turn on red from the kerb lane. A vehicle
    /// standing at a red signal's stop line in the kerb lane (`STOPPED_AT_LINE`, `v < standing_speed`,
    /// within `stop_zone_m`) turning right may request at class 0 when no box hold is set,
    /// yielding to all green and yellow traffic by the ordinary conflict, gap, and room rules.
    pub right_turn_on_red: bool,
    pub events_capacity: usize,
    pub input_capacity: usize,
    /// Vehicles per compute chunk.
    pub chunk: usize,
}

impl Default for StepParams {
    fn default() -> Self {
        Self {
            s_min: 1.0,
            s_queue: 2.0,
            s_hard: 0.3,
            host_overlap_rear: true,
            stop_eps_m: 0.05,
            stand_clear_m: 3.0,
            line_margin_m: 0.5,
            stop_brake_bound: 2.0,
            horizon_m: 300.0,
            request_braking_share: 0.7,
            request_margin_m: 15.0,
            eta_min_speed: 0.3,
            curve_braking_share: 0.5,
            lane_change_settle_m: 0.5,
            lateral_speed: 1.0,
            stop_zone_m: 6.0,
            standing_speed: 0.05,
            gap_accept_s: 40.0,
            rule_room: true,
            rule_conflicts_signal: true,
            rule_conflicts_other: true,
            wrong_lane_wait_s: 180.0,
            own_jam_free_next: true,
            seat_retry_s: 60.0,
            max_wait_s: 3600.0,
            replay_seats: false,
            vstop_time_rechoose: false,
            max_refusals: 3,
            max_commits: crate::state::CLASSIC_COMMITS as u8,
            yellow_entry: false,
            yellow_clear_s: 0.0,
            plan_budget: 256,
            own_plan_budget: 32,
            edit_settle_s: 10.0,
            box_stand_s: 300.0,
            long_stand_s: 300.0,
            speed_factor_min: 0.85,
            yield_speed_m_s: 2.0,
            exit_room_ahead: true,
            yield_lift_s: 300.0,
            emb_poses: false,
            lane_changes: true,
            host_conflict_give_back: true,
            held_back_give_back: true,
            emb_line_margin_m: 0.05,
            emb_line_slack_m: 0.004,
            line_law_extra_m: 0.0,
            merge_exact: true,
            free_accel: true,
            lot_join_speed: true,
            shared_on_lane: true,
            join_chain: true,
            start_as_given: true,
            chain_calls_all: true,
            join_room: true,
            stand_law: true,
            join_turn: true,
            stop_short_lane: true,
            start_direction: true,
            lot_exit_near: false,
            turn_first_tick: false,
            ring_guard: true,
            ring_longest_m: 12.1,
            join_give_back: true,
            lane_change_give_back: true,
            standing_first: true,
            release_start_accel_share: 0.6,
            cross: rules::cross::CrossParams::default(),
            release_rear_clear: false,
            release_clear_accel_share: 0.75,
            signal_coupling: true,
            couple_below_m: 12.1,
            chain_hold_max_s: 36.0,
            left_release: true,
            left_green_end: true,
            left_green_end_s: 20.0,
            left_green_end_followers: false,
            nema_order: 3,
            flow_pack: 0,
            nema_scope: 0,
            nema_min_left: 2,
            gap_queue: 1,
            right_turn_on_red: true,
            events_capacity: 65_536,
            input_capacity: 65_536,
            chunk: 256,
        }
    }
}

/// Wall-clock time of the last call, by part (nanoseconds).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PhaseTimes {
    pub ticks: u32,
    /// Plan jobs: route searches and destination choice (compute phase).
    pub routing_ns: u64,
    /// Following, safety cap, lane-change decisions (compute phase).
    pub following_ns: u64,
    /// The serial commit of moves, arrivals, lane changes, launches, plan results.
    pub commit_ns: u64,
    /// Requests and grants at junctions.
    pub junctions_ns: u64,
    /// Signal controllers and the planner's cost refresh.
    pub signals_ns: u64,
    /// Lane lists and node counts.
    pub lists_ns: u64,
    /// Poses and the output (views, ordered lists, census).
    pub poses_ns: u64,
    /// The planner's background work (table rebuilds, parallel) and its commit.
    pub refresh_ns: u64,
    /// The turn choices of vehicles driven by a table (serial).
    pub turns_ns: u64,
    /// The call's worst tick of routing, refresh and turns together.
    pub route_worst_tick_ns: u64,
    pub total_ns: u64,
    /// Finer parts of the phases above (measures only), named by [`FINE_NAMES`].
    pub fine_ns: [u64; FINE_N],
}

/// Flow pack: the lateral acceleration, m/s², that
/// caps the speed of a turning curve (a box lane), a lot curve (below `NetParams::lot_speed_m_s`
/// as before) and a crossing while the flow pack runs (`StepParams::flow_pack`), if
/// `NetParams::lateral_accel` is lower. `NetParams::lateral_accel`'s 0.15 put most turns' caps
/// (from the curve's sharpest bend) at 0.5-1.5 m/s, so a turn took 15-45 s and its box was
/// seldom empty; 1.5 is an ordinary comfortable urban turn (about 2-5 m/s on the boxes' bends).
/// With the flow pack off (`flow_pack` 2, or auto in the embedded mode) the caps are
/// `NetParams::lateral_accel`'s. A constant: the host pins the config and parameters digests.
pub const FLOW_TURN_LATERAL_ACCEL: f32 = 1.5;

/// The lateral acceleration an embedded build gives the curves (box lanes, lot curves,
/// crossings): [`FLOW_TURN_LATERAL_ACCEL`] when `p.flow_pack` is 1 and `net.lateral_accel` is
/// lower, else `net.lateral_accel` (for a host's log; the build decides in `edit::rebuild_as`).
#[inline]
pub fn turn_lateral_accel(p: &StepParams, net: &NetParams) -> f32 {
    if p.flow_pack == 1 && net.lateral_accel < FLOW_TURN_LATERAL_ACCEL {
        FLOW_TURN_LATERAL_ACCEL
    } else {
        net.lateral_accel
    }
}

/// How many finer parts [`PhaseTimes::fine_ns`] keeps.
pub const FINE_N: usize = 21;
/// The names of [`PhaseTimes::fine_ns`], in order.
pub const FINE_NAMES: [&str; FINE_N] = [
    "decide: inputs + puts",
    "decide: schedule jobs",
    "decide: price crossings",
    "decide: price turns",
    "decide: run jobs",
    "move: apply jobs",
    "move: commit moves",
    "move: lane changes",
    "move: asks",
    "move: launch",
    "move: compact order",
    "commit: give back behind joins",
    "commit: grants",
    "commit: clear joined",
    "commit: housekeeping",
    "call: output build",
    "grants: request etas + left-end marks",
    "grants: nema marks",
    "grants: give back and ask",
    "grants: sort + parallel pre",
    "grants: serve (serial)",
];

/// D1 diagnostics, counted at the commit of a fresh choice (not a re-route to a held seat).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ChoiceStats {
    /// Fresh choices that found a seat.
    pub choices: u64,
    /// The seat is of the trip's first id.
    pub first: u64,
    /// A later id; no group of the ids before it had a free seat by the host's count.
    pub later_host_none: u64,
    /// A later id; the ids before it had free seats by the host's count, but every one was
    /// taken by vehicles of this step.
    pub later_taken: u64,
    /// A later id; a group of the ids before it had a seat free for this vehicle, so it was
    /// passed over as unreachable, excluded, or the origin's own building.
    pub later_other: u64,
    /// With `StepParams::replay_seats`: seats a drop of the replayed free seats would have
    /// taken from vehicles on their way (rule 4.1).
    pub replay_kept: u64,
}

/// One delivery (measures; off unless enabled): where the trip started, where it was
/// put, and the curb it was handed over at.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct DeliveryRecord {
    pub trip: u32,
    /// Index of the origin building and of the seat group in the network.
    pub origin: u32,
    pub seat: u32,
    pub launch_tick: u32,
    pub deliver_tick: u32,
    /// The origin's curb offset on its node (the plan's source) and where the launch put
    /// the vehicle's front.
    pub launch_node: u32,
    pub kerb_off: f32,
    pub launch_off: f32,
    /// The seat group's curb, and the vehicle's node and front at the hand-over.
    pub dest_node: u32,
    pub dest_off: f32,
    pub node: u32,
    pub s: f32,
    pub route_len: u8,
    /// The front was not yet at the curb's offset: handed over as the first vehicle
    /// stopped at the line.
    pub by_line: bool,
}

/// The kinds of [`GrantRecord`].
pub mod grant_kind {
    /// A grant given (the movement is held from now).
    pub const GRANT: u8 = 0;
    /// A grant given back before the vehicle entered the box.
    pub const BACK: u8 = 1;
    /// The front crossed the stop line into the box.
    pub const ENTER: u8 = 2;
    /// The front left the box into the exit lane.
    pub const EXIT: u8 = 3;
    /// The rear left the box: the movement is free again.
    pub const CLEAR: u8 = 4;
}

/// The launch test's outcomes (`Core::launch_tally`, measures only; lane 3's S2): per caller
/// (0 a launch at the kerb, 1 a join from a lot's exit curve), per call.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct LaunchTally {
    /// Indexed by [`launch_why`].
    pub why: [[u64; 7]; 2],
    /// Refused by a vehicle behind (`launch_why::APPROACHING`): its gap to the new vehicle's
    /// rear, bins of [0, 25), [25, 50), [50, 75), [75, 111), [111, 200), 200 m and over.
    pub gap: [[u64; 6]; 2],
    /// The same refusals by that vehicle's speed: [0, 1), [1, 2), [2, 3), [3, 4), [4, 5),
    /// 5 m/s and over.
    pub speed: [[u64; 6]; 2],
}

/// The grant decisions (`Core::grant_tally`, measures only; lane 3's S3): per request and
/// tick, the first test that refused it (0 granted, 1 the light, 2 a conflicting movement
/// held, 3 a gap, 4 the room beyond the exit, 5 the movement beyond a short exit lane);
/// `[0]` requests on a movement no other vehicle holds, `[1]` on one already held (a
/// follower of the same movement).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct GrantTally {
    pub why: [[u64; 6]; 2],
}

/// The launch test's outcomes, in its order (`LaunchTally::why`).
/// K5: the outcome of a join into a lane too short to stand in (CONTRACT 22.1).
pub mod join_why {
    pub const OK: usize = 0;
    /// One insertion per lane per tick.
    pub const LIMIT: usize = 1;
    /// A vehicle on the lane, coming into it, or room in it promised.
    pub const TAKEN: usize = 2;
    /// The last vehicle out of the lane closer than the spacing.
    pub const AHEAD_EXIT: usize = 3;
    /// The light (`junction::permitted`).
    pub const LIGHT: usize = 4;
    /// A conflicting movement held.
    pub const CONFLICT: usize = 5;
    /// A gap not accepted.
    pub const GAP: usize = 6;
    /// No room beyond the movement.
    pub const ROOM: usize = 7;
    /// The movements beyond a short exit lane (20.1).
    pub const CHAIN: usize = 8;
    /// No movement out of the lane toward the route's next node.
    pub const NO_MOVE: usize = 9;
}

pub mod launch_why {
    pub const OK: usize = 0;
    /// One insertion per lane per tick.
    pub const LIMIT: usize = 1;
    /// `junction::keeps_promises`: room promised to the vehicles behind and to grants.
    pub const PROMISES: usize = 2;
    /// The lane's incoming room.
    pub const INCOMING: usize = 3;
    /// A vehicle on the lane ahead closer than the spacing.
    pub const AHEAD: usize = 4;
    /// The last vehicle out of the lane closer than the spacing.
    pub const AHEAD_EXIT: usize = 5;
    /// `follow::gap_is_safe` for a vehicle behind.
    pub const APPROACHING: usize = 6;
}

/// One record of the grant trace (measures of right of way; off unless enabled).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct GrantRecord {
    pub tick: u32,
    pub trip: u32,
    /// [`grant_kind`].
    pub kind: u8,
    /// Index into `Network::junctions`.
    pub junction: u32,
    /// Index into that junction's `turns`.
    pub turn: u32,
}

/// K9: one entry of a vehicle onto a road lane (from a box, or launched onto it); measures
/// only, off unless enabled ([`Core::enable_entry_log`]).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct EntryRecord {
    pub tick: u64,
    pub trip: u32,
    pub lane: u32,
}

/// One record of the route trace (tests and measures; off unless enabled).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct RouteRecord {
    pub tick: u32,
    pub trip: u32,
    /// [`trace_kind`].
    pub kind: u8,
    /// The node the vehicle leaves (a pass) or decides at (a change).
    pub node: u32,
    /// The edge taken (a pass) or newly chosen (a change).
    pub edge: u32,
    /// The junction the edge goes through.
    pub junction: u32,
    /// The node of its seat.
    pub target: u32,
}

pub mod trace_kind {
    /// A junction passed on a stored route (no table toward the target).
    pub const PASS_ROUTE: u8 = 0;
    /// A junction passed by a vehicle driven by a table.
    pub const PASS_TABLE: u8 = 1;
    /// A change of mind: another turn than the committed one.
    pub const CHANGE: u8 = 2;
    /// A change of mind back to the turn the previous change left, at the same junction.
    pub const REVERSAL: u8 = 3;
    /// The host refused the hand-over at the kerb (the vehicle plans again from there).
    pub const REFUSED: u8 = 4;
    /// The vehicle passed its kerb (not in the kerb lane) and plans again from there.
    pub const PASSED: u8 = 5;
    /// CONTRACT 27.8 (a measure): the head of a lane that does not reach its route's next node,
    /// or whose chain has no way on, plans again at once from that lane. `node`: the lane's
    /// node; `edge`: the lane (not an edge); `junction`: the junction ahead; `target`: the node
    /// of its seat.
    pub const HEAD_REPLAN: u8 = 6;
}

/// CONTRACT 22.14 (K17): the crossings' counters since the start (measures).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CrossStats {
    /// Vehicles that crossed (entered a crossing lane).
    pub made: u64,
    /// Vehicles that stood at the point for 17.3's bound and drove on.
    pub bound: u64,
    /// Vehicles that reached the point not in the innermost lane and drove on.
    pub not_inner: u64,
    /// The waits of the vehicles that crossed, by 5 s (the last bucket: 315 s or more).
    pub wait_hist: [u32; 64],
    /// Per segment: ticks a vehicle stood at a point waiting to cross (one lane each).
    pub wait_ticks: Vec<u64>,
    /// Near-side entries refused because a crossing into the same lot lane was in use.
    pub near_refused: u64,
    /// Per segment: lot exits placed into its far direction (CONTRACT 22.11; K17's question).
    pub far_join: Vec<u32>,
    /// Vehicle-ticks in which a vehicle on a lane a crossing crosses slowed with the crossing
    /// in use within its request distance (condition 1 wants none from those present when
    /// the crossing began).
    pub braked_for: u64,
    /// The same on the crosser's own lane (vehicles behind it there).
    pub braked_own: u64,
}

impl Default for CrossStats {
    fn default() -> Self {
        Self {
            made: 0,
            bound: 0,
            not_inner: 0,
            wait_hist: [0; 64],
            wait_ticks: Vec::new(),
            near_refused: 0,
            far_join: Vec::new(),
            braked_for: 0,
            braked_own: 0,
        }
    }
}

/// K18: the turns back beyond a far-side stop on a divided segment (measures).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TurnStats {
    /// Plans that chose a seat group's far side by its turn back.
    pub planned: u64,
    /// Deliveries after that turn back (the last movement of the route).
    pub made: u64,
    /// Per junction: deliveries after a turn back made there.
    pub per_junction: Vec<u32>,
    /// The time from the far direction's stop line to the delivery, by 10 s (the last
    /// bucket: 630 s or more).
    pub time_hist: [u32; 64],
}

impl Default for TurnStats {
    fn default() -> Self {
        Self {
            planned: 0,
            made: 0,
            per_junction: Vec::new(),
            time_hist: [0; 64],
        }
    }
}

/// The routing counters since the start (measures).
/// Route pacing (`Core::plan_pace`): how long the vehicles waited for their plan
/// job, by phase (0 at its origin, 1 on a lot curve, 2 on a road or a box). Measures only.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PlanPaceStats {
    /// Ticks in which the pacing held asks back, and the asks it held (summed over ticks).
    pub ticks_capped: u64,
    pub held: u64,
    /// Jobs served, those served after waiting at least one tick, and the longest wait, ticks.
    pub served: [u64; 3],
    pub waited: [u64; 3],
    pub wait_max: [u64; 3],
    /// The most ticks in a row the pacing held one vehicle's ask back.
    pub held_max: [u64; 3],
}

/// Route pacing (flow pack only, as [`Core::flow_on`] says): plan jobs a tick at most, with
/// `StepParams::plan_budget` (and `own_plan_budget`). A burst of asks (a seat group's drop,
/// a lot's release) is spread over the ticks after it instead of landing in one: 24 cut a large
/// city's step p99 by a fifth and its worst frame by about half at 2 and 4 threads. When more
/// vehicles ask, those at the end of a lot's exit
/// curve go first (they stand at the join until their plan comes), then those on a road or
/// in a box (they drive on their route meanwhile) as if they had asked [`PLAN_PACE_LEAD_S`]
/// earlier than those at their origin; the rest wait for the next ticks in the order they
/// asked. Only a vehicle standing at the end of its exit curve is in the
/// first class (one still driving along it counts as moving), and every class's lead is
/// bounded (`2 * PLAN_PACE_LEAD_S` at most), so no ask waits without end behind a steady
/// stream of others. Under the cap the jobs and their order are as without it. A constant, like
/// [`FLOW_TURN_LATERAL_ACCEL`]: the host pins the parameters digest.
pub const FLOW_PLAN_PACE: usize = 24;

/// The lane-flow rules (flow pack only: cars do not stop dead at green lights when they cannot
/// merge over), as bits of `Core::lane_flow`. Constants and a field of the
/// core, not `StepParams`, like [`FLOW_PLAN_PACE`]: the host pins the parameters digest.
pub mod lane_flow {
    /// On its approach's green a vehicle answers an asker (CONTRACT 27.10) only below
    /// [`ANSWER_BELOW_M_S`]: a moving lane does not brake to let a vehicle over.
    pub const ANSWER: u8 = 1;
    /// On its approach's green an asker does not stop for the place it is offered (B1) nor
    /// creep: it keeps pace with the lane it wants, [`ASK_PACE_M_S`] at least.
    pub const ASKER: u8 = 2;
    /// A vehicle driving up to a green line in a lane that does not reach its next node plans
    /// again from that lane while it still moves (CONTRACT 27.8 before the line, not at it),
    /// and a head standing at a red as the crossing green ends, so that it goes at once.
    pub const ROLL: u8 = 4;
    /// The free lane change toward the lane its route needs looks [`AHEAD_M`] ahead, not two
    /// movements, and gives way to a standing queue only.
    pub const AHEAD: u8 = 8;
    /// A vehicle that needs the lane beside it takes the back of the queue there: it follows
    /// the last vehicle ahead of it in that lane too (its law only, never under
    /// [`ASK_PACE_M_S`]), so that it can change behind it instead of driving past.
    pub const JOIN: u8 = 16;
    /// Turning in, it takes the exit lane that needs the fewest changes for the movement after,
    /// before the pairing's own (CONTRACT 27.12, the switch's (b)).
    pub const ENTER: u8 = 32;
    /// A standing head goes before nobody (CONTRACT 16.5, 17.3) while the grant it waits for is
    /// held behind a vehicle without one: each would wait for the other.
    pub const BEHIND: u8 = 64;
    /// The first vehicle of a lane whose chain of short roads is dead for its route asks for the
    /// lane beside it again when its ask has lapsed, and plans on from where its own lane leads:
    /// two side by side that each need the other's lane can neither back up nor go on.
    pub const AGAIN: u8 = 128;
    pub const ALL: u8 = ANSWER | ASKER | ROLL | AHEAD | JOIN | ENTER | BEHIND | AGAIN;

    /// A lane this slow lets a vehicle over on its green too, and is asked to: it creeps.
    pub const ANSWER_BELOW_M_S: f32 = 2.0;
    pub const ASK_PACE_M_S: f32 = 2.5;
    /// [`ROLL`]: the turn is given up this many ticks' way and this many metres before the
    /// place where it would have to brake for the line.
    pub const ROLL_TICKS: f32 = 3.0;
    pub const ROLL_MARGIN_M: f32 = 2.0;
    /// With no vehicle within [`BEHIND_M`] behind it, a vehicle looking for its place slows
    /// down to this instead of [`ASK_PACE_M_S`]: it holds nobody up, and it never stands.
    pub const ALONE_PACE_M_S: f32 = 1.0;
    pub const BEHIND_M: f32 = 25.0;
    /// How far beyond its own road a vehicle looks for the lanes its route needs, metres, and
    /// over how many roads at most.
    pub const AHEAD_M: f32 = 300.0;
    pub const AHEAD_ROADS: usize = 3;
    /// [`AGAIN`]: seconds between two such plans.
    pub const AGAIN_PLAN_S: f32 = 30.0;
    /// A trip that missed this many turns this way keeps to the rules before (it asks, creeps
    /// and holds for its place, and plans again only standing at the line).
    pub const MISS_MAX: u8 = 6;
}

/// Route pacing: the lead, seconds, that a moving vehicle's ask is given over one at its
/// origin when the pacing holds asks back ([`FLOW_PLAN_PACE`]; an origin ask older than this
/// still goes first, so none waits without end).
pub const PLAN_PACE_LEAD_S: f32 = 30.0;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct RouteStats {
    /// Turn choices read from a table.
    pub decisions: u64,
    pub changes: u64,
    pub reversals: u64,
    /// The planner's background work, units (heap pops plus relaxations), total and the
    /// most in one tick.
    pub refresh_work: u64,
    pub refresh_work_max: u64,
    /// Tables (landmark or target) finished and swapped in.
    pub tables_built: u64,
    /// Plan jobs and their work (heap pops plus relaxations), total and the most in one.
    pub jobs: u64,
    pub job_work: u64,
    pub job_work_max: u64,
    /// CONTRACT 26.4: jobs searched a second time under the chosen id's own set, and that
    /// work (included in `job_work`).
    pub remask_jobs: u64,
    pub remask_work: u64,
    /// CONTRACT 26.4: chosen ids left out because their own set did not reach them.
    pub fallbacks: u64,
}

#[derive(Clone, Copy, Debug)]
enum InputKind {
    Activate(u32),
    /// Slot and the trip it held when the host asked (the slot may be reused before `at`).
    Remove(u32, u32),
    Seats(u32, u32),
    SignalRequest(u32, u8, u8),
    SignalEnd(u32, u8),
    Hold(u32, bool),
}

#[derive(Clone, Copy, Debug)]
struct Input {
    at: u64,
    seq: u64,
    kind: InputKind,
}

/// What a call leaves, owned by the step (see `output`).
#[derive(Default)]
struct Out {
    views: Vec<traffic_contract::VehicleView>,
    seg_off: Vec<u32>,
    seg_items: Vec<traffic_contract::ListEntry>,
    box_off: Vec<u32>,
    box_items: Vec<traffic_contract::ListEntry>,
    /// The directions and junctions with a vehicle in the last rebuild's lane lists, sorted
    /// (only their lists can be non-empty).
    seg_active: Vec<u32>,
    box_active: Vec<u32>,
    lot_off: Vec<u32>,
    lot_items: Vec<traffic_contract::ListEntry>,
    /// Per building: the trips in its queue (CONTRACT 14.5).
    queue_off: Vec<u32>,
    queue_items: Vec<traffic_contract::ListEntry>,
    census_types: Vec<VehicleTypeId>,
    census_off: Vec<u32>,
    census_items: Vec<traffic_contract::ListEntry>,
    signals: Vec<traffic_contract::SignalView>,
    events: Vec<TimedEvent>,
    on_network: u32,
    waiting: u32,
}

/// Most census types tracked separately (CONTRACT.md 3.3); further types share the last.
pub const MAX_TYPES: usize = 256;
/// K20's look upstream of a join: the nodes (up to `MAX_COMMITS - 1` movements upstream)
/// and the vehicles on them it holds at once; past either it looks at every vehicle.
const UP_NODES: usize = 512;
const UP_CANDS: usize = 8192;

/// The red-crossing probe's record (see `Core::red_probe`).
type RedRecord = (u64, u8, u8, f32, f32, bool, f32, f32);

/// A bench's per-tick look at the step (`Core::tick_hook`).
#[doc(hidden)]
pub type TickHook = Box<dyn FnMut(&Core) + Send + Sync>;

/// The step.
pub struct Core {
    pub cfg: Config,
    pub p: StepParams,
    pub rules: Rules,
    /// The lots' release rule (CONTRACT 14.8).
    pub release: rules::lot::ReleaseParams,
    /// Per lot lane: the tick of the last release onto it (`u64::MAX`: none).
    last_release: Vec<u64>,
    /// Per lot lane: `lot_lane_room` of an exit as seen in launch pass `.0` (speed C: one scan
    /// per exit and pass; a release onto it marks its insert tick, which is tested first).
    exit_room: Vec<(u32, u16, f32)>,
    /// The launch pass (`exit_room`'s stamp).
    launch_epoch: u32,
    /// Per lot lane: the road vehicle (slot, trip id) behind the join point when a vehicle
    /// from it last joined the road (`NONE`: none), the zipper's debt.
    lot_owed: Vec<(u32, u32)>,
    /// CONTRACT 22.14 (K17), per crossing: its free time, its measured time (`INFINITY`: no
    /// sample yet), the tick of its last sample, and its price this tick (seconds).
    cross_free: Vec<f32>,
    cross_meas: Vec<f32>,
    cross_last: Vec<u64>,
    cross_price: Vec<f32>,
    /// K17's measures.
    cross_stats: CrossStats,
    /// K18, per seat group: the turn back's free time (its box, then its own direction to
    /// the stop), its measured time (`INFINITY`: no sample yet), the tick of its last
    /// sample, and its price this tick (seconds).
    turn_free: Vec<f32>,
    turn_meas: Vec<f32>,
    turn_last: Vec<u64>,
    turn_price: Vec<f32>,
    /// K18's measures.
    turn_stats: TurnStats,
    /// K1d's measure: requests refused because a vehicle ahead on the lane had no grant.
    #[doc(hidden)]
    pub head_first_refusals: u64,
    /// Route pacing (flow pack only): plan jobs a tick at most, [`FLOW_PLAN_PACE`]; 0 off.
    /// Measures and benches only set it (the host's record and digests do not carry it).
    #[doc(hidden)]
    pub plan_pace: usize,
    /// The lane-flow rules in force under the flow pack ([`lane_flow`]'s bits).
    /// Benches only set it.
    #[doc(hidden)]
    pub lane_flow: u8,
    /// Route pacing measures (`plan_pace`).
    #[doc(hidden)]
    pub pace: PlanPaceStats,
    /// CONTRACT 19.6's measures: requests refused because they would close a ring of full
    /// lanes, the vehicle-seconds they cost (one tick per refused request), and the plans in
    /// which a movement was left out because its chain of waits led back to the planner's lane.
    #[doc(hidden)]
    pub ring_refusals: u64,
    #[doc(hidden)]
    pub ring_refused_s: f64,
    #[doc(hidden)]
    pub ring_replan_skips: u64,
    /// CONTRACT 19.11's measures: grants given back by vehicles a join landed ahead of;
    /// requests refused by 19.5's head first in the join's own tick, with the join ahead
    /// (before housekeeping a join's `frontier` is unknown, and 19.5 alone passed it). Also
    /// the joins of this tick still flagged (cleared after the grants).
    #[doc(hidden)]
    pub join_give_backs: u64,
    /// K20's measures: grants given back by vehicles a lane change landed ahead of; lane
    /// changes refused for a holder behind that could no longer stop (refusal 7).
    #[doc(hidden)]
    pub lc_give_backs: u64,
    /// 19.11's measure: holders behind a join (from a lot, a kerb or a lane change) that could
    /// no longer stop before their line in the join's tick, and so kept their grant.
    #[doc(hidden)]
    pub join_kept: u64,
    #[doc(hidden)]
    pub join_head_refusals: u64,
    /// CONTRACT 16.5's measures: requests refused for a conflicting equal head standing at
    /// its line first, and the vehicle-seconds they cost (one tick per refused request).
    #[doc(hidden)]
    pub standing_refusals: u64,
    #[doc(hidden)]
    pub standing_refused_s: f64,
    pub(crate) joins_pending: u32,
    /// K5's measure (CONTRACT 22.1, `join_chain`): joins into a lane too short to stand in,
    /// by [`join_why`].
    #[doc(hidden)]
    pub join_tally: [u64; 10],
    /// K7's measure (CONTRACT 22.9, `join_turn`): road requests refused because it was a
    /// waiting join's turn for their lane.
    #[doc(hidden)]
    pub join_turn_refusals: u64,
    /// The same per road lane (sized with the network), for the lane of the grant that waited.
    #[doc(hidden)]
    pub join_turn_lane: Vec<u32>,
    /// Flow pack, per slot: the short road lane a join into which found no
    /// movement along the vehicle's route (`join_why::NO_MOVE`, the lane's plan does not let
    /// it turn that way), `NONE`: none. While set, its plans start from that lane, over that
    /// lane's movements only (`PlanJob::from_lane`); cleared as it joins or its trip ends.
    pub(crate) join_plan_lane: Vec<u32>,
    /// Measures: joins found with no movement from their lane (tick-tests,
    /// none of them a wait the road gives way to), and the plans asked from that lane.
    #[doc(hidden)]
    pub join_no_move: u64,
    #[doc(hidden)]
    pub join_no_move_plans: u64,
    /// CONTRACT 22.10 (`turn_first_tick`), per slot: the tick its current request (to cross,
    /// or to join) was first made (`u64::MAX`: none), and the last tick it was made.
    pub(crate) req_since: Vec<u64>,
    pub(crate) req_last: Vec<u64>,
    /// CONTRACT 22.14 (K17), per slot: the tick it first reached a crossing's point, and the
    /// crossing (`(u64::MAX, NONE)`: none). Its delivery is that crossing's sample.
    pub(crate) cross_reach: Vec<(u64, u32)>,
    /// K2's measures (CONTRACT 19.1): vehicles delivered at a kerb or turned into a lot from
    /// the road, and those of them out of the kerb lane.
    #[doc(hidden)]
    pub kerb_deliveries: u64,
    #[doc(hidden)]
    pub kerb_out_deliveries: u64,
    /// K2h's measure (CONTRACT 19.7): grants given back behind a head that gave its own back.
    #[doc(hidden)]
    pub behind_give_backs: u64,
    /// Seconds since the lights in `sig` were published: one tick in the grants (they run
    /// after the move, before the update), 0 after the update. The yellow rule (16.7 (a))
    /// reads the time left to the red net of it.
    pub(crate) lights_age_s: f32,
    /// CONTRACT 16.7 (b): rights given back on yellow or red whose stop needs more than the
    /// type's braking: all, and those above 1.1 times; the largest factor needed.
    #[doc(hidden)]
    pub s13_stops: [u64; 2],
    #[doc(hidden)]
    pub s13_max_factor: f32,
    /// CONTRACT 16.7 (c): rights kept at the yellow by a vehicle that can neither stop within
    /// the bound nor be over its line before the red, once per vehicle and movement; the first
    /// 64 by name: tick, trip, movement, metres to the line, speed, the factor a stop needs.
    #[doc(hidden)]
    pub s13_kept: u64,
    #[doc(hidden)]
    pub s13_samples: Vec<[f32; 6]>,
    /// Per slot: the (trip, movement) last counted in `s13_kept`.
    s13_seen: Vec<(u32, u32)>,
    /// CONTRACT 27.5 as a table (set before `rebuild`; `None`: every movement the network
    /// gives). A stand-in for the step's own rule, to measure a lane discipline first.
    #[doc(hidden)]
    pub lane_plan: Option<rules::lane_use::LanePlan>,
    /// CONTRACT 27.8's count, per junction: the heads that planned again at once, `[its lane
    /// has no movement to its route's next node, its chain has no way on, of these the ones
    /// within 10 s of its last plan, plans from the lane that reached none of its candidates
    /// (27.8 gave up there), plans from beyond a short exit lane that reached none (that lane
    /// given up)]`.
    #[doc(hidden)]
    pub head_replans: Vec<[u32; 5]>,
    /// CONTRACT 27.10's count, per junction ahead: `[asks begun, askers in, asks lapsed]`.
    #[doc(hidden)]
    pub let_stats: Vec<[u32; 3]>,
    /// CONTRACT 27.8, per lane: the heads that found no movement of it with a way on (a fault
    /// of the lane plan), each counted once.
    #[doc(hidden)]
    pub head_dead: Vec<u32>,
    pub net: Net,
    pool: Pool,
    /// CONTRACT 23.43 (b): set once a panic inside the step was caught, until `build_embedded`.
    failed: std::sync::atomic::AtomicBool,
    /// CONTRACT 23.43 (c): the caught panic, when `failed`.
    failure: std::sync::Mutex<Option<traffic_contract::embedded::StepFailure>>,
    tick_us: u64,
    acc_us: u64,
    /// Ticks done.
    pub ticks: u64,
    /// Calls started.
    calls: u64,

    pub veh: Vec<Veh>,
    next: Vec<Next>,
    /// Per slot: the inputs of its last compute (`follow::drive_key`).
    drive_keys: Vec<DriveKey>,
    /// Per slot: the first grant to give back this tick (`u8::MAX`: none).
    gb_cut: Vec<u8>,
    /// K20's look upstream of a join (CONTRACT 23.29 (c)): the nodes and the vehicles it
    /// takes, in fixed room (`UP_NODES`, `UP_CANDS`); the looks that did not fit and took
    /// every vehicle.
    up_nodes: Vec<u32>,
    up_cands: Vec<u32>,
    pub up_full_scans: u64,
    /// Per slot: its request this tick.
    req_out: Vec<Option<Request>>,
    /// Per slot: what housekeeping decided this tick.
    hk_out: Vec<state::Housekept>,
    /// Per slot: the commit's serial pass has work for it this tick.
    commit_mark: Vec<u8>,
    routes: Vec<[u32; ROUTE_MAX]>,
    free_slots: Vec<u32>,
    ended: Vec<u32>,
    /// The ticks stepped since the last road edit (`u64::MAX`: none yet). Counted, not taken
    /// from `ticks`: a `take_over` sets the clock (a city reload sets it back), not the edit.
    edit_age: u64,
    pub lists: Lists,

    jobs: Vec<PlanJob>,
    /// Vehicles asking for a plan this tick: (tick asked, trip, slot).
    plan_asks: Vec<(u64, u32, u32)>,
    /// Route pacing (measures only): the ticks in a row each slot's ask was held back.
    pace_held: Vec<u16>,
    scratch: Vec<PlanScratch>,
    /// Track 2f: a second scratch per worker, for a job's second start (`PlanJob::node2`), so
    /// that both of a job's searches can be kept for the next job from the same starts.
    scratch2: Vec<PlanScratch>,
    /// Track 2f: the order the plan jobs are handed to the pool in (by start, so jobs from
    /// the same start run on the same worker one after the other): (start node, offset,
    /// cost, second node, second offset, job). Capacity `plan_budget`; no growth.
    job_order: Vec<(u32, u32, u32, u32, u32, u32)>,
    pub costs: CostTable,
    /// The planner's background parts (`RoutePlanner::refresh_parts`), sized at rebuild.
    refresh: Vec<RefreshScratch>,
    /// Per node: vehicles whose seat lies on it (`LiveView::target_demand`).
    target_demand: Vec<u16>,
    route_trace: Vec<RouteRecord>,
    grant_trace: Vec<GrantRecord>,
    delivery_trace: Vec<DeliveryRecord>,
    /// The launch test's outcomes since the start (measures only).
    pub launch_tally: LaunchTally,
    /// Count only the kerb launches of this origin building (`u32::MAX`: all).
    pub launch_tally_origin: u32,
    /// K4, measures only: per origin building (its index), the launch test's outcomes
    /// (`[kerb, lot join][launch_why]`); empty unless [`Core::enable_launch_by_building`].
    launch_by_building: Vec<[[u32; 7]; 2]>,
    /// The grant decisions since the start (measures only).
    pub grant_tally: GrantTally,
    /// Per slot: the tick of its request's last decision and the first test that refused it
    /// (`GrantTally`'s numbering: 0 granted, 1 the light, 2 a conflict, 3 a gap, 4 room,
    /// 5 the movement beyond); read by [`Core::grant_refusal`] (diagnostics).
    grant_why: Vec<(u64, u8)>,
    /// A measure: per trip id, whether it entered a box toward an exit lane shorter than
    /// `short_exit_m` (empty: off).
    short_exit_trace: Vec<bool>,
    short_exit_m: f32,
    /// A measure (J6): grants given under the bench's breaker (`force_room`).
    #[doc(hidden)]
    pub breaker_grants: u64,
    route_stats: RouteStats,
    choice_stats: ChoiceStats,

    /// The book: taken seats per seat group; and the host's free seats.
    pub taken: Vec<u32>,
    pub free: Vec<u32>,
    group_ids: Vec<u32>,

    pub sig: Vec<SignalState>,
    sig_req: Vec<[RequestFlags; 2]>,
    sig_end: Vec<[bool; 2]>,
    /// Per signal (`signal_coupling`, 22.8): its partner signal, or `NONE`, and its through
    /// group.
    pub sig_partner: Vec<u32>,
    pub sig_through: Vec<u8>,
    /// Ticks a coupled signal's green end was held (`signal_coupling`).
    pub couple_holds: u64,
    /// S14 (CONTRACT 20.4): per-signal short-lane chain green-hold state (pre-allocated once
    /// on network build, 0 allocations during stepping).
    sig_chain_hold_s: Vec<f32>,
    sig_chain_clearing: Vec<[bool; 2]>,
    sig_chain_held: Vec<[bool; 2]>,
    /// Signal-ticks a green end was held for committed 20.4 chain vehicles (`chain_hold_max_s`).
    pub chain_holds: u64,
    /// Times a signal reached `chain_hold_max_s` while a 20.4 chain vehicle was still clearing.
    pub chain_hold_cap_hits: u64,
    /// Bench measures of the greens (S10): greens ended, their seconds, those that lasted at
    /// least `sig_tally_max_s`, and the seconds of red, over every signal group.
    pub sig_tally: [f64; 4],
    pub sig_tally_max_s: f32,
    /// Bench only (S10): a junction id whose greens are logged (`u32::MAX`: none). Per green
    /// of each group, `[green start s, group, lefts that entered from its approaches from this
    /// green's start to the next one's, lefts standing on them at its start, green s]`.
    pub watch_junction_id: u32,
    pub watch_log: Vec<[f32; 5]>,
    watch_ix: u32,
    watch_cur: [[f32; 4]; 2],
    /// S9's audit window, simulated seconds `[from, to)` (bench only; empty: off).
    pub s9_window: (f64, f64),
    sig_hold: Vec<bool>,
    sig_presence: Vec<[bool; 2]>,
    /// Per signal: P1's pressure and empty box of this tick (speed C: gathered in parallel
    /// before the serial signal loop, which writes nothing they read).
    sig_press: Vec<([f32; 2], bool)>,
    /// Per signal, 4 node lists: approaches of group 0, of group 1, fed by group 0, by group 1.
    sig_nodes_off: Vec<u32>,
    sig_nodes: Vec<u32>,
    /// N2 (NEMA 8-phase): per signal, its arms and its ring's state.
    nema: Vec<NemaSig>,
    /// N2: per movement, the tick it was last protected (class 2) or overlapped (a
    /// cross-street kerb right beside the protected pair).
    nema_prot: Vec<u64>,
    nema_ovl: Vec<u64>,
    /// N2: [1..=3] ticks in dual left, arm 0 alone, arm 1 alone (signal-ticks); [4] stage
    /// entries; [5] anti-starvation drops; [6] overlap grants; [7] overlap movement-ticks;
    /// [0] signals armed.
    pub nema_stats: [u64; 8],
    /// N1 (CGT): per movement, whether it is a Continuous Green T movement of a 3-way
    /// T-junction: a mainline straight or right in conflict with no movement out of the stem.
    mov_cgt: Vec<bool>,

    reqs: Vec<Request>,
    /// Speed B: per request of `reqs`, its standing key if it stands first (`u64::MAX`: not)
    /// and whether it could go, computed in parallel and folded in order.
    req_pre: Vec<(u64, bool)>,
    mov_eta: Vec<f32>,
    /// Per movement: the highest class of this tick's requests that could go (see
    /// `junction::gap_accepted`).
    mov_class: Vec<u8>,
    /// CONTRACT 16.5 (`standing_first`), per movement: the earliest head of this tick's
    /// requests standing at its line (`Core::standing_key`; `u64::MAX`: none), and its class.
    mov_stand: Vec<u64>,
    mov_stand_class: Vec<u8>,
    /// `left_green_end` (25.2 a), per movement, the tick it was last: the movement of a
    /// protected left head; closed to vehicles that can still stop.
    left_end_prot: Vec<u64>,
    /// `left_green_end`, per movement: the slot of the head it was protected for at
    /// `left_end_prot`'s tick. Only that vehicle's grant is released (a follower granted for
    /// the same movement in that tick is not).
    left_end_who: Vec<u32>,
    left_end_shut: Vec<u64>,
    /// `left_green_end`, per lane: a protected head of the lane was granted in this green.
    left_end_used: Vec<bool>,
    /// `left_green_end`: this tick's protected movements (capacity: the movements).
    left_end_list: Vec<u32>,
    /// `left_green_end`: head-ticks protected; requests refused; grants given back; protected
    /// heads granted.
    pub left_end_stats: [u64; 4],
    /// Lane changes made with grants over plain seams in hand, which changed lanes too (a
    /// measure).
    pub seam_swaps: u64,
    /// Per lane at a signal (`release_rear_clear`), from the last list rebuild: its front
    /// vehicle's metres to the line, speed and acceleration; an empty lane gives its length,
    /// the node's free speed and 0.
    pub(crate) lane_front: Vec<[f32; 3]>,

    inputs: Vec<Input>,
    input_seq: u64,

    pose_prev: Vec<Pose>,
    pose_cur: Vec<Pose>,
    /// Per slot: the pose has no previous tick yet (just launched).
    pose_fresh: Vec<bool>,
    /// Speed C: per slot, what `pose_cur` was made from (`output::pose_inputs`); a vehicle
    /// whose inputs have not changed keeps its pose without making it again.
    pub(crate) pose_key: Vec<[u32; 6]>,
    /// Per slot: `commit_asks`' marks of this tick (speed C).
    pub(crate) ask_code: Vec<u8>,
    out: Out,
    pub times: PhaseTimes,
    stats: StepStats,
    tick_hashes: Vec<(u64, u64)>,
    events_seen: usize,
    /// The tick index and time stamped on events made now (section 3.5).
    event_clock: (u64, SimTime),
    /// The last call's phase times by name (`StepOutput::phase_ns`).
    phase_ns: [(&'static str, u64); 11],
    built: bool,
    /// The embedded mode (CONTRACT 12; off in the full mode).
    pub(crate) emb: embedded::Emb,
    /// The routing time at the start of the current tick (measures).
    tick_route_before: u64,
    /// F1 (CONTRACT 24.2, diagnostics): speed drops beyond the type's braking by cause, and
    /// the gain of free vehicles; off unless `enable_speed_audit`.
    #[doc(hidden)]
    pub audit: audit::SpeedAudit,
    /// E10 step 1 (diagnostics): the class of each vehicle-tick, its runs and its cost; off
    /// unless `enable_classes`.
    #[doc(hidden)]
    pub classes: classes::ClassCount,
    /// L1 point 1 (diagnostics, off by default): the use of lanes (`lanes`).
    pub lanes: lanes::LaneCount,
    /// Diagnostics (a bench's audit, off by default): called with the step at the end of every
    /// tick, after the housekeeping. It must not allocate in steady state if the run is timed.
    #[doc(hidden)]
    pub tick_hook: Option<TickHook>,
    /// Diagnostics: tally each hard brake by its cause (`tick::tally_hard`), off by default.
    /// CONTRACT 23.33 (0.95), measures: grants given past a conflict held only by vehicles
    /// behind the asker in its own lane's order, and grants given on room promised to them.
    pub behind_grants: [u64; 2],
    #[doc(hidden)]
    pub hard_tally_on: bool,
    #[doc(hidden)]
    pub hard_tally: [u64; 80],
    /// Per slot: it braked hard the tick before (diagnostics).
    hard_prev: Vec<bool>,
    /// The first hard brakes behind a vehicle on the same lane that neither braked hard nor
    /// just launched: tick, trip, v, v next, gap, its leader's trip, v, v next, standing s,
    /// the two braking rates, the tally row (diagnostics).
    #[doc(hidden)]
    pub hard_samples: Vec<[f64; 12]>,
    /// Hard brakes on lot curves: index (clamped 2 + lead 1) * 2 + exit lane, then at 8.. the
    /// excess buckets as `hard_tally[64..69]`, at 13.. the speed at the first hard brake of a
    /// vehicle on its lot lane: < 0.5, < 1, < 2, < 3, >= 3 m/s (diagnostics).
    #[doc(hidden)]
    pub lot_tally: [u64; 18],
    /// Lot hard brakes (the first of each vehicle on a lot lane, up to 64): tick, trip, lane,
    /// lane length, s, v, next v, line gap, lead gap (-1 none), exit, the lane's speed cap,
    /// why, braking, odometer (diagnostics).
    #[doc(hidden)]
    pub lot_samples: Vec<[f64; 14]>,
    /// Diagnostics of the release at the green's end: entries of released lefts, at the line
    /// (0..4) and behind it (4..8), by the light at entry (yellow, all-red, red after the
    /// all-red, green); 8..12 other vehicles' entries on red (all-red, red after it at 9/10).
    #[doc(hidden)]
    pub release_tally: [u64; 12],
    /// CONTRACT 16.9 (a): releases given at the green's end (17.3, 25.2 (a)), and released
    /// heads that gave their right back in the yellow or the all-red because they would not be
    /// over their line before the crossing group's green.
    pub release_counts: [u64; 2],
    /// CONTRACT 23.35 (b): vehicle-ticks whose speed was zeroed because its move in one tick
    /// could not change its place (both modes).
    pub ulp_zeroed: u64,
    /// Per slot: the first tick its held grant at a signal was seen while that light was not
    /// green, with the grant's index, the light, its speed, its distance to that line, whether
    /// `can_stop` held, its standing seconds, the group's seconds since presence (diagnostics).
    red_probe: Vec<Option<RedRecord>>,
    /// Crossings on red by vehicles not released: entry tick, trip, the probe's record (tick,
    /// grant index, light 1 yellow 2 red, v, dist, can_stop, standing s), every group red at
    /// entry (1/0), speed at entry, the lane's junction, its grants, the lane's length, the
    /// vehicle's length, the group's seconds since presence at the record, released by the
    /// left release (1/0) (diagnostics).
    #[doc(hidden)]
    pub red_samples: Vec<[f64; 17]>,
    /// K9's measure: the entries onto road lanes since the reader last cleared it (it keeps at
    /// most its capacity; [`Core::enable_entry_log`]).
    #[doc(hidden)]
    pub entry_log: Vec<EntryRecord>,
}

impl Core {
    /// K9: logs every entry onto a road lane into `entry_log`, up to `capacity` between two
    /// clears by the reader (allocates here, once).
    pub fn enable_entry_log(&mut self, capacity: usize) {
        self.entry_log = Vec::with_capacity(capacity);
    }

    /// The route of the vehicle in `slot` (nodes), from its start.
    pub fn route_nodes(&self, slot: usize) -> &[u32] {
        &self.routes[slot][..self.veh[slot].route_len as usize]
    }

    /// Keeps the first `capacity` route records from now on (allocates here, once).
    pub fn enable_route_trace(&mut self, capacity: usize) {
        self.route_trace = Vec::with_capacity(capacity);
    }
    /// Keeps the first `capacity` grant records from now on (allocates here, once).
    pub fn enable_grant_trace(&mut self, capacity: usize) {
        self.grant_trace = Vec::with_capacity(capacity);
    }
    pub fn grant_trace(&self) -> &[GrantRecord] {
        &self.grant_trace
    }
    pub fn enable_delivery_trace(&mut self, capacity: usize) {
        self.delivery_trace = Vec::with_capacity(capacity);
    }
    /// A measure: per trip id (up to `trips`), whether it enters a box toward an exit lane
    /// shorter than `metres`.
    #[doc(hidden)]
    pub fn enable_short_exit_trace(&mut self, trips: usize, metres: f32) {
        self.short_exit_trace = vec![false; trips];
        self.short_exit_m = metres;
    }
    /// A bench's measuring breaker (J6): the next grant of the vehicle in `slot` skips the
    /// room tests (the room beyond and the chaining over a short exit lane). Never called by
    /// the step; changes nothing unless a bench calls it.
    #[doc(hidden)]
    pub fn force_room(&mut self, slot: usize) {
        if self.veh[slot].phase == Phase::Driving {
            self.veh[slot].flags |= state::flag::BREAK;
        }
    }

    /// A measure (L2, the run file's head states): the first test that refused vehicle
    /// `slot`'s request at the last tick (1 the light, 2 a conflicting movement held, 3 a gap,
    /// 4 the room beyond its exit, 5 the movement beyond a short exit lane), or `None` (no
    /// request decided at the last tick, or it was granted).
    #[doc(hidden)]
    pub fn grant_refusal(&self, slot: usize) -> Option<u8> {
        let (t, why) = self.grant_why[slot];
        (t != u64::MAX && t + 1 == self.ticks && why != 0).then_some(why)
    }

    /// A measure (L2): the lane change slot `slot` wanted at its last decide (-1, 0, +1,
    /// whether or not it was safe) and the movement it requested (`NONE`: none).
    #[doc(hidden)]
    pub fn debug_want(&self, slot: usize) -> (i8, u32) {
        self.next
            .get(slot)
            .map_or((0, NONE), |n| (n.want, n.req_mov))
    }

    /// A measure (J6): the movement a vehicle would take beyond the exit lane of movement
    /// `m` asked from its frontier (its route's next junction), or `NONE`.
    #[doc(hidden)]
    pub fn movement_beyond(&self, slot: usize, m: u32) -> u32 {
        let v = &self.veh[slot];
        let mv = &self.net.movements[m as usize];
        let ix = v.route_pos as usize + v.ncommit as usize;
        let len = v.route_len as usize;
        if ix + 2 >= len {
            return NONE;
        }
        let next2 = if ix + 3 < len {
            self.routes[slot][ix + 3]
        } else {
            NONE
        };
        follow::choose_movement(&self.net, mv.to_lane, self.routes[slot][ix + 2], next2)
    }

    /// K4: count the launch test's outcomes per origin building (call after the network is
    /// built; measures only).
    #[doc(hidden)]
    pub fn enable_launch_by_building(&mut self) {
        self.launch_by_building = vec![[[0; 7]; 2]; self.net.building_node.len()];
    }
    /// K4: the launch test's outcomes per origin building index, `[kerb, lot join][why]`.
    #[doc(hidden)]
    pub fn launch_by_building(&self) -> &[[[u32; 7]; 2]] {
        &self.launch_by_building
    }
    #[doc(hidden)]
    pub fn short_exit_trace(&self) -> &[bool] {
        &self.short_exit_trace
    }
    pub fn delivery_trace(&self) -> &[DeliveryRecord] {
        &self.delivery_trace
    }
    pub fn route_trace(&self) -> &[RouteRecord] {
        &self.route_trace
    }
    /// CONTRACT 27.13 (c), for a checker: every road lane's length as the step uses it, in
    /// the form of 12.10's lengths (a vehicle further along a lane than this is past its end).
    #[doc(hidden)]
    pub fn road_lane_lengths(&self) -> traffic_contract::embedded::LaneLengths {
        let net = &self.net;
        let mut roads = Vec::new();
        for node in 0..net.node_lanes.len() {
            let direction = if node % 2 == 0 {
                traffic_contract::Direction::AToB
            } else {
                traffic_contract::Direction::BToA
            };
            for k in 0..net.node_lanes[node] {
                roads.push(traffic_contract::embedded::RoadLaneLength {
                    segment: net.node_segment[node],
                    direction,
                    lane: k,
                    length_m: net.lanes[(net.node_lane0[node] + u32::from(k)) as usize].length,
                });
            }
        }
        traffic_contract::embedded::LaneLengths {
            roads,
            turns: Vec::new(),
        }
    }
    /// A measure (K2): the lane change vehicle `slot` wants (-1, 0, 1) and why it may not
    /// make it now (`follow::lane_change_refusal`: 0 it may, 1 inserted this tick, 2
    /// promises, 3 room reserved at the start, 4 the follower, 5 the leader; 6 a crossing in use;
    /// 7 a holder behind that cannot stop, K20; 8 past the new lane's end, 27.13; `u8::MAX`: no
    /// such lane), and the vehicle concerned.
    #[doc(hidden)]
    pub fn lane_want(&self, slot: usize) -> (i8, u8, u32) {
        let want = self.next[slot].want;
        let v = &self.veh[slot];
        if want == 0 || v.lane == NONE {
            return (want, u8::MAX, NONE);
        }
        let lane = &self.net.lanes[v.lane as usize];
        let k = i32::from(lane.lane_no) + i32::from(want);
        if lane.node == NONE || k < 0 || k >= i32::from(self.net.node_lanes[lane.node as usize]) {
            return (want, u8::MAX, NONE);
        }
        let target = self.net.lane_of(lane.node, k as u8);
        let (why, who) = follow::lane_change_refusal(&self.ctx(), slot, target);
        (want, why, who)
    }
    /// A bench's reader that drains the route trace each frame (keeps its capacity).
    #[doc(hidden)]
    pub fn clear_route_trace(&mut self) {
        self.route_trace.clear();
    }
    /// D1: where fresh destination choices went, and why earlier ids were passed over.
    pub fn choice_stats(&self) -> ChoiceStats {
        self.choice_stats
    }
    /// CONTRACT 26.4: the network gives per-destination sets of road types and the rules'
    /// planner does not apply them (the Tabled and Targeted planners). Such a step must not
    /// be run: its routes would leave the sets.
    pub fn sets_unapplied(&self) -> bool {
        self.net.dest_mask.iter().any(|&m| m != u64::MAX) && !self.rules.planner.applies_sets()
    }
    pub fn route_stats(&self) -> RouteStats {
        self.route_stats
    }

    /// CONTRACT 22.14 (K17): the crossings' counters.
    pub fn turn_stats(&self) -> &TurnStats {
        &self.turn_stats
    }

    pub fn cross_stats(&self) -> &CrossStats {
        &self.cross_stats
    }

    /// CONTRACT 22.14 (K17): each crossing's curve (`Place::Crossing`'s `crossing`), as a
    /// polyline in metres, and the lanes it crosses as (segment index, direction 0 a to b,
    /// lane number) with the zone on that lane and on the crossing, metres.
    pub fn crossing_curve(&self, crossing: u32) -> &[[f32; 3]] {
        let c = &self.net.crossings[crossing as usize];
        self.net.lane_pts(c.lane).0
    }

    /// The number of crossings (`crossing_curve`).
    pub fn crossing_count(&self) -> usize {
        self.net.crossings.len()
    }
    /// E10 (measures): the plan jobs left waiting at the last tick by `plan_budget`.
    pub fn plans_waiting(&self) -> u32 {
        self.stats.plans_waiting
    }
    /// Replays and diagnostics: the front vehicle of every lane of segment id `segment`
    /// (both directions), each as [`Core::debug_trip`].
    #[doc(hidden)]
    pub fn debug_segment(&self, segment: u32) -> String {
        let mut o = String::new();
        let Some(si) = self.net.segment_ids.iter().position(|&x| x == segment) else {
            return format!("segment {segment}: not found");
        };
        for node in [2 * si as u32, 2 * si as u32 + 1] {
            for k in 0..self.net.node_lanes[node as usize] {
                let lane = self.net.lane_of(node, k);
                if let Some(&x) = self.lists.lane(lane).first() {
                    o += &format!(
                        "-- node {node} lane {lane} (lane {k}): {} vehicles
",
                        self.lists.lane(lane).len()
                    );
                    o += &self.debug_trip(self.veh[x as usize].trip.trip.0);
                }
            }
        }
        o
    }

    /// Replays and diagnostics: building id `building`'s kerb (node, kerb lane, offset) and
    /// what stands in the way of a launch there: the lane's insertion envelope, the room
    /// promised at its start, the vehicles on it, and its trips still waiting with their holds.
    #[doc(hidden)]
    pub fn debug_building(&self, building: u32) -> String {
        use std::fmt::Write as _;
        let mut o = String::new();
        let Ok(k) = self
            .net
            .building_ids
            .binary_search_by_key(&building, |x| x.0)
        else {
            return format!("building {building}: not found");
        };
        let bi = self.net.building_ids[k].1 as usize;
        let node = self.net.building_node[bi];
        if node == NONE {
            return format!("building {building}: no kerb");
        }
        let lane = self
            .net
            .lane_of(node, self.net.node_lanes[node as usize] - 1);
        let ln = &self.net.lanes[lane as usize];
        let _ = writeln!(
            o,
            "tick {} building {building}: node {node} kerb lane {lane} length {:.2} kerb offset {:.2}; incoming {:.2} reserved {:.2}, last insertion tick {}",
            self.ticks,
            ln.length,
            self.net.building_offset[bi],
            self.lists.incoming[lane as usize],
            self.lists.reserved[lane as usize],
            self.lists.insert_tick[lane as usize]
        );
        for &x in self.lists.lane(lane) {
            let v = &self.veh[x as usize];
            let _ = writeln!(
                o,
                "  on lane: trip {} s {:.2} v {:.2} len {:.1} hold {:?}",
                v.trip.trip.0, v.s, v.v, v.trip.vehicle.length_m, v.hold
            );
        }
        let mut waiting = 0;
        for v in &self.veh {
            if v.phase == Phase::Waiting && v.origin as usize == bi {
                if waiting < 5 {
                    let _ = writeln!(
                        o,
                        "  waiting: trip {} len {:.1} seat {} route_len {} hold {:?}",
                        v.trip.trip.0, v.trip.vehicle.length_m, v.seat, v.route_len, v.hold
                    );
                }
                waiting += 1;
            }
        }
        let _ = writeln!(o, "  waiting in all: {waiting}");
        o
    }

    /// Replays and diagnostics: one trip's state inside the core, as text (its vehicle, its
    /// lane and what stands on it, its route, its grants and the junction ahead).
    #[doc(hidden)]
    pub fn debug_trip(&self, trip: u32) -> String {
        use std::fmt::Write as _;
        let mut o = String::new();
        let Some(i) = self
            .veh
            .iter()
            .position(|v| v.trip.trip.0 == trip && v.phase != Phase::Free)
        else {
            return format!("trip {trip}: not found");
        };
        let v = &self.veh[i];
        let _ = writeln!(o, "tick {} trip {trip} slot {i}: {v:?}", self.ticks);
        let _ = writeln!(o, "next: {:?}", self.next[i]);
        let _ = writeln!(o, "drive key: {:?}", self.drive_keys[i]);
        let rt = &self.routes[i][..v.route_len as usize];
        let _ = writeln!(o, "route nodes: {rt:?} (pos {})", v.route_pos);
        if v.phase == Phase::Driving && v.ncommit > 0 {
            // CONTRACT 16.7: each held grant as the give-back sees it.
            let tau = self.tick_s();
            let _ = writeln!(
                o,
                "give back from: {} pass cut {} grant_why {:?} flags {:#x}",
                self.give_back_from(i, tau),
                self.gb_cut[i],
                self.grant_why[i],
                v.flags
            );
            for c in 0..v.ncommit as usize {
                let m = v.commits[c];
                let mv = &self.net.movements[m as usize];
                let dist = self.line_dist_of_commit(i, c);
                let light = junction::approach_light(&self.net, &self.sig, mv.from_lane);
                let left = {
                    let j = &self.net.junctions[mv.junction as usize];
                    let node = self.net.lanes[mv.from_lane as usize].node;
                    if j.signal == NONE || node == NONE {
                        -1.0
                    } else {
                        self.sig[j.signal as usize].timers
                            [self.net.node_group[node as usize] as usize]
                    }
                };
                let _ = writeln!(
                    o,
                    "  s13 grant {c} mov {m} kind {:?} dist {dist:.2} light {light:?} left {left:.1} can_stop {} over {} factor {:.3} must_give_back {} stops_clear {} stands_clear {} released {}",
                    mv.kind,
                    junction::can_stop(&self.p, v, dist, tau),
                    junction::over_before_red(&self.net, &self.p, v, m, dist, (left - self.lights_age_s).max(0.0), tau, self.flow_on()),
                    junction::stop_factor(&self.p, v, dist),
                    junction::must_give_back(&self.net, &self.sig, &self.sig_hold, &self.p, v, m, dist, tau, self.lights_age_s, self.flow_on()),
                    junction::stops_clear(&self.net, &self.p, v, mv.from_lane),
                    junction::stands_clear(&self.net, &self.p, v, mv.from_lane),
                    junction::released(&self.net, &self.sig, &self.lane_front, &self.p, v, m, dist, tau, self.flow_on()),
                );
            }
        }
        if v.phase == Phase::Driving {
            let ln = &self.net.lanes[v.lane as usize];
            let _ = writeln!(o, "lane {}: {ln:?}", v.lane);
            if !ln.is_box() {
                let n = ln.node as usize;
                let _ = writeln!(
                    o,
                    "node {n}: control {:?}, lanes {}, group {}, junction {}",
                    self.net.node_control[n],
                    self.net.node_lanes[n],
                    self.net.node_group[n],
                    ln.junction
                );
                let req = self.next[i].req_mov;
                let beyond = if req == NONE {
                    NONE
                } else {
                    self.net.movements[req as usize].to_lane
                };
                for lx in [v.lane, beyond] {
                    if lx == NONE {
                        continue;
                    }
                    if lx != v.lane {
                        let bn = self.net.lanes[lx as usize].node as usize;
                        let bj = &self.net.junctions[self.net.lanes[lx as usize].junction as usize];
                        let light = (bj.signal != NONE).then(|| {
                            self.sig[bj.signal as usize].lights[self.net.node_group[bn] as usize]
                        });
                        let _ = writeln!(
                            o,
                            "  beyond the requested movement, lane {lx} (length {:.2}), node {bn}: control {:?}, light {light:?}:",
                            self.net.lanes[lx as usize].length,
                            self.net.node_control[bn]
                        );
                    }
                    for &m in self.net.movements_of_lane(lx) {
                        let mv = &self.net.movements[m as usize];
                        let _ = writeln!(
                        o,
                        "  movement {m}: to node {} lane {} via box {} kind {:?}; occupants {}, exit room {:.2}, reserved {:.2}, conflicts held {:?}",
                        self.net.edge_to[mv.edge as usize],
                        mv.to_lane,
                        mv.lane,
                        mv.kind,
                        self.lists.occupants[m as usize],
                        junction::exit_room(&self.net, &self.veh, &self.lists, mv.to_lane),
                        self.lists.reserved[mv.to_lane as usize],
                        self.net
                            .conflicts_of(m)
                            .iter()
                            .filter(|&&c| self.lists.occupants[c as usize] != 0)
                            .collect::<Vec<_>>()
                    );
                        for (k, h) in self.veh.iter().enumerate() {
                            if h.phase == Phase::Driving
                                && (h.lane == mv.lane
                                    || h.rear_mov == m
                                    || h.commits[..h.ncommit as usize].contains(&m))
                            {
                                let _ = writeln!(
                                    o,
                                    "    holds it: trip {} slot {k} lane {} s {:.2} v {:.3} len {:.1} stand {:.0} s commits {:?} rear_mov {} flags {}",
                                    h.trip.trip.0, h.lane, h.s, h.v, h.trip.vehicle.length_m, h.stand_s, &h.commits[..h.ncommit as usize], h.rear_mov, h.flags
                                );
                            }
                        }
                        for &c in self.net.conflicts_of(m) {
                            if self.lists.occupants[c as usize] == 0 {
                                continue;
                            }
                            for (k, h) in self.veh.iter().enumerate() {
                                if h.phase == Phase::Driving
                                    && (h.rear_mov == c
                                        || h.commits[..h.ncommit as usize].contains(&c))
                                {
                                    let hl = &self.net.lanes[h.lane as usize];
                                    let _ = writeln!(
                                    o,
                                    "    holder of {c}: trip {} slot {k} lane {} (box {}, node {}, len {:.2}) s {:.2} v {:.3} len {:.1} stand {:.0} s commits {:?} rear_mov {} flags {}",
                                    h.trip.trip.0, h.lane, hl.is_box(), hl.node, hl.length, h.s, h.v, h.trip.vehicle.length_m, h.stand_s, &h.commits[..h.ncommit as usize], h.rear_mov, h.flags
                                );
                                }
                            }
                        }
                        let ex = self.lists.lane(mv.to_lane);
                        for &x in &ex[ex.len().saturating_sub(3)..] {
                            let xv = &self.veh[x as usize];
                            let _ = writeln!(
                            o,
                            "    exit lane tail: trip {} lane {} s {:.2} v {:.3} len {:.1} stand {:.0} s",
                            xv.trip.trip.0,
                            xv.lane,
                            xv.s,
                            xv.v,
                            xv.trip.vehicle.length_m,
                            xv.stand_s
                        );
                        }
                    }
                }
            }
            for &x in self.lists.lane(v.lane) {
                let xv = &self.veh[x as usize];
                let _ = writeln!(
                    o,
                    "  on lane: trip {} s {:.2} v {:.3} len {:.1} stand {:.0} s flags {} ncommit {}",
                    xv.trip.trip.0,
                    xv.s,
                    xv.v,
                    xv.trip.vehicle.length_m,
                    xv.stand_s,
                    xv.flags,
                    xv.ncommit
                );
            }
            // K5: the gap view of its request, against this tick's requests (`reqs` keeps
            // them until the next tick's are gathered).
            let req = self.next[i].req_mov;
            if req != NONE {
                let own = self.reqs.iter().find(|r| r.veh as usize == i);
                let mv = &self.net.movements[req as usize];
                let _ = writeln!(
                    o,
                    "gap view: movement {req} kind {:?} class {} at_yield {} conflicts apply {}; its request this tick {:?}; gap_accept_s {} yield_lift_s {} stop_zone_m {} req_dist {:.2}",
                    mv.kind,
                    junction::class_of(&self.net, &self.sig, req),
                    junction::at_yield(&self.net, req),
                    junction::conflicts_apply(&self.net, &self.p, req),
                    own,
                    self.p.gap_accept_s,
                    self.p.yield_lift_s,
                    self.p.stop_zone_m,
                    self.next[i].req_dist
                );
                if let Some(r) = own {
                    o.push_str(&self.explain_grant(i, r));
                }
                for &c in self.net.conflicts_of(req) {
                    let cm = &self.net.movements[c as usize];
                    let fl = &self.net.lanes[cm.from_lane as usize];
                    let _ = writeln!(
                        o,
                        "  conflict {c}: from lane {} (node {}, junction {}) to lane {} kind {:?} class {} occupants {}",
                        cm.from_lane,
                        fl.node as i64,
                        fl.junction as i64,
                        cm.to_lane,
                        cm.kind,
                        junction::class_of(&self.net, &self.sig, c),
                        self.lists.occupants[c as usize]
                    );
                    for r in self.reqs.iter().filter(|r| r.mov == c) {
                        let rv = &self.veh[r.veh as usize];
                        let _ = writeln!(
                            o,
                            "    request: trip {} class {} eta {:.2} dist {:.2} | s {:.2} v {:.3} stand {:.0} hold {:?} flags {}",
                            r.trip, r.class, r.eta, r.dist, rv.s, rv.v, rv.stand_s, rv.hold, rv.flags
                        );
                    }
                }
            }
        }
        o
    }
    /// The planner's view of the network (measures: edge and junction numbers in the trace).
    pub fn graph(&self) -> rules::RoadGraph<'_> {
        self.net.graph()
    }
    /// A grant record for movement `m` of trip `trip`, if the trace is on and has room.
    pub(crate) fn push_grant(&mut self, trip: u32, kind: u8, m: u32) {
        if self.grant_trace.len() < self.grant_trace.capacity() {
            let mv = &self.net.movements[m as usize];
            self.grant_trace.push(GrantRecord {
                tick: self.ticks as u32,
                trip,
                kind,
                junction: mv.junction,
                turn: mv.turn,
            });
        }
    }

    pub(crate) fn push_trace(buf: &mut Vec<RouteRecord>, r: RouteRecord) {
        if buf.len() < buf.capacity() {
            buf.push(r);
        }
    }

    pub fn new(cfg: Config, rules: Rules) -> Self {
        Self::with_params(cfg, StepParams::default(), rules)
    }

    /// F1 (CONTRACT 24.2, diagnostics): switches the speed audit on (`Core::audit`). It
    /// changes nothing the step does.
    #[doc(hidden)]
    pub fn enable_speed_audit(&mut self) {
        let n = self.veh.len();
        self.audit.enable(n);
    }

    /// E10 step 1: counts the classes of the vehicle-ticks (`classes::ClassCount`); changes
    /// nothing in the state.
    pub fn enable_classes(&mut self) {
        let n = self.veh.len();
        self.classes.enable(n);
    }

    /// L1 point 1: switches the lane counters on (measures only).
    pub fn enable_lanes(&mut self) {
        let n = self.veh.len();
        self.lanes.enable(n, &self.net);
    }

    /// L1 point 1: the lane counters' report (after `lanes.finish`).
    pub fn lanes_report(&self, title: &str) -> String {
        let signalled = |node: u32| {
            let l = self.net.lane_of(node, 0);
            junction::approach_light(&self.net, &self.sig, l).is_some()
        };
        self.lanes.report(title, &self.net, &signalled)
    }

    /// L1 point 1: ends the lane counters' last minute.
    pub fn lanes_finish(&mut self) {
        self.lanes.finish(&self.net);
    }

    pub fn with_params(cfg: Config, mut p: StepParams, rules: Rules) -> Self {
        if p.stand_law {
            // CONTRACT 22.6 (0.28): where the law stops a vehicle for a line, computed.
            p.stand_clear_m =
                p.line_margin_m + follow::law_standing_gap(&*rules.following, cfg.tick_s as f32);
        }
        let n = cfg.max_vehicles;
        let tick_us = ((cfg.tick_s * 1e6).round() as u64).max(1);
        let mut out = Out {
            views: vec![Default::default(); n],
            events: Vec::with_capacity(p.events_capacity),
            census_types: Vec::with_capacity(MAX_TYPES),
            census_off: Vec::with_capacity(MAX_TYPES + 1),
            census_items: Vec::with_capacity(n),
            seg_items: Vec::with_capacity(n),
            box_items: Vec::with_capacity(n),
            lot_items: Vec::with_capacity(n),
            queue_items: Vec::with_capacity(n),
            ..Default::default()
        };
        out.census_off.push(0);
        let lists = Lists {
            order: Vec::with_capacity(n),
            lane_items: vec![NONE; n],
            list_pos: vec![0; n],
            types: Vec::with_capacity(MAX_TYPES),
            ..Default::default()
        };
        Core {
            pool: Pool::new(cfg.threads),
            failed: std::sync::atomic::AtomicBool::new(false),
            failure: std::sync::Mutex::new(None),
            tick_us,
            acc_us: 0,
            ticks: 0,
            calls: 0,
            veh: vec![Veh::default(); n],
            next: vec![Next::default(); n],
            grant_why: vec![(u64::MAX, 0); n],
            commit_mark: vec![0; n],
            hk_out: vec![state::Housekept::default(); n],
            gb_cut: vec![u8::MAX; n],
            up_nodes: Vec::with_capacity(UP_NODES),
            up_cands: Vec::with_capacity(UP_CANDS),
            up_full_scans: 0,
            req_out: vec![None; n],
            drive_keys: vec![DriveKey::STALE; n],
            routes: vec![[NONE; ROUTE_MAX]; n],
            free_slots: (0..n as u32).rev().collect(),
            ended: Vec::with_capacity(n),
            edit_age: u64::MAX,
            lists,
            jobs: Vec::with_capacity(p.plan_budget),
            scratch: Vec::new(),
            scratch2: Vec::new(),
            job_order: Vec::with_capacity(p.plan_budget),
            costs: CostTable::default(),
            refresh: Vec::new(),
            target_demand: Vec::new(),
            route_trace: Vec::new(),
            grant_trace: Vec::new(),
            delivery_trace: Vec::new(),
            launch_tally: LaunchTally::default(),
            launch_tally_origin: u32::MAX,
            launch_by_building: Vec::new(),
            grant_tally: GrantTally::default(),
            short_exit_trace: Vec::new(),
            short_exit_m: 0.0,
            breaker_grants: 0,
            route_stats: RouteStats::default(),
            choice_stats: ChoiceStats::default(),
            taken: Vec::new(),
            free: Vec::new(),
            group_ids: Vec::new(),
            sig: Vec::new(),
            sig_req: Vec::new(),
            sig_end: Vec::new(),
            sig_partner: Vec::new(),
            sig_through: Vec::new(),
            couple_holds: 0,
            sig_chain_hold_s: Vec::new(),
            sig_chain_clearing: Vec::new(),
            sig_chain_held: Vec::new(),
            chain_holds: 0,
            chain_hold_cap_hits: 0,
            sig_tally: [0.0; 4],
            sig_tally_max_s: f32::INFINITY,
            watch_junction_id: u32::MAX,
            watch_log: Vec::new(),
            watch_ix: u32::MAX,
            watch_cur: [[f32::NAN; 4]; 2],
            s9_window: (0.0, 0.0),
            sig_hold: Vec::new(),
            sig_presence: Vec::new(),
            sig_press: Vec::new(),
            sig_nodes_off: Vec::new(),
            sig_nodes: Vec::new(),
            nema: Vec::new(),
            nema_prot: Vec::new(),
            nema_ovl: Vec::new(),
            nema_stats: [0; 8],
            mov_cgt: Vec::new(),
            reqs: Vec::with_capacity(n),
            req_pre: Vec::with_capacity(n),
            mov_eta: Vec::new(),
            mov_class: Vec::new(),
            mov_stand: Vec::new(),
            mov_stand_class: Vec::new(),
            left_end_prot: Vec::new(),
            left_end_who: Vec::new(),
            left_end_shut: Vec::new(),
            left_end_used: Vec::new(),
            left_end_list: Vec::new(),
            left_end_stats: [0; 4],
            seam_swaps: 0,
            lane_front: Vec::new(),
            inputs: Vec::with_capacity(p.input_capacity),
            input_seq: 0,
            pose_prev: vec![Pose::default(); n],
            pose_cur: vec![Pose::default(); n],
            pose_fresh: vec![false; n],
            pose_key: vec![[NONE; 6]; n],
            ask_code: vec![0; n],
            out,
            times: PhaseTimes::default(),
            stats: StepStats::default(),
            tick_hashes: Vec::with_capacity(4096),
            plan_asks: Vec::with_capacity(n),
            pace_held: vec![0; n],
            events_seen: 0,
            event_clock: (0, SimTime(0)),
            phase_ns: [("", 0); 11],
            built: false,
            audit: audit::SpeedAudit::default(),
            classes: classes::ClassCount::default(),
            lanes: lanes::LaneCount::default(),
            tick_hook: None,
            behind_grants: [0; 2],
            hard_tally_on: false,
            hard_tally: [0; 80],
            hard_prev: Vec::new(),
            hard_samples: Vec::new(),
            lot_tally: [0; 18],
            lot_samples: Vec::new(),
            release_tally: [0; 12],
            release_counts: [0; 2],
            ulp_zeroed: 0,
            red_probe: Vec::new(),
            red_samples: Vec::new(),
            entry_log: Vec::new(),
            emb: embedded::Emb::default(),
            tick_route_before: 0,
            cfg,
            p,
            rules,
            release: rules::lot::ReleaseParams::default(),
            last_release: Vec::new(),
            exit_room: Vec::new(),
            launch_epoch: 0,
            lot_owed: Vec::new(),
            cross_free: Vec::new(),
            cross_meas: Vec::new(),
            cross_last: Vec::new(),
            cross_price: Vec::new(),
            cross_stats: CrossStats::default(),
            turn_free: Vec::new(),
            turn_meas: Vec::new(),
            turn_last: Vec::new(),
            turn_price: Vec::new(),
            turn_stats: TurnStats::default(),
            head_first_refusals: 0,
            plan_pace: FLOW_PLAN_PACE,
            lane_flow: lane_flow::ALL,
            pace: PlanPaceStats::default(),
            ring_refusals: 0,
            ring_refused_s: 0.0,
            ring_replan_skips: 0,
            join_give_backs: 0,
            lc_give_backs: 0,
            join_kept: 0,
            join_head_refusals: 0,
            standing_refusals: 0,
            standing_refused_s: 0.0,
            joins_pending: 0,
            join_tally: [0; 10],
            join_turn_refusals: 0,
            join_turn_lane: Vec::new(),
            join_plan_lane: vec![NONE; n],
            join_no_move: 0,
            join_no_move_plans: 0,
            req_since: vec![u64::MAX; n],
            req_last: vec![u64::MAX; n],
            cross_reach: vec![(u64::MAX, NONE); n],
            kerb_deliveries: 0,
            kerb_out_deliveries: 0,
            behind_give_backs: 0,
            lights_age_s: 0.0,
            s13_stops: [0; 2],
            s13_max_factor: 0.0,
            s13_kept: 0,
            s13_samples: Vec::with_capacity(64),
            s13_seen: vec![(NONE, NONE); n],
            lane_plan: None,
            head_replans: Vec::new(),
            let_stats: Vec::new(),
            head_dead: Vec::new(),
            net: Net::default(),
        }
    }

    /// The simulated time at the last tick boundary.
    pub fn now(&self) -> SimTime {
        SimTime(self.ticks * self.tick_us)
    }

    pub fn tick_s(&self) -> f32 {
        self.cfg.tick_s as f32
    }

    /// `(tick, hash)` of the state at every tick boundary of the last call, if
    /// `Config::record_tick_hashes`.
    pub fn tick_hashes(&self) -> &[(u64, u64)] {
        &self.tick_hashes
    }

    /// A hash of the whole tick state (vehicles in trip order, the book, the signals).
    /// Independent of slot numbers.
    pub fn state_hash(&self) -> u64 {
        let mut h: u64 = 0xcbf2_9ce4_8422_2325;
        let mut put = |x: u64| {
            h ^= x;
            h = h.wrapping_mul(0x0000_0100_0000_01b3);
            h ^= h >> 29;
        };
        put(self.ticks);
        for &i in &self.lists.order {
            let v = &self.veh[i as usize];
            put(v.trip.trip.0 as u64);
            put(v.phase as u64);
            put(v.lane as u64);
            put(v.s.to_bits() as u64);
            put(v.v.to_bits() as u64);
            put(v.odo.to_bits());
            put(v.seat as u64);
            put(v.ncommit as u64);
            for &m in &v.commits[..v.ncommit as usize] {
                put(m as u64);
            }
            put(v.route_pos as u64 | (v.route_len as u64) << 8);
            put(v.lat.to_bits() as u64);
            put(v.flags as u64);
        }
        for (k, t) in self.taken.iter().enumerate() {
            put((k as u64) << 32 | *t as u64);
        }
        for s in &self.sig {
            put(s.lights[0] as u64 | (s.lights[1] as u64) << 4);
            put(s.in_phase_s.to_bits() as u64);
        }
        h
    }

    /// One call: the ticks the accumulator allows, then the output. With an observer the
    /// poses are made at every tick and the output is shown at every tick boundary.
    fn run_call(
        &mut self,
        delta: SimDuration,
        host: &mut dyn Host,
        mut observer: Option<&mut dyn TickObserver>,
    ) {
        let t0 = Instant::now();
        self.times = PhaseTimes::default();
        self.stats.plan_wait_max_s = 0.0;
        self.calls += 1;
        // Events of the last call go; events made between calls (a road edit) stay.
        self.out
            .events
            .drain(..self.events_seen.min(self.out.events.len()));
        self.tick_hashes.clear();
        // Inputs in time order (stable on submission order).
        self.inputs.sort_unstable_by_key(|x| (x.at, x.seq));
        self.acc_us += delta.0;
        let n = self.acc_us / self.tick_us;
        for k in 0..n {
            self.tick(host, observer.is_some() || k + 2 >= n);
            if self.cfg.record_tick_hashes && self.tick_hashes.len() < self.tick_hashes.capacity() {
                let h = self.state_hash();
                self.tick_hashes.push((self.ticks, h));
            }
            if let Some(o) = observer.as_deref_mut() {
                output::build(self, 0.0);
                o.tick(&output::view(self));
            }
        }
        self.acc_us -= n * self.tick_us;
        self.times.ticks = n as u32;
        let tp = Instant::now();
        let alpha = self.acc_us as f32 / self.tick_us as f32;
        output::build(self, alpha);
        self.times.poses_ns += tp.elapsed().as_nanos() as u64;
        self.times.fine_ns[15] += tp.elapsed().as_nanos() as u64;
        self.events_seen = self.out.events.len();
        self.times.total_ns = t0.elapsed().as_nanos() as u64;
        let t = &self.times;
        self.phase_ns = [
            ("routing", t.routing_ns),
            ("following", t.following_ns),
            ("commit", t.commit_ns),
            ("junctions", t.junctions_ns),
            ("signals", t.signals_ns),
            ("lists", t.lists_ns),
            ("poses", t.poses_ns),
            ("refresh", t.refresh_ns),
            ("turns", t.turns_ns),
            // Inputs, job scheduling, housekeeping: the rest of the call.
            (
                "other",
                t.total_ns.saturating_sub(
                    t.routing_ns
                        + t.refresh_ns
                        + t.turns_ns
                        + t.following_ns
                        + t.commit_ns
                        + t.junctions_ns
                        + t.signals_ns
                        + t.lists_ns
                        + t.poses_ns,
                ),
            ),
            // Not a phase: the call's worst tick of routing + refresh + turns.
            ("route worst tick", t.route_worst_tick_ns),
        ];
    }

    fn push_event(&mut self, event: Event) {
        if self.out.events.len() < self.out.events.capacity() {
            self.out.events.push(TimedEvent {
                at: self.event_clock.1,
                tick: self.event_clock.0,
                event,
            });
        } else {
            self.stats.events_dropped += 1;
        }
    }

    fn push_input(&mut self, at: SimTime, kind: InputKind) -> Result<(), StepError> {
        if self.inputs.len() >= self.inputs.capacity() {
            return Err(StepError::QueueFull);
        }
        self.inputs.push(Input {
            at: at.0,
            seq: self.input_seq,
            kind,
        });
        self.input_seq += 1;
        Ok(())
    }

    fn type_index(&mut self, id: VehicleTypeId) -> u16 {
        if let Some(k) = self.lists.types.iter().position(|&t| t == id.0) {
            return k as u16;
        }
        if self.lists.types.len() < MAX_TYPES {
            self.lists.types.push(id.0);
            self.out.census_types.push(id);
            return (self.lists.types.len() - 1) as u16;
        }
        (MAX_TYPES - 1) as u16
    }

    fn signal_index(&self, junction: u32) -> Option<usize> {
        let j = self.net.junctions.get(junction as usize)?;
        (j.signal != NONE).then_some(j.signal as usize)
    }

    /// Gives a vehicle's seat back (event, book).
    fn return_seat(&mut self, i: usize) {
        let g = self.veh[i].seat;
        if g == NONE {
            return;
        }
        self.veh[i].seat = NONE;
        if let Some(t) = self.taken.get_mut(g as usize) {
            *t = t.saturating_sub(1);
        }
        let trip = self.veh[i].trip.trip;
        self.push_event(Event::SeatReturned {
            trip,
            seat_group: SeatGroupId(self.group_ids[g as usize]),
        });
    }

    /// Lets go of everything a driving vehicle holds on the road (grants, its box, the room
    /// promised in exit lanes). Its list entry dies at the next list rebuild.
    fn release_road(&mut self, i: usize) {
        let v = self.veh[i];
        let len = junction::promise_m(&self.p, &v);
        if v.phase != Phase::Driving {
            return;
        }
        let cur = self.net.lanes[v.lane as usize];
        if cur.is_box() {
            self.release_mov(cur.movement);
            let to = self.net.movements[cur.movement as usize].to_lane as usize;
            self.lists.reserved[to] = (self.lists.reserved[to] - len).max(0.0);
        }
        if v.rear_mov != NONE {
            self.release_mov(v.rear_mov);
        }
        if v.flags & flag::EMB_REAR_UNKNOWN != 0 {
            self.emb_rear_hold(v.lane, false);
            self.veh[i].flags &= !flag::EMB_REAR_UNKNOWN;
        }
        self.release_rear_up(i, false);
        for &m in &v.commits[..v.ncommit as usize] {
            self.release_mov(m);
            let to = self.net.movements[m as usize].to_lane as usize;
            self.lists.reserved[to] = (self.lists.reserved[to] - len).max(0.0);
        }
        let w = &mut self.veh[i];
        w.ncommit = 0;
        w.rear_mov = NONE;
        // Every upstream rear hold let go above; off the road, no record is kept.
        w.clear_rear_up();
        w.flags &= !(flag::RELEASED | flag::RELEASED_BEHIND | flag::RTOR_GRANT);
    }

    /// Whether a vehicle whose rear is still in a box further back than its
    /// `rear_mov`'s keeps that box held (`Veh::rear_up`): under the flow pack. With it off the
    /// step lets that box go as its front leaves the second box, bit for bit as before: the
    /// case is real in the classic runs (the dataset has 0.5 m boxes after 4 m links, and a
    /// 7 m car out of one has its rear in the box before), so holding it there moves the
    /// classic digests (`vectors.rs`' `own_routes_day_a` from its frame 3), which must not move.
    #[inline]
    pub(crate) fn upstream_rear_hold(&self) -> bool {
        self.flow_on()
    }

    /// Vehicle `i` keeps holding, as its upstream rear hold, movement `mov` (its `rear_mov`
    /// until now, whose box its rear has not left as its front leaves a second box) or the
    /// movements into road lane `lane` (its rear not known, as its front goes on into a box),
    /// until its odometer reaches `at`. What is held stays counted as it was (`rear_mov`'s
    /// count moves to the slot; the lane's hold stays). Each hold has a slot of its own
    /// (`Veh::rear_up`, `REAR_UP_MAX` of them, no heap): a free slot is taken (one never used
    /// first, then the one whose kept record is oldest); with none free, the holds whose rear
    /// has already left their box are let go first, and only with every slot still genuinely
    /// held is the oldest (the furthest back, let go first anyway) given up for it.
    pub(crate) fn hold_rear_up(&mut self, i: usize, mov: u32, lane: u32, at: f64) {
        debug_assert!((mov == NONE) != (lane == NONE));
        let k = match self.rear_up_free_slot(i) {
            Some(k) => k,
            None => {
                let v = self.veh[i];
                for k in 0..REAR_UP_MAX {
                    if v.rear_up_is_held(k) && v.odo >= v.rear_up[k].at {
                        self.release_rear_up_slot(i, k, true);
                    }
                }
                match self.rear_up_free_slot(i) {
                    Some(k) => k,
                    None => {
                        let k = (0..REAR_UP_MAX)
                            .min_by(|&a, &b| v.rear_up[a].at.total_cmp(&v.rear_up[b].at))
                            .unwrap_or(0);
                        self.release_rear_up_slot(i, k, true);
                        self.emb.stats.rear_up_evicted += 1;
                        k
                    }
                }
            }
        };
        let w = &mut self.veh[i];
        w.rear_up[k] = RearUp { at, mov, lane };
        w.rear_up_held |= 1 << k;
    }

    /// A slot of vehicle `i`'s upstream rear holds not held: one never used first, else the
    /// one with the oldest kept record (`None`: every slot held).
    fn rear_up_free_slot(&self, i: usize) -> Option<usize> {
        let v = &self.veh[i];
        let free = (0..REAR_UP_MAX).filter(|&k| !v.rear_up_is_held(k));
        free.clone()
            .find(|&k| v.rear_up[k].is_empty())
            .or_else(|| free.min_by(|&a, &b| v.rear_up[a].at.total_cmp(&v.rear_up[b].at)))
    }

    /// Lets go of vehicle `i`'s upstream rear hold in slot `k` (if held), with the clear in the
    /// grant log if `log`. Its record stays (for a kept relocation back, `emb_move_back`).
    pub(crate) fn release_rear_up_slot(&mut self, i: usize, k: usize, log: bool) {
        let v = self.veh[i];
        if !v.rear_up_is_held(k) {
            return;
        }
        let r = v.rear_up[k];
        if r.mov != NONE {
            if log {
                self.push_grant(v.trip.trip.0, grant_kind::CLEAR, r.mov);
            }
            self.release_mov(r.mov);
        }
        if r.lane != NONE {
            self.emb_rear_hold(r.lane, false);
        }
        self.veh[i].rear_up_held &= !(1 << k);
    }

    /// Lets go of every upstream rear hold of vehicle `i` (`Veh::rear_up`), each with its clear
    /// in the grant log if `log`. The records stay (see `release_rear_up_slot`).
    pub(crate) fn release_rear_up(&mut self, i: usize, log: bool) {
        for k in 0..REAR_UP_MAX {
            self.release_rear_up_slot(i, k, log);
        }
    }

    fn release_mov(&mut self, m: u32) {
        let o = &mut self.lists.occupants[m as usize];
        *o = o.saturating_sub(1);
    }

    /// Ends a trip: off the road, seat back. The record stays readable (Ended) until the
    /// host removes the trip (section 4.4).
    fn end_vehicle(&mut self, i: usize) {
        // The pacing's held count goes with the trip (ended, cancelled).
        if let Some(h) = self.pace_held.get_mut(i) {
            *h = 0;
        }
        self.release_road(i);
        let ask = self.veh[i].ask_lane;
        if ask != NONE && self.lists.let_in[ask as usize].slot == i as u32 {
            self.lists.let_in[ask as usize] = crate::state::LetIn::NONE;
        }
        if self.veh[i].flags & state::flag::EMB_HOST_OVERLAP != 0 {
            self.emb.exempt = self.emb.exempt.saturating_sub(1);
        }
        if let Some(r) = self.cross_reach.get_mut(i) {
            *r = (u64::MAX, NONE);
        }
        if let Some(l) = self.join_plan_lane.get_mut(i) {
            *l = NONE;
        }
        if let Some(s) = self.s13_seen.get_mut(i) {
            *s = (NONE, NONE);
        }
        self.return_seat(i);
        let v = &mut self.veh[i];
        v.phase = Phase::Ended;
        v.flags = 0;
        self.ended.push(i as u32);
    }

    /// Frees a slot for a new trip (the host removed its trip).
    fn free_slot(&mut self, i: usize) {
        if let Some(k) = self.ended.iter().position(|&e| e as usize == i) {
            self.ended.swap_remove(k);
        }
        self.veh[i].phase = Phase::Free;
        self.out.views[i] = Default::default();
        // A reused slot starts with no held count.
        if let Some(h) = self.pace_held.get_mut(i) {
            *h = 0;
        }
        self.free_slots.push(i as u32);
    }

    fn cancel(&mut self, i: usize, reason: CancelReason) {
        let trip = self.veh[i].trip.trip;
        self.end_vehicle(i);
        self.push_event(Event::Cancelled { trip, reason });
        self.stats.cancelled += 1;
    }

    fn insert_order(&mut self, i: u32) {
        let key = (self.veh[i as usize].trip.trip.0, i);
        let veh = &self.veh;
        let pos = self
            .lists
            .order
            .partition_point(|&x| (veh[x as usize].trip.trip.0, x) < key);
        self.lists.order.insert(pos, i);
    }

    fn compact_order(&mut self) {
        let veh = &self.veh;
        self.lists.order.retain(|&i| {
            matches!(
                veh[i as usize].phase,
                Phase::Waiting | Phase::Driving | Phase::InLot
            )
        });
    }
}

impl TrafficStep for Core {
    fn rebuild(&mut self, network: &Network) {
        edit::rebuild(self, network);
    }

    fn add_trip(&mut self, at: SimTime, trip: &TripSpec) -> Result<VehicleSlot, StepError> {
        if !self.built {
            return Err(StepError::BadInput);
        }
        if self.inputs.len() >= self.inputs.capacity() {
            return Err(StepError::QueueFull);
        }
        let Some(slot) = self.free_slots.pop() else {
            return Err(StepError::Full);
        };
        let type_ix = self.type_index(trip.vehicle.id);
        let mut cand = [NONE; traffic_contract::MAX_CANDIDATES];
        let ncand = (trip.candidate_count as usize).min(traffic_contract::MAX_CANDIDATES);
        for (k, c) in cand.iter_mut().enumerate().take(ncand) {
            *c = self.net.dest_index(trip.candidates[k].0);
        }
        self.next[slot as usize] = Next::idle();
        self.drive_keys[slot as usize] = DriveKey::STALE;
        // CONTRACT 22.3 (`start_as_given`): the start place the host gives. A lot of another
        // building: that building's queue and exits (if it has any); the kerb: its own
        // building's kerb as given.
        let mut origin = self.net.building_index(trip.origin.0);
        let mut flags = 0;
        if self.p.start_as_given && origin != NONE {
            match trip.start {
                traffic_contract::TripStart::Own => {}
                traffic_contract::TripStart::Kerb => {
                    if self.net.building_kerb_node[origin as usize] != NONE {
                        flags = flag::KERB_START;
                    }
                }
                traffic_contract::TripStart::Lot(b) => {
                    let bi = self.net.building_index(b.0);
                    if bi != NONE && !self.net.exits_of(bi).is_empty() {
                        origin = bi;
                    }
                }
            }
        }
        // CONTRACT 26.6: a lot start whose lot has no exit the first id's set admits starts
        // at its given first place (the segment and direction of its first sighting), as from
        // the kerb, at the point of that road nearest the lot's first exit.
        let (mut start_node, mut start_off) = (NONE, 0.0);
        if origin != NONE && flags & flag::KERB_START == 0 && ncand > 0 {
            let ex = self.net.exits_of(origin);
            let mask = self.net.trip_mask(&cand[..1], NONE);
            let admitted = ex.iter().any(|&e| {
                self.net
                    .admits(self.net.lot_lanes[e as usize].join_node, mask)
            });
            if !ex.is_empty() && !admitted {
                let given = trip.start_on.and_then(|(seg, dir)| {
                    let si = self.net.segment_ids.iter().position(|&x| x == seg.0)?;
                    let node = net::Net::node_of(si, dir);
                    let lanes = self.net.node_lanes[node as usize];
                    (lanes > 0 && self.net.admits(node, mask)).then_some((node, lanes))
                });
                if let Some((node, lanes)) = given {
                    let ll = self.net.lot_lanes[ex[0] as usize];
                    let jl = self
                        .net
                        .lane_of(ll.join_node, self.net.node_lanes[ll.join_node as usize] - 1);
                    let (p, _) = self.net.point_at(jl, ll.join_off);
                    start_node = node;
                    start_off = self.net.nearest_s(self.net.lane_of(node, lanes - 1), p);
                    flags |= flag::GIVEN_START;
                }
            }
        }
        let trip = *trip;
        self.veh[slot as usize] = Veh {
            phase: Phase::Scheduled,
            trip,
            cand,
            ncand: ncand as u8,
            origin,
            type_ix,
            at,
            flags,
            start_node,
            start_off,
            ..Veh::default()
        };
        self.push_input(at, InputKind::Activate(slot))?;
        Ok(VehicleSlot(slot))
    }

    fn remove_trip(&mut self, at: SimTime, slot: VehicleSlot) -> Result<(), StepError> {
        let Some(v) = self.veh.get(slot.0 as usize) else {
            return Ok(()); // section 4.4: unknown, a no-op
        };
        match v.phase {
            Phase::Free => Ok(()),
            // Section 4.4: removing an ended trip frees the record.
            Phase::Ended => {
                self.free_slot(slot.0 as usize);
                Ok(())
            }
            // Nothing changes before `at`: state must not depend on when the host called.
            _ => {
                let trip = v.trip.trip.0;
                self.push_input(at, InputKind::Remove(slot.0, trip))
            }
        }
    }

    fn set_free_seats(&mut self, at: SimTime, group: u32, free: u32) -> Result<(), StepError> {
        if group as usize >= self.free.len() {
            return Err(StepError::UnknownId);
        }
        self.push_input(at, InputKind::Seats(group, free))
    }

    fn signal_request(
        &mut self,
        junction: u32,
        group: u8,
        f: RequestFlags,
    ) -> Result<(), StepError> {
        if self.signal_index(junction).is_none() || group > 1 {
            return Err(StepError::UnknownId);
        }
        // Section 6.2: read at the first tick of the next call.
        self.push_input(self.now(), InputKind::SignalRequest(junction, group, f.0))
    }

    fn signal_end_now(&mut self, junction: u32, group: u8) -> Result<(), StepError> {
        if self.signal_index(junction).is_none() || group > 1 {
            return Err(StepError::UnknownId);
        }
        self.push_input(self.now(), InputKind::SignalEnd(junction, group))
    }

    fn set_box_hold(&mut self, junction: u32, hold: bool) -> Result<(), StepError> {
        if self.signal_index(junction).is_none() {
            return Err(StepError::UnknownId);
        }
        self.push_input(self.now(), InputKind::Hold(junction, hold))
    }

    fn step(&mut self, delta: SimDuration, host: &mut dyn Host) {
        self.run_call(delta, host, None);
    }

    fn step_observed(
        &mut self,
        delta: SimDuration,
        host: &mut dyn Host,
        observer: &mut dyn TickObserver,
    ) {
        self.run_call(delta, host, Some(observer));
    }

    fn config(&self) -> StepConfig {
        StepConfig {
            tick_s: self.cfg.tick_s,
            seed: self.cfg.seed,
            threads: self.cfg.threads,
            max_vehicles: self.cfg.max_vehicles,
        }
    }

    fn output(&self) -> StepOutput<'_> {
        output::view(self)
    }

    fn export_records(&self, out: &mut Vec<VehicleRecord>) {
        for &i in &self.lists.order {
            let v = &self.veh[i as usize];
            let view = &self.out.views[i as usize];
            out.push(VehicleRecord {
                trip: v.trip,
                state: view.state,
                place: view.place,
                speed_m_s: v.v,
                seat: (v.seat != NONE).then(|| SeatGroupId(self.group_ids[v.seat as usize])),
            });
        }
    }

    fn import_records(&mut self, records: &[VehicleRecord]) -> Result<(), StepError> {
        // Proposal (OPEN 9.3): every record waits at its origin and plans again; a held
        // seat is kept when the book has room.
        let now = self.now();
        for r in records {
            if matches!(r.state, VehicleState::Free | VehicleState::Ended) {
                continue;
            }
            let slot = self.add_trip(now, &r.trip)?;
            if let Some(g) = r.seat {
                if let Some(gi) = self.group_ids.iter().position(|&x| x == g.0) {
                    if self.taken[gi] < self.free[gi] {
                        self.taken[gi] += 1;
                        self.veh[slot.0 as usize].seat = gi as u32;
                    }
                }
            }
        }
        Ok(())
    }
}

impl Core {
    /// Diagnostics (E16): live `(order.len(), free_slots.len())` and current `emb.exempt` count.
    #[doc(hidden)]
    pub fn emb_slot_counts(&self) -> (usize, usize) {
        (self.lists.order.len(), self.free_slots.len())
    }

    #[doc(hidden)]
    pub fn emb_exempt_count(&self) -> u32 {
        self.emb.exempt
    }

    /// Diagnostics (E16): exact heap capacity in bytes owned by `Core`'s vehicle, list, output,
    /// embedded, and signal/network containers (excluding `Net` geometry which is fixed per map).
    #[doc(hidden)]
    pub fn dynamic_heap_bytes(&self) -> usize {
        fn b<T>(v: &[T], cap: usize) -> usize {
            let _ = v;
            cap * std::mem::size_of::<T>()
        }
        macro_rules! cap_bytes {
            ($($v:expr),* $(,)?) => {
                0 $(+ b(&$v, $v.capacity()))*
            };
        }
        cap_bytes!(
            self.veh,
            self.next,
            self.drive_keys,
            self.gb_cut,
            self.up_nodes,
            self.up_cands,
            self.req_out,
            self.hk_out,
            self.commit_mark,
            self.routes,
            self.free_slots,
            self.ended,
            self.grant_why,
            self.req_since,
            self.req_last,
            self.cross_reach,
            self.s13_seen,
            self.s13_samples,
            self.pose_prev,
            self.pose_cur,
            self.pose_fresh,
            self.pose_key,
            self.ask_code,
            self.reqs,
            self.plan_asks,
            self.jobs,
            self.inputs,
            self.tick_hashes,
            self.hard_prev,
            self.hard_samples,
            self.lot_samples,
            self.red_probe,
            self.red_samples,
            self.entry_log,
            self.route_trace,
            self.grant_trace,
            self.delivery_trace,
            self.short_exit_trace,
            self.watch_log,
            // Lists
            self.lists.order,
            self.lists.lane_off,
            self.lists.lane_items,
            self.lists.fill_cur,
            self.lists.occupied,
            self.lists.list_pos,
            self.lists.last_exit,
            self.lists.last_exit_odo,
            self.lists.last_exit_trip,
            self.lists.last_exit_given,
            self.lists.last_exit_mov,
            self.lists.reserved,
            self.lists.incoming,
            self.lists.merge_front,
            self.lists.let_in,
            self.lists.insert_tick,
            self.lists.insert_src,
            self.lists.join_wait,
            self.lists.join_turn,
            self.lists.join_first,
            self.lists.road_wait,
            self.lists.road_first,
            self.lists.occupants,
            self.lists.node_vehicles,
            self.lists.node_standing,
            self.lists.node_oldest,
            self.lists.types,
            // Out
            self.out.views,
            self.out.seg_off,
            self.out.seg_items,
            self.out.box_off,
            self.out.box_items,
            self.out.seg_active,
            self.out.box_active,
            self.out.lot_off,
            self.out.lot_items,
            self.out.queue_off,
            self.out.queue_items,
            self.out.census_types,
            self.out.census_off,
            self.out.census_items,
            self.out.signals,
            self.out.events,
            // Signals & per-movement/node tables
            self.taken,
            self.free,
            self.group_ids,
            self.target_demand,
            self.sig,
            self.sig_req,
            self.sig_end,
            self.sig_partner,
            self.sig_through,
            self.sig_chain_hold_s,
            self.sig_chain_clearing,
            self.sig_chain_held,
            self.sig_hold,
            self.sig_presence,
            self.sig_press,
            self.sig_nodes_off,
            self.sig_nodes,
            self.nema,
            self.nema_prot,
            self.nema_ovl,
            self.mov_cgt,
            self.mov_eta,
            self.mov_class,
            self.mov_stand,
            self.mov_stand_class,
            self.left_end_prot,
            self.left_end_who,
            self.left_end_shut,
            self.left_end_used,
            self.left_end_list,
            self.lane_front,
            self.last_release,
            self.exit_room,
            self.lot_owed,
            self.cross_free,
            self.cross_meas,
            self.cross_last,
            self.cross_price,
            self.turn_free,
            self.turn_meas,
            self.turn_last,
            self.turn_price,
            self.join_turn_lane,
            self.head_replans,
            self.let_stats,
            self.head_dead,
        ) + self.emb.heap_bytes()
    }

    /// Flow pack: every vehicle in movement `a`'s box (body or rear) has its rear
    /// past `a`'s clear point against movement `b` (`Net::conflict_clear`).
    fn box_past(&self, a: u32, b: u32) -> bool {
        let mb = &self.net.movements[b as usize];
        let r = mb.conf_off as usize..(mb.conf_off + mb.conf_len) as usize;
        let Some(e) = r.clone().find(|&e| self.net.conflicts[e] == a) else {
            return false;
        };
        let x = self.net.conflict_clear[e];
        x.is_finite()
            && crate::junction::holders_past(&self.net, &self.lists, &self.veh, a, x).is_some()
    }

    /// Checks the step's own invariants (for tests): no two vehicles overlap along a lane or
    /// across a lane end, no two conflicting movements are both in use, and the box
    /// bookkeeping matches the vehicles. Returns the first violation found.
    pub fn check_invariants(&self) -> Result<(), String> {
        let eps = 1e-3;
        for l in 0..self.net.lanes.len() as u32 {
            let items: Vec<u32> = self
                .lists
                .lane(l)
                .iter()
                .copied()
                .filter(|&x| {
                    matches!(self.veh[x as usize].phase, Phase::Driving | Phase::InLot)
                        && self.veh[x as usize].lane == l
                })
                .collect();
            // CONTRACT 18.12: a vehicle the host put or handed over overlapping another counts
            // once it has been clear of every other.
            let exempt = |x: &Veh| x.flags & flag::EMB_HOST_OVERLAP != 0;
            // A front inside the body of any vehicle ahead on the lane, whoever its leader is
            // (behind a short vehicle the host put inside a long one, the long one's rear is
            // the one a follower can reach). The host's pair: a vehicle and its leader either
            // of which carries the host's mark (the host put or handed over one of them so);
            // beyond its leader, only a pair both of which carry it (2026-12-08).
            for (k, &y) in items.iter().enumerate() {
                let b = &self.veh[y as usize];
                for (q, &x) in items[..k].iter().enumerate() {
                    let a = &self.veh[x as usize];
                    let gap = a.s - a.trip.vehicle.length_m - b.s;
                    let hosts = if q + 1 == k {
                        exempt(a) || exempt(b)
                    } else {
                        exempt(a) && exempt(b)
                    };
                    if gap < -eps && !hosts {
                        return Err(format!(
                            "overlap on lane {l}: trip {} at {} and trip {} at {} (gap {gap})",
                            a.trip.trip.0, a.s, b.trip.trip.0, b.s
                        ));
                    }
                }
            }
            // The tail of the vehicle that left this lane last, against the lane's front.
            if let (Some(&front), Some((le, driven))) =
                (items.first(), self.lists.exit_leader(&self.veh, l))
            {
                let lv = &self.veh[le as usize];
                {
                    let me = &self.veh[front as usize];
                    let gap = self.net.lanes[l as usize].length - me.s + driven
                        - lv.trip.vehicle.length_m;
                    if driven >= 0.0
                        && driven < lv.trip.vehicle.length_m
                        && gap < -eps
                        && !exempt(me)
                        && !exempt(lv)
                    {
                        return Err(format!(
                            "overlap at the end of lane {l}: trip {} behind trip {} (gap {gap})",
                            me.trip.trip.0, lv.trip.trip.0
                        ));
                    }
                }
            }
        }
        // Box bookkeeping and conflicts.
        let mut occ = vec![0u16; self.net.movements.len()];
        let mut in_box = vec![0u16; self.net.movements.len()];
        for &i in &self.lists.order {
            let v = &self.veh[i as usize];
            if v.phase != Phase::Driving {
                continue;
            }
            let l = &self.net.lanes[v.lane as usize];
            // 18.12: a vehicle the host placed in a box beside a conflicting one is not
            // counted in the conflict test until it is clear.
            let counted = u16::from(v.flags & flag::EMB_HOST_OVERLAP == 0);
            if l.is_box() {
                occ[l.movement as usize] += 1;
                in_box[l.movement as usize] += counted;
            }
            if v.rear_mov != NONE {
                occ[v.rear_mov as usize] += 1;
                in_box[v.rear_mov as usize] += counted;
            }
            // Its rear still in boxes further back (the upstream rear holds).
            for r in v.rear_ups() {
                if r.mov != NONE {
                    occ[r.mov as usize] += 1;
                    in_box[r.mov as usize] += counted;
                }
                if r.lane != NONE {
                    let k = r.lane as usize;
                    if k + 1 < self.emb.into_off.len() {
                        for x in self.emb.into_off[k]..self.emb.into_off[k + 1] {
                            occ[self.emb.into_movs[x as usize] as usize] += 1;
                        }
                    }
                }
            }
            for &m in &v.commits[..v.ncommit as usize] {
                occ[m as usize] += 1;
            }
            // 18.10: a rear not known holds every movement into its road lane.
            if v.flags & flag::EMB_REAR_UNKNOWN != 0 && !l.is_box() {
                let k = v.lane as usize;
                if k + 1 < self.emb.into_off.len() {
                    for x in self.emb.into_off[k]..self.emb.into_off[k + 1] {
                        occ[self.emb.into_movs[x as usize] as usize] += 1;
                    }
                }
            }
        }
        if occ != self.lists.occupants {
            let m = (0..occ.len())
                .find(|&m| occ[m] != self.lists.occupants[m])
                .unwrap_or(0);
            return Err(format!(
                "occupancy of movement {m}: counted {} kept {}",
                occ[m], self.lists.occupants[m]
            ));
        }
        for m in 0..in_box.len() {
            if in_box[m] == 0 {
                continue;
            }
            for &c in self.net.conflicts_of(m as u32) {
                // Flow pack: one of the two entered once the other's vehicles had all
                // gone by its clear point (`junction::conflicts_cleared`).
                if in_box[c as usize] > 0
                    && !(self.flow_on()
                        && (self.box_past(m as u32, c) || self.box_past(c, m as u32)))
                {
                    // Who is in each box (body or rear), counted.
                    let who = |mv: u32| -> Vec<u32> {
                        self.lists
                            .order
                            .iter()
                            .map(|&i| &self.veh[i as usize])
                            .filter(|v| {
                                v.phase == Phase::Driving
                                    && v.flags & flag::EMB_HOST_OVERLAP == 0
                                    && ((self.net.lanes[v.lane as usize].is_box()
                                        && self.net.lanes[v.lane as usize].movement == mv)
                                        || v.rear_mov == mv
                                        || v.holds_rear_up(mv))
                            })
                            .map(|v| v.trip.trip.0)
                            .collect()
                    };
                    return Err(format!(
                        "conflicting movements {m} and {c} both in use (trips {:?} and {:?})",
                        who(m as u32),
                        who(c)
                    ));
                }
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod sizes {
    /// Prints what one vehicle's state costs in bytes, per array of the core (E6). Measures;
    /// asserts nothing. `cargo test -p traffic-core --lib sizes -- --ignored --nocapture`.
    #[test]
    #[ignore]
    fn per_vehicle_bytes() {
        use std::mem::size_of;
        let rows = [
            ("veh: Veh", size_of::<crate::Veh>()),
            ("next: Next", size_of::<crate::Next>()),
            ("drive_keys: DriveKey", size_of::<crate::DriveKey>()),
            ("gb_cut: u8", 1),
            (
                "req_out: Option<Request>",
                size_of::<Option<crate::Request>>(),
            ),
            ("hk_out: Housekept", size_of::<crate::state::Housekept>()),
            ("commit_mark: u8", 1),
            (
                "routes: [u32; ROUTE_MAX]",
                size_of::<[u32; crate::ROUTE_MAX]>(),
            ),
            (
                "pose_prev + pose_cur: Pose",
                2 * size_of::<traffic_contract::Pose>(),
            ),
            ("pose_fresh: bool", 1),
            ("pose_key: [u32; 6]", 24),
            ("ask_code: u8", 1),
            (
                "views: VehicleView",
                size_of::<traffic_contract::VehicleView>(),
            ),
            ("hard_prev: bool", 1),
        ];
        let mut total = 0;
        for (n, b) in rows {
            println!("{n}: {b} bytes");
            total += b;
        }
        println!("total per slot (without the lists and the embedded arrays): {total} bytes");
    }
}
