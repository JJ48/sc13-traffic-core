//! One tick: inputs due, the compute phase on the pool (plan jobs, then following), the
//! serial commit (plan results, moves and hand-overs, lane changes, launches), the lane
//! lists, the grants at junctions, the signals, then housekeeping.

use std::sync::atomic::{AtomicU16, AtomicU32, AtomicU64, Ordering as AtomicOrdering};
use std::time::Instant;

use traffic_contract::{CancelReason, Control, Event, Hold, Host, Light, SeatGroupId, SimTime};

use crate::embedded::OverLine;
use crate::follow::{self, frontier_lane, gap_is_safe, lane_reaches, Ctx};
use crate::junction;
use crate::net::{Net, TurnKind};
use crate::pool::SyncPtr;
use crate::rng;
use crate::rules::destination::arrival_of;
use crate::rules::lot::{choose_exit, ExitView};
use crate::rules::{
    Arrivals, Choice, ChooseQuery, LiveView, PlanArrivals, PlanSource, RerouteInput, SeatView,
    SignalInputs, SignalPhase, SignalState, Traversal, TurnOption, TurnQuery, NONE,
};
use crate::state::{flag, DriveKey, Housekept, Next, Phase, PlanJob, Veh, REAR_UP_MAX, ROUTE_MAX};
use crate::{grant_kind, trace_kind, Core, InputKind, RouteRecord, StepParams};

/// N2: one green group's two arms, measured this tick (stack only).
#[derive(Clone, Copy)]
struct NemaMeas {
    /// Ungranted left/U vehicles near the line; of them, dischargeable (receiving link
    /// under `NEMA_RECV_RHO`).
    lq: [u32; 2],
    dl: [u32; 2],
    /// Ungranted through/right vehicles near the line; of them, dischargeable.
    tq: [u32; 2],
    dt: [u32; 2],
    /// A left/U head stands ungranted in the stop zone, and for how long.
    blocked: [bool; 2],
    lwait: [f32; 2],
    /// A left/U movement asked for at the arm (`NONE`: none).
    lmov: [u32; 2],
}

/// Flow pack: a vehicle whose plan from its short join lane still found
/// no movement out of that lane along its route asks for a plan from it again after this.
const JOIN_NO_MOVE_RETRY_S: f32 = 30.0;
/// N2: metres before the line a moving vehicle counts as demand (standing: any of the first 4).
const NEMA_NEAR_M: f32 = 40.0;
/// N2: receiving-link occupancy over which a movement is not dischargeable (spillback guard).
const NEMA_RECV_RHO: f32 = 0.70;
/// N2: seconds a left head stands blocked before it needs protection (`nema_min_left` >= 2).
const NEMA_WAIT_S: f32 = 4.0;
/// N2: anti-starvation: a protected sub-phase longer than this while what it shuts has
/// demand drops to dual through, with a cooldown.
const NEMA_MAX_S: f32 = 25.0;
const NEMA_COOL_S: f32 = 20.0;
/// N2 leading order: the window at the green's start in which the leading lefts begin.
const NEMA_LEAD_WIN_S: f32 = 8.0;
/// N2 lagging order: green left (s) under which queued lefts lag in before the barrier.
const NEMA_LAG_S: f32 = 30.0;
/// N2 free order: stay bonus and minimum dwell (s) of a sub-phase.
const NEMA_STAY: f32 = 1.5;
const NEMA_DWELL_S: f32 = 4.0;
/// N2 scope C: EMA time constant (s) and on / off thresholds of the contention warrant.
const NEMA_EMA_S: f32 = 600.0;
const NEMA_EMA_ON: f32 = 0.20;
const NEMA_EMA_OFF: f32 = 0.10;

/// The movements beyond a short exit lane granted with a request (CONTRACT 11.8, 20.1).
#[derive(Clone, Copy, Debug, Default)]
struct Chain {
    movs: [u32; crate::state::MAX_COMMITS],
    n: u8,
}

/// Why the launch test refused, for the tally (`crate::launch_why`).
#[derive(Clone, Copy, Debug)]
pub(crate) struct Refusal {
    why: usize,
    gap: f32,
    v: f32,
}

/// `Housekept::mark` bits: it passed its curb (a trace record); its turn choice is due.
const HK_PASSED: u8 = 1;
const HK_TURN: u8 = 2;
/// Its stop-line look is due (`TurnTiming::stop_look_s`).
const HK_LOOK: u8 = 4;
/// The embedded mode: its route ended away from its stop (a report).
const HK_ROUTE_END: u8 = 8;
/// The embedded mode: report "cannot continue" (CONTRACT 18.7).
const HK_CANNOT: u8 = 16;
/// CONTRACT 27.8: a head plans again at once: its lane has no movement to its route's next
/// node; its movement's chain has no way on; no movement of its lane has one (counted).
const HK_HEAD10: u8 = 32;
const HK_HEAD11: u8 = 64;
const HK_DEAD: u8 = 128;
/// `Veh::head_skip`: the movement bits (its first 30), the bit for "its plan from the lane
/// reached none of its candidates" (27.8 gives up there) and the bit for "counted".
const HEAD_SKIP_BITS: u32 = 0x3fff_ffff;
const HEAD_MOVS: usize = 30;
const HEAD_GAVE_UP: u32 = 1 << 30;
const HEAD_DEAD_COUNTED: u32 = 1 << 31;

/// CONTRACT 23.33 (0.95): the most vehicles gathered as behind an asker, and lanes walked back.
const BEHIND_MAX: usize = 48;
const BEHIND_LANES: usize = 8;

/// `commit_mark` bits: the commit's serial pass has work; a launch candidate.
const MARK_COMMIT: u8 = 1;
const MARK_LAUNCH: u8 = 2;

/// A vehicle standing with its front this close to the stop line is the first in its
/// queue (the next one stands at least a vehicle length and a gap behind), metres.
const STOP_LOOK_FIRST_M: f32 = 3.0;

/// Floor of [`lot_reach_m`]: a vehicle on a lot curve this close to its end has reached it,
/// and a vehicle bound for a lot this close to its connector, nearly standing, turns in, metres.
pub(crate) const LOT_REACH_M: f32 = 3.0;

/// Distance before a lot curve's end or a lot connector at which a vehicle reaches it: the
/// law's stopping distance before a line (`stand_clear_m`) plus 0.5 m slack, at least
/// [`LOT_REACH_M`]. With `jam_spacing_m = 2.0` this is 3.0 m; with `3.0` it is 4.0 m.
pub(crate) fn lot_reach_m(p: &StepParams) -> f32 {
    (p.stand_clear_m + 0.5).max(LOT_REACH_M)
}
/// "Nearly standing" for turning into a lot, m/s.
const LOT_TURN_SPEED: f32 = 1.0;
/// K17: a vehicle is not placed on a lane within this many metres before a crossed zone in
/// use (it would have to brake for the crosser at once).
const CROSS_JOIN_M: f32 = 10.0;
/// CONTRACT 19.6: the longest walk of waits checked (the lock of four turns round a block).
const RING_STEPS: usize = 4;
/// Most exits of one building the release rule looks at.
const MAX_EXITS: usize = 8;

impl Core {
    pub(crate) fn ctx(&self) -> Ctx<'_> {
        Ctx {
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
        }
    }

    /// One tick: its three phases in a row (CONTRACT 12.12 names them; the embedded mode's
    /// three-phase driver calls them one by one).
    /// Adds the time since `t` to finer part `k` (measures only) and starts the next.
    #[inline]
    pub(crate) fn fine(&mut self, k: usize, t: &mut Instant) {
        let now = Instant::now();
        self.times.fine_ns[k] += (now - *t).as_nanos() as u64;
        *t = now;
    }

    pub(crate) fn tick(&mut self, host: &mut dyn Host, pose: bool) {
        self.tick_decide();
        self.tick_move(host);
        self.tick_commit(pose);
    }

    /// *Decide*: the inputs due, the plan jobs, and each vehicle's following, its request
    /// at its frontier and its lane change, from the state as it stands.
    pub(crate) fn tick_decide(&mut self) {
        self.sync_chain_budget();
        let t_phase = self.classes.on.then(Instant::now);
        let now_us = self.ticks * self.tick_us;
        self.event_clock = (self.ticks + 1, self.tick_end());
        let mut tf = Instant::now();
        if self.emb.on {
            // The host's puts since the last phase, inserted at once (18.20).
            self.emb_flush_puts();
            if self.emb.lists_dirty {
                // The host took a vehicle off since the lists were built.
                self.rebuild_lists();
                self.emb.lists_dirty = false;
            }
        }
        self.apply_inputs(now_us);
        self.fine(0, &mut tf);
        self.schedule_jobs();
        self.fine(1, &mut tf);

        self.tick_route_before =
            self.times.routing_ns + self.times.refresh_ns + self.times.turns_ns;
        let t = Instant::now();
        tf = t;
        self.price_crossings();
        self.fine(2, &mut tf);
        self.price_turns();
        self.fine(3, &mut tf);
        self.run_jobs();
        self.fine(4, &mut tf);
        self.times.routing_ns += t.elapsed().as_nanos() as u64;

        if !self.emb.on || self.emb.own_routes {
            let t = Instant::now();
            self.run_refresh_parts();
            self.times.refresh_ns += t.elapsed().as_nanos() as u64;
        }

        let t = Instant::now();
        let (hard_chunks, hard_overflow) = self.run_follow();
        self.times.following_ns += t.elapsed().as_nanos() as u64;
        if self.emb.on {
            let first_tick = self.ticks == self.emb.frame_tick;
            let per = self.p.chunk.max(1);
            self.emb_hard_tally(first_tick, &hard_chunks, hard_overflow, per);
        }
        if let Some(t) = t_phase {
            self.classes.phase_now[0] = t.elapsed().as_nanos() as u64;
            self.classes_after_decide();
        }
        if self.lanes.on {
            self.lanes_after_decide();
        }
    }

    /// L1 point 1: the lane changes by reason and the standing queues (measures only).
    fn lanes_after_decide(&mut self) {
        let mut lanes = std::mem::take(&mut self.lanes);
        let net = &self.net;
        let lists = &self.lists;
        let veh = &self.veh;
        let routes = &self.routes;
        let lane_items = |i: u32| -> (usize, Option<u32>) {
            // `i` is a slot: its place in its lane's list and its leader there.
            let v = &veh[i as usize];
            let pos = lists.list_pos[i as usize] as usize;
            let it = lists.lane(v.lane);
            if pos > 0 && pos < it.len() {
                (pos, Some(it[pos - 1]))
            } else {
                (0, None)
            }
        };
        let next_node = |i: usize| -> u32 {
            let v = &veh[i];
            let ix = v.route_pos as usize + v.ncommit as usize;
            if ix + 1 < v.route_len as usize {
                routes[i][ix + 1]
            } else {
                NONE
            }
        };
        let want_why = |i: usize| -> u8 {
            let v = &veh[i];
            follow::lane_want(net, v, v.lane, next_node(i)).1
        };
        lanes.after_decide(
            net,
            veh,
            &self.next,
            &self.lists.order,
            &|slot| lane_items(slot),
            &next_node,
            &want_why,
            self.ticks,
            self.p.standing_speed,
        );
        self.lanes = lanes;
    }

    /// *Move*: the plan results, positions, stop lines and junction transfers, arrivals,
    /// lane changes, launches.
    pub(crate) fn tick_move(&mut self, host: &mut dyn Host) {
        let t_phase = self.classes.on.then(Instant::now);
        self.event_clock = (self.ticks + 1, self.tick_end());
        if self.emb.on {
            // Puts between decide and move (12.12).
            self.emb_flush_puts();
        }
        let t = Instant::now();
        let mut tf = t;
        self.apply_jobs(host);
        self.fine(5, &mut tf);
        self.commit_moves(host);
        if self.classes.on {
            for k in 0..self.lists.order.len() {
                let i = self.lists.order[k] as usize;
                self.classes.moved(i);
            }
        }
        self.fine(6, &mut tf);
        self.commit_lane_changes();
        self.fine(7, &mut tf);
        self.commit_asks();
        self.fine(8, &mut tf);
        self.launch();
        self.fine(9, &mut tf);
        self.compact_order();
        self.fine(10, &mut tf);
        if self.audit.on {
            self.audit_after();
        }
        if self.emb.on {
            self.emb_free_ended();
        }
        self.times.commit_ns += t.elapsed().as_nanos() as u64;
        if let Some(t) = t_phase {
            self.classes.phase_now[1] = t.elapsed().as_nanos() as u64;
        }
    }

    /// E10 step 1: after the decide, each vehicle's class this tick (`classes`).
    fn classes_after_decide(&mut self) {
        let mut row = [0u32; crate::classes::N];
        for k in 0..self.lists.order.len() {
            let i = self.lists.order[k] as usize;
            let v = &self.veh[i];
            if v.phase == Phase::Driving || v.phase == Phase::InLot {
                // A head standing at its line: which light (the signals are the decide's).
                use crate::classes::{tap_word, why_a, STANDING};
                if self.classes.tap[i][0] == tap_word(STANDING, why_a::LINE_RED) {
                    let why = match junction::approach_light(&self.net, &self.sig, v.lane) {
                        Some(Light::Green) => why_a::LINE_GREEN,
                        Some(_) => why_a::LINE_RED,
                        None => why_a::LINE_UNSIGNALLED,
                    };
                    self.classes.tap[i][0] = tap_word(STANDING, why);
                }
                self.classes.seen(i, v.trip.trip.0, self.ticks, &mut row);
            } else {
                self.classes.not_seen(i);
            }
        }
        self.classes.end_tick(row);
    }

    /// *Commit*: the lists, the grants for the next tick, the signals, housekeeping; the
    /// tick ends.
    pub(crate) fn tick_commit(&mut self, pose: bool) {
        let t_phase = self.classes.on.then(Instant::now);
        self.event_clock = (self.ticks + 1, self.tick_end());
        if self.emb.on {
            // Puts between move and commit (12.12).
            self.emb_flush_puts();
        }
        let t = Instant::now();
        self.rebuild_lists();
        if self.emb.on {
            self.emb.lists_dirty = false;
            self.emb_clear_exempt();
        }
        self.times.lists_ns += t.elapsed().as_nanos() as u64;

        let t = Instant::now();
        // The lights the grants read were published a tick ago, before this tick's move.
        self.lights_age_s = self.tick_s();
        let mut tf = t;
        if self.joins_pending > 0 {
            self.give_back_behind_joins();
        }
        self.fine(11, &mut tf);
        self.grants();
        self.fine(12, &mut tf);
        if self.joins_pending > 0 {
            self.clear_joined();
        }
        self.fine(13, &mut tf);
        self.times.junctions_ns += t.elapsed().as_nanos() as u64;

        // The planner's refresh runs inside: it is counted as refresh, not signals. In the
        // embedded mode the signals are the host's (CONTRACT 12.1).
        if !self.emb.on {
            let t = Instant::now();
            let refresh_before = self.times.refresh_ns;
            let ended = self.update_signals();
            self.lights_age_s = 0.0;
            let planner_ns = self.times.refresh_ns - refresh_before;
            self.times.signals_ns += (t.elapsed().as_nanos() as u64).saturating_sub(planner_ns);
            if ended {
                let t = Instant::now();
                self.give_back_after_lights();
                self.times.junctions_ns += t.elapsed().as_nanos() as u64;
            }
        } else {
            if self.emb.own_routes {
                // E19: the host's lights; the planner's live fold and tables still run.
                self.planner_refresh(self.tick_s());
            }
            self.emb_project_lights();
            // E18 (CONTRACT 23.31 (a)): the signals of its own run as in the full mode.
            let ended = if self.emb.own_any {
                let t = Instant::now();
                let ended = self.update_signal_lights();
                self.times.signals_ns += t.elapsed().as_nanos() as u64;
                ended
            } else {
                false
            };
            self.lights_age_s = 0.0;
            if ended {
                let t = Instant::now();
                self.give_back_after_lights();
                self.times.junctions_ns += t.elapsed().as_nanos() as u64;
            }
        }

        let mut tf = Instant::now();
        self.housekeeping();
        self.fine(14, &mut tf);

        let route_tick = self.times.routing_ns + self.times.refresh_ns + self.times.turns_ns
            - self.tick_route_before;
        self.times.route_worst_tick_ns = self.times.route_worst_tick_ns.max(route_tick);

        self.ticks += 1;
        // `u64::MAX` (no edit yet) stays so.
        self.edit_age = self.edit_age.saturating_add(1);
        self.stats.ticks = self.ticks;
        if let Some(mut h) = self.tick_hook.take() {
            h(self);
            self.tick_hook = Some(h);
        }
        if pose {
            let t = Instant::now();
            crate::output::shift_poses(self);
            self.times.poses_ns += t.elapsed().as_nanos() as u64;
        }
        if let Some(t) = t_phase {
            self.classes.phase_now[2] = t.elapsed().as_nanos() as u64;
            self.classes.end_phases();
        }
        if self.lanes.on {
            // The tick just ended started at `ticks - 1`.
            let t_s = (self.ticks - 1) as f64 * self.cfg.tick_s;
            self.lanes.end_tick(
                &self.net,
                &self.veh,
                &self.lists.order,
                t_s,
                self.p.standing_speed,
            );
        }
    }

    /// The time at the end of the current tick (what hand-overs are stamped with).
    fn tick_end(&self) -> SimTime {
        SimTime((self.ticks + 1) * self.tick_us)
    }

    fn secs(&self, ticks: u64) -> f32 {
        (ticks as f64 * self.cfg.tick_s) as f32
    }

    fn ticks_for(&self, secs: f32) -> u64 {
        (secs as f64 / self.cfg.tick_s).ceil().max(1.0) as u64
    }

    /// The time since the last road edit (`edit_settle_s` counts hard brakes apart within it),
    /// seconds; `None` before any edit.
    pub fn secs_since_edit(&self) -> Option<f32> {
        (self.edit_age != u64::MAX).then(|| self.secs(self.edit_age))
    }

    // ------------------------------------------------------------------------------------
    // Inputs
    // ------------------------------------------------------------------------------------

    fn apply_inputs(&mut self, now_us: u64) {
        let due = self.inputs.partition_point(|x| x.at <= now_us);
        for k in 0..due {
            let kind = self.inputs[k].kind;
            match kind {
                InputKind::Activate(slot) => {
                    let i = slot as usize;
                    if self.veh[i].phase != Phase::Scheduled {
                        continue;
                    }
                    let origin = self.veh[i].origin;
                    let v = &mut self.veh[i];
                    v.phase = Phase::Waiting;
                    v.flags |= flag::NEEDS_PLAN;
                    v.created_tick = self.ticks;
                    self.insert_order(slot);
                    if origin == NONE || self.net.building_node[origin as usize] == NONE {
                        self.cancel(i, CancelReason::NoOrigin);
                    }
                }
                InputKind::Remove(slot, trip) => {
                    let i = slot as usize;
                    if self.veh[i].trip.trip.0 == trip
                        && matches!(
                            self.veh[i].phase,
                            Phase::Scheduled | Phase::Waiting | Phase::Driving | Phase::InLot
                        )
                    {
                        self.stats.removed_by_host += 1;
                        // The host removed it: no record to keep (section 4.4).
                        self.end_vehicle(i);
                        self.free_slot(i);
                    }
                }
                InputKind::Seats(g, n) => {
                    let gi = g as usize;
                    self.free[gi] = n;
                    if self.p.replay_seats {
                        // CONTRACT 15.4: in a replay a drop takes no seat away; it only
                        // stops new takings. Count the seats it would have taken.
                        self.choice_stats.replay_kept +=
                            u64::from(self.taken[gi].saturating_sub(n));
                    }
                    if !self.p.replay_seats && self.taken[gi] > n {
                        // Give back the seats taken last (ties: higher trip id), one at a
                        // time until the count is met. The group's holders are found in one
                        // pass and sorted, latest first: the same seats in the same order as
                        // a pass per seat, without its cost when many go at once. The plan
                        // asks' buffer is free here (`schedule_jobs` fills it after the inputs).
                        self.plan_asks.clear();
                        for &i in &self.lists.order {
                            let v = &self.veh[i as usize];
                            if v.seat == g {
                                self.plan_asks.push((v.seat_tick, v.trip.trip.0, i));
                            }
                        }
                        // Equal keys: the first in the order (the lower slot), as the pass did.
                        self.plan_asks.sort_unstable_by(|a, b| {
                            (b.0, b.1).cmp(&(a.0, a.1)).then(a.2.cmp(&b.2))
                        });
                        let mut q = 0;
                        while self.taken[gi] > n {
                            if q == self.plan_asks.len() {
                                self.taken[gi] = n;
                                break;
                            }
                            let pick = self.plan_asks[q].2 as usize;
                            q += 1;
                            self.return_seat(pick);
                            self.veh[pick].flags |= flag::NEEDS_PLAN;
                        }
                        self.plan_asks.clear();
                    }
                }
                InputKind::SignalRequest(j, g, f) => {
                    if let Some(s) = self.signal_index(j) {
                        self.sig_req[s][g as usize].0 |= f;
                    }
                }
                InputKind::SignalEnd(j, g) => {
                    if let Some(s) = self.signal_index(j) {
                        self.sig_end[s][g as usize] = true;
                    }
                }
                InputKind::Hold(j, h) => {
                    if let Some(s) = self.signal_index(j) {
                        self.sig_hold[s] = h;
                    }
                }
            }
        }
        self.inputs.drain(..due);
    }

    // ------------------------------------------------------------------------------------
    // Plan jobs
    // ------------------------------------------------------------------------------------

    /// Takes this tick's plan jobs: of the vehicles asking, the `plan_budget` that asked
    /// first (ties: trip id), so no trip waits behind later ones under steady demand.
    fn schedule_jobs(&mut self) {
        self.jobs.clear();
        self.plan_asks.clear();
        for k in 0..self.lists.order.len() {
            let i = self.lists.order[k] as usize;
            let v = &mut self.veh[i];
            if v.flags & flag::NEEDS_PLAN == 0 {
                if v.plan_ask != u64::MAX {
                    v.plan_ask = u64::MAX;
                }
                // The pacing's count of held ticks in a row is per ask.
                self.pace_held[i] = 0;
                continue;
            }
            // E19: a vehicle the step plans in the embedded mode plans from beyond its rights.
            let own = self.emb.own_routes && v.flags & flag::EMB_STOP != 0;
            let can = self.ticks >= v.retry_tick
                && match v.phase {
                    Phase::Waiting => true,
                    Phase::Driving => v.ncommit == 0 || own,
                    // On an exit curve it plans from where it will join the road; on an entry
                    // curve it plans nothing (its trip ends at the curve's end).
                    Phase::InLot => {
                        self.net.lot_lanes[self.net.lanes[v.lane as usize].lot as usize].exit
                    }
                    _ => false,
                };
            if !can {
                // Not held by the pacing while it cannot be served.
                self.pace_held[i] = 0;
                continue;
            }
            if v.plan_ask == u64::MAX {
                v.plan_ask = self.ticks;
                // A new ask (a new trip in a reused slot included).
                self.pace_held[i] = 0;
            }
            // E19: of those that asked at the same tick, the nearest their line first (a box
            // vehicle at 0); the slot breaks ties (slots follow trip order at a take-over).
            let second = if self.emb.own_routes {
                let l = &self.net.lanes[v.lane as usize];
                let d = if v.phase != Phase::Driving || l.is_box() {
                    0.0
                } else {
                    (l.length - v.s).max(0.0)
                };
                d.to_bits()
            } else {
                v.trip.trip.0
            };
            self.plan_asks.push((v.plan_ask, second, i as u32));
        }
        let mut budget = if self.emb.own_routes {
            self.p.plan_budget.min(self.p.own_plan_budget)
        } else {
            self.p.plan_budget
        };
        // Route pacing (flow pack only, `FLOW_PLAN_PACE`): at most `plan_pace` jobs a tick.
        let pace = if self.plan_pace > 0 && self.flow_on() {
            budget = budget.min(self.plan_pace);
            true
        } else {
            false
        };
        let n = budget.min(self.plan_asks.len());
        if n < self.plan_asks.len() {
            if pace {
                // Who goes: a vehicle standing at the end of a lot's exit curve first (it
                // stands there until its plan comes, and few are ever there at once), its ask
                // counted as made `2 * PLAN_PACE_LEAD_S` earlier than those at their origin;
                // then those on a road or still driving along an exit curve, whose asks count
                // as made `PLAN_PACE_LEAD_S` earlier (they drive on meanwhile).
                // Every ask's key is its own tick less a bounded lead, so a steady stream
                // of lot asks cannot hold an older origin or road ask back without end (one
                // `PLAN_PACE_LEAD_S` older than a lot ask goes first). The jobs then run in
                // the asks' own order (each vehicle's `plan_ask` holds it).
                let lead = self.ticks_for(crate::PLAN_PACE_LEAD_S);
                for q in 0..self.plan_asks.len() {
                    let v = &self.veh[self.plan_asks[q].2 as usize];
                    let class = match v.phase {
                        Phase::Waiting => PACE_ORIGIN,
                        Phase::InLot if self.lot_exit_blocked(v) => PACE_LOT_EXIT,
                        // It nears its green line and brakes for it until its plan comes.
                        _ if v.roll => PACE_LOT_EXIT,
                        _ => PACE_MOVING,
                    };
                    let a = &mut self.plan_asks[q];
                    a.0 = pace_key(a.0, class, lead);
                }
                self.plan_asks.select_nth_unstable(n);
                for a in self.plan_asks.iter_mut() {
                    a.0 = self.veh[a.2 as usize].plan_ask;
                }
                for a in &self.plan_asks[n..] {
                    let i = a.2 as usize;
                    let h = &mut self.pace_held[i];
                    *h = h.saturating_add(1);
                    let c = match self.veh[i].phase {
                        Phase::Waiting => 0,
                        Phase::InLot => 1,
                        _ => 2,
                    };
                    self.pace.held_max[c] = self.pace.held_max[c].max(u64::from(*h));
                }
                self.pace.ticks_capped += 1;
                self.pace.held += (self.plan_asks.len() - n) as u64;
            } else {
                self.plan_asks.select_nth_unstable(n);
            }
        }
        self.plan_asks[..n].sort_unstable();
        self.stats.plans_waiting = (self.plan_asks.len() - n) as u32;
        for q in 0..n {
            let (asked, _, i) = self.plan_asks[q];
            let i = i as usize;
            let v = &self.veh[i];
            let keep_group = if self.p.vstop_time_rechoose
                && v.phase == Phase::Driving
                && v.flags & flag::REROUTE != 0
            {
                NONE
            } else {
                v.seat
            };
            let mut job = PlanJob {
                veh: i as u32,
                keep_group,
                ..PlanJob::default()
            };
            if v.phase == Phase::Waiting {
                (job.node, job.offset, job.lot_src) = self.start_of(v);
                if self.p.start_direction && !(self.p.lot_exit_near && job.lot_src) {
                    let (n2, o2) = self.start_across(v);
                    self.start_pick(v, &mut job, n2, o2);
                }
            } else if v.phase == Phase::InLot {
                let l = &self.net.lanes[v.lane as usize];
                let ll = &self.net.lot_lanes[l.lot as usize];
                job.node = ll.join_node;
                job.offset = ll.join_off;
                job.lot_src = true;
                job.cost_s = (l.length - v.s) / v.v.max(0.5);
                if self.p.start_direction && !self.p.lot_exit_near {
                    self.start_pick(v, &mut job, ll.join_node2, ll.join_off2);
                }
            } else if self.own_planned(v) && self.own_job(i, &mut job) {
                // E19 (23.32 (g)): from beyond the nodes it keeps.
            } else {
                let l = &self.net.lanes[v.lane as usize];
                if l.is_box() {
                    let to = self.net.movements[l.movement as usize].to_lane;
                    job.node = self.net.lanes[to as usize].node;
                    job.cost_s = (l.length - v.s) / v.v.max(0.5);
                } else {
                    job.node = l.node;
                    job.offset = v.s;
                    if l.length - v.s < self.p.stop_zone_m || v.roll {
                        // A lane that leads onto roads closed to it only: from its road, over
                        // another lane.
                        if !self.own_planned(v) || self.lane_opens(i, v.lane) {
                            job.from_lane = v.lane;
                        }
                        if self.p.ring_guard && v.v < self.p.standing_speed {
                            job.skip_movs = self.ring_skips(i, v.lane);
                            if job.skip_movs != 0 {
                                self.ring_replan_skips += 1;
                            }
                        }
                        // CONTRACT 27.8: only over the movements that have a way on (27.6),
                        // the ring guard's too while one is left.
                        if self.net.lane_use.head_goes && (v.v < self.p.standing_speed || v.roll) {
                            if let Some(h) = self.head_skips(i, v.lane) {
                                let both = job.skip_movs | h;
                                job.skip_movs = if self.all_skipped(v.lane, both) {
                                    h
                                } else {
                                    both
                                };
                                job.head = true;
                                // CONTRACT 27.8: where its movement leads along short lanes
                                // to one with no way on along its route, plan from beyond it.
                                if let Some((far, skip, pre, npre)) =
                                    self.head_far(i, v.lane, job.skip_movs)
                                {
                                    job.pre = pre;
                                    job.npre = npre;
                                    job.node = self.net.lanes[far as usize].node;
                                    job.offset = 0.0;
                                    job.cost_s = (l.length - v.s) / v.v.max(0.5);
                                    job.from_lane = far;
                                    job.skip_movs = skip;
                                }
                            }
                        }
                    }
                }
            }
            if matches!(v.phase, Phase::Waiting | Phase::InLot) {
                // Flow pack: from the join lane with no movement its way.
                self.join_plan_start(i, &mut job);
            }
            if job.node == NONE {
                continue;
            }
            if job.point {
                // E19 (CONTRACT 23.32 (h)): the road types its stop came with.
                job.mask = self.emb.mask.get(i).copied().unwrap_or(u64::MAX);
                // CONTRACT 23.38 (a): a stop reached from either direction.
                job.stops = self.emb_stop_pair(i);
            }
            let wait = self.secs(self.ticks - asked);
            self.stats.plan_wait_max_s = self.stats.plan_wait_max_s.max(wait);
            let c = match v.phase {
                Phase::Waiting => 0,
                Phase::InLot => 1,
                _ => 2,
            };
            let wt = self.ticks - asked;
            self.pace_held[i] = 0;
            self.pace.served[c] += 1;
            if wt > 0 {
                self.pace.waited[c] += 1;
                self.pace.wait_max[c] = self.pace.wait_max[c].max(wt);
            }
            self.stats.plans_served += 1;
            let w = &mut self.veh[i];
            w.plan_ask = u64::MAX;
            w.roll = false;
            w.flags |= flag::PLANNING;
            self.jobs.push(job);
        }
    }

    fn run_jobs(&mut self) {
        let n = self.jobs.len();
        if n == 0 {
            return;
        }
        // Track 2f: the jobs by start, so that a worker runs the jobs from one start one after
        // the other and keeps the search (`PlanScratch::reuse`, `MeasuredTimes::search`). Each
        // job's results are its own and are applied in the jobs' own order, so the order the
        // pool runs them in changes no bit. With more jobs than the order's capacity (the
        // budget was raised after set-up), the jobs' own order: no growth in the step.
        self.job_order.clear();
        let sorted = n <= self.job_order.capacity();
        if sorted {
            for (k, j) in self.jobs.iter().enumerate() {
                self.job_order.push((
                    j.node,
                    j.offset.to_bits(),
                    j.cost_s.to_bits(),
                    j.node2,
                    j.offset2.to_bits(),
                    k as u32,
                ));
            }
            self.job_order.sort_unstable();
        }
        for s in self.scratch.iter_mut().chain(self.scratch2.iter_mut()) {
            s.reuse = true;
            s.keyed_gen = 0;
        }
        self.run_jobs_in_order(n, sorted);
        for s in self.scratch.iter_mut().chain(self.scratch2.iter_mut()) {
            s.reuse = false;
            s.keyed_gen = 0;
        }
    }

    fn run_jobs_in_order(&mut self, n: usize, sorted: bool) {
        let jobs = SyncPtr::new(&mut self.jobs);
        let scratch = SyncPtr::new(&mut self.scratch);
        let scratch2 = SyncPtr::new(&mut self.scratch2);
        let order = &self.job_order;
        let net = &self.net;
        let graph = net.graph();
        let costs = &self.costs;
        let flow = self.flow_on();
        let planner = &*self.rules.planner;
        let chooser = &*self.rules.chooser;
        let veh = &self.veh;
        let seats = SeatView {
            dest_offsets: &net.dest_offsets,
            dest_groups: &net.dest_groups,
            group_node: &net.group_node,
            group_offset_m: &net.group_offset,
            group_node2: &net.group_node2,
            group_offset2_m: &net.group_offset2,
            group_building: &net.group_building,
            taken: &self.taken,
            free: &self.free,
            group_cross: &net.group_cross,
            cross_price_s: &self.cross_price,
            group_turn: &net.group_turn,
            turn_price_s: &self.turn_price,
            no_cross: false,
            no_turn_at: NONE,
        };
        // Speed A, cut 3: one job a chunk. A search is long and its length varies, so chunks
        // of 4 left the workers waiting on the last one (the pass's join was 18 % of its time
        // at 4 threads, `docs/perf/speed_a.md`); each job's results are its own, so the bits
        // do not depend on the chunking.
        let per = 1usize;
        let chunks = n.div_ceil(per);
        self.pool.run(chunks, &|c, w| {
            // SAFETY: one scratch per worker; one chunk owns jobs c*per .. c*per+per (through
            // `order`, a permutation of the jobs, when sorted).
            let s0 = unsafe { scratch.get(w) };
            for k in c * per..(c * per + per).min(n) {
                let k = if sorted {
                    order.get(k).map_or(k, |o| o.5 as usize)
                } else {
                    k
                };
                let job = unsafe { jobs.get(k) };
                let s = &mut *s0;
                let v = &veh[job.veh as usize];
                if job.point {
                    // E19 (CONTRACT 23.32): to the stop's point.
                    run_point_job(&graph, costs, planner, net, v, job, s);
                    continue;
                }
                let mut first = [0u32; 16];
                let mut nf = 0usize;
                if job.from_lane != NONE {
                    for (q, &m) in net.movements_of_lane(job.from_lane).iter().enumerate() {
                        if q < 32 && job.skip_movs & (1 << q) != 0 {
                            continue;
                        }
                        let e = net.movements[m as usize].edge;
                        if nf < first.len() && !first[..nf].contains(&e) {
                            first[nf] = e;
                            nf += 1;
                        }
                    }
                }
                // Flow pack: a plan from a lane with no movement left to it (its
                // lane plan permits none, or every one is skipped) has no first edge, and an empty
                // `first_edges` reads as unrestricted (`rules/route.rs`): no route, not any way.
                // A lot join's plan (`join_plan_start`) then gives its seat up or is cancelled
                // instead of planning again every `JOIN_NO_MOVE_RETRY_S` with its seat held.
                let no_exit = flow && job.from_lane != NONE && nf == 0;
                // Exp 1: when `skip_movs` omits the turn-back edge leaving `job.from_lane`,
                // disallow K18 side-1 arrival at `from_node` so `ring_skips` is not bypassed
                // by the 0-hop side-1 shortcut (`tick.rs` K18 suffix append).
                let no_turn_at = if flow && job.from_lane != NONE && job.skip_movs != 0 {
                    let from_node = net.lanes[job.from_lane as usize].node;
                    let back_node = from_node ^ 1;
                    if first[..nf]
                        .iter()
                        .any(|&e| net.edge_to[e as usize] == back_node)
                    {
                        NONE
                    } else {
                        from_node
                    }
                } else {
                    NONE
                };
                // CONTRACT 22.14 (K17): a trip that gave a crossing up plans to the lot's side.
                let seats = SeatView {
                    no_cross: v.flags & flag::NO_CROSS != 0,
                    no_turn_at,
                    ..seats
                };
                // CONTRACT 26.4: the road types the route may use. A trip that holds a seat:
                // its id's set; a fresh choice: the union of its candidates' sets (each is
                // judged on it), and the route is then kept inside the chosen id's own set.
                // A chosen id that cannot be reached inside its own set is left out and the
                // trip chooses again among the ids left (it falls back, CONTRACT 26.4).
                let mask_of = |d: u32| net.dest_mask.get(d as usize).copied().unwrap_or(u64::MAX);
                let id_of = |cl: &[u32], g: u32| {
                    cl.iter().copied().find(|&d| {
                        let d = d as usize;
                        d + 1 < net.dest_offsets.len()
                            && net.dest_groups
                                [net.dest_offsets[d] as usize..net.dest_offsets[d + 1] as usize]
                                .contains(&g)
                    })
                };
                let union = |cl: &[u32]| {
                    if cl.is_empty() {
                        u64::MAX
                    } else {
                        cl.iter().fold(0, |m, &d| m | mask_of(d))
                    }
                };
                job.remask = false;
                job.fallback = 0;
                // CONTRACT 22.11 (`start_direction`): a start with two directions open is
                // planned from both; the earlier arrival wins (the first on a tie).
                let mut first_pass: Option<(Choice, u8, [u32; ROUTE_MAX], u8, f32)> = None;
                let mut work = 0u64;
                for pass in 0..2 {
                    // Track 2f: the second start on the worker's second scratch.
                    // SAFETY: as `scratch`, one per worker.
                    let s: &mut crate::rules::PlanScratch = if pass == 0 {
                        &mut *s
                    } else {
                        unsafe { scratch2.get(w) }
                    };
                    let (node, offset) = if pass == 0 {
                        (job.node, job.offset)
                    } else {
                        (job.node2, job.offset2)
                    };
                    if node == NONE {
                        break;
                    }
                    let mut cl = v.cand;
                    let mut nc = v.ncand as usize;
                    let mut arrival;
                    loop {
                        let mask0 = if job.keep_group != NONE {
                            id_of(&cl[..nc], job.keep_group).map_or(u64::MAX, mask_of)
                        } else {
                            union(&cl[..nc])
                        };
                        let src = PlanSource {
                            node,
                            offset_m: offset,
                            cost_s: job.cost_s,
                            first_edges: &first[..nf],
                            mask: mask0,
                        };
                        // CONTRACT 26.6: a lot exit's road its set does not admit: no route.
                        let blocked =
                            no_exit || (job.lot_src && !graph.admits(node as usize, mask0));
                        if blocked {
                            s.work = 0;
                            job.result = Choice::Unreachable;
                            job.route_len = 0;
                            arrival = f32::INFINITY;
                            break;
                        }
                        planner.search(&graph, costs, s, &src);
                        let mut arr = PlanArrivals {
                            planner,
                            graph: &graph,
                            table: costs,
                            scratch: &mut *s,
                        };
                        job.result = if job.keep_group != NONE {
                            let a = arrival_of(&seats, &mut arr, job.keep_group);
                            if a.is_finite() {
                                Choice::Seat {
                                    group: job.keep_group,
                                    arrival_s: a,
                                }
                            } else {
                                Choice::Unreachable
                            }
                        } else {
                            let single = [id_of(&cl[..nc], v.seat).unwrap_or(NONE)];
                            let cands = if v.seat != NONE && single[0] != NONE {
                                &single[..]
                            } else {
                                &cl[..nc]
                            };
                            let q = ChooseQuery {
                                candidates: cands,
                                exclude: v.exclude,
                                held: v.seat,
                                origin: v.origin,
                            };
                            let res = chooser.choose(&q, &seats, &mut arr);
                            if v.seat != NONE {
                                if let Choice::Seat { group, arrival_s } = res {
                                    if group != v.seat {
                                        let old_a = arrival_of(&seats, &mut arr, v.seat);
                                        if old_a.is_finite()
                                            && !(arrival_s <= old_a * 0.70
                                                && old_a - arrival_s >= 120.0)
                                        {
                                            Choice::Seat {
                                                group: v.seat,
                                                arrival_s: old_a,
                                            }
                                        } else {
                                            res
                                        }
                                    } else {
                                        res
                                    }
                                } else {
                                    res
                                }
                            } else {
                                res
                            }
                        };
                        // The side to drive to: the earlier arrival (its own side on a tie).
                        job.side = 0;
                        if let Choice::Seat { group, .. } = job.result {
                            let [a, b] = seats.sides(group);
                            if b.0 != NONE
                                && arr.arrival(b.0, b.1) + seats.side_extra_s(group, 1)
                                    < arr.arrival(a.0, a.1)
                            {
                                job.side = 1;
                            }
                        }
                        arrival = f32::INFINITY;
                        if job.node2 != NONE {
                            if let Choice::Seat { group, .. } = job.result {
                                let (dn, doff) = seats.sides(group)[job.side as usize];
                                arrival = arr.arrival(dn, doff)
                                    + seats.side_extra_s(group, job.side as usize);
                            }
                        }
                        if let Choice::Seat { group, .. } = job.result {
                            let (node, off) = seats.sides(group)[job.side as usize];
                            job.route_len =
                                planner.path(&graph, costs, s, node, off, &mut job.route) as u8;
                            if job.route_len == 0 {
                                job.result = Choice::Unreachable;
                                arrival = f32::INFINITY;
                            }
                        }
                        // CONTRACT 26.4: a route that leaves the chosen id's own set is
                        // searched again under it (the union's shortest path, when inside
                        // it, is its own).
                        let mut dropped = None;
                        if let Choice::Seat { group, .. } = job.result {
                            let id = if job.keep_group == NONE {
                                id_of(&cl[..nc], group)
                            } else {
                                None
                            };
                            let m1 = id.map_or(mask0, mask_of);
                            let len = job.route_len as usize;
                            let src_out = job.lot_src && !graph.admits(node as usize, m1);
                            if m1 != mask0
                                && (src_out
                                    || job.route[1..len]
                                        .iter()
                                        .any(|&x| !graph.admits(x as usize, m1)))
                            {
                                work += s.work;
                                job.remask = true;
                                planner.search(&graph, costs, s, &PlanSource { mask: m1, ..src });
                                let (dn, doff) = seats.sides(group)[job.side as usize];
                                job.route_len = if src_out {
                                    0
                                } else {
                                    planner.path(&graph, costs, s, dn, doff, &mut job.route) as u8
                                };
                                if job.node2 != NONE {
                                    arrival = planner.arrival(&graph, costs, s, dn, doff)
                                        + seats.side_extra_s(group, job.side as usize);
                                }
                                if job.route_len == 0 {
                                    job.result = Choice::Unreachable;
                                    arrival = f32::INFINITY;
                                    dropped = id;
                                }
                            }
                        }
                        work += s.work;
                        // The fallback: leave the unreachable id out and choose again.
                        match dropped {
                            Some(d) if nc > 1 => {
                                let k = cl[..nc].iter().position(|&x| x == d).unwrap_or(0);
                                cl.copy_within(k + 1..nc, k);
                                nc -= 1;
                                job.fallback = job.fallback.saturating_add(1);
                            }
                            _ => break,
                        }
                    }
                    if pass == 0 {
                        if job.node2 != NONE {
                            first_pass =
                                Some((job.result, job.side, job.route, job.route_len, arrival));
                        }
                    } else if let Some((r, side, route, len, a0)) = first_pass {
                        if arrival < a0 {
                            job.node = job.node2;
                            job.offset = job.offset2;
                        } else {
                            job.result = r;
                            job.side = side;
                            job.route = route;
                            job.route_len = len;
                        }
                    }
                }
                job.work = work;
            }
        });
    }

    fn apply_jobs(&mut self, host: &mut dyn Host) {
        for k in 0..self.jobs.len() {
            let job = self.jobs[k];
            let i = job.veh as usize;
            self.route_stats.jobs += 1;
            self.route_stats.job_work += job.work;
            self.route_stats.job_work_max = self.route_stats.job_work_max.max(job.work);
            if job.remask {
                self.route_stats.remask_jobs += 1;
                self.route_stats.remask_work += job.work;
            }
            self.route_stats.fallbacks += u64::from(job.fallback);
            self.veh[i].flags &= !flag::PLANNING;
            let phase = self.veh[i].phase;
            if !matches!(phase, Phase::Waiting | Phase::Driving | Phase::InLot) {
                continue;
            }
            if self.change_stands(&job) {
                continue;
            }
            if job.point {
                if phase == Phase::Driving {
                    self.own_apply(&job);
                }
                continue;
            }
            let moving = matches!(phase, Phase::Driving | Phase::InLot);
            match job.result {
                Choice::Seat { group, .. } => {
                    let g = group as usize;
                    if job.keep_group == NONE {
                        self.count_choice(i, group);
                    }
                    if self.veh[i].seat != group {
                        if !self
                            .rules
                            .chooser
                            .take_seat(&mut self.taken[g], self.free[g])
                        {
                            continue; // taken meanwhile: plan again next tick
                        }
                        if self.veh[i].seat != NONE {
                            self.return_seat(i);
                        }
                        let v = &mut self.veh[i];
                        v.seat = group;
                        v.seat_tick = self.ticks;
                        let trip = v.trip.trip;
                        self.push_event(Event::SeatTaken {
                            trip,
                            seat_group: SeatGroupId(self.group_ids[g]),
                        });
                    }
                    // K18: the far side of a divided segment is reached by the turn back at
                    // the far direction's end, the route's last movement, onto the stop's own
                    // direction.
                    let turn = if job.side == 1 {
                        self.net.group_turn.get(g).copied().unwrap_or(NONE)
                    } else {
                        NONE
                    };
                    // CONTRACT 27.8: a plan from beyond a short lane starts at the node it is on.
                    let (mut route, mut route_len) = (job.route, job.route_len as usize);
                    if job.npre > 0 {
                        let k = job.npre as usize;
                        let n = route_len.min(ROUTE_MAX - k);
                        route.copy_within(0..n, k);
                        route[..k].copy_from_slice(&job.pre[..k]);
                        route_len = n + k;
                    }
                    if turn != NONE {
                        self.turn_stats.planned += 1;
                        if route_len > 0
                            && route_len < ROUTE_MAX
                            && route[route_len - 1] == self.net.group_node2[g]
                        {
                            route[route_len] = self.net.group_node[g];
                            route_len += 1;
                        }
                    }
                    let (dest_node, dest_off) = if job.side == 1 && turn == NONE {
                        (self.net.group_node2[g], self.net.group_offset2[g])
                    } else {
                        (self.net.group_node[g], self.net.group_offset[g])
                    };
                    let cut = route_len == ROUTE_MAX && route[ROUTE_MAX - 1] != dest_node;
                    let v = &mut self.veh[i];
                    v.dest_node = dest_node;
                    v.dest_off = dest_off;
                    v.route_len = route_len as u8;
                    v.route_pos = 0;
                    v.turn_ix = u8::MAX;
                    v.plan_tick = self.ticks;
                    v.flags &= !(flag::NEEDS_PLAN
                        | flag::REROUTE
                        | flag::EDIT_REPLAN
                        | flag::DENIED
                        | flag::ROUTE_CUT);
                    if cut {
                        v.flags |= flag::ROUTE_CUT;
                    }
                    if job.head && v.head_plan_tick == u64::MAX {
                        v.head_plan_tick = self.ticks;
                    }
                    self.routes[i] = route;
                    self.emb_route_forget(i);
                    self.drop_stale_change(i);
                    if job.from_lane != NONE && self.net.lane_use.head_goes {
                        let lane = if job.npre > 0 {
                            self.veh[i].lane
                        } else {
                            job.from_lane
                        };
                        self.head_check(i, lane);
                    }
                }
                Choice::NoFreeSeat => {
                    let waited = self.secs(self.ticks - self.veh[i].created_tick);
                    if waited >= self.p.max_wait_s {
                        self.cancel(i, CancelReason::NoSeat);
                    } else {
                        self.veh[i].retry_tick = self.ticks + self.ticks_for(self.p.seat_retry_s);
                    }
                }
                Choice::Unreachable if job.head && moving => {
                    // CONTRACT 27.8: over the movements of its lane that have a way on it
                    // reaches none of its candidates: it keeps its route, its lane change and
                    // the wait before "cannot continue", as before 27.8; 27.8 gives up there.
                    // From beyond a chain of short lanes: that is given up, and its lane's
                    // movement into the chain left out (housekeeping then finds what is left,
                    // 27.8 or the old wait).
                    let far = job.npre > 0;
                    let lane = if far { self.veh[i].lane } else { job.from_lane };
                    let j = self.net.lanes[lane as usize].junction;
                    if let Some(c) = self.head_replans.get_mut(j as usize) {
                        c[3 + usize::from(far)] += 1;
                    }
                    let next = if job.npre >= 2 { job.pre[1] } else { job.node };
                    let edge_to = &self.net.edge_to;
                    let bits = self.head_bits(lane, |m| edge_to[m.edge as usize] == next);
                    let w = self.head_mem(i, lane);
                    if far {
                        w.head_far_lane = NONE;
                        w.head_far_depth = 0;
                        w.head_skip |= bits;
                    } else {
                        w.head_skip |= HEAD_GAVE_UP;
                    }
                    w.flags &= !(flag::NEEDS_PLAN | flag::REROUTE);
                }
                Choice::Unreachable
                    if moving
                        && !job.head
                        && self.flow_on()
                        && (job.skip_movs != 0 || self.waits_for_a_lane(i, job.from_lane)) =>
                {
                    // Keeping the skipped movement out left no detour to the held/candidate
                    // seat: keep the current route rather than cancelling or dropping the seat.
                    // So too in a lane without a movement (27.14 (i)): its route is good from
                    // the lane beside it, and it gets over when there is a place.
                    let w = &mut self.veh[i];
                    w.plan_tick = self.ticks;
                    w.flags &= !(flag::NEEDS_PLAN | flag::REROUTE);
                }
                Choice::Unreachable => {
                    let v = self.veh[i];
                    if v.flags & flag::EDIT_REPLAN != 0 && moving {
                        // Section 4.5: no route after an edit: hand over at once, or cancel.
                        if v.seat != NONE
                            && host.accepts(
                                self.tick_end(),
                                v.trip.trip,
                                SeatGroupId(self.group_ids[v.seat as usize]),
                            )
                        {
                            self.deliver(i);
                        } else {
                            self.cancel(i, CancelReason::EditNoRoute);
                        }
                    } else if moving && v.seat != NONE {
                        // The held seat cannot be reached from here: choose again without it.
                        self.veh[i].exclude = v.seat;
                        self.return_seat(i);
                        self.veh[i].flags |= flag::NEEDS_PLAN;
                    } else {
                        self.cancel(i, CancelReason::NoRoute);
                    }
                }
            }
        }
    }

    /// CONTRACT 27.14 (i): vehicle `i`, on its way to a seat it holds, stands in a lane that has no
    /// movement at all (`from`, the lane its plan was kept to): no plan from there finds a way,
    /// and none says that its route is no longer one.
    fn waits_for_a_lane(&self, i: usize, from: u32) -> bool {
        let v = &self.veh[i];
        v.phase == Phase::Driving
            && v.seat != NONE
            && v.flags & flag::EDIT_REPLAN == 0
            && v.lane == from
            && self.net.movements_of_lane(from).is_empty()
    }

    /// D1 diagnostics: where a fresh choice went, and why the ids before it were passed.
    fn count_choice(&mut self, i: usize, group: u32) {
        let net = &self.net;
        let v = &self.veh[i];
        let groups = |d: u32| -> &[u32] {
            if d == NONE || d as usize + 1 >= net.dest_offsets.len() {
                return &[];
            }
            &net.dest_groups
                [net.dest_offsets[d as usize] as usize..net.dest_offsets[d as usize + 1] as usize]
        };
        let cands = &v.cand[..v.ncand as usize];
        let Some(rank) = cands.iter().position(|&d| groups(d).contains(&group)) else {
            return;
        };
        let s = &mut self.choice_stats;
        s.choices += 1;
        if rank == 0 {
            s.first += 1;
            return;
        }
        let (mut host, mut ours) = (false, false);
        for &d in &cands[..rank] {
            for &g in groups(d) {
                let g = g as usize;
                host |= self.free[g] > 0;
                ours |= self.free[g] > self.taken[g];
            }
        }
        if ours {
            s.later_other += 1;
        } else if host {
            s.later_taken += 1;
        } else {
            s.later_host_none += 1;
        }
    }

    /// Hand-over accepted: seat back, then deliver (section 4.2 order).
    fn deliver(&mut self, i: usize) {
        let v = self.veh[i];
        if self.delivery_trace.len() < self.delivery_trace.capacity() {
            let node = self.net.lanes[v.lane as usize].node;
            let dest_off = if node == v.dest_node {
                junction::stop_abreast(&self.net, &v, v.lane)
            } else {
                v.dest_off
            };
            self.delivery_trace.push(crate::DeliveryRecord {
                trip: v.trip.trip.0,
                origin: v.origin,
                seat: v.seat,
                launch_tick: v.launch_tick as u32,
                deliver_tick: self.ticks as u32,
                launch_node: self.net.building_node[v.origin as usize],
                kerb_off: self.net.building_offset[v.origin as usize],
                launch_off: v.launch_s,
                dest_node: v.dest_node,
                dest_off,
                node,
                s: v.s,
                route_len: v.route_len,
                by_line: v.s < dest_off,
            });
        }
        self.sample_crossing(i);
        self.sample_turn(i);
        let g = self.veh[i].seat;
        let trip = self.veh[i].trip.trip;
        let gid = SeatGroupId(self.group_ids[g as usize]);
        self.end_vehicle(i);
        self.push_event(Event::Delivered {
            trip,
            seat_group: gid,
        });
        self.stats.delivered += 1;
    }

    // ------------------------------------------------------------------------------------
    // Compute phase: following
    // ------------------------------------------------------------------------------------

    fn run_follow(&mut self) -> ([u64; 16], bool) {
        let mark_odo = self.emb.on && self.emb.mark_due;
        if mark_odo {
            self.emb.mark_due = false;
        }
        let n = self.lists.order.len();
        if n == 0 {
            return ([0; 16], false);
        }
        let next = SyncPtr::new(&mut self.next);
        let keys = SyncPtr::new(&mut self.drive_keys);
        // `why` (with 23.35): the tick each vehicle's result was last computed (embedded only).
        let evals = (self.emb.on && !self.emb.eval_tick.is_empty())
            .then(|| SyncPtr::new(&mut self.emb.eval_tick));
        let evals = evals.as_ref();
        let tick_ix = self.ticks + 1;
        let odo_mark = mark_odo.then(|| SyncPtr::new(&mut self.emb.odo_mark));
        let odo_mark = odo_mark.as_ref();
        let sleeping = AtomicU64::new(0);
        let hard_bits: [AtomicU64; 16] = std::array::from_fn(|_| AtomicU64::new(0));
        let emb_on = self.emb.on;
        let tap = if self.audit.on {
            Some(SyncPtr::new(&mut self.audit.tap))
        } else {
            None
        };
        // E10 step 1: the class tap and the decide's time, per slot.
        let ctap = if self.classes.on {
            Some(SyncPtr::new(&mut self.classes.tap))
        } else {
            None
        };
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
            audit: tap.as_ref(),
            classes: ctap.as_ref(),
            flow_off: !self.flow_on(),
            sig: &self.sig,
            rules: self.lane_rules(),
        };
        let ctap = ctap.as_ref();
        // E10 step 1: vehicle `i`'s class when `drive` is not called, and the decide's ns.
        let class_of = |i: usize, nx: &Next, t0: Option<Instant>, k: Option<u32>| {
            if let (Some(t), Some(ct)) = (t0, ctap) {
                let v = ctx.veh[i].v;
                // SAFETY: slot `i` is this task's own.
                let e = unsafe { ct.get(i) };
                if let Some(k) = k {
                    e[0] = k;
                } else if e[0] == crate::classes::NOT_SEEN as u32 {
                    // A lot curve (`lot_drive` writes no class).
                    use crate::classes::{tap_word, why_a, why_d, OTHER, STANDING};
                    e[0] = if v == 0.0 && nx.v == 0.0 && nx.ds == 0.0 {
                        tap_word(STANDING, why_a::LOT)
                    } else {
                        tap_word(OTHER, why_d::LOT)
                    };
                }
                e[1] = t.elapsed().as_nanos() as u32;
            }
        };
        let order = &self.lists.order;
        let per = self.p.chunk.max(1);
        let n_chunks = n.div_ceil(per);
        let hard_overflow = emb_on && n_chunks > hard_bits.len() * 64;
        self.pool.run(n_chunks, &|c, _w| {
            let mut slept = 0u64;
            let mut chunk_hard = false;
            for &i in &order[c * per..(c * per + per).min(n)] {
                let i = i as usize;
                if let Some(om) = odo_mark {
                    let odo = ctx.veh[i].odo;
                    // SAFETY: each slot appears once in `order`.
                    let dst = unsafe { om.get(i) };
                    if *dst != odo {
                        *dst = odo;
                    }
                }
                let phase = ctx.veh[i].phase;
                if phase != Phase::Driving && phase != Phase::InLot {
                    continue;
                }
                let t0 = ctap.map(|ct| {
                    // SAFETY: slot `i` is this task's own.
                    unsafe { (*ct.get(i))[0] = crate::classes::NOT_SEEN as u32 };
                    Instant::now()
                });
                // SAFETY: each slot appears once in `order`.
                let (nx, key) = unsafe { (next.get(i), keys.get(i)) };
                if phase == Phase::InLot {
                    *nx = follow::lot_drive(&ctx, i);
                    *key = DriveKey::STALE;
                    class_of(i, nx, t0, None);
                    continue;
                }
                // 23.5: moved by the host: it keeps its place and speed, asks for nothing.
                // E20 (23.34): held at its stop, the same.
                if ctx.veh[i].flags & (flag::EMB_HOST_MOVED | flag::EMB_PARKED) != 0 {
                    *nx = Next {
                        v: ctx.veh[i].v,
                        ..Next::idle()
                    };
                    *key = DriveKey::STALE;
                    class_of(
                        i,
                        nx,
                        t0,
                        Some(crate::classes::tap_word(
                            crate::classes::STANDING,
                            crate::classes::why_a::HOST,
                        )),
                    );
                    continue;
                }
                let k = follow::drive_key(&ctx, i);
                // Standing behind a leader, nothing it reads has changed: the same result.
                if nx.idles() && k.is_some_and(|k| k == *key) {
                    slept += 1;
                    class_of(i, nx, t0, Some(crate::classes::SLEPT as u32));
                    continue;
                }
                *nx = follow::drive(&ctx, i);
                *key = k.unwrap_or(DriveKey::STALE);
                if let Some(e) = evals {
                    // SAFETY: each slot appears once in `order`.
                    unsafe { *e.get(i) = tick_ix };
                }
                if emb_on && nx.hard {
                    chunk_hard = true;
                }
                class_of(i, nx, t0, None);
            }
            if chunk_hard && !hard_overflow {
                hard_bits[c >> 6].fetch_or(1u64 << (c & 63), AtomicOrdering::Relaxed);
            }
            sleeping.fetch_add(slept, AtomicOrdering::Relaxed);
        });
        self.stats.slept += sleeping.into_inner();
        self.stats.driven += self.stats.vehicles_on_network as u64;
        let out_bits = std::array::from_fn(|k| hard_bits[k].load(AtomicOrdering::Relaxed));
        (out_bits, hard_overflow)
    }

    // ------------------------------------------------------------------------------------
    // Commit: moves, stop lines, boxes, hand-overs
    // ------------------------------------------------------------------------------------

    fn commit_moves(&mut self, host: &mut dyn Host) {
        let tau = self.tick_s();
        if self.audit.on {
            self.audit_before();
        }
        if self.hard_tally_on {
            self.tally_hard();
        }
        // Motion, in parallel: each vehicle's own state only. It marks the vehicles that cross
        // a lane end, leave a box with their rear, or reach their curb.
        let n = self.lists.order.len();
        let hard = AtomicU64::new(0);
        let walled = AtomicU64::new(0);
        let zeroed = AtomicU64::new(0);
        {
            let veh = SyncPtr::new(&mut self.veh);
            let mark = SyncPtr::new(&mut self.commit_mark);
            let (next, net, p, order) = (&self.next, &self.net, self.p, &self.lists.order);
            let sig = &self.sig;
            let list_pos = &self.lists.list_pos;
            let routes = &self.routes;
            let emb_exit = &self.emb.exit;
            // E20 (23.34): with the arrivals held, a vehicle on its stop's stretch is looked
            // at after every tick.
            let emb_hold = self.emb.on && self.emb.hold;
            let per = p.chunk.max(1);
            let tick = self.ticks;
            // CONTRACT 12.7: in the embedded mode the drawn sideways offset is gone by the
            // window's last tick (the call's, or the frame's): the ticks left, this one in.
            let win_left = if self.emb.on && self.emb.win_last != u64::MAX {
                self.emb
                    .win_last
                    .saturating_add(1)
                    .saturating_sub(tick)
                    .max(1) as f32
            } else {
                0.0
            };
            // E10 step 1: each vehicle's motion, timed.
            let mvp = self
                .classes
                .on
                .then(|| SyncPtr::new(&mut self.classes.move_ns));
            let mv_tap = mvp.as_ref();
            // CONTRACT 23.35 (embedded only): the tick that last changed each vehicle's place.
            let moved = (self.emb.on && !self.emb.moved_tick.is_empty())
                .then(|| SyncPtr::new(&mut self.emb.moved_tick));
            let moved = moved.as_ref();
            self.pool.run(n.div_ceil(per), &|c, _w| {
                let mut h = 0u64;
                let mut wl = 0u64;
                let mut z = 0u64;
                for &i in &order[c * per..(c * per + per).min(n)] {
                    let i = i as usize;
                    // SAFETY: each slot appears once in `order`; a chunk touches its own.
                    let (v, m) = unsafe { (veh.get(i), mark.get(i)) };
                    *m = 0;
                    if v.phase == Phase::Waiting {
                        // A launch candidate (the launch pass decides, in order).
                        if v.seat != NONE && v.route_len != 0 && v.flags & flag::NEEDS_PLAN == 0 {
                            *m = MARK_LAUNCH;
                        } else if v.seat == NONE
                            && v.flags & flag::NEEDS_PLAN != 0
                            && v.retry_tick > tick
                        {
                            v.hold = Hold::NoSeat;
                        } else {
                            v.hold = Hold::Planning;
                        }
                        continue;
                    }
                    if v.phase != Phase::Driving && v.phase != Phase::InLot {
                        continue;
                    }
                    let nx = &next[i];
                    let t_mv = mv_tap.map(|_| Instant::now());
                    // A vehicle that reaches its entry curve's end in this tick arrives: its
                    // stop is the arrival, not a brake in traffic (on curves of 2.7 to 4.2 m it
                    // cannot stop from the turn-in speed at its braking; docs/lot_hard_brakes.md).
                    let arrives = v.phase == Phase::InLot && {
                        let l = &net.lanes[v.lane as usize];
                        !net.lot_lanes[l.lot as usize].exit
                            && v.s + nx.ds >= l.length - lot_reach_m(&p)
                    };
                    if nx.hard && !arrives {
                        h += 1;
                    }
                    // K17: it slowed with a crossing in use within its request distance (on a
                    // lane the crossing crosses, or on the crosser's own lane).
                    if nx.cross_wall != 0 && nx.v < v.v - 1e-4 {
                        wl += if nx.cross_wall == 2 { 1 } else { 1 << 32 };
                    }
                    if nx.held {
                        v.seam_hold = v.seam_hold.saturating_add(1);
                    } else if v.seam_hold != 0 && v.phase == Phase::Driving {
                        let l = &net.lanes[v.lane as usize];
                        if !l.is_box() && net.seam_out[v.lane as usize] == NONE {
                            v.seam_hold = 0;
                        }
                    }
                    v.v = nx.v;
                    let s0 = v.s;
                    v.s += nx.ds;
                    v.odo += nx.ds as f64;
                    if let Some(mt) = moved {
                        if v.s.to_bits() != s0.to_bits() {
                            // SAFETY: each slot appears once in `order`.
                            unsafe { *mt.get(i) = tick + 1 };
                        }
                    }
                    // 23.35 (b): a speed whose move in one tick is less than one ulp of its
                    // place is zero, in both modes (docs/e21/handback_rest.md, docs/e21/crawl_full.md).
                    if v.v > 0.0 && v.v * tau < crate::math::ulp(v.s) {
                        v.v = 0.0;
                        z += 1;
                    }
                    if v.v < p.standing_speed {
                        v.stand_s += tau;
                    } else {
                        v.stand_s = 0.0;
                    }
                    // The release at the green's end: whether it stands through the green.
                    // Also tracks a lane head standing at an upstream non-signal line whose
                    // short-lane chain (CONTRACT 20.1) reaches a green signal.
                    if p.left_release && v.phase == Phase::Driving {
                        let own_light = junction::approach_light(net, sig, v.lane);
                        let direct_green = own_light == Some(Light::Green);
                        let chain_green = own_light.is_none()
                            && v.ncommit == 0
                            && list_pos[i] == 0
                            && nx.req_mov != NONE
                            && net.lanes[v.lane as usize].length - v.s <= p.stop_zone_m
                            && {
                                let m2 = chained_signal_movement(
                                    net,
                                    emb_exit,
                                    &p,
                                    v,
                                    i,
                                    &routes[i][..v.route_len as usize],
                                    nx.req_mov,
                                );
                                m2 != NONE
                                    && junction::approach_light(
                                        net,
                                        sig,
                                        net.movements[m2 as usize].from_lane,
                                    ) == Some(Light::Green)
                            };
                        if direct_green || chain_green {
                            if v.v < p.standing_speed {
                                v.flags |= flag::STOOD_GREEN;
                                // At the line means the lane's head (CONTRACT 16.2): a vehicle
                                // standing within the stop zone behind a short head is behind the
                                // line, and its release must reach the line within the yellow.
                                if chain_green
                                    || (net.lanes[v.lane as usize].length - v.s <= p.stop_zone_m
                                        && list_pos[i] == 0)
                                {
                                    v.flags |= flag::STOOD_AT_LINE;
                                }
                            } else {
                                v.flags &= !(flag::STOOD_GREEN | flag::STOOD_AT_LINE);
                            }
                        }
                    }
                    let mut d = p.lateral_speed * tau;
                    if win_left > 0.0 {
                        d = d.max(v.lat.abs() / win_left);
                    }
                    v.lat = if v.lat > d {
                        v.lat - d
                    } else if v.lat < -d {
                        v.lat + d
                    } else {
                        0.0
                    };
                    let lane = &net.lanes[v.lane as usize];
                    if v.phase == Phase::InLot {
                        if v.s >= lane.length - lot_reach_m(&p) {
                            *m = MARK_COMMIT;
                        }
                    } else if v.flags & flag::EMB_HOST_MOVED != 0 {
                        // 23.5: the host's to move; nothing to commit.
                    } else if v.s >= lane.length
                        || (emb_hold && v.flags & flag::EMB_STOP != 0 && on_stop_stretch(net, v))
                        || ((v.rear_mov != NONE || v.flags & flag::EMB_REAR_UNKNOWN != 0)
                            && !lane.is_box()
                            && v.s >= v.trip.vehicle.length_m)
                        || (v.has_rear_up() && v.odo >= v.rear_up_next_at())
                        || at_curb(net, &p, v, list_pos[i] == 0)
                    {
                        *m = MARK_COMMIT;
                    }
                    if let (Some(t), Some(mt)) = (t_mv, mv_tap) {
                        // SAFETY: slot `i` is this task's own.
                        unsafe { *mt.get(i) = t.elapsed().as_nanos() as u32 };
                    }
                }
                hard.fetch_add(h, AtomicOrdering::Relaxed);
                walled.fetch_add(wl, AtomicOrdering::Relaxed);
                zeroed.fetch_add(z, AtomicOrdering::Relaxed);
            });
        }
        self.ulp_zeroed += zeroed.into_inner();
        let wl = walled.into_inner();
        self.cross_stats.braked_for += wl & 0xFFFF_FFFF;
        self.cross_stats.braked_own += wl >> 32;
        let after_edit = self
            .secs_since_edit()
            .is_some_and(|s| s <= self.p.edit_settle_s);
        if after_edit {
            self.stats.hard_brakes_after_edit += hard.into_inner();
        } else {
            self.stats.hard_brakes += hard.into_inner();
        }
        // The merge spots of the last tick have been read by the compute phase.
        self.lists.merge_front.fill(f32::INFINITY);
        // In processing order: lane ends, boxes, curbs.
        for k in 0..n {
            let i = self.lists.order[k] as usize;
            if self.commit_mark[i] & MARK_COMMIT == 0 {
                continue;
            }
            if self.veh[i].phase == Phase::InLot {
                self.lot_end(i, host);
                continue;
            }
            let reserve = junction::promise_m(&self.p, &self.veh[i]);
            // CONTRACT 23.33: it entered its box from past its line beside a vehicle the host has
            // behind it.
            let mut passes = false;
            // Lane ends: into a box (needs a grant), or out of a box into its exit lane.
            loop {
                let v = self.veh[i];
                let lane = self.net.lanes[v.lane as usize];
                if v.s < lane.length {
                    break;
                }
                if !lane.is_box() {
                    if v.ncommit == 0
                        || self.net.movements[v.commits[0] as usize].from_lane != v.lane
                    {
                        // Never without a grant: stop at the line (the cap prevents this).
                        // 23.6: a vehicle taken over already past its line stays where it
                        // was; it is never moved back (and is not counted: nothing clamped it).
                        let before = v.s - self.next[i].ds;
                        if before < lane.length {
                            self.stats.line_clamps += 1;
                        }
                        let w = &mut self.veh[i];
                        w.s = if before >= lane.length {
                            before
                        } else {
                            before.max(lane.length - 0.01)
                        };
                        w.v = 0.0;
                        break;
                    }
                    let m = v.commits[0];
                    let mv = self.net.movements[m as usize];
                    // E16 (Option A1): an `EMB_OVER_LINE` vehicle (`v.s > lane.length`) would
                    // enter `mv.lane` at `excess = v.s - lane.length` (and spill onto `mv.to_lane`
                    // if `excess >= blen`). Defer the transition on this tick while a vehicle
                    // already in that target space would be overlapped or jumped ahead of;
                    // not for one the host has behind it (CONTRACT 23.33).
                    let over = if v.flags & flag::EMB_OVER_LINE != 0 {
                        self.emb_over_line(i, v.lane, m, v.s - lane.length)
                    } else {
                        OverLine::Clear
                    };
                    passes |= over == OverLine::Passes;
                    if over == OverLine::Blocked {
                        let ds = self.next[i].ds;
                        let w = &mut self.veh[i];
                        w.s -= ds;
                        w.odo -= f64::from(ds);
                        w.v = 0.0;
                        break;
                    }
                    if v.flags & flag::EMB_REAR_UNKNOWN != 0 {
                        // Its front leaves the lane before its rear was known to. Its rear has
                        // left the box behind once its front is its length past the lane's
                        // start: let go then; before, a long vehicle on a short lane still has
                        // its rear there, and the lane's movements in stay held (the upstream
                        // rear hold, released at that odometer). Under the flow pack only: the
                        // default-off path lets go at once, bit for bit as before (
                        // see `upstream_rear_hold`).
                        let len = v.trip.vehicle.length_m;
                        if v.s >= len || !self.upstream_rear_hold() {
                            self.emb_rear_hold(v.lane, false);
                        } else {
                            let at = v.odo - f64::from(v.s) + f64::from(len);
                            self.hold_rear_up(i, NONE, v.lane, at);
                        }
                        self.veh[i].flags &= !flag::EMB_REAR_UNKNOWN;
                    }
                    self.push_grant(v.trip.trip.0, grant_kind::ENTER, m);
                    Self::push_trace(
                        &mut self.route_trace,
                        RouteRecord {
                            tick: self.ticks as u32,
                            trip: v.trip.trip.0,
                            kind: if v.flags & flag::TABLED != 0 {
                                trace_kind::PASS_TABLE
                            } else {
                                trace_kind::PASS_ROUTE
                            },
                            node: lane.node,
                            edge: mv.edge,
                            junction: lane.junction,
                            target: v.dest_node,
                        },
                    );
                    // S10's bench log: a left out of the watched junction's approaches.
                    if mv.junction == self.watch_ix
                        && matches!(mv.kind, TurnKind::Left | TurnKind::UTurn)
                        && lane.node != NONE
                    {
                        let g = self.net.node_group[lane.node as usize] as usize;
                        self.watch_cur[g][2] += 1.0;
                    }
                    // Measures: the light its group showed when its front crossed the line.
                    let node = lane.node as usize;
                    let j = &self.net.junctions[mv.junction as usize];
                    if j.signal != NONE
                        && self.net.node_control[node] == traffic_contract::Control::Signal
                    {
                        // Diagnostics: entries of released lefts (head / behind) by the light
                        // (yellow, all-red, red after the all-red); others' on red.
                        {
                            let s = &self.sig[j.signal as usize];
                            let l = s.lights[self.net.node_group[node] as usize];
                            let col = match l {
                                Light::Green => 3,
                                Light::Yellow => 0,
                                Light::Red if s.lights.iter().all(|&x| x == Light::Red) => 1,
                                Light::Red => 2,
                            };
                            let released = v.flags & flag::RELEASED != 0;
                            let rtor = v.flags & flag::RTOR_GRANT != 0;
                            if released {
                                let row = usize::from(v.flags & flag::RELEASED_BEHIND != 0);
                                self.release_tally[row * 4 + col] += 1;
                            } else if l == Light::Red && !rtor {
                                self.release_tally[8 + col] += 1;
                            }
                            // Every entry on red that `red_crossings` or 20.4 counts.
                            if l == Light::Red
                                && !(released && col == 1)
                                && !rtor
                                && self.hard_tally_on
                                && self.red_samples.len() < 256
                            {
                                let r = self.red_probe.get(i).copied().flatten();
                                let (rt, rc, rl, rv, rd, rs, rst, rsp) =
                                    r.unwrap_or((u64::MAX, 0, 0, 0.0, 0.0, false, 0.0, 0.0));
                                self.red_samples.push([
                                    self.ticks as f64,
                                    v.trip.trip.0 as f64,
                                    if r.is_some() { rt as f64 } else { -1.0 },
                                    rc as f64,
                                    rl as f64,
                                    rv as f64,
                                    rd as f64,
                                    f64::from(u8::from(rs)),
                                    rst as f64,
                                    f64::from(u8::from(col == 1)),
                                    v.v as f64,
                                    lane.junction as f64,
                                    v.ncommit as f64,
                                    lane.length as f64,
                                    v.trip.vehicle.length_m as f64,
                                    rsp as f64,
                                    f64::from(u8::from(released)),
                                ]);
                            }
                        }
                        match self.sig[j.signal as usize].lights[self.net.node_group[node] as usize]
                        {
                            Light::Red if v.flags & flag::EDIT_GRANT != 0 => {
                                self.stats.red_crossings_by_edit += 1;
                            }
                            Light::Red
                                if v.flags & flag::RELEASED != 0
                                    && self.sig[j.signal as usize]
                                        .lights
                                        .iter()
                                        .all(|&l| l == Light::Red) =>
                            {
                                self.stats.released_all_red_entries += 1;
                            }
                            // CONTRACT 16.6: right turn on red from the kerb lane.
                            Light::Red if v.flags & flag::RTOR_GRANT != 0 => {
                                self.stats.right_turns_on_red += 1;
                            }
                            // CONTRACT 20.4: out of a lane it cannot stand in, the vehicle had
                            // no place to stop clear of every box (`give_back_from`).
                            Light::Red
                                if !junction::stops_clear(&self.net, &self.p, &v, mv.from_lane) =>
                            {
                                self.stats.committed_after_green_entries += 1;
                            }
                            // N1 (CGT): a Continuous Green T movement, which nothing out of the
                            // stem meets, in the mainline's red; not under a box hold.
                            Light::Red
                                if self.flow_on()
                                    && self.mov_cgt[m as usize]
                                    && !self.sig_hold[j.signal as usize] =>
                            {
                                self.stats.cgt_entries += 1;
                            }
                            Light::Red => {
                                self.stats.red_crossings += 1;
                            }
                            Light::Yellow => self.stats.yellow_crossings += 1,
                            Light::Green => {}
                        }
                    }
                    self.veh[i].flags &= !flag::RTOR_GRANT;
                    let clear_released = v.ncommit <= 1
                        || (j.signal != NONE
                            && self.net.node_control[node] == traffic_contract::Control::Signal
                            && self.sig[j.signal as usize].lights
                                [self.net.node_group[node] as usize]
                                != Light::Green);
                    if clear_released {
                        self.veh[i].flags &= !(flag::RELEASED | flag::RELEASED_BEHIND);
                    }
                    if let Some(p) = self.red_probe.get_mut(i) {
                        *p = None;
                    }
                    // E19: the embedded mode measures the roads when the routes are its own.
                    if v.cross_edge != NONE && (!self.emb.on || self.emb.own_routes) {
                        let sample = Traversal {
                            edge: v.cross_edge,
                            seconds: self.secs(self.ticks - v.cross_tick) + tau,
                        };
                        let g = self.net.graph();
                        self.rules.planner.record(&g, &mut self.costs, sample);
                    }
                    self.lists.last_exit[v.lane as usize] = i as u32;
                    self.lists.last_exit_odo[v.lane as usize] = v.odo - (v.s - lane.length) as f64;
                    self.lists.last_exit_trip[v.lane as usize] = v.trip.trip.0;
                    self.lists.last_exit_given[v.lane as usize] = v.given;
                    self.lists.last_exit_mov[v.lane as usize] = m;
                    if !self.short_exit_trace.is_empty()
                        && self.net.lanes[mv.to_lane as usize].length < self.short_exit_m
                    {
                        if let Some(x) = self.short_exit_trace.get_mut(v.trip.trip.0 as usize) {
                            *x = true;
                        }
                    }
                    if self.emb.on && self.emb.plain_mov[i] == m {
                        self.emb.plain_mov[i] = NONE;
                    }
                    if self.emb.on {
                        self.emb_pass_mark(i, self.net.lanes[mv.to_lane as usize].node);
                    }
                    let w = &mut self.veh[i];
                    w.commits.copy_within(1.., 0);
                    w.ncommit -= 1;
                    w.cross_edge = mv.edge;
                    w.cross_tick = self.ticks;
                    w.prev_lane = w.lane;
                    w.s -= lane.length;
                    w.lane = mv.lane;
                    w.route_pos += 1;
                    w.node_tick = self.ticks;
                    // E8: it leaves the direction its exit-lane table was given for.
                    w.flags &= !(flag::STOPPED_AT_LINE
                        | flag::DENIED
                        | flag::EMB_EXIT_TABLE
                        | flag::EMB_OVER_LINE);
                    if w.ncommit == 0 {
                        w.flags &= !flag::EDIT_GRANT;
                    }
                } else {
                    let m = lane.movement;
                    self.push_grant(v.trip.trip.0, grant_kind::EXIT, m);
                    let to = self.net.movements[m as usize].to_lane;
                    self.lists.last_exit[v.lane as usize] = i as u32;
                    self.lists.last_exit_odo[v.lane as usize] = v.odo - (v.s - lane.length) as f64;
                    self.lists.last_exit_trip[v.lane as usize] = v.trip.trip.0;
                    self.lists.last_exit_given[v.lane as usize] = v.given;
                    self.lists.last_exit_mov[v.lane as usize] = m;
                    let r = &mut self.lists.reserved[to as usize];
                    *r = (*r - reserve).max(0.0);
                    if v.rear_mov != NONE {
                        // Out of a second box with its rear still in the first (a vehicle
                        // longer than the short road lane and the box after that box): its
                        // front is `v.s` past that road lane's end, `v.s + road` past the
                        // first box's end. The first box stays held (the upstream rear hold)
                        // until its rear has left it; else it is free now, as it always was.
                        // Boxes held so far further back keep their own slots (a bus across
                        // three or four short boxes holds each until its rear has left it).
                        // Under the flow pack only (`upstream_rear_hold`): the default-off path
                        // lets go at once, bit for bit as before.
                        let rm = self.net.movements[v.rear_mov as usize];
                        let len = v.trip.vehicle.length_m;
                        let past = if self.upstream_rear_hold()
                            && rm.to_lane == self.net.movements[m as usize].from_lane
                        {
                            v.s + self.net.lanes[rm.to_lane as usize].length
                        } else {
                            f32::INFINITY
                        };
                        if past < len {
                            let at = v.odo - f64::from(past) + f64::from(len);
                            self.hold_rear_up(i, v.rear_mov, NONE, at);
                        } else {
                            self.push_grant(v.trip.trip.0, grant_kind::CLEAR, v.rear_mov);
                            self.release_mov(v.rear_mov);
                        }
                    }
                    if self.entry_log.len() < self.entry_log.capacity() {
                        self.entry_log.push(crate::EntryRecord {
                            tick: self.ticks,
                            trip: v.trip.trip.0,
                            lane: to,
                        });
                    }
                    let w = &mut self.veh[i];
                    w.rear_mov = m;
                    w.prev_lane = w.lane;
                    w.s -= lane.length;
                    w.lane = to;
                    // Not in the lane's list until the next rebuild: no insertion beside it
                    // in this tick's later passes.
                    self.lists.insert_tick[to as usize] = self.ticks;
                }
            }
            if passes {
                self.emb_passed(i);
            }
            // The rear has left a box further back (an upstream rear hold): that one is free
            // again, each on its own. Its rear leaving the box behind its front (below) has it
            // out of all of them.
            let v = self.veh[i];
            if v.has_rear_up() {
                let all =
                    !self.net.lanes[v.lane as usize].is_box() && v.s >= v.trip.vehicle.length_m;
                for k in 0..REAR_UP_MAX {
                    if v.rear_up_is_held(k) && (all || v.odo >= v.rear_up[k].at) {
                        self.release_rear_up_slot(i, k, true);
                    }
                }
            }
            // The rear has left the box: the movement is free again.
            if v.rear_mov != NONE
                && !self.net.lanes[v.lane as usize].is_box()
                && v.s >= v.trip.vehicle.length_m
            {
                self.push_grant(v.trip.trip.0, grant_kind::CLEAR, v.rear_mov);
                self.release_mov(v.rear_mov);
                self.veh[i].rear_mov = NONE;
            }
            if v.flags & flag::EMB_REAR_UNKNOWN != 0
                && !self.net.lanes[v.lane as usize].is_box()
                && v.s >= v.trip.vehicle.length_m
            {
                self.emb_rear_hold(v.lane, false);
                self.veh[i].flags &= !flag::EMB_REAR_UNKNOWN;
            }
            if self.emb.on
                && self.emb.plain_mov[i] != NONE
                && !self.net.lanes[v.lane as usize].is_box()
                && v.s >= v.trip.vehicle.length_m
            {
                self.emb.plain_mov[i] = NONE;
            }
            // CONTRACT 12.4, 12.9: at the host's stop it is reported and leaves the step.
            // E20 (23.34): with the arrivals held, it stays until the host takes it.
            if v.flags & flag::EMB_STOP != 0 {
                if v.flags & flag::EMB_HOST_MOVED == 0 {
                    if self.emb.hold {
                        self.emb_stop_tick(i);
                    } else if at_curb(&self.net, &self.p, &v, self.lists.list_pos[i] == 0) {
                        self.emb_arrive(i);
                    }
                }
                continue;
            }
            // Arrival at a lot: it turns in when the entry curve has room; on the far side
            // (CONTRACT 22.14, K17) it crosses the road when it may.
            if at_curb(&self.net, &self.p, &v, self.lists.list_pos[i] == 0)
                && self.net.group_entry[v.seat as usize] != NONE
            {
                let c = self.net.crossing_of(v.seat, v.dest_node);
                if c != NONE {
                    if self.try_cross(i, c) {
                        self.count_kerb_delivery(&v);
                    }
                } else if self.enter_lot(i) {
                    self.count_kerb_delivery(&v);
                }
            } else if at_curb(&self.net, &self.p, &v, self.lists.list_pos[i] == 0) {
                // Arrival at the curb.
                let gid = SeatGroupId(self.group_ids[v.seat as usize]);
                if host.accepts(self.tick_end(), v.trip.trip, gid) {
                    self.count_kerb_delivery(&v);
                    self.deliver(i);
                } else {
                    self.stats.refused += 1;
                    Self::push_trace(
                        &mut self.route_trace,
                        RouteRecord {
                            tick: self.ticks as u32,
                            trip: v.trip.trip.0,
                            kind: trace_kind::REFUSED,
                            node: self.net.lanes[v.lane as usize].node,
                            edge: NONE,
                            junction: NONE,
                            target: v.dest_node,
                        },
                    );
                    self.push_event(Event::Refused {
                        trip: v.trip.trip,
                        seat_group: gid,
                    });
                    let w = &mut self.veh[i];
                    w.refusals += 1;
                    w.flags |= flag::NEEDS_PLAN | flag::REROUTE;
                    if w.refusals >= self.p.max_refusals {
                        w.refusals = 0;
                        w.exclude = v.seat;
                        self.return_seat(i);
                    }
                }
            }
        }
    }

    /// CONTRACT 27.10 after the lane changes, in processing order: each asker's ask (begun,
    /// in, lapsed after one cycle of its junction), each answerer that let one in, and the
    /// let-in of every lane for the next tick's compute phase.
    fn commit_asks(&mut self) {
        if !self.net.lane_use.let_over {
            return;
        }
        self.lists.let_in.fill(crate::state::LetIn::NONE);
        let lapse = self.ticks_for(self.net.lane_use.ask_lapse_s);
        let now = self.ticks;
        let n = self.lists.order.len();
        // Speed C: each vehicle's own ask state in parallel (it reads only its own fields, its
        // `Next`, the net and the lights); then, in the processing order as before, the
        // shared tallies, the let-in marks and the lanes' let-ins.
        {
            let per = self.p.chunk.max(1);
            let veh = SyncPtr::new(&mut self.veh);
            let codes = SyncPtr::new(&mut self.ask_code);
            let (order, next, net, sig) = (&self.lists.order, &self.next, &self.net, &self.sig);
            self.pool.run(n.div_ceil(per), &|c, _w| {
                for &i in &order[c * per..(c * per + per).min(n)] {
                    let i = i as usize;
                    // SAFETY: each slot appears once in `order`; the task touches only slot
                    // `i` of each.
                    let (w, code) = unsafe { (veh.get(i), codes.get(i)) };
                    *code = ask_own(w, next[i].ask, next[i].answer, net, sig, now, lapse);
                }
            });
        }
        for k in 0..n {
            let i = self.lists.order[k] as usize;
            let code = self.ask_code[i];
            if code == 0 {
                continue;
            }
            let own = self.veh[i].lane;
            let lane = self.net.lanes[own as usize];
            let j = lane.junction as usize;
            let answer = self.veh[i].answer;
            if code & ASK_ANSWER != 0 && self.veh[answer as usize].lane == own {
                // The asker is in, ahead of it: one let in on this segment.
                self.veh[i].let_node = lane.node;
            }
            for (bit, t) in [(ASK_NEW, 0), (ASK_DONE, 1), (ASK_LAPSED, 2)] {
                if code & bit != 0 {
                    if let Some(c) = self.let_stats.get_mut(j) {
                        c[t] += 1;
                    }
                }
            }
            if code & ASK_LET_IN == 0 {
                continue;
            }
            // The lane's let-in: the earliest ask (in processing order on a tie).
            let w = &self.veh[i];
            let (ask, tick, s_front, len) = (w.ask_lane, w.ask_tick, w.s, w.trip.vehicle.length_m);
            let li = self.lists.let_in[ask as usize];
            if li.slot == NONE || self.veh[li.slot as usize].ask_tick > tick {
                // CONTRACT 27.13 (b): its place in the wanted lane's own metres, abreast; its
                // rear the further back of its front plus its length and its rear abreast.
                let to_end = self.net.abreast_to_end(own, ask, lane.length - s_front);
                let rear = (to_end + len).max(self.net.abreast_to_end(
                    own,
                    ask,
                    lane.length - s_front + len,
                ));
                self.lists.let_in[ask as usize] = crate::state::LetIn {
                    slot: i as u32,
                    to_end,
                    len: if rear == to_end + len {
                        len
                    } else {
                        rear - to_end
                    },
                };
            }
        }
    }

    /// The lane vehicle `i` is about to change into, as this tick's decide found it a place
    /// (`NONE`: it changes none). Only under `lane_flow::ROLL`.
    fn change_into(&self, i: usize) -> u32 {
        let (v, lc) = (&self.veh[i], self.next[i].lc);
        if lc == 0
            || self.lane_rules() & crate::lane_flow::ROLL == 0
            || v.phase != Phase::Driving
            || v.ncommit != 0
            || v.route_pos as usize + 1 >= v.route_len as usize
        {
            return NONE;
        }
        let lane = &self.net.lanes[v.lane as usize];
        if lane.is_box() || lane.is_lot() {
            return NONE;
        }
        let k = lane.lane_no as i16 + i16::from(lc);
        self.net.lane_of(lane.node, k as u8)
    }

    /// CONTRACT 27.14 (j): `job` lets a vehicle go on from its lane because that is a wrong one
    /// for its route ([`follow::wrong_lane`]), and this tick's decide found it a place in a lane
    /// that is not: it keeps its route and changes; the plan is dropped (true).
    fn change_stands(&mut self, job: &PlanJob) -> bool {
        let i = job.veh as usize;
        let v = &self.veh[i];
        // Planned for that alone: not for an edit, a crossing given up, a seat refused.
        if !job.head
            || v.flags & flag::REROUTE == 0
            || v.flags & (flag::EDIT_REPLAN | flag::NO_CROSS | flag::ROUTE_CUT) != 0
            || v.exclude != NONE
            || v.refusals != 0
            || (!job.point && v.seat == NONE)
        {
            return false;
        }
        let to = self.change_into(i);
        if to == NONE || self.routes[i][v.route_len as usize - 1] != v.dest_node {
            return false;
        }
        let next = self.routes[i][v.route_pos as usize + 1];
        let c = self.ctx();
        if !follow::wrong_lane(&c, i, v.lane, next)
            || follow::wrong_lane(&c, i, to, next)
            || !follow::lane_change_ok(&c, i, to)
        {
            return false;
        }
        self.veh[i].flags &= !(flag::NEEDS_PLAN | flag::REROUTE);
        true
    }

    /// CONTRACT 27.14 (j): a lane change decided this tick, on the route vehicle `i` had before
    /// the plan just applied, is not made where it leads out of a lane that is right for the
    /// new route into a wrong one.
    pub(crate) fn drop_stale_change(&mut self, i: usize) {
        let to = self.change_into(i);
        if to == NONE {
            return;
        }
        let v = &self.veh[i];
        let next = self.routes[i][v.route_pos as usize + 1];
        let c = self.ctx();
        if !follow::wrong_lane(&c, i, v.lane, next) && follow::wrong_lane(&c, i, to, next) {
            self.next[i].lc = 0;
        }
    }

    fn commit_lane_changes(&mut self) {
        if !self.p.lane_changes {
            return;
        }
        for k in 0..self.lists.order.len() {
            let i = self.lists.order[k] as usize;
            let lc = self.next[i].lc;
            if lc == 0 {
                continue;
            }
            let v = self.veh[i];
            if lc == 0 || v.phase != Phase::Driving {
                continue;
            }
            let lane = self.net.lanes[v.lane as usize];
            if lane.is_box() {
                continue;
            }
            let target = self
                .net
                .lane_of(lane.node, (lane.lane_no as i16 + lc as i16) as u8);
            if target == NONE || !follow::lane_change_ok(&self.ctx(), i, target) {
                continue;
            }
            // Its grants over the seams ahead go with it into the new lane, or it stays.
            if v.ncommit != 0 {
                let Some(new) = self.seam_swap(i, target) else {
                    continue;
                };
                self.swap_grants(i, &new[..v.ncommit as usize]);
            }
            let width = self.net.node_lane_width[lane.node as usize];
            let mut lat = if lc > 0 { -width } else { width };
            if self.emb.on {
                // CONTRACT 12.7: drawn sideways only, and gone by the window's last tick.
                self.emb.stats.lane_changes += 1;
                let left = self.emb.win_last.saturating_sub(self.ticks);
                if width > self.p.lateral_speed * self.tick_s() * left as f32 {
                    self.emb.stats.lane_changes_fast += 1;
                }
                if left == 0 {
                    lat = 0.0;
                }
            }
            // CONTRACT 27.13 (a): abreast of where it was, the same fraction of the new lane's
            // length (never past its end: `lane_change_ok` refused that).
            let s = self.net.abreast(v.lane, target, v.s);
            if self.emb.on && i < self.emb.moved_tick.len() {
                // 23.35: a lane change changes its place.
                self.emb.moved_tick[i] = self.ticks + 1;
            }
            let w = &mut self.veh[i];
            w.lane = target;
            w.s = s;
            w.prev_lane = NONE;
            w.lat = lat;
            w.flags &= !(flag::STOPPED_AT_LINE | flag::DENIED);
            if self.p.lane_change_give_back && w.ncommit == 0 {
                // K20 (CONTRACT 19.11 for a lane change): the vehicles behind it on its new
                // lane are looked at once the lists hold it.
                w.flags |= flag::JOINED | flag::LC_JOINED;
                self.joins_pending += 1;
            }
            self.lists.insert_tick[target as usize] = self.ticks;
            self.audit
                .inserted(i, self.ticks, crate::audit::ev::LANE_CHANGE);
        }
    }

    /// The grants vehicle `i` would hold in lane `target` beside its own, when every grant it
    /// holds is over a plain seam: the same seams out of that lane. `None` if one of its grants
    /// is not over a seam or has no such place there, a vehicle ahead there waits for a seam it
    /// holds, one behind there holds a right beyond the last of them, or the right would not be
    /// given now.
    fn seam_swap(&self, i: usize, target: u32) -> Option<[u32; crate::state::MAX_COMMITS]> {
        let v = &self.veh[i];
        let n = v.ncommit as usize;
        if !self.flow_on() {
            return None;
        }
        let s = self.net.abreast(v.lane, target, v.s);
        let mut dist = self.net.lanes[target as usize].length - s;
        let mut out = [NONE; crate::state::MAX_COMMITS];
        let mut lane = target;
        for (k, &old) in v.commits[..n].iter().enumerate() {
            let m = self.net.seam_out[lane as usize];
            if m == NONE || !self.net.mov_seam[old as usize] {
                return None;
            }
            let (a, b) = (
                &self.net.movements[old as usize],
                &self.net.movements[m as usize],
            );
            if self.net.edge_to[a.edge as usize] != self.net.edge_to[b.edge as usize] {
                return None;
            }
            let refused = self.lists.lane(lane).iter().any(|&x| {
                let xv = &self.veh[x as usize];
                if x as usize == i || xv.lane != lane || xv.phase != Phase::Driving {
                    return false;
                }
                let held = xv.ncommit as usize;
                if k == 0 && xv.s < s {
                    held > n && !self.net.mov_seam[xv.commits[n] as usize]
                } else {
                    held < n - k && xv.frontier != NONE
                }
            });
            if refused || !self.conflicts_ok(i, v, m, dist) || !self.room_ok(i, v, m, b.to_lane) {
                return None;
            }
            out[k] = m;
            dist +=
                self.net.lanes[b.lane as usize].length + self.net.lanes[b.to_lane as usize].length;
            lane = b.to_lane;
        }
        Some(out)
    }

    /// Gives vehicle `i` the grants `new` for as many it holds: the new ones first, then the old
    /// ones back, so that it holds a right at every moment.
    fn swap_grants(&mut self, i: usize, new: &[u32]) {
        let v = self.veh[i];
        let res = junction::promise_m(&self.p, &v);
        for (k, &m) in new.iter().enumerate() {
            let to = self.net.movements[m as usize].to_lane as usize;
            self.push_grant(v.trip.trip.0, grant_kind::GRANT, m);
            self.lists.occupants[m as usize] += 1;
            self.lists.reserved[to] += res;
            self.veh[i].commits[k] = m;
        }
        for &m in &v.commits[..new.len()] {
            let to = self.net.movements[m as usize].to_lane as usize;
            self.push_grant(v.trip.trip.0, grant_kind::BACK, m);
            self.release_mov(m);
            self.lists.reserved[to] = (self.lists.reserved[to] - res).max(0.0);
        }
        self.seam_swaps += 1;
    }

    fn launch(&mut self) {
        self.launch_epoch = self.launch_epoch.wrapping_add(1);
        if self.launch_epoch == 0 {
            self.exit_room.fill((0, 0, 0.0));
            self.launch_epoch = 1;
        }
        for k in 0..self.lists.order.len() {
            let i = self.lists.order[k] as usize;
            if self.commit_mark[i] & MARK_LAUNCH == 0 {
                continue;
            }
            let v = self.veh[i];
            if v.phase != Phase::Waiting
                || v.seat == NONE
                || v.route_len == 0
                || v.flags & flag::NEEDS_PLAN != 0
            {
                continue;
            }
            let (mut node, mut kerb_off, lot, mask) = self.start_of_masked(&v);
            if lot {
                self.release(i, mask);
                continue;
            }
            if node == NONE {
                continue;
            }
            let lanes = self.net.node_lanes[node as usize];
            let mut lane = self.net.lane_of(node, lanes - 1);
            // CONTRACT 22.11: across the road into the other direction's innermost lane.
            let (n2, o2) = self.start_across(&v);
            if self.starts_across(i, node, n2) {
                (node, kerb_off) = (n2, o2);
                lane = self.net.lane_of(node, 0);
            }
            let ll = self.net.lanes[lane as usize].length;
            let len = v.trip.vehicle.length_m;
            // Its rear clear of the lane's start by the spacing (`s_min`): a kerb closer to
            // the start than that puts the vehicle just past it. A lane shorter than that
            // cannot take the vehicle (it waits; OPEN, the report's question).
            // CONTRACT 22.1: a lane too short to stand in is joined with the movement out of
            // it, all or none.
            if self.p.join_chain && ll < len + self.p.s_min + 0.1 && v.route_len >= 2 {
                match self.join_through(i, lane) {
                    Ok((chain, place)) => {
                        self.tally_launch_building(0, v.origin, Ok(()));
                        self.start_trip(i);
                        self.put_on_road(i, lane, place);
                        self.grant_join(i, &chain);
                    }
                    Err(why) => self.veh[i].hold = why,
                }
                continue;
            }
            let off = kerb_off.max(len + self.p.s_min + 0.1).min(ll);
            let room = self.road_room(lane, off, len);
            if self.launch_tally_origin == u32::MAX || self.launch_tally_origin == v.origin {
                self.tally_launch(0, room);
            }
            self.tally_launch_building(0, v.origin, room);
            if let Err((why, _)) = room {
                self.veh[i].hold = why;
                continue;
            }
            self.start_trip(i);
            self.put_on_road(i, lane, off);
        }
    }

    /// Whether a vehicle of length `len` may be put standing at `off` on road lane `lane`
    /// (a launch at the kerb, or joining the road from a lot): one insertion per lane per
    /// tick, not into room promised to vehicles granted into the lane, a spacing to the
    /// vehicle ahead (on the lane, or the last one out of it), and whoever follows able to
    /// stop. Refused: the hold, and which test refused ([`crate::launch_why`]; for a vehicle
    /// behind, also its gap and speed).
    pub(crate) fn road_room(&self, lane: u32, off: f32, len: f32) -> Result<(), (Hold, Refusal)> {
        use crate::launch_why as w;
        let tau = self.tick_s();
        let ll = self.net.lanes[lane as usize].length;
        let r = |why: usize| Refusal {
            why,
            gap: 0.0,
            v: 0.0,
        };
        if self.lists.insert_tick[lane as usize] == self.ticks {
            return Err((Hold::LaunchLimit, r(w::LIMIT)));
        }
        if !junction::keeps_promises(&self.veh, &self.lists, &self.p, lane, off, len) {
            return Err((Hold::Promised, r(w::PROMISES)));
        }
        if off - len - self.p.s_min < self.lists.incoming[lane as usize] {
            return Err((Hold::Promised, r(w::INCOMING)));
        }
        let mut lead = false;
        for &x in self.lists.lane(lane) {
            let xv = &self.veh[x as usize];
            if xv.lane != lane || xv.phase != Phase::Driving {
                continue;
            }
            if xv.s >= off {
                lead = true;
                if xv.s - xv.trip.vehicle.length_m - off < self.p.s_min {
                    return Err((Hold::StartOccupied, r(w::AHEAD)));
                }
            } else if !(self.p.merge_exact
                // CONTRACT 22.2: a vehicle standing at or behind the spot kept clear for
                // this join (`off - len - s_min`, the same numbers) never refuses it.
                && xv.v <= 0.0
                && xv.s <= off - len - self.p.s_min)
                && !gap_is_safe(
                    off - len - xv.s,
                    0.0,
                    1.0,
                    xv.v,
                    xv.trip.vehicle.braking_m_s2,
                    tau,
                    self.p.s_min,
                )
            {
                return Err((
                    Hold::Approaching,
                    Refusal {
                        why: w::APPROACHING,
                        gap: off - len - xv.s,
                        v: xv.v,
                    },
                ));
            }
        }
        // K17 (CONTRACT 22.14, condition 2): not into, nor just before, a crossed zone while
        // its crossing is in use.
        if self.zone_busy_near(
            lane,
            off - len - self.p.s_min,
            off + self.p.s_min + CROSS_JOIN_M,
        ) {
            return Err((Hold::StartOccupied, r(w::AHEAD)));
        }
        if !lead {
            if let Some((l, driven)) = self.lists.exit_leader(&self.veh, lane) {
                if ll - off + driven - self.veh[l as usize].trip.vehicle.length_m < self.p.s_min {
                    return Err((Hold::StartOccupied, r(w::AHEAD_EXIT)));
                }
            }
        }
        Ok(())
    }

    /// K11 (measures only, like `debug_trip`): where vehicle `i` would join the road now,
    /// and `road_room`'s answer there: a kerb launch's spot for a waiting trip, the join spot
    /// for a vehicle on a lot's exit curve. `None`: neither (a lot trip still at its origin,
    /// no plan yet, or a lane too short to stand in, joined through `join_through`).
    pub fn debug_join_spot(&self, i: usize) -> Option<(u32, f32, Result<(), usize>)> {
        let v = &self.veh[i];
        let len = v.trip.vehicle.length_m;
        if v.route_len == 0 || v.flags & flag::NEEDS_PLAN != 0 {
            return None;
        }
        let (lane, off) = if v.phase == Phase::Waiting {
            let (mut node, mut kerb_off, lot) = self.start_of(v);
            if lot || node == NONE {
                return None;
            }
            let mut lane = self
                .net
                .lane_of(node, self.net.node_lanes[node as usize] - 1);
            let (n2, o2) = self.start_across(v);
            if self.starts_across(i, node, n2) {
                (node, kerb_off) = (n2, o2);
                lane = self.net.lane_of(node, 0);
            }
            let ll = self.net.lanes[lane as usize].length;
            if ll < len + self.p.s_min + 0.1 {
                return None;
            }
            (lane, kerb_off.max(len + self.p.s_min + 0.1).min(ll))
        } else if v.phase == Phase::InLot && v.lane != NONE {
            let lot = self.net.lanes[v.lane as usize].lot;
            if lot == NONE {
                return None;
            }
            let ll = self.net.lot_lanes[lot as usize];
            if !ll.exit {
                return None;
            }
            let across = self.routes[i][0] != ll.join_node;
            let lane = if across {
                self.net.lane_of(ll.join_node2, 0)
            } else {
                self.net
                    .lane_of(ll.join_node, self.net.node_lanes[ll.join_node as usize] - 1)
            };
            let lane_len = self.net.lanes[lane as usize].length;
            if lane_len < len + self.p.s_min + 0.05 {
                return None;
            }
            let off = (if across { ll.join_off2 } else { ll.join_off })
                .max(len + self.p.s_min + 0.05)
                .min(lane_len);
            (lane, off)
        } else {
            return None;
        };
        Some((
            lane,
            off,
            self.road_room(lane, off, len).map_err(|(_, f)| f.why),
        ))
    }

    /// K4: counts one launch test's outcome for its origin building, when enabled.
    fn tally_launch_building(&mut self, caller: usize, b: u32, room: Result<(), (Hold, Refusal)>) {
        if let Some(t) = self.launch_by_building.get_mut(b as usize) {
            let k = match room {
                Ok(()) => crate::launch_why::OK,
                Err((_, f)) => f.why,
            };
            t[caller][k] += 1;
        }
    }

    /// Counts one launch test's outcome (measures only).
    fn tally_launch(&mut self, caller: usize, room: Result<(), (Hold, Refusal)>) {
        let t = &mut self.launch_tally;
        match room {
            Ok(()) => t.why[caller][crate::launch_why::OK] += 1,
            Err((_, f)) => {
                t.why[caller][f.why] += 1;
                if f.why == crate::launch_why::APPROACHING {
                    let g = [25.0, 50.0, 75.0, 111.0, 200.0]
                        .iter()
                        .take_while(|&&e| f.gap >= e)
                        .count();
                    let s = ((f.v.max(0.0)) as usize).min(5);
                    t.gap[caller][g] += 1;
                    t.speed[caller][s] += 1;
                }
            }
        }
    }

    /// The start of a trip's drive (a launch at the kerb, a release into a lot): its
    /// driver's speed factor, its clocks, its pose.
    fn start_trip(&mut self, i: usize) {
        let sf = self.p.speed_factor_min
            + (1.0 - self.p.speed_factor_min)
                * rng::unit(
                    self.cfg.seed,
                    self.veh[i].trip.trip.0 as u64,
                    self.ticks,
                    rng::purpose::SPEED_FACTOR,
                );
        let w = &mut self.veh[i];
        w.speed_factor = sf;
        w.odo = 0.0;
        w.launch_tick = self.ticks;
        w.stand_s = 0.0;
        self.pose_fresh[i] = true;
    }

    /// Puts vehicle `i` standing on road lane `lane` at `off`, its route starting there.
    fn put_on_road(&mut self, i: usize, lane: u32, off: f32) {
        // On the road, its plans start from where it drives again.
        if let Some(l) = self.join_plan_lane.get_mut(i) {
            *l = NONE;
        }
        // No decision of this tick was computed for it: the commit and the grants must not
        // read what the slot's last trip (or its drive on a lot curve) left there.
        self.next[i] = Next::idle();
        self.drive_keys[i] = DriveKey::STALE;
        if self.entry_log.len() < self.entry_log.capacity() {
            self.entry_log.push(crate::EntryRecord {
                tick: self.ticks,
                trip: self.veh[i].trip.trip.0,
                lane,
            });
        }
        let w = &mut self.veh[i];
        w.phase = Phase::Driving;
        w.lane = lane;
        w.s = off;
        w.launch_s = off;
        w.v = 0.0;
        w.prev_lane = NONE;
        w.ncommit = 0;
        w.rear_mov = NONE;
        w.clear_rear_up();
        w.lat = 0.0;
        w.route_pos = 0;
        w.node_tick = self.ticks;
        w.cross_edge = NONE;
        w.hold = Hold::None;
        w.flags &= !(flag::STOPPED_AT_LINE | flag::DENIED);
        if self.p.join_give_back {
            // CONTRACT 19.11: the vehicles behind it are looked at once the lists hold it.
            w.flags |= flag::JOINED;
            self.joins_pending += 1;
        }
        self.lists.insert_tick[lane as usize] = self.ticks;
        self.audit.inserted(i, self.ticks, crate::audit::ev::JOIN);
    }

    /// CONTRACT 24.5 (`StepParams::lot_join_speed`): a lot's vehicle put on the road keeps the
    /// speed it had at its curve's end.
    fn keep_join_speed(&mut self, i: usize, v: f32) {
        if self.p.lot_join_speed {
            self.veh[i].v = v;
        }
    }

    /// CONTRACT 24.5: whether lot vehicle `i`, put on `lane` with its front at `off` at its
    /// present speed, can stop behind the nearest vehicle ahead (as a follower: `gap_is_safe`,
    /// the vehicle ahead braking at its own limit) and, `line`, before the lane's end, at its
    /// own braking. Always true standing or with the rule off (the room test alone, as before).
    fn join_speed_ok(&self, i: usize, lane: u32, off: f32, line: bool) -> bool {
        let me = &self.veh[i];
        if !self.p.lot_join_speed || me.v <= 0.0 {
            return true;
        }
        let (tau, b) = (self.tick_s(), me.trip.vehicle.braking_m_s2);
        let ll = self.net.lanes[lane as usize].length;
        if line && !gap_is_safe(ll - off - self.p.line_margin_m, 0.0, 1.0, me.v, b, tau, 0.0) {
            return false;
        }
        let ahead = self
            .lists
            .lane(lane)
            .iter()
            .map(|&x| &self.veh[x as usize])
            .filter(|x| x.lane == lane && x.phase == Phase::Driving && x.s >= off)
            .map(|x| {
                (
                    x.s - x.trip.vehicle.length_m - off,
                    x.v,
                    x.trip.vehicle.braking_m_s2,
                )
            })
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .or_else(|| {
                self.lists.exit_leader(&self.veh, lane).map(|(l, driven)| {
                    let x = &self.veh[l as usize];
                    (
                        ll - off + driven - x.trip.vehicle.length_m,
                        x.v,
                        x.trip.vehicle.braking_m_s2,
                    )
                })
            });
        ahead.is_none_or(|(gap, lv, lb)| gap_is_safe(gap, lv, lb, me.v, b, tau, self.p.s_min))
    }

    /// Puts vehicle `i` on lot lane `lane` (its rear at the curve's start).
    fn put_on_lot(&mut self, i: usize, lane: u32) {
        self.next[i] = Next::idle();
        self.drive_keys[i] = DriveKey::STALE;
        let length = self.net.lanes[lane as usize].length;
        let w = &mut self.veh[i];
        w.phase = Phase::InLot;
        w.lane = lane;
        w.s = w.trip.vehicle.length_m.min(length);
        w.prev_lane = NONE;
        w.ncommit = 0;
        w.rear_mov = NONE;
        w.clear_rear_up();
        w.lat = 0.0;
        w.node_tick = self.ticks;
        w.hold = Hold::None;
        w.flags &= !(flag::STOPPED_AT_LINE | flag::DENIED);
        self.lists.insert_tick[lane as usize] = self.ticks;
    }

    /// The vehicles on lot lane `lane` after the last list rebuild, and the metres free at its
    /// start (to the rear of the last one; unbounded if none).
    /// [`Self::lot_lane_room`] of exit lot lane `e`, scanned once per launch pass: in a pass
    /// only a release puts a vehicle on a lot lane, and it marks the lane's insert tick,
    /// which answers first (as in `lot_lane_room`). The same values.
    fn exit_lane_room(&mut self, e: usize) -> (u16, f32) {
        let lane = self.net.lot_lanes[e].lane;
        if self.lists.insert_tick[lane as usize] == self.ticks {
            return (1, 0.0);
        }
        let (ep, on, free) = self.exit_room[e];
        if ep == self.launch_epoch {
            return (on, free);
        }
        let (on, free) = self.lot_lane_room(lane);
        self.exit_room[e] = (self.launch_epoch, on, free);
        (on, free)
    }

    fn lot_lane_room(&self, lane: u32) -> (u16, f32) {
        if self.lists.insert_tick[lane as usize] == self.ticks {
            return (1, 0.0);
        }
        let mut n = 0u16;
        let mut free = f32::INFINITY;
        for &x in self.lists.lane(lane) {
            let xv = &self.veh[x as usize];
            if xv.lane == lane && xv.phase == Phase::InLot {
                n += 1;
                free = free.min(xv.s - xv.trip.vehicle.length_m);
            }
        }
        (n, free)
    }

    /// Where waiting trip `v` starts: (road node, offset, from a lot). A lot: its building's
    /// first exit's join point (the queue releases it onto one of the exits). The kerb: its
    /// building's kerb, or (CONTRACT 22.3, `KERB_START`) the kerb as given even when the
    /// building has a lot.
    pub(crate) fn start_of(&self, v: &Veh) -> (u32, f32, bool) {
        let (node, off, lot, _) = self.start_of_masked(v);
        (node, off, lot)
    }

    /// [`Self::start_of`], with the trip's road types (`Net::trip_mask`) where it starts from
    /// a lot (`u64::MAX` otherwise, unused), for its release.
    fn start_of_masked(&self, v: &Veh) -> (u32, f32, bool, u64) {
        let b = v.origin as usize;
        if v.flags & flag::GIVEN_START != 0 {
            return (v.start_node, v.start_off, false, u64::MAX);
        }
        if v.flags & flag::KERB_START != 0 {
            return (
                self.net.building_kerb_node[b],
                self.net.building_kerb_offset[b],
                false,
                u64::MAX,
            );
        }
        // CONTRACT 26.4: the first exit whose road the trip's road types admit.
        let mask = self.net.trip_mask(&v.cand[..v.ncand as usize], v.seat);
        match self.net.start_exit(v.origin, mask) {
            Some(e) => {
                let ll = &self.net.lot_lanes[e as usize];
                (ll.join_node, ll.join_off, true, mask)
            }
            None => (
                self.net.building_node[b],
                self.net.building_offset[b],
                false,
                u64::MAX,
            ),
        }
    }

    /// CONTRACT 22.11: `start_of`'s point across the road, in the other direction's
    /// innermost lane (`NONE` node: none).
    pub(crate) fn start_across(&self, v: &Veh) -> (u32, f32) {
        let b = v.origin as usize;
        // CONTRACT 26.6: the direction is the given one.
        if v.flags & flag::GIVEN_START != 0 {
            return (NONE, 0.0);
        }
        if v.flags & flag::KERB_START != 0 {
            (
                self.net.building_kerb_node2[b],
                self.net.building_kerb_offset2[b],
            )
        } else {
            let mask = self.net.trip_mask(&v.cand[..v.ncand as usize], v.seat);
            match self.net.start_exit(v.origin, mask) {
                Some(e) => {
                    let ll = &self.net.lot_lanes[e as usize];
                    (ll.join_node2, ll.join_off2)
                }
                None => (self.net.building_node2[b], self.net.building_offset2[b]),
            }
        }
    }

    /// CONTRACT 22.11: the node of the trip's first sighting as given (`NONE`: not given).
    fn given_start(&self, v: &Veh) -> u32 {
        match v.trip.start_on {
            Some((seg, dir)) => self
                .net
                .segment_ids
                .iter()
                .position(|&x| x == seg.0)
                .map_or(NONE, |si| crate::net::Net::node_of(si, dir)),
            None => NONE,
        }
    }

    /// CONTRACT 22.11: the directions a start may take. The direction given is taken where
    /// it is one of the two; otherwise both are planned (`node2`) and the route decides.
    fn start_pick(&self, v: &Veh, job: &mut PlanJob, n2: u32, o2: f32) {
        if n2 == NONE || job.node == NONE {
            return;
        }
        let g = self.given_start(v);
        if g == job.node {
            return;
        }
        if g == n2 {
            job.node = n2;
            job.offset = o2;
            return;
        }
        job.node2 = n2;
        job.offset2 = o2;
    }

    /// CONTRACT 22.11: whether a route starting at `node` starts across the road from a
    /// start point whose kerb-side node is `near` and far-side node `far`.
    fn starts_across(&self, i: usize, near: u32, far: u32) -> bool {
        self.p.start_direction && far != NONE && self.routes[i][0] == far && far != near
    }

    /// CONTRACT 14.3: the release of waiting trip `i` from its building's queue onto an exit
    /// curve (the release rule, `rules::lot`). `mask`: the trip's road types
    /// (`Net::trip_mask`, as `start_of_masked` gave it).
    fn release(&mut self, i: usize, mask: u64) {
        let v = self.veh[i];
        let all = self.net.exits_of(v.origin);
        let n = all.len().min(MAX_EXITS);
        let mut exits = [0u32; MAX_EXITS];
        exits[..n].copy_from_slice(&all[..n]);
        let mut views = [ExitView::default(); MAX_EXITS];
        // CONTRACT 26.4: only the exits whose road the trip's road types admit (all of
        // them when none does).
        let any = exits[..n].iter().any(|&e| {
            self.net
                .admits(self.net.lot_lanes[e as usize].join_node, mask)
        });
        for (k, view) in views.iter_mut().enumerate().take(n) {
            let e = exits[k] as usize;
            if any && !self.net.admits(self.net.lot_lanes[e].join_node, mask) {
                *view = ExitView {
                    on_curve: u16::MAX,
                    start_free_m: 0.0,
                    since_release_s: f32::INFINITY,
                };
                continue;
            }
            let (on, free) = self.exit_lane_room(e);
            let last = self.last_release.get(e).copied().unwrap_or(u64::MAX);
            *view = ExitView {
                on_curve: on,
                start_free_m: free,
                since_release_s: if last == u64::MAX {
                    f32::INFINITY
                } else {
                    self.secs(self.ticks - last)
                },
            };
        }
        match choose_exit(&self.release, &views[..n], v.trip.vehicle.length_m) {
            Err(why) => self.veh[i].hold = why,
            Ok(k) => {
                let e = exits[k] as usize;
                let ll = self.net.lot_lanes[e];
                self.last_release[e] = self.ticks;
                self.start_trip(i);
                self.put_on_lot(i, ll.lane);
                // Planned from another exit's join point: plan again from this one's.
                if self.routes[i][0] != ll.join_node
                    && !self.starts_across(i, ll.join_node, ll.join_node2)
                {
                    self.veh[i].flags |= flag::NEEDS_PLAN | flag::REROUTE;
                }
            }
        }
    }

    /// A vehicle at the end of its lot curve: on an exit curve it joins the road when the
    /// road gives it room (the kerb's test, at the connector's point); on an entry curve the
    /// hand-over of 4.2 takes place.
    fn lot_end(&mut self, i: usize, host: &mut dyn Host) {
        let v = self.veh[i];
        let ll = self.net.lot_lanes[self.net.lanes[v.lane as usize].lot as usize];
        // CONTRACT 22.14 (K17): at a crossing's end it goes on into the entry curve (its room
        // was there when it crossed, and no near-side vehicle entered meanwhile).
        if ll.cross != NONE {
            let entry = self.net.crossings[ll.cross as usize].entry;
            let el = self.net.lot_lanes[entry as usize].lane;
            if self.lot_lane_room(el).1 >= v.trip.vehicle.length_m + self.p.s_min {
                let speed = v.v.min(LOT_TURN_SPEED);
                self.put_on_lot(i, el);
                self.veh[i].v = speed;
            } else {
                self.veh[i].hold = Hold::Arrival;
            }
            return;
        }
        if ll.exit {
            if v.flags & (flag::NEEDS_PLAN | flag::PLANNING) != 0
                || v.route_len == 0
                || v.seat == NONE
                || (self.routes[i][0] != ll.join_node
                    && !self.starts_across(i, ll.join_node, ll.join_node2))
            {
                self.veh[i].hold = Hold::Planning;
                return;
            }
            // CONTRACT 22.11: across the road into the other direction's innermost lane.
            let across = self.routes[i][0] != ll.join_node;
            let node = if across { ll.join_node2 } else { ll.join_node };
            let lane = if across {
                self.net.lane_of(node, 0)
            } else {
                self.net
                    .lane_of(node, self.net.node_lanes[node as usize] - 1)
            };
            let len = v.trip.vehicle.length_m;
            let lane_len = self.net.lanes[lane as usize].length;
            if self.p.join_chain && lane_len < len + self.p.s_min + 0.05 && v.route_len >= 2 {
                match self.join_through(i, lane) {
                    // CONTRACT 24.5: at its speed, only if it can stop behind what is ahead.
                    Ok((_, place)) if !self.join_speed_ok(i, lane, place, false) => {
                        self.veh[i].hold = Hold::Merge;
                    }
                    Ok((chain, place)) => {
                        self.tally_launch_building(1, v.origin, Ok(()));
                        if across {
                            self.count_far_join(node);
                        }
                        let e = self.net.lanes[v.lane as usize].lot as usize;
                        self.lot_owed[e] = (NONE, NONE);
                        self.put_on_road(i, lane, place);
                        self.keep_join_speed(i, v.v);
                        self.grant_join(i, &chain);
                    }
                    Err(_) => self.veh[i].hold = Hold::Merge,
                }
                return;
            }
            let off = (if across { ll.join_off2 } else { ll.join_off })
                .max(len + self.p.s_min + 0.05)
                .min(self.net.lanes[lane as usize].length);
            let e = self.net.lanes[v.lane as usize].lot as usize;
            let mut room = self.road_room(lane, off, len);
            // CONTRACT 24.5: asked for at its speed; granted when it can also stop behind
            // what is ahead of the point, and before the lane's end, at its own braking.
            if room.is_ok() && !self.join_speed_ok(i, lane, off, true) {
                room = Err((
                    Hold::StartOccupied,
                    Refusal {
                        why: crate::launch_why::AHEAD,
                        gap: 0.0,
                        v: v.v,
                    },
                ));
            }
            self.tally_launch(1, room);
            self.tally_launch_building(1, v.origin, room);
            if let Err((why, _)) = room {
                self.veh[i].hold = Hold::Merge;
                // Blocked by the vehicles at the spot: slow traffic keeps it clear, in turn
                // with the road (the zipper).
                if matches!(why, Hold::StartOccupied | Hold::Approaching)
                    && crate::rules::lot::keep_clear(&self.release, self.owed_passed(e, lane, off))
                {
                    let m = &mut self.lists.merge_front[lane as usize];
                    *m = m.min(off - len - self.p.s_min);
                }
                return;
            }
            // The road vehicle behind the join point now goes first.
            self.lot_owed[e] = self.behind_on(lane, off);
            if across {
                self.count_far_join(node);
            }
            self.put_on_road(i, lane, off);
            self.keep_join_speed(i, v.v);
            return;
        }
        if v.seat == NONE {
            // OPEN (14): its seat was taken back while it drove into the lot.
            self.cancel(i, CancelReason::NoSeat);
            return;
        }
        self.veh[i].hold = Hold::Arrival;
        if self.ticks < v.retry_tick {
            return;
        }
        let gid = SeatGroupId(self.group_ids[v.seat as usize]);
        if host.accepts(self.tick_end(), v.trip.trip, gid) {
            self.deliver(i);
            return;
        }
        self.stats.refused += 1;
        self.push_event(Event::Refused {
            trip: v.trip.trip,
            seat_group: gid,
        });
        let retry = self.ticks + self.ticks_for(self.release.refused_retry_s);
        let w = &mut self.veh[i];
        w.refusals += 1;
        w.retry_tick = retry;
        if w.refusals >= self.p.max_refusals {
            // It waited at the curve's end and was refused each time: the trip ends.
            self.cancel(i, CancelReason::Refused);
        }
    }

    /// Whether the road vehicle owed a turn at lot lane `e`'s join point (`off` on `lane`)
    /// has gone by: its rear past the point, off the lane, its trip ended, or none owed.
    fn owed_passed(&self, e: usize, lane: u32, off: f32) -> bool {
        self.owed_passed_by(self.lot_owed[e], lane, off)
    }

    /// The road vehicle nearest behind `off` on `lane` (slot, trip), or none.
    fn behind_on(&self, lane: u32, off: f32) -> (u32, u32) {
        let mut behind = (NONE, NONE);
        let mut best = f32::NEG_INFINITY;
        for &x in self.lists.lane(lane) {
            let xv = &self.veh[x as usize];
            if xv.lane == lane && xv.phase == Phase::Driving && xv.s < off && xv.s > best {
                best = xv.s;
                behind = (x, xv.trip.trip.0);
            }
        }
        behind
    }

    /// Whether the owed road vehicle `(slot, trip)` has gone by the point `off` on `lane`.
    fn owed_passed_by(&self, owed: (u32, u32), lane: u32, off: f32) -> bool {
        let (slot, trip) = owed;
        if slot == NONE {
            return true;
        }
        let x = &self.veh[slot as usize];
        x.trip.trip.0 != trip
            || x.lane != lane
            || x.phase != Phase::Driving
            || x.s - x.trip.vehicle.length_m > off
    }

    /// CONTRACT 14.4: a vehicle at its lot's connector turns in when the entry curve has room
    /// at its start; else it waits at the connector.
    /// K2's measure (CONTRACT 19.1): a delivery from the road, and whether out of the kerb
    /// lane.
    fn count_kerb_delivery(&mut self, v: &Veh) {
        let lane = &self.net.lanes[v.lane as usize];
        self.kerb_deliveries += 1;
        if lane.node != NONE && lane.lane_no + 1 < self.net.node_lanes[lane.node as usize] {
            self.kerb_out_deliveries += 1;
        }
    }

    /// CONTRACT 22.14 (K17): each crossing's price this tick, from its measured time and the
    /// seconds since its last sample (`rules::cross::price_s`).
    fn price_crossings(&mut self) {
        for c in 0..self.cross_price.len() {
            let since = self.secs(self.ticks.saturating_sub(self.cross_last[c]));
            self.cross_price[c] = crate::rules::cross::price_s(
                &self.p.cross,
                self.cross_free[c],
                self.cross_meas[c],
                since,
            );
        }
    }

    /// K18: each turn back's price this tick, from its measured time and the seconds since
    /// its last sample (as a crossing's, `rules::cross::price_s`); one nobody has made yet
    /// costs at least `turn_unsampled_s` (CONTRACT 19.10).
    fn price_turns(&mut self) {
        // Speed C2: each group's price reads only its own entries: on the pool, the same
        // values as the serial loop.
        const PER: usize = 2048;
        let n = self.turn_price.len();
        let out = SyncPtr::new(&mut self.turn_price);
        let c: &Core = self;
        let (cross, ticks) = (&c.p.cross, c.ticks);
        c.pool.run(n.div_ceil(PER), &|k, _w| {
            for g in k * PER..(k * PER + PER).min(n) {
                if c.net.group_turn[g] == NONE {
                    continue;
                }
                let free = c.turn_free[g];
                let price = if c.turn_meas[g].is_finite() {
                    let since = c.secs(ticks.saturating_sub(c.turn_last[g]));
                    crate::rules::cross::price_s(cross, free, c.turn_meas[g], since)
                } else {
                    free.max(cross.turn_unsampled_s)
                };
                // SAFETY: group `g` is in this chunk alone.
                unsafe { *out.get(g) = price };
            }
        });
    }

    /// K18: a delivery whose last movement was its seat group's turn back is that turn's
    /// sample: the seconds from the far direction's stop line to the delivery.
    fn sample_turn(&mut self, i: usize) {
        let v = self.veh[i];
        let g = v.seat as usize;
        let Some(&e) = self.net.group_turn.get(g) else {
            return;
        };
        if e == NONE || v.cross_edge != e || v.dest_node != self.net.group_node[g] {
            return;
        }
        let t = self.secs(self.ticks.saturating_sub(v.cross_tick)) + self.cfg.tick_s as f32;
        self.turn_meas[g] = crate::rules::cross::sample_s(&self.p.cross, self.turn_meas[g], t);
        self.turn_last[g] = self.ticks;
        let st = &mut self.turn_stats;
        st.made += 1;
        st.time_hist[((t / 10.0) as usize).min(63)] += 1;
        if let Some(x) = st
            .per_junction
            .get_mut(self.net.edge_junction[e as usize] as usize)
        {
            *x += 1;
        }
    }

    /// K17: a crossed zone of `lane` between `from` and `to` (metres from its start) whose
    /// crossing is in use.
    pub(crate) fn zone_busy_near(&self, lane: u32, from: f32, to: f32) -> bool {
        let net = &self.net;
        let (Some(&a), Some(&b)) = (
            net.lane_cross_off.get(lane as usize),
            net.lane_cross_off.get(lane as usize + 1),
        ) else {
            return false;
        };
        net.lane_cross[a as usize..b as usize].iter().any(|&k| {
            let z = &net.crossed[k as usize];
            z.lane_out > from
                && z.lane_in < to
                && !self.cross_lane_free(net.crossings[z.crossing as usize].lane)
        })
    }

    /// K17: no vehicle is on crossing lane `lane`, nor was put there in this tick.
    pub(crate) fn cross_lane_free(&self, lane: u32) -> bool {
        self.lists.insert_tick[lane as usize] != self.ticks
            && self.lists.lane(lane).iter().all(|&x| {
                let u = &self.veh[x as usize];
                u.lane != lane || u.phase != Phase::InLot
            })
    }

    /// K17: vehicle `i` stands at crossing `c`'s point: it crosses when the crossing lane is
    /// free, its lot lane has room at its start (as a near-side entry needs) and every lane it
    /// crosses is clear by the gap test (true); else it waits, holding only its own lane. It
    /// gives up (drives on and plans to the lot's own side) after 17.3's bound, or at once
    /// when it is not in the innermost lane (CONTRACT 22.14, conditions 1, 3 to 5).
    fn try_cross(&mut self, i: usize, c: u32) -> bool {
        let v = self.veh[i];
        let cr = self.net.crossings[c as usize];
        if self.cross_reach[i].0 == u64::MAX {
            self.cross_reach[i] = (self.ticks, c);
        }
        if v.lane != self.net.lane_of(cr.far_node, 0) {
            self.cross_stats.not_inner += 1;
            self.give_up_cross(i, c, false);
            return false;
        }
        if v.stand_s >= self.p.cross.bound_s {
            self.cross_stats.bound += 1;
            self.give_up_cross(i, c, true);
            return false;
        }
        let len = v.trip.vehicle.length_m;
        let entry = self.net.lot_lanes[cr.entry as usize].lane;
        let conf = match (
            self.net.cross_conf_off.get(c as usize),
            self.net.cross_conf_off.get(c as usize + 1),
        ) {
            (Some(&a), Some(&b)) => &self.net.cross_conf[a as usize..b as usize],
            _ => &[][..],
        };
        let ok = self.cross_lane_free(cr.lane)
            && conf
                .iter()
                .all(|&o| self.cross_lane_free(self.net.crossings[o as usize].lane))
            && self.lot_lane_room(entry).1 >= len + self.p.s_min
            && self.cross_clear(i, c);
        if !ok {
            let seg = self.net.node_segment[cr.far_node as usize] as usize;
            if let Some(w) = self.cross_stats.wait_ticks.get_mut(seg) {
                *w += 1;
            }
            self.veh[i].hold = Hold::Arrival;
            return false;
        }
        let wait = v.stand_s;
        self.cross_stats.wait_hist[((wait / 5.0) as usize).min(63)] += 1;
        self.cross_stats.made += 1;
        // Grants, its box and the room promised ahead go back: it leaves the road here.
        self.release_road(i);
        let speed = v.v.min(LOT_TURN_SPEED);
        self.put_on_lot(i, cr.lane);
        self.veh[i].v = speed;
        true
    }

    /// K17's question (CONTRACT 22.11): a lot exit placed into the far direction's node.
    fn count_far_join(&mut self, node: u32) {
        let seg = self.net.node_segment[node as usize] as usize;
        if let Some(n) = self.cross_stats.far_join.get_mut(seg) {
            *n += 1;
        }
    }

    /// K17: vehicle `i` gives crossing `c` up: it plans again, to the lot's own side. Its
    /// time from the point to its delivery, the way round included, is the crossing's sample
    /// (`sample_crossing`): a crowded crossing prices itself out.
    fn give_up_cross(&mut self, i: usize, _c: u32, _bound: bool) {
        self.veh[i].flags |= flag::NO_CROSS | flag::NEEDS_PLAN | flag::REROUTE;
    }

    /// CONTRACT 22.14 (K17): at a delivery, the crossing the vehicle
    /// reached the point of takes its whole time from that point (crossed, or given up and
    /// driven round), less the entry lane's free drive that an arrival on the lot's own side
    /// has too.
    fn sample_crossing(&mut self, i: usize) {
        let (t0, c) = self.cross_reach[i];
        if t0 == u64::MAX || c == NONE {
            return;
        }
        self.cross_reach[i] = (u64::MAX, NONE);
        let ci = c as usize;
        let entry =
            self.net.lanes[self.net.lot_lanes[self.net.crossings[ci].entry as usize].lane as usize];
        let lot_free = entry.length / entry.v_cap.max(0.5);
        let t = (self.secs(self.ticks.saturating_sub(t0)) - lot_free).max(self.cross_free[ci]);
        self.cross_meas[ci] = crate::rules::cross::sample_s(&self.p.cross, self.cross_meas[ci], t);
        self.cross_last[ci] = self.ticks;
    }

    /// K17's gap test (CONTRACT 22.14, condition 1). For every lane crossing `c` crosses: no
    /// body but the crosser's own is in the zone on it now, and every vehicle approaching the
    /// zone (on that lane, and upstream through the boxes and the lanes before them, within
    /// `look_m`) reaches it, even at its top speed, no sooner than `headway_s` after the
    /// crosser's rear has left it: it never meets the wall of `follow::cross_wall_ahead`.
    /// The crosser starts from rest at its share of its own type's acceleration and the
    /// curve's speed; the other may accelerate from its speed to its top speed. On the
    /// crosser's own lane only what is ahead counts: those behind follow it.
    fn cross_clear(&self, i: usize, c: u32) -> bool {
        use crate::rules::cross;
        let net = &self.net;
        let me = &self.veh[i];
        let cr = net.crossings[c as usize];
        let a = self.p.cross.start_accel_share * self.accel_of(me).max(1e-4);
        let v_cap = net.lanes[cr.lane as usize].v_cap;
        let tau = self.cfg.tick_s as f32;
        let (o, n) = (cr.cl_off as usize, cr.cl_len as usize);
        let zones = &net.crossed[o..o + n];
        // A vehicle put on a crossed lane in this tick is in no list yet (as for a launch).
        if zones
            .iter()
            .any(|z| self.lists.insert_tick[z.lane as usize] == self.ticks)
        {
            return false;
        }
        // Occupancy: every vehicle listed on a lane of either direction of the segment (the
        // lists are the last rebuild's: one that changed lanes since is on another's), judged
        // on the lane it is on now.
        let near = net.lanes[zones.last().map_or(cr.lane, |z| z.lane) as usize].node;
        for node in [cr.far_node, near] {
            for k in 0..net.node_lanes[node as usize] {
                for &x in self.lists.lane(net.lane_of(node, k)) {
                    let u = &self.veh[x as usize];
                    if x as usize == i || u.phase != Phase::Driving {
                        continue;
                    }
                    // After a lane change its body is drawn toward the lane it left until its
                    // offset settles (`Veh::lat`, to the right): it is on that lane too.
                    let ul = &net.lanes[u.lane as usize];
                    let beside = if ul.node == NONE {
                        NONE
                    } else if u.lat < 0.0 && ul.lane_no > 0 {
                        net.lane_of(ul.node, ul.lane_no - 1)
                    } else if u.lat > 0.0 {
                        net.lane_of(ul.node, ul.lane_no + 1)
                    } else {
                        NONE
                    };
                    for on in [u.lane, beside] {
                        let Some(z) = zones.iter().find(|z| on != NONE && z.lane == on) else {
                            continue;
                        };
                        // On its own lane, the vehicle ahead clear of the zone, and of where
                        // the crosser's front lands on the curve (its length in), by the
                        // standing gap.
                        let out = if z.lane == me.lane {
                            z.lane_out.max(cr.far_off + me.trip.vehicle.length_m) + self.p.s_min
                        } else {
                            z.lane_out
                        };
                        // CONTRACT 27.13 (b): on the lane beside, at its place abreast.
                        let us = if on == u.lane {
                            u.s
                        } else {
                            net.abreast(u.lane, on, u.s)
                        };
                        if us > z.lane_in && us - u.trip.vehicle.length_m < out {
                            return false;
                        }
                    }
                }
            }
        }
        // A vehicle gone on into a box from a crossed lane whose rear is still on it, in the
        // zone (or, on its own lane, short of the landing point).
        for z in zones {
            let k_len = net.lanes[z.lane as usize].length;
            let out = if z.lane == me.lane {
                z.lane_out.max(cr.far_off + me.trip.vehicle.length_m) + self.p.s_min
            } else {
                z.lane_out
            };
            if k_len <= z.lane_in {
                continue;
            }
            for &m in net.movements_of_lane(z.lane) {
                let bl = net.movements[m as usize].lane;
                for &x in self.lists.lane(bl) {
                    let u = &self.veh[x as usize];
                    let len = u.trip.vehicle.length_m;
                    if u.lane == bl
                        && u.phase == Phase::Driving
                        && u.s < len
                        && k_len - (len - u.s) < out
                    {
                        return false;
                    }
                }
            }
        }
        for z in zones {
            if z.lane == me.lane {
                continue;
            }
            let clear_s = cross::from_rest_s(z.cross_out, a, v_cap, tau);
            // (lane, metres from its start to the zone), depth first.
            let mut stack = [(NONE, 0.0f32); 48];
            stack[0] = (z.lane, z.lane_in);
            let mut sp = 1usize;
            while sp > 0 {
                sp -= 1;
                let (l, base) = stack[sp];
                let ln_node = net.lanes[l as usize].node;
                for &x in self.lists.lane(l) {
                    let u = &self.veh[x as usize];
                    // One that changed lanes since the lists were made is still counted here
                    // (beside it, at the same metres).
                    let beside = ln_node != NONE && net.lanes[u.lane as usize].node == ln_node;
                    if x as usize == i || !(u.lane == l || beside) || u.phase != Phase::Driving {
                        continue;
                    }
                    let d = base - u.s;
                    if d < 0.0 {
                        continue;
                    }
                    let ty = &u.trip.vehicle;
                    let v_top = ty.top_speed_m_s * u.speed_factor;
                    let at = cross::earliest_s(d, u.v, self.accel_of(u), v_top);
                    if !cross::arrives_after(&self.p.cross, at, clear_s) {
                        return false;
                    }
                }
                let ln = &net.lanes[l as usize];
                if ln.is_box() {
                    let from = net.movements[ln.movement as usize].from_lane;
                    let b = base + net.lanes[from as usize].length;
                    if base < self.p.cross.look_m {
                        if sp == stack.len() {
                            return false;
                        }
                        stack[sp] = (from, b);
                        sp += 1;
                    }
                } else if base < self.p.cross.look_m {
                    for &m in net.movements_into(l) {
                        let bl = net.movements[m as usize].lane;
                        if sp == stack.len() {
                            return false;
                        }
                        stack[sp] = (bl, base + net.lanes[bl as usize].length);
                        sp += 1;
                    }
                }
            }
        }
        true
    }

    /// Turns vehicle `i` into its lot's entry curve if the curve has room (true if it did).
    fn enter_lot(&mut self, i: usize) -> bool {
        let v = self.veh[i];
        let e = self.net.group_entry[v.seat as usize];
        let lane = self.net.lot_lanes[e as usize].lane;
        // CONTRACT 22.14 (K17): not while a vehicle crosses into the same curve.
        let c = self.net.lot_cross.get(e as usize).copied().unwrap_or(NONE);
        if c != NONE && !self.cross_lane_free(self.net.crossings[c as usize].lane) {
            self.cross_stats.near_refused += 1;
            return false;
        }
        let (_, free) = self.lot_lane_room(lane);
        if free < v.trip.vehicle.length_m + self.p.s_min {
            return false;
        }
        // Grants, its box and the room promised ahead go back: it leaves the road here.
        self.release_road(i);
        let speed = v.v.min(LOT_TURN_SPEED);
        self.put_on_lot(i, lane);
        self.veh[i].v = speed;
        true
    }

    // ------------------------------------------------------------------------------------
    // Lane lists
    // ------------------------------------------------------------------------------------

    /// CONTRACT 16.2 as 25.2 reads it (`release_rear_clear`): per lane at a signal, the
    /// earliest seconds from now its front vehicle's front can reach the lane's line, at its
    /// full acceleration from its speed; an empty lane, its length at the free speed (a
    /// vehicle entering it now). Read by `junction::released` for the crossing movements.
    fn lane_arrivals(&mut self) {
        let flow = self.flow_on();
        let net = &self.net;
        for (l, out) in self.lane_front.iter_mut().enumerate() {
            let ln = &net.lanes[l];
            if ln.is_box()
                || ln.node == NONE
                || net.node_control[ln.node as usize] != Control::Signal
            {
                continue;
            }
            let (a, b) = (
                self.lists.lane_off[l] as usize,
                self.lists.lane_off[l + 1] as usize,
            );
            *out = if a < b {
                let v = &self.veh[self.lists.lane_items[a] as usize];
                [
                    (ln.length - v.s).max(0.0),
                    v.v,
                    crate::flow_accel(flow, v.trip.vehicle.acceleration_m_s2),
                ]
            } else {
                [ln.length, net.node_free_speed[ln.node as usize], 0.0]
            };
        }
    }

    pub(crate) fn rebuild_lists(&mut self) {
        let lanes = self.net.lanes.len();
        let n = self.lists.order.len();
        let per = self.p.chunk.max(1);
        let tau = self.cfg.tick_s;
        let standing = self.p.standing_speed;
        self.lists.lane_off.fill(0);
        self.lists.node_vehicles.fill(0);
        self.lists.node_standing.fill(0);
        self.lists.node_oldest.fill(0.0);
        self.target_demand.fill(0);
        // Counts per lane and per node, in parallel: sums and maxima (non-negative floats
        // order as their bits), the same in any order.
        {
            let off = atomic_u32(&mut self.lists.lane_off);
            let nv = atomic_u16(&mut self.lists.node_vehicles);
            let ns = atomic_u16(&mut self.lists.node_standing);
            let no = atomic_u32(f32_bits(&mut self.lists.node_oldest));
            // Per node, the vehicles whose seat lies on it (the planner's tables follow them).
            let td = atomic_u16(&mut self.target_demand);
            let (veh, net, order, ticks) = (&self.veh, &self.net, &self.lists.order, self.ticks);
            self.pool.run(n.div_ceil(per), &|c, _w| {
                for &i in &order[c * per..(c * per + per).min(n)] {
                    let v = &veh[i as usize];
                    if v.seat != NONE
                        && matches!(v.phase, Phase::Driving | Phase::Waiting | Phase::InLot)
                    {
                        let sn = if v.dest_node != NONE {
                            v.dest_node
                        } else {
                            net.group_node[v.seat as usize]
                        } as usize;
                        if let Some(d) = td.get(sn) {
                            // Saturating, as a sum: the same in any order.
                            let _ = d.try_update(
                                AtomicOrdering::Relaxed,
                                AtomicOrdering::Relaxed,
                                |x| x.checked_add(1),
                            );
                        }
                    }
                    if v.phase != Phase::Driving && v.phase != Phase::InLot {
                        continue;
                    }
                    off[v.lane as usize + 1].fetch_add(1, AtomicOrdering::Relaxed);
                    let node = net.lanes[v.lane as usize].node;
                    if node == NONE {
                        continue;
                    }
                    let nd = node as usize;
                    nv[nd].fetch_add(1, AtomicOrdering::Relaxed);
                    if v.v < standing {
                        ns[nd].fetch_add(1, AtomicOrdering::Relaxed);
                    }
                    let age = ((ticks - v.node_tick) as f64 * tau) as f32;
                    if age > 0.0 {
                        no[nd].fetch_max(age.to_bits(), AtomicOrdering::Relaxed);
                    }
                }
            });
        }
        // The offsets, and the lanes with a vehicle (only they are sorted).
        if self.lists.occupied.len() < lanes {
            self.lists.occupied.resize(lanes, 0);
        }
        let (off, occ) = (&mut self.lists.lane_off, &mut self.lists.occupied);
        let mut used = 0;
        for l in 0..lanes {
            occ[used] = l as u32;
            used += (off[l + 1] != 0) as usize;
            off[l + 1] += off[l];
        }
        self.lists.occupied_len = used;
        // Fill in parallel: a slot's place inside its lane's range does not matter, each lane
        // is sorted by a total order next.
        self.lists.fill_cur[..lanes].copy_from_slice(&self.lists.lane_off[..lanes]);
        {
            let cur = atomic_u32(&mut self.lists.fill_cur);
            let items = SyncPtr::new(&mut self.lists.lane_items);
            let (veh, order) = (&self.veh, &self.lists.order);
            self.pool.run(n.div_ceil(per), &|c, _w| {
                for &i in &order[c * per..(c * per + per).min(n)] {
                    let v = &veh[i as usize];
                    if matches!(v.phase, Phase::Driving | Phase::InLot) {
                        let at = cur[v.lane as usize].fetch_add(1, AtomicOrdering::Relaxed);
                        // SAFETY: each place is taken once.
                        unsafe { *items.get(at as usize) = i };
                    }
                }
            });
        }
        // Sort each lane front first, in parallel chunks of lanes (disjoint ranges and slots).
        {
            const PER: usize = 128;
            let items = SyncPtr::new(&mut self.lists.lane_items);
            let pos = SyncPtr::new(&mut self.lists.list_pos);
            let (veh, off) = (&self.veh, &self.lists.lane_off);
            let occ = &self.lists.occupied[..used];
            self.pool.run(used.div_ceil(PER), &|c, _w| {
                for &l in &occ[c * PER..(c * PER + PER).min(used)] {
                    let l = l as usize;
                    let (a, b) = (off[l] as usize, off[l + 1] as usize);
                    // SAFETY: lane `l` owns `a..b`; each slot is on one lane.
                    let it = unsafe { items.slice(a, b - a) };
                    if it.len() > 1 {
                        it.sort_unstable_by(|&x, &y| {
                            crate::state::front_first(&veh[x as usize], &veh[y as usize])
                        });
                    }
                    for (k, &x) in it.iter().enumerate() {
                        unsafe { *pos.get(x as usize) = k as u32 };
                    }
                }
            });
        }
        if self.p.release_rear_clear {
            self.lane_arrivals();
        }
    }

    // ------------------------------------------------------------------------------------
    // Junctions: requests and grants
    // ------------------------------------------------------------------------------------

    fn grants(&mut self) {
        let mut tf = Instant::now();
        if self.p.join_chain {
            self.clear_request_etas();
        }
        if self.p.left_green_end {
            self.left_green_end_marks();
        }
        self.fine(16, &mut tf);
        self.nema_marks();
        self.fine(17, &mut tf);
        self.reqs.clear();
        self.give_back_and_ask();
        self.fine(18, &mut tf);
        self.serve_requests();
    }

    /// Serves the requests gathered in `reqs`: per junction, by class, then first come, then
    /// trip id.
    pub(crate) fn serve_requests(&mut self) {
        let mut tf = Instant::now();
        self.reqs.sort_unstable_by(|a, b| {
            a.junction
                .cmp(&b.junction)
                .then(b.first.cmp(&a.first))
                .then(a.last.cmp(&b.last))
                .then(b.class.cmp(&a.class))
                .then(a.key.total_cmp(&b.key))
                .then(a.trip.cmp(&b.trip))
        });
        let tau = self.tick_s();
        // The gaps lower classes must leave: only for requests that could go now (their
        // light, the room beyond); a vehicle standing at its line for a full exit or a red
        // further on does not hold the junction's other movements.
        // Speed B: the tests of each request read only what this loop does not write, so they
        // run in parallel (`req_pre`); the fold below is in the requests' order, as before.
        let n = self.reqs.len();
        let mut pre = std::mem::take(&mut self.req_pre);
        pre.clear();
        pre.resize(n, (u64::MAX, false));
        {
            const PER: usize = 64;
            let out = SyncPtr::new(&mut pre);
            let this = &*self;
            this.pool.run(n.div_ceil(PER), &|c, _w| {
                for k in c * PER..(c * PER + PER).min(n) {
                    let r = this.reqs[k];
                    // CONTRACT 23.37 (b): an entry the host keeps giving back closes nothing
                    // it crosses.
                    if r.last {
                        continue;
                    }
                    let key = if this.p.standing_first && this.stands_first(&r, tau) {
                        this.standing_key(&r)
                    } else {
                        u64::MAX
                    };
                    // SAFETY: chunk `c` alone writes entries c*PER .. c*PER+PER.
                    unsafe { *out.get(k) = (key, this.could_go(&r, tau)) };
                }
            });
        }
        for k in 0..n {
            let r = self.reqs[k];
            if r.last {
                continue;
            }
            let (key, go) = pre[k];
            // CONTRACT 16.5: the earliest head standing at its line, per movement, among the
            // heads its light and room let go: not its conflicts, which are what it waits for.
            if key != u64::MAX {
                let m = r.mov as usize;
                if key < self.mov_stand[m] {
                    self.mov_stand[m] = key;
                    self.mov_stand_class[m] = r.class;
                }
            }
            if !go {
                continue;
            }
            let e = &mut self.mov_eta[r.mov as usize];
            if r.eta < *e {
                *e = r.eta;
            }
            let c = &mut self.mov_class[r.mov as usize];
            if r.class > *c {
                *c = r.class;
            }
        }
        self.req_pre = pre;
        self.fine(19, &mut tf);
        for k in 0..self.reqs.len() {
            let r = self.reqs[k];
            let i = r.veh as usize;
            let v = self.veh[i];
            let mv = self.net.movements[r.mov as usize];
            let node = self.net.lanes[mv.from_lane as usize].node;
            // Signals: presence on green, demand on red.
            self.call_signal(node);
            // An exit lane too short to stand on is granted only with the movement beyond it
            // (below): its signal is called from here, as nobody can wait on that lane.
            if !junction::stands_clear(&self.net, &self.p, &v, mv.to_lane) {
                self.call_signal(self.net.lanes[mv.to_lane as usize].node);
                if self.p.chain_calls_all {
                    let ix = v.route_pos as usize + v.ncommit as usize;
                    self.call_chain_signals(i, mv.to_lane, ix + 2);
                }
            }
            let held = usize::from(self.lists.occupants[r.mov as usize] > 0);
            // A bench's measuring breaker (J6, `Core::force_room`): no room tests.
            let force = v.flags & flag::BREAK != 0;
            let conf = junction::conflicts_apply(&self.net, &self.p, r.mov);
            let mut standing_refused = false;
            // Class 3 (the embedded mode's settle only): it can no longer stop before the
            // line; going on it would hold its grant whatever the light now shows.
            let why = if !(r.class == 3
                || self.nema_overlaps(r.mov)
                || self.cgt_open(r.mov)
                || junction::permitted(
                    &self.net,
                    &self.sig,
                    &self.sig_hold,
                    &self.lane_front,
                    &self.p,
                    &v,
                    &r,
                    tau,
                    self.lights_age_s,
                    self.flow_on()
                ))
                // 25.2 (a): a released left behind a protected head waits for the next green.
                || self.left_end_closes_release(&v, r.mov, r.dist, tau)
            {
                1
            } else if self.left_end_closes(&v, r.mov, r.dist, tau) {
                // CONTRACT 25.2 (a): the green's end is the starved left's (tallied with the
                // light's refusals).
                self.left_end_stats[1] += 1;
                1
            } else if conf && !self.conflicts_ok(i, &v, r.mov, r.dist) {
                2
            } else if conf
                && !junction::gap_accepted(
                    &self.net,
                    &self.sig,
                    &self.mov_eta,
                    &self.mov_class,
                    &self.p,
                    &r,
                )
            {
                3
            } else if conf && self.p.standing_first && self.standing_waits(&r) {
                // CONTRACT 16.5, tallied with the gap's refusals.
                standing_refused = true;
                3
            } else if !force && !self.room_ok(i, &v, r.mov, mv.to_lane) {
                4
            } else {
                0
            };
            if why == 2 && self.emb.on {
                self.emb_tally_holders(i, r.mov);
            }
            let mut ok = why == 0;
            if standing_refused {
                self.standing_refusals += 1;
                self.standing_refused_s += f64::from(tau);
            }
            // CONTRACT 19.5: the head of the lane is promised room before any vehicle behind
            // it (a refusal here is tallied with the room's, 4).
            let mut head_first = false;
            if ok && self.ungranted_ahead(i, mv.from_lane) {
                ok = false;
                head_first = true;
                self.head_first_refusals += 1;
                if self.joins_pending > 0 && self.joined_ahead(i, mv.from_lane) {
                    self.join_head_refusals += 1;
                }
            }
            // CONTRACT 19.6: a ring of full lanes is not closed from outside (tallied with the
            // room's refusals, 4).
            let mut ring = false;
            if ok && !force && self.p.ring_guard && self.closes_ring(i, &r) {
                ok = false;
                ring = true;
                self.ring_refusals += 1;
                self.ring_refused_s += f64::from(tau);
            }
            // An exit lane too short to stand in clear of the box: only with the movement
            // beyond it, in one go (else two vehicles on the two directions of a short
            // segment can each hold the box the other needs).
            // CONTRACT 20.1: through every short lane.
            let mut chain = Chain::default();
            if ok && !force && !junction::stands_clear(&self.net, &self.p, &v, mv.to_lane) {
                match self.through_grant(i, &r, tau, true, true) {
                    Some(c) => chain = c,
                    None => ok = false,
                }
            }
            // CONTRACT 22.9 (`join_turn`): a waiting join's turn for a lane of the grant.
            let since = if self.p.turn_first_tick {
                self.req_first(i)
            } else {
                u64::MAX
            };
            if ok && self.p.join_turn {
                let blocked = std::iter::once(r.mov)
                    .chain(chain.movs[..chain.n as usize].iter().copied())
                    .map(|m| self.net.movements[m as usize].to_lane)
                    .find(|&l| {
                        if self.p.turn_first_tick {
                            self.road_turn_waits(l, since)
                        } else {
                            self.join_turn_blocks(l)
                        }
                    });
                if let Some(l) = blocked {
                    ok = false;
                    head_first = true;
                    self.join_turn_refusals += 1;
                    self.join_turn_lane[l as usize] += 1;
                }
            }
            if self.lanes.on && why == 4 {
                let (net, p, veh, lists) = (&self.net, &self.p, &self.veh, &self.lists);
                let room_ok = |l: u32| {
                    junction::grant_room(net, p, veh, lists, l)
                        >= junction::room_needed(net, p, &v, l)
                };
                self.lanes.room_refused(net, i, r.mov, self.ticks, &room_ok);
            }
            if why == 2 && self.s9_window.0 < self.s9_window.1 {
                self.s9_print(i, &r);
            }
            let tally = if ok || why != 0 {
                why
            } else if head_first || ring {
                4
            } else {
                5
            };
            self.grant_tally.why[held][tally] += 1;
            self.grant_why[i] = (self.ticks, tally as u8);
            if self.emb.on && !ok {
                // Measures: why a request was refused (light, conflict, gap, room beyond, the
                // movement beyond a short exit lane); the settle's committed ones apart.
                let k = if why == 0 { 4 } else { why - 1 };
                self.emb.stats.refused_why[usize::from(r.class == 3) * 5 + k] += 1;
            }
            // CONTRACT 23.33: granted past a conflict only vehicles behind it hold: in the
            // embedded mode the host's conflict, exempt and counted. A movement whose held
            // conflicts are all held by vehicles past their clear point (flow pack:
            // `junction::conflicts_cleared`) is a clean grant, not one past vehicles behind:
            // never exempt, so the overlap checker still tests it against the box it crosses.
            let flow = self.flow_on();
            let held_past = |m: u32| {
                !junction::conflicts_free(&self.net, &self.lists.occupants, &v, m, r.dist)
                    && !(flow && junction::conflicts_cleared(&self.net, &self.lists, &self.veh, m))
            };
            let past_behind = ok
                && (conf && held_past(r.mov)
                    || chain.movs[..chain.n as usize].iter().any(|&m| {
                        junction::conflicts_apply(&self.net, &self.p, m) && held_past(m)
                    }));
            if past_behind {
                self.behind_grants[0] += 1;
                if self.emb.on {
                    self.emb_behind_granted(i);
                }
            }
            // CONTRACT 23.33 (0.95): granted on room promised to vehicles behind it.
            if ok
                && !force
                && junction::grant_room(&self.net, &self.p, &self.veh, &self.lists, mv.to_lane)
                    < junction::room_needed(&self.net, &self.p, &v, mv.to_lane)
            {
                self.behind_grants[1] += 1;
            }
            if ok {
                // A first grant carries no mark of an earlier one, given back or cut since
                // (S11: a head whose released grant was cut kept `RELEASED`, was granted again
                // on red and counted as released).
                if v.ncommit == 0 {
                    self.veh[i].flags &=
                        !(flag::RELEASED | flag::RELEASED_BEHIND | flag::RTOR_GRANT);
                }
                // Granted by the release at the green's end only (the light alone would not).
                let by_release = self.p.left_release
                    && r.class != 3
                    && junction::released(
                        &self.net,
                        &self.sig,
                        &self.lane_front,
                        &self.p,
                        &v,
                        r.mov,
                        r.dist,
                        tau,
                        self.flow_on(),
                    )
                    && junction::approach_light(&self.net, &self.sig, mv.from_lane)
                        != Some(Light::Green)
                    && {
                        let mut q = self.p;
                        q.left_release = false;
                        !junction::permitted(
                            &self.net,
                            &self.sig,
                            &self.sig_hold,
                            &self.lane_front,
                            &q,
                            &v,
                            &r,
                            tau,
                            self.lights_age_s,
                            self.flow_on(),
                        )
                    };
                let by_ovl = r.class != 3
                    && self.nema_overlaps(r.mov)
                    && junction::approach_light(&self.net, &self.sig, mv.from_lane)
                        == Some(Light::Red);
                if by_ovl {
                    self.nema_stats[6] += 1;
                }
                let by_rtor = by_ovl
                    || self.p.right_turn_on_red
                        && r.class != 3
                        && junction::rtor_ok(
                            &self.net,
                            &self.sig,
                            &self.sig_hold,
                            &self.p,
                            &v,
                            r.mov,
                            r.dist,
                        );
                // CONTRACT 25.2 (a): a protected head granted; its lane's next head is not
                // protected again in this green (unless `left_green_end_followers`).
                // Its grant is kept through the yellow as a released head's is (its front is
                // over the line long before the crossing green: it stands at the line with
                // less than T of green left and the yellow to come).
                // CONTRACT 16.9 (a): not released when it cannot be over its line before the
                // crossing group's green from where it stands.
                if self.p.left_green_end
                    && self.left_end_prot[r.mov as usize] == self.ticks
                    && self.left_end_who[r.mov as usize] == i as u32
                    && self.release_can_hold(&v, r.mov, r.dist, tau)
                {
                    self.left_end_used[mv.from_lane as usize] = true;
                    self.left_end_stats[2] += 1;
                    self.veh[i].flags |= flag::RELEASED;
                    self.release_counts[0] += 1;
                }
                if by_release {
                    self.release_counts[0] += 1;
                    self.veh[i].flags |= flag::RELEASED;
                    if r.dist > self.p.stop_zone_m || v.flags & flag::STOOD_AT_LINE == 0 {
                        self.veh[i].flags |= flag::RELEASED_BEHIND;
                    }
                } else if chain.n > 0 && r.class != 3 {
                    // Check chained signal movements (beyond a short link) for left_release
                    // or 25.2 (a) protection so `RELEASED` is set and kept until the signal line.
                    let mut prev_mv = mv;
                    let mut cdist = r.dist;
                    for &m2 in &chain.movs[..chain.n as usize] {
                        let mv2 = self.net.movements[m2 as usize];
                        cdist += self.net.lanes[prev_mv.lane as usize].length
                            + self.net.lanes[prev_mv.to_lane as usize].length;
                        if self.p.left_green_end
                            && self.left_end_prot[m2 as usize] == self.ticks
                            && self.left_end_who[m2 as usize] == i as u32
                            && self.release_can_hold(&v, m2, cdist, tau)
                        {
                            self.left_end_used[mv2.from_lane as usize] = true;
                            self.left_end_stats[2] += 1;
                            self.veh[i].flags |= flag::RELEASED;
                            self.release_counts[0] += 1;
                        }
                        if self.p.left_release
                            && junction::approach_light(&self.net, &self.sig, mv2.from_lane)
                                != Some(Light::Green)
                            && junction::released_with(
                                &self.net,
                                &self.sig,
                                &self.lane_front,
                                &self.p,
                                &v,
                                m2,
                                cdist,
                                tau,
                                true,
                                self.flow_on(),
                            )
                            && {
                                let mut q = self.p;
                                q.left_release = false;
                                let eta2 = cdist / v.v.max(self.p.eta_min_speed);
                                let r2 = crate::state::Request {
                                    junction: mv2.junction,
                                    class: junction::class_of(&self.net, &self.sig, m2),
                                    key: f64::from(eta2),
                                    trip: v.trip.trip.0,
                                    veh: i as u32,
                                    mov: m2,
                                    dist: cdist,
                                    eta: eta2,
                                    last: false,
                                    first: false,
                                };
                                !junction::permitted(
                                    &self.net,
                                    &self.sig,
                                    &self.sig_hold,
                                    &self.lane_front,
                                    &q,
                                    &v,
                                    &r2,
                                    tau,
                                    self.lights_age_s,
                                    self.flow_on(),
                                )
                            }
                        {
                            self.veh[i].flags |= flag::RELEASED;
                            self.release_counts[0] += 1;
                        }
                        prev_mv = mv2;
                    }
                }
                if by_rtor {
                    self.veh[i].flags |= flag::RTOR_GRANT;
                }
                if self.emb.on && self.emb.regiven_frame[i] != u64::MAX {
                    let f = self.emb.stats.frames - self.emb.regiven_frame[i] + 1;
                    let b = match f {
                        0..=1 => 0,
                        2..=4 => 1,
                        5..=16 => 2,
                        _ => 3,
                    };
                    self.emb.stats.held_back_regranted[b] += 1;
                    self.emb.regiven_frame[i] = u64::MAX;
                }
                for m in
                    std::iter::once(r.mov).chain(chain.movs[..chain.n as usize].iter().copied())
                {
                    let to = self.net.movements[m as usize].to_lane;
                    let w = &mut self.veh[i];
                    w.commits[w.ncommit as usize] = m;
                    w.ncommit += 1;
                    self.push_grant(v.trip.trip.0, grant_kind::GRANT, m);
                    self.lists.occupants[m as usize] += 1;
                    self.lists.reserved[to as usize] += junction::promise_m(&self.p, &v);
                    // CONTRACT 22.9: one from the road; the waiting join's turn next.
                    if self.p.join_turn && self.join_waits(to) {
                        self.lists.join_turn[to as usize] = 1;
                    }
                    if self.p.turn_first_tick {
                        // 22.10: the oldest road request is found again among those left.
                        self.lists.road_first[to as usize] = u64::MAX;
                    }
                }
                if self.p.turn_first_tick {
                    self.req_since[i] = u64::MAX;
                }
                self.veh[i].flags &=
                    !(flag::DENIED | flag::GAVE_BACK | flag::STOOD_GREEN | flag::STOOD_AT_LINE);
                if force {
                    self.veh[i].flags &= !flag::BREAK;
                    self.breaker_grants += 1;
                }
            } else {
                self.veh[i].flags |= flag::DENIED;
                if self.p.turn_first_tick {
                    // 22.10: a road request into the lane waits, since its first tick.
                    let to = mv.to_lane as usize;
                    if self.lists.road_wait[to] == u64::MAX
                        || self.lists.road_wait[to] + 1 < self.ticks
                    {
                        self.lists.road_first[to] = since;
                    } else {
                        self.lists.road_first[to] = self.lists.road_first[to].min(since);
                    }
                    self.lists.road_wait[to] = self.ticks;
                }
            }
        }
        self.fine(20, &mut tf);
        // CONTRACT 22.1 (`join_chain`): the joins of the next tick's move test their gaps
        // against these requests; they are cleared before the next tick's are gathered.
        if !self.p.join_chain {
            self.clear_request_etas();
        }
        if self.p.standing_first {
            for k in 0..self.reqs.len() {
                let m = self.reqs[k].mov as usize;
                self.mov_stand[m] = u64::MAX;
            }
        }
        // E14: a request made again after a give-back held back is ordered last once.
        if self.emb.on {
            for k in 0..self.reqs.len() {
                self.emb.regiven[self.reqs[k].veh as usize] = false;
            }
        }
    }

    /// CONTRACT 16.5: a request's place among the heads standing at their lines: the tick it
    /// stopped there, then its trip number (`u64::MAX`: not a head standing at its line).
    /// A head is the first of its lane able to go (`could_go`'s 19.5), standing within
    /// `stop_zone_m` and stopped at the line (`flag::STOPPED_AT_LINE`).
    fn standing_key(&self, r: &crate::state::Request) -> u64 {
        let v = &self.veh[r.veh as usize];
        if v.v < self.p.standing_speed
            && r.dist <= self.p.stop_zone_m
            && v.flags & flag::STOPPED_AT_LINE != 0
        {
            // Relative to `self.ticks` so multi-year sessions past `u32::MAX` ticks keep
            // exact FIFO ordering (smaller `stop_tick` => larger `age` => smaller key).
            let age = self
                .ticks
                .saturating_sub(v.stop_tick)
                .min(u64::from(u32::MAX - 1));
            ((u64::from(u32::MAX - 1) - age) << 32) | u64::from(r.trip)
        } else {
            u64::MAX
        }
    }

    /// CONTRACT 16.5: request `r`'s vehicle is a head standing at its line where it yields
    /// (`junction::at_yield`: a yield line, a left from a priority road), that its light, the
    /// room beyond and 19.5's head first let go (its conflicts apart: they are what it waits
    /// for).
    fn stands_first(&self, r: &crate::state::Request, tau: f32) -> bool {
        if !junction::at_yield(&self.net, r.mov) || self.standing_key(r) == u64::MAX {
            return false;
        }
        let i = r.veh as usize;
        let v = &self.veh[i];
        let mv = &self.net.movements[r.mov as usize];
        junction::permitted(
            &self.net,
            &self.sig,
            &self.sig_hold,
            &self.lane_front,
            &self.p,
            v,
            r,
            tau,
            self.lights_age_s,
            self.flow_on(),
        ) && self.room_ok(i, v, r.mov, mv.to_lane)
            && !self.ungranted_ahead(i, mv.from_lane)
            // CONTRACT 27.14 (g): nor does it hold up the vehicle its own way waits behind.
            && !self.held_behind_ungranted(r.mov)
            && self.short_exit_goes_on(i, r, tau)
    }

    /// Flow pack: request `r`'s exit lane is one vehicle `i` stands in
    /// clear of the box, or the chain beyond it (CONTRACT 20.1) could be granted with it as
    /// far as what waiting for others cannot change goes: its light and the room beyond
    /// ([`Self::through_grant`] without conflicts or gaps; `r`'s own conflicts, what it waits
    /// for, are not tested). A head whose short exit's chain cannot go does not stand first:
    /// before, an older stopped head with an empty short exit and no way on held an equal
    /// class conflicting yield head for good (both lifted to class 3 alike). Flow pack off:
    /// always (as before).
    fn short_exit_goes_on(&self, i: usize, r: &crate::state::Request, tau: f32) -> bool {
        !self.net.flow_chains
            || junction::stands_clear(
                &self.net,
                &self.p,
                &self.veh[i],
                self.net.movements[r.mov as usize].to_lane,
            )
            || self.through_grant(i, r, tau, false, false).is_some()
    }

    /// CONTRACT 16.5: between yielding approaches of equal rank, a conflicting movement's
    /// head standing at its line before this request's vehicle (or this one not standing at
    /// all) goes first: the request waits. Only where the request yields: at an all-way stop
    /// the order of stopping already rules, at a signal the light, and between priority
    /// movements (class 2, a merge) the rule cost a merge a quarter of its flow (j1).
    fn standing_waits(&self, r: &crate::state::Request) -> bool {
        if !junction::at_yield(&self.net, r.mov) {
            return false;
        }
        let own = self.standing_key(r);
        self.net.conflicts_of(r.mov).iter().any(|&c| {
            let c = c as usize;
            self.mov_stand[c] < own && self.mov_stand_class[c] == r.class
        })
    }

    /// Clears the arrival times and classes the requests in `reqs` left per movement.
    pub(crate) fn clear_request_etas(&mut self) {
        for k in 0..self.reqs.len() {
            let m = self.reqs[k].mov as usize;
            self.mov_eta[m] = f32::INFINITY;
            self.mov_class[m] = 0;
        }
    }

    /// CONTRACT 22.1 (`join_chain`): a join into road lane `lane`, too short for vehicle `i`
    /// to stand in, is the start of a chain as in 20.1. The vehicle would stand at the
    /// lane's end; the movement out of it (and those through every
    /// short lane beyond) must be grantable now, all or none, against the lane's own
    /// occupancy, the light, the held conflicts, the gaps of the last requests (one tick
    /// old: the gap asked is longer by a tick) and the room beyond. Granted: the chain to
    /// commit with [`Self::grant_join`] once the vehicle is on the lane. Refused: the hold.
    /// The lane's signal is called either way.
    fn join_through(&mut self, i: usize, lane: u32) -> Result<(Chain, f32), Hold> {
        use crate::join_why as w;
        let tau = self.tick_s();
        let ll = self.net.lanes[lane as usize].length;
        self.call_signal(self.net.lanes[lane as usize].node);
        if self.p.chain_calls_all && self.veh[i].route_len >= 2 {
            // CONTRACT 22.5: the signals beyond the short lane, as far as the chain goes.
            self.call_chain_from_join(i, lane);
        }
        let mut place = ll;
        let lane_test = if self.lists.insert_tick[lane as usize] == self.ticks {
            Err((w::LIMIT, Hold::LaunchLimit))
        } else if self.p.join_room {
            self.join_room_place(lane).map(|p| place = p)
        } else if self.lists.reserved[lane as usize] > 0.0
            || self.lists.incoming[lane as usize] > 0.0
            || self.lists.lane(lane).iter().any(|&x| {
                let xv = &self.veh[x as usize];
                xv.lane == lane && xv.phase == Phase::Driving
            })
        {
            Err((w::TAKEN, Hold::StartOccupied))
        } else if self
            .lists
            .exit_leader(&self.veh, lane)
            .is_some_and(|(l, driven)| {
                driven - self.veh[l as usize].trip.vehicle.length_m < self.p.s_min
            })
        {
            Err((w::AHEAD_EXIT, Hold::StartOccupied))
        } else {
            Ok(())
        };
        // CONTRACT 22.10: the road's turn (its request older, or the join went last).
        let lane_test = match lane_test {
            Ok(())
                if self.p.turn_first_tick && {
                    let since = self.req_since_peek(i);
                    self.join_turn_waits(lane, since)
                } =>
            {
                Err((w::TAKEN, Hold::Promised))
            }
            x => x,
        };
        if let Err((k, hold)) = lane_test {
            self.join_tally[k] += 1;
            if k != w::LIMIT {
                self.join_wait_mark(lane, i);
            }
            return Err(hold);
        }
        // Tested as it would stand: at the lane's end (with `join_room`, a spacing behind the
        // vehicles moving out of it), its route from the lane's node.
        let saved = self.veh[i];
        {
            let x = &mut self.veh[i];
            x.phase = Phase::Driving;
            x.lane = lane;
            x.s = place;
            x.v = 0.0;
            x.prev_lane = NONE;
            x.route_pos = 0;
            x.ncommit = 0;
            x.rear_mov = NONE;
            x.clear_rear_up();
        }
        let out = self.join_test(i, lane, tau, ll - place);
        self.veh[i] = saved;
        match out {
            Ok(chain) => {
                self.join_tally[w::OK] += 1;
                if self.p.turn_first_tick {
                    // CONTRACT 22.10: the join went last; the oldest join is found again.
                    self.lists.join_turn[lane as usize] = 2;
                    self.lists.join_first[lane as usize] = u64::MAX;
                    self.req_since[i] = u64::MAX;
                } else if self.p.join_turn {
                    // CONTRACT 22.9: the join has gone; the road's turn.
                    self.lists.join_turn[lane as usize] = 0;
                }
                Ok((chain, place))
            }
            Err(k) if k == w::NO_MOVE && self.flow_on() => {
                self.join_tally[k] += 1;
                self.join_no_move(i, lane);
                Err(Hold::NoGrant)
            }
            Err(k) => {
                self.join_tally[k] += 1;
                self.join_wait_mark(lane, i);
                Err(Hold::NoGrant)
            }
        }
    }

    /// Flow pack: a join into short road lane `lane` found no movement out
    /// of it along vehicle `i`'s route (`join_why::NO_MOVE`: the lane's plan does not let it
    /// turn that way). That is no wait for the road: it would never go, and as a waiting join
    /// it had the road's requests into `lane` refused on its turn (`join_turn_blocks`) for
    /// good (LV J118, J638: 83,364 refusals, heads standing 17.5 h). So no wait is marked,
    /// and it plans again from that lane over that lane's own movements
    /// (`Core::join_plan_lane`, `PlanJob::from_lane`): a route it can take from there, or
    /// with none to its seat, another seat (or none: cancelled, no route). Asked again only
    /// after `JOIN_NO_MOVE_RETRY_S` if a plan from the lane still finds no movement.
    fn join_no_move(&mut self, i: usize, lane: u32) {
        self.join_no_move += 1;
        let Some(&was) = self.join_plan_lane.get(i) else {
            return;
        };
        let v = &self.veh[i];
        if v.flags & (flag::NEEDS_PLAN | flag::PLANNING) != 0 {
            return;
        }
        if was == lane {
            if self.ticks < v.retry_tick {
                return;
            }
            let t = self.ticks + self.ticks_for(JOIN_NO_MOVE_RETRY_S);
            self.veh[i].retry_tick = t;
        }
        self.join_plan_lane[i] = lane;
        self.join_no_move_plans += 1;
        self.veh[i].flags |= flag::NEEDS_PLAN | flag::REROUTE;
    }

    /// A plan job of a vehicle at its origin or on a lot's exit curve whose
    /// join found no movement out of its short join lane (`Core::join_plan_lane`) starts on
    /// that lane, at the start point of the lane's node, over the lane's own movements.
    fn join_plan_start(&self, i: usize, job: &mut PlanJob) {
        let lane = self.join_plan_lane.get(i).copied().unwrap_or(NONE);
        if lane == NONE || lane as usize >= self.net.lanes.len() {
            return;
        }
        let v = &self.veh[i];
        let node = self.net.lanes[lane as usize].node;
        let starts = if v.phase == Phase::InLot {
            let ll = &self.net.lot_lanes[self.net.lanes[v.lane as usize].lot as usize];
            [(ll.join_node, ll.join_off), (ll.join_node2, ll.join_off2)]
        } else {
            let (n, o, _) = self.start_of(v);
            [(n, o), self.start_across(v)]
        };
        let Some(&(_, off)) = starts.iter().find(|&&(n, _)| n == node && n != NONE) else {
            return;
        };
        job.node = node;
        job.offset = off;
        job.node2 = NONE;
        job.offset2 = 0.0;
        job.from_lane = lane;
        job.skip_movs = 0;
    }

    /// CONTRACT 22.10: the tick vehicle `i`'s current request was first made (it is made now).
    fn req_first(&mut self, i: usize) -> u64 {
        let last = self.req_last[i];
        if self.req_since[i] == u64::MAX || last == u64::MAX || last + 1 < self.ticks {
            self.req_since[i] = self.ticks;
        }
        self.req_last[i] = self.ticks;
        self.req_since[i]
    }

    /// CONTRACT 22.10: the first tick vehicle `i`'s request would have if made now.
    fn req_since_peek(&self, i: usize) -> u64 {
        let last = self.req_last[i];
        if self.req_since[i] == u64::MAX || last == u64::MAX || last + 1 < self.ticks {
            self.ticks
        } else {
            self.req_since[i]
        }
    }

    /// CONTRACT 22.10: a road request into `lane` first made at `since` waits for the join:
    /// a join waits and either the road went last, or neither did and the join is older.
    fn road_turn_waits(&self, lane: u32, since: u64) -> bool {
        let l = lane as usize;
        self.join_waits(lane)
            && match self.lists.join_turn[l] {
                1 => true,
                2 => false,
                _ => self.lists.join_first[l] < since,
            }
    }

    /// CONTRACT 22.10: a join into `lane` first made at `since` waits for the road: a road
    /// request into it waits and either the join went last, or neither did and it is older.
    fn join_turn_waits(&self, lane: u32, since: u64) -> bool {
        let l = lane as usize;
        let t = self.lists.road_wait[l];
        t != u64::MAX
            && t + 1 >= self.ticks
            && match self.lists.join_turn[l] {
                2 => true,
                1 => false,
                _ => self.lists.road_first[l] < since,
            }
    }

    /// CONTRACT 22.9 (`join_turn`): a join waits for `lane` this tick. A new wait starts on
    /// the road's turn (its requests were made first).
    fn join_wait_mark(&mut self, lane: u32, i: usize) {
        if !self.p.join_turn {
            return;
        }
        let l = lane as usize;
        if self.p.turn_first_tick {
            // 22.10: the oldest first tick of the joins waiting; a new wait starts with
            // neither side served.
            let since = self.req_first(i);
            if !self.join_waits(lane) {
                self.lists.join_turn[l] = 0;
                self.lists.join_first[l] = since;
            } else {
                self.lists.join_first[l] = self.lists.join_first[l].min(since);
            }
        } else if !self.join_waits(lane) {
            self.lists.join_turn[l] = 0;
        }
        self.lists.join_wait[l] = self.ticks;
    }

    /// CONTRACT 22.9: a join waited for `lane` this tick or the last.
    fn join_waits(&self, lane: u32) -> bool {
        let t = self.lists.join_wait[lane as usize];
        t != u64::MAX && t + 1 >= self.ticks
    }

    /// CONTRACT 22.9: a road request into `lane` waits for a join's turn.
    fn join_turn_blocks(&self, lane: u32) -> bool {
        self.join_waits(lane) && self.lists.join_turn[lane as usize] == 1
    }

    /// [`Self::join_through`]'s junction tests, vehicle `i` placed at the end of `lane`.
    fn join_test(&self, i: usize, lane: u32, tau: f32, dist: f32) -> Result<Chain, usize> {
        use crate::join_why as w;
        let v = &self.veh[i];
        let len = v.route_len as usize;
        let m = follow::choose_movement_to(&self.net, &self.p, v, lane, &self.routes[i][..len], 1);
        if m == NONE {
            return Err(w::NO_MOVE);
        }
        let mv = self.net.movements[m as usize];
        let r = crate::state::Request {
            junction: mv.junction,
            class: self.mov_class(m),
            key: 0.0,
            trip: v.trip.trip.0,
            veh: i as u32,
            mov: m,
            dist,
            eta: 0.0,
            last: false,
            first: false,
        };
        let conf = junction::conflicts_apply(&self.net, &self.p, m);
        let mut q = self.p;
        q.gap_accept_s += tau;
        if !(self.cgt_open(m)
            || junction::permitted(
                &self.net,
                &self.sig,
                &self.sig_hold,
                &self.lane_front,
                &self.p,
                v,
                &r,
                tau,
                self.lights_age_s,
                self.flow_on(),
            ))
            || !self.chain_green_allows(m)
        {
            return Err(w::LIGHT);
        }
        if conf && !self.conflicts_ok(i, v, m, dist) {
            return Err(w::CONFLICT);
        }
        if conf
            && !junction::gap_accepted(&self.net, &self.sig, &self.mov_eta, &self.mov_class, &q, &r)
        {
            return Err(w::GAP);
        }
        if !self.room_ok(i, v, m, mv.to_lane) {
            return Err(w::ROOM);
        }
        let mut chain = Chain::default();
        chain.movs[0] = m;
        chain.n = 1;
        if !junction::stands_clear(&self.net, &self.p, v, mv.to_lane) {
            let beyond = self.through_grant(i, &r, tau, true, true).ok_or(w::CHAIN)?;
            let most = self.net.commit_budget();
            for &b in &beyond.movs[..beyond.n as usize] {
                if chain.n as usize >= most {
                    return Err(w::CHAIN);
                }
                chain.movs[chain.n as usize] = b;
                chain.n += 1;
            }
        }
        Ok(chain)
    }

    /// CONTRACT 22.4 (`join_room`): where on the short `lane` a joining vehicle may be put
    /// (its front), by 17.1's room count: nobody granted into the lane or crossing into its
    /// start; each vehicle on it, and the one that left it last, holding its way out and
    /// with its stopping place (at full braking) leaving the lane by the spacing; the vehicle
    /// put a spacing behind the nearest rear as it is now. Refused: the tally's reason.
    fn join_room_place(&self, lane: u32) -> Result<f32, (usize, Hold)> {
        use crate::join_why as w;
        let ll = self.net.lanes[lane as usize].length;
        if self.lists.reserved[lane as usize] > 0.0 || self.lists.incoming[lane as usize] > 0.0 {
            return Err((w::TAKEN, Hold::Promised));
        }
        let stop = |x: &Veh| {
            let b = x.trip.vehicle.braking_m_s2.max(1e-4);
            let v = x.v.max(0.0);
            v * v / (2.0 * b)
        };
        let mut place = ll;
        for &x in self.lists.lane(lane) {
            let xv = &self.veh[x as usize];
            if xv.lane != lane || xv.phase != Phase::Driving {
                continue;
            }
            let rear = xv.s - xv.trip.vehicle.length_m;
            if xv.ncommit == 0 || rear + stop(xv) < ll + self.p.s_min {
                return Err((w::TAKEN, Hold::StartOccupied));
            }
            place = place.min(rear - self.p.s_min);
        }
        if let Some((l, driven)) = self.lists.exit_leader(&self.veh, lane) {
            let lv = &self.veh[l as usize];
            let rear = ll + driven - lv.trip.vehicle.length_m;
            if rear + stop(lv) < ll + self.p.s_min {
                return Err((w::AHEAD_EXIT, Hold::StartOccupied));
            }
            place = place.min(rear - self.p.s_min);
        }
        if place < 0.5 {
            return Err((w::TAKEN, Hold::StartOccupied));
        }
        Ok(place)
    }

    /// CONTRACT 22.5 (`chain_calls_all`): calls the signal at the node of every lane of
    /// vehicle `i`'s chain that it cannot stand in, from short lane `lane` on (the lane its
    /// request or join enters, `k` the route index of the node after it), as far as the first
    /// lane it can stand in.
    fn call_chain_signals(&mut self, i: usize, mut lane: u32, mut k: usize) {
        let v = self.veh[i];
        let len = v.route_len as usize;
        for _ in 0..crate::state::ROUTE_MAX {
            if junction::stands_clear(&self.net, &self.p, &v, lane) || k >= len {
                return;
            }
            self.call_signal(self.net.lanes[lane as usize].node);
            let m =
                follow::choose_movement_to(&self.net, &self.p, &v, lane, &self.routes[i][..len], k);
            if m == NONE {
                return;
            }
            lane = self.net.movements[m as usize].to_lane;
            k += 1;
        }
    }

    /// [`Self::call_chain_signals`] for a join into short `lane` (its route from the lane's
    /// node): the lanes beyond the movement out of it.
    fn call_chain_from_join(&mut self, i: usize, lane: u32) {
        let v = self.veh[i];
        let len = v.route_len as usize;
        let m = follow::choose_movement_to(&self.net, &self.p, &v, lane, &self.routes[i][..len], 1);
        if m != NONE {
            self.call_chain_signals(i, self.net.movements[m as usize].to_lane, 2);
        }
    }

    /// Commits the movements of a join's chain to vehicle `i`, now standing on its lane, as
    /// [`Self::serve_requests`] commits a grant.
    fn grant_join(&mut self, i: usize, chain: &Chain) {
        let v = self.veh[i];
        for &m in &chain.movs[..chain.n as usize] {
            let to = self.net.movements[m as usize].to_lane;
            let w = &mut self.veh[i];
            w.commits[w.ncommit as usize] = m;
            w.ncommit += 1;
            self.push_grant(v.trip.trip.0, grant_kind::GRANT, m);
            self.lists.occupants[m as usize] += 1;
            self.lists.reserved[to as usize] += junction::promise_m(&self.p, &v);
        }
    }

    /// CONTRACT 19.6: whether granting `r` would close a ring of full lanes from outside.
    /// The grant leaves its exit lane B less room than the longest vehicle needs
    /// ([`junction::ring_walk_due`]), the walk from B's head through lanes without room for
    /// the head that wants each comes back to B without room for the head that waits for it
    /// (corrected 2026-12-08: judged by that head, not by the asker), and the asker's own lane
    /// is not on that ring (a move from one ring lane to the next only passes the free room
    /// round).
    fn closes_ring(&self, i: usize, r: &crate::state::Request) -> bool {
        let v = &self.veh[i];
        let mv = &self.net.movements[r.mov as usize];
        let b = mv.to_lane;
        let after = junction::grant_room(&self.net, &self.p, &self.veh, &self.lists, b)
            - junction::promise_m(&self.p, v);
        let lane_m = self.net.lanes[b as usize].length;
        if !junction::ring_walk_due(&self.p, v.trip.vehicle.length_m, lane_m, after) {
            return false;
        }
        let mut ring = [NONE; RING_STEPS];
        match junction::ring_walk(b, b, after, &mut ring, |l| self.walk_head(l)) {
            Some(n) => !ring[..n].contains(&mv.from_lane),
            None => false,
        }
    }

    /// CONTRACT 19.6: the head of road lane `l` as the walk of waits sees it (`None`: no head).
    fn walk_head(&self, l: u32) -> Option<junction::WalkHead> {
        let h = self.lists.lane(l).iter().copied().find(|&x| {
            let xv = &self.veh[x as usize];
            xv.phase == Phase::Driving && xv.lane == l
        })? as usize;
        let hv = &self.veh[h];
        let m = self.next[h].req_mov;
        if hv.ncommit > 0 || m == NONE {
            return Some(junction::WalkHead {
                stops: true,
                wants: NONE,
                room: 0.0,
                need: 0.0,
            });
        }
        let w = self.net.movements[m as usize].to_lane;
        Some(junction::WalkHead {
            stops: false,
            wants: w,
            room: junction::grant_room(&self.net, &self.p, &self.veh, &self.lists, w),
            need: junction::room_needed(&self.net, &self.p, hv, w),
        })
    }

    /// CONTRACT 19.6 at a plan: the movements of `lane` (bit `q`: its `q`-th) whose chain of
    /// waits leads back to `lane` for vehicle `i`: the exit has no room for it and the walk
    /// from the exit's head returns to `lane`. None if every movement would be left out.
    fn ring_skips(&self, i: usize, lane: u32) -> u32 {
        let v = &self.veh[i];
        let mut mask = 0u32;
        let movs = self.net.movements_of_lane(lane);
        for (q, &m) in movs.iter().enumerate().take(32) {
            let w = self.net.movements[m as usize].to_lane;
            if junction::grant_room(&self.net, &self.p, &self.veh, &self.lists, w)
                >= junction::room_needed(&self.net, &self.p, v, w)
            {
                continue;
            }
            let mut ring = [NONE; RING_STEPS];
            // At a plan any return to `lane` counts (as before the correction).
            if junction::ring_walk(w, lane, f32::NEG_INFINITY, &mut ring, |l| self.walk_head(l))
                .is_some()
            {
                mask |= 1 << q;
            }
        }
        if mask.count_ones() as usize >= movs.len() {
            0
        } else {
            mask
        }
    }

    /// CONTRACT 27.8: the movements of `lane` (bit `q`: its `q`-th) vehicle `i` plans over
    /// none of: those whose exit lane leaves no way on (27.6, whatever the route after) or lies
    /// on a road closed to it ([`Self::route_opens`]), those
    /// a plan of its from this lane found without one, and a turn back that 19.4 closes to
    /// the planner (into its own segment at a junction with another exit). `None` if that is
    /// all of them: it keeps the wait as before 27.8, and the lane is counted as a fault of
    /// the plan.
    pub(crate) fn head_skips(&self, i: usize, lane: u32) -> Option<u32> {
        let v = &self.veh[i];
        if v.head_skip_lane == lane && v.head_skip & HEAD_GAVE_UP != 0 {
            return None;
        }
        let mut mask = if v.head_skip_lane == lane {
            v.head_skip & HEAD_SKIP_BITS
        } else {
            0
        };
        let g = self.net.graph();
        let open = self.route_opens(i, lane);
        let depth = self.net.way_depth();
        mask |= self.head_bits(lane, |mv| {
            crate::rules::route::turn_back_avoidable(&g, mv.edge as usize)
                || !follow::way_on_any(&self.net, &self.p, v, mv.to_lane, depth, &open)
        });
        if self.all_skipped(lane, mask) {
            None
        } else {
            Some(mask)
        }
    }

    /// Which nodes a route of vehicle `i` from `lane` may go onto: from an open road no closed
    /// one (`RoadGraph::entry_s`: closed to vehicles, or not of its stop's road types), from a
    /// closed one any.
    fn route_opens(&self, i: usize, lane: u32) -> impl Fn(u32) -> bool + '_ {
        let g = self.net.graph();
        let mask = if self.own_planned(&self.veh[i]) {
            self.emb.mask.get(i).copied().unwrap_or(u64::MAX)
        } else {
            u64::MAX
        };
        let from_open = g.open(self.net.lanes[lane as usize].node as usize, mask);
        move |n| !from_open || g.open(n as usize, mask)
    }

    /// Whether a route of vehicle `i` may go on from `lane` at all ([`Self::route_opens`]); true
    /// for a lane without a movement.
    fn lane_opens(&self, i: usize, lane: u32) -> bool {
        let open = self.route_opens(i, lane);
        let movs = self.net.movements_of_lane(lane);
        movs.is_empty()
            || movs.iter().any(|&m| {
                let to = self.net.movements[m as usize].to_lane;
                open(self.net.lanes[to as usize].node)
            })
    }

    /// CONTRACT 27.8: where a plan of vehicle `i` from `lane` led along a chain of short exit
    /// lanes to one with no movement toward its route's next node, and the movement into the
    /// chain is still planned over (not in `skips`): that lane, its movements to leave out (bit
    /// `q`: its `q`-th; a turn back 19.4 closes, and those whose exit lane has no way on), and
    /// the nodes of the chain before it, the vehicle's own first. `None` if no movement is left.
    ///
    /// Flow pack: the movement out of `far` is the chain's `depth + 1`-th
    /// grant, so `far` is planned from only with `depth < commit_budget` (at most
    /// `MAX_COMMITS - 1` movements in, the way on from `far`'s exit lane then `way_depth -
    /// depth` lanes deep). At `depth == MAX_COMMITS` the remaining depth saturated to 0 and
    /// `way_on_any(.., 0)` took a ninth movement that `through_grant` refuses. With the flow
    /// pack off, as before (`depth <= CLASSIC_COMMITS`).
    #[allow(clippy::type_complexity)]
    pub(crate) fn head_far(
        &self,
        i: usize,
        lane: u32,
        skips: u32,
    ) -> Option<(u32, u32, [u32; crate::state::MAX_COMMITS], u8)> {
        let v = &self.veh[i];
        let (far, depth) = (v.head_far_lane, v.head_far_depth as usize);
        let most = self.net.commit_budget();
        let too_deep = if self.net.flow_chains {
            depth >= most
        } else {
            depth > most
        };
        if v.head_skip_lane != lane || far == NONE || depth == 0 || too_deep {
            return None;
        }
        let mut nodes = [NONE; crate::state::MAX_COMMITS];
        if !self.chain_to(lane, far, depth, skips, &mut nodes) {
            return None;
        }
        let g = self.net.graph();
        // v1.0 (road types): the chain is part of the plan: from an open road it leads onto no
        // closed one (`RoadGraph::entry_s`).
        let open = self.route_opens(i, lane);
        if !nodes[..depth].iter().all(|&n| open(n)) {
            return None;
        }
        let left = self.net.way_depth().saturating_sub(depth);
        let skip = self.head_bits(far, |mv| {
            crate::rules::route::turn_back_avoidable(&g, mv.edge as usize)
                || !follow::way_on_any(&self.net, &self.p, v, mv.to_lane, left, &open)
        });
        (!self.all_skipped(far, skip)).then_some((far, skip, nodes, depth as u8))
    }

    /// Whether `depth` movements lead from `lane` to `far`, the first not in `skips` (bit `q`:
    /// `lane`'s `q`-th); `nodes[j]`: the node of the `j`-th lane on the first such chain.
    fn chain_to(
        &self,
        lane: u32,
        far: u32,
        depth: usize,
        skips: u32,
        nodes: &mut [u32; crate::state::MAX_COMMITS],
    ) -> bool {
        fn walk(net: &Net, l: u32, far: u32, d: usize, k: usize, nodes: &mut [u32]) -> bool {
            if d == 0 {
                return l == far;
            }
            nodes[k] = net.lanes[l as usize].node;
            net.movements_of_lane(l).iter().any(|&m| {
                walk(
                    net,
                    net.movements[m as usize].to_lane,
                    far,
                    d - 1,
                    k + 1,
                    nodes,
                )
            })
        }
        nodes[0] = self.net.lanes[lane as usize].node;
        let net = &self.net;
        net.movements_of_lane(lane)
            .iter()
            .enumerate()
            .any(|(q, &m)| {
                (q >= HEAD_MOVS || skips & (1 << q) == 0)
                    && walk(
                        net,
                        net.movements[m as usize].to_lane,
                        far,
                        depth - 1,
                        1,
                        nodes,
                    )
            })
    }

    /// Whether `mask` leaves out every movement of `lane` (its first 30).
    pub(crate) fn all_skipped(&self, lane: u32, mask: u32) -> bool {
        let n = self.net.movements_of_lane(lane).len().min(HEAD_MOVS);
        (0..n).all(|q| mask & (1 << q) != 0)
    }

    /// The movements of `lane` (bit `q`: its `q`-th, the first 30) for which `f` holds.
    fn head_bits(&self, lane: u32, f: impl Fn(&crate::net::Movement) -> bool) -> u32 {
        let mut bits = 0u32;
        for (q, &m) in self
            .net
            .movements_of_lane(lane)
            .iter()
            .enumerate()
            .take(HEAD_MOVS)
        {
            if f(&self.net.movements[m as usize]) {
                bits |= 1 << q;
            }
        }
        bits
    }

    /// Vehicle `i`'s 27.8 memory, for `lane` (cleared if it was for another lane).
    fn head_mem(&mut self, i: usize, lane: u32) -> &mut Veh {
        let w = &mut self.veh[i];
        if w.head_skip_lane != lane {
            w.head_skip_lane = lane;
            w.head_skip = 0;
            w.head_far_lane = NONE;
            w.head_far_depth = 0;
        }
        w
    }

    /// CONTRACT 27.8 after a plan of vehicle `i` from `lane`: if the new route's movement out
    /// of the lane still has no way on (27.6 along the route), the chain of short exit lanes it
    /// enters is followed along the route to the first with no movement toward the route's
    /// next node, and the next plan there starts beyond that lane; when no movement of that
    /// lane is left (or there is no such lane), its movements toward the route's next node are
    /// left out of its next plan there.
    pub(crate) fn head_check(&mut self, i: usize, lane: u32) {
        let v = &self.veh[i];
        let from = v.route_pos as usize;
        let len = (v.route_len as usize).saturating_sub(from);
        if v.lane != lane || len < 2 {
            return;
        }
        let route = &self.routes[i][from..from + len];
        let (net, p) = (&self.net, &self.p);
        let (most, depth) = (net.commit_budget(), net.way_depth());
        let m = follow::choose_movement_to(net, p, v, lane, route, 1);
        let to = if m == NONE {
            NONE
        } else {
            net.movements[m as usize].to_lane
        };
        // `lane_flow::AGAIN`: a lane it can stand in but not leave sideways ends the chain too.
        let dead = {
            let c = self.ctx();
            follow::chain_wrong(&c, i, lane, route[1]) || follow::dead_after_ask(&c, i, route[1])
        };
        if m != NONE && !dead && follow::way_on(net, p, v, to, route, 2, depth) {
            return;
        }
        // The chain along the route: lane `l`, `k - 1` movements in, needs one toward
        // `route[k]`.
        let mut far = None;
        let mut l = to;
        for k in 2..len {
            let ends = l == NONE
                || if dead {
                    follow::changes_in(net, p, v, l)
                } else {
                    junction::stands_clear(net, p, v, l)
                };
            if ends || k - 1 > most {
                break;
            }
            let toward = |m: u32| net.edge_to[net.movements[m as usize].edge as usize] == route[k];
            let on = |m: u32| {
                let to = net.movements[m as usize].to_lane;
                follow::way_on(net, p, v, to, route, k + 1, depth)
            };
            let ms = net.movements_of_lane(l);
            let pick = ms
                .iter()
                .copied()
                .find(|&m| toward(m) && on(m))
                .or_else(|| ms.iter().copied().find(|&m| toward(m)));
            match pick {
                None => {
                    far = Some((l, k - 1));
                    break;
                }
                Some(m) => l = net.movements[m as usize].to_lane,
            }
        }
        let next = route[1];
        let edge_to = &self.net.edge_to;
        let bits = self.head_bits(lane, |mv| edge_to[mv.edge as usize] == next);
        let w = self.head_mem(i, lane);
        if let Some((f, d)) = far {
            w.head_far_lane = f;
            w.head_far_depth = d as u8;
            if self.head_far(i, lane, 0).is_some() {
                return;
            }
            let w = &mut self.veh[i];
            w.head_far_lane = NONE;
            w.head_far_depth = 0;
        }
        self.veh[i].head_skip |= bits;
    }

    /// No route leads to vehicle `i`'s stop from beyond the chain of short lanes ahead of it
    /// ([`Self::head_far`]): no other plan starts from its lane, whose movement stays its way.
    pub(crate) fn head_far_failed(&mut self, i: usize) {
        let lane = self.veh[i].lane;
        let w = self.head_mem(i, lane);
        w.head_far_lane = NONE;
        w.head_far_depth = 0;
        w.head_skip |= HEAD_GAVE_UP;
        w.flags &= !(flag::NEEDS_PLAN | flag::REROUTE);
    }

    /// CONTRACT 27.8's counts for vehicle `i` (housekeeping's `mark`).
    fn head_count(&mut self, i: usize, mark: u8) {
        let lane = self.veh[i].lane;
        if mark & (HK_HEAD10 | HK_HEAD11) != 0 {
            let j = self.net.lanes[lane as usize].junction;
            let again = self.ticks - self.veh[i].plan_tick <= self.ticks_for(10.0);
            if let Some(c) = self.head_replans.get_mut(j as usize) {
                c[usize::from(mark & HK_HEAD11 != 0)] += 1;
                c[2] += u32::from(again);
            }
            let r = RouteRecord {
                tick: self.ticks as u32,
                trip: self.veh[i].trip.trip.0,
                kind: trace_kind::HEAD_REPLAN,
                node: self.net.lanes[lane as usize].node,
                edge: lane,
                junction: j,
                target: self.veh[i].dest_node,
            };
            Self::push_trace(&mut self.route_trace, r);
        }
        if mark & HK_DEAD != 0 {
            let w = self.head_mem(i, lane);
            if w.head_skip & HEAD_DEAD_COUNTED == 0 {
                w.head_skip |= HEAD_DEAD_COUNTED;
                if let Some(c) = self.head_dead.get_mut(lane as usize) {
                    *c += 1;
                }
            }
        }
    }

    /// CONTRACT 19.5: whether a vehicle ahead of `i` on `lane` (all of them if `i` is not on
    /// it), bound for the same junction, holds no grant yet.
    /// No conflicting movement is held (`junction::conflicts_free`), or, CONTRACT 23.33
    /// (completed, 0.95), the held ones are held only by vehicles behind it in its own lane's
    /// order: on its lane or in a box leading into it (`behind_of`, near). Such a vehicle
    /// cannot go before it, so what it holds is used only after it has gone. Its own rear
    /// counts as `conflicts_free` counts it, or always for a vehicle the host put over its
    /// line with no right (0.88).
    fn conflicts_ok(&self, i: usize, v: &Veh, mov: u32, dist: f32) -> bool {
        if junction::conflicts_free(&self.net, &self.lists.occupants, v, mov, dist) {
            return true;
        }
        // Flow pack: a conflict whose holders have all gone by its clear point.
        if self.flow_on() && junction::conflicts_cleared(&self.net, &self.lists, &self.veh, mov) {
            return true;
        }
        let mut b = [0u32; BEHIND_MAX];
        let n = self.behind_of(i, mov, true, &mut b);
        let own_rear = dist >= v.trip.vehicle.length_m
            || self.emb.on && v.flags & flag::EMB_OVER_LINE != 0 && v.ncommit == 0;
        junction::conflicts_held_behind(
            &self.net,
            &self.lists.occupants,
            &self.veh,
            &b[..n],
            v,
            own_rear,
            mov,
        )
    }

    /// B1: whether short downstream `lane` is actively discharging (green light for signals,
    /// and empty or head moving/committed).
    fn short_lane_discharging(&self, lane: u32) -> bool {
        let ln = &self.net.lanes[lane as usize];
        let node = ln.node;
        if node != NONE
            && self.net.node_control[node as usize] == traffic_contract::Control::Signal
            && ln.junction != NONE
        {
            let sg = self.net.junctions[ln.junction as usize].signal;
            if sg != NONE {
                let g = self.net.node_group[node as usize] as usize;
                if self.sig[sg as usize].lights[g] != Light::Green {
                    return false;
                }
            }
        }
        let items = self.lists.lane(lane);
        for &x in items {
            let xv = &self.veh[x as usize];
            if xv.phase == Phase::Driving && xv.lane == lane {
                return xv.ncommit > 0 || xv.v >= self.p.standing_speed;
            }
        }
        true
    }

    /// The room test of vehicle `i`'s grant of `mov` into `lane` (its exit lane, or that of a
    /// movement of its chain): [`junction::grant_room`] against [`junction::room_needed`],
    /// CONTRACT 23.33 (completed, 0.95): with the room promised there to vehicles behind it
    /// in its own lane's order given back to it (`behind_of`), for its own test only; their
    /// promises stand against every other vehicle.
    ///
    /// B1 (stand-alone): for a short standable downstream link (`< 50 m`, not the vehicle's
    /// destination) that is not actively discharging, require actual physical `exit_room`
    /// (without optimistic stopping-distance credit from `room_found`) plus a keep-clear
    /// margin when a standing vehicle already occupies the stub, preventing box-blocking and
    /// short-stub spillback lockups.
    ///
    /// v1.0 J67 (flow pack): none at a plain two-leg seam ([`Self::seam_streams`]).
    fn room_ok(&self, i: usize, v: &Veh, mov: u32, lane: u32) -> bool {
        if self.seam_streams(i, v, mov) {
            return true;
        }
        let need = junction::room_needed(&self.net, &self.p, v, lane);
        let ll = self.net.lanes[lane as usize].length;
        let short_keep_clear = self.flow_on()
            && self.p.rule_room
            && ll < 50.0
            && junction::stands_clear(&self.net, &self.p, v, lane)
            && self.net.lanes[lane as usize].node != v.dest_node
            && !self.short_lane_discharging(lane);
        let room = if short_keep_clear {
            junction::exit_room(&self.net, &self.veh, &self.lists, lane)
        } else {
            junction::grant_room(&self.net, &self.p, &self.veh, &self.lists, lane)
        };
        if room >= need {
            return true;
        }
        let mut b = [0u32; BEHIND_MAX];
        let n = self.behind_of(i, mov, false, &mut b);
        let mut back = 0.0f32;
        for &x in &b[..n] {
            back += junction::promised_in(&self.net, &self.p, &self.veh[x as usize], lane);
        }
        back > 0.0 && room + back >= need
    }

    /// Flow pack: vehicle `i` goes on over `mov` without the room test, behind the
    /// vehicle ahead as on one road: `mov` passes a true two-leg seam (`Net::build_seams`).
    ///
    /// The room test keeps a junction's box clear. At a seam there is nothing to keep clear, and
    /// on a short link the test counts every vehicle ahead as if it stopped at the light beyond
    /// even while they all drive off on its green: 17 m of road before Junction 67 let two cars
    /// a lane in at a time and held the rest at the seam.
    ///
    /// Only between lanes the vehicle can stand in. From a shorter one its rear may still be in
    /// the junction before, and what it was let into that one for was the room here (CONTRACT
    /// 20.1); into a shorter one it is let with the lanes after it, as one chain, and a chain
    /// let through without room would take the promise the vehicle ahead of it waits for (LV
    /// 117 -> 119, 3.1 m: both stood for hours). Nor while the first vehicle of another lane
    /// stands waiting to turn back into the same exit lane: that one needs room there, and a
    /// stream that never leaves any would hold it, and the lane behind it, for good.
    fn seam_streams(&self, i: usize, v: &Veh, mov: u32) -> bool {
        if !self.flow_on() || !self.net.mov_seam.get(mov as usize).is_some_and(|&s| s) {
            return false;
        }
        let mv = &self.net.movements[mov as usize];
        if !junction::stands_clear(&self.net, &self.p, v, mv.from_lane)
            || !junction::stands_clear(&self.net, &self.p, v, mv.to_lane)
        {
            return false;
        }
        let exit_node = self.net.lanes[mv.to_lane as usize].node;
        !self.net.conflicts_of(mov).iter().any(|&c| {
            let cm = &self.net.movements[c as usize];
            if cm.to_lane != mv.to_lane {
                return false;
            }
            let on = |&&x: &&u32| {
                let xv = &self.veh[x as usize];
                xv.phase == Phase::Driving && xv.lane == cm.from_lane
            };
            let Some(&h) = self.lists.lane(cm.from_lane).iter().find(on) else {
                return false;
            };
            let h = h as usize;
            let hv = &self.veh[h];
            let k = hv.route_pos as usize + 1;
            h != i
                && hv.v < self.p.standing_speed
                && self.net.lanes[cm.from_lane as usize].length - hv.s <= self.p.stop_zone_m
                && k < hv.route_len as usize
                && self.routes[h][k] == exit_node
        })
    }

    /// CONTRACT 23.33 (completed, 0.95): the vehicles behind `i` in its own lane's order, into
    /// `out` (their count returned): after it on its lane; in a box leading into its lane;
    /// on the lane before such a box, the first that holds the box's movement and every one
    /// after it; and so on back along the chain (at most `BEHIND_LANES` lanes walked and
    /// `BEHIND_MAX` vehicles). `near`: those on its lane and in the boxes leading into it
    /// only. Nothing at `mov`'s junction or on its exit lane is behind it (a ring cannot
    /// bring a vehicle ahead of it in as one behind).
    fn behind_of(&self, i: usize, mov: u32, near: bool, out: &mut [u32; BEHIND_MAX]) -> usize {
        let v = &self.veh[i];
        let mm = &self.net.movements[mov as usize];
        let (mj, exit) = (mm.junction, mm.to_lane);
        let on = |x: u32, l: u32| {
            let xv = &self.veh[x as usize];
            x as usize != i && xv.phase == Phase::Driving && xv.lane == l
        };
        let mut n = 0usize;
        let mut push = |x: u32, n: &mut usize| {
            if *n < BEHIND_MAX && !out[..*n].contains(&x) {
                out[*n] = x;
                *n += 1;
            }
        };
        let items = self.lists.lane(v.lane);
        if let Some(k) = items.iter().position(|&x| x as usize == i) {
            for &x in &items[k + 1..] {
                if on(x, v.lane) {
                    push(x, &mut n);
                }
            }
        }
        let mut lanes = [NONE; BEHIND_LANES];
        lanes[0] = v.lane;
        let (mut nl, mut q) = (1usize, 0usize);
        while q < nl {
            let l = lanes[q];
            q += 1;
            let ln = &self.net.lanes[l as usize];
            let feeders: &[u32] = if ln.is_box() {
                std::slice::from_ref(&ln.movement)
            } else {
                self.net.movements_into(l)
            };
            for &m in feeders {
                let fm = &self.net.movements[m as usize];
                if fm.junction == mj {
                    continue;
                }
                if !ln.is_box() {
                    for &x in self.lists.lane(fm.lane) {
                        if on(x, fm.lane) {
                            push(x, &mut n);
                        }
                    }
                }
                let p = fm.from_lane;
                if near || p == exit || p == v.lane {
                    continue;
                }
                // The first on the lane before that holds the movement, and every one after it.
                let mut found = false;
                for &x in self.lists.lane(p) {
                    if !on(x, p) {
                        continue;
                    }
                    let xv = &self.veh[x as usize];
                    found |= xv.commits[..xv.ncommit as usize].contains(&m);
                    if found {
                        push(x, &mut n);
                    }
                }
                if found && nl < BEHIND_LANES && !lanes[..nl].contains(&p) {
                    lanes[nl] = p;
                    nl += 1;
                }
            }
            if near {
                break;
            }
        }
        n
    }

    pub(crate) fn ungranted_ahead(&self, i: usize, lane: u32) -> bool {
        let v = &self.veh[i];
        let on = v.lane == lane;
        self.lists.lane(lane).iter().any(|&x| {
            let x = x as usize;
            if x == i {
                return false;
            }
            let xv = &self.veh[x];
            xv.lane == lane
                && xv.phase == Phase::Driving
                && xv.ncommit == 0
                // Bound for the lane's junction: holding no grant, its first junction ahead
                // is that one unless its trip ends on the lane (`frontier` NONE). `frontier`
                // itself is read as "some junction": it is housekeeping's, and still names
                // the junction beyond for a vehicle that gave its grant back this tick.
                && (xv.frontier != NONE
                    // CONTRACT 19.11: a join of this tick, its frontier not yet set.
                    || xv.flags & flag::JOINED != 0)
                // Ahead in the lane's order (18.21: at one offset, the first given ahead).
                && (!on || crate::state::front_first(xv, v) == std::cmp::Ordering::Less)
        })
    }

    /// CONTRACT 27.14 (g): whether a movement in conflict with `mov` is held by a vehicle still
    /// on its lane behind one that holds no grant (the host put that one over its line, or its
    /// grant was given back). It cannot go before the one ahead of it has gone.
    fn held_behind_ungranted(&self, mov: u32) -> bool {
        self.lane_rules() & crate::lane_flow::BEHIND != 0
            && self.net.conflicts_of(mov).iter().any(|&c| {
                let from = self.net.movements[c as usize].from_lane;
                self.lists.occupants[c as usize] > 0
                    && self.lists.lane(from).iter().any(|&x| {
                        let x = x as usize;
                        let xv = &self.veh[x];
                        xv.lane == from
                            && xv.phase == Phase::Driving
                            && xv.commits[..xv.ncommit as usize].first() == Some(&c)
                            && self.ungranted_ahead(x, from)
                    })
            })
    }

    /// Request `r` could be granted now but for other vehicles' grants and gaps: its light
    /// allows it and the room beyond is free (with the movement beyond a short exit lane).
    fn could_go(&self, r: &crate::state::Request, tau: f32) -> bool {
        let i = r.veh as usize;
        let v = &self.veh[i];
        let mv = &self.net.movements[r.mov as usize];
        // CONTRACT 17.3 with 16.8 (a) (flow pack): a head lifted above the priority road keeps
        // its rank against that road's vehicles granted while approaching: they must yield to
        // it, so the conflicts they hold do not take its gap away; no further one is granted,
        // they finish and it goes (its own grant still waits for its conflicts to be free).
        // Before, a main road that never paused kept every lifted head standing.
        // CONTRACT 27.14 (g): not where such a holder cannot finish, standing behind a vehicle
        // of its lane without a grant: that one needs the gap this would close.
        let lifted = self.flow_on()
            && junction::yield_lifted(&self.net, &self.p, v, r.mov, r.dist)
            && !self.held_behind_ungranted(r.mov);
        // CONTRACT 20.2: only if it would be granted itself: its conflicts and 19.5's head
        // first too, and those of every movement of its chain.
        (self.nema_overlaps(r.mov)
            || self.cgt_open(r.mov)
            || junction::permitted(
                &self.net,
                &self.sig,
                &self.sig_hold,
                &self.lane_front,
                &self.p,
                v,
                r,
                tau,
                self.lights_age_s,
                self.flow_on(),
            ))
            && self.room_ok(i, v, r.mov, mv.to_lane)
            && (!junction::conflicts_apply(&self.net, &self.p, r.mov)
                || lifted
                || self.conflicts_ok(i, v, r.mov, r.dist))
            && !self.ungranted_ahead(i, mv.from_lane)
            && (!self.p.join_turn || !self.join_turn_blocks(mv.to_lane))
            && (junction::stands_clear(&self.net, &self.p, v, mv.to_lane)
                || self.through_grant(i, r, tau, true, false).is_some())
    }

    /// A vehicle asks to cross from `node`: if its junction is signalled, presence on green
    /// and a demand on red, for the node's group.
    fn call_signal(&mut self, node: u32) {
        if node == NONE {
            return;
        }
        let lane = self.net.lane_of(node, 0);
        if lane == NONE || self.net.lanes[lane as usize].junction == NONE {
            return;
        }
        let jx = self.net.lanes[lane as usize].junction;
        let j = &self.net.junctions[jx as usize];
        if j.signal != NONE
            && self.net.node_control[node as usize] == traffic_contract::Control::Signal
        {
            let s = j.signal as usize;
            let g = self.net.node_group[node as usize] as usize;
            if self.sig[s].lights[g] == Light::Green {
                self.sig_presence[s][g] = true;
            } else {
                self.sig_req[s][g].0 |= traffic_contract::RequestFlags::DEMAND;
                if self.emb.on && !self.emb.own[s] {
                    // CONTRACT 12.1: the demand request the step sets, per approach.
                    self.emb_demand(node);
                }
            }
        }
    }

    /// The movements beyond the short exit lane of request `r`, if they can be granted now
    /// with it (`n` 0: the route ends on that lane), `None` if they cannot. One movement
    /// beyond, and on (CONTRACT 20.1) through every short lane to the
    /// first the vehicle can stand in clear of the box behind it. `conflicts`: also each
    /// movement's conflicts; `gaps`: also its gaps (both off: only what the vehicle cannot
    /// change by waiting for others to pass, its light and the room beyond).
    fn through_grant(
        &self,
        i: usize,
        r: &crate::state::Request,
        tau: f32,
        conflicts: bool,
        gaps: bool,
    ) -> Option<Chain> {
        let v = &self.veh[i];
        let mut chain = Chain::default();
        let mut mv = self.net.movements[r.mov as usize];
        let mut dist = r.dist;
        let ix = v.route_pos as usize + v.ncommit as usize;
        let len = v.route_len as usize;
        let most = self.net.commit_budget();
        loop {
            // The node after `mv`'s exit lane, at route index `ix + 2 + n`.
            let k = ix + 2 + chain.n as usize;
            if k >= len {
                // The end of a cut route is where its plan stopped, not a
                // place to stop: a short lane there is no way on (LV trip 11561 held its
                // grant into J744's ~0 m s853 for 27 h). It plans on first (housekeeping).
                return (!self.cut_end_refused(v)).then_some(chain);
            }
            if v.ncommit as usize + 2 + chain.n as usize > most || chain.n as usize >= most {
                return None;
            }
            let mut m2 = follow::table_movement(
                &self.net,
                &self.emb.exit,
                v,
                i,
                mv.to_lane,
                self.routes[i][k],
            );
            if m2 == NONE {
                m2 = follow::choose_movement_to(
                    &self.net,
                    &self.p,
                    v,
                    mv.to_lane,
                    &self.routes[i][..len],
                    k,
                );
            }
            if m2 == NONE {
                return None;
            }
            let mv2 = self.net.movements[m2 as usize];
            dist += self.net.lanes[mv.lane as usize].length
                + self.net.lanes[mv.to_lane as usize].length;
            let eta = dist / v.v.max(self.p.eta_min_speed);
            let r2 = crate::state::Request {
                junction: mv2.junction,
                class: self.mov_class(m2),
                key: f64::from(eta),
                trip: v.trip.trip.0,
                veh: i as u32,
                mov: m2,
                dist,
                eta,
                last: false,
                first: false,
            };
            let applies = junction::conflicts_apply(&self.net, &self.p, m2);
            let ok = (self.cgt_open(m2)
                || junction::permitted_chained(
                    &self.net,
                    &self.sig,
                    &self.sig_hold,
                    &self.lane_front,
                    &self.p,
                    v,
                    &r2,
                    tau,
                    self.lights_age_s,
                    self.flow_on(),
                ))
                && self.chain_green_allows(m2)
                && !self.left_end_closes(v, m2, dist, tau)
                && !self.left_end_closes_release(v, m2, dist, tau)
                && (!conflicts || !applies || self.conflicts_ok(i, v, m2, dist))
                && (!gaps
                    || !applies
                    || junction::gap_accepted(
                        &self.net,
                        &self.sig,
                        &self.mov_eta,
                        &self.mov_class,
                        &self.p,
                        &r2,
                    ))
                && self.room_ok(i, v, m2, mv2.to_lane);
            if !ok {
                return None;
            }
            chain.movs[chain.n as usize] = m2;
            chain.n += 1;
            if junction::stands_clear(&self.net, &self.p, v, mv2.to_lane) {
                return Some(chain);
            }
            mv = mv2;
        }
    }

    /// Route pacing's first class, a vehicle standing at the end of a lot's
    /// exit curve (within `stop_zone_m` of the join, below `standing_speed`): it waits there
    /// for its plan. One still driving along the curve is not blocked yet.
    #[inline]
    pub(crate) fn lot_exit_blocked(&self, v: &Veh) -> bool {
        let l = &self.net.lanes[v.lane as usize];
        v.phase == Phase::InLot
            && l.length - v.s < self.p.stop_zone_m
            && v.v < self.p.standing_speed
    }

    /// Flow pack: vehicle `v`'s route is cut (`flag::ROUTE_CUT`) and the step
    /// plans it (not a host's record in the embedded mode, which the host extends): a chain of
    /// short lanes reaching its end is not granted ([`Self::through_grant`]), and a vehicle
    /// standing at its line within the budget of that end plans on (housekeeping).
    #[inline]
    fn cut_end_refused(&self, v: &Veh) -> bool {
        self.net.flow_chains
            && v.flags & flag::ROUTE_CUT != 0
            && (!self.emb.on || self.own_planned(v))
    }

    /// K5's diagnostic: request `r` of vehicle `i` as [`Self::serve_requests`] tests it, and
    /// each step of the chain beyond a short exit lane as [`Self::through_grant`] walks it.
    pub(crate) fn explain_grant(&self, i: usize, r: &crate::state::Request) -> String {
        use std::fmt::Write as _;
        let mut o = String::new();
        let tau = self.tick_s();
        let v = &self.veh[i];
        let mv = self.net.movements[r.mov as usize];
        let conf = junction::conflicts_apply(&self.net, &self.p, r.mov);
        let _ = writeln!(
            o,
            "grant test of movement {}: permitted {} conflicts free {} gap accepted {} room {:.2} needed {:.2} stands clear {} head first refuses {}",
            r.mov,
            junction::permitted(
                &self.net,
                &self.sig,
                &self.sig_hold,
                &self.lane_front,
                &self.p,
                v,
                r,
                tau,
                self.lights_age_s,
                self.flow_on()
            ),
            !conf || self.conflicts_ok(i, v, r.mov, r.dist),
            !conf
                || junction::gap_accepted(&self.net, &self.sig, &self.mov_eta, &self.mov_class, &self.p, r),
            junction::grant_room(&self.net, &self.p, &self.veh, &self.lists, mv.to_lane),
            junction::room_needed(&self.net, &self.p, v, mv.to_lane),
            junction::stands_clear(&self.net, &self.p, v, mv.to_lane),
            self.ungranted_ahead(i, mv.from_lane)
        );
        let _ = writeln!(
            o,
            "  through_grant: {:?} (MAX_COMMITS {}, ncommit {}, route_pos {}, route_len {})",
            self.through_grant(i, r, tau, true, true)
                .map(|c| c.movs[..c.n as usize].to_vec()),
            self.net.commit_budget(),
            v.ncommit,
            v.route_pos,
            v.route_len
        );
        let ix = v.route_pos as usize + v.ncommit as usize;
        let len = v.route_len as usize;
        let mut lane = mv.to_lane;
        let mut k = ix + 2;
        while k < len && k < ix + 2 + 6 {
            let m2 =
                follow::choose_movement_to(&self.net, &self.p, v, lane, &self.routes[i][..len], k);
            let ll = self.net.lanes[lane as usize].length;
            if m2 == NONE {
                let _ = writeln!(
                    o,
                    "  lane {lane} ({ll:.2} m): no movement to node {}",
                    self.routes[i][k]
                );
                break;
            }
            let mv2 = self.net.movements[m2 as usize];
            let node = self.net.lanes[mv2.from_lane as usize].node;
            let _ = writeln!(
                o,
                "  lane {lane} ({ll:.2} m, stands clear {}) -> movement {m2} to lane {} ({:.2} m): control {:?} class {} room {:.2} needed {:.2} conflicts held {}",
                junction::stands_clear(&self.net, &self.p, v, lane),
                mv2.to_lane,
                self.net.lanes[mv2.to_lane as usize].length,
                self.net.node_control[node as usize],
                junction::class_of(&self.net, &self.sig, m2),
                junction::grant_room(&self.net, &self.p, &self.veh, &self.lists, mv2.to_lane),
                junction::room_needed(&self.net, &self.p, v, mv2.to_lane),
                self.net.conflicts_of(m2).iter().filter(|&&c| self.lists.occupants[c as usize] > 0).count()
            );
            if junction::stands_clear(&self.net, &self.p, v, mv2.to_lane) {
                break;
            }
            lane = mv2.to_lane;
            k += 1;
        }
        o
    }

    /// CONTRACT 25.2 (a) (`StepParams::left_green_end`): this tick's protected left heads
    /// (`left_end_prot`) and the movements of the same green they close (`left_end_shut`).
    fn left_green_end_marks(&mut self) {
        let now = self.ticks;
        let net = &self.net;
        let p = &self.p;
        self.left_end_list.clear();
        for &(m, fl_u32, sj, g_u8) in &net.signal_left_movs {
            let s = &self.sig[sj as usize];
            let g = g_u8 as usize;
            let fl = fl_u32 as usize;
            // The lane's protection used in this green is kept through the yellow (no release
            // behind the protected head, `left_end_closes_release`) and cleared on red.
            let light = s.lights[g];
            if light != Light::Green {
                if light == Light::Red {
                    self.left_end_used[fl] = false;
                }
                continue;
            }
            let t = s.timers[g];
            if !(t.is_finite() && t > 0.0 && t < p.left_green_end_s)
                || (self.left_end_used[fl] && !p.left_green_end_followers)
            {
                continue;
            }
            let (a, b) = (
                self.lists.lane_off[fl] as usize,
                self.lists.lane_off[fl + 1] as usize,
            );
            let mut found = false;
            let mut who = u32::MAX;
            if a < b {
                let i = self.lists.lane_items[a] as usize;
                let v = &self.veh[i];
                if v.phase == Phase::Driving
                    && v.lane as usize == fl
                    && v.ncommit == 0
                    && v.flags & flag::STOOD_GREEN != 0
                    && v.v < p.standing_speed
                    && net.lanes[fl].length - v.s <= p.stop_zone_m
                    && self.next[i].req_mov == m
                {
                    found = true;
                    who = i as u32;
                }
            }
            // Also protect chained left heads standing at an upstream stop line before a short
            // link leading to this green signal (same predicate as chained `STOOD_GREEN`).
            if !found && net.lanes[fl].length < 25.0 {
                for &in_m in net.movements_into(fl_u32) {
                    let ul = net.movements[in_m as usize].from_lane as usize;
                    let uln = &net.lanes[ul];
                    if uln.is_box() {
                        continue;
                    }
                    let (ua, ub) = (
                        self.lists.lane_off[ul] as usize,
                        self.lists.lane_off[ul + 1] as usize,
                    );
                    if ua >= ub {
                        continue;
                    }
                    let i = self.lists.lane_items[ua] as usize;
                    let v = &self.veh[i];
                    if v.phase != Phase::Driving
                        || v.lane as usize != ul
                        || v.ncommit != 0
                        || v.flags & flag::STOOD_GREEN == 0
                        || v.v >= p.standing_speed
                        || uln.length - v.s > p.stop_zone_m
                        || self.next[i].req_mov != in_m
                    {
                        continue;
                    }
                    if chained_signal_movement(
                        net,
                        &self.emb.exit,
                        p,
                        v,
                        i,
                        &self.routes[i][..v.route_len as usize],
                        in_m,
                    ) == m
                    {
                        found = true;
                        who = i as u32;
                        break;
                    }
                }
            }
            if !found {
                continue;
            }
            self.left_end_prot[m as usize] = now;
            self.left_end_who[m as usize] = who;
            self.left_end_list.push(m);
        }
        for k in 0..self.left_end_list.len() {
            let m = self.left_end_list[k];
            let g = net.node_group
                [net.lanes[net.movements[m as usize].from_lane as usize].node as usize];
            for &c in net.conflicts_of(m) {
                let cn = net.lanes[net.movements[c as usize].from_lane as usize].node;
                if cn == NONE
                    || net.node_control[cn as usize] != Control::Signal
                    || net.node_group[cn as usize] != g
                    || self.left_end_prot[c as usize] == now
                {
                    continue;
                }
                self.left_end_shut[c as usize] = now;
            }
        }
        self.left_end_stats[0] += self.left_end_list.len() as u64;
    }

    /// N1 (CGT): whether a NEW grant of movement `mov` is permitted by Continuous Green T on
    /// a 3-way T-junction (`mov_cgt`) while its stem group shows green or yellow, with no box
    /// hold and the receiving link not spilling back (`rho_j < 0.65`, P1's spillback gate).
    /// Grants already given under CGT are kept (`cgt_keeps`), whatever the gate reads later.
    #[inline]
    pub(crate) fn cgt_open(&self, mov: u32) -> bool {
        if !self.flow_on() || !self.mov_cgt.get(mov as usize).is_some_and(|&x| x) {
            return false;
        }
        let mv = &self.net.movements[mov as usize];
        let node = self.net.lanes[mv.from_lane as usize].node;
        let sg = self.net.junctions[mv.junction as usize].signal;
        if node == NONE || sg == NONE {
            return false;
        }
        let s = sg as usize;
        if (self.emb.on && !self.emb.own[s]) || self.sig_hold[s] {
            return false;
        }
        let g = self.net.node_group[node as usize] as usize;
        self.sig[s].lights[1 - g] != Light::Red && !self.cgt_spills(mv.to_lane)
    }

    /// N1: P1's spillback gate for CGT's new grants: the receiving link of `to_lane` is at
    /// or over 65 % of its standing capacity.
    #[inline]
    fn cgt_spills(&self, to_lane: u32) -> bool {
        let tl = &self.net.lanes[to_lane as usize];
        if tl.node == NONE {
            return false;
        }
        let dn = tl.node as usize;
        let dlanes = self.net.node_lanes[dn].max(1) as f32;
        let cap_j = (self.net.node_length[dn] * dlanes / 8.3).max(4.0);
        self.lists.node_vehicles[dn] as f32 / cap_j >= 0.65
    }

    /// N1: a grant of CGT movement `m` is kept (never revoked by the light): it crosses nothing
    /// the stem's green serves; never under a box hold.
    #[inline]
    pub(crate) fn cgt_keeps(&self, m: u32) -> bool {
        if !self.flow_on() || !self.mov_cgt[m as usize] {
            return false;
        }
        let mv = &self.net.movements[m as usize];
        let sg = self.net.junctions[mv.junction as usize].signal;
        let node = self.net.lanes[mv.from_lane as usize].node;
        sg != NONE
            && node != NONE
            && !self.sig_hold[sg as usize]
            && (!self.emb.on || self.emb.own[sg as usize])
    }

    /// N1: movement priority class with Continuous Green T (2: nothing is in its way).
    #[inline]
    fn mov_class(&self, mov: u32) -> u8 {
        // N2: protected (2) in a NEMA sub-phase or as an overlap.
        let m = mov as usize;
        if self.flow_on()
            && self.p.nema_order != 0
            && (self.nema_prot[m] == self.ticks || self.nema_ovl[m] == self.ticks)
        {
            return 2;
        }
        if self.cgt_open(mov) {
            2
        } else {
            junction::class_of(&self.net, &self.sig, mov)
        }
    }

    /// CONTRACT 16.9 (a): a release of vehicle `v` for `mov`, `dist` metres before its line,
    /// would hold: its front over the line before the crossing group's green (`true` where
    /// the movement has no signal).
    fn release_can_hold(&self, v: &Veh, mov: u32, dist: f32, tau: f32) -> bool {
        let m = &self.net.movements[mov as usize];
        let node = self.net.lanes[m.from_lane as usize].node;
        let sg = self.net.junctions[m.junction as usize].signal;
        if node == NONE || sg == NONE {
            return true;
        }
        let g = self.net.node_group[node as usize] as usize;
        junction::release_holds(
            &self.p,
            &self.sig[sg as usize],
            g,
            v,
            dist,
            tau,
            self.lights_age_s,
            self.flow_on(),
        )
    }

    /// CONTRACT 16.9 (a), counted: a released head (not one released behind) gives its right
    /// back in the yellow or the all-red of the grant at `cut`.
    fn count_release_given_back(&mut self, i: usize, cut: usize) {
        let v = &self.veh[i];
        if v.flags & flag::RELEASED == 0 || v.flags & flag::RELEASED_BEHIND != 0 {
            return;
        }
        let m = &self.net.movements[v.commits[cut] as usize];
        let sg = self.net.junctions[m.junction as usize].signal;
        let node = self.net.lanes[m.from_lane as usize].node;
        if sg == NONE || node == NONE {
            return;
        }
        let s = &self.sig[sg as usize];
        let l = s.lights[self.net.node_group[node as usize] as usize];
        if l == Light::Yellow || s.lights.iter().all(|&x| x == Light::Red) {
            self.release_counts[1] += 1;
        }
    }

    /// N2: `mov` is a cross-street kerb right overlapping this tick's protected pair.
    #[inline]
    fn nema_overlaps(&self, mov: u32) -> bool {
        self.p.nema_order != 0 && self.nema_ovl[mov as usize] == self.ticks && self.flow_on()
    }

    /// N2: occupancy of the link `to_lane` belongs to (P1's rho_j).
    #[inline]
    fn link_rho(&self, to_lane: u32) -> f32 {
        let tl = &self.net.lanes[to_lane as usize];
        if tl.node == NONE {
            return 0.0;
        }
        let dn = tl.node as usize;
        let dlanes = self.net.node_lanes[dn].max(1) as f32;
        let cap = (self.net.node_length[dn] * dlanes / 8.3).max(4.0);
        self.lists.node_vehicles[dn] as f32 / cap
    }

    /// N2: measures the two arms `arms` of a green group (first 4 ungranted vehicles per
    /// lane, moving ones within `NEMA_NEAR_M`).
    fn nema_measure(&self, arms: [u32; 2]) -> NemaMeas {
        let mut o = NemaMeas {
            lq: [0; 2],
            dl: [0; 2],
            tq: [0; 2],
            dt: [0; 2],
            blocked: [false; 2],
            lwait: [0.0; 2],
            lmov: [NONE; 2],
        };
        for (k, &n) in arms.iter().enumerate() {
            for ln_no in 0..self.net.node_lanes[n as usize] {
                let fl = self.net.lane_of(n, ln_no);
                if fl == NONE {
                    continue;
                }
                let fl_len = self.net.lanes[fl as usize].length;
                let mut seen = 0u32;
                for &slot in self.lists.lane(fl) {
                    let vi = slot as usize;
                    let v = &self.veh[vi];
                    if v.phase != Phase::Driving || v.lane != fl || v.ncommit > 0 {
                        continue;
                    }
                    let dist = fl_len - v.s;
                    let standing = v.v < self.p.standing_speed;
                    if seen >= 4 || (!standing && dist > NEMA_NEAR_M) {
                        break;
                    }
                    seen += 1;
                    let rlen = v.route_len as usize;
                    let rpos = v.route_pos as usize;
                    if rpos + 1 >= rlen {
                        continue;
                    }
                    let m = follow::choose_movement_to(
                        &self.net,
                        &self.p,
                        v,
                        fl,
                        &self.routes[vi][..rlen],
                        rpos + 1,
                    );
                    if m == NONE {
                        continue;
                    }
                    let mv = &self.net.movements[m as usize];
                    let ok = self.link_rho(mv.to_lane) <= NEMA_RECV_RHO;
                    if matches!(mv.kind, TurnKind::Left | TurnKind::UTurn) {
                        o.lq[k] += 1;
                        if ok {
                            o.dl[k] += 1;
                        }
                        if o.lmov[k] == NONE {
                            o.lmov[k] = m;
                        }
                        if seen == 1 && standing && dist <= self.p.stop_zone_m {
                            o.blocked[k] = true;
                            o.lwait[k] = o.lwait[k].max(v.stand_s);
                            o.lmov[k] = m;
                        }
                    } else {
                        o.tq[k] += 1;
                        if ok {
                            o.dt[k] += 1;
                        }
                    }
                }
            }
        }
        o
    }

    /// N2 (NEMA 8-phase dual ring): per armed 4-way multi-lane signal on a group's green,
    /// picks the ring's legal concurrent pair inside the barrier (dual through `2+6`, dual
    /// left `1+5`, an arm alone `1+6` / `5+2`) by `nema_order`, gated by `nema_scope`, and
    /// marks this tick's protected movements (class 2), the same green's movements they
    /// cross (`left_end_shut`: closed to whoever can still stop) and the cross street's
    /// kerb rights that overlap. Zero allocations.
    fn nema_marks(&mut self) {
        if self.p.nema_order == 0 || !self.p.left_green_end || !self.flow_on() {
            return;
        }
        let now = self.ticks;
        let tau = self.tick_s();
        let order = self.p.nema_order;
        let scope = self.p.nema_scope;
        let min_left = u32::from(self.p.nema_min_left.max(1));
        for s in 0..self.sig.len() {
            let ns = self.nema[s];
            if !ns.armed || (self.emb.on && !self.emb.own[s]) {
                continue;
            }
            let st = self.sig[s];
            let g = match st.phase {
                SignalPhase::Green0 => 0usize,
                SignalPhase::Green1 => 1usize,
                _ => {
                    let w = &mut self.nema[s];
                    w.grp = 0;
                    w.stage = 0;
                    w.stage_s = 0.0;
                    continue;
                }
            };
            if self.sig_hold[s] {
                let w = &mut self.nema[s];
                w.stage = 0;
                w.stage_s = 0.0;
                continue;
            }
            let mut ns = ns;
            if ns.grp != g as u8 + 1 {
                ns.grp = g as u8 + 1;
                ns.stage = 0;
                ns.stage_s = 0.0;
                ns.cool_s = 0.0;
                ns.used = false;
            }
            ns.cool_s = (ns.cool_s - tau).max(0.0);
            let m = self.nema_measure(ns.arms[g]);
            // Scope C's warrant: left x opposing-through contention, smoothed.
            let c: f32 = (0..2)
                .map(|k| (m.lq[k].min(4) as f32 / 4.0) * (m.tq[1 - k].min(4) as f32 / 4.0))
                .sum();
            ns.ema += (c - ns.ema) * (tau / NEMA_EMA_S).min(1.0);
            if ns.ema >= NEMA_EMA_ON {
                ns.ema_on = true;
            } else if ns.ema < NEMA_EMA_OFF {
                ns.ema_on = false;
            }
            let need = |k: usize| {
                m.dl[k] >= min_left
                    || (min_left >= 2 && m.dl[k] > 0 && m.blocked[k] && m.lwait[k] >= NEMA_WAIT_S)
            };
            let need = [need(0), need(1)];
            // Dual left only when the two lefts (or U-turns) asked for do not cross.
            let compat = m.lmov[0] != NONE
                && m.lmov[1] != NONE
                && !self.net.conflicts_of(m.lmov[0]).contains(&m.lmov[1]);
            let warrant = match scope {
                0 => true,
                1 => (0..2).any(|k| m.blocked[k] && m.dl[k] >= 2 && m.tq[1 - k] >= 2),
                _ => ns.ema_on,
            };
            let late = st.timers[g].is_finite() && st.timers[g] < self.p.left_green_end_s;
            let can_enter = warrant && ns.cool_s <= 0.0 && !late;
            let cur = ns.stage;
            // Both lefts wanted but crossing: the arm with more queued lefts (then the longer
            // wait) goes alone.
            let pick = |a: bool, b: bool| -> u8 {
                if a && b {
                    if compat {
                        1
                    } else if (m.lq[0], m.lwait[0]) >= (m.lq[1], m.lwait[1]) {
                        2
                    } else {
                        3
                    }
                } else if a {
                    2
                } else if b {
                    3
                } else {
                    0
                }
            };
            // From a protected pair: once one left clears, the other arm alone; both: 2+6.
            let settle = |cur: u8| -> u8 {
                match cur {
                    1 => match (m.dl[0] > 0, m.dl[1] > 0) {
                        (true, true) => 1,
                        (true, false) => 2,
                        (false, true) => 3,
                        (false, false) => 0,
                    },
                    2 if m.dl[0] > 0 => 2,
                    3 if m.dl[1] > 0 => 3,
                    _ => 0,
                }
            };
            let mut next = match order {
                // N2a: leading dual left, once per green, at its start.
                1 => {
                    if cur == 0 {
                        if can_enter && !ns.used && st.in_phase_s <= NEMA_LEAD_WIN_S {
                            pick(need[0], need[1])
                        } else {
                            0
                        }
                    } else {
                        settle(cur)
                    }
                }
                // N2b: through first; a left lags in beside its own through once the
                // opposing through has gapped out (or the green nears its end), both lefts
                // once both throughs have.
                2 => {
                    let lag = st.timers[g].is_finite() && st.timers[g] < NEMA_LAG_S;
                    let open = [m.dt[1] == 0 || lag, m.dt[0] == 0 || lag];
                    match cur {
                        0 if can_enter => {
                            if need[0] && need[1] && compat && open[0] && open[1] {
                                1
                            } else if need[0] && open[0] && (!need[1] || !open[1] || !compat) {
                                if need[1] && open[1] {
                                    pick(true, true)
                                } else {
                                    2
                                }
                            } else if need[1] && open[1] {
                                3
                            } else {
                                0
                            }
                        }
                        0 => 0,
                        2 if m.dl[0] > 0 && need[1] && compat && m.dt[0] == 0 => 1,
                        3 if m.dl[1] > 0 && need[0] && compat && m.dt[1] == 0 => 1,
                        c => settle(c),
                    }
                }
                // N2c: the legal pair with the most dischargeable pressure.
                _ => {
                    let w = |x: u32| x.min(4) as f32;
                    let perm = |k: usize| if m.tq[1 - k] == 0 { w(m.dl[k]) } else { 0.0 };
                    let mut score = [
                        w(m.dt[0]) + w(m.dt[1]) + perm(0) + perm(1),
                        if need[0] && need[1] && compat {
                            w(m.dl[0]) + w(m.dl[1])
                        } else {
                            f32::NEG_INFINITY
                        },
                        if need[0] || (cur == 2 && m.dl[0] > 0) {
                            w(m.dl[0]) + w(m.dt[0])
                        } else {
                            f32::NEG_INFINITY
                        },
                        if need[1] || (cur == 3 && m.dl[1] > 0) {
                            w(m.dl[1]) + w(m.dt[1])
                        } else {
                            f32::NEG_INFINITY
                        },
                    ];
                    if cur == 1 && m.dl[0] > 0 && m.dl[1] > 0 {
                        score[1] = score[1].max(w(m.dl[0]) + w(m.dl[1]));
                    }
                    if cur == 0 && !can_enter {
                        0
                    } else if score[cur as usize].is_finite() && ns.stage_s < NEMA_DWELL_S {
                        cur
                    } else {
                        score[cur as usize] += NEMA_STAY;
                        let mut best = cur;
                        for k in 0..4u8 {
                            if score[k as usize] > score[best as usize] {
                                best = k;
                            }
                        }
                        if !score[best as usize].is_finite() {
                            0
                        } else {
                            best
                        }
                    }
                }
            };
            if late {
                next = 0;
            }
            // Anti-starvation: a protected pair held too long while what it shuts waits.
            if next != 0 && next == cur && ns.stage_s >= NEMA_MAX_S {
                let shut_waits = match next {
                    1 => m.tq[0] + m.tq[1] > 0,
                    2 => m.tq[1] + m.lq[1] > 0,
                    _ => m.tq[0] + m.lq[0] > 0,
                };
                if shut_waits {
                    next = 0;
                    ns.cool_s = NEMA_COOL_S;
                    self.nema_stats[5] += 1;
                }
            }
            if next != cur {
                ns.stage_s = 0.0;
                if next != 0 {
                    self.nema_stats[4] += 1;
                    ns.used = true;
                    ns.hit = true;
                }
            } else {
                ns.stage_s += tau;
            }
            ns.stage = next;
            self.nema[s] = ns;
            if next == 0 {
                continue;
            }
            self.nema_stats[next as usize] += 1;
            self.nema_apply(s, g, next, now);
        }
    }

    /// N2: marks sub-phase `stage` of signal `s`'s green group `g` for tick `now`.
    fn nema_apply(&mut self, s: usize, g: usize, stage: u8, now: u64) {
        let arms = self.nema[s].arms;
        let net = &self.net;
        for (k, &n) in arms[g].iter().enumerate() {
            for ln_no in 0..net.node_lanes[n as usize] {
                let fl = net.lane_of(n, ln_no);
                if fl == NONE {
                    continue;
                }
                for &m in net.movements_of_lane(fl) {
                    let left = matches!(
                        net.movements[m as usize].kind,
                        TurnKind::Left | TurnKind::UTurn
                    );
                    let prot = match stage {
                        1 => left,
                        2 => k == 0,
                        _ => k == 1,
                    };
                    if prot {
                        self.nema_prot[m as usize] = now;
                    }
                }
            }
        }
        // What crosses a protected movement in the same green is closed to whoever can stop.
        for &n in &arms[g] {
            for ln_no in 0..net.node_lanes[n as usize] {
                let fl = net.lane_of(n, ln_no);
                if fl == NONE {
                    continue;
                }
                for &m in net.movements_of_lane(fl) {
                    if self.nema_prot[m as usize] != now {
                        continue;
                    }
                    for &c in net.conflicts_of(m) {
                        let cn = net.lanes[net.movements[c as usize].from_lane as usize].node;
                        if cn == NONE
                            || net.node_control[cn as usize] != Control::Signal
                            || net.node_group[cn as usize] as usize != g
                            || self.nema_prot[c as usize] == now
                        {
                            continue;
                        }
                        self.left_end_shut[c as usize] = now;
                    }
                }
            }
        }
        // Overlaps: a cross-street kerb right whose every crossing in this green is closed
        // (none protected), with room beyond. It is a protected right on red, so only where
        // rights on red are allowed at all (`right_turn_on_red`, CONTRACT 16.6).
        if !self.p.right_turn_on_red {
            return;
        }
        for &n in &arms[1 - g] {
            let nl = net.node_lanes[n as usize];
            if nl == 0 {
                continue;
            }
            let fl = net.lane_of(n, nl - 1);
            if fl == NONE {
                continue;
            }
            for &m in net.movements_of_lane(fl) {
                let mv = &net.movements[m as usize];
                if mv.kind != TurnKind::Right {
                    continue;
                }
                let ok = net.conflicts_of(m).iter().all(|&c| {
                    let cn = net.lanes[net.movements[c as usize].from_lane as usize].node;
                    cn == NONE
                        || net.node_control[cn as usize] != Control::Signal
                        || net.node_group[cn as usize] as usize != g
                        || (self.left_end_shut[c as usize] == now
                            && self.nema_prot[c as usize] != now)
                });
                if ok && self.link_rho(mv.to_lane) <= NEMA_RECV_RHO {
                    self.nema_ovl[m as usize] = now;
                    self.nema_stats[7] += 1;
                }
            }
        }
    }

    /// CONTRACT 25.2 (a): `mov` is closed this tick for a starved left, and vehicle `v`,
    /// `dist` metres before its line, can still stop there (`junction::can_stop`: a standing
    /// one can, unless its front is past the line, 23.27 (g), 23.28: it keeps its right).
    fn left_end_closes(&self, v: &Veh, mov: u32, dist: f32, tau: f32) -> bool {
        self.p.left_green_end
            && self.left_end_shut[mov as usize] == self.ticks
            && junction::can_stop(&self.p, v, dist, tau)
    }

    /// CONTRACT 25.2 (a), head alone (`left_green_end_followers` off): after a protected head
    /// of the lane was granted in this green, the lane's next left is not released on its
    /// yellow if it can still stop (it starts behind a head that itself starts from rest, slower than the
    /// release's reach; one crossed on red on day c seed 1). It waits for the next green.
    fn left_end_closes_release(&self, v: &Veh, mov: u32, dist: f32, tau: f32) -> bool {
        let m = &self.net.movements[mov as usize];
        self.p.left_green_end
            && !self.p.left_green_end_followers
            && matches!(m.kind, TurnKind::Left | TurnKind::UTurn)
            && self.left_end_used[m.from_lane as usize]
            && junction::approach_light(&self.net, &self.sig, m.from_lane) != Some(Light::Green)
            && junction::can_stop(&self.p, v, dist, tau)
    }

    /// S9's audit (bench only, `s9_window`): a lane's head standing at its line refused
    /// because a conflicting movement is held (the grant test's reason 2). One line `S9` per
    /// refusal: the time, junction id, the waiting trip, movement, kind, from lane and node,
    /// its standing time and exit lane; then per conflicting movement with occupants, `|` the movement,
    /// kind, from lane and node, the angle between the two approaches' headings at their
    /// lines (degrees, 0 = the same way), its exit lane, and its holders as `trip:state:speed` (state `box`:
    /// on its box lane or its rear in it; `std`: granted, standing before the box; `app`:
    /// granted, moving before the box), with `own` when only the waiting vehicle's own rear.
    fn s9_print(&self, i: usize, r: &crate::state::Request) {
        let now = self.now().as_secs_f64();
        if now < self.s9_window.0 || now >= self.s9_window.1 {
            return;
        }
        let v = &self.veh[i];
        let net = &self.net;
        let mv = net.movements[r.mov as usize];
        let fl = mv.from_lane as usize;
        let head = self.lists.lane_off[fl] < self.lists.lane_off[fl + 1]
            && self.lists.lane_items[self.lists.lane_off[fl] as usize] as usize == i;
        if !head || v.v >= self.p.standing_speed || r.dist > self.p.stop_zone_m {
            return;
        }
        let heading = |l: u32| net.point_at(l, net.lanes[l as usize].length).1;
        let hw = heading(mv.from_lane);
        let mut o = format!(
            "S9 {now:.0} j {} trip {} mov {} {:?} lane {} node {} stand {:.0} to {}",
            net.junction_ids[mv.junction as usize],
            v.trip.trip.0,
            r.mov,
            mv.kind,
            mv.from_lane,
            net.lanes[fl].node,
            v.stand_s,
            mv.to_lane
        );
        for &c in net.conflicts_of(r.mov) {
            if self.lists.occupants[c as usize] == 0 {
                continue;
            }
            let cm = net.movements[c as usize];
            let mut ang = (heading(cm.from_lane) - hw).to_degrees();
            while ang > 180.0 {
                ang -= 360.0;
            }
            while ang <= -180.0 {
                ang += 360.0;
            }
            o.push_str(&format!(
                " | {} {:?} lane {} node {} ang {:.0} to {}",
                c, cm.kind, cm.from_lane, net.lanes[cm.from_lane as usize].node, ang, cm.to_lane
            ));
            for (j, w) in self.veh.iter().enumerate() {
                if w.phase != Phase::Driving {
                    continue;
                }
                let granted = w.commits[..w.ncommit as usize].contains(&c);
                let in_box = w.lane == cm.lane || w.rear_mov == c;
                if !granted && !in_box {
                    continue;
                }
                let st = if in_box {
                    "box"
                } else if w.v < self.p.standing_speed {
                    "std"
                } else {
                    "app"
                };
                let own = if j == i { ":own" } else { "" };
                o.push_str(&format!(" {}:{st}:{:.1}{own}", w.trip.trip.0, w.v));
            }
        }
        eprintln!("{o}");
    }

    /// Vehicle `i`'s request at its frontier this tick, if any;
    /// `held`: the grants it keeps after this tick's give-back.
    pub(crate) fn request_of(&self, i: usize, held: u8) -> Option<crate::state::Request> {
        let v = &self.veh[i];
        let nx = &self.next[i];
        if v.phase != Phase::Driving
            || nx.req_mov == NONE
            || nx.lc != 0
            || held >= self.p.max_commits.min(crate::state::CLASSIC_COMMITS as u8)
        {
            return None;
        }
        let m = nx.req_mov;
        if self.net.movements[m as usize].from_lane != follow::frontier_lane_at(&self.net, v, held)
        {
            return None;
        }
        // E19 (CONTRACT 23.32 (g)): its changed route not yet handed back.
        if v.flags & flag::EMB_ROUTE_HOLD != 0 {
            return None;
        }
        // E19: behind a leader on its lane that may not ask yet, it does not ask either.
        if held == 0 && self.emb.own_routes && self.own_leader_silent(i) {
            return None;
        }
        // E19: a movement chosen before this tick's plan was applied asks for the old route's
        // node; the vehicle asks again on its new route next tick.
        if self.own_planned(v) {
            let k = v.route_pos as usize + held as usize + 1;
            if k >= v.route_len as usize
                || self.net.edge_to[self.net.movements[m as usize].edge as usize]
                    != self.routes[i][k]
            {
                return None;
            }
        }
        let dist = (nx.req_dist - nx.ds).max(0.0);
        let class = if junction::yield_lifted(&self.net, &self.p, v, m, dist) {
            3
        } else {
            self.mov_class(m)
        };
        let eta = dist / v.v.max(self.p.eta_min_speed);
        let node = self.net.lanes[self.net.movements[m as usize].from_lane as usize].node;
        let key = if self.emb.on && self.emb.regiven[i] {
            // E14: given back held back by the host, it asks again now: after every request
            // of its class at the junction, this once.
            f64::MAX
        } else if self.net.node_control[node as usize] == traffic_contract::Control::AllWayStop
            && !junction::stop_then_yield(&self.net, m)
        {
            // An all-way stop: the order of stopping. (Twain J250, flow pack: a stop where not
            // every approach stops is ranked by its arrival time, as its yielding peers are.)
            v.stop_tick as f64
        } else {
            f64::from(eta)
        };
        Some(crate::state::Request {
            junction: self.net.movements[m as usize].junction,
            class,
            key,
            trip: v.trip.trip.0,
            veh: i as u32,
            mov: m,
            dist,
            eta,
            last: self.emb.on && self.emb_gave_back_twice(i),
            first: self.emb.on && self.emb_gave_back_once(i),
        })
    }

    /// Vehicle `v`'s stopping envelope: `raise(lane, metres)` for each road lane it is
    /// granted into, or in a box leading to (one tick of travel, then its own braking).
    pub(crate) fn envelope(&self, v: &Veh, raise: &impl Fn(usize, f32)) {
        let (net, p, tau) = (&self.net, &self.p, self.tick_s());
        let b = v.trip.vehicle.braking_m_s2.max(1e-4);
        // Insertions come in the next tick after it has moved: one tick at up to its full
        // acceleration, then its braking from that speed (`follow::safe_speed`). The
        // acceleration floored as `follow::drive` floors it (a malformed type's figure, zero,
        // negative or not finite, never shrinks the envelope or makes it NaN).
        let v_up = v.v + self.accel_of(v).max(crate::MIN_ACCEL) * tau;
        let need = 0.5 * (v.v + v_up) * tau + v_up * v_up / (2.0 * b) + p.s_min;
        let lane = &net.lanes[v.lane as usize];
        let mut dist = lane.length - v.s;
        if lane.is_box() {
            let to = net.movements[lane.movement as usize].to_lane as usize;
            raise(to, need - dist);
            dist += net.lanes[to].length;
        }
        for c in 0..v.ncommit as usize {
            if dist >= need {
                break;
            }
            let m = &net.movements[v.commits[c] as usize];
            dist += net.lanes[m.lane as usize].length;
            raise(m.to_lane as usize, need - dist);
            dist += net.lanes[m.to_lane as usize].length;
        }
    }

    /// Grants through a light that is no longer green go back while the vehicle can still
    /// stop at the line: it does not cross on red, and the conflicting green is not blocked
    /// by a grant held from afar.
    /// Grants through a light that is no longer green go back while the vehicle can still
    /// stop at the line: it does not cross on red, and the conflicting green is not blocked
    /// by a grant held from afar. Then each vehicle's request at its new frontier. Both are
    /// decided per vehicle in parallel (its own place and the signals), then applied and
    /// gathered in processing order (the requests are sorted by a total order next).
    /// Diagnostics (off unless `hard_tally_on`; before the motion is committed): each hard
    /// brake of this tick by its cause. Row: `why` (the clamp bit as +8). Column, for the stop
    /// line: 0 refused at its last request, 1 gave a grant back since its last grant, 2 no
    /// grant held, 3 the end of the grants it holds; for the vehicle ahead on its own lane: 0
    /// that vehicle braked hard itself the tick before, 1 it launched within its last 10 m, 2
    /// neither, 3 neither and the follower holds a grant or is in a box; for the others: 0 on
    /// a lane with no grant, 1 on a lane holding a grant, 2 in a box.
    fn tally_hard(&mut self) {
        use crate::state::why;
        if self.hard_prev.len() != self.veh.len() {
            self.hard_prev = vec![false; self.veh.len()];
        }
        self.probe_red();
        for k in 0..self.lists.order.len() {
            let i = self.lists.order[k] as usize;
            let nx = &self.next[i];
            let v = &self.veh[i];
            if nx.hard && v.phase == Phase::InLot {
                let ln = &self.net.lanes[v.lane as usize];
                let exit = ln.lot != NONE && self.net.lot_lanes[ln.lot as usize].exit;
                let clamp = nx.hard_why & 16 != 0;
                let w = nx.hard_why & 7;
                let lead = w == why::LEAD_LANE || w == why::LEAD_LANE_STANDING;
                self.lot_tally
                    [(usize::from(clamp) * 2 + usize::from(lead)) * 2 + usize::from(exit)] += 1;
                let bt = v.trip.vehicle.braking_m_s2.max(1e-4) * self.tick_s();
                let excess = ((v.v - bt).max(0.0) - nx.v) / bt;
                let b = if clamp {
                    4
                } else if excess < 1e-3 {
                    0
                } else if excess < 1e-2 {
                    1
                } else if excess < 0.1 {
                    2
                } else {
                    3
                };
                self.lot_tally[8 + b] += 1;
                if !self.hard_prev[i] {
                    let vb = [0.5, 1.0, 2.0, 3.0].iter().filter(|&&x| v.v >= x).count();
                    self.lot_tally[13 + vb] += 1;
                    if self.lot_samples.len() < 64 {
                        let items = self.lists.lane(v.lane);
                        let pos = self.lists.list_pos[i] as usize;
                        let gap = if pos > 0 && pos < items.len() && items[pos] == i as u32 {
                            let lv = &self.veh[items[pos - 1] as usize];
                            (lv.s - lv.trip.vehicle.length_m - v.s) as f64
                        } else {
                            -1.0
                        };
                        self.lot_samples.push([
                            self.ticks as f64,
                            v.trip.trip.0 as f64,
                            v.lane as f64,
                            ln.length as f64,
                            v.s as f64,
                            v.v as f64,
                            nx.v as f64,
                            (ln.length - v.s - self.p.line_margin_m) as f64,
                            gap,
                            f64::from(u8::from(exit)),
                            ln.v_cap as f64,
                            nx.hard_why as f64,
                            v.trip.vehicle.braking_m_s2 as f64,
                            v.odo,
                        ]);
                    }
                }
            }
            if !nx.hard || v.phase != Phase::Driving {
                continue;
            }
            let w = nx.hard_why & 7;
            let row = w as usize + if nx.hard_why & 16 != 0 { 8 } else { 0 };
            // How much harder than its limit, as a share of one tick's braking at the limit.
            let bt = v.trip.vehicle.braking_m_s2.max(1e-4) * self.tick_s();
            let excess = ((v.v - bt).max(0.0) - nx.v) / bt;
            let b = if nx.hard_why & 16 != 0 {
                4
            } else if excess < 1e-3 {
                0
            } else if excess < 1e-2 {
                1
            } else if excess < 0.1 {
                2
            } else {
                3
            };
            self.hard_tally[64 + b] += 1;
            let pos = self.lists.list_pos[i] as usize;
            let items = self.lists.lane(v.lane);
            let col = if w == why::LEAD_LANE || w == why::LEAD_LANE_STANDING {
                let l = if pos > 0 && pos < items.len() {
                    items[pos - 1] as usize
                } else {
                    i
                };
                let lv = &self.veh[l];
                if l != i && self.hard_prev[l] {
                    0
                } else if l != i && lv.odo < 10.0 {
                    1
                } else if v.ncommit == 0 && !self.net.lanes[v.lane as usize].is_box() {
                    if self.hard_samples.len() < 12 {
                        self.hard_samples.push([
                            self.ticks as f64,
                            v.trip.trip.0 as f64,
                            v.v as f64,
                            nx.v as f64,
                            (lv.s - lv.trip.vehicle.length_m - v.s) as f64,
                            lv.trip.trip.0 as f64,
                            lv.v as f64,
                            self.next[l].v as f64,
                            lv.stand_s as f64,
                            v.trip.vehicle.braking_m_s2 as f64,
                            lv.trip.vehicle.braking_m_s2 as f64,
                            row as f64,
                        ]);
                    }
                    2
                } else {
                    3
                }
            } else if w == why::LINE {
                if v.flags & flag::DENIED != 0 {
                    0
                } else if v.flags & flag::GAVE_BACK != 0 {
                    1
                } else if v.ncommit == 0 {
                    2
                } else {
                    3
                }
            } else if self.net.lanes[v.lane as usize].is_box() {
                2
            } else if v.ncommit > 0 {
                1
            } else {
                0
            };
            self.hard_tally[row * 4 + col] += 1;
        }
        for k in 0..self.lists.order.len() {
            let i = self.lists.order[k] as usize;
            self.hard_prev[i] = self.next[i].hard;
        }
    }

    /// F1 (CONTRACT 24.2; off unless `audit.on`; before the motion is committed): each
    /// vehicle's speed, trip and the cause of the brake planned now; the gain of the free.
    fn audit_before(&mut self) {
        use crate::audit::{cause, ev, JOIN_TICKS};
        use crate::state::why;
        let tau = self.tick_s();
        let now = self.ticks;
        let take = self.emb.on && self.audit.take_frame;
        let flow = self.flow_on();
        for k in 0..self.lists.order.len() {
            let i = self.lists.order[k] as usize;
            let v = &self.veh[i];
            let nx = &self.next[i];
            let a = &mut self.audit;
            let tap = std::mem::replace(&mut a.tap[i], [NONE, 0, 0]);
            let prev = std::mem::replace(&mut a.lead_prev[i], [tap[0], tap[2]]);
            if v.phase != Phase::Driving && v.phase != Phase::InLot {
                a.trip0[i] = u32::MAX;
                continue;
            }
            a.v0[i] = v.v;
            a.trip0[i] = v.trip.trip.0;
            if v.phase == Phase::Driving && tap[1] != 0 && v.flags & flag::EMB_HOST_MOVED == 0 {
                let at = crate::flow_accel(flow, v.trip.vehicle.acceleration_m_s2).max(1e-4) * tau;
                a.count_gain(tap[1] as usize - 1, (nx.v - v.v) / at);
            }
            let w = nx.hard_why & 7;
            let c = if take {
                cause::TAKE
            } else if a.recent(i, ev::PUT, 1, now) {
                cause::PUT
            } else if v.phase == Phase::InLot {
                cause::LOT
            } else if !nx.hard {
                cause::OUTSIDE
            } else if a.recent(i, ev::LANE_CHANGE, 2, now) {
                cause::LC_OWN
            } else if (why::LEAD_LANE..=why::LEAD_BEYOND_STANDING).contains(&w) {
                let l = tap[0] as usize;
                if tap[0] == NONE {
                    cause::FOLLOW
                } else if a.recent(l, ev::PUT, 1, now) {
                    cause::PUT
                } else if a.recent(l, ev::LANE_CHANGE, 2, now) {
                    cause::LC_FRONT
                } else if a.recent(l, ev::JOIN, JOIN_TICKS, now) {
                    cause::JOIN
                } else if a.hard_prev[l] {
                    cause::LEADER_HARD
                } else {
                    cause::FOLLOW
                }
            } else if w == why::LINE {
                let light = junction::approach_light(
                    &self.net,
                    &self.sig,
                    follow::frontier_lane(&self.net, v),
                );
                if v.flags & flag::GAVE_BACK != 0 {
                    cause::GAVE_BACK
                } else if light.is_some_and(|l| l != Light::Green) {
                    cause::LIGHT
                } else if v.flags & flag::DENIED != 0 {
                    cause::REFUSED
                } else {
                    cause::LINE
                }
            } else if w == why::STOP {
                cause::STOP
            } else if w == why::OTHER {
                cause::OTHER
            } else {
                cause::OUTSIDE
            };
            a.cause[i] = c as u8;
            if nx.hard {
                let l = tap[0] as usize;
                let (lt, lv, lnv, gap, lk, lage) = if tap[0] != NONE {
                    let w = &self.veh[l];
                    let gap = f32::from_bits(tap[2]);
                    let age = now.saturating_sub(a.ins_tick[l]).min(1_000_000) as f32;
                    (
                        w.trip.trip.0 as f32,
                        w.v,
                        self.next[l].v,
                        gap,
                        a.ins_kind[l] as f32,
                        age,
                    )
                } else {
                    (-1.0, 0.0, 0.0, -1.0, 0.0, 0.0)
                };
                let light = match junction::approach_light(
                    &self.net,
                    &self.sig,
                    follow::frontier_lane(&self.net, v),
                ) {
                    None => 0.0,
                    Some(Light::Red) => 1.0,
                    Some(Light::Green) => 2.0,
                    Some(Light::Yellow) => 3.0,
                };
                a.pre[i] = [
                    nx.hard_why as f32,
                    v.s,
                    v.lane as f32,
                    v.ncommit as f32,
                    lt,
                    lv,
                    lnv,
                    gap,
                    lk,
                    lage,
                    (v.flags & 0xffff) as f32,
                    light,
                    if prev[0] == NONE {
                        -1.0
                    } else if prev[0] == tap[0] {
                        1.0
                    } else {
                        0.0
                    },
                    f32::from_bits(prev[1]),
                    0.0,
                    0.0,
                    a.where_prev[i][0] as f32,
                    -1.0,
                    -1.0,
                    -1.0,
                    a.ncommit_prev[i] as f32,
                ];
                // F2: where the vehicle it brakes for was at the last tick.
                let wh: f32 = if tap[0] == NONE {
                    -1.0
                } else {
                    let [lp, kp] = a.where_prev[l];
                    a.pre[i][15] = lp as f32;
                    if kp == 0 || lp == NONE {
                        6.0
                    } else if kp == 2 {
                        5.0
                    } else if lp == a.where_prev[i][0] {
                        1.0
                    } else if lp == v.lane {
                        2.0
                    } else if self.net.lanes[lp as usize].is_box() {
                        let m = self.net.lanes[lp as usize].movement;
                        let to = self.net.movements[m as usize].to_lane;
                        let from = self.net.movements[m as usize].from_lane;
                        // The braking vehicle's lane, or the exit of the box it is in.
                        let mine = &self.net.lanes[v.lane as usize];
                        let (my_exit, my_from) = if mine.is_box() {
                            let mm = &self.net.movements[mine.movement as usize];
                            (mm.to_lane, mm.from_lane)
                        } else {
                            (NONE, NONE)
                        };
                        if m != mine.movement && (from == my_from || from == a.where_prev[i][0]) {
                            7.0
                        } else if to == v.lane || to == my_exit {
                            3.0
                        } else {
                            4.0
                        }
                    } else {
                        0.0
                    }
                };
                a.pre[i][14] = wh;
                // F2 step 3B: where the vehicle braked for is now, against this one's path.
                if tap[0] != NONE {
                    let ll = self.veh[l].lane;
                    a.pre[i][17] = ll as f32;
                    let net = &self.net;
                    let mut pos = -1.0f32;
                    let mut k = 0.0f32;
                    let mut on = |lane: u32, k: &mut f32| {
                        if pos < 0.0 && lane == ll {
                            pos = *k;
                        }
                        *k += 1.0;
                    };
                    on(v.lane, &mut k);
                    let cur = &net.lanes[v.lane as usize];
                    if cur.is_box() {
                        on(net.movements[cur.movement as usize].to_lane, &mut k);
                    }
                    for c in 0..v.ncommit as usize {
                        let m = &net.movements[v.commits[c] as usize];
                        on(m.lane, &mut k);
                        on(m.to_lane, &mut k);
                    }
                    a.pre[i][18] = pos;
                    let ln = &net.lanes[ll as usize];
                    if ln.is_box() {
                        a.pre[i][19] = net.movements[ln.movement as usize].from_lane as f32;
                    }
                }
            } else {
                a.pre[i] = [0.0; crate::audit::PRE_N];
            }
        }
        // F2: each vehicle's lane and phase now, read as the last tick's at the next one.
        for k in 0..self.lists.order.len() {
            let i = self.lists.order[k] as usize;
            let v = &self.veh[i];
            self.audit.where_prev[i] = match v.phase {
                Phase::Driving => [v.lane, 1],
                Phase::InLot => [v.lane, 2],
                _ => [NONE, 0],
            };
            self.audit.ncommit_prev[i] = v.ncommit;
        }
    }

    /// F1 (after the motion, the lane changes and the launches): each vehicle that dropped
    /// more than its own braking allows over the tick, by the cause planned before it.
    fn audit_after(&mut self) {
        let tau = self.tick_s();
        for k in 0..self.lists.order.len() {
            let i = self.lists.order[k] as usize;
            let v = &self.veh[i];
            let a = &mut self.audit;
            if a.trip0[i] != v.trip.trip.0 || (v.phase != Phase::Driving && v.phase != Phase::InLot)
            {
                a.hard_prev[i] = false;
                continue;
            }
            a.ticks_seen += 1;
            let bt = v.trip.vehicle.braking_m_s2.max(1e-4) * tau;
            let drop = a.v0[i] - v.v;
            let over = drop > bt + (1e-3 * bt).max(1e-5);
            a.hard_prev[i] = over;
            if over {
                let c = a.cause[i] as usize;
                a.count_drop(c, drop / bt);
                if a.drops[c] as usize <= crate::audit::SAMPLES_PER_CAUSE {
                    let mut x = [0.0f64; 6 + crate::audit::PRE_N];
                    x[..6].copy_from_slice(&[
                        self.ticks as f64,
                        v.trip.trip.0 as f64,
                        c as f64,
                        a.v0[i] as f64,
                        v.v as f64,
                        bt as f64,
                    ]);
                    for (y, &p) in x[6..].iter_mut().zip(&a.pre[i]) {
                        *y = p as f64;
                    }
                    a.samples.push(x);
                }
            }
        }
    }

    /// Diagnostics: the red-crossing probe (see `Core::red_probe`).
    fn probe_red(&mut self) {
        let tau = self.tick_s();
        if self.red_probe.len() != self.veh.len() {
            self.red_probe = vec![None; self.veh.len()];
        }
        for k in 0..self.lists.order.len() {
            let i = self.lists.order[k] as usize;
            let v = &self.veh[i];
            if v.phase != Phase::Driving || v.ncommit == 0 {
                self.red_probe[i] = None;
                continue;
            }
            if self.red_probe[i].is_some() {
                continue;
            }
            let lane = &self.net.lanes[v.lane as usize];
            let mut dist = lane.length - v.s;
            if lane.is_box() {
                let to = self.net.movements[lane.movement as usize].to_lane;
                dist += self.net.lanes[to as usize].length;
            }
            for c in 0..v.ncommit as usize {
                let m = v.commits[c];
                let mv = &self.net.movements[m as usize];
                if c > 0 {
                    let prev = &self.net.movements[v.commits[c - 1] as usize];
                    dist += self.net.lanes[prev.lane as usize].length
                        + self.net.lanes[prev.to_lane as usize].length;
                }
                let light = junction::approach_light(&self.net, &self.sig, mv.from_lane);
                let code = match light {
                    Some(Light::Yellow) => 1,
                    Some(Light::Red) => 2,
                    _ => 0,
                };
                if code > 0 {
                    let node = self.net.lanes[mv.from_lane as usize].node as usize;
                    let sg = self.net.junctions[mv.junction as usize].signal as usize;
                    let since = self.sig[sg].since_presence_s[self.net.node_group[node] as usize];
                    self.red_probe[i] = Some((
                        self.ticks,
                        c as u8,
                        code,
                        v.v,
                        dist,
                        junction::can_stop(&self.p, v, dist, tau),
                        v.stand_s,
                        since,
                    ));
                    break;
                }
            }
        }
    }

    fn give_back_and_ask(&mut self) {
        let tau = self.tick_s();
        let n = self.lists.order.len();
        let per = self.p.chunk.max(1);
        {
            let cut = SyncPtr::new(&mut self.gb_cut);
            let req = SyncPtr::new(&mut self.req_out);
            let c: &Core = self;
            let order = &c.lists.order;
            c.pool.run(n.div_ceil(per), &|ch, _w| {
                for &i in &order[ch * per..(ch * per + per).min(n)] {
                    let i = i as usize;
                    let k = c.give_back_from(i, tau);
                    let held = if k == u8::MAX { c.veh[i].ncommit } else { k };
                    // SAFETY: each slot appears once in `order`.
                    unsafe {
                        *cut.get(i) = k;
                        *req.get(i) = c.request_of(i, held);
                    }
                }
            });
        }
        for k in 0..n {
            let i = self.lists.order[k] as usize;
            let cut = self.gb_cut[i];
            if cut != u8::MAX {
                self.note_stop_factor(i, cut as usize);
                self.count_release_given_back(i, cut as usize);
                self.give_back_commits(i, cut as usize);
                self.stats.grants_given_back += 1;
            } else if self.veh[i].ncommit > 0 {
                self.note_kept_unable(i, tau);
            }
            if let Some(r) = self.req_out[i] {
                if self.reqs.len() < self.reqs.capacity() {
                    self.reqs.push(r);
                }
            }
        }
        self.give_back_behind_heads(tau);
    }

    /// After a tick's signal update in which a green ended: a vehicle holding a chain (more
    /// than one grant) gives back now what the new lights no longer allow, by the rule of
    /// `give_back_from`, before it moves on those grants in the next tick. Without it a vehicle
    /// that could still stop before the first line of a chain moved one tick on grants made
    /// under green, entered the first box and then entered the second on red (S6, cause D).
    /// A single grant is left to the next tick, as before: its stale tick ends on yellow at
    /// worst, and giving it back here too cost about 5 % of the day (n8).
    fn give_back_after_lights(&mut self) {
        let tau = self.tick_s();
        let n = self.lists.order.len();
        let per = self.p.chunk.max(1);
        {
            let cut = SyncPtr::new(&mut self.gb_cut);
            let c: &Core = self;
            let order = &c.lists.order;
            c.pool.run(n.div_ceil(per), &|ch, _w| {
                for &i in &order[ch * per..(ch * per + per).min(n)] {
                    let k = if c.veh[i as usize].ncommit > 1 {
                        c.give_back_from(i as usize, tau)
                    } else {
                        u8::MAX
                    };
                    // SAFETY: each slot appears once in `order`.
                    unsafe { *cut.get(i as usize) = k };
                }
            });
        }
        for k in 0..n {
            let i = self.lists.order[k] as usize;
            let cut = self.gb_cut[i];
            if cut != u8::MAX {
                self.note_stop_factor(i, cut as usize);
                self.give_back_commits(i, cut as usize);
                self.stats.grants_given_back += 1;
            }
        }
        self.give_back_behind_heads(tau);
    }

    /// Metres from vehicle `i`'s front to the line of its `c`-th held movement, as
    /// [`Core::give_back_from`] measures it.
    pub(crate) fn line_dist_of_commit(&self, i: usize, c: usize) -> f32 {
        let v = &self.veh[i];
        let lane = &self.net.lanes[v.lane as usize];
        let mut dist = lane.length - v.s;
        if lane.is_box() {
            let to = self.net.movements[lane.movement as usize].to_lane;
            dist += self.net.lanes[to as usize].length;
        }
        for k in 1..=c.min((v.ncommit as usize).saturating_sub(1)) {
            let prev = &self.net.movements[v.commits[k - 1] as usize];
            dist += self.net.lanes[prev.lane as usize].length
                + self.net.lanes[prev.to_lane as usize].length;
        }
        dist
    }

    /// CONTRACT 16.7 (b): before vehicle `i` gives back its grants from its `cut`-th, the
    /// braking its stop at that line needs, counted when it is more than its type's.
    fn note_stop_factor(&mut self, i: usize, cut: usize) {
        let f = junction::stop_factor(&self.p, &self.veh[i], self.line_dist_of_commit(i, cut));
        if f > 1.0 {
            self.s13_stops[0] += 1;
            if f > 1.1 {
                self.s13_stops[1] += 1;
            }
            if f.is_finite() {
                self.s13_max_factor = self.s13_max_factor.max(f);
            }
        }
    }

    /// CONTRACT 16.7 (c): vehicle `i` keeps a grant at a yellow it can neither stop for within
    /// the bound nor be over before the red: counted once per vehicle and movement, by name.
    fn note_kept_unable(&mut self, i: usize, tau: f32) {
        let v = self.veh[i];
        if v.phase != Phase::Driving || v.v < self.p.standing_speed {
            return;
        }
        for c in 0..v.ncommit as usize {
            let m = v.commits[c];
            let from = self.net.movements[m as usize].from_lane;
            if junction::approach_light(&self.net, &self.sig, from) != Some(Light::Yellow) {
                continue;
            }
            // A released left head keeps its grant through the yellow by the release (25.x), not
            // by (c): as `junction::must_give_back`. A non-head (`RELEASED_BEHIND`) is subject to
            // the yellow reach test and counted under (c) if it can neither stop nor clear before red.
            if v.flags & flag::RELEASED != 0
                && v.flags & flag::RELEASED_BEHIND == 0
                && (from == v.lane
                    || (!junction::stands_clear(&self.net, &self.p, &v, from)
                        && matches!(
                            self.net.movements[m as usize].kind,
                            TurnKind::Left | TurnKind::UTurn
                        )))
            {
                continue;
            }
            let node = self.net.lanes[from as usize].node as usize;
            let sg = self.net.junctions[self.net.movements[m as usize].junction as usize].signal;
            let left = self.sig[sg as usize].timers[self.net.node_group[node] as usize]
                - self.lights_age_s;
            let dist = self.line_dist_of_commit(i, c);
            if junction::kept_unable(&self.net, &self.p, &v, m, dist, left, tau, self.flow_on())
                && self.s13_seen[i] != (v.trip.trip.0, m)
            {
                self.s13_seen[i] = (v.trip.trip.0, m);
                self.s13_kept += 1;
                if self.s13_samples.len() < self.s13_samples.capacity() {
                    self.s13_samples.push([
                        self.ticks as f32,
                        v.trip.trip.0 as f32,
                        m as f32,
                        dist,
                        v.v,
                        junction::stop_factor(&self.p, &v, dist),
                    ]);
                }
            }
            return;
        }
    }

    /// Vehicle `i` gives back its grants from its `cut`-th on.
    pub(crate) fn give_back_commits(&mut self, i: usize, cut: usize) {
        let v = self.veh[i];
        for c in cut..v.ncommit as usize {
            let m = v.commits[c];
            let to = self.net.movements[m as usize].to_lane;
            self.push_grant(v.trip.trip.0, grant_kind::BACK, m);
            self.release_mov(m);
            let r = &mut self.lists.reserved[to as usize];
            *r = (*r - junction::promise_m(&self.p, &v)).max(0.0);
            self.veh[i].commits[c] = NONE;
        }
        self.veh[i].ncommit = cut as u8;
        self.veh[i].flags |= flag::GAVE_BACK;
        if cut == 0 {
            self.veh[i].flags &=
                !(flag::EDIT_GRANT | flag::RELEASED | flag::RELEASED_BEHIND | flag::RTOR_GRANT);
        }
    }

    /// CONTRACT 19.11: the joins of this tick (`flag::JOINED`), in processing order, each
    /// with [`Self::give_back_behind_join`]. After the lists are rebuilt, before the grants;
    /// through the grants a join counts as a head bound for its lane's junction (19.5's
    /// [`Self::ungranted_ahead`]: its `frontier` is not known before housekeeping).
    fn give_back_behind_joins(&mut self) {
        for k in 0..self.lists.order.len() {
            let i = self.lists.order[k] as usize;
            if self.veh[i].flags & flag::JOINED != 0 {
                let n = u64::from(self.give_back_behind_join(i));
                if self.veh[i].flags & flag::LC_JOINED != 0 {
                    self.lc_give_backs += n;
                } else {
                    self.join_give_backs += n;
                }
            }
        }
    }

    /// CONTRACT 19.11's count: whether a join of this tick stands ahead of `i` on `lane`.
    fn joined_ahead(&self, i: usize, lane: u32) -> bool {
        let v = &self.veh[i];
        self.lists.lane(lane).iter().any(|&x| {
            let xv = &self.veh[x as usize];
            x as usize != i
                && xv.lane == lane
                && xv.flags & flag::JOINED != 0
                && (v.lane != lane || crate::state::front_first(xv, v) == std::cmp::Ordering::Less)
        })
    }

    /// CONTRACT 19.11: after the grants, the joins of this tick are ordinary vehicles.
    fn clear_joined(&mut self) {
        for k in 0..self.lists.order.len() {
            let i = self.lists.order[k] as usize;
            self.veh[i].flags &= !(flag::JOINED | flag::LC_JOINED);
        }
        self.joins_pending = 0;
    }

    /// CONTRACT 19.11 (full mode: a join from a lot or a kerb) and E7 (embedded mode: a put):
    /// a vehicle behind `i` on its road lane, in the lane's order (18.21), holding a grant at
    /// the lane's junction is no longer the head: if it can still stop before its line it
    /// gives its grants and their promised room back at once, and asks again behind the head.
    /// The lists must hold `i`. Returns how many vehicles gave back.
    pub(crate) fn give_back_behind_join(&mut self, i: usize) -> u32 {
        let pv = self.veh[i];
        let lane = pv.lane;
        if pv.phase != Phase::Driving || lane == NONE || self.net.lanes[lane as usize].is_box() {
            return 0;
        }
        let length = self.net.lanes[lane as usize].length;
        let tau = self.tick_s();
        let mut n = 0;
        for q in 0..self.lists.lane(lane).len() {
            let j = self.lists.lane(lane)[q] as usize;
            let w = self.veh[j];
            if j == i
                || w.lane != lane
                || w.phase != Phase::Driving
                || w.ncommit == 0
                || crate::state::front_first(&w, &pv) != std::cmp::Ordering::Greater
                || self.net.movements[w.commits[0] as usize].from_lane != lane
            {
                continue;
            }
            if !junction::can_stop(&self.p, &w, length - w.s, tau) {
                // A measure: the holder keeps its grant behind the new head.
                self.join_kept += 1;
                continue;
            }
            self.give_back_commits(j, 0);
            n += 1;
        }
        if self.p.lane_change_give_back {
            n += self.give_back_upstream(i, lane, tau);
        }
        n
    }

    /// K20 (19.11 completed): a vehicle not yet on `lane` (before it, or in the box onto it)
    /// that already holds a grant for a movement out of `lane` is behind the join `i` too: if
    /// it can still stop before that movement's line, and can stand in `lane`, it gives that
    /// grant and those after it back. In processing order. Returns how many gave back.
    ///
    /// CONTRACT 23.29 (c): only the vehicles that can hold such a grant are looked at (see
    /// [`Self::holders_upstream`]), not every vehicle of the city; all of them if that look
    /// does not fit its fixed room.
    fn give_back_upstream(&mut self, i: usize, lane: u32, tau: f32) -> u32 {
        let mut cands = std::mem::take(&mut self.up_cands);
        let mut n = 0;
        if self.holders_upstream(i, lane, &mut cands) {
            for &j in &cands {
                n += self.give_back_upstream_one(i, j as usize, lane, tau);
            }
        } else {
            self.up_full_scans += 1;
            for k in 0..self.lists.order.len() {
                let j = self.lists.order[k] as usize;
                n += self.give_back_upstream_one(i, j, lane, tau);
            }
        }
        self.up_cands = cands;
        n
    }

    /// The vehicles that can hold a grant for a movement out of `lane`, in processing order
    /// (trip id, then slot), into `out`. A grant out of `lane` held as a vehicle's `c`-th
    /// (`c < MAX_COMMITS`) follows `c` held grants into `lane`'s node, each counted in
    /// `Lists::occupants`; its first is out of the lane the vehicle is on (or one beside it),
    /// or out of the lane its box leads to. So the holder is on a lane of `lane`'s node, or
    /// of a node upstream by held movements (at most `MAX_COMMITS - 1`), or in the box of a
    /// held or occupied movement into one of those. Every lane of each such node is taken (a
    /// grant may be held from a lane beside the one driven). Of those, only the vehicles
    /// other than `i`, driving, off `lane` and holding a grant out of it are kept. `false` if
    /// `lane` has no node or the nodes or vehicles do not fit their fixed room: then every
    /// vehicle must be looked at.
    fn holders_upstream(&mut self, i: usize, lane: u32, out: &mut Vec<u32>) -> bool {
        out.clear();
        let mut nodes = std::mem::take(&mut self.up_nodes);
        nodes.clear();
        let ok = self.holders_upstream_into(lane, &mut nodes, out);
        self.up_nodes = nodes;
        if !ok {
            return false;
        }
        let (veh, net) = (&self.veh, &self.net);
        out.retain(|&x| {
            let w = &veh[x as usize];
            x as usize != i
                && w.phase == Phase::Driving
                && w.lane != lane
                && w.commits[..w.ncommit as usize]
                    .iter()
                    .any(|&m| net.movements[m as usize].from_lane == lane)
        });
        out.sort_unstable_by_key(|&x| (veh[x as usize].trip.trip.0, x));
        out.dedup();
        true
    }

    fn holders_upstream_into(&self, lane: u32, nodes: &mut Vec<u32>, out: &mut Vec<u32>) -> bool {
        let net = &self.net;
        let node0 = net.lanes[lane as usize].node;
        if node0 == NONE || nodes.capacity() == 0 {
            return false;
        }
        nodes.push(node0);
        let mut lo = 0;
        let most = net.commit_budget();
        for depth in 0..most {
            let hi = nodes.len();
            for k in lo..hi {
                let node = nodes[k];
                for q in 0..net.node_lanes[node as usize] {
                    let l = net.lane_of(node, q);
                    // On `lane` itself a vehicle is not upstream of the join.
                    if l != lane && !push_listed(out, self.lists.lane(l)) {
                        return false;
                    }
                    for &m in net.movements_into(l) {
                        if self.lists.occupants[m as usize] == 0 {
                            continue;
                        }
                        let mv = &net.movements[m as usize];
                        if !push_listed(out, self.lists.lane(mv.lane)) {
                            return false;
                        }
                        if depth + 1 < most {
                            let from = net.lanes[mv.from_lane as usize].node;
                            if from == NONE {
                                return false;
                            }
                            if !nodes.contains(&from) {
                                if nodes.len() == nodes.capacity() {
                                    return false;
                                }
                                nodes.push(from);
                            }
                        }
                    }
                }
            }
            lo = hi;
        }
        true
    }

    /// One vehicle `j` of [`Self::give_back_upstream`]: 1 if it gave back.
    fn give_back_upstream_one(&mut self, i: usize, j: usize, lane: u32, tau: f32) -> u32 {
        let w = self.veh[j];
        if j == i || w.phase != Phase::Driving || w.ncommit == 0 || w.lane == lane {
            return 0;
        }
        let Some(c) = (0..w.ncommit as usize)
            .find(|&c| self.net.movements[w.commits[c] as usize].from_lane == lane)
        else {
            return 0;
        };
        // Metres from its front to the line of `commits[c]` (as `give_back_from`).
        let wl = &self.net.lanes[w.lane as usize];
        let mut dist = wl.length - w.s;
        if wl.is_box() {
            dist +=
                self.net.lanes[self.net.movements[wl.movement as usize].to_lane as usize].length;
        }
        for x in 1..=c {
            let prev = &self.net.movements[w.commits[x - 1] as usize];
            dist += self.net.lanes[prev.lane as usize].length
                + self.net.lanes[prev.to_lane as usize].length;
        }
        if !junction::can_stop(&self.p, &w, dist, tau)
            || !junction::stands_clear(&self.net, &self.p, &w, lane)
        {
            self.join_kept += 1;
            return 0;
        }
        self.give_back_commits(j, c);
        1
    }

    /// CONTRACT 19.7: a vehicle on a road lane that gave back its grant at the lane's junction
    /// this tick takes back with it the grants of the vehicles behind it on that lane for the
    /// same junction (those that can still stop before its line); they ask again behind it.
    /// In processing order, after the give-backs of the tick.
    fn give_back_behind_heads(&mut self, tau: f32) {
        for k in 0..self.lists.order.len() {
            let h = self.lists.order[k] as usize;
            if self.gb_cut[h] != 0 {
                continue;
            }
            let hv = self.veh[h];
            if hv.phase != Phase::Driving
                || hv.lane == NONE
                || self.net.lanes[hv.lane as usize].is_box()
            {
                continue;
            }
            let lane = hv.lane;
            let length = self.net.lanes[lane as usize].length;
            for q in 0..self.lists.lane(lane).len() {
                let j = self.lists.lane(lane)[q] as usize;
                let w = self.veh[j];
                if j == h
                    || w.lane != lane
                    || w.phase != Phase::Driving
                    // Behind it in the lane's order (18.21: at one offset, the first given
                    // ahead).
                    || crate::state::front_first(&w, &hv) != std::cmp::Ordering::Greater
                    || w.ncommit == 0
                    || self.net.movements[w.commits[0] as usize].from_lane != lane
                    || !junction::can_stop(&self.p, &w, length - w.s, tau)
                {
                    continue;
                }
                self.give_back_commits(j, 0);
                self.behind_give_backs += 1;
            }
        }
    }

    /// The first held grant vehicle `i` must give back (`u8::MAX`: none).
    pub(crate) fn give_back_from(&self, i: usize, tau: f32) -> u8 {
        let v = &self.veh[i];
        if v.phase != Phase::Driving || v.ncommit == 0 {
            return u8::MAX;
        }
        // Metres from its front to the stop line before each held movement.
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
            let cgt_keep = self.cgt_keeps(m);
            if (!cgt_keep
                && junction::must_give_back(
                    &self.net,
                    &self.sig,
                    &self.sig_hold,
                    &self.p,
                    v,
                    m,
                    dist,
                    tau,
                    self.lights_age_s,
                    self.flow_on(),
                ))
                || self.left_end_closes(v, m, dist, tau)
            {
                // Not alone a grant out of a lane too short to stand in clear of the box: with
                // the one before it if that can still be given back; else alone if the vehicle
                // stops at the line with its rear clear of the box behind; else kept.
                let from = self.net.movements[m as usize].from_lane;
                let clear = junction::stops_clear(&self.net, &self.p, v, from);
                // Already past the line into such a lane (in the box before it, or on it with
                // its rear still in that box): kept if stopping would leave its rear in the box.
                if c == 0 && !clear && (lane.is_box() || v.rear_mov != NONE) {
                    continue;
                }
                if c > 0 && !junction::stands_clear(&self.net, &self.p, v, from) {
                    let prev = &self.net.movements[v.commits[c - 1] as usize];
                    let d_prev = dist
                        - self.net.lanes[prev.lane as usize].length
                        - self.net.lanes[from as usize].length;
                    if junction::can_stop(&self.p, v, d_prev, tau) {
                        return (c - 1) as u8;
                    }
                    if !clear {
                        continue;
                    }
                }
                return c as u8;
            }
        }
        u8::MAX
    }

    // ------------------------------------------------------------------------------------
    // Signals and route costs
    // ------------------------------------------------------------------------------------

    /// Returns whether a group's green ended.
    fn update_signals(&mut self) -> bool {
        let tau = self.tick_s();
        let ended = self.update_signal_lights();
        self.planner_refresh(tau);
        ended
    }

    /// The controllers' update of every signal (the full mode), or of the signals of its own
    /// (the embedded mode, CONTRACT 23.31); whether a green ended.
    fn update_signal_lights(&mut self) -> bool {
        use traffic_contract::RequestFlags;
        let tau = self.tick_s();
        if self.p.chain_hold_max_s > 0.0 {
            self.mark_chain_clearing(tau);
        }
        let mut ended = false;
        let p1_on = self.flow_on() && (self.p.signal_coupling || self.p.right_turn_on_red);
        if p1_on {
            // Speed C: each signal's pressure reads the lists, the vehicles, the routes and its
            // own light; the loop below writes only signal states (each its own), tallies and
            // the chain holds, so all are gathered first, in parallel, with the same values.
            const PER: usize = 8;
            let ns = self.sig.len();
            let out = SyncPtr::new(&mut self.sig_press);
            let this = &*self;
            this.pool.run(ns.div_ceil(PER), &|c, _w| {
                for s in c * PER..(c * PER + PER).min(ns) {
                    if this.emb.on && !this.emb.own[s] {
                        continue;
                    }
                    // SAFETY: chunk `c` alone writes entries c*PER .. c*PER+PER.
                    unsafe { *out.get(s) = this.signal_pressure_and_box(s) };
                }
            });
        }
        for s in 0..self.sig.len() {
            if self.emb.on && !self.emb.own[s] {
                continue;
            }
            let mut q = [0u16; 4];
            for (k, qk) in q.iter_mut().enumerate() {
                let l = s * 4 + k;
                for &n in &self.sig_nodes
                    [self.sig_nodes_off[l] as usize..self.sig_nodes_off[l + 1] as usize]
                {
                    *qk = qk.saturating_add(self.lists.node_standing[n as usize]);
                    // v1.0 J67 (flow pack): and those standing further back on the same road,
                    // before a plain seam: a queue the green serves (demand, and presence below).
                    if p1_on && k < 2 {
                        for no in 0..self.net.node_lanes[n as usize] {
                            let fl = self.net.lane_of(n, no);
                            if fl != NONE {
                                let up = self.seam_queue(fl);
                                *qk = qk.saturating_add(up.standing as u16);
                            }
                        }
                    }
                }
            }
            let (pressure, box_empty) = if p1_on {
                self.sig_press[s]
            } else {
                ([0.0; 2], false)
            };
            // v1.0 (flow pack): a red group's demand holds while someone is there for it. The
            // vehicle that made it may have turned right on red since: its green would be empty.
            // Who asks calls again on every tick (`call_signal`).
            if p1_on {
                for (g, &queue) in q[..2].iter().enumerate() {
                    if self.sig[s].lights[g] != Light::Green
                        && self.sig[s].latched[g].has(RequestFlags::DEMAND)
                        && queue == 0
                        && !self.sig_req[s][g].has(RequestFlags::DEMAND)
                        && !self.approached(s, g)
                    {
                        self.sig[s].latched[g].0 &= !RequestFlags::DEMAND;
                    }
                }
            }
            // S10 (`gap_queue`): a standing queue the green can serve is presence; under P1,
            // do not fake presence for a group whose downstream is completely spillback-blocked.
            let mut presence = self.sig_presence[s];
            if self.p.gap_queue != 0 {
                for (g, pg) in presence.iter_mut().enumerate() {
                    if !*pg
                        && self.sig[s].lights[g] == Light::Green
                        && (!p1_on || pressure[g] > 0.0)
                    {
                        *pg = if self.p.gap_queue == 1 {
                            q[g] > 0
                        } else {
                            self.queue_served(s, g)
                        };
                    }
                }
            }
            let input = SignalInputs {
                dt_s: tau,
                requests: self.sig_req[s],
                end_now: self.sig_end[s],
                box_hold: self.sig_hold[s],
                presence,
                queue: [q[0], q[1]],
                feed: [q[2], q[3]],
                recorded_green_s: self.net.signal_green_s[s],
                recorded_yellow_s: self.net.signal_yellow_s[s],
                pressure,
                pressure_valid: p1_on,
                box_empty,
            };
            let was = self.sig[s].lights;
            let before = self.sig[s];
            self.rules.signals.update(&mut self.sig[s], &input);
            if self.coupled_partner(s).is_some() {
                self.couple(s, &before, &input);
            }
            if self.p.chain_hold_max_s > 0.0 {
                self.hold_chain_clear(s, &before, &input);
            }
            ended |=
                (0..2).any(|g| was[g] == Light::Green && self.sig[s].lights[g] != Light::Green);
            // S10's bench measures: greens ended, their length, at the maximum; red seconds.
            for g in 0..2 {
                let now_l = self.sig[s].lights[g];
                if was[g] == Light::Green && now_l != Light::Green {
                    let len = before.in_phase_s + tau;
                    self.sig_tally[0] += 1.0;
                    self.sig_tally[1] += f64::from(len);
                    if len >= self.sig_tally_max_s - 0.5 * tau {
                        self.sig_tally[2] += 1.0;
                    }
                    if self.watch_on(s) {
                        self.watch_cur[g][3] = len;
                    }
                }
                if now_l == Light::Red {
                    self.sig_tally[3] += f64::from(tau);
                }
                if was[g] != Light::Green && now_l == Light::Green && self.watch_on(s) {
                    self.watch_green_start(g);
                }
            }
            self.sig_req[s] = Default::default();
            self.sig_end[s] = [false; 2];
            self.sig_presence[s] = [false; 2];
        }
        ended
    }

    /// Computes convex capacity-aware dischargeable pressure per signal group (with
    /// work-conservation spillback gate when downstream physical free slots == 0) and whether
    /// the junction box has zero vehicles or active grants inside it (`box_empty`).
    /// Zero allocations, deterministic.
    fn signal_pressure_and_box(&self, s: usize) -> ([f32; 2], bool) {
        const SLOT_M: f32 = 8.3;
        const APPROACH_M: f32 = SIGNAL_APPROACH_M;
        const K_WIN_SAT: f32 = 4.0;
        let ji = self.net.signals[s] as usize;
        let jc = self.net.junctions[ji];
        let mut box_empty = true;
        for m in jc.mov_off..jc.mov_off + jc.mov_len {
            if self.lists.occupants[m as usize] > 0 {
                box_empty = false;
                break;
            }
        }
        let u = |r: f32| r + 2.0 * r * r * r;
        let mut pressure = [0.0f32; 2];
        for (g, pg) in pressure.iter_mut().enumerate() {
            let l = s * 4 + g;
            let nodes =
                &self.sig_nodes[self.sig_nodes_off[l] as usize..self.sig_nodes_off[l + 1] as usize];
            let mut group_lanes = 0u32;
            for &n in nodes {
                let ni = n as usize;
                let nlanes = self.net.node_lanes[ni];
                if nlanes == 0 {
                    continue;
                }
                group_lanes += u32::from(nlanes);
                // v1.0 J67: a short approach fed through plain seams is measured over the same
                // stretch of road as a long one (`seam_queue`).
                let (mut road_m, mut on_road) = (
                    self.net.node_length[ni] * nlanes as f32,
                    u32::from(self.lists.node_vehicles[ni]),
                );
                for k in 0..nlanes {
                    let fl = self.net.lane_of(n, k);
                    if fl != NONE {
                        let up = self.seam_queue(fl);
                        road_m += up.length_m;
                        on_road += up.standing + up.moving;
                    }
                }
                let cap_i = (road_m / SLOT_M).max(4.0);
                let rho_i = (on_road as f32 / cap_i).clamp(0.0, 1.0);
                let ui = u(rho_i);
                for k in 0..nlanes {
                    let fl = self.net.lane_of(n, k);
                    if fl == NONE {
                        continue;
                    }
                    let fl_len = self.net.lanes[fl as usize].length;
                    let items = self.lists.lane(fl);
                    let mut head_slot = NONE;
                    // Lanes from the head's own to `fl`.
                    let mut head_hops = 0usize;
                    let mut q_stop = 0u32;
                    let mut q_approach = 0u32;
                    for &slot in items {
                        let v = &self.veh[slot as usize];
                        if v.phase != Phase::Driving || v.lane != fl {
                            continue;
                        }
                        if head_slot == NONE {
                            head_slot = slot;
                        }
                        if v.v < self.p.standing_speed {
                            q_stop += 1;
                        } else if fl_len - v.s <= APPROACH_M {
                            q_approach += 1;
                        }
                    }
                    // For a short approach link (< 25 m), the real queue sits on the upstream
                    // feeder lane(s) waiting to chain across it; include their demand so short-link
                    // corridors are not starved by long cross streets. v1.0 J67: before a plain
                    // seam the road goes on as one, for as far back as a long link is looked at.
                    if self.net.seam_into[fl as usize] != NONE {
                        let up = self.seam_queue(fl);
                        q_stop += up.standing;
                        q_approach += up.moving;
                        if head_slot == NONE {
                            (head_slot, head_hops) = (up.head, up.head_hops);
                        }
                    } else if fl_len < 25.0 {
                        for &in_m in self.net.movements_into(fl) {
                            let ul = self.net.movements[in_m as usize].from_lane;
                            let uln = &self.net.lanes[ul as usize];
                            if uln.is_box() {
                                continue;
                            }
                            for &slot in self.lists.lane(ul) {
                                let v = &self.veh[slot as usize];
                                if v.phase != Phase::Driving || v.lane != ul {
                                    continue;
                                }
                                if head_slot == NONE {
                                    (head_slot, head_hops) = (slot, 1);
                                }
                                if v.v < self.p.standing_speed {
                                    q_stop += 1;
                                } else if uln.length - v.s <= APPROACH_M {
                                    q_approach += 1;
                                }
                            }
                        }
                    }
                    if head_slot == NONE || (q_stop == 0 && q_approach == 0) {
                        continue;
                    }
                    let hi = head_slot as usize;
                    let head = &self.veh[hi];
                    let rlen = head.route_len as usize;
                    let rpos = head.route_pos as usize + head_hops;
                    // Find head's outgoing movement out of `fl`.
                    let mov = if head.ncommit > 0 {
                        (0..head.ncommit as usize)
                            .map(|c| head.commits[c])
                            .find(|&m| self.net.movements[m as usize].from_lane == fl)
                            .unwrap_or(NONE)
                    } else if rpos + 1 < rlen {
                        follow::choose_movement_to(
                            &self.net,
                            &self.p,
                            head,
                            fl,
                            &self.routes[hi][..rlen],
                            rpos + 1,
                        )
                    } else {
                        NONE
                    };
                    if mov == NONE {
                        continue;
                    }
                    // Walk across up to 2 short links (< 25 m) so active discharge across a
                    // short connector is never misclassified as downstream spillback.
                    let mut tl = self.net.movements[mov as usize].to_lane;
                    let mut short_blocked = false;
                    for hop_k in rpos + 2..rpos + 4 {
                        let tln = &self.net.lanes[tl as usize];
                        if tln.length >= 25.0
                            && tln.length >= head.trip.vehicle.length_m + self.p.stand_clear_m
                        {
                            break;
                        }
                        // If a standing vehicle already occupies the short link, it is blocked.
                        if self.lists.lane(tl).iter().any(|&x| {
                            let xv = &self.veh[x as usize];
                            xv.phase == Phase::Driving
                                && xv.lane == tl
                                && xv.v < self.p.standing_speed
                        }) {
                            short_blocked = true;
                            break;
                        }
                        if hop_k >= rlen {
                            break;
                        }
                        let m_next = follow::choose_movement_to(
                            &self.net,
                            &self.p,
                            head,
                            tl,
                            &self.routes[hi][..rlen],
                            hop_k,
                        );
                        if m_next == NONE {
                            break;
                        }
                        tl = self.net.movements[m_next as usize].to_lane;
                    }
                    if short_blocked && head.ncommit == 0 {
                        continue;
                    }
                    // Physical free meters at the entrance of downstream lane `tl`.
                    let t_len = self.net.lanes[tl as usize].length;
                    let mut tail_slot = NONE;
                    for &x in self.lists.lane(tl).iter().rev() {
                        let xv = &self.veh[x as usize];
                        if xv.phase == Phase::Driving && xv.lane == tl {
                            tail_slot = x;
                            break;
                        }
                    }
                    let (raw_free, tail_standing) = if tail_slot == NONE {
                        (t_len, false)
                    } else {
                        let tv = &self.veh[tail_slot as usize];
                        let standing = tv.v < self.p.standing_speed;
                        let stop_s = if !standing {
                            (tv.s + tv.v * tv.v / (2.0 * tv.trip.vehicle.braking_m_s2.max(1e-4)))
                                .min(t_len)
                        } else {
                            tv.s
                        };
                        ((stop_s - tv.trip.vehicle.length_m).max(0.0), standing)
                    };
                    let free_m = if tail_standing {
                        (raw_free - self.lists.reserved[tl as usize]).max(0.0)
                    } else {
                        raw_free
                    };
                    let need_m = head.trip.vehicle.length_m + self.p.s_queue;
                    // Work-conservation spillback gate: if head cannot physically fit (and does
                    // not already hold an active grant), P(m) = 0.
                    if free_m < need_m && head.ncommit == 0 {
                        continue;
                    }
                    let free_slots = (free_m / SLOT_M).max(1.0);
                    let dn = self.net.lanes[tl as usize].node as usize;
                    let dlanes = self.net.node_lanes[dn].max(1) as f32;
                    let cap_j = (self.net.node_length[dn] * dlanes / SLOT_M).max(4.0);
                    let rho_j = (self.lists.node_vehicles[dn] as f32 / cap_j).clamp(0.0, 1.0);
                    let eff_q = q_stop as f32 + 0.5 * q_approach as f32;
                    let disch = eff_q.min(K_WIN_SAT).min(free_slots);
                    let mut weight = (1.0 + ui - u(rho_j)).max(0.1);
                    // N1: a mainline lane CGT discharges during the stem's green weighs less.
                    if self.sig[s].lights[g] == Light::Red && self.cgt_open(mov) {
                        weight *= 0.25;
                    }
                    *pg += disch * weight;
                }
            }
            if group_lanes > 1 {
                *pg /= (group_lanes as f32).sqrt();
            }
        }
        (pressure, box_empty)
    }

    /// Whether a vehicle without a right is on group `g`'s approaches to signal `s`, up to
    /// [`SIGNAL_APPROACH_M`] back from the line (over plain seams too, [`Self::seam_queue`]), or
    /// one with a right for a movement out of them: given before the light turns, for the green
    /// to come (a Continuous Green T movement needs none).
    pub(crate) fn approached(&self, s: usize, g: usize) -> bool {
        let l = s * 4 + g;
        let nodes =
            &self.sig_nodes[self.sig_nodes_off[l] as usize..self.sig_nodes_off[l + 1] as usize];
        nodes.iter().any(|&n| {
            (0..self.net.node_lanes[n as usize]).any(|k| {
                let fl = self.net.lane_of(n, k);
                if fl == NONE {
                    return false;
                }
                let held =
                    |&m: &u32| self.lists.occupants[m as usize] > 0 && !self.mov_cgt[m as usize];
                if self.net.movements_of_lane(fl).iter().any(held) {
                    return true;
                }
                let len = self.net.lanes[fl as usize].length;
                let near = |&x: &u32| {
                    let v = &self.veh[x as usize];
                    v.phase == Phase::Driving
                        && v.lane == fl
                        && v.ncommit == 0
                        && len - v.s <= SIGNAL_APPROACH_M
                };
                let up = self.seam_queue(fl);
                self.lists.lane(fl).iter().any(near) || up.standing + up.moving > 0
            })
        })
    }

    /// v1.0 J67: what is on the road before signal approach lane `fl` beyond the plain seam it
    /// starts at (`Net::build_seams`), and beyond the next ones, up to [`SIGNAL_APPROACH_M`]
    /// back from the stop line: the vehicles whose route leads over `fl` and on through its
    /// junction. Empty for a lane that is that long itself or does not start at a seam. At most
    /// [`crate::net::SEAM_HOPS`] seams (a ring of short links ends there), no allocation.
    fn seam_queue(&self, fl: u32) -> SeamQueue {
        let mut q = SeamQueue {
            standing: 0,
            moving: 0,
            length_m: 0.0,
            head: NONE,
            head_hops: 0,
        };
        let to = self.net.lanes[fl as usize].node;
        let mut l = fl;
        // Metres from the stop line to the end of the lane looked at.
        let mut back = self.net.lanes[fl as usize].length;
        for hop in 1..=crate::net::SEAM_HOPS {
            let m = self.net.seam_into[l as usize];
            if m == NONE {
                break;
            }
            let mv = &self.net.movements[m as usize];
            back += self.net.lanes[mv.lane as usize].length;
            l = mv.from_lane;
            if back >= SIGNAL_APPROACH_M || l == fl {
                break;
            }
            let len = self.net.lanes[l as usize].length;
            q.length_m += len.min(SIGNAL_APPROACH_M - back);
            for &x in self.lists.lane(l) {
                let v = &self.veh[x as usize];
                if v.phase != Phase::Driving || v.lane != l {
                    continue;
                }
                if back + len - v.s > SIGNAL_APPROACH_M {
                    break;
                }
                let k = v.route_pos as usize + hop;
                if k + 1 >= v.route_len as usize || self.routes[x as usize][k] != to {
                    continue;
                }
                if q.head == NONE {
                    (q.head, q.head_hops) = (x, hop);
                }
                if v.v < self.p.standing_speed {
                    q.standing += 1;
                } else {
                    q.moving += 1;
                }
            }
            back += len;
        }
        q
    }

    /// The planner's costs once per tick: the live fold of the standing queues and the
    /// tables' commit (in the embedded mode with the step's own routes too, E19).
    pub(crate) fn planner_refresh(&mut self, tau: f32) {
        let live = LiveView {
            vehicles: &self.lists.node_vehicles,
            standing: &self.lists.node_standing,
            oldest_s: &self.lists.node_oldest,
            target_demand: &self.target_demand,
        };
        let g = self.net.graph();
        let t = Instant::now();
        self.rules.planner.refresh(&g, &live, &mut self.costs, tau);
        self.route_stats.tables_built += self.refresh.iter().filter(|p| p.finished).count() as u64;
        self.rules
            .planner
            .refresh_commit(&g, &live, &mut self.costs, &mut self.refresh);
        self.times.refresh_ns += t.elapsed().as_nanos() as u64;
    }

    /// CONTRACT 22.8: signal `s`'s partner if the pair is coupled (in the embedded mode both
    /// must be the step's own, 23.31).
    fn coupled_partner(&self, s: usize) -> Option<usize> {
        let t = self.sig_partner[s];
        (self.p.signal_coupling && t != NONE && (!self.emb.on || self.emb.own[t as usize]))
            .then_some(t as usize)
    }

    /// S10 (`gap_queue` 2): a lane of group `g`'s approaches to signal `s` is being served:
    /// its first vehicle holds a grant or moves, or the vehicle that last left it is still in
    /// a box.
    fn queue_served(&self, s: usize, g: usize) -> bool {
        let l = s * 4 + g;
        for &n in
            &self.sig_nodes[self.sig_nodes_off[l] as usize..self.sig_nodes_off[l + 1] as usize]
        {
            for k in 0..self.net.node_lanes[n as usize] {
                let lane = self.net.lane_of(n, k);
                if lane == NONE {
                    continue;
                }
                let (a, b) = (
                    self.lists.lane_off[lane as usize] as usize,
                    self.lists.lane_off[lane as usize + 1] as usize,
                );
                if a < b {
                    let v = &self.veh[self.lists.lane_items[a] as usize];
                    if v.lane == lane && (v.ncommit > 0 || v.v >= self.p.standing_speed) {
                        return true;
                    }
                }
                if let Some((x, _)) = self.lists.exit_leader(&self.veh, lane) {
                    if self.net.lanes[self.veh[x as usize].lane as usize].is_box() {
                        return true;
                    }
                }
            }
        }
        false
    }

    /// S10's bench log: signal `s` is the watched junction's (resolved on first use).
    fn watch_on(&mut self, s: usize) -> bool {
        if self.watch_junction_id == u32::MAX {
            return false;
        }
        if self.watch_ix == u32::MAX {
            self.watch_ix = (0..self.net.junctions.len())
                .find(|&k| self.net.junction_ids[k] == self.watch_junction_id)
                .map_or(u32::MAX - 1, |k| k as u32);
        }
        self.watch_ix < u32::MAX - 1
            && self.net.junctions[self.watch_ix as usize].signal == s as u32
    }

    /// S10's bench log: group `g` of the watched junction turns green. The previous green's
    /// record is written; the lefts standing on the group's approaches are counted.
    fn watch_green_start(&mut self, g: usize) {
        let c = self.watch_cur[g];
        if !c[0].is_nan() {
            self.watch_log.push([c[0], g as f32, c[2], c[1], c[3]]);
        }
        let s = self.net.junctions[self.watch_ix as usize].signal as usize;
        let l = s * 4 + g;
        let mut standing = 0.0;
        for k in self.sig_nodes_off[l] as usize..self.sig_nodes_off[l + 1] as usize {
            let n = self.sig_nodes[k];
            for no in 0..self.net.node_lanes[n as usize] {
                let lane = self.net.lane_of(n, no);
                if lane == NONE {
                    continue;
                }
                let (a, b) = (
                    self.lists.lane_off[lane as usize] as usize,
                    self.lists.lane_off[lane as usize + 1] as usize,
                );
                for &it in &self.lists.lane_items[a..b] {
                    let i = it as usize;
                    let v = &self.veh[i];
                    if v.lane != lane || v.v >= self.p.standing_speed {
                        continue;
                    }
                    let ix = v.route_pos as usize;
                    if ix + 1 >= v.route_len as usize {
                        continue;
                    }
                    let next = self.routes[i][ix + 1];
                    let left = self.net.movements_of_lane(lane).iter().any(|&m| {
                        let mv = &self.net.movements[m as usize];
                        self.net.edge_to[mv.edge as usize] == next
                            && matches!(mv.kind, TurnKind::Left | TurnKind::UTurn)
                    });
                    if left {
                        standing += 1.0;
                    }
                }
            }
        }
        self.watch_cur[g] = [self.now().as_secs_f64() as f32, standing, 0.0, f32::NAN];
    }

    /// CONTRACT 22.8 (`signal_coupling`), after signal `s`'s update from `before`: it may
    /// end its through green only while its partner shows its through green (a forced end
    /// is not held); held, it keeps its phase, lights and timers and takes the update's
    /// requests. Waiting in its through green to serve its cross group, or a pedestrian's
    /// call on the through group (CONTRACT 22.8, 16.3: a call counts as a cross demand
    /// does), it calls its partner's through group (this tick if the partner comes later,
    /// else the next).
    fn couple(&mut self, s: usize, before: &SignalState, input: &SignalInputs) {
        use traffic_contract::RequestFlags;
        let t = self.sig_partner[s] as usize;
        let (gs, gt) = (self.sig_through[s] as usize, self.sig_through[t] as usize);
        let green = |g: usize| {
            if g == 0 {
                SignalPhase::Green0
            } else {
                SignalPhase::Green1
            }
        };
        let partner_through = self.sig[t].phase == green(gt);
        let now = self.sig[s];
        let forced = input.box_hold
            || input.end_now.iter().any(|&e| e)
            || now.latched[1 - gs].has(RequestFlags::PREEMPT);
        if before.phase == green(gs) && now.phase != green(gs) && !forced && !partner_through {
            let mut held = *before;
            held.latched = now.latched;
            held.since_presence_s = now.since_presence_s;
            held.aux = now.aux;
            held.in_phase_s = before.in_phase_s + input.dt_s;
            self.sig[s] = held;
            self.couple_holds += 1;
        }
        let cur = self.sig[s];
        if cur.phase == green(gs)
            && (cur.latched[1 - gs].has(RequestFlags::DEMAND)
                || input.queue[1 - gs] > 0
                || cur.latched[gs].has(RequestFlags::PED_CALL))
            && !partner_through
        {
            self.sig_req[t][gt].0 |= RequestFlags::DEMAND;
        }
    }

    /// S14 (CONTRACT 20.4): whether issuing a *new* short-lane chain grant through movement
    /// `mov` is allowed under `chain_hold_max_s`. Refuses while the downstream signal's green
    /// is already in a chain-clearing hold (so the short lane drains monotonically), or on the
    /// exact tick `max_green_s` expires with the cross group waiting (unless `signal_coupling`
    /// is holding the green). Stand-alone only; read-only; zero throughput loss on live greens.
    fn chain_green_allows(&self, mov: u32) -> bool {
        use traffic_contract::RequestFlags;
        if (self.emb.on && !self.emb.own_any) || self.p.chain_hold_max_s <= 0.0 {
            return true;
        }
        let mv = &self.net.movements[mov as usize];
        let from = &self.net.lanes[mv.from_lane as usize];
        if from.is_box() || from.junction == NONE || from.node == NONE {
            return true;
        }
        let node = from.node as usize;
        if self.net.node_control[node] != traffic_contract::Control::Signal {
            return true;
        }
        let sg = self.net.junctions[from.junction as usize].signal;
        if sg == NONE {
            return true;
        }
        let s = sg as usize;
        // E18: in the embedded mode, at a signal of its own only (CONTRACT 23.31).
        if self.emb.on && !self.emb.own[s] {
            return true;
        }
        let g = self.net.node_group[node] as usize;
        let st = &self.sig[s];
        if st.lights[g] != Light::Green {
            return true;
        }
        // Active chain-clearing hold: never extend it with new chains.
        if self.sig_chain_held[s][g] {
            return false;
        }
        // While `signal_coupling` (22.8) holds `(s, g)` because its partner is not in its
        // through green, `(s, g)` cannot end yet; allow chains into it.
        if let Some(t) = self
            .coupled_partner(s)
            .filter(|_| g == self.sig_through[s] as usize)
        {
            let gt = self.sig_through[t] as usize;
            let partner_through = self.sig[t].phase
                == if gt == 0 {
                    SignalPhase::Green0
                } else {
                    SignalPhase::Green1
                };
            if !partner_through {
                return true;
            }
        }
        // On the exact tick `max_green_s` expires with the cross group waiting, do not start
        // a brand-new chain that would immediately force a chain-clearing hold.
        if st.in_phase_s > 0.0 && st.timers[g] <= self.lights_age_s {
            let h = 1 - g;
            let mut q_other: u16 = 0;
            let l = s * 4 + h;
            for &n in
                &self.sig_nodes[self.sig_nodes_off[l] as usize..self.sig_nodes_off[l + 1] as usize]
            {
                q_other = q_other.saturating_add(self.lists.node_standing[n as usize]);
            }
            let other_waits = st.latched[h].has(RequestFlags::DEMAND | RequestFlags::PREEMPT)
                || st.latched[g].has(RequestFlags::PED_CALL)
                || q_other > 0;
            if other_waits {
                return false;
            }
        }
        true
    }

    /// S14 (CONTRACT 20.4): marks every green `(s, g)` that has at least one driving vehicle
    /// already unstoppably committed to a short-lane chain (`!stops_clear`) through `(s, g)`
    /// — the exact set of commits `give_back_from` cannot revoke if `(s, g)` turns yellow.
    /// Zero allocations, sequential, deterministic.
    fn mark_chain_clearing(&mut self, tau: f32) {
        self.sig_chain_clearing.fill([false; 2]);
        for &i in &self.lists.order {
            let v = &self.veh[i as usize];
            if v.phase != Phase::Driving || v.ncommit == 0 {
                continue;
            }
            let cur = &self.net.lanes[v.lane as usize];
            let mut dist = cur.length - v.s;
            if cur.is_box() {
                let to = self.net.movements[cur.movement as usize].to_lane;
                dist += self.net.lanes[to as usize].length;
            }
            let mut prev_unstoppable = false;
            for c in 0..v.ncommit as usize {
                let m = v.commits[c];
                if c > 0 {
                    let prev = &self.net.movements[v.commits[c - 1] as usize];
                    dist += self.net.lanes[prev.lane as usize].length
                        + self.net.lanes[prev.to_lane as usize].length;
                }
                let from = self.net.movements[m as usize].from_lane;
                let clear = junction::stops_clear(&self.net, &self.p, v, from);
                let unstoppable_to_here = if c == 0 {
                    cur.is_box() || (v.lane == from && !clear)
                } else {
                    prev_unstoppable
                };
                if unstoppable_to_here && !clear {
                    let fl = &self.net.lanes[from as usize];
                    if !fl.is_box() && fl.junction != NONE && fl.node != NONE {
                        let node = fl.node as usize;
                        if self.net.node_control[node] == traffic_contract::Control::Signal {
                            let sg = self.net.junctions[fl.junction as usize].signal;
                            if sg != NONE {
                                let s = sg as usize;
                                let g = self.net.node_group[node] as usize;
                                if self.sig[s].lights[g] == Light::Green {
                                    self.sig_chain_clearing[s][g] = true;
                                }
                            }
                        }
                    }
                }
                prev_unstoppable =
                    (unstoppable_to_here && !clear) || !junction::can_stop(&self.p, v, dist, tau);
            }
        }
    }

    /// S14 (CONTRACT 20.4): after signal `s`'s update (and `couple`), hold a non-forced green
    /// end while an already-committed unstoppable 20.4 chain vehicle is clearing `(s, g)`,
    /// strictly capped at `chain_hold_max_s` per green phase. Preserves all `SignalView`
    /// invariants (`lights`, `timers`, full yellow/all-red, `box_hold`/`end_now`/`PREEMPT`).
    fn hold_chain_clear(&mut self, s: usize, before: &SignalState, input: &SignalInputs) {
        use traffic_contract::RequestFlags;
        let Some(g) = (match before.phase {
            SignalPhase::Green0 => Some(0),
            SignalPhase::Green1 => Some(1),
            _ => None,
        }) else {
            self.sig_chain_hold_s[s] = 0.0;
            self.sig_chain_held[s] = [false; 2];
            return;
        };
        let now = self.sig[s];
        let forced = input.box_hold
            || input.end_now.iter().any(|&e| e)
            || now.latched[1 - g].has(RequestFlags::PREEMPT);
        let wants_end = now.phase != before.phase;
        if wants_end && !forced && self.sig_chain_clearing[s][g] {
            if self.sig_chain_hold_s[s] < self.p.chain_hold_max_s {
                let dt = input.dt_s.max(0.0);
                let mut held = *before;
                held.latched = now.latched;
                held.since_presence_s = now.since_presence_s;
                held.aux = now.aux;
                held.in_phase_s = before.in_phase_s + dt;
                let dec = held.timers[g].min(dt);
                held.timers[g] -= dec;
                held.timers[1 - g] -= dec;
                self.sig[s] = held;
                self.sig_chain_hold_s[s] += dt;
                self.sig_chain_held[s][g] = true;
                self.chain_holds += 1;
                return;
            }
            self.chain_hold_cap_hits += 1;
        }
        if now.phase != before.phase {
            self.sig_chain_hold_s[s] = 0.0;
        }
        self.sig_chain_held[s][g] = false;
    }

    /// The planner's background parts, one per pool chunk; part `p` always gets scratch
    /// `p`, so the results do not depend on the threads.
    fn run_refresh_parts(&mut self) {
        let n = self.refresh.len();
        if n == 0 {
            return;
        }
        let parts = SyncPtr::new(&mut self.refresh);
        let graph = self.net.graph();
        let costs = &self.costs;
        let planner = &*self.rules.planner;
        let dt = self.tick_s();
        self.pool.run(n, &|p, _w| {
            // SAFETY: chunk p owns part p only.
            let part = unsafe { parts.get(p) };
            planner.refresh_part(&graph, costs, part, p, dt);
        });
        let w: u64 = self.refresh.iter().map(|p| p.work).sum();
        self.route_stats.refresh_work += w;
        self.route_stats.refresh_work_max = self.route_stats.refresh_work_max.max(w);
    }

    // ------------------------------------------------------------------------------------
    // The turn at the frontier junction (vehicles driven by a table)
    // ------------------------------------------------------------------------------------

    /// For each vehicle whose seat's node has a table: at a new frontier junction (the
    /// first it holds no grant for), and every `TurnTiming::reconsider_s` while it stays
    /// the same and the vehicle can still change lanes for it, read the time to go through
    /// each permitted turn and let the turn rule choose. A change rewrites the route from
    /// the frontier by following the table.
    fn turn_due(&self, v: &Veh, flags: u32) -> bool {
        if v.phase != Phase::Driving
            || flags & (flag::NEEDS_PLAN | flag::PLANNING) != 0
            || (v.seat == NONE && !self.own_planned(v))
        {
            return false;
        }
        let ix_f = v.route_pos as usize + v.ncommit as usize;
        ix_f + 1 < v.route_len as usize && (v.turn_ix as usize != ix_f || self.ticks >= v.turn_tick)
    }

    /// The first vehicle standing at a stop line with no grant yet, its look due
    /// (`TurnTiming::stop_look_s`): it may choose again among the turns its lane permits.
    fn stop_look_due(&self, v: &Veh, flags: u32) -> bool {
        if v.phase != Phase::Driving
            || flags & (flag::NEEDS_PLAN | flag::PLANNING) != 0
            || (v.seat == NONE && !self.own_planned(v))
            || v.ncommit != 0
            || v.v >= self.p.standing_speed
            || self.ticks < v.look_tick
        {
            return false;
        }
        let lane = self.net.lanes[v.lane as usize];
        // First in the queue: a second vehicle stands a vehicle length and a gap behind.
        !lane.is_box()
            && lane.length - v.s < STOP_LOOK_FIRST_M
            && (v.route_pos as usize) + 1 < v.route_len as usize
    }

    fn turn_decide(&mut self, i: usize, period: u64, looking: bool) {
        let g = self.net.graph();
        let mut tt = [0f32; 16];
        let mut opts = [TurnOption::default(); 16];
        {
            let (ix_f, new_frontier, f, dest_node, dest_off) = {
                let v = &self.veh[i];
                let ix_f = v.route_pos as usize + v.ncommit as usize;
                (
                    ix_f,
                    v.turn_ix as usize != ix_f,
                    self.routes[i][ix_f],
                    v.dest_node,
                    v.dest_off,
                )
            };
            if f == NONE {
                return;
            }
            let out = g.out_edges(f);
            let no = out.len();
            // No table toward its seat: it keeps its stored route; look again later (a
            // table may come).
            if no == 0
                || no > tt.len()
                || !self.rules.planner.turn_times(
                    &g,
                    &self.costs,
                    f,
                    dest_node,
                    dest_off,
                    &mut tt[..no],
                )
            {
                let w = &mut self.veh[i];
                w.flags &= !flag::TABLED;
                w.turn_ix = ix_f as u8;
                w.turn_tick = self.ticks + 4 * period;
                return;
            }
            let v = self.veh[i];
            let lane = self.net.lanes[v.lane as usize];
            let in_zone =
                !lane.is_box() && lane.node == f && lane.length - v.s < self.p.stop_zone_m;
            let trip_hash = rng::hash(self.cfg.seed, v.trip.trip.0 as u64, 0, rng::purpose::TURN);
            {
                let w = &mut self.veh[i];
                w.turn_ix = ix_f as u8;
                w.turn_tick = self.ticks
                    + if new_frontier {
                        1 + trip_hash % period
                    } else {
                        period
                    };
            }
            if in_zone && !new_frontier && !looking {
                return; // too late to change lanes for another turn
            }
            let next = self.routes[i][ix_f + 1];
            let mut committed = NONE;
            let mut back = NONE;
            let mut direct = NONE;
            for (k, e) in out.clone().enumerate() {
                let to = g.edge_to[e];
                let mut time = tt[k];
                if in_zone && !lane_reaches(&self.net, v.lane, to) {
                    time = f32::INFINITY;
                }
                opts[k] = TurnOption {
                    edge: e as u32,
                    time_s: time,
                };
                if to == next {
                    committed = k as u32;
                }
                if to >> 1 == f >> 1 {
                    back = k as u32;
                }
                if to == v.dest_node && time.is_finite() {
                    direct = k as u32;
                }
            }
            // One turn from the seat's node, the vehicle takes it: going round to come in
            // by another movement is what a jam time that jumps at the kerb would send it
            // into (and the hand-over's own retry already circles when it must).
            if direct != NONE {
                for (k, o) in opts[..no].iter_mut().enumerate() {
                    if k as u32 != direct {
                        o.time_s = f32::INFINITY;
                    }
                }
            }
            let since = if v.change_tick == u64::MAX {
                f32::INFINITY
            } else {
                self.secs(self.ticks - v.change_tick)
            };
            let c = self.rules.turns.choose(&TurnQuery {
                options: &opts[..no],
                committed,
                back,
                since_change_s: since,
                committed_seen_s: if new_frontier {
                    f32::INFINITY
                } else {
                    v.turn_seen_s
                },
                trip_hash,
            });
            self.route_stats.decisions += 1;
            self.veh[i].flags |= flag::TABLED;
            if c == NONE {
                return;
            }
            let e = opts[c as usize].edge;
            let changed = c != committed;
            if new_frontier || changed {
                self.veh[i].turn_seen_s = opts[c as usize].time_s;
            }
            let short = v.flags & flag::ROUTE_CUT != 0 && (v.route_len as usize) < ix_f + 4;
            if !changed && !short {
                return;
            }
            // E19 (CONTRACT 23.32 (g)): the node beyond the frontier junction is not changed
            // while that box can be reached within one frame.
            if changed && self.own_planned(&v) && self.own_reach(i) {
                self.emb.stats.own_turn_held += 1;
                return;
            }
            // The route from the vehicle's node to the frontier, then the table's.
            let pos = v.route_pos as usize;
            let fx = ix_f - pos;
            let mut nr = [NONE; ROUTE_MAX];
            nr[..=fx].copy_from_slice(&self.routes[i][pos..=ix_f]);
            let n = self.rules.planner.table_route(
                &g,
                &self.costs,
                e,
                v.dest_node,
                v.dest_off,
                &mut nr[fx + 1..],
            );
            if n == 0 {
                return;
            }
            self.routes[i] = nr;
            self.emb.route_forget(i);
            let w = &mut self.veh[i];
            w.route_len = (fx + 1 + n) as u8;
            w.route_pos = 0;
            w.turn_ix = fx as u8;
            if nr[fx + n] == v.dest_node {
                w.flags &= !flag::ROUTE_CUT;
            } else {
                w.flags |= flag::ROUTE_CUT;
            }
            if changed && committed != NONE {
                let reversal = w.prev_turn_node == f && w.prev_turn == e;
                w.prev_turn = opts[committed as usize].edge;
                w.prev_turn_node = f;
                w.change_tick = self.ticks;
                self.route_stats.changes += 1;
                let mut rec = RouteRecord {
                    tick: self.ticks as u32,
                    trip: v.trip.trip.0,
                    kind: trace_kind::CHANGE,
                    node: f,
                    edge: e,
                    junction: g.edge_junction[e as usize],
                    target: v.dest_node,
                };
                Self::push_trace(&mut self.route_trace, rec);
                if reversal {
                    self.route_stats.reversals += 1;
                    rec.kind = trace_kind::REVERSAL;
                    Self::push_trace(&mut self.route_trace, rec);
                }
            }
        }
    }

    // ------------------------------------------------------------------------------------
    // Housekeeping: frontier, stop lines, re-routes, measures
    // ------------------------------------------------------------------------------------

    fn housekeeping(&mut self) {
        // Per vehicle in parallel: its new flags, all-way-stop tick and frontier go to a side
        // buffer (other vehicles are read meanwhile), then onto the vehicles; the counts are
        // sums and maxima, the same in any order.
        let p = self.p;
        let timing = self.rules.turns.timing();
        // Never: a tick count no run reaches (and no sum with it overflows).
        let never = u64::MAX / 8;
        let period = if timing.reconsider_s.is_finite() {
            self.ticks_for(timing.reconsider_s).max(1)
        } else {
            never
        };
        // The embedded mode: the routes are the host's (no turn choice, no look), unless they
        // are the step's own (E19).
        let look = if timing.stop_look_s.is_finite() && (!self.emb.on || self.emb.own_routes) {
            self.ticks_for(timing.stop_look_s).max(1)
        } else {
            0
        };
        let n = self.lists.order.len();
        let per = p.chunk.max(1);
        let counts: [AtomicU64; 8] = Default::default();
        let max_stand = AtomicU32::new(0);
        let on_lots = AtomicU64::new(0);
        let lot_stand = AtomicU32::new(0);
        // The insertion envelopes for the next tick (a maximum per lane; positive floats
        // order as their bits), from the same pass.
        self.lists.incoming.fill(0.0);
        let inc: &[AtomicU32] = {
            let x = f32_bits(&mut self.lists.incoming);
            // SAFETY: as `atomic_u32`; `incoming` is not read until the pass ends.
            unsafe { std::slice::from_raw_parts(x.as_mut_ptr() as *const AtomicU32, x.len()) }
        };
        let raise = |l: usize, x: f32| {
            if x > 0.0 {
                inc[l].fetch_max(x.to_bits(), AtomicOrdering::Relaxed);
            }
        };
        {
            let out = SyncPtr::new(&mut self.hk_out);
            let c: &Core = self;
            let order = &c.lists.order;
            let flow = c.flow_on();
            c.pool.run(n.div_ceil(per), &|ch, _w| {
                // waiting, on net, long stands, box stands, box blocked, jam re-routes,
                // wrong-lane re-plans
                let mut k7 = [0u64; 8];
                let mut ms = 0.0f32;
                let (mut lots, mut lot_ms) = (0u64, 0.0f32);
                for &i in &order[ch * per..(ch * per + per).min(n)] {
                    let i = i as usize;
                    let v = &c.veh[i];
                    if v.phase == Phase::InLot {
                        k7[1] += 1;
                        lots += 1;
                        if v.stand_s > p.long_stand_s {
                            k7[2] += 1;
                        }
                        ms = ms.max(v.stand_s);
                        lot_ms = lot_ms.max(v.stand_s);
                        // SAFETY: each slot appears once in `order`.
                        unsafe { out.get(i).mark = 0 };
                        continue;
                    }
                    if v.phase != Phase::Driving {
                        if v.phase == Phase::Waiting {
                            k7[0] += 1;
                        }
                        // SAFETY: each slot appears once in `order`.
                        unsafe { out.get(i).mark = 0 };
                        continue;
                    }
                    k7[1] += 1;
                    c.envelope(v, &raise);
                    let (h, rr) = c.housekeep_one(i, look != 0);
                    match rr {
                        1 => k7[5] += 1,
                        2 => k7[6] += 1,
                        _ => {}
                    }
                    // SAFETY: each slot appears once in `order`.
                    unsafe { *out.get(i) = h };
                    let lane = &c.net.lanes[v.lane as usize];
                    if v.stand_s > p.long_stand_s {
                        k7[2] += 1;
                    }
                    if lane.is_box() && v.stand_s > p.box_stand_s {
                        k7[3] += 1;
                    }
                    // Measure: standing in a box whose exit cannot take its whole length (not
                    // across a plain seam, where nobody crosses: `seam_streams`).
                    let seam = lane.is_box() && flow && c.net.mov_seam[lane.movement as usize];
                    if lane.is_box() && !seam && v.v < p.standing_speed {
                        let to = c.net.movements[lane.movement as usize].to_lane;
                        // Its rear clears the box when its front is a length into the exit.
                        let need = v.trip.vehicle.length_m;
                        let ll = c.net.lanes[to as usize].length;
                        if ll >= need
                            && junction::free_at_start(&c.net, &c.veh, &c.lists, to) < need
                        {
                            k7[4] += 1;
                            if junction::ahead_stands(&c.p, &c.veh, &c.lists, v, to) {
                                k7[7] += 1;
                            }
                        }
                    }
                    ms = ms.max(v.stand_s);
                }
                for (a, x) in counts.iter().zip(k7) {
                    a.fetch_add(x, AtomicOrdering::Relaxed);
                }
                // Non-negative floats order as their bits.
                max_stand.fetch_max(ms.max(0.0).to_bits(), AtomicOrdering::Relaxed);
                on_lots.fetch_add(lots, AtomicOrdering::Relaxed);
                lot_stand.fetch_max(lot_ms.max(0.0).to_bits(), AtomicOrdering::Relaxed);
            });
        }
        {
            let veh = SyncPtr::new(&mut self.veh);
            let (order, out) = (&self.lists.order, &self.hk_out);
            self.pool.run(n.div_ceil(per), &|ch, _w| {
                for &i in &order[ch * per..(ch * per + per).min(n)] {
                    let i = i as usize;
                    // SAFETY: each slot appears once in `order`.
                    let w = unsafe { veh.get(i) };
                    if w.phase == Phase::Driving {
                        let h = out[i];
                        w.flags = h.flags;
                        w.roll |= h.roll;
                        w.missed = w.missed.saturating_add(u8::from(h.miss));
                        w.stop_tick = h.stop_tick;
                        w.frontier = h.frontier;
                    }
                }
            });
        }
        // Serial, in trip order: the route trace and the turn choices (each writes only its
        // own vehicle and route, and reads the planner's tables).
        let t = Instant::now();
        for k in 0..n {
            let i = self.lists.order[k] as usize;
            let mark = self.hk_out[i].mark;
            if mark == 0 {
                continue;
            }
            if mark & HK_ROUTE_END != 0 {
                self.emb_report(i, traffic_contract::embedded::ReportKind::RouteEnded);
            }
            if mark & HK_CANNOT != 0 {
                self.emb_report(i, traffic_contract::embedded::ReportKind::CannotContinue);
            }
            if mark & (HK_HEAD10 | HK_HEAD11 | HK_DEAD) != 0 {
                if self.hk_out[i].miss {
                    // A dead chain: its plan starts from where the chain leads.
                    let v = &self.veh[i];
                    let (lane, next) = (v.lane, self.routes[i][v.route_pos as usize + 1]);
                    if follow::chain_wrong(&self.ctx(), i, lane, next) {
                        self.head_check(i, lane);
                    }
                }
                self.head_count(i, mark);
            }
            if mark & HK_PASSED != 0 {
                let v = &self.veh[i];
                let r = RouteRecord {
                    tick: self.ticks as u32,
                    trip: v.trip.trip.0,
                    kind: trace_kind::PASSED,
                    node: self.net.lanes[v.lane as usize].node,
                    edge: NONE,
                    junction: NONE,
                    target: v.dest_node,
                };
                Self::push_trace(&mut self.route_trace, r);
            }
            if mark & (HK_TURN | HK_LOOK) != 0 {
                let looking = mark & HK_TURN == 0;
                self.turn_decide(i, period, looking);
                if looking {
                    self.veh[i].look_tick = self.ticks + look;
                }
            }
        }
        self.times.turns_ns += t.elapsed().as_nanos() as u64;
        let k: [u64; 8] = std::array::from_fn(|j| counts[j].load(AtomicOrdering::Relaxed));
        self.stats.waiting_at_origin = k[0] as u32;
        self.stats.vehicles_on_network = k[1] as u32;
        self.stats.standing_over_5min = k[2] as u32;
        self.stats.box_stands = k[3] as u32;
        self.stats.box_blocked_ticks += k[4];
        self.stats.box_blocked_standing_ticks += k[7];
        self.stats.reroutes += k[5];
        self.stats.replans_wrong_lane += k[6];
        self.stats.max_standing_s = f32::from_bits(max_stand.into_inner());
        self.stats.on_lot_curves = on_lots.into_inner() as u32;
        self.stats.lot_max_standing_s = f32::from_bits(lot_stand.into_inner());
    }

    /// `lane_flow::ROLL`: road lane `lane`'s approach is the next to turn green, and the green
    /// before it is over (the crossing group's yellow, or the all-red after it).
    fn green_next(&self, lane: u32) -> bool {
        use crate::rules::SignalPhase;
        if self.lane_rules() & crate::lane_flow::ROLL == 0
            || junction::approach_light(&self.net, &self.sig, lane).is_none()
        {
            return false;
        }
        let ln = &self.net.lanes[lane as usize];
        let g = self.net.node_group[ln.node as usize];
        let s = self.net.junctions[ln.junction as usize].signal;
        match self.sig[s as usize].phase {
            SignalPhase::Yellow0 => g == 1,
            SignalPhase::Yellow1 => g == 0,
            SignalPhase::AllRed { next } => next == g,
            SignalPhase::Green0 | SignalPhase::Green1 => false,
        }
    }

    /// `lane_flow::ROLL`: vehicle `i`, driving on a green approach in a wrong lane for its route
    /// ([`follow::wrong_lane`]; its next node `next`), no vehicle without a right ahead of it, is as near its line
    /// as its braking and `lane_flow::ROLL_TICKS` ticks (the plan, the right) take: it can wait
    /// for a place beside it no longer without braking for the line. It takes a movement its
    /// lane has (27.8, whose tests of those movements hold here too). Not before the change it
    /// wants was refused there, short of the line's last tick: a vehicle just in tries first.
    fn rolls_past(&self, i: usize, next: u32) -> bool {
        if self.lane_rules() & crate::lane_flow::ROLL == 0 {
            return false;
        }
        let v = &self.veh[i];
        let lane = &self.net.lanes[v.lane as usize];
        if !self.net.lane_use.head_goes
            || lane.is_box()
            || lane.is_lot()
            || next == NONE
            || v.v < self.p.standing_speed
            || v.missed >= crate::lane_flow::MISS_MAX
            || lane.length - v.s
                > crate::lane_flow::ROLL_TICKS * v.v * self.tick_s()
                    + v.v * v.v / (2.0 * v.trip.vehicle.braking_m_s2.max(1e-4))
                    + crate::lane_flow::ROLL_MARGIN_M
            || !follow::runs_free(&self.net, &self.sig, v.lane)
            || !follow::wrong_lane(&self.ctx(), i, v.lane, next)
        {
            return false;
        }
        let pos = self.lists.list_pos[i] as usize;
        let items = self.lists.lane(v.lane);
        let led = pos > 0
            && items
                .get(pos - 1)
                .is_some_and(|&l| self.veh[l as usize].ncommit == 0);
        if led {
            return false;
        }
        // Not before the change it wants was refused, while there is way left to try it; no
        // lane beside a dead chain may be better.
        let left = lane.length - v.s;
        let nx = &self.next[i];
        let none = || {
            lane_reaches(&self.net, v.lane, next) && follow::viable_side(&self.ctx(), i, next) == 0
        };
        if left > v.v * self.tick_s() + crate::lane_flow::ROLL_MARGIN_M && !none() {
            if nx.lc != 0 || nx.want == 0 {
                return false;
            }
            let t = self
                .net
                .lane_of(lane.node, (lane.lane_no as i16 + nx.want as i16) as u8);
            if follow::change_refusal(&self.ctx(), i, t, false).0 == 0 {
                return false;
            }
        }
        self.head_skips(i, v.lane).is_some()
    }

    /// One driving vehicle's housekeeping: the stop line of an all-way stop, a re-plan (jam,
    /// wrong lane at a stop line, a cut route, a passed curb, no seat), its frontier. Returns
    /// the result and 1 for a jam re-route, 2 for a wrong-lane re-plan.
    fn housekeep_one(&self, i: usize, look_on: bool) -> (Housekept, u8) {
        let p = &self.p;
        let v = &self.veh[i];
        let lane = &self.net.lanes[v.lane as usize];
        let fl = frontier_lane(&self.net, v);
        let mut flags = v.flags;
        let mut stop_tick = v.stop_tick;
        let mut rr = 0u8;
        let mut mark = 0u8;
        let mut roll = false;
        let mut miss = false;
        if !lane.is_box()
            && v.ncommit == 0
            && v.v < p.standing_speed
            && lane.length - v.s < p.stop_zone_m
            && flags & flag::STOPPED_AT_LINE == 0
        {
            flags |= flag::STOPPED_AT_LINE;
            stop_tick = self.ticks;
        }
        // E19 (CONTRACT 23.32): a vehicle the step plans in the embedded mode re-plans as in
        // the full mode.
        let own = self.own_planned(v);
        // The embedded mode (CONTRACT 12.4): the host plans; a route that ends away from the
        // stop is reported, once per frame.
        if self.emb.on {
            let ix = v.route_pos as usize;
            let at_end = !lane.is_box() && ix + 1 >= v.route_len as usize && v.ncommit == 0;
            let at_stop = v.flags & flag::EMB_STOP != 0
                && !lane.is_box()
                && lane.node == v.dest_node
                && v.s <= junction::stop_abreast(&self.net, v, v.lane) + 1.0;
            if at_end
                && !at_stop
                && flags & flag::EMB_END_SEEN == 0
                && !(own && flags & (flag::NEEDS_PLAN | flag::PLANNING) != 0)
            {
                flags |= flag::EMB_END_SEEN;
                mark |= HK_ROUTE_END;
            }
            // CONTRACT 18.7, 18.16: standing at its line in a lane that does not reach its
            // next segment, with no lane change left to it; reported when its standing reaches
            // the step's wait (`wrong_lane_wait_s`, the full mode's wait before it plans again
            // for the wrong lane) and again at every further wait while it stands.
            let next = if ix + 1 < v.route_len as usize {
                self.routes[i][ix + 1]
            } else {
                NONE
            };
            let w = p.wrong_lane_wait_s.max(1e-3);
            let waits = |t: f32| (t / w).floor();
            if !own
                && !lane.is_box()
                && next != NONE
                && v.ncommit == 0
                && v.stand_s >= w
                && waits(v.stand_s) > waits(v.stand_s - self.tick_s())
                && lane.length - v.s < p.stop_zone_m
                && !lane_reaches(&self.net, v.lane, next)
            {
                mark |= HK_CANNOT;
            }
        }
        // E19 (23.32 (h)): the step's own vehicle plans its cut route on while the rest still
        // fills the host's record (rights held or not), so that a short hand-back always ends
        // at the stop.
        if own
            && flags & (flag::NEEDS_PLAN | flag::PLANNING | flag::ROUTE_CUT) == flag::ROUTE_CUT
            && v.route_pos as usize + self.emb.record_len as usize + 2 >= v.route_len as usize
        {
            flags |= flag::NEEDS_PLAN;
        }
        if (!self.emb.on || own)
            && flags & (flag::NEEDS_PLAN | flag::PLANNING) == 0
            && v.ncommit == 0
        {
            // Re-routes (section 8.2), the wrong lane at a stop line, a cut route, a passed
            // curb.
            let node = if lane.is_box() { NONE } else { lane.node };
            let ix = v.route_pos as usize;
            let next = if ix + 1 < v.route_len as usize {
                self.routes[i][ix + 1]
            } else {
                NONE
            };
            let on_node_s = self.secs(self.ticks - v.node_tick);
            let wants = self.rules.reroute.wants_reroute(&RerouteInput {
                standing_s: v.stand_s,
                since_plan_s: self.secs(self.ticks - v.plan_tick),
                on_node_s,
                node_cost_s: if node != NONE {
                    self.costs.node_s.get(node as usize).copied().unwrap_or(0.0)
                } else {
                    0.0
                },
                committed: false,
            });
            let wrong_lane = node != NONE
                && next != NONE
                && v.stand_s >= p.wrong_lane_wait_s
                && lane.length - v.s < p.stop_zone_m
                && !lane_reaches(&self.net, v.lane, next);
            // CONTRACT 27.8: the head of its lane, standing at the line, whose lane does not
            // reach its route's next node, or whose movement's chain has no way on (27.6);
            // at a signal only once its own movement could be made, on its approach's green,
            // and then at once (CONTRACT 0.62: no green is spent waiting at the line).
            let mut head = 0u8;
            let green_ok = || {
                junction::green_for_s(&self.net, &self.sig, v.lane).is_none_or(|t| t >= 0.0)
                    || self.green_next(v.lane)
            };
            if self.rolls_past(i, next) {
                roll = true;
                miss = true;
                rr = 2;
                mark |= HK_HEAD10;
                flags |= flag::NEEDS_PLAN | flag::REROUTE;
            }
            if self.net.lane_use.head_goes
                && node != NONE
                && next != NONE
                && self.lists.list_pos[i] == 0
                && v.v < p.standing_speed
                && lane.length - v.s < p.stop_zone_m
                && green_ok()
            {
                let route = &self.routes[i][..v.route_len as usize];
                let m = follow::choose_movement_to(&self.net, p, v, v.lane, route, ix + 1);
                head = if m == NONE {
                    HK_HEAD10
                } else if !follow::way_on(
                    &self.net,
                    p,
                    v,
                    self.net.movements[m as usize].to_lane,
                    route,
                    ix + 2,
                    self.net.way_depth(),
                ) {
                    HK_HEAD11
                } else {
                    0
                };
                if head != 0 && self.head_skips(i, v.lane).is_none() {
                    if !(v.head_skip_lane == v.lane && v.head_skip & HEAD_GAVE_UP != 0) {
                        mark |= HK_DEAD;
                    }
                    head = 0;
                }
            }
            // 27.14 (i): the same for a lane that leads onto a short road and no further its
            // way: at once, as a lane without the movement.
            if head == 0
                && self.net.lane_use.head_goes
                && node != NONE
                && next != NONE
                && v.missed < crate::lane_flow::MISS_MAX
                && self.lists.list_pos[i] == 0
                && v.v < p.standing_speed
                && lane.length - v.s < p.stop_zone_m
                && follow::chain_wrong(&self.ctx(), i, v.lane, next)
                && green_ok()
                && self.head_skips(i, v.lane).is_some()
            {
                head = HK_HEAD11;
                miss = true;
            }
            // `lane_flow::AGAIN`: nobody let it over and its lane's chain is dead for its route:
            // it plans on from where its lane leads (`head_check`), not before a while again.
            if head == 0
                && self.net.lane_use.head_goes
                && node != NONE
                && next != NONE
                && v.ask_done_node == node
                && self.lists.list_pos[i] == 0
                && v.v < p.standing_speed
                && lane.length - v.s < p.stop_zone_m
                && self.secs(self.ticks - v.plan_tick) >= crate::lane_flow::AGAIN_PLAN_S
                && green_ok()
                && follow::dead_after_ask(&self.ctx(), i, next)
                && self.head_skips(i, v.lane).is_some()
            {
                head = HK_HEAD11;
            }
            // Exp 1: fast wait-for-ring deadlock breaker — if a standing head at the stop line
            // has waited >= 30 s and its current movement is already in a closed wait-for ring
            // (with at least one non-ring exit from its lane), re-plan now instead of waiting
            // 300 s for JamReroute while queues lock adjacent lanes.
            let ring_cycle = self.flow_on()
                && self.p.ring_guard
                && node != NONE
                && next != NONE
                && self.lists.list_pos[i] == 0
                && v.v < p.standing_speed
                && v.stand_s >= 30.0
                && self.secs(self.ticks - v.plan_tick) >= 30.0
                && lane.length - v.s < p.stop_zone_m
                && {
                    let skip = self.ring_skips(i, v.lane);
                    skip != 0 && {
                        let route = &self.routes[i][..v.route_len as usize];
                        let m = follow::choose_movement_to(&self.net, p, v, v.lane, route, ix + 1);
                        m != NONE
                            && self
                                .net
                                .movements_of_lane(v.lane)
                                .iter()
                                .position(|&x| x == m)
                                .is_some_and(|q| q < 32 && skip & (1 << q) != 0)
                    }
                };
            let at_end = node != NONE && ix + 1 >= v.route_len as usize;
            // Flow pack: standing at its line with its cut route's end within
            // the grant budget, where a chain of short lanes into that end is refused: it
            // plans on from here (it holds no grant), else it would wait there for good.
            let cut_near = node != NONE
                && self.cut_end_refused(v)
                && ix + 2 + self.net.commit_budget() >= v.route_len as usize
                && v.v < p.standing_speed
                && lane.length - v.s < p.stop_zone_m;
            let cut = (at_end && v.flags & flag::ROUTE_CUT != 0) || cut_near;
            let passed = at_end
                && node == v.dest_node
                && v.s > junction::stop_on(&self.net, &self.p, v, v.lane) + 1.0;
            // E19: the step's vehicle in the embedded mode plans to its stop, not to a seat.
            let no_seat = v.seat == NONE && !own;
            if head != 0 {
                rr = 2;
                mark |= head;
                flags |= flag::NEEDS_PLAN | flag::REROUTE;
            } else if wants || wrong_lane || ring_cycle {
                // CONTRACT 0.3, 8.2: only the re-routes for a jam count as such.
                rr = if wants { 1 } else { 2 };
                flags |= flag::NEEDS_PLAN | flag::REROUTE;
            }
            // E19 (23.32 (g)): a lane that does not reach the node named, or no way on: the
            // node beyond the junction ahead may change (the entry then waits for its
            // hand-back).
            if own && (rr == 2 || (rr == 1 && p.own_jam_free_next && v.v < p.standing_speed)) {
                flags |= flag::EMB_FREE_NEXT;
            } else if cut || passed || no_seat {
                flags |= flag::NEEDS_PLAN;
                if passed {
                    mark |= HK_PASSED;
                }
            }
        }
        if self.turn_due(v, flags) {
            mark |= HK_TURN;
        } else if look_on && self.stop_look_due(v, flags) {
            mark |= HK_LOOK;
        }
        (
            Housekept {
                flags,
                stop_tick,
                frontier: self.net.lanes[fl as usize].junction,
                mark,
                roll,
                miss,
            },
            rr,
        )
    }
}

/// On the road lane of its destination's node, the last node of its route, with no plan
/// pending and its route whole: where its stop (a lot's connector, a kerb, the host's stop)
/// can be reached.
pub(crate) fn on_stop_stretch(net: &Net, v: &Veh) -> bool {
    let lane = &net.lanes[v.lane as usize];
    !(lane.is_box()
        || lane.is_lot()
        || lane.node != v.dest_node
        || v.route_pos as usize + 1 != v.route_len as usize
        || v.flags & flag::ROUTE_CUT != 0
        || v.flags & flag::NEEDS_PLAN != 0)
}

/// It has reached its curb: on the last node of its route, in the kerb lane, with a seat and
/// no plan pending, past the curb's offset, or (`first` on its lane) stopped at the line
/// with the curb between it and the line: it can come no closer (its law stops a standstill
/// gap before the line). Bound for a lot (CONTRACT 14.4): within `LOT_REACH_M` of its
/// connector, not past it by more than a metre, and nearly standing (it stops there; one
/// that passed it plans again).
pub(crate) fn at_curb(net: &Net, p: &StepParams, v: &Veh, first: bool) -> bool {
    // CONTRACT 12.2: the host's stop is a point the vehicle stops at, as a lot's connector.
    let emb = v.flags & flag::EMB_STOP != 0;
    if (v.seat == NONE && !emb) || !on_stop_stretch(net, v) {
        return false;
    }
    // CONTRACT 19.1 (0.18, 2026-12-07): in the lane it is in, abreast.
    if emb || (v.seat != NONE && net.group_entry[v.seat as usize] != NONE) {
        // Its rear may still be in the box behind (a connector at the lane's start): the box
        // is given back as it turns in.
        // CONTRACT 19.2: a point moved to where the rear is clear is reached there.
        // CONTRACT 19.9: on a lane shorter than the vehicle, at the line.
        let so = junction::stop_on(net, p, v, v.lane);
        v.s >= so - lot_reach_m(p) && v.s <= so + 1.0 && v.v < LOT_TURN_SPEED
    } else {
        let so = junction::stop_abreast(net, v, v.lane);
        v.s >= so || (first && v.flags & flag::STOPPED_AT_LINE != 0)
    }
}

/// A slice of `u32` seen as atomics (same size and alignment), for counts and maxima filled
/// in parallel.
fn atomic_u32(s: &mut [u32]) -> &[AtomicU32] {
    // SAFETY: `AtomicU32` has the layout of `u32`; the `&mut` borrow excludes other access.
    unsafe { std::slice::from_raw_parts(s.as_mut_ptr() as *const AtomicU32, s.len()) }
}

fn atomic_u16(s: &mut [u16]) -> &[AtomicU16] {
    // SAFETY: as `atomic_u32`.
    unsafe { std::slice::from_raw_parts(s.as_mut_ptr() as *const AtomicU16, s.len()) }
}

fn f32_bits(s: &mut [f32]) -> &mut [u32] {
    // SAFETY: `f32` and `u32` have the same size and alignment.
    unsafe { std::slice::from_raw_parts_mut(s.as_mut_ptr() as *mut u32, s.len()) }
}

/// Appends `listed` to `out` within its capacity; `false` if it does not fit.
fn push_listed(out: &mut Vec<u32>, listed: &[u32]) -> bool {
    if out.len() + listed.len() > out.capacity() {
        return false;
    }
    out.extend_from_slice(listed);
    true
}

/// Route pacing's classes of an ask: at its origin; standing at the end of
/// a lot's exit curve (`Core::lot_exit_blocked`); on a road, in a box or still driving along
/// an exit curve.
pub(crate) const PACE_ORIGIN: u8 = 0;
pub(crate) const PACE_LOT_EXIT: u8 = 1;
pub(crate) const PACE_MOVING: u8 = 2;

/// Route pacing's order key of an ask made at tick `asked` of class `class`:
/// the tick less a lead, `2 * lead` ticks for a blocked lot exit, `lead` for a moving vehicle,
/// none at the origin. Every key is at least the ask's own tick less `2 * lead`, so an ask is
/// served once every ask keyed before it is: the asks made after it by more than `2 * lead`
/// ticks never go first, and none waits without end however many come.
#[inline]
pub(crate) fn pace_key(asked: u64, class: u8, lead: u64) -> u64 {
    let by = match class {
        PACE_ORIGIN => 0,
        PACE_LOT_EXIT => 2 * lead,
        _ => lead,
    };
    asked.saturating_sub(by)
}

/// If vehicle `v` (with `ncommit == 0`) requests `req_mov` into a lane it cannot stand clear
/// in (CONTRACT 20.1), walk its short-lane chain (`!stands_clear`) up to `Net::commit_budget` and
/// return the first movement out of a signal-controlled approach, or `NONE`.
#[allow(clippy::too_many_arguments)]
fn chained_signal_movement(
    net: &Net,
    emb_exit: &[crate::state::ExitTable],
    p: &StepParams,
    v: &Veh,
    veh_ix: usize,
    route: &[u32],
    req_mov: u32,
) -> u32 {
    if req_mov == NONE {
        return NONE;
    }
    let mut mv = net.movements[req_mov as usize];
    if junction::stands_clear(net, p, v, mv.to_lane) {
        return NONE;
    }
    let ix = v.route_pos as usize;
    for step in 0..net.commit_budget().saturating_sub(1) {
        let k = ix + 2 + step;
        if k >= route.len() {
            return NONE;
        }
        let mut m2 = follow::table_movement(net, emb_exit, v, veh_ix, mv.to_lane, route[k]);
        if m2 == NONE {
            m2 = follow::choose_movement_to(net, p, v, mv.to_lane, route, k);
        }
        if m2 == NONE {
            return NONE;
        }
        let mv2 = net.movements[m2 as usize];
        let node2 = net.lanes[mv2.from_lane as usize].node;
        if node2 != NONE
            && net.node_control[node2 as usize] == traffic_contract::Control::Signal
            && net.junctions[mv2.junction as usize].signal != NONE
        {
            return m2;
        }
        if junction::stands_clear(net, p, v, mv2.to_lane) {
            return NONE;
        }
        mv = mv2;
    }
    NONE
}

/// The first edges of a plan restricted to `lane`'s movements, less those whose bit is set in
/// `skip` (as the full mode's job builds them); returns the count written.
fn first_edges_of(net: &Net, lane: u32, skip: u32, out: &mut [u32; 16]) -> usize {
    let mut nf = 0usize;
    for (q, &m) in net.movements_of_lane(lane).iter().enumerate() {
        if q < 32 && skip & (1 << q) != 0 {
            continue;
        }
        let e = net.movements[m as usize].edge;
        if nf < out.len() && !out[..nf].contains(&e) {
            out[nf] = e;
            nf += 1;
        }
    }
    nf
}

/// E19 (CONTRACT 23.32): a plan to vehicle `v`'s stop point (`dest_node`, `dest_off`) by the
/// full mode's planner. With a hold (`job.free_node`): first from its frontier as if there
/// were none; a route through the node kept is taken as it is, any other is a change held
/// back (`job.held`), and the route is searched from the node kept.
fn run_point_job(
    g: &crate::rules::RoadGraph,
    costs: &crate::rules::CostTable,
    planner: &dyn crate::rules::RoutePlanner,
    net: &Net,
    v: &Veh,
    job: &mut PlanJob,
    s: &mut crate::rules::PlanScratch,
) {
    // CONTRACT 23.38 (a): with a stop reached from either direction, the two points; the
    // host's first (it wins a tie).
    let t = if job.stops[1].0 != NONE {
        job.stops
    } else {
        [(v.dest_node, v.dest_off), (NONE, 0.0)]
    };
    let dn = t[0].0;
    job.side = 0;
    job.route_len = 0;
    job.held = false;
    job.result = Choice::Unreachable;
    let mut work = 0u64;
    let mut first = [0u32; 16];
    if dn == NONE {
        job.work = 0;
        return;
    }
    // v1.0 (road types): a stop on a road closed to the trip is reached from a closed road
    // only (counted): no route goes from an open road onto a closed one, its last included.
    job.stop_closed = !g.open(dn as usize, job.mask);
    if job.free_node != NONE {
        let nf = if job.free_from_lane != NONE {
            first_edges_of(net, job.free_from_lane, 0, &mut first)
        } else {
            0
        };
        s.stop_at = Some(dn);
        s.stop_also = t[1].0;
        planner.search(
            g,
            costs,
            s,
            &PlanSource {
                node: job.free_node,
                offset_m: job.free_offset,
                cost_s: 0.0,
                first_edges: &first[..nf],
                mask: job.mask,
            },
        );
        work += s.work;
        let side = point_side(g, costs, planner, s, &t);
        let (pn, poff) = t[side as usize];
        let mut tmp = [NONE; ROUTE_MAX];
        let n = planner.path(g, costs, s, pn, poff, &mut tmp);
        // CONTRACT 23.38: the point abreast ahead on the frontier's own segment: the route
        // ends there, short of the box held (the kept nodes up to the frontier, which is the
        // last of them).
        let short = n == 1 && t[1].0 != NONE && job.nfix > 0 && tmp[0] == job.free_node;
        if (n >= 2 && tmp[1] == job.node) || short {
            if short {
                job.nfix -= 1;
                job.route[0] = tmp[0];
                job.route_len = 1;
            } else {
                job.route[..n - 1].copy_from_slice(&tmp[1..n]);
                job.route_len = (n - 1) as u8;
            }
            job.side = side;
            job.work = work;
            s.stop_at = None;
            s.stop_also = NONE;
            return;
        }
        job.held = n >= 1;
    }
    let nf = if job.from_lane != NONE {
        first_edges_of(net, job.from_lane, job.skip_movs, &mut first)
    } else {
        0
    };
    s.stop_at = Some(dn);
    s.stop_also = t[1].0;
    planner.search(
        g,
        costs,
        s,
        &PlanSource {
            node: job.node,
            offset_m: job.offset,
            cost_s: job.cost_s,
            first_edges: &first[..nf],
            mask: job.mask,
        },
    );
    work += s.work;
    job.side = point_side(g, costs, planner, s, &t);
    let (pn, poff) = t[job.side as usize];
    job.route_len = planner.path(g, costs, s, pn, poff, &mut job.route) as u8;
    // v1.0 (road types): from a closed road the way out of it (`RoadGraph::open`; counted). No
    // second search with every road type when there is none: it would lead over closed roads.
    job.start_closed = job.route_len > 0 && !g.open(job.node as usize, job.mask);
    job.work = work;
    s.stop_at = None;
    s.stop_also = NONE;
}

/// CONTRACT 23.38 (a): of a stop's two points (`t[1].0 == NONE`: one), the one reached
/// sooner from the search just made; the host's (0) on a tie.
fn point_side(
    g: &crate::rules::RoadGraph,
    costs: &crate::rules::CostTable,
    planner: &dyn crate::rules::RoutePlanner,
    s: &mut crate::rules::PlanScratch,
    t: &[(u32, f32); 2],
) -> u8 {
    if t[1].0 == NONE {
        return 0;
    }
    let a = planner.arrival(g, costs, s, t[0].0, t[0].1);
    let b = planner.arrival(g, costs, s, t[1].0, t[1].1);
    u8::from(b < a)
}

/// How far back from its stop line a signal approach is looked at, m (P1's pressure).
const SIGNAL_APPROACH_M: f32 = 120.0;

/// The road before a signal approach's lane, beyond the plain seams ([`Core::seam_queue`]).
struct SeamQueue {
    /// Vehicles standing, and moving.
    standing: u32,
    moving: u32,
    /// The lane metres looked at.
    length_m: f32,
    /// The vehicle nearest the line, and how many lanes before the approach's it is.
    head: u32,
    head_hops: usize,
}

/// `commit_asks`' marks of one vehicle: a let-in tally to count (asked, in, lapsed), an
/// answer to test, a lane's let-in to consider.
const ASK_NEW: u8 = 1;
const ASK_DONE: u8 = 2;
const ASK_LAPSED: u8 = 4;
const ASK_LET_IN: u8 = 8;
const ASK_ANSWER: u8 = 16;

/// The part of `commit_asks` that is vehicle `w`'s own (its ask, its answer, CONTRACT 27.10's
/// cycle), with `ask` and `answer` its decide's; the marks for the rest. Reads no other
/// vehicle.
fn ask_own(
    w: &mut Veh,
    ask: u32,
    answer: u32,
    net: &Net,
    sig: &[SignalState],
    now: u64,
    lapse: u64,
) -> u8 {
    if w.phase != Phase::Driving {
        w.ask_lane = NONE;
        w.answer = NONE;
        return 0;
    }
    let lane = &net.lanes[w.lane as usize];
    let light = junction::approach_light(net, sig, w.lane);
    w.answer = answer;
    let mut code = if answer != NONE { ASK_ANSWER } else { 0 };
    if w.ask_lane != NONE && w.lane == w.ask_lane {
        w.ask_lane = NONE;
        return code | ASK_DONE;
    }
    if ask == NONE || lane.is_box() {
        w.ask_lane = NONE;
        return code;
    }
    if w.ask_lane != ask {
        w.ask_lane = ask;
        w.ask_tick = now;
        // 0: asked in a green (that green does not count), 1: a light not green seen
        // since, 2: in a green begun since it asked.
        w.ask_green = u8::from(!matches!(light, Some(Light::Green)));
        code |= ASK_NEW;
    }
    // One cycle of the junction ahead: a green of its approach begun and ended since
    // it asked (CONTRACT 27.10: not the green it asked in); where no signal governs it,
    // `ask_lapse_s`.
    let lapsed = match light {
        Some(Light::Green) => {
            if w.ask_green == 1 {
                w.ask_green = 2;
            }
            false
        }
        Some(_) => {
            let ended = w.ask_green == 2;
            w.ask_green = w.ask_green.max(1);
            ended
        }
        None => now - w.ask_tick >= lapse,
    };
    if lapsed {
        w.ask_lane = NONE;
        w.ask_done_node = lane.node;
        return code | ASK_LAPSED;
    }
    code | ASK_LET_IN
}
