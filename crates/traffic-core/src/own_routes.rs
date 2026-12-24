//! E19 (CONTRACT 23.32): the step's own routes in the embedded mode.
//!
//! With the switch on (`EmbeddedStep::set_own_routes`, read at `build_embedded`), a vehicle the
//! host gives with a stop is planned to that stop's point by the full mode's planner (its
//! costs measured on the roads, its re-routes), as a trip with a seat is planned to the seat's
//! point in the full mode. The host keeps the destination: a route it gives with a vehicle is
//! its start only, a route it sends later is taken only as a new stop (23.32 (b), (d), (g)).
//!
//! 23.32 (g), the hold: the host reads a vehicle's next segments at its box entry, and the
//! hand-back is at the frame's end; so a plan never changes the node beyond the junction ahead
//! (the frontier: the first it holds no right for) of a vehicle that can reach that box within
//! one frame. The one exception is a vehicle standing at its line in a lane that does not
//! reach the node named (or a head with no way on, 27.8): it may change it, and then asks for
//! no movement until the change has been handed back (`flag::EMB_ROUTE_HOLD`, cleared at the
//! next `begin_frame`). A vehicle given without any next segment and in reach is held the
//! same way once a plan gives it one.

use traffic_contract::embedded::{Route, RouteHandback, VehicleKey, MAX_NEXT};
use traffic_contract::Place;

use crate::embedded::SentRoute;
use crate::net::Net;
use crate::rules::NONE;
use crate::state::{flag, DriveKey, Phase, PlanJob, Veh, ROUTE_MAX};
use crate::Core;

impl Core {
    /// Vehicle `v` is planned by the step (E19): own routes on and a stop given.
    #[inline]
    pub(crate) fn own_planned(&self, v: &Veh) -> bool {
        self.emb.own_routes && v.flags & flag::EMB_STOP != 0
    }

    /// E19 (23.32 (g)): whether vehicle `i`'s leader on its lane, holding no grant, is silent
    /// for its own route (its changed route not yet handed back, or a plan pending). The
    /// vehicle behind it then asks for no movement out of the lane: the leader keeps its turn.
    /// Otherwise a holder behind a leader re-placed at its line by the host takes the movement
    /// in the frame the leader may not ask, and neither moves again (the 23.29 drive, trips
    /// 3661 and 3726 on lane 803).
    pub(crate) fn own_leader_silent(&self, i: usize) -> bool {
        let lane = self.veh[i].lane;
        let items = self.lists.lane(lane);
        let Some(k) = items.iter().position(|&x| x as usize == i) else {
            return false;
        };
        let Some(&l) = k.checked_sub(1).and_then(|k| items.get(k)) else {
            return false;
        };
        let o = &self.veh[l as usize];
        o.phase == Phase::Driving
            && o.lane == lane
            && o.ncommit == 0
            && self.own_planned(o)
            && o.flags & (flag::EMB_ROUTE_HOLD | flag::NEEDS_PLAN | flag::PLANNING) != 0
    }

    /// The ticks the hold of 23.32 (g) looks ahead: the last whole frame's, or what is left of
    /// this one if longer (at least one tick).
    fn own_frame_ticks(&self) -> u64 {
        let left = if self.emb.win_last != u64::MAX && self.emb.win_last >= self.ticks {
            self.emb.win_last + 1 - self.ticks
        } else {
            0
        };
        self.emb.frame_len.max(left).max(1)
    }

    /// 23.32 (g): vehicle `i` can reach the box of its frontier junction (the first ahead it
    /// holds no right for) within one frame: the distance to that junction's line is no more
    /// than it can drive in a frame from its speed at its full acceleration, up to its top
    /// speed.
    pub(crate) fn own_reach(&self, i: usize) -> bool {
        let v = &self.veh[i];
        if v.lane == NONE {
            return false;
        }
        let net = &self.net;
        let l = &net.lanes[v.lane as usize];
        let mut d = (l.length - v.s).max(0.0);
        if l.is_box() {
            d += net.lanes[net.movements[l.movement as usize].to_lane as usize].length;
        }
        for &m in &v.commits[..v.ncommit as usize] {
            let mv = &net.movements[m as usize];
            d += net.lanes[mv.lane as usize].length + net.lanes[mv.to_lane as usize].length;
        }
        let t = (self.own_frame_ticks() as f64 * self.cfg.tick_s) as f32;
        let ty = &v.trip.vehicle;
        let top = ty.top_speed_m_s.max(v.v);
        let r = (v.v * t + 0.5 * self.accel_of(v).max(0.0) * t * t).min(top * t);
        d <= r
    }

    /// The plan job of a vehicle the step plans for (E19), when its held route has nodes kept
    /// beyond its own (rights held, or the hold of 23.32 (g)); returns false when it plans
    /// from its own node as the full mode does (the caller builds that job), and sets the
    /// job's hold fields either way.
    pub(crate) fn own_job(&self, i: usize, job: &mut PlanJob) -> bool {
        let v = &self.veh[i];
        job.point = true;
        let (pos, len, nc) = (
            v.route_pos as usize,
            v.route_len as usize,
            v.ncommit as usize,
        );
        let f = pos + nc;
        if len == 0 || f >= len {
            // Rights beyond its route's end: nothing to plan from (it keeps its route).
            job.node = NONE;
            return true;
        }
        let reach = self.own_reach(i);
        let fixed_next = reach && f + 1 < len && v.flags & flag::EMB_FREE_NEXT == 0;
        job.entry_hold = reach && !fixed_next;
        let k = nc + usize::from(fixed_next);
        if k == 0 {
            return false;
        }
        let rt = &self.routes[i];
        job.fix[..k].copy_from_slice(&rt[pos..pos + k]);
        job.nfix = k as u8;
        job.node = rt[pos + k];
        job.offset = 0.0;
        job.cost_s = 0.0;
        if fixed_next {
            // Where it would plan from without the hold: its frontier.
            let l = &self.net.lanes[v.lane as usize];
            job.free_node = rt[f];
            if nc == 0 && !l.is_box() {
                job.free_offset = v.s;
                if l.length - v.s < self.p.stop_zone_m {
                    job.free_from_lane = v.lane;
                }
            }
        }
        true
    }

    /// The route of an applied point job: the kept nodes, the nodes before a far start
    /// (27.8), then the route found.
    pub(crate) fn own_apply(&mut self, job: &PlanJob) {
        let i = job.veh as usize;
        let s = &mut self.emb.stats;
        s.own_plans += 1;
        if job.held {
            s.own_plan_held += 1;
        }
        if job.stop_closed {
            s.own_stop_closed += 1;
        }
        if job.start_closed {
            s.own_start_closed += 1;
        }
        if job.route_len == 0 {
            // No way to the stop from here: it keeps its route and tries again later (the
            // host hears of a route that ends away from its stop, 12.4).
            s.own_unreachable += 1;
            if job.npre > 0 && self.lane_rules() & crate::lane_flow::ROLL != 0 {
                self.head_far_failed(i);
                return;
            }
            let retry = self.ticks
                + (self.p.seat_retry_s as f64 / self.cfg.tick_s)
                    .ceil()
                    .max(1.0) as u64;
            let w = &mut self.veh[i];
            w.flags &= !flag::REROUTE;
            w.retry_tick = retry;
            return;
        }
        let v = self.veh[i];
        let (pos, len) = (v.route_pos as usize, v.route_len as usize);
        let f = pos + v.ncommit as usize;
        let old_next = if f + 1 < len {
            self.routes[i][f + 1]
        } else {
            NONE
        };
        let mut route = [NONE; ROUTE_MAX];
        let mut n = 0usize;
        for &x in job.fix[..job.nfix as usize]
            .iter()
            .chain(job.pre[..job.npre as usize].iter())
            .chain(job.route[..job.route_len as usize].iter())
        {
            if n == ROUTE_MAX {
                break;
            }
            route[n] = x;
            n += 1;
        }
        // A safety net (counted; 0 in the readings): the plan no longer starts with the nodes
        // the vehicle holds (a right granted on its old route after the job was built, or a
        // node passed); it plans again.
        let nc = v.ncommit as usize;
        if pos + nc >= len || n <= nc || route[..=nc] != self.routes[i][pos..=pos + nc] {
            self.emb.stats.own_plan_stale += 1;
            self.veh[i].flags |= flag::NEEDS_PLAN;
            return;
        }
        let new_next = {
            let k = f - pos + 1;
            if k < n {
                route[k]
            } else {
                NONE
            }
        };
        // 23.33's report: plans that send the vehicle round a loop on a segment whose lanes
        // are shorter than the vehicle (both directions of it on the route).
        let len_m = v.trip.vehicle.length_m;
        if (0..n).any(|a| {
            let x = route[a];
            x != NONE
                && self
                    .net
                    .node_length
                    .get(x as usize)
                    .is_some_and(|&l| l < len_m)
                && route[a + 1..n].contains(&(x ^ 1))
        }) {
            self.emb.stats.own_short_loops += 1;
        }
        // CONTRACT 23.38 (a): the point the plan ends at, of a stop of two.
        let (dest_node, dest_off) = if job.stops[1].0 != NONE {
            job.stops[job.side as usize]
        } else {
            (v.dest_node, v.dest_off)
        };
        if job.stops[1].0 != NONE {
            if let Some(x) = self.emb.stop2.get_mut(i) {
                x.side = job.side;
            }
            if job.side == 1 {
                self.emb.stats.own_plans_across += 1;
            }
        }
        let cut = n == ROUTE_MAX && route[ROUTE_MAX - 1] != dest_node;
        let changed = new_next != old_next;
        let w = &mut self.veh[i];
        w.dest_node = dest_node;
        w.dest_off = dest_off;
        w.route_len = n as u8;
        w.route_pos = 0;
        w.turn_ix = u8::MAX;
        w.plan_tick = self.ticks;
        w.flags &= !(flag::NEEDS_PLAN
            | flag::REROUTE
            | flag::EDIT_REPLAN
            | flag::DENIED
            | flag::ROUTE_CUT
            | flag::EMB_FREE_NEXT
            | flag::EMB_END_SEEN);
        if cut {
            w.flags |= flag::ROUTE_CUT;
        }
        if changed && job.entry_hold {
            w.flags |= flag::EMB_ROUTE_HOLD;
        }
        if job.head && w.head_plan_tick == u64::MAX {
            w.head_plan_tick = self.ticks;
        }
        self.routes[i] = route;
        self.emb_route_forget(i);
        self.drive_keys[i] = DriveKey::STALE;
        self.drop_stale_change(i);
        // `lane_flow::AGAIN`: the plan from its lane still leads into the dead chain: the next
        // starts from where that lane leads (27.8's memory, as a plan of the full mode).
        let lane = v.lane;
        if job.head && nc == 0 && n > 1 && {
            let c = self.ctx();
            crate::follow::chain_wrong(&c, i, lane, route[1])
                || crate::follow::dead_after_ask(&c, i, route[1])
        } {
            self.head_check(i, lane);
        }
        let s = &mut self.emb.stats;
        if changed {
            s.own_next_changed += 1;
            if job.entry_hold {
                s.own_free_next += 1;
            }
        }
    }

    /// E19, 23.32 (b), (d), (g): a route the host gives for vehicle `i` (a frame's refresh, a
    /// cache hit's record, `set_route`, a kept relocation) when the routes are the step's own.
    /// Returns true when it is taken only as a stop (the vehicle is the step's): a new stop
    /// is planned to at once; the same stop changes nothing but its road types. False: the vehicle keeps the
    /// host's routes (no stop given before), and the route is applied as before.
    pub(crate) fn own_route_given(&mut self, i: usize, route: &Route) -> bool {
        let v = &self.veh[i];
        if !self.emb.own_routes {
            return false;
        }
        if v.flags & flag::EMB_STOP == 0 {
            return self.own_stop_given_later(i, route);
        }
        // The host cleared the stop (23.32 (h), 23.34): the vehicle keeps the host's routes
        // from now on, its hold at the old stop released; applied as a host route.
        let Some(st) = route.stop else {
            return false;
        };
        if st.segment as usize >= self.net.segment_ids.len() {
            self.emb.stats.own_routes_ignored += 1;
            return true;
        }
        let dn = Net::node_of(st.segment as usize, st.direction);
        let back = Self::emb_back_m(&v.trip.vehicle);
        let doff = st.offset_m + back;
        // CONTRACT 23.38 (a): the point abreast in the other direction.
        let alt = if st.either_direction {
            self.emb_across(dn, st.offset_m).map(|o| o + back)
        } else {
            None
        };
        if let Some(r) = self.emb.reach.get_mut(i) {
            *r = st.reach_before_m;
        }
        if self.emb_same_stop(i, dn, doff, alt) {
            self.emb.stats.own_routes_ignored += 1;
            // The bits of its road types follow `Network::road_types`: a road of a new type, or
            // the last of one gone, numbers them again. Its old set would name other types in
            // the new network: it takes the new one and plans under it. On its stop's road
            // there is nothing left to plan (a plan asked for would only keep it from its stop,
            // `on_stop_stretch`).
            if self.emb.mask.get(i).is_some_and(|&m| m != st.road_types) {
                self.emb.mask[i] = st.road_types;
                if !crate::tick::on_stop_stretch(&self.net, &self.veh[i]) {
                    let w = &mut self.veh[i];
                    w.flags |= flag::NEEDS_PLAN;
                    w.retry_tick = 0;
                    self.drive_keys[i] = DriveKey::STALE;
                }
            }
            return true;
        }
        // E20 (23.34 (c)): held at its old stop, it drives on.
        self.emb_arr_clear(i);
        // A new stop is real (the trip's destination changed): planned to at once, from its
        // frontier (a box vehicle from its fixed exit), with its own road types.
        if let Some(m) = self.emb.mask.get_mut(i) {
            *m = st.road_types;
        }
        let w = &mut self.veh[i];
        w.dest_node = dn;
        w.dest_off = doff;
        w.flags |= flag::NEEDS_PLAN;
        w.flags &= !(flag::EMB_END_SEEN | flag::ROUTE_CUT);
        w.retry_tick = 0;
        self.emb_set_stop2(i, doff, alt);
        self.emb_pass_reset(i);
        self.emb_route_forget(i);
        self.drive_keys[i] = DriveKey::STALE;
        self.emb.stats.own_new_stops += 1;
        true
    }

    /// CONTRACT 23.39 (a): a stop given to vehicle `i`, which had none (a frame's route, a
    /// cache hit's record, `set_route`, a kept relocation): the host's route is applied as it
    /// is (what the vehicle drives on until its plan is made), and from now on the vehicle is
    /// one the step plans, as one placed with its stop (`own_placed`): it plans at once with
    /// its stop's road types, and its route is handed back afresh. A route that ends short of
    /// the stop is cut (planned again at its end, not ended there). Returns false (applied by
    /// the caller as a host route) when no stop is given.
    fn own_stop_given_later(&mut self, i: usize, route: &Route) -> bool {
        let Some(st) = route.stop else {
            return false;
        };
        if st.segment as usize >= self.net.segment_ids.len() {
            return false;
        }
        let c = self.emb_route_calc(i, route);
        self.emb_refresh_route(i, &c, false);
        if c.ok {
            self.emb_route_remember(i, route);
        }
        if self.veh[i].flags & flag::EMB_STOP == 0 {
            return true;
        }
        if let Some(m) = self.emb.mask.get_mut(i) {
            *m = st.road_types;
        }
        if let Some(x) = self.emb.route_sent.get_mut(i) {
            *x = SentRoute::default();
        }
        let len = self.veh[i].route_len as usize;
        let short = len == 0 || self.routes[i][len - 1] != self.veh[i].dest_node;
        let w = &mut self.veh[i];
        w.flags |= flag::NEEDS_PLAN;
        w.flags &= !flag::EMB_END_SEEN;
        if short {
            w.flags |= flag::ROUTE_CUT;
        }
        w.retry_tick = 0;
        self.emb_route_forget(i);
        self.drive_keys[i] = DriveKey::STALE;
        self.emb.stats.own_stops_given_later += 1;
        true
    }

    /// `EmbeddedStep::route_again` (CONTRACT 23.38 (f)): vehicle `i`'s whole route is handed
    /// back again by the next `route_changes`, changed or not.
    pub(crate) fn own_route_again(&mut self, i: usize) -> bool {
        if !self.emb.own_routes || !self.own_planned(&self.veh[i]) {
            return false;
        }
        let Some(x) = self.emb.route_sent.get_mut(i) else {
            return false;
        };
        *x = SentRoute::default();
        self.emb.stats.own_routes_again += 1;
        true
    }

    /// E19: a vehicle placed by the host (a put, a take-over's record not kept from the
    /// cache) with its routes the step's own: its given route is its start; it plans at once;
    /// its segments are handed back in its first frame (23.32 (h)), changed or not.
    pub(crate) fn own_placed(&mut self, i: usize, route: &Route) {
        if !self.emb.own_routes {
            return;
        }
        if self.veh[i].flags & flag::EMB_STOP != 0 {
            self.veh[i].flags |= flag::NEEDS_PLAN;
            self.veh[i].retry_tick = 0;
        }
        if let Some(x) = self.emb.route_sent.get_mut(i) {
            *x = SentRoute::default();
        }
        if let Some(m) = self.emb.mask.get_mut(i) {
            *m = route.stop.map_or(u64::MAX, |st| st.road_types);
        }
    }

    /// The segments of vehicle `i` from its hand-back place (23.32 (h)): the place's segment
    /// (a box: the segment it came from, then its exit's), then its route's; at most the
    /// host's record length. Returns the place's node (a box: its exit's; `NONE`: none), the
    /// count written, and whether the list reaches the stop's node.
    pub(crate) fn own_segments(&self, i: usize, out: &mut [u32; MAX_NEXT]) -> (u32, u8, bool) {
        let cap = (self.emb.record_len as usize).min(MAX_NEXT);
        let net = &self.net;
        let mut n = 0usize;
        let mut last = NONE;
        let mut push = |node: u32, n: &mut usize, last: &mut u32| {
            if *n < cap && node != NONE {
                out[*n] = net.node_segment[node as usize];
                *n += 1;
                *last = node;
            }
        };
        let base = match self.emb_place_of(i) {
            Place::Road {
                segment, direction, ..
            } if (segment as usize) < net.segment_ids.len() => {
                let b = Net::node_of(segment as usize, direction);
                push(b, &mut n, &mut last);
                b
            }
            Place::Box { junction, turn, .. } => {
                let m = self.emb_mov(junction, turn);
                if m == NONE {
                    return (NONE, 0, false);
                }
                let mv = &net.movements[m as usize];
                let exit = net.lanes[mv.to_lane as usize].node;
                push(net.lanes[mv.from_lane as usize].node, &mut n, &mut last);
                push(exit, &mut n, &mut last);
                exit
            }
            _ => return (NONE, 0, false),
        };
        let v = &self.veh[i];
        let len = v.route_len as usize;
        if len > 0 {
            let rt = &self.routes[i][..len];
            let pos = (v.route_pos as usize).min(len - 1);
            match (0..=pos).rev().find(|&k| rt[k] == base) {
                Some(k) => {
                    for &x in &rt[k + 1..] {
                        push(x, &mut n, &mut last);
                    }
                }
                None => {
                    // The place is behind the held route's first node (planned since the front
                    // passed it): the node between, if any, then the route.
                    let (_, _, mid) = self.emb_back_trace(i);
                    if mid != NONE && mid != base && mid != rt[0] {
                        push(mid, &mut n, &mut last);
                    }
                    for &x in rt {
                        push(x, &mut n, &mut last);
                    }
                }
            }
        }
        (base, n as u8, last == v.dest_node)
    }

    /// `EmbeddedStep::route_changes`.
    pub(crate) fn own_route_changes(&mut self, out: &mut Vec<RouteHandback>) {
        if !self.emb.own_routes {
            return;
        }
        let cap = self.emb.record_len;
        for k in 0..self.lists.order.len() {
            let i = self.lists.order[k] as usize;
            let v = &self.veh[i];
            if v.phase != Phase::Driving
                || v.flags & (flag::EMB_HOST_MOVED | flag::EMB_STOP) != flag::EMB_STOP
            {
                continue;
            }
            let mut segs = [NONE; MAX_NEXT];
            let (base, n, at_stop) = self.own_segments(i, &mut segs);
            if base == NONE {
                continue;
            }
            let new = SentRoute { base, len: n, segs };
            let Some(sent) = self.emb.route_sent.get_mut(i) else {
                continue;
            };
            if *sent == new {
                continue;
            }
            *sent = new;
            // 23.32 (h), the host's checks: the first segment is the place's (a box: the one
            // it came from); a list shorter than the record ends at the stop.
            let first = match self.emb_place_of(i) {
                Place::Road { segment, .. } => segment,
                Place::Box { junction, turn, .. } => {
                    let m = self.emb_mov(junction, turn);
                    let from = self.net.movements[m as usize].from_lane;
                    self.net.node_segment[self.net.lanes[from as usize].node as usize]
                }
                _ => NONE,
            };
            if n == 0 || segs[0] != first {
                self.emb.stats.own_out_first_not_here += 1;
            }
            if n < cap && !at_stop {
                self.emb.stats.own_out_short_not_at_stop += 1;
            }
            self.emb.stats.own_routes_out += 1;
            let key = self.emb.key[i];
            out.push(RouteHandback {
                key: VehicleKey {
                    slot: (key >> 32) as u32,
                    stamp: key as u32,
                },
                trip: self.veh[i].trip.trip,
                next: segs,
                len: n,
            });
        }
    }
}

/// The plan of a vehicle a take-over let go whose trip has a record in it (a miss), kept for
/// the record's placing (`Emb::keep`, by the record's index; valid for `Emb::keep_stamp`).
#[derive(Clone, Copy, Debug)]
pub(crate) struct KeptPlan {
    stamp: u64,
    route: [u32; ROUTE_MAX],
    len: u8,
    pos: u8,
    dest_node: u32,
    dest_off: f32,
    /// CONTRACT 23.38: the stop's two points (`[1].0 == NONE`: one) and the one planned to.
    stops: [(u32, f32); 2],
    side: u8,
    /// The road types it was made under (`Emb::mask`).
    mask: u64,
    plan_tick: u64,
    cut: bool,
}

impl Default for KeptPlan {
    fn default() -> Self {
        Self {
            stamp: 0,
            route: [NONE; ROUTE_MAX],
            len: 0,
            pos: 0,
            dest_node: NONE,
            dest_off: 0.0,
            stops: [(NONE, 0.0); 2],
            side: 0,
            mask: u64::MAX,
            plan_tick: 0,
            cut: false,
        }
    }
}

impl Core {
    /// The node a vehicle's place stands for on its route: its lane's, or in a box its exit's.
    fn own_place_node(&self, v: &Veh) -> u32 {
        let l = &self.net.lanes[v.lane as usize];
        if l.is_box() {
            self.net.lanes[self.net.movements[l.movement as usize].to_lane as usize].node
        } else {
            l.node
        }
    }

    /// The cost item (2026-12-08): vehicle `i`, let go by this take-over, has the record `k`
    /// in it (a miss of the same trip): its plan is kept for the record's placing.
    pub(crate) fn own_save_plan(&mut self, i: usize, k: usize) {
        if !self.emb.own_routes || k >= self.emb.keep.len() {
            return;
        }
        let v = &self.veh[i];
        if v.flags & flag::EMB_STOP == 0 || v.route_len == 0 {
            return;
        }
        let stops = self.emb_stop_pair(i);
        let side = self.emb.stop2.get(i).map_or(0, |x| x.side);
        let v = &self.veh[i];
        self.emb.keep[k] = KeptPlan {
            stamp: self.emb.keep_stamp,
            route: self.routes[i],
            len: v.route_len,
            pos: v.route_pos,
            dest_node: v.dest_node,
            dest_off: v.dest_off,
            stops,
            side,
            mask: self.emb.mask.get(i).copied().unwrap_or(u64::MAX),
            plan_tick: v.plan_tick,
            cut: v.flags & flag::ROUTE_CUT != 0,
        };
    }

    /// The cost item (2026-12-08): a take-over's miss `k` placed as vehicle `i`. If the step
    /// held a plan for the same trip, with the same stop, and the vehicle's place is still on
    /// it, the vehicle keeps that plan, trimmed to where it is (the occurrence of its place's
    /// node nearest to where the plan had it), and plans nothing; else it plans as placed.
    pub(crate) fn own_keep_plan(&mut self, i: usize, k: usize) {
        if !self.emb.own_routes || k >= self.emb.keep.len() {
            return;
        }
        let kp = self.emb.keep[k];
        let v = self.veh[i];
        // CONTRACT 23.38: a stop of two points is the same by both (the vehicle placed has the
        // host's; the plan kept may end at the other).
        let stops = self.emb_stop_pair(i);
        let same = if kp.stops[1].0 == NONE && stops[1].0 == NONE {
            v.dest_node == kp.dest_node && v.dest_off.to_bits() == kp.dest_off.to_bits()
        } else {
            // 23.39 (c): whichever of its two points the record names.
            self.emb_same_pair(&kp.stops, &stops)
        };
        if kp.stamp != self.emb.keep_stamp || v.flags & flag::EMB_STOP == 0 || !same {
            return;
        }
        let node = self.own_place_node(&v);
        let (len, pos) = (kp.len as usize, (kp.pos as usize).min(kp.len as usize - 1));
        let mut at = None;
        for d in 0..len {
            if pos + d < len && kp.route[pos + d] == node {
                at = Some(pos + d);
                break;
            }
            if d > 0 && d <= pos && kp.route[pos - d] == node {
                at = Some(pos - d);
                break;
            }
        }
        let Some(j) = at else {
            return;
        };
        let mut route = [NONE; ROUTE_MAX];
        route[..len - j].copy_from_slice(&kp.route[j..len]);
        self.routes[i] = route;
        if kp.stops[1].0 != NONE {
            if let Some(x) = self.emb.stop2.get_mut(i) {
                x.side = kp.side;
            }
        }
        let w = &mut self.veh[i];
        w.dest_node = kp.dest_node;
        w.dest_off = kp.dest_off;
        w.route_len = (len - j) as u8;
        w.route_pos = 0;
        w.turn_ix = u8::MAX;
        w.plan_tick = kp.plan_tick;
        w.retry_tick = 0;
        w.flags &= !(flag::NEEDS_PLAN | flag::ROUTE_CUT);
        if kp.cut {
            w.flags |= flag::ROUTE_CUT;
        }
        // Made under another set of road types than its stop has now (`own_route_given`): it
        // drives on along it and plans again.
        if self.emb.mask.get(i).is_some_and(|&m| m != kp.mask)
            && !crate::tick::on_stop_stretch(&self.net, &self.veh[i])
        {
            self.veh[i].flags |= flag::NEEDS_PLAN;
        }
        self.emb_route_forget(i);
        self.drive_keys[i] = DriveKey::STALE;
        self.emb.stats.own_plans_kept += 1;
    }
}
