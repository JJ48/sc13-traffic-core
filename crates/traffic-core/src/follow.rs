//! The compute phase for one vehicle: what is ahead on its path, the following law, the
//! bounds and the safety cap, the request at its frontier, the lane change it wants.
//! Pure: reads the state the previous tick left, writes only its own [`Next`].

use traffic_contract::{Control, Place};

use crate::net::Net;
use crate::pool::SyncPtr;
use crate::rules::following::free_speed;
use crate::rules::{FollowInput, FollowingLaw, SignalState, NONE};
use crate::state::{
    flag, why, DriveKey, ExitTable, Lists, Next, Phase, Veh, CLASSIC_COMMITS, MAX_COMMITS,
    ROUTE_MAX,
};
use crate::StepParams;

/// Read-only view for the compute phase.
pub struct Ctx<'a> {
    pub net: &'a Net,
    pub veh: &'a [Veh],
    pub routes: &'a [[u32; ROUTE_MAX]],
    pub lists: &'a Lists,
    pub p: &'a StepParams,
    pub law: &'a dyn FollowingLaw,
    pub tick_s: f32,
    pub tick: u64,
    /// E8: the embedded mode's exit-lane tables, per slot (empty in the full mode).
    pub exits: &'a [ExitTable],
    /// The embedded mode: per slot, the place the host gave last (empty in the full mode).
    pub given_place: &'a [Place],
    /// F1 (CONTRACT 24.2, diagnostics): when set, `drive` writes there, per slot, the vehicle
    /// it followed and whether nothing held it (`audit::SpeedAudit::tap`).
    pub audit: Option<&'a SyncPtr<[u32; 3]>>,
    /// E10 step 1 (diagnostics): when set, `drive` writes there, per slot, the class of this
    /// vehicle-tick (`classes`).
    pub classes: Option<&'a SyncPtr<[u32; 2]>>,
    /// The flow pack is off (`Core::flow_on`; by default in the embedded mode, which
    /// keeps its behaviour bit-identical).
    pub flow_off: bool,
    pub sig: &'a [SignalState],
    /// The lane-flow rules in force (`crate::lane_flow`'s bits; 0 without the flow pack).
    pub rules: u8,
}

impl Ctx<'_> {
    /// Whether lane-flow rule `r` runs for a vehicle on road lane `lane`: its approach shows
    /// green.
    #[inline]
    fn on_green(&self, r: u8, lane: u32) -> bool {
        self.rules & r != 0
            && crate::junction::approach_light(self.net, self.sig, lane)
                == Some(traffic_contract::Light::Green)
    }
}

/// CONTRACT 27.14 (i): whether nothing at the end of road lane `lane` stops its vehicles as
/// such: its approach shows green, or has no light, no stop and no yield.
pub(crate) fn runs_free(net: &Net, sig: &[SignalState], lane: u32) -> bool {
    use traffic_contract::Control::{Merge, Priority, Uncontrolled};
    match crate::junction::approach_light(net, sig, lane) {
        Some(l) => l == traffic_contract::Light::Green,
        None => matches!(
            net.node_control[net.lanes[lane as usize].node as usize],
            Merge | Priority | Uncontrolled
        ),
    }
}

/// B3's short link: a next node whose lanes are shorter than this (m, on average).
const SHORT_LINK_M: f32 = 55.0;

/// The highest speed at the end of the tick from which the vehicle can still stop behind
/// what is ahead even if that brakes at its own limit (the leader's guarantee). `gap`:
/// front to obstacle; `v_lead`, `b_lead`: the obstacle's speed and braking; `v`, `b`: own
/// speed and braking; `tau`: the tick; `s_min`: spacing to keep when both stand.
/// Travel this tick is `(v + v') / 2 * tau`, then stopping takes `v'^2 / (2 b)`.
pub fn safe_speed(gap: f32, v_lead: f32, b_lead: f32, v: f32, b: f32, tau: f32, s_min: f32) -> f32 {
    let g = gap + v_lead * v_lead / (2.0 * b_lead.max(1e-4)) - s_min;
    if g <= 0.0 {
        return 0.0;
    }
    let b = b.max(1e-4);
    let disc = tau * tau / 4.0 + (2.0 / b) * (g - v * tau / 2.0);
    if disc <= 0.0 {
        return 0.0;
    }
    (b * (disc.sqrt() - tau / 2.0)).max(0.0)
}

/// CONTRACT 22.6 (0.28): the law's standing distance. The furthest a vehicle standing short
/// of an obstacle stays standing (the law gives it no speed): a vehicle that stopped for a line
/// stands at most this (plus `line_margin_m`) before it. Probed once, at the extremes of the
/// vehicles' acceleration, braking and desired speed (CONTRACT 2.5), the largest found;
/// `f32::INFINITY` never (60 m at most).
pub fn law_standing_gap(law: &dyn FollowingLaw, tick_s: f32) -> f32 {
    let mut worst = 0.0f32;
    for &(accel, braking, v_desired) in &[
        (0.04, 0.09, 2.0),
        (0.04, 0.13, 5.0),
        (0.07, 0.09, 5.0),
        (0.07, 0.13, 2.0),
        (0.055, 0.11, 3.5),
    ] {
        let stands = |gap: f32| {
            law.next_speed(&FollowInput {
                tick_s,
                v: 0.0,
                v_desired,
                accel,
                braking,
                gap,
                v_lead: 0.0,
                lead_braking: braking,
            }) <= 0.0
        };
        let (mut lo, mut hi) = (0.0f32, 60.0f32);
        if stands(hi) {
            return hi;
        }
        for _ in 0..40 {
            let mid = 0.5 * (lo + hi);
            if stands(mid) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        worst = worst.max(hi);
    }
    worst
}

/// Metres travelled in a tick from `v` to `v2`: linear in speed, except that a vehicle that
/// stops within the tick stops at braking `b` and stands for the rest of it.
pub fn travel(v: f32, v2: f32, b: f32, tau: f32) -> f32 {
    if v2 <= 0.0 && v < b * tau {
        v * v / (2.0 * b.max(1e-4))
    } else {
        0.5 * (v + v2) * tau
    }
}

/// True if a vehicle with speed `v`, braking `b` can follow a leader `gap` ahead at
/// `v_lead`, `b_lead` without braking harder than `b` (the insertion test for lane changes
/// and launches).
pub fn gap_is_safe(
    gap: f32,
    v_lead: f32,
    b_lead: f32,
    v: f32,
    b: f32,
    tau: f32,
    s_min: f32,
) -> bool {
    gap >= s_min
        && gap + v_lead * v_lead / (2.0 * b_lead.max(1e-4)) - v * v / (2.0 * b.max(1e-4)) - v * tau
            >= s_min
}

#[derive(Clone, Copy, Debug)]
struct Ahead {
    slot: u32,
    gap: f32,
    v: f32,
    b: f32,
    len: f32,
}

impl Ahead {
    const NONE: Ahead = Ahead {
        slot: NONE,
        gap: f32::INFINITY,
        v: 0.0,
        b: 1.0,
        len: 0.0,
    };
    fn of(v: &Veh, slot: u32, gap: f32) -> Ahead {
        Ahead {
            slot,
            gap,
            v: v.v,
            b: v.trip.vehicle.braking_m_s2,
            len: v.trip.vehicle.length_m,
        }
    }
}

impl Lists {
    pub fn lane(&self, lane: u32) -> &[u32] {
        &self.lane_items
            [self.lane_off[lane as usize] as usize..self.lane_off[lane as usize + 1] as usize]
    }
}

/// How many turns without length [`host_behind`] looks back over.
const SEAMS_BACK: u32 = 3;

/// The road lane a place (`node`, lane number `no`) is on, if `lane` is that lane or is reached
/// from it over at most `hops` turns without length (`embedded::IN_PLACE_M`) one after another:
/// that lane, the metres from its start to the start of `lane` (the shortest way), and the hops
/// left.
fn seams_back(net: &Net, lane: u32, node: u32, no: u8, hops: u32) -> Option<(u32, f32, u32)> {
    let l = &net.lanes[lane as usize];
    if l.node == node && l.lane_no == no {
        return Some((lane, 0.0, hops));
    }
    let hops = hops.checked_sub(1)?;
    let ways = net.movements_into(lane).iter().filter_map(|&m| {
        let mv = &net.movements[m as usize];
        if net.lanes[mv.lane as usize].length > crate::embedded::IN_PLACE_M {
            return None;
        }
        let (at, d, left) = seams_back(net, mv.from_lane, node, no, hops)?;
        Some((at, d + net.lanes[mv.from_lane as usize].length, left))
    });
    ways.min_by(|a, b| a.1.total_cmp(&b.1))
}

/// CONTRACT 23.33: whether the host has vehicle `x` behind vehicle `me`, whose front is past its
/// lane's line (`flag::EMB_OVER_LINE`), whatever the step's lists say: the host gave `me` on that
/// lane or, that lane being short, on one before it that joins it by turns without length; `x` on
/// the same lane as `me` at a smaller offset, or on one before it in the same way; and `x`'s
/// position now is still behind. A front carried into the box ahead is there in the step only; the
/// host keeps that vehicle behind this one, so waiting for it is a certain lock. `ahead`: how far
/// `x`'s front is past `me`'s along the path, in metres (negative: behind it). A vehicle the host
/// gave in the box, or one that has driven on since it was given, is not behind.
pub(crate) fn host_behind(
    net: &Net,
    given: &[Place],
    veh: &[Veh],
    me: usize,
    x: usize,
    ahead: f32,
) -> bool {
    let on_road = |i: usize| match given.get(i) {
        Some(&Place::Road {
            segment,
            direction,
            lane,
            offset_m,
        }) => Some((Net::node_of(segment as usize, direction), lane, offset_m)),
        _ => None,
    };
    let (Some((node, no, mine)), Some((its_node, its_no, its))) = (on_road(me), on_road(x)) else {
        return false;
    };
    let back = |i: usize| crate::Core::emb_back_m(&veh[i].trip.vehicle);
    if x == me || ahead - back(x) + back(me) >= 0.0 {
        return false;
    }
    seams_back(net, veh[me].lane, node, no, SEAMS_BACK)
        .and_then(|(lane, _, hops)| seams_back(net, lane, its_node, its_no, hops))
        .is_some_and(|(_, before, _)| its - before < mine)
}

/// The vehicle that last left `lane` by its end, if it is still driving and `to_end`
/// (metres from here to the lane's end) plus what it drove since is within the horizon.
/// `mine`: the movement this vehicle holds out of `lane` (or `NONE`): a vehicle whose rear
/// has left the lane by another movement that does not conflict with it is not ahead on its
/// path (the grants let both boxes be used at once), in that box or anywhere after it
/// (CONTRACT 24.6, F2 step 3B': the movement it left by is kept with it, `last_exit_mov`).
fn last_exit_gap(c: &Ctx, lane: u32, to_end: f32, mine: u32) -> Option<Ahead> {
    let (l, driven) = c.lists.exit_leader(c.veh, lane)?;
    let lv = &c.veh[l as usize];
    if driven >= c.p.horizon_m {
        return None;
    }
    if mine != NONE && driven >= lv.trip.vehicle.length_m {
        let ln = &c.net.lanes[lv.lane as usize];
        let theirs = if c.lists.last_exit_mov[lane as usize] != NONE {
            c.lists.last_exit_mov[lane as usize]
        } else if ln.is_box() {
            ln.movement
        } else {
            lv.rear_mov
        };
        if theirs != NONE
            && theirs != mine
            && c.net.movements[theirs as usize].from_lane == lane
            && !c.net.conflicts_of(mine).contains(&theirs)
        {
            return None;
        }
    }
    let gap = to_end + driven - lv.trip.vehicle.length_m;
    (gap < c.p.horizon_m).then(|| Ahead::of(lv, l, gap))
}

/// CONTRACT 11.9: the nearest vehicle ahead on the shared start of another movement out of
/// the lane this vehicle leaves: that vehicle's rear has not passed where the two curves
/// split, nor this one's front its own split. The gap is along the shared path (the box's
/// start is 0). In a box, the lane it came from; on a lane (24.6, `shared_on_lane`, within
/// `horizon_m` of its end), the movement the record fixes (`record_movement`): a grant is not
/// in the embedded mode's record, and the next frame from the record alone must equal (18.24).
fn shared_ahead(c: &Ctx, me: &Veh, i: usize) -> Option<Ahead> {
    let net = c.net;
    let cur = &net.lanes[me.lane as usize];
    let (m, s_me) = if cur.is_box() {
        (cur.movement, me.s)
    } else if c.p.shared_on_lane && cur.length - me.s <= c.p.horizon_m {
        let m = record_movement(c, me, i);
        if m == NONE {
            return None;
        }
        (m, me.s - cur.length)
    } else {
        return None;
    };
    let from = net.movements[m as usize].from_lane;
    let mut best: Option<Ahead> = None;
    for &o in net.movements_of_lane(from) {
        if o == m || s_me >= net.split_m(m, o) {
            continue;
        }
        let split_o = net.split_m(o, m);
        for &t in c.lists.lane(net.movements[o as usize].lane) {
            let tv = &c.veh[t as usize];
            let rear = tv.s - tv.trip.vehicle.length_m;
            if rear >= split_o || tv.s <= s_me {
                continue;
            }
            let gap = (rear - s_me).max(0.0);
            if best.is_none_or(|b| gap < b.gap) {
                best = Some(Ahead::of(tv, t, gap));
            }
        }
    }
    best
}

/// CONTRACT 24.6 with 11.9: the movement vehicle `i` on a road lane takes out of it, from the
/// record alone: the host's exit-lane table, else the route's next node and the lane (the
/// request's own choice); `NONE` at the route's end or when the lane has none toward it.
fn record_movement(c: &Ctx, me: &Veh, i: usize) -> u32 {
    let (ix, len) = (me.route_pos as usize, me.route_len as usize);
    if ix + 1 >= len {
        return NONE;
    }
    let route = &c.routes[i];
    let next = route[ix + 1];
    let m = table_movement(c.net, c.exits, me, i, me.lane, next);
    if m != NONE {
        return m;
    }
    choose_movement_to(c.net, c.p, me, me.lane, &route[..len], ix + 1)
}

/// E8: the movement the host's exit-lane table of vehicle `i` names from `lane` toward
/// `next`, or `NONE` (no table, another direction or next node, or no entry for the lane).
#[inline]
pub fn table_movement(
    net: &Net,
    exits: &[ExitTable],
    v: &Veh,
    i: usize,
    lane: u32,
    next: u32,
) -> u32 {
    if v.flags & flag::EMB_EXIT_TABLE == 0 {
        return NONE;
    }
    let (Some(t), Some(l)) = (exits.get(i), net.lanes.get(lane as usize)) else {
        return NONE;
    };
    if l.node != t.from || next != t.to {
        return NONE;
    }
    t.mov.get(l.lane_no as usize).copied().unwrap_or(NONE)
}

/// The movement from `lane` to `next` (preferring one whose exit lane can turn to `next2`),
/// or `NONE`. With CONTRACT 27.1 on (`Net::mov_named_exit`), first the one whose exit lane
/// is nearest the lane's named exit lane; the turn to `next2` only breaks ties.
pub fn choose_movement(net: &Net, lane: u32, next: u32, next2: u32) -> u32 {
    choose_movement_where(net, lane, next, next2, None, |_| true)
}

/// [`choose_movement`] toward `route[k]` with the route after it known: the lane its exit lane
/// needs is that of the next real turn, beyond the plain seams ([`changes_to_turn`]).
fn choose_movement_on(net: &Net, lane: u32, route: &[u32], k: usize) -> u32 {
    let next2 = route.get(k + 1).copied().unwrap_or(NONE);
    choose_movement_where(net, lane, route[k], next2, Some((route, k + 1)), |_| true)
}

/// [`choose_movement`] among the movements `keep` accepts; `on`: the route and the index in it
/// of `next2`, as [`choose_movement_on`].
fn choose_movement_where(
    net: &Net,
    lane: u32,
    next: u32,
    next2: u32,
    on: Option<(&[u32], usize)>,
    keep: impl Fn(u32) -> bool,
) -> u32 {
    let mut best = NONE;
    let mut best_score = i32::MIN;
    for &m in net.movements_of_lane(lane) {
        let mv = &net.movements[m as usize];
        if net.edge_to[mv.edge as usize] != next || !keep(m) {
            continue;
        }
        let mut score = 0;
        if next2 != NONE
            && net
                .movements_of_lane(mv.to_lane)
                .iter()
                .any(|&m2| net.edge_to[net.movements[m2 as usize].edge as usize] == next2)
        {
            score = 1;
        }
        if let Some(&named) = net
            .mov_named_exit
            .get(m as usize)
            .filter(|&&n| n != crate::rules::lane_use::UNNAMED)
        {
            let d = net.lanes[mv.to_lane as usize].lane_no.abs_diff(named);
            score -= 2 * d as i32;
        }
        if net.needed_exit && next2 != NONE {
            // `lane_flow::ENTER`: the fewest changes first, the pairing of 27.1 among those.
            let n = match on {
                Some((route, k)) => changes_to_turn(net, mv.to_lane, route, k),
                None => changes_to(net, mv.to_lane, next2),
            };
            score -= 64 * i32::from(n.min(AHEAD_LANES as u8));
        }
        if score > best_score {
            best_score = score;
            best = m;
        }
    }
    best
}

/// The kerb lane of `node` (its highest lane number), or `NONE`.
pub fn kerb_lane_of(net: &Net, node: u32) -> u32 {
    let n = net.node_lanes[node as usize];
    if n == 0 {
        NONE
    } else {
        net.lane_of(node, n - 1)
    }
}

/// A movement from `lane` that enters node `next` in its kerb lane, or in its innermost lane
/// for a crosser (`inner`, CONTRACT 22.14), or `NONE`.
pub fn stop_movement(net: &Net, lane: u32, next: u32, inner: bool) -> u32 {
    let kl = if inner {
        net.lane_of(next, 0)
    } else {
        kerb_lane_of(net, next)
    };
    net.movements_of_lane(lane)
        .iter()
        .copied()
        .find(|&m| net.movements[m as usize].to_lane == kl)
        .unwrap_or(NONE)
}

/// CONTRACT 27.6: whether exit lane `lane` (its node `route[k - 1]`) leaves vehicle `v` a way
/// on along `route`: it can stand in it, or the route ends there, or a movement of it toward
/// `route[k]` leads on to such a lane, within `depth` lanes.
pub fn way_on(
    net: &Net,
    p: &StepParams,
    v: &Veh,
    lane: u32,
    route: &[u32],
    k: usize,
    depth: usize,
) -> bool {
    if k >= route.len() || crate::junction::stands_clear(net, p, v, lane) {
        return true;
    }
    depth > 0
        && net.movements_of_lane(lane).iter().any(|&m| {
            let mv = &net.movements[m as usize];
            net.edge_to[mv.edge as usize] == route[k]
                && way_on(net, p, v, mv.to_lane, route, k + 1, depth - 1)
        })
}

/// CONTRACT 27.6, route-free (a plan from `lane` chooses the route after): whether exit lane
/// `lane` can be stood in, or has a movement leading on to one that can, within `depth`; over
/// no node that is not `open` to the vehicle's route (`RoadGraph::entry_s`).
pub fn way_on_any(
    net: &Net,
    p: &StepParams,
    v: &Veh,
    lane: u32,
    depth: usize,
    open: &impl Fn(u32) -> bool,
) -> bool {
    open(net.lanes[lane as usize].node)
        && (crate::junction::stands_clear(net, p, v, lane)
            || (depth > 0
                && net.movements_of_lane(lane).iter().any(|&m| {
                    let to = net.movements[m as usize].to_lane;
                    way_on_any(net, p, v, to, depth - 1, open)
                })))
}

/// CONTRACT 19.1: the movement from `lane` to `route[k]` (the route cut at its length). When
/// that is the node of the vehicle's stop and the last of its route, one entering it in the
/// kerb lane if `lane` has one; otherwise [`choose_movement`], and with 27.6 on
/// (`LaneUseParams::way_on`) the best whose chain has a way on ([`way_on`]) if that one's
/// has none and another's has.
pub fn choose_movement_to(
    net: &Net,
    p: &StepParams,
    v: &Veh,
    lane: u32,
    route: &[u32],
    k: usize,
) -> u32 {
    let next = route[k];
    let next2 = route.get(k + 1).copied().unwrap_or(NONE);
    if v.seat != NONE && next == v.dest_node && k + 1 == route.len() {
        let inner = net.crossing_of(v.seat, v.dest_node) != NONE;
        let m = stop_movement(net, lane, next, inner);
        if m != NONE {
            return m;
        }
    }
    let on = Some((route, k + 1));
    let m = choose_movement_where(net, lane, next, next2, on, |_| true);
    let ok = |m: u32| {
        way_on(
            net,
            p,
            v,
            net.movements[m as usize].to_lane,
            route,
            k + 1,
            net.way_depth(),
        )
    };
    if m == NONE || !net.lane_use.way_on || ok(m) {
        return m;
    }
    match choose_movement_where(net, lane, next, next2, on, ok) {
        NONE => m,
        alt => alt,
    }
}

/// CONTRACT 19.1 on the approach to the last segment: the lane change toward the nearest
/// lane of this node with a movement into the kerb lane of `next` (0 if this lane has one),
/// or `None` (no lane has one, or the rule does not apply).
fn kerb_approach_want(net: &Net, me: &Veh, lane: u32, next: u32) -> Option<i8> {
    if !(me.seat != NONE
        && next != NONE
        && next == me.dest_node
        && me.route_pos as usize + 2 == me.route_len as usize)
    {
        return None;
    }
    let inner = net.crossing_of(me.seat, me.dest_node) != NONE;
    if stop_movement(net, lane, next, inner) != NONE {
        return Some(0);
    }
    let cur = &net.lanes[lane as usize];
    let (node, lane_no) = (cur.node, cur.lane_no);
    let mut best: Option<(u8, i8)> = None;
    for k in 0..net.node_lanes[node as usize] {
        if k != lane_no && stop_movement(net, net.lane_of(node, k), next, inner) != NONE {
            let d = k.abs_diff(lane_no);
            if best.is_none_or(|(bd, _)| d < bd) {
                best = Some((d, if k > lane_no { 1 } else { -1 }));
            }
        }
    }
    best.map(|(_, w)| w)
}

/// The lane change vehicle `me` on road lane `lane` wants (-1 inward, +1 outward, 0 none),
/// with its reason (`lanes::lc_why`; 0 none): to the kerb on its destination's segment, toward
/// the lane that turns into its stop's kerb lane, or toward the nearest lane with a movement to
/// its next node `next_node` when its own has none.
pub(crate) fn lane_want(net: &Net, me: &Veh, lane: u32, next_node: u32) -> (i8, u8) {
    use crate::lanes::lc_why;
    let cur = &net.lanes[lane as usize];
    let node = cur.node;
    let lanes = net.node_lanes[node as usize];
    let lane_no = cur.lane_no;
    let on_last = me.route_pos as usize + 1 >= me.route_len as usize;
    if on_last && node == me.dest_node {
        // CONTRACT 22.14 (K17, condition 5): a crosser keeps to the innermost lane, as for a
        // left.
        if net.crossing_of(me.seat, me.dest_node) != NONE {
            return (if lane_no > 0 { -1 } else { 0 }, lc_why::DEST_KERB);
        }
        let w = if lane_no + 1 < lanes { 1 } else { 0 };
        return (w, lc_why::DEST_KERB);
    }
    if let Some(w) = kerb_approach_want(net, me, lane, next_node) {
        return (w, lc_why::KERB_APPROACH);
    }
    if next_node != NONE && !lane_reaches(net, lane, next_node) {
        let mut best: i8 = 0;
        let mut best_d = u8::MAX;
        for k in 0..lanes {
            if lane_reaches(net, net.lane_of(node, k), next_node) {
                let d = k.abs_diff(lane_no);
                if d < best_d {
                    best_d = d;
                    best = if k > lane_no { 1 } else { -1 };
                }
            }
        }
        return (best, lc_why::NEXT_NODE);
    }
    (0, 0)
}

/// Flow pack: whether vehicle `v` standing at the line of road lane `lane`
/// could change lanes there: its rear `s_min` past the lane's start
/// ([`lane_change_refusal`]'s room at the start, 3) with its front where its law stands it
/// before the line (`stand_clear_m`).
pub(crate) fn changes_in(net: &Net, p: &StepParams, v: &Veh, lane: u32) -> bool {
    net.lanes[lane as usize].length >= v.trip.vehicle.length_m + p.stand_clear_m + p.s_min
}

/// [`way_on`] to a lane vehicle `v` can change lanes in ([`changes_in`]), not
/// only stand in: from exit lane `lane` (its node `route[k - 1]`) along `route`, within
/// `depth` lanes, or the route ends.
fn way_to_change(
    net: &Net,
    p: &StepParams,
    v: &Veh,
    lane: u32,
    route: &[u32],
    k: usize,
    depth: usize,
) -> bool {
    if k >= route.len() || changes_in(net, p, v, lane) {
        return true;
    }
    depth > 0
        && net.movements_of_lane(lane).iter().any(|&m| {
            let mv = &net.movements[m as usize];
            net.edge_to[mv.edge as usize] == route[k]
                && way_to_change(net, p, v, mv.to_lane, route, k + 1, depth - 1)
        })
}

/// Flow pack: whether road lane `lane` (of vehicle `i`'s road direction, its
/// route's next node `next`) is a dead chain for it: the movement it would ask there toward
/// `next` (the host's exit table, else [`choose_movement_to`], as its request) leads into an
/// exit lane too short to change lanes in, and no chain of movements along its route from
/// that lane, through such lanes, reaches one it can change lanes in within the grant budget
/// ([`way_to_change`]): at the chain's end it would stand for good (`through_grant` refuses a
/// chain whose last short lane has no movement on its route at every tick; a lane it can stand
/// in but not leave sideways keeps it in the wrong lane). `false` when the lane does not reach
/// `next` at all (that is [`lane_want`]'s case) or the exit lane is long enough.
fn chain_dead(c: &Ctx, i: usize, lane: u32, next: u32) -> bool {
    let (net, p, me) = (c.net, c.p, &c.veh[i]);
    let route = &c.routes[i][..me.route_len as usize];
    let k = me.route_pos as usize + 1;
    if lane == NONE || k >= route.len() || route[k] != next {
        return false;
    }
    let mut m = table_movement(net, c.exits, me, i, lane, next);
    if m == NONE {
        m = choose_movement_to(net, p, me, lane, route, k);
    }
    if m == NONE {
        return false;
    }
    let to = net.movements[m as usize].to_lane;
    !changes_in(net, p, me, to) && !way_to_change(net, p, me, to, route, k + 1, net.way_depth())
}

/// CONTRACT 27.14 (i): whether road lane `lane` of vehicle `i`'s road direction is a wrong lane
/// for its route, whose next node is `next`: it has no movement there or, under
/// `lane_flow::ROLL`, the short road it leads onto is no way to the turn after it
/// ([`chain_dead`]). The one test of every rule for a vehicle that does not get over: it
/// neither slows nor stands for the turn on its green, and plans on from its lane.
pub(crate) fn wrong_lane(c: &Ctx, i: usize, lane: u32, next: u32) -> bool {
    !lane_reaches(c.net, lane, next) || chain_wrong(c, i, lane, next)
}

/// The second half of [`wrong_lane`]: the lane reaches `next`, and nothing after it.
pub(crate) fn chain_wrong(c: &Ctx, i: usize, lane: u32, next: u32) -> bool {
    c.rules & crate::lane_flow::ROLL != 0
        && c.net.node_length[next as usize] < SHORT_LINK_M
        && chain_dead(c, i, lane, next)
}

/// `lane_flow::AGAIN`: vehicle `i`'s ask for the lane beside it lapsed on this road, and its own
/// lane's chain toward `next`, its route's next node, is still dead ([`chain_dead`]).
pub(crate) fn dead_after_ask(c: &Ctx, i: usize, next: u32) -> bool {
    let me = &c.veh[i];
    c.rules & crate::lane_flow::AGAIN != 0
        && me.ask_done_node == c.net.lanes[me.lane as usize].node
        && chain_dead(c, i, me.lane, next)
}

/// Flow pack: the change toward the nearest lane of its road direction that
/// is not a dead chain ([`chain_dead`]) when vehicle `i`'s own lane is one (0: its lane is
/// not, or no lane beside it is better). A car in the wrong lane of a short pass-through link
/// before a signal whose lane plan gives that lane no movement on its route asked for that chain
/// at its line for 30
/// hours: the asking head never looked for a lane change, and the 2-hop look-ahead (B3) does
/// not see past the first short link.
fn chain_dead_want(c: &Ctx, i: usize, next: u32) -> i8 {
    let net = c.net;
    let me = &c.veh[i];
    let cur = &net.lanes[me.lane as usize];
    if net.node_lanes[cur.node as usize] < 2 || !chain_dead(c, i, me.lane, next) {
        return 0;
    }
    viable_side(c, i, next)
}

/// Flow pack: the side (-1 inward, +1 outward) toward
/// the nearest other lane of vehicle `i`'s road direction that reaches `next` and whose chain
/// is not dead ([`chain_dead`]); 0 when there is none. The one target of both
/// [`chain_dead_want`] and [`lane_want`]'s change toward `next` (`lc_why::NEXT_NODE`) when a
/// short link follows: on a lane plan where lane 0's chain is dead, lane 1 has no movement to
/// `next` and lane 2's chain lives, `chain_dead_want` took a car 0 → 1 toward lane 2, and in
/// lane 1 `lane_want` found lanes 0 and 2 equally near and took it back to 0, for good.
pub(crate) fn viable_side(c: &Ctx, i: usize, next: u32) -> i8 {
    let net = c.net;
    let cur = &net.lanes[c.veh[i].lane as usize];
    let mut best: i8 = 0;
    let mut best_d = u8::MAX;
    for k in 0..net.node_lanes[cur.node as usize] {
        if k == cur.lane_no {
            continue;
        }
        let d = k.abs_diff(cur.lane_no);
        let l = net.lane_of(cur.node, k);
        if d < best_d && lane_reaches(net, l, next) && !chain_dead(c, i, l, next) {
            best_d = d;
            best = if k > cur.lane_no { 1 } else { -1 };
        }
    }
    best
}

/// v1.0 J67 (flow pack): the lane that road lane `lane` leads into along `route` (its next node
/// `route[k]`) over the plain two-leg seams ahead of it (`Net::build_seams`), and the index of
/// the node after that one. `(lane, k)` when it does not end at a seam.
pub(crate) fn past_seams(net: &Net, mut lane: u32, route: &[u32], mut k: usize) -> (u32, usize) {
    for _ in 0..crate::net::SEAM_HOPS {
        let Some(&next) = route.get(k) else { break };
        let m = net.seam_out[lane as usize];
        if m == NONE || net.edge_to[net.movements[m as usize].edge as usize] != next {
            break;
        }
        lane = net.movements[m as usize].to_lane;
        k += 1;
    }
    (lane, k)
}

/// How good a lane is for a turn: the lane plan's first choice for it (or a lane it says
/// nothing of), a second choice (`LanePlan::prefer`), or no way there at all.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Leads {
    First,
    Second,
    No,
}

/// How road lane `lane` leads to node `next`.
fn leads(net: &Net, lane: u32, next: u32) -> Leads {
    let mut out = Leads::No;
    for &m in net.movements_of_lane(lane) {
        if net.edge_to[net.movements[m as usize].edge as usize] == next {
            if !net.mov_second[m as usize] {
                return Leads::First;
            }
            out = Leads::Second;
        }
    }
    out
}

/// v1.0 J67 (flow pack): how road lane `lane` of the vehicle's road leads to its turn at the end
/// of that road, past the plain seams ahead ([`past_seams`]); first choice where there is none.
fn seam_leads(net: &Net, lane: u32, route: &[u32], k: usize) -> Leads {
    let (l, j) = past_seams(net, lane, route, k);
    if j == k || j >= route.len() {
        return Leads::First;
    }
    leads(net, l, route[j])
}

/// Whether the lane plan marks first-choice lanes on the link past the seams ahead.
fn seam_marked(net: &Net, lane: u32, route: &[u32], k: usize) -> bool {
    let (l, j) = past_seams(net, lane, route, k);
    j > k && net.node_marked[net.lanes[l as usize].node as usize]
}

/// The lane change a road that goes on over plain seams asks of a vehicle: its side (-1 inward,
/// +1 outward).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum SeamWant {
    None,
    /// Its lane leads to its turn, another is the first choice: only if that one is free. It
    /// never asks for it and never slows down.
    Nice(i8),
    /// Its lane does not lead to its turn.
    Must(i8),
}

/// v1.0 J67 (flow pack): the change vehicle `i` makes on a road that goes on over plain seams:
/// toward the nearest lane that leads to its turn at the road's end when its own does not, else
/// toward the nearest first choice when its own is a second (none: no seam ahead, or no such
/// lane). [`lane_want`] on the road as a whole: drawn as one segment its cars sort themselves
/// over all of its length, not only the last of its pieces, where a standing queue leaves no
/// room to.
fn seam_want(net: &Net, me: &Veh, route: &[u32], k: usize) -> SeamWant {
    if k >= route.len() || net.seam_out[me.lane as usize] == NONE {
        return SeamWant::None;
    }
    let own = seam_leads(net, me.lane, route, k);
    if own == Leads::First {
        return SeamWant::None;
    }
    let cur = &net.lanes[me.lane as usize];
    let mut best = (u8::MAX, 0i8);
    for j in 0..net.node_lanes[cur.node as usize] {
        let l = net.lane_of(cur.node, j);
        let d = j.abs_diff(cur.lane_no);
        if d > 0
            && d < best.0
            && lane_reaches(net, l, route[k])
            && seam_leads(net, l, route, k) < own
        {
            best = (d, if j > cur.lane_no { 1 } else { -1 });
        }
    }
    match (best.1, own) {
        (0, _) => SeamWant::None,
        (side, Leads::No) => SeamWant::Must(side),
        (side, _) => SeamWant::Nice(side),
    }
}

/// Whether the road goes on over a plain seam from node `node` to node `next`.
fn seam_between(net: &Net, node: u32, next: u32) -> bool {
    (0..net.node_lanes[node as usize]).any(|j| {
        let m = net.seam_out[net.lane_of(node, j) as usize];
        m != NONE && net.edge_to[net.movements[m as usize].edge as usize] == next
    })
}

/// 27.12 (Part A): the lane changes a vehicle that left road lane `lane` toward node `route[k]`
/// would need on that road to turn toward `route[k + 1]` (`None`: `lane` does not reach
/// `route[k]`; `u8::MAX`: no lane there turns so). With `seams` (the flow pack) toward its next
/// real turn, over the plain seams of that road ([`changes_to_turn`]).
fn changes_after(net: &Net, lane: u32, route: &[u32], k: usize, seams: bool) -> Option<u8> {
    let next2 = route[k + 1];
    let m = if seams {
        choose_movement_on(net, lane, route, k)
    } else {
        choose_movement(net, lane, route[k], next2)
    };
    if m == NONE {
        return None;
    }
    let to = net.movements[m as usize].to_lane;
    Some(if seams {
        changes_to_turn(net, to, route, k + 1)
    } else {
        changes_to(net, to, next2)
    })
}

/// [`changes_to`] to the nearest lane that leads to the vehicle's next real turn, `route[k]` or
/// the one beyond the plain seams of the road, a first choice for it if there is one.
fn changes_to_turn(net: &Net, lane: u32, route: &[u32], k: usize) -> u8 {
    let e = &net.lanes[lane as usize];
    let mut best = [u8::MAX; 2];
    for j in 0..net.node_lanes[e.node as usize] {
        let (l, x) = past_seams(net, net.lane_of(e.node, j), route, k);
        let how = match route.get(x) {
            Some(&next) => leads(net, l, next),
            None => Leads::First,
        };
        if how != Leads::No {
            let b = &mut best[usize::from(how == Leads::Second)];
            *b = (*b).min(j.abs_diff(e.lane_no));
        }
    }
    if best[0] != u8::MAX {
        best[0]
    } else {
        best[1]
    }
}

/// The lane changes from road lane `lane` to the nearest lane of its direction that turns
/// toward `next` (`u8::MAX`: none does).
fn changes_to(net: &Net, lane: u32, next: u32) -> u8 {
    let e = &net.lanes[lane as usize];
    let mut best = u8::MAX;
    for j in 0..net.node_lanes[e.node as usize] {
        if lane_reaches(net, net.lane_of(e.node, j), next) {
            best = best.min(j.abs_diff(e.lane_no));
        }
    }
    best
}

/// 27.12 (Part A) + B3: the side vehicle `i` on its road lane changes to for the movement
/// after its next, `route[at]` (-1 inward, +1 outward, 0 stay): toward the lane of its road
/// direction that reaches that node with the fewest changes after it (the nearest such lane), if fewer than its
/// own lane needs. When `urgent` is false, requires the beside lane to have no less room ahead
/// than its own by more than `gain_m`; when `urgent` is true (approaching a short link < 55 m),
/// skips the room veto so the vehicle aligns before entering the short stub.
fn look_ahead_want(c: &Ctx, i: usize, route: &[u32], at: usize, urgent: bool) -> i8 {
    let net = c.net;
    let me = &c.veh[i];
    let cur = &net.lanes[me.lane as usize];
    let next = route[at];
    let after = |lane: u32| changes_after(net, lane, route, at, !c.flow_off);
    let Some(own) = after(me.lane) else {
        return 0;
    };
    if own == 0 {
        return 0;
    }
    // Outward and inward from its own lane, through lanes that all reach `next` (so that the
    // lanes between never want it back).
    let mut best: Option<(u8, u8)> = None; // (changes after, lane number)
    let lanes = net.node_lanes[cur.node as usize] as i16;
    for dir in [-1i16, 1] {
        let mut k = cur.lane_no as i16 + dir;
        while (0..lanes).contains(&k) {
            let Some(ck) = after(net.lane_of(cur.node, k as u8)) else {
                break;
            };
            let d = k.abs_diff(cur.lane_no as i16) as u8;
            if ck < own && best.is_none_or(|(bc, bk)| (ck, d) < (bc, bk.abs_diff(cur.lane_no))) {
                best = Some((ck, k as u8));
            }
            k += dir;
        }
    }
    let Some((_, k)) = best else {
        return 0;
    };
    let side: i8 = if k > cur.lane_no { 1 } else { -1 };
    let step = net.lane_of(cur.node, (cur.lane_no as i16 + side as i16) as u8);
    // Twain (flow pack): never toward a lane whose chain of short exit lanes is dead.
    if !c.flow_off && chain_dead(c, i, step, next) {
        return 0;
    }
    // 27.13 (b): the room beside from the place abreast, in that lane's own metres.
    if !urgent {
        let s_step = net.abreast(me.lane, step, me.s);
        if room_ahead(c, step, s_step) + net.lane_use.gain_m < room_ahead(c, me.lane, me.s) {
            return 0;
        }
    }
    side
}

/// The most lanes a direction [`lanes_ahead`] looks at.
const AHEAD_LANES: usize = 8;
/// [`lanes_ahead`]'s cost where no lane goes on along the route.
const AHEAD_NONE: u16 = 1000;

/// `lane_flow::AHEAD`: per lane of node `route[k]`, what the lane changes a vehicle entering in
/// it needs cost on the roads from there on, `AHEAD_M` metres and `AHEAD_ROADS` roads ahead at
/// most: each change 1 on a road of 100 m or more, 2 on a shorter one, 4 on one too short to
/// change on (`SHORT_LINK_M`). A road drawn in several pieces, over plain seams, is one road. A
/// second-choice lane costs 1, less than any change.
fn lanes_ahead(c: &Ctx, route: &[u32], k: usize) -> [u16; AHEAD_LANES] {
    let net = c.net;
    let mut cost = [0u16; AHEAD_LANES];
    if route[k] == NONE {
        return cost;
    }
    let mut end = k;
    let mut roads = 0usize;
    let mut m = 0.0f32;
    // A road edit can leave a node it took away in a route (`NONE`) until the plan after it.
    while end + 1 < route.len()
        && route[end + 1] != NONE
        && roads < crate::lane_flow::AHEAD_ROADS
        && end - k < crate::lane_flow::AHEAD_ROADS + crate::net::SEAM_HOPS
        && m < crate::lane_flow::AHEAD_M
    {
        m += net.node_length[route[end] as usize];
        roads += usize::from(!seam_between(net, route[end], route[end + 1]));
        end += 1;
    }
    // `cost` holds the entry costs of `route[q + 1]`; from the far end back.
    for q in (k..end).rev() {
        let (node, next) = (route[q], route[q + 1]);
        // The road this piece is of, counted from the first.
        roads -= usize::from(!seam_between(net, node, next));
        let n = (net.node_lanes[node as usize] as usize).min(AHEAD_LANES);
        let mut out = [AHEAD_NONE; AHEAD_LANES];
        for (j, o) in out.iter_mut().enumerate().take(n) {
            let mv = choose_movement_on(net, net.lane_of(node, j as u8), route, q + 1);
            if mv != NONE {
                let to = net.movements[mv as usize].to_lane;
                *o = cost[(net.lanes[to as usize].lane_no as usize).min(AHEAD_LANES - 1)]
                    + u16::from(net.mov_second[mv as usize]);
            }
        }
        let len = net.node_length[node as usize];
        // The nearer road first: what is needed further on can still be done on the way.
        let w = (if len < SHORT_LINK_M {
            4
        } else if len < 100.0 {
            3
        } else {
            2
        }) << (2 * (crate::lane_flow::AHEAD_ROADS - 1 - roads));
        for (e, x) in cost.iter_mut().enumerate() {
            *x = (0..n)
                .map(|j| (out[j] + w * j.abs_diff(e) as u16).min(AHEAD_NONE))
                .min()
                .unwrap_or(0);
        }
    }
    cost
}

/// `lane_flow::AHEAD`: the side (-1 inward, +1 outward, 0 stay) vehicle `i` changes to, while
/// its own lane reaches its next node `route[k]` too, for the lanes its route needs further on
/// ([`lanes_ahead`]): toward the nearest lane that costs least, through lanes that all reach
/// `route[k]`. Not into the back of a standing queue its own lane does not have.
fn route_ahead_want(c: &Ctx, i: usize, route: &[u32], k: usize) -> i8 {
    let net = c.net;
    let me = &c.veh[i];
    let cur = &net.lanes[me.lane as usize];
    let lanes = net.node_lanes[cur.node as usize] as i16;
    if lanes < 2 {
        return 0;
    }
    let ahead = lanes_ahead(c, route, k);
    let cost = |lane_no: i16| -> Option<u16> {
        let m = choose_movement_on(net, net.lane_of(cur.node, lane_no as u8), route, k);
        (m != NONE).then(|| {
            let to = net.movements[m as usize].to_lane;
            ahead[(net.lanes[to as usize].lane_no as usize).min(AHEAD_LANES - 1)]
        })
    };
    let own_no = cur.lane_no as i16;
    let Some(own) = cost(own_no) else {
        return 0;
    };
    let mut best = (own, 0u16, 0i8);
    if own == 0 {
        return 0;
    }
    for dir in [-1i16, 1] {
        let mut j = own_no + dir;
        while (0..lanes).contains(&j) {
            let Some(x) = cost(j) else {
                break;
            };
            let d = j.abs_diff(own_no);
            if x < best.0 || (x == best.0 && best.2 != 0 && d < best.1) {
                best = (x, d, dir as i8);
            }
            j += dir;
        }
    }
    let side = best.2;
    if side == 0 {
        return 0;
    }
    let step = net.lane_of(cur.node, (own_no + side as i16) as u8);
    if chain_dead(c, i, step, route[k]) {
        return 0;
    }
    if queue_ahead(c, step, net.abreast(me.lane, step, me.s)) && !queue_ahead(c, me.lane, me.s) {
        return 0;
    }
    side
}

/// `lane_flow::JOIN`: the nearest vehicle of road lane `lane` whose rear is ahead of `s`, no
/// vehicle of that lane level with `s` or just ahead of it with its rear behind.
fn ahead_in(c: &Ctx, lane: u32, s: f32) -> Option<Ahead> {
    let mut best: Option<Ahead> = None;
    for &x in c.lists.lane(lane) {
        let xv = &c.veh[x as usize];
        if xv.lane != lane || xv.phase != Phase::Driving || xv.s < s {
            continue;
        }
        let g = xv.s - xv.trip.vehicle.length_m - s;
        if best.is_none_or(|b| g < b.gap) {
            best = Some(Ahead::of(xv, x, g));
        }
    }
    best.filter(|b| b.gap > 0.0)
}

/// Whether the nearest vehicle ahead of `s` on road lane `lane` stands or creeps within
/// `LaneUseParams::look_m`.
fn queue_ahead(c: &Ctx, lane: u32, s: f32) -> bool {
    let u = &c.net.lane_use;
    let mut near = (u.look_m, f32::INFINITY);
    for &x in c.lists.lane(lane) {
        let xv = &c.veh[x as usize];
        if xv.lane != lane || xv.phase != Phase::Driving || xv.s <= s {
            continue;
        }
        let g = xv.s - xv.trip.vehicle.length_m - s;
        if g < near.0 {
            near = (g, xv.v);
        }
    }
    near.1 < u.hold_speed_m_s
}

/// 27.3: the room ahead of position `s` on road lane `lane`: to the rear of the nearest vehicle
/// on it ahead of `s`, or to the lane's end.
fn room_ahead(c: &Ctx, lane: u32, s: f32) -> f32 {
    let mut room = c.net.lanes[lane as usize].length - s;
    for &x in c.lists.lane(lane) {
        let xv = &c.veh[x as usize];
        // The list is the last rebuild's: skip whoever left the lane since.
        if xv.lane != lane || xv.phase != Phase::Driving || xv.s < s {
            continue;
        }
        room = room.min(xv.s - xv.trip.vehicle.length_m - s);
    }
    room
}

/// The longest vehicle `asker_between` allows for when it skips the vehicles beside, m.
const ASKER_REACH_M: f32 = 30.0;

/// B1 (27.10, 0.67): whether a vehicle of lane `ask` answers asker `i` (`None`: none does),
/// and then the rear of that answerer's leader from `ask`'s end (`None` inside: it leads
/// the lane).
fn answered_place(c: &Ctx, ask: u32, i: u32) -> Option<Option<f32>> {
    let len = c.net.lanes[ask as usize].length;
    let mut prev: Option<u32> = None;
    for &x in c.lists.lane(ask) {
        let xv = &c.veh[x as usize];
        // The list is the last rebuild's: skip whoever left the lane since.
        if xv.lane != ask || xv.phase != Phase::Driving {
            continue;
        }
        if xv.answer == i {
            return Some(prev.map(|l| {
                let lv = &c.veh[l as usize];
                len - lv.s + lv.trip.vehicle.length_m
            }));
        }
        prev = Some(x);
    }
    None
}

/// B2 (`let_many`): of the vehicles in the lanes beside lane `lane` asking to be let into it,
/// the earliest ask (then the lowest trip id, never slot order) whose rear in `lane`'s own
/// metres (CONTRACT 27.13 (b), abreast) lies between `my_to_end` (the answering vehicle's
/// front) and `lead_to_end` (its leader's front).
fn asker_between(
    c: &Ctx,
    lane: u32,
    my_to_end: f32,
    lead_to_end: f32,
) -> Option<crate::state::LetIn> {
    let ln = &c.net.lanes[lane as usize];
    let lanes = c.net.node_lanes[ln.node as usize] as i16;
    let mut best: Option<(u64, u32, crate::state::LetIn)> = None;
    for d in [-1i16, 1] {
        let k = ln.lane_no as i16 + d;
        if k < 0 || k >= lanes {
            continue;
        }
        let b = c.net.lane_of(ln.node, k as u8);
        let bl = c.net.lanes[b as usize].length;
        let items = c.lists.lane(b);
        // Front first: skip those whose front is further ahead than any rear could reach back.
        let start = if lead_to_end.is_finite() {
            let reach_b = ASKER_REACH_M * (bl / ln.length.max(1e-3)).max(1.0);
            let cut = c.net.abreast_to_end(lane, b, lead_to_end) - reach_b;
            items.partition_point(|&x| bl - c.veh[x as usize].s < cut)
        } else {
            0
        };
        for &x in &items[start..] {
            let xv = &c.veh[x as usize];
            let to_end = c.net.abreast_to_end(b, lane, bl - xv.s);
            if to_end >= my_to_end {
                break;
            }
            if xv.ask_lane != lane {
                continue;
            }
            let len = xv.trip.vehicle.length_m;
            let rear = (to_end + len).max(c.net.abreast_to_end(b, lane, bl - xv.s + len));
            if rear < lead_to_end || rear >= my_to_end {
                continue;
            }
            let eff_len = if rear == to_end + len {
                len
            } else {
                rear - to_end
            };
            let key = (xv.ask_tick, xv.trip.trip.0);
            if best.is_none_or(|(t, tid, _)| key < (t, tid)) {
                best = Some((
                    key.0,
                    key.1,
                    crate::state::LetIn {
                        slot: x,
                        to_end,
                        len: eff_len,
                    },
                ));
            }
        }
    }
    best.map(|b| b.2)
}

/// Part A (2): the speed of the vehicle of lane `lane` level with a vehicle whose front is
/// `to_end` from the end and whose length is `len` (the one whose span overlaps it most nearly:
/// its front within a length of the asker's front). `None`: no such vehicle.
fn beside_speed(c: &Ctx, lane: u32, to_end: f32, len: f32) -> Option<f32> {
    let ll = c.net.lanes[lane as usize].length;
    let mut best: Option<(f32, f32)> = None;
    for &x in c.lists.lane(lane) {
        let xv = &c.veh[x as usize];
        // The list is the last rebuild's: skip whoever left the lane since.
        if xv.lane != lane || xv.phase != Phase::Driving {
            continue;
        }
        let d = (ll - xv.s - to_end).abs();
        if d <= len && best.is_none_or(|(bd, _)| d < bd) {
            best = Some((d, xv.v));
        }
    }
    best.map(|b| b.1)
}

/// True if `lane` has a movement to node `next`.
pub fn lane_reaches(net: &Net, lane: u32, next: u32) -> bool {
    net.movements_of_lane(lane)
        .iter()
        .any(|&m| net.edge_to[net.movements[m as usize].edge as usize] == next)
}

/// The road lane at a vehicle's frontier (after the movements it holds grants for).
pub fn frontier_lane(net: &Net, v: &Veh) -> u32 {
    frontier_lane_at(net, v, v.ncommit)
}

/// The road lane at its frontier if it held only its first `held` grants.
pub fn frontier_lane_at(net: &Net, v: &Veh, held: u8) -> u32 {
    if held > 0 {
        return net.movements[v.commits[held as usize - 1] as usize].to_lane;
    }
    let l = &net.lanes[v.lane as usize];
    if l.is_box() {
        net.movements[l.movement as usize].to_lane
    } else {
        v.lane
    }
}

/// The distance a vehicle requests its frontier junction from (so that a refusal leaves room
/// to stop at a comfortable braking).
pub fn request_distance(p: &StepParams, v: f32, braking: f32, tau: f32) -> f32 {
    v * tau * 2.0 + v * v / (2.0 * p.request_braking_share * braking.max(1e-4)) + p.request_margin_m
}

/// Whether moving to lane `target` (same node) now is safe for this vehicle and the one
/// that would follow it there.
pub fn lane_change_ok(c: &Ctx, i: usize, target: u32) -> bool {
    lane_change_refusal(c, i, target).0 == 0
}

/// Why a lane change to `target` is refused (0: it is not), and the vehicle concerned:
/// 1 a vehicle was put on `target` this tick; 2 room promised on it (`keeps_promises`);
/// 3 room reserved at its start for vehicles coming in; 4 the follower there; 5 the leader;
/// 6 a crossing in use (K17); 7 a vehicle behind it there holds a grant at the lane's
/// junction and can no longer stop before its line (K20, `StepParams::lane_change_give_back`:
/// one that can still stop gives its grant back instead, CONTRACT 19.11); 8 its place there
/// would be past the lane's end (CONTRACT 27.13 (c)).
///
/// CONTRACT 27.13 (a), (b): every test is made at the place it would take on `target`,
/// abreast of where it is (`Net::abreast`), in `target`'s own metres; its body there reaches
/// back to the nearer of its front less its length and its rear's own place abreast (the two
/// differ where the lanes are not equally long).
pub fn lane_change_refusal(c: &Ctx, i: usize, target: u32) -> (u8, u32) {
    change_refusal(c, i, target, true)
}

/// [`lane_change_refusal`]; not `incoming`: without its test 3, the reach of the vehicles about
/// to drive onto `target` (`Lists::incoming`). Housekeeping asks so: its pass builds that list
/// anew from every thread, and it must not be read until the pass ends.
pub(crate) fn change_refusal(c: &Ctx, i: usize, target: u32, incoming: bool) -> (u8, u32) {
    let me = &c.veh[i];
    let p = c.p;
    let (len, b) = (me.trip.vehicle.length_m, me.trip.vehicle.braking_m_s2);
    let tau = c.tick_s;
    if c.lists.insert_tick[target as usize] == c.tick {
        return (1, NONE);
    }
    let lane_len = c.net.lanes[target as usize].length;
    let s = c.net.abreast(me.lane, target, me.s);
    if s > lane_len {
        return (8, NONE);
    }
    let rear = (s - len).min(c.net.abreast(me.lane, target, me.s - len));
    let span = if rear == s - len { len } else { s - rear };
    if !crate::junction::keeps_promises(c.veh, c.lists, p, target, s, span) {
        return (2, NONE);
    }
    if incoming && rear - p.s_min < c.lists.incoming[target as usize] {
        return (3, NONE);
    }
    // CONTRACT 22.14 (K17): not into a lane where a crossing in use is beside its body or
    // nearer ahead than it can stop.
    // Nor out of one: its body is drawn toward the lane it leaves until its offset settles.
    let stop = request_distance(p, me.v, b.max(1e-4), tau);
    if busy_zone_ahead(c, target, s) <= stop
        || busy_zone_overlaps(c, target, rear - p.s_min, s)
        || busy_zone_ahead(c, me.lane, me.s) <= stop
        || busy_zone_overlaps(c, me.lane, me.s - len - p.s_min, me.s)
    {
        return (6, NONE);
    }
    let gap_floor = if me.ask_lane == target {
        p.s_min
    } else {
        p.s_queue
    };
    let mut lead: Option<Ahead> = None;
    for &x in c.lists.lane(target) {
        let xv = &c.veh[x as usize];
        // The list is the last rebuild's: skip whoever left the lane since.
        if xv.lane != target || xv.phase != Phase::Driving {
            continue;
        }
        let xl = xv.trip.vehicle.length_m;
        if xv.s >= s {
            let g = xv.s - xl - s;
            if lead.is_none_or(|l| g < l.gap) {
                lead = Some(Ahead::of(xv, x, g));
            }
        } else {
            let g = rear - xv.s;
            if g < gap_floor
                || !gap_is_safe(g, me.v, b, xv.v, xv.trip.vehicle.braking_m_s2, tau, p.s_min)
            {
                return (4, x);
            }
            // One that changes with its own grants takes nobody's turn (`Core::seam_swap`).
            if p.lane_change_give_back
                && me.ncommit == 0
                && xv.ncommit > 0
                && c.net.movements[xv.commits[0] as usize].from_lane == target
                && !crate::junction::can_stop(p, xv, lane_len - xv.s, tau)
            {
                return (7, x);
            }
        }
    }
    let lead = lead.or_else(|| last_exit_gap(c, target, lane_len - s, NONE));
    if let Some(l) = lead {
        if l.gap < gap_floor || !gap_is_safe(l.gap, l.v, l.b, me.v, b, tau, p.s_min) {
            return (5, l.slot);
        }
    }
    (0, NONE)
}

/// At most this many vehicles ahead are read for [`overlapped_rear`].
const OVERLAP_WALK: usize = 8;

/// Behind a vehicle the host put overlapping others (18.12's mark): from the leader at
/// `items[k]` ahead along the lane, the vehicles that overlap one another (each one's rear
/// behind the front of one already taken), and the one whose rear lies furthest back: its
/// slot and its rear, metres along the lane.
fn overlapped_rear(c: &Ctx, items: &[u32], k: usize) -> (u32, f32) {
    let lv = &c.veh[items[k] as usize];
    let mut best = (items[k], lv.s - lv.trip.vehicle.length_m);
    // The furthest front taken so far: a vehicle ahead overlaps the group if its rear is
    // behind it.
    let mut reach = lv.s;
    let mut j = k;
    while j > 0 && k - j < OVERLAP_WALK {
        j -= 1;
        let x = items[j];
        let xv = &c.veh[x as usize];
        if xv.lane != lv.lane || xv.phase != Phase::Driving {
            continue;
        }
        let rear = xv.s - xv.trip.vehicle.length_m;
        if rear >= reach {
            continue;
        }
        if rear < best.1 {
            best = (x, rear);
        }
        reach = reach.max(xv.s);
    }
    best
}

/// Flag bits that [`drive`] (and its callees) actually read from `me.flags`. Other bits
/// (such as `STOOD_GREEN`, `EMB_END_SEEN`, `EMB_HOST_OVERLAP`, `RELEASED`) do not change the
/// compute-phase decision and must not wake sleeping [`DriveKey`] vehicles.
const DRIVE_KEY_FLAGS: u32 =
    flag::STOPPED_AT_LINE | flag::DENIED | flag::EMB_STOP | flag::EMB_EXIT_TABLE;

/// The inputs of `drive` for vehicle `i` when it has a leader on its own lane (`None`
/// otherwise: the path ahead, the line and the last vehicle out are read too).
pub fn drive_key(c: &Ctx, i: usize) -> Option<DriveKey> {
    let me = &c.veh[i];
    let pos = c.lists.list_pos[i] as usize;
    let items = c.lists.lane(me.lane);
    if pos == 0 || pos >= items.len() {
        return None;
    }
    let l = items[pos - 1];
    let lv = &c.veh[l as usize];
    // Behind a vehicle the host put overlapping others, the gap is kept to the rearmost rear
    // of the vehicles ahead that overlap one another: more than the leader is read.
    if c.p.host_overlap_rear && lv.flags & flag::EMB_HOST_OVERLAP != 0 {
        return None;
    }
    Some(DriveKey {
        trip: me.trip.trip.0,
        lane: me.lane,
        s: me.s.to_bits(),
        v: me.v.to_bits(),
        lat: me.lat.to_bits(),
        flags: me.flags & DRIVE_KEY_FLAGS,
        ncommit: me.ncommit,
        route_pos: me.route_pos,
        plan_tick: me.plan_tick,
        lead: l,
        lead_trip: lv.trip.trip.0,
        lead_s: lv.s.to_bits(),
        lead_v: lv.v.to_bits(),
        lead_frontier: lv.frontier,
        merge: c.lists.merge_front[me.lane as usize].to_bits(),
        cross: busy_zone_ahead(c, me.lane, me.s).to_bits(),
        let_slot: c.lists.let_in[me.lane as usize].slot,
        let_end: c.lists.let_in[me.lane as usize].to_end.to_bits(),
    })
}

/// CONTRACT 22.14 (K17, condition 2): metres from `from` on `lane` to the start of the
/// nearest zone at or after it that a crossing in use holds (a vehicle on the crossing whose
/// rear has not left the zone), or infinity.
/// K17: a zone of `lane` reaching into `from .. to` (metres along it) whose crossing is in use.
pub(crate) fn busy_zone_overlaps(c: &Ctx, lane: u32, from: f32, to: f32) -> bool {
    let net = c.net;
    let (Some(&a), Some(&b)) = (
        net.lane_cross_off.get(lane as usize),
        net.lane_cross_off.get(lane as usize + 1),
    ) else {
        return false;
    };
    net.lane_cross[a as usize..b as usize].iter().any(|&k| {
        let z = &net.crossed[k as usize];
        let cl = net.crossings[z.crossing as usize].lane;
        z.lane_out > from
            && z.lane_in < to
            // Put on the crossing in this tick: in no list yet.
            && (c.lists.insert_tick[cl as usize] == c.tick
                || c.lists.lane(cl).iter().any(|&x| {
                let u = &c.veh[x as usize];
                u.lane == cl
                    && u.phase == Phase::InLot
                    && u.s - u.trip.vehicle.length_m <= z.cross_out
            }))
    })
}

/// K17 (CONTRACT 22.14, condition 2): the nearest zone of `lane` at or after `from` whose
/// crossing is in use and whose crosser will not have left it, by its own progress, before
/// `arrive(metres to the zone)` plus the headway (`rules::cross::crosser_left_s`): metres to
/// it, or infinity. A vehicle the gap test let pass never meets one; a later one stops there.
pub(crate) fn cross_wall_ahead(
    c: &Ctx,
    lane: u32,
    from: f32,
    arrive: &dyn Fn(f32) -> f32,
) -> (f32, bool) {
    let net = c.net;
    let (Some(&a), Some(&b)) = (
        net.lane_cross_off.get(lane as usize),
        net.lane_cross_off.get(lane as usize + 1),
    ) else {
        return (f32::INFINITY, false);
    };
    for &k in &net.lane_cross[a as usize..b as usize] {
        let z = &net.crossed[k as usize];
        if z.lane_in < from {
            continue;
        }
        let cl = net.crossings[z.crossing as usize].lane;
        let cln = &net.lanes[cl as usize];
        let mut left = f32::NEG_INFINITY;
        for &x in c.lists.lane(cl) {
            let u = &c.veh[x as usize];
            let len = u.trip.vehicle.length_m;
            if u.lane != cl || u.phase != Phase::InLot || u.s - len > z.cross_out {
                continue;
            }
            left = left.max(crate::rules::cross::crosser_left_s(
                &c.p.cross,
                u.s,
                u.v,
                len,
                crate::flow_accel(!c.flow_off, u.trip.vehicle.acceleration_m_s2),
                cln.v_cap,
                z.cross_out,
                cln.length - crate::tick::lot_reach_m(c.p),
            ));
        }
        if left > f32::NEG_INFINITY
            && !crate::rules::cross::arrives_after(&c.p.cross, arrive(z.lane_in - from), left)
        {
            let own = net.lane_of(net.crossings[z.crossing as usize].far_node, 0) == lane;
            return (z.lane_in - from, own);
        }
    }
    (f32::INFINITY, false)
}

pub(crate) fn busy_zone_ahead(c: &Ctx, lane: u32, from: f32) -> f32 {
    let net = c.net;
    let (a, b) = match (
        net.lane_cross_off.get(lane as usize),
        net.lane_cross_off.get(lane as usize + 1),
    ) {
        (Some(&a), Some(&b)) => (a as usize, b as usize),
        _ => return f32::INFINITY,
    };
    for &k in &net.lane_cross[a..b] {
        let z = &net.crossed[k as usize];
        if z.lane_in < from {
            continue;
        }
        let cl = net.crossings[z.crossing as usize].lane;
        let busy = c.lists.lane(cl).iter().any(|&x| {
            let u = &c.veh[x as usize];
            u.lane == cl && u.phase == Phase::InLot && u.s - u.trip.vehicle.length_m <= z.cross_out
        });
        if busy {
            return z.lane_in - from;
        }
    }
    f32::INFINITY
}

/// How far under `v - b·τ` the next speed may fall before the brake counts as hard: 0.1 % of
/// one tick's braking at the limit, at least 1e-5 m/s. A vehicle braking exactly at its limit
/// on its stopping curve lands about 1e-5 m/s under it by the rounding of `safe_speed`
/// (lane 3's S5: 3,809 of 3,838 counted hard brakes on the benches were that).
fn hard_tolerance(b_max: f32, tau: f32) -> f32 {
    (1e-3 * b_max * tau).max(1e-5)
}

/// The compute phase for vehicle `i` (Driving).
pub fn drive(c: &Ctx, i: usize) -> Next {
    let me = &c.veh[i];
    let p = c.p;
    let net = c.net;
    let ty = &me.trip.vehicle;
    let tau = c.tick_s;
    let a_max = crate::flow_accel(!c.flow_off, ty.acceleration_m_s2).max(1e-4);
    let b_max = ty.braking_m_s2.max(1e-4);
    let len = ty.length_m;
    let v = me.v;
    let mut nx = Next {
        v,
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
    };

    // ---- the path: current lane, the box it is in, the granted movements ahead
    let mut path = [NONE; 2 * MAX_COMMITS + 2];
    let mut np = 0usize;
    path[np] = me.lane;
    np += 1;
    let cur = &net.lanes[me.lane as usize];
    if cur.is_box() {
        path[np] = net.movements[cur.movement as usize].to_lane;
        np += 1;
    }
    for k in 0..me.ncommit as usize {
        let m = &net.movements[me.commits[k] as usize];
        path[np] = m.lane;
        path[np + 1] = m.to_lane;
        np += 2;
    }
    let lane_f = path[np - 1];
    let mut dist_line = cur.length - me.s;
    for &l in &path[1..np] {
        dist_line += net.lanes[l as usize].length;
    }

    // ---- what is ahead
    let items = c.lists.lane(me.lane);
    let pos = c.lists.list_pos[i] as usize;
    let mut lead = Ahead::NONE;
    let mut lead2 = Ahead::NONE;
    // Candidates neither followed nor `lead2` (vehicles that left an empty path lane): they
    // bound the safety cap and the travel too.
    let mut others = [Ahead::NONE; 2 * MAX_COMMITS + 2];
    let mut n_others = 0usize;
    if pos > 0 && pos < items.len() {
        let l = items[pos - 1];
        let lv = &c.veh[l as usize];
        lead = Ahead::of(lv, l, lv.s - lv.trip.vehicle.length_m - me.s);
        if p.host_overlap_rear && lv.flags & flag::EMB_HOST_OVERLAP != 0 {
            let (slot, rear) = overlapped_rear(c, items, pos - 1);
            if slot != l {
                lead = Ahead::of(&c.veh[slot as usize], slot, rear - me.s);
            }
        }
    } else {
        // Two candidates: the vehicle that left this lane last (it may be far ahead by now, or
        // off this path after a lane change or another turn), and the first vehicle on the
        // path ahead (it may have launched or changed lane in between). The law follows the
        // nearer; the safety cap and the travel bound respect both.
        let mut acc = cur.length - me.s;
        let mine = if me.ncommit > 0 && net.movements[me.commits[0] as usize].from_lane == me.lane {
            me.commits[0]
        } else {
            NONE
        };
        // CONTRACT 23.33: a vehicle let go from past its line does not wait for one the host has
        // behind it. `front`: how far that vehicle's front is past this one's along the path.
        let past_line = me.flags & flag::EMB_OVER_LINE != 0 && me.ncommit > 0 && me.s > cur.length;
        let behind = |x: u32, front: f32| {
            past_line && host_behind(net, c.given_place, c.veh, i, x as usize, front)
        };
        let left_last = |lane: u32, to_end: f32, mine: u32| {
            last_exit_gap(c, lane, to_end, mine).filter(|a| !behind(a.slot, a.gap + a.len))
        };
        let mut by_exit = left_last(me.lane, acc, mine);
        let mut on_path: Option<Ahead> = None;
        for &l in &path[1..np] {
            if acc > p.horizon_m {
                break;
            }
            let ll = net.lanes[l as usize].length;
            let not_behind = |&&t: &&u32| !behind(t, acc + c.veh[t as usize].s);
            if let Some(&t) = c.lists.lane(l).iter().rev().find(not_behind) {
                let tv = &c.veh[t as usize];
                on_path = Some(Ahead::of(tv, t, acc + tv.s - tv.trip.vehicle.length_m));
                break;
            }
            // An empty lane: whoever left it last is a candidate too.
            if let Some(f) = left_last(l, acc + ll, NONE) {
                match by_exit {
                    Some(b) if f.gap >= b.gap => {
                        if f.slot != b.slot {
                            others[n_others] = f;
                            n_others += 1;
                        }
                    }
                    Some(b) => {
                        if f.slot != b.slot {
                            others[n_others] = b;
                            n_others += 1;
                        }
                        by_exit = Some(f);
                    }
                    None => by_exit = Some(f),
                }
            }
            acc += ll;
        }
        match (by_exit, on_path) {
            (Some(a), Some(b)) => {
                if a.gap <= b.gap {
                    lead = a;
                    if a.slot != b.slot {
                        lead2 = b;
                    }
                } else {
                    lead = b;
                    if a.slot != b.slot {
                        lead2 = a;
                    }
                }
            }
            (Some(a), None) | (None, Some(a)) => lead = a,
            (None, None) => {}
        }
    }
    // CONTRACT 11.9: a vehicle ahead on the shared start of another movement out of this
    // lane is followed if nearer, else respected as another candidate.
    if let Some(sa) = shared_ahead(c, me, i) {
        if sa.slot != lead.slot && sa.slot != lead2.slot {
            let other = if sa.gap < lead.gap {
                std::mem::replace(&mut lead, sa)
            } else {
                sa
            };
            if other.slot != NONE && n_others < others.len() {
                others[n_others] = other;
                n_others += 1;
            }
        }
    }

    // ---- the frontier: request, and whether the law sees the stop line
    let route = &c.routes[i];
    let ix_f = me.route_pos as usize + me.ncommit as usize;
    let route_len = me.route_len as usize;
    let next_node = if ix_f + 1 < route_len {
        route[ix_f + 1]
    } else {
        NONE
    };
    let lf = &net.lanes[lane_f as usize];
    let j_f = lf.junction;
    let control = if lf.node != NONE {
        net.node_control[lf.node as usize]
    } else {
        Control::Uncontrolled
    };
    let d_req = request_distance(p, v, b_max, tau);
    let leader_blocks = lead.slot != NONE
        && lead.gap + lead.len <= dist_line
        && c.veh[lead.slot as usize].frontier == j_f;
    if next_node != NONE
        && j_f != NONE
        && me.ncommit < p.max_commits.min(CLASSIC_COMMITS as u8)
        && dist_line <= d_req
        && !leader_blocks
    {
        let stop_ok = control != Control::AllWayStop
            || (me.flags & flag::STOPPED_AT_LINE != 0 && me.ncommit == 0);
        if stop_ok {
            let m = table_movement(net, c.exits, me, i, lane_f, next_node);
            nx.req_mov = if m != NONE {
                m
            } else {
                choose_movement_to(net, p, me, lane_f, &route[..route_len], ix_f + 1)
            };
            nx.req_dist = dist_line;
            nx.req_eta = dist_line / v.max(p.eta_min_speed);
        }
    }
    // Flow pack: the lane of its turn past the plain seams of its road. A vehicle in a lane that
    // does not lead there puts off asking for the seam while it can still stop at its line, and
    // before the link the lane plan marks for a few ticks more: a request locks its lane.
    let own_k = me.route_pos as usize + 1;
    let lane_free = |m: &u32| net.mov_seam[*m as usize];
    let seam = if !c.flow_off
        && p.lane_changes
        && !cur.is_box()
        && own_k < route_len
        && me.commits[..me.ncommit as usize].iter().all(lane_free)
    {
        seam_want(net, me, &route[..route_len], own_k)
    } else {
        SeamWant::None
    };
    let must = matches!(seam, SeamWant::Must(_));
    if must && nx.req_mov != NONE && net.mov_seam[nx.req_mov as usize] {
        let commit_m = v * tau
            + v * v / (2.0 * p.request_braking_share * b_max)
            + crate::net::SEAM_ASK_MARGIN_M;
        let to = net.movements[nx.req_mov as usize].to_lane;
        let last = net.node_marked[net.lanes[to as usize].node as usize];
        nx.held = dist_line <= commit_m && last && me.seam_hold < crate::net::SEAM_HOLD_TICKS;
        if dist_line > commit_m || nx.held {
            nx.req_mov = NONE;
            nx.req_dist = 0.0;
            nx.req_eta = 0.0;
        }
    }
    nx.watch |= nx.held;
    let line_gap = dist_line - p.line_margin_m;
    // CONTRACT 14.4: a vehicle bound for a lot stops at its connector, in the kerb lane of
    // its destination's node on the last node of its route, and turns in there.
    // CONTRACT 12.2: the embedded mode's stop is such a point too.
    let point_stop = me.flags & flag::EMB_STOP != 0
        || (me.seat != NONE && net.group_entry[me.seat as usize] != NONE);
    // CONTRACT 19.1 (0.18, 2026-12-07), 19.8: in every lane of the direction, abreast.
    let on_dest = point_stop
        && !cur.is_box()
        && cur.node == me.dest_node
        && me.route_pos as usize + 1 == route_len;
    let so = if on_dest {
        crate::junction::stop_on(net, p, me, me.lane)
    } else {
        0.0
    };
    let mut lot_stop = on_dest && so >= me.s;
    let mut stop_gap = if lot_stop { so - me.s } else { f32::INFINITY };
    // CONTRACT 19.2: the stop on the lane beyond the box (or beyond the granted movements) is
    // a braking target from before it.
    if point_stop && lane_f != me.lane && ix_f + 1 == route_len && lf.node == me.dest_node {
        lot_stop = true;
        let so_f = crate::junction::stop_on(net, p, me, lane_f);
        stop_gap = stop_gap.min((dist_line - lf.length + so_f).max(0.0));
    }
    // CONTRACT 23.23, 23.27 (d): the law stands its standing gap short of what it follows; a
    // point stop is given the line's extra so that the vehicle closes up to it as to its line
    // (0 stand-alone). Else a stop nearer the next lane's start than that gap holds a vehicle
    // in the box before it for good.
    let point_gap = stop_gap;
    // Keep clear: slow, it stops short of the spot a vehicle waits at to join from a lot, if
    // it can do so within its own braking.
    let merge_front = if cur.is_box() {
        f32::INFINITY
    } else {
        c.lists.merge_front[me.lane as usize]
    };
    // CONTRACT 22.2 (`merge_exact`): at or behind the spot only.
    let past = if p.merge_exact { 0.0 } else { 0.01 };
    let yield_gap = if merge_front.is_finite()
        && me.s <= merge_front + past
        && v <= p.yield_speed_m_s
        && safe_speed(merge_front - me.s, 0.0, 1.0, v, b_max, tau, 0.0)
            >= (v - b_max * tau).max(0.0)
    {
        merge_front - me.s
    } else {
        f32::INFINITY
    };
    // CONTRACT 22.14 (K17, condition 2): a crossing in use is an obstacle at its zone on each
    // lane it crosses for a vehicle that would reach the zone before the crosser has left it
    // (with the headway); that vehicle stops there, braking from its request distance on (as
    // a box's conflict holds a vehicle at its line).
    let mut cross_gap = f32::INFINITY;
    let mut cross_kind = 0u8;
    if !net.crossings.is_empty() {
        let mut acc = 0.0f32;
        let mut from = me.s;
        let v_top = ty.top_speed_m_s * me.speed_factor;
        // Metres to the start of the first box ahead that it is not in yet.
        let mut box_at = f32::INFINITY;
        for &l in &path[..np] {
            if acc > d_req {
                break;
            }
            if l != me.lane && net.lanes[l as usize].is_box() && box_at.is_infinite() {
                box_at = acc;
            }
            let arrive = |d: f32| crate::rules::cross::earliest_s(acc + d, v, a_max, v_top);
            let (g, own) = cross_wall_ahead(c, l, from, &arrive);
            if g.is_finite() {
                // A zone too near the start of the lane beyond a box: it holds at the box's
                // line, not in the box (as for an exit without room).
                cross_gap = if from == 0.0 && box_at.is_finite() && g < len + p.s_min {
                    box_at
                } else {
                    acc + g
                };
                cross_kind = if own { 1 } else { 2 };
                break;
            }
            acc += net.lanes[l as usize].length - from;
            from = 0.0;
        }
        // Its body still drawn toward the lane it left (`Veh::lat`): that lane's zones hold
        // it too, by its metres on its own lane.
        let ln = &net.lanes[me.lane as usize];
        if me.lat != 0.0 && ln.node != NONE {
            let beside = if me.lat < 0.0 {
                ln.lane_no
                    .checked_sub(1)
                    .map_or(NONE, |k| net.lane_of(ln.node, k))
            } else {
                net.lane_of(ln.node, ln.lane_no + 1)
            };
            if beside != NONE {
                let arrive = |d: f32| crate::rules::cross::earliest_s(d, v, a_max, v_top);
                let (g, own) = cross_wall_ahead(c, beside, me.s, &arrive);
                if g < cross_gap {
                    cross_gap = g;
                    cross_kind = if own { 1 } else { 2 };
                }
            }
        }
        cross_gap = if cross_gap <= d_req {
            (cross_gap - p.line_margin_m).max(0.0)
        } else {
            f32::INFINITY
        };
    }
    nx.cross_wall = if cross_gap.is_finite() { cross_kind } else { 0 };
    let stop_gap = stop_gap.min(yield_gap).min(cross_gap);
    let lot_stop = lot_stop || yield_gap.is_finite() || cross_gap.is_finite();
    // CONTRACT 27.10: the first vehicle of this lane behind the front of a vehicle asking to
    // be let in keeps a length's room for it, if it can stop for that within its braking.
    let mut let_gap = f32::INFINITY;
    if net.lane_use.let_over && !cur.is_box() && me.let_node != cur.node {
        let li = c.lists.let_in[me.lane as usize];
        if li.slot != NONE {
            let lead_to_end = if pos > 0 && pos < items.len() {
                cur.length - c.veh[items[pos - 1] as usize].s
            } else {
                f32::NEG_INFINITY
            };
            // B2 (`let_many`): when any ask is active for this lane, pick the earliest ask
            // whose rear lies between this vehicle and its leader (the lanes beside are not
            // in `DriveKey`, so stay awake while an ask is active on this lane).
            let li = if net.lane_use.let_many {
                nx.watch = true;
                asker_between(c, me.lane, cur.length - me.s, lead_to_end).unwrap_or(li)
            } else {
                li
            };
            // `lane_flow::ANSWER`: a moving lane is not braked on its green.
            let flows = v >= crate::lane_flow::ANSWER_BELOW_M_S
                && c.on_green(crate::lane_flow::ANSWER, me.lane);
            if li.slot as usize != i && !flows {
                if let Some(g) = crate::rules::lane_use::let_in_gap(
                    cur.length - me.s,
                    lead_to_end,
                    li.to_end,
                    li.len,
                    p.s_min,
                ) {
                    if safe_speed(g, 0.0, 1.0, v, b_max, tau, 0.0) >= (v - b_max * tau).max(0.0)
                        && crate::junction::keeps_promises(
                            c.veh,
                            c.lists,
                            p,
                            me.lane,
                            (me.s + g - p.s_queue).max(me.s),
                            len,
                        )
                    {
                        let_gap = g;
                        nx.answer = li.slot;
                    }
                }
            }
        }
    }
    // B1 (27.10, 27.12, 0.67): an answered asker does not pass the vehicle ahead of the place.
    let mut answered = false;
    let mut place = f32::INFINITY;
    let mut place_law = f32::INFINITY;
    // The slowest it drives for a change it needs: slower with no vehicle close behind.
    let pace = if pos + 1 < items.len() && pos < items.len() && {
        let b = &c.veh[items[pos + 1] as usize];
        me.s - len - b.s < crate::lane_flow::BEHIND_M
    } {
        crate::lane_flow::ASK_PACE_M_S
    } else {
        crate::lane_flow::ALONE_PACE_M_S
    };
    // `lane_flow::ASKER`: on its green it does not stop for its place.
    let ask_rolls = me.ask_lane != NONE
        && me.missed < crate::lane_flow::MISS_MAX
        && c.on_green(crate::lane_flow::ASKER, me.lane);
    nx.watch |= ask_rolls;
    if !ask_rolls
        && net.lane_use.let_over
        && net.lane_use.hold_to_place
        && me.ask_lane != NONE
        && !cur.is_box()
    {
        nx.watch = true;
        if let Some(front) = answered_place(c, me.ask_lane, i as u32) {
            answered = true;
            if let Some(rear_to_end) = front {
                // CONTRACT 27.13 (b): map the place's front from `ask_lane` abreast into
                // `me.lane`'s own metres.
                let rear_in_me = net.abreast_to_end(me.ask_lane, me.lane, rear_to_end);
                let g = crate::rules::lane_use::place_gap(
                    &net.lane_use,
                    cur.length - me.s,
                    rear_in_me,
                    p.s_min,
                );
                // The following law always brakes for the place (up to `b_max`), while the hard
                // stop cap and room clamp engage only when the vehicle can still stop before it
                // within `b_max` (preserving CONTRACT 17.1's `room_found` guarantee).
                place_law = g;
                let v_lo_check = (v - b_max * tau).max(0.0);
                if g >= v * v / (2.0 * b_max)
                    && safe_speed(g, 0.0, 1.0, v, b_max, tau, 0.0) >= v_lo_check
                {
                    place = g;
                }
            }
        }
    }
    let stop_gap = stop_gap.min(let_gap).min(place);
    let lot_stop = lot_stop || let_gap.is_finite() || place.is_finite();
    let stop_law = lot_stop || place_law.is_finite();
    // CONTRACT 19.2 / S12: a point stop (lot entry or embedded stop) is moved by `stop_off` to
    // `length_m + 0.1` so the vehicle's rear clears the box. With `jam_spacing_m = 3.0` (larger
    // than the shortest vehicles' ~2.24 m length), stopping `jam_spacing_m` short of `stop_off`
    // would stop a motorcycle inside the box before its exit lane. Close up to `point_gap` using
    // the law's standing gap less `emb_line_slack_m` (matching `line_law_extra_m` in embedded mode).
    let point_extra = if p.line_law_extra_m > 0.0 {
        p.line_law_extra_m
    } else {
        (p.stand_clear_m - p.line_margin_m - p.emb_line_slack_m).max(0.0)
    };
    let stop_law_gap = (point_gap + point_extra)
        .min(yield_gap)
        .min(cross_gap)
        .min(let_gap)
        .min(place_law);
    // `lane_flow::ROLL`: on its green it does not slow for a line it will not stop at: before
    // the place where it gives its turn up, and once it has; between, while its change is not
    // yet refused, it does.
    let wrong = next_node != NONE
        && me.ncommit == 0
        && !cur.is_box()
        && wrong_lane(c, i, me.lane, next_node);
    let rolls = wrong
        && me.missed < crate::lane_flow::MISS_MAX
        && c.rules & crate::lane_flow::ROLL != 0
        && runs_free(net, c.sig, me.lane)
        && {
            // Its plan pending (in the embedded mode for up to a frame), it still stops for
            // the line without braking hard.
            let given_up = me.roll || me.flags & (flag::NEEDS_PLAN | flag::PLANNING) != 0;
            let ticks = if given_up {
                1.0
            } else {
                crate::lane_flow::ROLL_TICKS
            };
            cur.length - me.s
                > ticks * v * tau
                    + v * v / (2.0 * b_max.max(1e-4))
                    + crate::lane_flow::ROLL_MARGIN_M
        };
    let line_visible = !rolls && dist_line <= d_req - v * tau
        || me.flags & flag::DENIED != 0
        || control == Control::AllWayStop
        || next_node == NONE;

    // ---- the speed it may drive
    let mut v_des = ty.top_speed_m_s * me.speed_factor;
    if cur.is_box() {
        v_des = v_des.min(cur.v_cap);
    } else if me.ask_lane != NONE {
        // CONTRACT 27.10: while it asks, it creeps on in its own lane (Part A (2)'s switch: no
        // slower than the wanted lane beside it); answered (B1), it keeps the speed it has and
        // the place stops it.
        if ask_rolls {
            // Beside a vehicle of the wanted lane it keeps pace with it, never below
            // `ASK_PACE_M_S`; beside none it drives on.
            let to_end = net.abreast_to_end(me.lane, me.ask_lane, cur.length - me.s);
            if let Some(b) =
                beside_speed(c, me.ask_lane, to_end, len).filter(|_| next_node == NONE || wrong)
            {
                v_des = v_des.min(b.max(pace));
            }
        } else if answered {
            v_des = v_des.min(v.max(net.lane_use.ask_creep_m_s));
        } else {
            let beside = if net.lane_use.ask_keep_pace {
                // 27.13 (b): its place in the wanted lane's own metres.
                beside_speed(
                    c,
                    me.ask_lane,
                    net.abreast_to_end(me.lane, me.ask_lane, cur.length - me.s),
                    len,
                )
            } else {
                None
            };
            v_des = v_des.min(crate::rules::lane_use::ask_cap(&net.lane_use, beside));
        }
    }
    {
        let mut acc = cur.length - me.s;
        for &l in &path[1..np] {
            let ln = &net.lanes[l as usize];
            if ln.is_box() {
                if ln.v_cap.is_finite() {
                    v_des = v_des.min(
                        (ln.v_cap * ln.v_cap + 2.0 * p.curve_braking_share * b_max * acc.max(0.0))
                            .sqrt(),
                    );
                    break;
                }
                // A seam without a cap is road: the next real turn is beyond it.
                if c.flow_off || !net.mov_seam[ln.movement as usize] {
                    break;
                }
            }
            acc += ln.length;
        }
    }

    // ---- the law, the bounds, the safety cap
    let base = FollowInput {
        tick_s: tau,
        v,
        v_desired: v_des,
        accel: a_max,
        braking: b_max,
        gap: f32::INFINITY,
        v_lead: 0.0,
        lead_braking: b_max,
    };
    // CONTRACT 24.1 (`free_accel`): the law's terms for what is ahead only, and the host's
    // free gain toward the target (a turn's speed included).
    let term = |i: &FollowInput| {
        if p.free_accel {
            c.law.obstacle_speed(i)
        } else {
            c.law.next_speed(i)
        }
    };
    let v_free = if p.free_accel {
        free_speed(v, v_des, a_max, b_max, tau)
    } else {
        c.law.next_speed(&base)
    };
    let lead_in = FollowInput {
        gap: lead.gap,
        v_lead: lead.v,
        lead_braking: lead.b,
        ..base
    };
    let mut v_lead_term = term(&lead_in);
    for o in std::iter::once(&lead2).chain(&others[..n_others]) {
        if o.slot != NONE {
            v_lead_term = v_lead_term.min(term(&FollowInput {
                gap: o.gap,
                v_lead: o.v,
                lead_braking: o.b,
                ..base
            }));
        }
    }
    let mut v_law = if p.free_accel {
        v_lead_term.min(v_free)
    } else {
        v_lead_term
    };
    // What the line and the stop ask for (infinite when not seen).
    let mut v_seen = f32::INFINITY;
    if line_visible {
        v_seen = v_seen.min(term(&FollowInput {
            gap: (line_gap + p.line_law_extra_m).max(0.0),
            ..base
        }));
    }
    if stop_law {
        v_seen = v_seen.min(term(&FollowInput {
            gap: stop_law_gap,
            ..base
        }));
    }
    v_law = v_law.min(v_seen);
    // `lane_flow::JOIN`: behind the last vehicle ahead in the lane it needs.
    if c.rules & crate::lane_flow::JOIN != 0
        && wrong
        && me.missed < crate::lane_flow::MISS_MAX
        && v > pace
    {
        let (mut side, _) = lane_want(net, me, me.lane, next_node);
        if side == 0 {
            side = viable_side(c, i, next_node);
        }
        let t = if side != 0 {
            net.lane_of(cur.node, (cur.lane_no as i16 + side as i16) as u8)
        } else {
            NONE
        };
        if t != NONE {
            if let Some(a) = ahead_in(c, t, net.abreast(me.lane, t, me.s)) {
                let x = term(&FollowInput {
                    gap: a.gap,
                    v_lead: a.v,
                    lead_braking: a.b,
                    ..base
                });
                v_law = v_law.min(x.max(pace));
            }
        }
    }
    let v_lo = (v - b_max * tau).max(0.0);
    let v_hi = v + a_max * tau;
    let mut v2 = if v_law.is_finite() {
        v_law.clamp(v_lo, v_hi)
    } else {
        v_lo
    };
    let lead_why = match (pos > 0 && pos < items.len(), lead.v < p.standing_speed) {
        (true, false) => why::LEAD_LANE,
        (true, true) => why::LEAD_LANE_STANDING,
        (false, false) => why::LEAD_BEYOND,
        (false, true) => why::LEAD_BEYOND_STANDING,
    };
    let mut v_safe = safe_speed(line_gap, 0.0, 1.0, v, b_max, tau, 0.0);
    let mut why_v = why::LINE;
    if lot_stop {
        let x = safe_speed(stop_gap, 0.0, 1.0, v, b_max, tau, 0.0);
        if x < v_safe {
            v_safe = x;
            why_v = why::STOP;
        }
    }
    if lead.slot != NONE {
        let vl = safe_speed(lead.gap, lead.v, lead.b, v, b_max, tau, p.s_min);
        if vl < v_safe {
            v_safe = vl;
            why_v = lead_why;
        }
    }
    for o in std::iter::once(&lead2).chain(&others[..n_others]) {
        if o.slot != NONE {
            let x = safe_speed(o.gap, o.v, o.b, v, b_max, tau, p.s_min);
            if x < v_safe {
                v_safe = x;
                why_v = why::OTHER;
            }
        }
    }
    let capped = v2 > v_safe;
    if capped {
        v2 = v_safe;
        if v2 < v_lo - hard_tolerance(b_max, tau) {
            nx.hard = true;
            nx.hard_why = why_v;
        }
    }
    let mut ds = travel(v, v2, b_max, tau);
    // The leader travels at least this far this tick, even braking at its own limit.
    let lead_min = if lead.slot != NONE {
        travel(lead.v, (lead.v - lead.b * tau).max(0.0), lead.b, tau)
    } else {
        0.0
    };
    let mut lead2_min = f32::INFINITY;
    for o in std::iter::once(&lead2).chain(&others[..n_others]) {
        if o.slot != NONE {
            lead2_min = lead2_min.min(o.gap + travel(o.v, (o.v - o.b * tau).max(0.0), o.b, tau));
        }
    }
    let terms = [
        (lead.gap + lead_min - p.s_hard, lead_why),
        (lead2_min - p.s_hard, why::OTHER),
        (line_gap, why::LINE),
        (stop_gap, why::STOP),
    ];
    let (room, why_r) = terms
        .iter()
        .fold((f32::INFINITY, 0u8), |a, &t| if t.0 < a.0 { t } else { a });
    let room = room.max(0.0);
    let clamped = ds > room;
    if clamped {
        ds = room;
        v2 = v2.min((2.0 * ds / tau - v).max(0.0));
        nx.hard = true;
        nx.hard_why = why_r | why::CLAMP;
    }
    nx.v = v2;
    nx.ds = ds;
    if let Some(tap) = c.audit {
        // CONTRACT 24.2: free = below its own top speed, which no turn or box lowers, not
        // capped or clamped, and no leader, line or stop that holds it: whose law term takes
        // `audit::HOLD_SHARE` of a tick's acceleration or more off the free speed.
        let v_top = ty.top_speed_m_s * me.speed_factor;
        let mut free = 0u32;
        if !capped && !clamped && v_des >= v_top && v < v_top - 1e-3 {
            let hold = v_free - crate::audit::HOLD_SHARE * a_max * tau;
            let held = (lead.slot != NONE && v_lead_term < hold) || v_seen < hold;
            if !held {
                let behind = pos > 0 && pos < items.len();
                free = 1 + if behind {
                    crate::audit::BEHIND
                } else {
                    crate::audit::HEAD
                } as u32;
            }
        }
        // SAFETY: slot `i` is this task's own (as its `Next`).
        unsafe { *tap.get(i) = [lead.slot, free, lead.gap.to_bits()] };
    }

    // Flow pack: its lane's chain of short exit lanes is dead (no movement on
    // its route at the end of the chain from that lane, so `through_grant` refuses it at every
    // tick) and a lane beside it is not: it changes lanes, asking at its line or not (it asks
    // for nothing while it changes, `request_of`).
    let chain_aware = !c.flow_off
        && p.lane_changes
        && !cur.is_box()
        && me.ncommit == 0
        && next_node != NONE
        && net.node_length[next_node as usize] < SHORT_LINK_M;
    let dead_want = if chain_aware {
        chain_dead_want(c, i, next_node)
    } else {
        0
    };
    // While it must change to a lane whose chain is not dead, it asks for
    // nothing, also on the ticks its change is refused or not its side's turn (`nx.lc` 0). An
    // exit lane it stands in (`stands_clear`) but cannot change lanes in (`changes_in`) is
    // granted without the chain beyond (`through_grant`): its dead movement would be granted,
    // and the car would stand at the chain's end in the wrong lane for good.
    if dead_want != 0 {
        nx.req_mov = NONE;
        nx.req_dist = 0.0;
        nx.req_eta = 0.0;
    }
    // ---- lane change (only with no grant, rear on the lane, not mid-change, no request but a
    // dead chain's; E12: none at all with `lane_changes` off). One toward its turn past the
    // seams ahead also with a request for a seam (not made on the tick it changes) or grants
    // over seams only (they change lanes with it, `Core::seam_swap`).
    let holds = me.ncommit > 0;
    if p.lane_changes
        && !cur.is_box()
        && (!holds || must)
        && me.s >= len
        && me.lat.abs() < p.lane_change_settle_m
        && (nx.req_mov == NONE || dead_want != 0 || must)
    {
        let node = cur.node;
        let lane_no = cur.lane_no;
        // The node after its own lane (the frontier's is further on when it holds grants).
        let next_node = if holds { route[own_k] } else { next_node };
        let (mut want, why_lc) = if holds {
            (0, 0)
        } else {
            lane_want(net, me, me.lane, next_node)
        };
        // Toward `next_node`, the same target as a dead
        // chain's change (the nearest lane that reaches it and whose chain is not dead), so
        // that a lane between never sends it back to the dead one.
        if chain_aware && want != 0 && why_lc == crate::lanes::lc_why::NEXT_NODE {
            let side = viable_side(c, i, next_node);
            if side != 0 {
                want = side;
            }
        }
        let mut short_align_need = false;
        if want == 0 && dead_want != 0 {
            want = dead_want;
            short_align_need = true;
        }
        // v1.0 J67: the lane of its turn at the end of a road drawn as several segments. Before
        // a link the lane plan marks it asks to be let over only while it holds back its request.
        let route = &c.routes[i][..route_len];
        let seams = !c.flow_off && next_node != NONE;
        if let (0, SeamWant::Must(side)) = (want, seam) {
            want = side;
            short_align_need |= nx.held || !holds && !seam_marked(net, me.lane, route, own_k);
        }
        // B3: 2-hop pre-short-link lane choice (stand-alone): when approaching a short link
        // (< 55 m), prioritize aligning with the turn after the short link BEFORE queue-rounding
        // and without the room_ahead veto, and never let queue-rounding degrade alignment.
        let next2 = if next_node != NONE && ix_f + 2 < route_len {
            route[ix_f + 2]
        } else {
            NONE
        };
        let next_is_short = !c.flow_off
            && next_node != NONE
            && next2 != NONE
            && net.lane_use.look_ahead
            && net.node_length[next_node as usize] < SHORT_LINK_M;
        if want == 0 && next_is_short {
            want = look_ahead_want(c, i, route, ix_f + 1, true);
            if want != 0 {
                short_align_need = true;
            }
        }
        // 27.3: round a holding leader on its own lane, to a lane beside that leads on.
        let in_lane_leader = pos > 0 && pos < items.len();
        if want == 0
            && next_node != NONE
            && in_lane_leader
            && crate::rules::lane_use::queue_held(&net.lane_use, lead.gap, lead.v)
        {
            let own_after = if next_is_short {
                changes_after(net, me.lane, route, ix_f + 1, true)
            } else {
                None
            };
            let lanes = net.node_lanes[node as usize];
            let beside = |d: i16| -> Option<f32> {
                let k = lane_no as i16 + d;
                if k < 0 || k >= lanes as i16 {
                    return None;
                }
                let t = net.lane_of(node, k as u8);
                if !lane_reaches(net, t, next_node) {
                    return None;
                }
                // v1.0 J67: nor out of the lane of its turn past the seams ahead.
                if seams
                    && seam_leads(net, t, route, ix_f + 1)
                        > seam_leads(net, me.lane, route, ix_f + 1)
                {
                    return None;
                }
                // Twain (flow pack): never round into a dead chain.
                if !c.flow_off && chain_dead(c, i, t, next_node) {
                    return None;
                }
                if let Some(oa) = own_after {
                    if changes_after(net, t, route, ix_f + 1, true).is_none_or(|ca| ca > oa) {
                        return None;
                    }
                }
                Some(room_ahead(c, t, net.abreast(me.lane, t, me.s)))
            };
            let (inside, outside) = (beside(-1), beside(1));
            nx.watch |= inside.is_some() || outside.is_some();
            want = crate::rules::lane_use::queue_side(
                &net.lane_use,
                lead.gap,
                lead.v,
                inside,
                outside,
            );
        }
        // The first-choice lane of its turn past the seams, if it is free.
        if let (0, SeamWant::Nice(side)) = (want, seam) {
            let t = net.lane_of(node, (lane_no as i16 + side as i16) as u8);
            if !queue_ahead(c, t, net.abreast(me.lane, t, me.s)) {
                want = side;
            }
        }
        // 27.12 (Part A): with no other change wanted, toward the lane whose exit lane is
        // nearest one that turns toward the node after (27.3's rounding comes first).
        if want == 0 && next_node != NONE && net.lane_use.look_ahead && ix_f + 2 < route_len {
            want = if c.rules & crate::lane_flow::AHEAD == 0 {
                look_ahead_want(c, i, route, ix_f + 1, false)
            } else {
                route_ahead_want(c, i, route, ix_f + 1)
            };
        }
        nx.want = want;
        // CONTRACT 27.10 + B3: a change it needs (its lane does not reach its next node, or
        // pre-short-link 2-hop alignment), refused by a vehicle that stands or creeps there:
        // it asks for the lane, and goes on asking until it is in, leaves, or its ask lapses.
        if want != 0
            && next_node != NONE
            && net.lane_use.let_over
            // `lane_flow::AGAIN`: the first of a dead chain's lane has no other way on.
            && (me.ask_done_node != node
                || c.rules & crate::lane_flow::AGAIN != 0
                    && dead_want != 0
                    && pos == 0
                    && v < p.standing_speed)
            && (!lane_reaches(net, me.lane, next_node) || short_align_need)
        {
            let target = net.lane_of(node, (lane_no as i16 + want as i16) as u8);
            if target != NONE {
                if me.ask_lane == target {
                    nx.ask = target;
                } else {
                    let (code, x) = lane_change_refusal(c, i, target);
                    // `lane_flow::ANSWER`: it asks of whoever would answer it.
                    let slow = c.rules & crate::lane_flow::ANSWER != 0
                        && matches!(code, 4 | 5)
                        && x != NONE
                        && c.veh[x as usize].v < crate::lane_flow::ANSWER_BELOW_M_S;
                    if x != NONE
                        && (slow
                            || crate::rules::lane_use::asks(
                                &net.lane_use,
                                code,
                                c.veh[x as usize].v,
                            ))
                    {
                        nx.ask = target;
                    }
                }
            }
        }
        let allowed: i8 = if c.tick.is_multiple_of(2) { -1 } else { 1 };
        // Toward its turn past the seams on either tick: it has a few, and it never goes back.
        if want == allowed || want != 0 && seam == SeamWant::Must(want) {
            let target = net.lane_of(node, (lane_no as i16 + want as i16) as u8);
            if target != NONE && lane_change_ok(c, i, target) {
                nx.lc = want;
            }
        }
    }
    if let Some(tap) = c.classes {
        // E10 step 1: the class of this vehicle-tick, from its state.
        use crate::classes::{tap_word, why_a, why_d, FREE_AT, FREE_GAIN, OTHER, STANDING};
        let v_top = ty.top_speed_m_s * me.speed_factor;
        let behind = pos > 0 && pos < items.len();
        // The law's terms for the line and the stop alone (infinite when not seen).
        let line_term = if line_visible {
            term(&FollowInput {
                gap: (line_gap + p.line_law_extra_m).max(0.0),
                ..base
            })
        } else {
            f32::INFINITY
        };
        let stop_term = if stop_law {
            term(&FollowInput {
                gap: stop_law_gap,
                ..base
            })
        } else {
            f32::INFINITY
        };
        let lead_held = lead.slot != NONE && v_lead_term < v_free;
        let free = !capped
            && !clamped
            && v_lead_term >= v_free
            && v_seen == f32::INFINITY
            && !line_visible
            && !stop_law
            && v_des.to_bits() == v_top.to_bits()
            && me.lat == 0.0
            && nx.lc == 0
            && nx.want == 0
            && nx.req_mov == NONE;
        let standing = v == 0.0 && nx.v == 0.0 && nx.ds == 0.0;
        let word = if standing && nx.lc == 0 && nx.req_mov == NONE {
            // The first that holds it (`why_a`); the line's light is read in the count.
            let why = if behind {
                why_a::BEHIND
            } else if lead.slot != NONE
                && v_lead_term.min(safe_speed(lead.gap, lead.v, lead.b, v, b_max, tau, p.s_min))
                    <= line_term.min(stop_term)
            {
                why_a::HEAD_LEADER
            } else if line_term <= stop_term && line_visible {
                if next_node == NONE {
                    why_a::ROUTE_END
                } else {
                    why_a::LINE_RED
                }
            } else if lot_stop {
                why_a::STOP
            } else if lead.slot != NONE {
                why_a::HEAD_LEADER
            } else {
                why_a::OTHER
            };
            tap_word(STANDING, why)
        } else if free && v.to_bits() == v_des.to_bits() && nx.v.to_bits() == v.to_bits() {
            tap_word(FREE_AT, 0)
        } else if free && nx.v.to_bits() == (v + a_max * tau).to_bits() && nx.v <= v_des {
            tap_word(FREE_GAIN, 0)
        } else {
            // The first that holds it (`why_d`).
            let why = if standing {
                why_d::STAND_REQUEST
            } else if lead_held && behind {
                why_d::LEAD_LANE
            } else if lead_held {
                why_d::LEAD_BEYOND
            } else if line_visible || nx.req_mov != NONE {
                why_d::LINE
            } else if lot_stop {
                why_d::STOP
            } else if me.lat != 0.0 || nx.lc != 0 || nx.want != 0 {
                why_d::LANE_CHANGE
            } else if capped || clamped || v_seen != f32::INFINITY {
                why_d::CAP
            } else if v_des.to_bits() != v_top.to_bits() {
                why_d::TARGET
            } else {
                why_d::FREE_OTHER
            };
            tap_word(OTHER, why)
        };
        // SAFETY: slot `i` is this task's own (as its `Next`).
        unsafe { (*tap.get(i))[0] = word };
    }
    nx
}

/// The compute phase for vehicle `i` on a lot curve (CONTRACT 14): it follows the vehicle
/// ahead on the curve by the same law and the same safety cap, and stops at the curve's end
/// (where it joins the road, or where the hand-over takes place). No requests, no lane
/// changes.
pub fn lot_drive(c: &Ctx, i: usize) -> Next {
    let me = &c.veh[i];
    let p = c.p;
    let ty = &me.trip.vehicle;
    let tau = c.tick_s;
    let a_max = crate::flow_accel(!c.flow_off, ty.acceleration_m_s2).max(1e-4);
    let b_max = ty.braking_m_s2.max(1e-4);
    let v = me.v;
    let cur = &c.net.lanes[me.lane as usize];
    let items = c.lists.lane(me.lane);
    let pos = c.lists.list_pos[i] as usize;
    let mut lead = Ahead::NONE;
    if pos > 0 && pos < items.len() && items[pos] == i as u32 {
        let l = items[pos - 1];
        let lv = &c.veh[l as usize];
        if lv.lane == me.lane && lv.phase == Phase::InLot {
            lead = Ahead::of(lv, l, lv.s - lv.trip.vehicle.length_m - me.s);
        }
    }
    // K17 (CONTRACT 22.14): a crossing goes on into its lot lane: its end is no stop, the
    // room free at the lot lane's start beyond it is.
    let beyond = {
        let ll = &c.net.lot_lanes[cur.lot as usize];
        if ll.cross == NONE {
            0.0
        } else {
            let el = c.net.lot_lanes[c.net.crossings[ll.cross as usize].entry as usize].lane;
            let mut free = c.net.lanes[el as usize].length;
            for &x in c.lists.lane(el) {
                let u = &c.veh[x as usize];
                if u.lane == el && u.phase == Phase::InLot {
                    free = free.min(u.s - u.trip.vehicle.length_m - p.s_min);
                }
            }
            free.max(0.0)
        }
    };
    let line_gap = cur.length + beyond - me.s - p.line_margin_m;
    let base = FollowInput {
        tick_s: tau,
        v,
        v_desired: (ty.top_speed_m_s * me.speed_factor).min(cur.v_cap),
        accel: a_max,
        braking: b_max,
        gap: f32::INFINITY,
        v_lead: 0.0,
        lead_braking: b_max,
    };
    let term = |i: &FollowInput| {
        if p.free_accel {
            c.law.obstacle_speed(i)
        } else {
            c.law.next_speed(i)
        }
    };
    let mut v_law = term(&FollowInput {
        gap: lead.gap,
        v_lead: lead.v,
        lead_braking: lead.b,
        ..base
    })
    .min(term(&FollowInput {
        gap: line_gap.max(0.0),
        ..base
    }));
    if p.free_accel {
        // CONTRACT 24.1 on a lot curve too.
        v_law = v_law.min(free_speed(v, base.v_desired, a_max, b_max, tau));
    }
    let v_lo = (v - b_max * tau).max(0.0);
    let mut v2 = if v_law.is_finite() {
        v_law.clamp(v_lo, v + a_max * tau)
    } else {
        v_lo
    };
    let mut hard = false;
    let mut hard_why = 0u8;
    let lead_why = if lead.v < p.standing_speed {
        why::LEAD_LANE_STANDING
    } else {
        why::LEAD_LANE
    };
    let mut v_safe = safe_speed(line_gap, 0.0, 1.0, v, b_max, tau, 0.0);
    let mut why_v = why::LINE;
    if lead.slot != NONE {
        let x = safe_speed(lead.gap, lead.v, lead.b, v, b_max, tau, p.s_min);
        if x < v_safe {
            v_safe = x;
            why_v = lead_why;
        }
    }
    if v2 > v_safe {
        v2 = v_safe;
        hard = v2 < v_lo - hard_tolerance(b_max, tau);
        if hard {
            hard_why = why_v;
        }
    }
    let mut ds = travel(v, v2, b_max, tau);
    let lead_min = if lead.slot != NONE {
        travel(lead.v, (lead.v - lead.b * tau).max(0.0), lead.b, tau)
    } else {
        0.0
    };
    let lead_room = lead.gap + lead_min - p.s_hard;
    let room = lead_room.min(line_gap).max(0.0);
    if ds > room {
        ds = room;
        v2 = v2.min((2.0 * ds / tau - v).max(0.0));
        hard = true;
        hard_why = why::CLAMP
            | if lead_room < line_gap {
                lead_why
            } else {
                why::LINE
            };
    }
    Next {
        v: v2,
        ds,
        hard,
        hard_why,
        ..Next::idle()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn idm_standing_gap_is_its_jam_spacing() {
        let law = crate::rules::following::Idm::default();
        let g = law_standing_gap(&law, 2.0);
        assert!((g - law.params.jam_spacing_m).abs() < 1e-3, "{g}");
    }

    #[test]
    fn safe_speed_lets_equal_vehicles_follow_at_one_tick_and_spacing() {
        // Leader and follower at 5 m/s, same braking: the cap allows 5 m/s once the gap is
        // at least one tick of travel plus the spacing.
        let v = safe_speed(5.0 * 2.0 + 1.0 + 0.01, 5.0, 0.12, 5.0, 0.12, 2.0, 1.0);
        assert!(v >= 5.0 - 1e-3, "{v}");
        let v = safe_speed(5.0, 5.0, 0.12, 5.0, 0.12, 2.0, 1.0);
        assert!(v < 5.0);
    }

    #[test]
    fn safe_speed_stops_before_a_line_without_hard_braking() {
        // From 5 m/s with braking 0.12 a car needs about 104 m to stop. With the line 120 m
        // ahead, capping by the safe speed and braking at most 0.12 must stop it before the
        // line, for every candidate tick.
        for tau in [0.5f32, 1.0, 2.0] {
            let b = 0.12;
            let mut v = 5.0f32;
            let mut x = 0.0f32;
            let line = 120.0f32;
            for _ in 0..2000 {
                let cap = safe_speed(line - x, 0.0, 1.0, v, b, tau, 0.0);
                let v2 = v.min(cap);
                assert!(
                    v2 >= (v - b * tau).max(0.0) - 1e-4,
                    "hard brake at x={x} v={v} tau={tau}"
                );
                x += travel(v, v2, b, tau);
                v = v2;
                assert!(x <= line + 1e-3, "crossed at {x} (tau {tau})");
            }
            assert!(v < 1e-3);
        }
    }
}
