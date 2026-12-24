//! Right of way at junction boxes (CONTRACT.md 8.1): who may enter, by control type, by
//! precomputed conflicts, and only with room for the whole vehicle beyond the exit.
//!
//! A vehicle asks for the first junction on its path it holds no grant for, once a refusal
//! still leaves it room to stop. Requests of one tick are served per junction in order:
//! priority class (higher first), then first come (arrival estimate, or the tick it stopped
//! at an all-way stop), then trip id. A grant holds the movement (its conflicts are closed)
//! from the grant until the vehicle's rear leaves the box, and holds the vehicle's length
//! in the exit lane until its front gets there.
//!
//! Priority classes: 2 = a green signal approach or a major road (merge, priority,
//! uncontrolled); 1 = a left turn or U-turn from such an approach; 0 = yield, stop, and
//! red. A request goes only if no conflicting movement of a higher class has a vehicle
//! requesting it that arrives within `gap_accept_s`. CONTRACT 17.3 at a yield (lane 3's S4,
//! off by default): class 3 for a head that has waited `yield_lift_s` at a yield line
//! ([`yield_lifted`]). At a signal (S5, off by default): the release at the green's end
//! ([`released`]).

use traffic_contract::{Control, Light};

use crate::net::{Net, TurnKind};
use crate::rules::{SignalState, NONE};
use crate::state::{flag, Lists, Phase, Request, Veh};
use crate::StepParams;

/// The priority class of a movement now (see the module docs).
pub fn class_of(net: &Net, sig: &[SignalState], mov: u32) -> u8 {
    let m = &net.movements[mov as usize];
    let node = net.lanes[m.from_lane as usize].node as usize;
    let base = match net.node_control[node] {
        Control::Signal => {
            let j = &net.junctions[m.junction as usize];
            if j.signal == NONE {
                2
            } else {
                match sig[j.signal as usize].lights[net.node_group[node] as usize] {
                    Light::Green | Light::Yellow => 2,
                    Light::Red => 0,
                }
            }
        }
        Control::Yield | Control::AllWayStop => 0,
        Control::Merge | Control::Priority | Control::Uncontrolled => 2,
    };
    if base == 2 && matches!(m.kind, TurnKind::Left | TurnKind::UTurn) {
        1
    } else {
        base
    }
}

/// The control type allows this request now (`age_s`: seconds since the lights were
/// published; the grants read them a tick old). Signals: green; yellow only for a vehicle
/// that can no longer stop, or one already waiting at the line (it clears on yellow). With
/// `right_turn_on_red` (CONTRACT 16.6): also a right turn from the kerb lane stopped at the
/// line on red with no box hold.
#[allow(clippy::too_many_arguments)]
pub fn permitted(
    net: &Net,
    sig: &[SignalState],
    hold: &[bool],
    lane_front: &[[f32; 3]],
    p: &StepParams,
    v: &Veh,
    r: &Request,
    tau: f32,
    age_s: f32,
    flow: bool,
) -> bool {
    permitted_with(net, sig, hold, lane_front, p, v, r, tau, age_s, false, flow)
}

/// [`permitted`] for a movement beyond a short exit lane (`through_grant`): a lane head standing
/// at its upstream line (`STOOD_AT_LINE`) may use the `left_release` head window (`reach <= cross_green`)
/// even though `r.dist` exceeds `stop_zone_m`.
#[allow(clippy::too_many_arguments)]
pub fn permitted_chained(
    net: &Net,
    sig: &[SignalState],
    hold: &[bool],
    lane_front: &[[f32; 3]],
    p: &StepParams,
    v: &Veh,
    r: &Request,
    tau: f32,
    age_s: f32,
    flow: bool,
) -> bool {
    permitted_with(net, sig, hold, lane_front, p, v, r, tau, age_s, true, flow)
}

#[allow(clippy::too_many_arguments)]
fn permitted_with(
    net: &Net,
    sig: &[SignalState],
    hold: &[bool],
    lane_front: &[[f32; 3]],
    p: &StepParams,
    v: &Veh,
    r: &Request,
    tau: f32,
    age_s: f32,
    chained: bool,
    flow: bool,
) -> bool {
    let m = &net.movements[r.mov as usize];
    let node = net.lanes[m.from_lane as usize].node as usize;
    if net.node_control[node] != Control::Signal {
        return true;
    }
    let j = &net.junctions[m.junction as usize];
    if j.signal == NONE {
        return true;
    }
    let s = &sig[j.signal as usize];
    let g = net.node_group[node] as usize;
    let by_light = match s.lights[g] {
        Light::Green => true,
        Light::Red => rtor_ok(net, sig, hold, p, v, r.mov, r.dist),
        Light::Yellow => {
            yellow_ok(net, p, v, r.mov, r.dist, s.timers[g] - age_s, tau, flow)
                || clears_before_green(net, p, v, r.mov, r.dist, s.timers[g], tau, flow)
        }
    };
    by_light
        || released_with(
            net, sig, lane_front, p, v, r.mov, r.dist, tau, chained, flow,
        )
}

/// CONTRACT 16.6 (`StepParams::right_turn_on_red`): a vehicle stopped at the stop line in the
/// kerb lane making a right turn at a red signal (and no box hold) may request at class 0.
#[allow(clippy::too_many_arguments)]
pub fn rtor_ok(
    net: &Net,
    sig: &[SignalState],
    hold: &[bool],
    p: &StepParams,
    v: &Veh,
    mov: u32,
    dist: f32,
) -> bool {
    if !p.right_turn_on_red
        || v.flags & flag::STOPPED_AT_LINE == 0
        || v.v >= p.standing_speed
        || dist > p.stop_zone_m
    {
        return false;
    }
    let m = &net.movements[mov as usize];
    if m.kind != TurnKind::Right || m.from_lane != v.lane {
        return false;
    }
    let ln = &net.lanes[m.from_lane as usize];
    if ln.is_box() || ln.node == NONE {
        return false;
    }
    let node = ln.node as usize;
    if net.node_control[node] != Control::Signal || ln.lane_no + 1 != net.node_lanes[node] {
        return false;
    }
    let j = &net.junctions[m.junction as usize];
    if j.signal == NONE || hold.get(j.signal as usize).copied().unwrap_or(false) {
        return false;
    }
    let s = &sig[j.signal as usize];
    s.lights[net.node_group[node] as usize] == Light::Red
}

/// The light of the signal group `lane` approaches, if a signal controls its end.
pub fn approach_light(net: &Net, sig: &[SignalState], lane: u32) -> Option<Light> {
    let ln = &net.lanes[lane as usize];
    if ln.is_box() || ln.junction == NONE || ln.node == NONE {
        return None;
    }
    let node = ln.node as usize;
    if net.node_control[node] != Control::Signal {
        return None;
    }
    let j = &net.junctions[ln.junction as usize];
    if j.signal == NONE {
        return None;
    }
    Some(sig[j.signal as usize].lights[net.node_group[node] as usize])
}

/// How long the light of road lane `lane`'s approach has been green, s: `None` where no
/// signal governs it, a negative value while it is not green.
pub fn green_for_s(net: &Net, sig: &[SignalState], lane: u32) -> Option<f32> {
    let light = approach_light(net, sig, lane)?;
    let ln = &net.lanes[lane as usize];
    let s = net.junctions[ln.junction as usize].signal as usize;
    Some(if light == Light::Green {
        sig[s].in_phase_s
    } else {
        -1.0
    })
}

/// CONTRACT 17.3 at a signal, form (a) (`StepParams::left_release`): the release at the
/// green's end. A left or U-turn out of a signal approach whose vehicle stood there through
/// the green (`flag::STOOD_GREEN`) is allowed by the light on yellow, and, within
/// `stop_zone_m` of the line, in the all-red (every group red). Its conflicts, gap and room
/// are tested as for any request.
#[allow(clippy::too_many_arguments)]
pub fn released(
    net: &Net,
    sig: &[SignalState],
    lane_front: &[[f32; 3]],
    p: &StepParams,
    v: &Veh,
    mov: u32,
    dist: f32,
    tau: f32,
    flow: bool,
) -> bool {
    released_with(net, sig, lane_front, p, v, mov, dist, tau, false, flow)
}

/// [`released`]; with `chained`, a lane head standing at its upstream line before a short link
/// (`STOOD_AT_LINE`) qualifies as `head` even when `dist > stop_zone_m` (still enforcing
/// `reach <= cross_green` over the full distance `dist` to the downstream signal's line).
#[allow(clippy::too_many_arguments)]
pub fn released_with(
    net: &Net,
    sig: &[SignalState],
    lane_front: &[[f32; 3]],
    p: &StepParams,
    v: &Veh,
    mov: u32,
    dist: f32,
    tau: f32,
    chained: bool,
    flow: bool,
) -> bool {
    if !p.left_release || v.flags & flag::STOOD_GREEN == 0 {
        return false;
    }
    let m = &net.movements[mov as usize];
    if !matches!(m.kind, TurnKind::Left | TurnKind::UTurn) {
        return false;
    }
    let node = net.lanes[m.from_lane as usize].node as usize;
    if net.node_control[node] != Control::Signal {
        return false;
    }
    let j = &net.junctions[m.junction as usize];
    if j.signal == NONE {
        return false;
    }
    let s = &sig[j.signal as usize];
    let g = net.node_group[node] as usize;
    // Its front must be over the line, starting now, before the yellow ends (a left behind
    // the line), or before the cross movement's green (the left that stood at the line: the
    // other groups' timers are the time to their green, exact in the yellow and the all-red),
    // with one tick to spare: a head starting 5 m back behind a vehicle leaving was a tick
    // slower than `reach_s` and entered as the cross green began (S6, 4 on 10 seed-days).
    let reach = reach_s(p, v, dist, tau, flow) + tau;
    let cross_green = (0..s.lights.len())
        .filter(|&x| x != g)
        .map(|x| s.timers[x])
        .fold(f32::INFINITY, f32::min);
    let head = v.flags & flag::STOOD_AT_LINE != 0 && (chained || dist <= p.stop_zone_m);
    // The head's test: before the crossing group's green, its front over the line; with
    // `release_rear_clear` (16.2 as 25.2 reads it), its rear clear of the box before a
    // vehicle of a crossing movement can reach its curve.
    let head_ok = || {
        if p.release_rear_clear {
            let a = p.release_clear_accel_share * acc(flow, v).max(1e-4);
            let d = dist + net.lanes[m.lane as usize].length + v.trip.vehicle.length_m;
            let clear = 2.0 * tau + (-v.v + (v.v * v.v + 2.0 * a * d).sqrt()) / a;
            clear
                <= crossing_arrival(net, s, lane_front, p.standing_speed, mov, g, tau)
                    .unwrap_or(cross_green)
        } else {
            reach <= cross_green
        }
    };
    match s.lights[g] {
        Light::Green => false,
        Light::Yellow => {
            if head {
                head_ok()
            } else {
                reach <= s.timers[g]
                    && over_before_red(net, p, v, mov, dist, s.timers[g], tau, flow)
            }
        }
        // In the all-red; with `release_rear_clear` also after it, while the crossing
        // movements' vehicles cannot yet reach its curve (25.2: later than the yellow's end).
        Light::Red => {
            head && (p.release_rear_clear || s.lights.iter().all(|&l| l == Light::Red)) && head_ok()
        }
    }
}

/// CONTRACT 16.2 as 25.2 reads it: the earliest a vehicle of a movement crossing `mov` from
/// another group can reach the point where its curve first comes close to `mov`'s, s from
/// now. Its lane's front vehicle (`Core::lane_arrivals`) is taken at its full acceleration:
/// - its group green (or yellow): from where it is now;
/// - its group red, the vehicle standing: from rest at its green, one tick after (25.2:
///   "the crossing group's head starts from standing at its own green");
/// - its group red, the vehicle moving: the later of from where it is now, and its green
///   and one tick, then from the line at no more than the speed it can have there;
/// - an empty lane: a vehicle coming at the free speed, from the lane's start.
///
/// `None` when no movement of another group crosses `mov`.
fn crossing_arrival(
    net: &Net,
    s: &SignalState,
    lane_front: &[[f32; 3]],
    standing_speed: f32,
    mov: u32,
    g: usize,
    tau: f32,
) -> Option<f32> {
    // Seconds to cover `d` from speed `v` at acceleration `a` (none: at `v`).
    let t = |d: f32, v: f32, a: f32| {
        if a > 0.0 {
            (-v + (v * v + 2.0 * a * d).sqrt()) / a
        } else {
            d / v.max(0.1)
        }
    };
    let mut best: Option<f32> = None;
    for (c, at) in net.conflicts_at(mov) {
        let cl = net.movements[c as usize].from_lane as usize;
        let node = net.lanes[cl].node;
        if node == NONE || net.node_control[node as usize] != Control::Signal {
            continue;
        }
        let gc = net.node_group[node as usize] as usize;
        if gc == g {
            continue;
        }
        // A green or yellow group's timer is the time left in it, not the time to it.
        let red = s.lights[gc] == Light::Red;
        let green = if red { s.timers[gc] + tau } else { 0.0 };
        let x = match lane_front.get(cl) {
            Some(&[d, v, a]) if d.is_finite() => {
                if !red {
                    t(d + at, v, a)
                } else if v < standing_speed {
                    green + t(d + at, 0.0, a)
                } else {
                    let v_line = if a > 0.0 {
                        (v * v + 2.0 * a * d).sqrt()
                    } else {
                        v
                    };
                    t(d + at, v, a).max(green + t(at, v_line, a))
                }
            }
            // Not measured yet: its green.
            _ => green,
        };
        best = Some(best.map_or(x, |b: f32| b.min(x)));
    }
    best
}

/// Vehicle `v`'s acceleration as the step drives it (`flow`: the flow pack runs,
/// `Core::flow_on`; [`crate::flow_accel`]).
#[inline]
fn acc(flow: bool, v: &Veh) -> f32 {
    crate::flow_accel(flow, v.trip.vehicle.acceleration_m_s2)
}

/// Seconds until its front is `dist` ahead, starting next tick at `release_start_accel_share` of its acceleration
/// (the following law's start is slower than the vehicle can).
fn reach_s(p: &StepParams, v: &Veh, dist: f32, tau: f32, flow: bool) -> f32 {
    let a = p.release_start_accel_share * acc(flow, v).max(1e-4);
    tau + (-v.v + (v.v * v.v + 2.0 * a * dist.max(0.0)).sqrt()) / a
}

/// CONTRACT 16.9 (a): a released head of group `g`, `dist` metres before its line, will have
/// its front over the line before the crossing group's green, from where it is and by its own
/// acceleration, with the tick to spare its release was given with (`released_with`). The
/// other groups' timers are the time to their green: exact in the yellow and the all-red, the
/// green's latest end plus both in a green.
#[allow(clippy::too_many_arguments)]
pub fn release_holds(
    p: &StepParams,
    s: &SignalState,
    g: usize,
    v: &Veh,
    dist: f32,
    tau: f32,
    age_s: f32,
    flow: bool,
) -> bool {
    let cross_green = (0..s.lights.len())
        .filter(|&x| x != g)
        .map(|x| s.timers[x])
        .fold(f32::INFINITY, f32::min)
        - age_s;
    dist <= 0.0 || reach_s(p, v, dist, tau, flow) + tau <= cross_green
}

/// The yellow rule: a vehicle crosses on yellow only if it cannot stop before the line.
/// (Milestone 1 also let a vehicle standing at the line go on yellow: from standstill at
/// 0.07 m/s² it needs about 6 s for 1.4 m and crossed in the all-red; a reach-time test
/// instead was too optimistic for vehicles slowing for a turn.) A standing vehicle can always
/// stop, even within `line_margin_m` of the line where `can_stop` says it cannot (S6: one left
/// at the line by a lot joining there was granted on the yellow's last tick and crossed on red).
///
/// CONTRACT 16.7: "cannot stop" alone does not keep a right. (a) It is kept only by a vehicle
/// that will also be over its line before the red ([`over_before_red`]); (b) one that will
/// not be over in time stops for the line, braking up to `stop_brake_bound` times its type's
/// figure; (c) one that can stop even so neither within the bound nor be over in time keeps
/// it, as before ([`kept_unable`]).
#[allow(clippy::too_many_arguments)]
pub fn yellow_ok(
    net: &Net,
    p: &StepParams,
    v: &Veh,
    mov: u32,
    dist: f32,
    yellow_left_s: f32,
    tau: f32,
    flow: bool,
) -> bool {
    let cap = net.lanes[net.movements[mov as usize].lane as usize].v_cap;
    yellow_keeps_at(p, v, cap, dist, yellow_left_s, tau, flow)
}

/// [`yellow_ok`] with the speed cap `cap` of the turn's box (infinite: none).
pub fn yellow_keeps_at(
    p: &StepParams,
    v: &Veh,
    cap: f32,
    dist: f32,
    yellow_left_s: f32,
    tau: f32,
    flow: bool,
) -> bool {
    v.v >= p.standing_speed
        && !can_stop(p, v, dist, tau)
        && (over_before_red_at(p, v, cap, dist, yellow_left_s, tau, flow)
            || stop_factor(p, v, dist) > p.stop_brake_bound)
}

/// CONTRACT 16.7 (c): a vehicle at the yellow that can neither stop before the line within
/// the bound nor be over it before the red (it keeps its right; counted by name).
#[allow(clippy::too_many_arguments)]
pub fn kept_unable(
    net: &Net,
    p: &StepParams,
    v: &Veh,
    mov: u32,
    dist: f32,
    yellow_left_s: f32,
    tau: f32,
    flow: bool,
) -> bool {
    v.v >= p.standing_speed
        && stop_factor(p, v, dist) > p.stop_brake_bound
        && !over_before_red(net, p, v, mov, dist, yellow_left_s, tau, flow)
}

/// CONTRACT 16.7 (b): the braking a stop before a line `dist` ahead needs, as a multiple of
/// the type's figure, by the measure of [`can_stop`] (at most 1 exactly when it can stop):
/// 0 for a standing vehicle not past the line, infinite where no braking stops it there.
pub fn stop_factor(p: &StepParams, v: &Veh, dist: f32) -> f32 {
    if v.v < p.standing_speed {
        return if dist >= 0.0
            || (v.flags & crate::state::flag::EMB_OVER_LINE != 0 && v.ncommit == 0)
        {
            0.0
        } else {
            f32::INFINITY
        };
    }
    let room = dist - p.line_margin_m - p.stop_eps_m;
    if room <= 0.0 {
        return f32::INFINITY;
    }
    v.v * v.v / (2.0 * room) / v.trip.vehicle.braking_m_s2.max(1e-4)
}

/// CONTRACT 16.7 (a): driving as it will really drive, the vehicle's front is over the line
/// `dist` ahead before the yellow's `yellow_left_s` end (a tick that starts in the yellow
/// counts, as the light at a tick's start is the one a crossing is held to). "As it will
/// really drive": the following rule's free term, toward its top speed at its acceleration,
/// no faster than the speed of its turn through `mov` allows at each distance (the curve
/// term, `curve_braking_share`), slowing no harder than its type's braking. Leaders are not
/// seen.
#[allow(clippy::too_many_arguments)]
pub fn over_before_red(
    net: &Net,
    p: &StepParams,
    v: &Veh,
    mov: u32,
    dist: f32,
    yellow_left_s: f32,
    tau: f32,
    flow: bool,
) -> bool {
    let cap = net.lanes[net.movements[mov as usize].lane as usize].v_cap;
    over_before_red_at(p, v, cap, dist, yellow_left_s, tau, flow)
}

/// [`over_before_red`] with the speed cap `cap` of the turn's box (infinite: none).
pub fn over_before_red_at(
    p: &StepParams,
    v: &Veh,
    cap: f32,
    dist: f32,
    yellow_left_s: f32,
    tau: f32,
    flow: bool,
) -> bool {
    let ty = &v.trip.vehicle;
    let (a, b) = (acc(flow, v).max(0.0), ty.braking_m_s2.max(1e-4));
    let top = ty.top_speed_m_s * v.speed_factor;
    let (mut x, mut s, mut t) = (dist, v.v, 0.0f32);
    while t < yellow_left_s - 1e-3 {
        if x <= 0.0 {
            return true;
        }
        let target = if cap.is_finite() {
            top.min((cap * cap + 2.0 * p.curve_braking_share * b * x).sqrt())
        } else {
            top
        };
        let s2 = if s < target {
            (s + a * tau).min(target)
        } else {
            (s - b * tau).max(target)
        };
        x -= 0.5 * (s + s2) * tau;
        s = s2;
        t += tau;
    }
    x <= 0.0
}

/// Entering on yellow (`StepParams::yellow_entry`, CONTRACT 16.2), for a vehicle within
/// `stop_zone_m` of the line: accelerating from its
/// speed at 0.8 of its acceleration (the following law's start is slower than the vehicle
/// can), with one tick to react, the vehicle's front crosses the line `dist` ahead before
/// the yellow's `yellow_left_s` end, and its rear leaves the box of `mov` within
/// `yellow_clear_s` after.
#[allow(clippy::too_many_arguments)]
pub fn clears_before_green(
    net: &Net,
    p: &StepParams,
    v: &Veh,
    mov: u32,
    dist: f32,
    yellow_left_s: f32,
    tau: f32,
    flow: bool,
) -> bool {
    // Only a vehicle at the line: one behind it starts later than its own acceleration
    // says (it waits for its leader), and would cross on red.
    if !p.yellow_entry || dist > p.stop_zone_m {
        return false;
    }
    let a = 0.8 * acc(flow, v).max(1e-4);
    let t = |d: f32| tau + (-v.v + (v.v * v.v + 2.0 * a * d.max(0.0)).sqrt()) / a;
    let m = &net.movements[mov as usize];
    let d_clear = dist + net.lanes[m.lane as usize].length + v.trip.vehicle.length_m;
    t(dist) <= yellow_left_s && t(d_clear) <= yellow_left_s + p.yellow_clear_s
}

/// It can still stop before a line `dist` ahead (one tick of travel, then its braking).
/// CONTRACT 23.24: a vehicle standing anywhere on the lane (its front not beyond the lane's
/// end) can stop, even within `line_margin_m` of the line (S11: one put standing 0.47 m
/// before a red line was granted as committed and went in on the red).
pub fn can_stop(p: &StepParams, v: &Veh, dist: f32, _tau: f32) -> bool {
    if v.v < p.standing_speed {
        // CONTRACT 23.27 (g): imported standing past its line without a right, it stops where
        // it stands. Once it holds one, its front past the line cannot stop (23.28).
        return dist >= 0.0 || (v.flags & crate::state::flag::EMB_OVER_LINE != 0 && v.ncommit == 0);
    }
    // The following rule brakes from the next tick on and stops exactly in v^2 / 2b
    // (`follow::travel`), `line_margin_m` before the line.
    let b = v.trip.vehicle.braking_m_s2.max(1e-4);
    dist - p.line_margin_m >= v.v * v.v / (2.0 * b) + p.stop_eps_m
}

/// A grant held for `mov`, not entered yet, that the light no longer allows: on red, if the
/// vehicle (`dist` metres before the line) can stop there braking at most `stop_brake_bound`
/// times its type's figure (CONTRACT 16.7 (d), tested at every tick); on yellow, if the
/// yellow rule would not grant it now (16.7 (a), (b)). The grant is given back.
#[allow(clippy::too_many_arguments)]
pub fn must_give_back(
    net: &Net,
    sig: &[SignalState],
    hold: &[bool],
    p: &StepParams,
    v: &Veh,
    mov: u32,
    dist: f32,
    tau: f32,
    age_s: f32,
    flow: bool,
) -> bool {
    let m = &net.movements[mov as usize];
    let node = net.lanes[m.from_lane as usize].node as usize;
    if net.node_control[node] != Control::Signal {
        return false;
    }
    let j = &net.junctions[m.junction as usize];
    if j.signal == NONE {
        return false;
    }
    let si = j.signal as usize;
    // CONTRACT 16.6: an RTOR grant is kept while accelerating across the line from standstill,
    // unless a box hold is set.
    if v.flags & flag::RTOR_GRANT != 0 && m.from_lane == v.lane {
        return if hold.get(si).copied().unwrap_or(false) {
            can_stop(p, v, dist, tau)
        } else {
            false
        };
    }
    let s = &sig[si];
    let g = net.node_group[node] as usize;
    // A released head's grant is kept while the yellow lasts and through the all-red
    // (the cross movement waits for it through the conflict); after that, as any grant.
    // S11 Case 4: a released non-head (`RELEASED_BEHIND`) is kept on yellow only while it
    // will still reach the line before the yellow ends (`reach_s + tau <= left` and
    // `over_before_red`); once delayed behind a leader so it can no longer make the yellow,
    // it falls through to the 16.7 yellow test and gives back while it can still stop.
    // For a chained left released across a short link (`!stands_clear`), keep it through
    // yellow/all-red until the vehicle crosses the signal line.
    if v.flags & flag::RELEASED != 0
        && (m.from_lane == v.lane
            || (!stands_clear(net, p, v, m.from_lane)
                && matches!(m.kind, TurnKind::Left | TurnKind::UTurn)))
    {
        // CONTRACT 16.9 (a): a released head keeps its right through the yellow and the
        // all-red only while it will be over its line before the crossing group's green; one
        // that will not gives it back while it can still stop (16.7 (d)'s bound).
        let head_gives_back = || {
            !release_holds(p, s, g, v, dist, tau, age_s, flow)
                && stop_factor(p, v, dist) <= p.stop_brake_bound
        };
        match s.lights[g] {
            Light::Yellow => {
                if v.flags & flag::RELEASED_BEHIND == 0 {
                    return head_gives_back();
                }
                let left = s.timers[g] - age_s;
                if reach_s(p, v, dist, tau, flow) + tau <= left
                    && over_before_red(net, p, v, mov, dist, left, tau, flow)
                {
                    return false;
                }
            }
            Light::Red
                if v.flags & flag::RELEASED_BEHIND == 0
                    && s.lights.iter().all(|&l| l == Light::Red) =>
            {
                return head_gives_back();
            }
            _ => {}
        }
    }
    match s.lights[g] {
        Light::Green => false,
        // CONTRACT 23.27 (g), 23.28: one that cannot stop within the bound keeps its right (a
        // moving one is kept by `yellow_ok`; a standing one whose front is past its line and
        // holds a right cannot stop at all).
        Light::Yellow => {
            stop_factor(p, v, dist) <= p.stop_brake_bound
                && !yellow_ok(net, p, v, mov, dist, s.timers[g] - age_s, tau, flow)
                && !clears_before_green(net, p, v, mov, dist, s.timers[g], tau, flow)
        }
        // CONTRACT 16.7 (d): on red, given back at every tick once it can stop within the
        // bound.
        Light::Red => stop_factor(p, v, dist) <= p.stop_brake_bound,
    }
}

/// No conflicting movement is held.
pub fn conflicts_free(net: &Net, occupants: &[u16], v: &Veh, mov: u32, dist: f32) -> bool {
    // A conflict held only by this vehicle's own rear does not count when the line is at
    // least its length ahead: its rear leaves that box before its front reaches this one
    // (else a vehicle whose route comes back through the junction it stands behind waits
    // for itself for ever).
    let own = if v.rear_mov != NONE && dist >= v.trip.vehicle.length_m {
        v.rear_mov
    } else {
        NONE
    };
    net.conflicts_of(mov).iter().all(|&c| {
        let n = occupants[c as usize];
        n == 0 || (c == own && n == 1)
    })
}

/// How many times vehicle `w` is counted in `occupants[m]`: its box, its rear's box and each of
/// its grants (as `Lists::occupants` counts them).
pub fn holds_movement(net: &Net, w: &Veh, m: u32) -> u16 {
    let l = &net.lanes[w.lane as usize];
    let mut k = u16::from(l.is_box() && l.movement == m)
        + u16::from(w.rear_mov == m)
        + w.rear_up_movs().filter(|&x| x == m).count() as u16;
    for &c in &w.commits[..w.ncommit as usize] {
        k += u16::from(c == m);
    }
    k
}

/// The metres vehicle `w` has been promised at the start of `lane` (as `Lists::reserved`
/// counts them: once for its box's exit lane and once for each grant into it).
pub fn promised_in(net: &Net, p: &StepParams, w: &Veh, lane: u32) -> f32 {
    let l = &net.lanes[w.lane as usize];
    let mut k = u32::from(l.is_box() && net.movements[l.movement as usize].to_lane == lane);
    for &c in &w.commits[..w.ncommit as usize] {
        k += u32::from(net.movements[c as usize].to_lane == lane);
    }
    if k == 0 {
        0.0
    } else {
        k as f32 * promise_m(p, w)
    }
}

/// CONTRACT 23.33 (completed, 0.95): whether every conflict of `mov` held now is held only by
/// vehicles `behind` `v` in its own lane's order (and `v`'s own rear when `own_rear`).
pub fn conflicts_held_behind(
    net: &Net,
    occupants: &[u16],
    veh: &[Veh],
    behind: &[u32],
    v: &Veh,
    own_rear: bool,
    mov: u32,
) -> bool {
    net.conflicts_of(mov).iter().all(|&c| {
        let n = occupants[c as usize];
        if n == 0 {
            return true;
        }
        let mut k = u16::from(own_rear && v.rear_mov == c);
        for &x in behind {
            k += holds_movement(net, &veh[x as usize], c);
        }
        k == n
    })
}

/// Flow pack: how many vehicles hold conflict `c` from inside its box with their rear
/// past `x` metres along it (in the box, or front on its exit lane and rear still in the box);
/// `None` as soon as one such vehicle's rear is short of `x`.
pub fn holders_past(net: &Net, lists: &Lists, veh: &[Veh], c: u32, x: f32) -> Option<u16> {
    let cm = &net.movements[c as usize];
    let box_len = net.lanes[cm.lane as usize].length;
    let mut past = 0u16;
    for &w in lists.lane(cm.lane) {
        let w = &veh[w as usize];
        if w.lane == cm.lane {
            if w.s - w.trip.vehicle.length_m < x {
                return None;
            }
            past += 1;
        }
    }
    for &w in lists.lane(cm.to_lane) {
        let w = &veh[w as usize];
        if w.lane == cm.to_lane && w.rear_mov == c {
            if box_len - (w.trip.vehicle.length_m - w.s) < x {
                return None;
            }
            past += 1;
        }
    }
    Some(past)
}

/// Flow pack: every conflict of `mov` held now is held only by vehicles whose rear
/// has passed that conflict's clear point ([`Net::conflict_clear`]): in its box (front and
/// rear), or with its front on the box's exit lane and its rear still in the box. A vehicle
/// granted the conflict but not in its box yet, or anywhere else, keeps it held. The step
/// drives a box forward only, so a rear past the point stays past it: the movement can be
/// entered as a driver enters once the crossing vehicle has gone by, not once it has left the
/// box. (The embedded host may move a vehicle back inside its box: `relocate` then has the
/// grants given since tested again, [`conflict_entry_cleared`] per conflict.)
pub fn conflicts_cleared(net: &Net, lists: &Lists, veh: &[Veh], mov: u32) -> bool {
    let m = &net.movements[mov as usize];
    for e in m.conf_off as usize..(m.conf_off + m.conf_len) as usize {
        if !conflict_entry_cleared(net, lists, veh, e) {
            return false;
        }
    }
    true
}

/// Flow pack: conflict entry `e` (an index into [`Net::conflicts`]) is not held, or
/// held only by vehicles whose rear has passed its clear point ([`conflicts_cleared`] for one
/// conflict).
pub fn conflict_entry_cleared(net: &Net, lists: &Lists, veh: &[Veh], e: usize) -> bool {
    let c = net.conflicts[e];
    let held = lists.occupants[c as usize];
    if held == 0 {
        return true;
    }
    let x = net.conflict_clear[e];
    x.is_finite() && holders_past(net, lists, veh, c, x) == Some(held)
}

/// Whether conflicts between movements and the gap rule apply at `mov`'s node (J4b's bench
/// switches `rule_conflicts_signal`, `rule_conflicts_other`; both on by default).
pub fn conflicts_apply(net: &Net, p: &StepParams, mov: u32) -> bool {
    let node = net.lanes[net.movements[mov as usize].from_lane as usize].node as usize;
    if net.node_control[node] == Control::Signal {
        p.rule_conflicts_signal
    } else {
        p.rule_conflicts_other
    }
}

/// No conflicting movement of a higher class has a requester arriving within the gap
/// (`gap_accept_s`). With `yield_lift_s` on, a movement's class is that of this tick's
/// requests that could go (`mov_class`: a lifted head's 3), and the priority road's class 2
/// yields to it too.
pub fn gap_accepted(
    net: &Net,
    sig: &[SignalState],
    mov_eta: &[f32],
    mov_class: &[u8],
    p: &StepParams,
    r: &Request,
) -> bool {
    let lift = p.yield_lift_s > 0.0;
    if r.class >= 3 || (r.class >= 2 && !lift) {
        return true;
    }
    let gap = p.gap_accept_s;
    net.conflicts_of(r.mov).iter().all(|&c| {
        let cc = if lift {
            mov_class[c as usize]
        } else {
            class_of(net, sig, c)
        };
        mov_eta[c as usize] >= gap || cc <= r.class
    })
}

/// Whether `mov` yields without a light or a stop: out of a yield line, or a left or U-turn
/// from a priority road (merge, priority, uncontrolled), which yields to the road's other
/// direction (class 1 against 2). Under the flow pack also a stop line where not every
/// approach stops ([`stop_then_yield`]).
pub fn at_yield(net: &Net, mov: u32) -> bool {
    let m = &net.movements[mov as usize];
    match net.node_control[net.lanes[m.from_lane as usize].node as usize] {
        Control::Yield => true,
        Control::Merge | Control::Priority | Control::Uncontrolled => {
            matches!(m.kind, TurnKind::Left | TurnKind::UTurn)
        }
        Control::AllWayStop => stop_then_yield(net, mov),
        Control::Signal => false,
    }
}

/// Flow pack ([`Net::flow_chains`]): `mov` leaves a stop line at a junction where
/// not every approach stops (a side road's stop against a main road's yield or priority). There
/// is no order of stopping to keep with approaches that do not stop: the vehicle stops at its
/// line (`follow`'s stop rule is unchanged) and then yields as at a yield line, a peer of the
/// junction's yielding approaches (16.5, 17.3), and its request is ranked by its arrival time
/// as theirs are. Before, it was ranked by the tick it stopped (an absolute tick count) against
/// their arrival times in seconds, so every vehicle still approaching on the main road went
/// ahead of it, and it had neither 16.5 nor 17.3: on a main road that never paused it stood for
/// hours. At an all-way stop (every approach stops) the order of stopping rules, as before.
pub fn stop_then_yield(net: &Net, mov: u32) -> bool {
    if !net.flow_chains {
        return false;
    }
    let m = &net.movements[mov as usize];
    if net.node_control[net.lanes[m.from_lane as usize].node as usize] != Control::AllWayStop {
        return false;
    }
    let j = &net.junctions[m.junction as usize];
    net.app_nodes[j.app_off as usize..(j.app_off + j.app_len) as usize]
        .iter()
        .any(|&a| net.node_control[a as usize] != Control::AllWayStop)
}

/// CONTRACT 17.3, form (a): a head standing `yield_lift_s` within `stop_zone_m` of its line,
/// where it yields without a light ([`at_yield`]), asks above the priority road (class 3)
/// for its crossing.
pub fn yield_lifted(net: &Net, p: &StepParams, v: &Veh, mov: u32, dist: f32) -> bool {
    p.yield_lift_s > 0.0
        && dist <= p.stop_zone_m
        && v.stand_s >= p.yield_lift_s
        && at_yield(net, mov)
}

/// Metres free at the start of `lane` (behind its last vehicle, or behind the rear of the
/// vehicle that left it last), minus what grants have promised.
pub fn exit_room(net: &Net, veh: &[Veh], lists: &Lists, lane: u32) -> f32 {
    free_at_start(net, veh, lists, lane) - lists.reserved[lane as usize]
}

/// The room test of a grant. Off (`StepParams::exit_room_ahead`): [`exit_room`]. On, CONTRACT
/// 17.1: the room the vehicle will find even if every vehicle ahead brakes as hard as it can
/// from now on, minus what grants have promised ([`room_found`]).
pub fn grant_room(net: &Net, p: &StepParams, veh: &[Veh], lists: &Lists, lane: u32) -> f32 {
    if !p.exit_room_ahead {
        return exit_room(net, veh, lists, lane);
    }
    room_found(net, p, veh, lists, lane) - lists.reserved[lane as usize]
}

/// CONTRACT 17.1, reservations apart: metres free at the start of `lane` once every vehicle
/// on it has stopped at full braking (its type's braking, the following law's), front first.
/// A standing vehicle stays where it is; a moving one stops v²/2b further on, but never past
/// the lane's end (less what the vehicle that left last still covers of it) nor closer than
/// `s_queue` behind where the one ahead of it stops. The result is where the last one's rear
/// stops; with no vehicle on the lane, [`free_at_start`].
pub fn room_found(net: &Net, p: &StepParams, veh: &[Veh], lists: &Lists, lane: u32) -> f32 {
    let ll = net.lanes[lane as usize].length;
    // No front stops past this: the lane's end, then the rear ahead less the standing gap.
    let mut limit = ll;
    if let Some((l, driven)) = lists.exit_leader(veh, lane) {
        let overlap = veh[l as usize].trip.vehicle.length_m - driven;
        if overlap > 0.0 {
            limit = ll - overlap - p.s_queue;
        }
    }
    let mut last_rear = None;
    for &x in lists.lane(lane) {
        let xv = &veh[x as usize];
        if xv.phase != Phase::Driving || xv.lane != lane {
            continue;
        }
        let b = xv.trip.vehicle.braking_m_s2.max(1e-4);
        let v = xv.v.max(0.0);
        let front = (xv.s + v * v / (2.0 * b)).min(limit).max(xv.s);
        let rear = front - xv.trip.vehicle.length_m;
        limit = rear - p.s_queue;
        last_rear = Some(rear);
    }
    last_rear.unwrap_or_else(|| free_at_start(net, veh, lists, lane))
}

/// Whether what is ahead of `v` (in a box leading to `to`) stands: the vehicle just ahead of
/// it in the same box, else the exit lane's last vehicle, else the vehicle that left the
/// exit lane's start last while it still reaches back into it. Nothing ahead: false.
pub fn ahead_stands(p: &StepParams, veh: &[Veh], lists: &Lists, v: &Veh, to: u32) -> bool {
    let mut ahead: Option<&Veh> = None;
    for &x in lists.lane(v.lane) {
        let xv = &veh[x as usize];
        if xv.phase == Phase::Driving && xv.lane == v.lane && xv.s > v.s {
            ahead = Some(xv);
        }
    }
    if ahead.is_none() {
        for &x in lists.lane(to).iter().rev() {
            let xv = &veh[x as usize];
            if xv.phase == Phase::Driving && xv.lane == to {
                ahead = Some(xv);
                break;
            }
        }
    }
    if ahead.is_none() {
        if let Some((l, driven)) = lists.exit_leader(veh, to) {
            let lv = &veh[l as usize];
            if lv.trip.vehicle.length_m > driven {
                ahead = Some(lv);
            }
        }
    }
    ahead.is_some_and(|a| a.v < p.standing_speed)
}

/// Metres free at the start of `lane` before the rear of the last vehicle on it (or of the
/// vehicle that left it last, while it still reaches back into it). Reservations ignored.
pub fn free_at_start(net: &Net, veh: &[Veh], lists: &Lists, lane: u32) -> f32 {
    let ll = net.lanes[lane as usize].length;
    let mut room = ll;
    let items = lists.lane(lane);
    let mut found = false;
    for &x in items.iter().rev() {
        let xv = &veh[x as usize];
        if xv.phase == Phase::Driving && xv.lane == lane {
            room = xv.s - xv.trip.vehicle.length_m;
            found = true;
            break;
        }
    }
    if !found {
        if let Some((l, driven)) = lists.exit_leader(veh, lane) {
            let overlap = veh[l as usize].trip.vehicle.length_m - driven;
            if overlap > 0.0 {
                room = ll - overlap;
            }
        }
    }
    room
}

/// The room promised in an exit lane to a vehicle granted into it: its length and the gap it
/// leaves when it stops in a queue.
pub fn promise_m(p: &StepParams, v: &Veh) -> f32 {
    v.trip.vehicle.length_m + p.s_queue
}

/// Whether a vehicle inserted into `lane` (lane change, launch) with its front at `s` leaves
/// the room promised there: its rear must lie beyond the room promised to vehicles granted
/// into the lane plus the queue that every vehicle behind it on the lane will form.
pub fn keeps_promises(
    veh: &[Veh],
    lists: &Lists,
    p: &StepParams,
    lane: u32,
    s: f32,
    len: f32,
) -> bool {
    let mut behind = 0.0;
    for &x in lists.lane(lane) {
        let xv = &veh[x as usize];
        if xv.lane == lane && xv.phase == Phase::Driving && xv.s < s {
            behind += promise_m(p, xv);
        }
    }
    s - len - behind - lists.reserved[lane as usize] >= p.s_min
}

/// The room a vehicle needs in its exit lane: its length and the gap it leaves in a queue,
/// or the whole lane if the lane is shorter.
// OPEN: an exit lane shorter than a vehicle cannot hold "its whole length beyond the exit";
// such a lane is entered only when it is empty and nothing is promised in it.
pub fn room_needed(net: &Net, p: &StepParams, v: &Veh, lane: u32) -> f32 {
    if !p.rule_room {
        return f32::NEG_INFINITY;
    }
    let need = promise_m(p, v);
    need.min(net.lanes[lane as usize].length - 0.01)
}

/// Stopped at the line at the end of `lane` (`line_margin_m` before it), the vehicle's rear is
/// on the lane, clear of the box behind (even if not by `stand_clear_m`).
pub fn stops_clear(net: &Net, p: &StepParams, v: &Veh, lane: u32) -> bool {
    net.lanes[lane as usize].length - p.line_margin_m >= v.trip.vehicle.length_m
}

/// The lane of `v.dest_node` whose length `v.dest_off` is measured in (`NONE` if none):
/// the innermost lane for a far-side lot crossing (K17, `net.crossing_of`), else the kerb
/// (outermost) lane (curb, lot entry, and embedded `Stop` of CONTRACT 12.2).
pub fn stop_ref_lane(net: &Net, v: &Veh) -> u32 {
    let node = v.dest_node;
    if node == NONE || (node as usize) >= net.node_lanes.len() {
        return NONE;
    }
    let lanes = net.node_lanes[node as usize];
    if lanes == 0 {
        return NONE;
    }
    let lane_no =
        if v.flags & flag::EMB_STOP == 0 && v.seat != NONE && net.crossing_of(v.seat, node) != NONE
        {
            0
        } else {
            lanes - 1
        };
    net.lane_of(node, lane_no)
}

/// CONTRACT 19.1 (2026-12-07, with 27.13): `v`'s stop offset abreast in road lane `lane` of
/// `v.dest_node` — the same fraction of `lane`'s length as in the measure `v.dest_off` was
/// given in ([`stop_ref_lane`]). Lanes of equal length keep `v.dest_off` to the bit.
pub fn stop_abreast(net: &Net, v: &Veh, lane: u32) -> f32 {
    let ref_lane = stop_ref_lane(net, v);
    if ref_lane == NONE || lane == NONE {
        return v.dest_off;
    }
    let (lf, lt) = (
        net.lanes[ref_lane as usize].length,
        net.lanes[lane as usize].length,
    );
    if lf == lt {
        return v.dest_off;
    }
    if v.flags & flag::EMB_STOP != 0 {
        // 23.27 (a): `v.dest_off` is the host's stop offset (in `ref_lane`) plus `front_m`;
        // map the stop point abreast, then carry `front_m` forward along `lane`.
        let back = crate::Core::emb_back_m(&v.trip.vehicle);
        net.abreast(ref_lane, lane, v.dest_off - back) + back
    } else {
        net.abreast(ref_lane, lane, v.dest_off)
    }
}

/// CONTRACT 19.1, 19.2: where vehicle `v` stops for its seat on road lane `lane` of
/// `v.dest_node`: the stop's place abreast in `lane`, moved to the first place where its
/// rear is clear of the box behind if nearer the lane's start than its length.
pub fn stop_off(net: &Net, v: &Veh, lane: u32) -> f32 {
    stop_abreast(net, v, lane).max(v.trip.vehicle.length_m + KERB_REAR_CLEAR_M)
}

/// CONTRACT 19.1, 19.2, 19.9 (`stop_short_lane`): the stop on road lane `lane`. When 19.2's
/// place lies past `lane`'s end, the lane's line (the vehicle stops for it where its law
/// stops it, and turns in or is delivered there); else [`stop_off`].
pub fn stop_on(net: &Net, p: &StepParams, v: &Veh, lane: u32) -> f32 {
    let lane_len = net.lanes[lane as usize].length;
    let so = stop_off(net, v, lane);
    if p.stop_short_lane && so > lane_len {
        lane_len - p.line_margin_m
    } else {
        so
    }
}

/// How far behind the lane's start a stop moved by [`stop_off`] keeps the rear.
pub const KERB_REAR_CLEAR_M: f32 = 0.1;

/// The vehicle can stand on `lane` waiting at its end with its rear clear of the box it came
/// through.
pub fn stands_clear(net: &Net, p: &StepParams, v: &Veh, lane: u32) -> bool {
    if !p.rule_room {
        return true;
    }
    // CONTRACT 22.6 (0.28): `stand_clear_m` is where the law stops it (`StepParams::stand_law`).
    net.lanes[lane as usize].length >= v.trip.vehicle.length_m + p.stand_clear_m
}

/// CONTRACT 19.6: one head met on the walk of waits.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WalkHead {
    /// It holds a grant (it is leaving) or asks for nothing: the walk stops there.
    pub stops: bool,
    /// The lane it wants.
    pub wants: u32,
    /// That lane's room now (17.1, less the room promised) and what this head needs in it
    /// ([`room_needed`]: its own length and standing gap).
    pub room: f32,
    pub need: f32,
}

/// CONTRACT 19.6 (corrected 2026-12-08): whether a grant that leaves `after` metres in its
/// exit `lane` is walked. A ring's edge is judged by the head that waits, not by the asker,
/// and that head is not known before the walk: so the walk is made whenever `after` is less
/// than the longest vehicle needs there (`StepParams::ring_longest_m` and the standing gap,
/// or the asker's own need if longer; never more than the lane's length).
/// `asker_m` is the asker's length, `lane_m` the exit lane's.
pub fn ring_walk_due(p: &StepParams, asker_m: f32, lane_m: f32, after: f32) -> bool {
    if !p.rule_room {
        return false;
    }
    let longest = p.ring_longest_m.max(asker_m) + p.s_queue;
    after < longest.min(lane_m - 0.01)
}

/// CONTRACT 19.6's walk of waits, on numbers: from `start`'s head to the lane it wants, to
/// that lane's head, and so on, for at most `out.len()` steps. Each edge is judged by its
/// own head: the lane it wants has no room for it. The last edge, back into `target`, is
/// judged against `target_room` (the room `target` keeps after the grant being decided;
/// `f32::NEG_INFINITY` takes any return as closing). `Some(n)`: the walk reaches `target`,
/// with the `n` lanes passed on the way (`start` and `target` apart) in `out`. `None`: a lane
/// without a head, a head that stops the walk, a lane with room for its head, or too long.
pub fn ring_walk(
    start: u32,
    target: u32,
    target_room: f32,
    out: &mut [u32],
    head: impl Fn(u32) -> Option<WalkHead>,
) -> Option<usize> {
    let mut l = start;
    for (step, slot) in out.iter_mut().enumerate() {
        let h = head(l)?;
        if h.stops {
            return None;
        }
        if h.wants == target {
            return (target_room < h.need).then_some(step);
        }
        if h.room >= h.need {
            return None;
        }
        *slot = h.wants;
        l = h.wants;
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::follow::{safe_speed, travel};

    /// CONTRACT 16.7, on the traced case (day a seed 1, trip 14984 at J218): at the yellow's
    /// first tick 102.45 m before its line at 5.337 m/s, braking 0.13942 m/s², a right turn
    /// ahead whose box allows 1.078 m/s, a yellow of 30 s. It used to keep its right (it
    /// could not stop by 0.3 m) and crossed 34 s into the red at 1.17 m/s.
    #[test]
    fn s13_the_traced_vehicle_stops_and_holds_no_right_at_the_red() {
        let p = StepParams::default();
        let tau = 2.0;
        let mut v = Veh::default();
        v.trip.vehicle.length_m = 8.6479;
        v.trip.vehicle.acceleration_m_s2 = 0.08387;
        v.trip.vehicle.braking_m_s2 = 0.13942;
        v.trip.vehicle.top_speed_m_s = 5.94;
        v.speed_factor = 0.914_546;
        v.v = 5.336_998;
        let (cap, yellow) = (1.077_814_5, 30.0);
        let mut dist = 102.451_47;
        // As before 16.7: it cannot stop, so "cannot stop" alone kept it.
        assert!(!can_stop(&p, &v, dist, tau));
        let f = stop_factor(&p, &v, dist);
        assert!(f > 1.0 && f < 1.02, "{f}");
        // (a): slowing for its turn it is not over its line in the yellow, so (b): no right.
        assert!(!over_before_red_at(&p, &v, cap, dist, yellow, tau, false));
        assert!(!yellow_keeps_at(&p, &v, cap, dist, yellow, tau, false));
        // Without the turn it would be over in time and keep it.
        assert!(over_before_red_at(
            &p,
            &v,
            f32::INFINITY,
            dist,
            yellow,
            tau,
            false
        ));
        assert!(yellow_keeps_at(
            &p,
            &v,
            f32::INFINITY,
            dist,
            yellow,
            tau,
            false
        ));
        // (b): with the right given back, the following rule's cap for the line stops it
        // before the line, braking at most `stop_brake_bound` times its figure; it never crosses.
        let b = v.trip.vehicle.braking_m_s2;
        let mut t = 0.0;
        let mut worst: f32 = 0.0;
        while v.v > 0.0 {
            let gap = dist - p.line_margin_m;
            let v2 = v.v.min(safe_speed(gap, 0.0, 1.0, v.v, b, tau, 0.0));
            worst = worst.max((v.v - v2) / tau / b);
            let ds = travel(v.v, v2, b, tau).min(gap.max(0.0));
            dist -= ds;
            v.v = v2;
            t += tau;
            assert!(dist >= 0.0, "past the line at {t} s");
            assert!(t < 200.0);
        }
        assert!(worst <= p.stop_brake_bound, "{worst}");
        assert!((0.0..2.0).contains(&dist), "{dist} m short");
    }

    /// CONTRACT 16.7 (c) and (d): one that would need more than the bound keeps its right;
    /// on red, one that can stop within the bound gives it back.
    #[test]
    fn s13_beyond_the_bound_keeps_and_within_it_gives_back() {
        let p = StepParams::default();
        let mut v = Veh::default();
        v.trip.vehicle.acceleration_m_s2 = 0.08;
        v.trip.vehicle.braking_m_s2 = 0.13;
        v.trip.vehicle.top_speed_m_s = 6.0;
        v.v = 5.0;
        // 5 m/s needs 96 m at 0.13; 40 m needs 2.4 times: beyond the bound.
        let dist = 40.0;
        assert!(stop_factor(&p, &v, dist) > p.stop_brake_bound);
        // A turn of 0.5 m/s ahead and a yellow of 2 s: not over in time, yet kept (c).
        assert!(!over_before_red_at(&p, &v, 0.5, dist, 2.0, 2.0, false));
        assert!(yellow_keeps_at(&p, &v, 0.5, dist, 2.0, 2.0, false));
        // 70 m needs 1.4 times: within the bound, so on red it is given back (d).
        assert!(stop_factor(&p, &v, 70.0) <= p.stop_brake_bound);
        assert!(stop_factor(&p, &v, 70.0) > 1.0);
    }

    /// CONTRACT 23.27 (g) and 23.28: a vehicle standing with its front past its line stops
    /// where it stands while it holds no right (it was given there); once it holds one, its
    /// front past the line cannot stop and it keeps the right.
    #[test]
    fn over_the_line_stops_only_without_a_right() {
        let p = StepParams::default();
        let mut v = Veh {
            v: 0.0,
            flags: flag::EMB_OVER_LINE,
            ..Veh::default()
        };
        assert!(can_stop(&p, &v, -1.5, 2.0), "given over the line, no right");
        v.ncommit = 1;
        assert!(
            !can_stop(&p, &v, -1.5, 2.0),
            "over the line, holding a right"
        );
        v.flags = 0;
        v.ncommit = 0;
        assert!(!can_stop(&p, &v, -1.5, 2.0), "over the line, not given so");
        assert!(can_stop(&p, &v, 0.3, 2.0), "standing short of the line");
    }

    /// CONTRACT 19.1 (2026-12-07, with 27.13): on a curved multi-lane segment whose lanes
    /// differ in length, a stop lies at the same fraction of each lane's length as in the
    /// measure it was given in (kerb lane by default; lane 0 for a K17 far-side crossing),
    /// and a lane change abreast never jumps past the stop.
    #[test]
    fn stop_offset_abreast_across_unequal_lanes() {
        use crate::net::{Crossing, Lane};
        let mut net = Net::default();
        // Node 0 with two lanes on a bend: inner lane 0 (100 m), kerb lane 1 (128 m).
        net.node_lanes.push(2);
        net.node_lane0.push(0);
        net.lanes.push(Lane {
            length: 100.0,
            node: 0,
            lane_no: 0,
            movement: NONE,
            junction: NONE,
            pt_off: 0,
            pt_len: 0,
            v_cap: f32::INFINITY,
            lot: NONE,
        });
        net.lanes.push(Lane {
            length: 128.0,
            node: 0,
            lane_no: 1,
            movement: NONE,
            junction: NONE,
            pt_off: 0,
            pt_len: 0,
            v_cap: f32::INFINITY,
            lot: NONE,
        });
        // Node 1 with two equal-length lanes (80 m each).
        net.node_lanes.push(2);
        net.node_lane0.push(2);
        for k in 0..2 {
            net.lanes.push(Lane {
                length: 80.0,
                node: 1,
                lane_no: k,
                movement: NONE,
                junction: NONE,
                pt_off: 0,
                pt_len: 0,
                v_cap: f32::INFINITY,
                lot: NONE,
            });
        }
        let p = StepParams::default();
        let mut v = Veh::default();
        v.trip.vehicle.length_m = 6.0;
        v.trip.vehicle.front_m = 4.0;
        v.dest_node = 0;
        // Stop at 75% of kerb lane (96 m of 128 m) -> 75 m in inner lane (100 m).
        v.dest_off = 96.0;
        assert_eq!(stop_ref_lane(&net, &v), 1);
        assert_eq!(stop_abreast(&net, &v, 1), 96.0);
        assert!((stop_abreast(&net, &v, 0) - 75.0).abs() < 1e-4);
        assert!((stop_on(&net, &p, &v, 0) - 75.0).abs() < 1e-4);
        // Changing lane abreast from inner lane (just before 75 m) to kerb lane lands just
        // before 96 m — never past the stop.
        let s_inner = 74.5;
        assert!(s_inner < stop_abreast(&net, &v, 0));
        let s_outer = net.abreast(0, 1, s_inner);
        assert!(s_outer < stop_abreast(&net, &v, 1));

        // 19.2 rear-clear clamp applies in the target lane's own length.
        v.dest_off = 2.56; // 2% of 128 m -> 2.0 m in lane 0, clamped to 6.1 m.
        assert!((stop_abreast(&net, &v, 0) - 2.0).abs() < 1e-4);
        assert!((stop_on(&net, &p, &v, 0) - (6.0 + KERB_REAR_CLEAR_M)).abs() < 1e-4);

        // 19.9 short-lane clamp applies against the target lane's length (not the kerb's).
        let mut v_short = v;
        v_short.trip.vehicle.length_m = 105.0;
        assert!((stop_on(&net, &p, &v_short, 0) - (100.0 - p.line_margin_m)).abs() < 1e-4);
        assert!((stop_on(&net, &p, &v_short, 1) - (105.0 + KERB_REAR_CLEAR_M)).abs() < 1e-4);

        // K17 far-side crossing: `dest_off` is measured in lane 0 (innermost).
        net.group_cross.push(0);
        net.crossings.push(Crossing {
            lane: 0,
            entry: 0,
            far_node: 0,
            far_off: 50.0,
            cl_off: 0,
            cl_len: 0,
        });
        v.seat = 0;
        v.dest_off = 50.0; // 50% of inner lane (100 m) -> 64 m in kerb lane (128 m).
        assert_eq!(stop_ref_lane(&net, &v), 0);
        assert_eq!(stop_abreast(&net, &v, 0), 50.0);
        assert!((stop_abreast(&net, &v, 1) - 64.0).abs() < 1e-4);

        // Embedded stop (12.2, 23.27 (a)): host offset mapped abreast from kerb lane, `front_m`
        // added unscaled along the target lane.
        v.flags = flag::EMB_STOP;
        v.dest_off = 64.0 + 4.0; // host stop 64 m in kerb lane (50%) + front_m 4 m.
        assert_eq!(stop_ref_lane(&net, &v), 1);
        assert_eq!(stop_abreast(&net, &v, 1), 68.0);
        assert!((stop_abreast(&net, &v, 0) - (50.0 + 4.0)).abs() < 1e-4);

        // Equal-length lanes keep `dest_off` to the bit.
        v.dest_node = 1;
        v.dest_off = 37.123_455;
        assert_eq!(stop_abreast(&net, &v, 2).to_bits(), v.dest_off.to_bits());
        assert_eq!(stop_abreast(&net, &v, 3).to_bits(), v.dest_off.to_bits());
    }

    /// S11 Case 4: a non-head left released on yellow (`flag::RELEASED_BEHIND`) keeps its
    /// grant only while it can still reach the line before the yellow ends; once delayed behind
    /// a leader so it will miss the yellow, it gives the grant back on yellow while it can
    /// still stop (never spilling into red), while a released head keeps its grant through
    /// yellow and all-red.
    #[test]
    fn s11_case4_released_behind_gives_back_when_delayed_on_yellow() {
        use crate::net::{JunctionC, Lane, Movement};
        let mut net = Net::default();
        net.node_control.push(Control::Signal);
        net.node_group.push(0);
        net.junctions.push(JunctionC {
            mov_off: 0,
            mov_len: 1,
            signal: 0,
            app_off: 0,
            app_len: 1,
        });
        // Lane 0: signalled road approach (160 m); Lane 1: left-turn box (v_cap 2.5 m/s);
        // Lane 2: exit road lane.
        net.lanes.push(Lane {
            length: 160.0,
            node: 0,
            lane_no: 0,
            movement: NONE,
            junction: 0,
            pt_off: 0,
            pt_len: 0,
            v_cap: f32::INFINITY,
            lot: NONE,
        });
        net.lanes.push(Lane {
            length: 20.0,
            node: NONE,
            lane_no: 0,
            movement: 0,
            junction: 0,
            pt_off: 0,
            pt_len: 0,
            v_cap: 2.5,
            lot: NONE,
        });
        net.lanes.push(Lane {
            length: 100.0,
            node: 0,
            lane_no: 0,
            movement: NONE,
            junction: NONE,
            pt_off: 0,
            pt_len: 0,
            v_cap: f32::INFINITY,
            lot: NONE,
        });
        net.movements.push(Movement {
            junction: 0,
            turn: 0,
            from_lane: 0,
            to_lane: 2,
            lane: 1,
            edge: 0,
            kind: TurnKind::Left,
            conf_off: 0,
            conf_len: 0,
        });
        let p = StepParams::default();
        let tau = 2.0;
        let mut v = Veh {
            lane: 0,
            speed_factor: 1.0,
            v: 0.0,
            flags: flag::STOOD_GREEN,
            ..Veh::default()
        };
        v.trip.vehicle.acceleration_m_s2 = 0.10;
        v.trip.vehicle.braking_m_s2 = 0.14;
        v.trip.vehicle.top_speed_m_s = 5.0;
        v.trip.vehicle.length_m = 8.6;

        // 1. At 6 s into a 30 s yellow (24 s left), standing 10.97 m back (like trip 2870 on
        //    recorded d_s3): non-head release is granted, and kept while on track.
        let mut sig = vec![SignalState {
            lights: [Light::Yellow, Light::Red],
            timers: [24.0, 24.0],
            ..SignalState::default()
        }];
        assert!(released(&net, &sig, &[], &p, &v, 0, 10.97, tau, false));
        v.flags |= flag::RELEASED | flag::RELEASED_BEHIND;
        assert!(!must_give_back(
            &net,
            &sig,
            &[false],
            &p,
            &v,
            0,
            10.97,
            tau,
            0.0,
            false
        ));

        // 2. Delayed behind its leader: at 10 s of yellow left it is still 6.0 m back at
        //    0.2 m/s (can still stop, will miss the yellow). It must give back on yellow and
        //    must not be re-granted.
        sig[0].timers = [10.0, 10.0];
        v.v = 0.2;
        assert!(can_stop(&p, &v, 6.0, tau));
        assert!(must_give_back(
            &net,
            &sig,
            &[false],
            &p,
            &v,
            0,
            6.0,
            tau,
            0.0,
            false
        ));
        assert!(!released(&net, &sig, &[], &p, &v, 0, 6.0, tau, false));

        // 3. Already close to the line and moving fast enough to clear in the last tick of
        //    yellow (1.5 m at 2.0 m/s, 2.0 s left): kept via 16.7 yellow_ok so it clears on
        //    yellow rather than hard-braking.
        sig[0].timers = [2.0, 2.0];
        v.v = 2.0;
        assert!(!must_give_back(
            &net,
            &sig,
            &[false],
            &p,
            &v,
            0,
            1.5,
            tau,
            0.0,
            false
        ));

        // 4. Contrast: a released head (no RELEASED_BEHIND) keeps its grant through yellow and
        //    all-red as before.
        v.v = 0.2;
        v.flags = flag::STOOD_GREEN | flag::STOOD_AT_LINE | flag::RELEASED;
        sig[0].timers = [10.0, 20.0];
        assert!(!must_give_back(
            &net,
            &sig,
            &[false],
            &p,
            &v,
            0,
            2.0,
            tau,
            0.0,
            false
        ));
        sig[0].lights = [Light::Red, Light::Red];
        sig[0].timers = [10.0, 10.0];
        assert!(!must_give_back(
            &net,
            &sig,
            &[false],
            &p,
            &v,
            0,
            2.0,
            tau,
            0.0,
            false
        ));
    }
}
