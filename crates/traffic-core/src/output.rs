//! What a call leaves (CONTRACT.md 3): poses interpolated between the last two ticks, the
//! ordered lists per segment direction and per box, the census, the signal views.

use traffic_contract::{
    Census, Direction, Hold, Light, ListEntry, OrderedLists, Place, Pose, SignalView, StepOutput,
    Vec3, VehicleSlot, VehicleState,
};

use crate::rules::NONE;
use std::sync::atomic::{AtomicU32, Ordering};

use crate::pool::SyncPtr;
use crate::state::{flag, Phase, Veh};
use crate::Core;

fn pose_of(core: &Core, i: usize) -> Pose {
    let v = &core.veh[i];
    let ty = &v.trip.vehicle;
    let back = if ty.front_m > 0.0 && ty.front_m < ty.length_m {
        ty.front_m
    } else {
        ty.length_m * 0.5
    };
    let mut lane = v.lane;
    let mut s = v.s - back;
    if s < 0.0 && v.prev_lane != NONE {
        lane = v.prev_lane;
        s += core.net.lanes[lane as usize].length;
    }
    let (p, h) = core.net.point_at(lane, s);
    let (sn, cs) = crate::math::sin_cos(h);
    // Right-hand normal of the heading is (sin h, -cos h).
    Pose {
        position: Vec3 {
            x: p[0] + sn * v.lat,
            y: p[1] - cs * v.lat,
            z: p[2],
        },
        heading: h,
    }
}

/// Everything [`pose_of`] reads of vehicle `v` (the network aside, which a rebuild changes:
/// it clears `Core::pose_key`). The same inputs make the same pose, bit for bit.
#[inline]
fn pose_inputs(v: &Veh) -> [u32; 6] {
    [
        v.lane,
        v.prev_lane,
        v.s.to_bits(),
        v.lat.to_bits(),
        v.trip.vehicle.length_m.to_bits(),
        v.trip.vehicle.front_m.to_bits(),
    ]
}

/// The road lane `lane` is as a place at its start.
fn lane_place(core: &Core, lane: u32) -> Place {
    let l = &core.net.lanes[lane as usize];
    if l.node == NONE {
        return Place::Nowhere;
    }
    Place::Road {
        segment: core.net.node_segment[l.node as usize],
        direction: if l.node.is_multiple_of(2) {
            Direction::AToB
        } else {
            Direction::BToA
        },
        lane: l.lane_no,
        offset_m: 0.0,
    }
}

/// Measures: why a driving vehicle stands, and the road lane it waits to enter.
fn hold_of(core: &Core, i: usize) -> (Hold, Place) {
    let v = &core.veh[i];
    if v.v >= core.p.standing_speed {
        return (Hold::None, Place::Nowhere);
    }
    let net = &core.net;
    let lane = &net.lanes[v.lane as usize];
    if lane.is_box() {
        let to = net.movements[lane.movement as usize].to_lane;
        return (Hold::BoxExit, lane_place(core, to));
    }
    // The vehicle ahead on its own lane.
    let pos = core.lists.list_pos[i] as usize;
    let items = core.lists.lane(v.lane);
    let close = 3.0 * core.p.s_queue + core.p.s_min;
    if pos > 0 && items.get(pos) == Some(&(i as u32)) {
        let a = &core.veh[items[pos - 1] as usize];
        if a.lane == v.lane && a.s - a.trip.vehicle.length_m - v.s < close {
            return (Hold::Leader, Place::Nowhere);
        }
    }
    if lane.length - v.s < core.p.stop_zone_m {
        let mov = if v.ncommit > 0 {
            v.commits[0]
        } else {
            core.next[i].req_mov
        };
        let wants = if mov != NONE {
            lane_place(core, net.movements[mov as usize].to_lane)
        } else {
            Place::Nowhere
        };
        let node = lane.node as usize;
        let j = lane.junction;
        if j != NONE {
            let jc = &net.junctions[j as usize];
            if jc.signal != NONE && net.node_control[node] == traffic_contract::Control::Signal {
                let light = core.sig[jc.signal as usize].lights[net.node_group[node] as usize];
                if light != Light::Green && v.ncommit == 0 {
                    return (Hold::Red, wants);
                }
            }
        }
        if v.seat != NONE && lane.node == v.dest_node {
            return (Hold::Arrival, wants);
        }
        if v.ncommit == 0 {
            return (Hold::NoGrant, wants);
        }
        return (Hold::Other, wants);
    }
    if let Some((l, driven)) = core.lists.exit_leader(&core.veh, v.lane) {
        let lv = &core.veh[l as usize];
        if lane.length - v.s + driven - lv.trip.vehicle.length_m < close {
            return (Hold::Leader, Place::Nowhere);
        }
    }
    if v.seat != NONE && lane.node == v.dest_node {
        return (Hold::Arrival, Place::Nowhere);
    }
    (Hold::Other, Place::Nowhere)
}

/// After one of the last two ticks of a call: the previous pose becomes the current one's
/// predecessor (CONTRACT.md 8.1: poses interpolated between the last two ticks).
pub(crate) fn shift_poses(core: &mut Core) {
    let n = core.lists.order.len();
    if n == 0 {
        return;
    }
    let prev = SyncPtr::new(&mut core.pose_prev);
    let cur = SyncPtr::new(&mut core.pose_cur);
    let fresh = SyncPtr::new(&mut core.pose_fresh);
    let keys = SyncPtr::new(&mut core.pose_key);
    let core: &Core = core;
    let order = &core.lists.order;
    let per = core.p.chunk.max(1);
    core.pool.run(n.div_ceil(per), &|c, _w| {
        for &i in &order[c * per..(c * per + per).min(n)] {
            let i = i as usize;
            if !matches!(core.veh[i].phase, Phase::Driving | Phase::InLot) {
                continue;
            }
            // SAFETY: each slot appears once in `order`; the chunks write disjoint slots.
            let key = unsafe { keys.get(i) };
            let inputs = pose_inputs(&core.veh[i]);
            let p = if *key == inputs {
                // SAFETY: as below; `pose_cur` was made from these inputs.
                unsafe { *cur.get(i) }
            } else {
                *key = inputs;
                pose_of(core, i)
            };
            // SAFETY: each slot appears once in `order`; the chunks write disjoint slots.
            unsafe {
                let f = fresh.get(i);
                *prev.get(i) = if *f { p } else { *cur.get(i) };
                *f = false;
                *cur.get(i) = p;
            }
        }
    });
}

/// The drawn pose of slot `i`; none in the embedded mode without poses (E9).
#[inline]
fn pose_at(c: &Core, i: usize, alpha: f32) -> Pose {
    if c.emb.on && !c.p.emb_poses {
        Pose::default()
    } else {
        lerp_pose(c.pose_prev[i], c.pose_cur[i], alpha)
    }
}

fn lerp_pose(a: Pose, b: Pose, t: f32) -> Pose {
    let mut dh = b.heading - a.heading;
    while dh > std::f32::consts::PI {
        dh -= 2.0 * std::f32::consts::PI;
    }
    while dh < -std::f32::consts::PI {
        dh += 2.0 * std::f32::consts::PI;
    }
    Pose {
        position: Vec3 {
            x: a.position.x + (b.position.x - a.position.x) * t,
            y: a.position.y + (b.position.y - a.position.y) * t,
            z: a.position.z + (b.position.z - a.position.z) * t,
        },
        heading: a.heading + dh * t,
    }
}

/// Builds the call's output; `alpha` is the share of a tick the accumulator holds. The
/// views, the per-segment and per-box lists are made in parallel, each chunk writing its own
/// slots or ranges; the result does not depend on the threads.
pub(crate) fn build(core: &mut Core, alpha: f32) {
    let per = core.p.chunk.max(1);
    // ---- views
    {
        let views = SyncPtr::new(&mut core.out.views);
        let on_net = AtomicU32::new(0);
        let waiting = AtomicU32::new(0);
        let c: &Core = core;
        let net = &c.net;
        let order = &c.lists.order;
        let n = order.len();
        c.pool.run(n.div_ceil(per), &|k, _w| {
            let (mut on, mut wt) = (0u32, 0u32);
            for &i in &order[k * per..(k * per + per).min(n)] {
                let i = i as usize;
                let v = &c.veh[i];
                // SAFETY: each slot appears once in `order`.
                let view = unsafe { views.get(i) };
                view.trip = v.trip.trip;
                view.vehicle_type = v.trip.vehicle.id;
                view.speed_m_s = v.v;
                view.length_m = v.trip.vehicle.length_m;
                view.seat = (v.seat != NONE)
                    .then(|| traffic_contract::SeatGroupId(c.group_ids[v.seat as usize]));
                match v.phase {
                    Phase::Driving => {
                        on += 1;
                        let lane = &net.lanes[v.lane as usize];
                        if lane.is_box() {
                            let m = &net.movements[lane.movement as usize];
                            view.state = VehicleState::InBox;
                            view.place = Place::Box {
                                junction: m.junction,
                                turn: m.turn,
                                offset_m: v.s,
                            };
                        } else {
                            view.state = VehicleState::OnRoad;
                            let seg = net.node_segment[lane.node as usize];
                            view.place = Place::Road {
                                segment: seg,
                                direction: if lane.node.is_multiple_of(2) {
                                    Direction::AToB
                                } else {
                                    Direction::BToA
                                },
                                lane: lane.lane_no,
                                offset_m: v.s,
                            };
                        }
                        view.pose = pose_at(c, i, alpha);
                        (view.hold, view.wants) = hold_of(c, i);
                    }
                    Phase::InLot => {
                        on += 1;
                        let lane = &net.lanes[v.lane as usize];
                        let ll = &net.lot_lanes[lane.lot as usize];
                        view.state = VehicleState::InLot;
                        view.place = if ll.cross != NONE {
                            Place::Crossing {
                                crossing: ll.cross,
                                offset_m: v.s,
                            }
                        } else {
                            Place::Lot {
                                lot: ll.lot,
                                curve: ll.curve,
                                leaving: ll.exit,
                                offset_m: v.s,
                            }
                        };
                        view.pose = pose_at(c, i, alpha);
                        view.wants = Place::Nowhere;
                        view.hold = if v.v >= c.p.standing_speed {
                            Hold::None
                        } else if v.s >= lane.length - 3.0 {
                            v.hold
                        } else {
                            Hold::Leader
                        };
                    }
                    Phase::Waiting => {
                        wt += 1;
                        view.state = VehicleState::WaitingAtOrigin;
                        view.place = Place::Nowhere;
                        view.hold = v.hold;
                        view.wants = Place::Nowhere;
                    }
                    _ => {}
                }
            }
            on_net.fetch_add(on, Ordering::Relaxed);
            waiting.fetch_add(wt, Ordering::Relaxed);
        });
        core.out.on_network = on_net.into_inner();
        core.out.waiting = waiting.into_inner();
    }
    for &i in &core.ended {
        let view = &mut core.out.views[i as usize];
        view.state = VehicleState::Ended;
        view.place = Place::Nowhere;
        view.speed_m_s = 0.0;
        view.seat = None;
        view.hold = Hold::None;
        view.wants = Place::Nowhere;
    }

    // ---- per segment direction, front first
    let nodes = core.net.node_lanes.len();
    // The directions and junctions of the lanes with a vehicle in the lane lists.
    {
        let out = &mut core.out;
        let (sa, ba) = (&mut out.seg_active, &mut out.box_active);
        sa.clear();
        ba.clear();
        for &l in &core.lists.occupied[..core.lists.occupied_len] {
            let lane = &core.net.lanes[l as usize];
            if lane.is_box() {
                ba.push(core.net.movements[lane.movement as usize].junction);
            } else if lane.node != NONE {
                sa.push(lane.node);
            }
        }
        sa.sort_unstable();
        sa.dedup();
        ba.sort_unstable();
        ba.dedup();
    }
    {
        let out = &mut core.out;
        let (off, items) = (&mut out.seg_off, &mut out.seg_items);
        fill_lists(
            &core.pool,
            nodes,
            Some(&out.seg_active),
            off,
            items,
            &|n, f| {
                let net = &core.net;
                for k in 0..net.node_lanes[n] {
                    let l = net.node_lane0[n] + k as u32;
                    for &x in core.lists.lane(l) {
                        let v = &core.veh[x as usize];
                        if v.phase == Phase::Driving && v.lane == l {
                            f(x);
                        }
                    }
                }
            },
            &|a, b| crate::state::front_first(&core.veh[a as usize], &core.veh[b as usize]),
        );
    }
    // ---- per box, nearest the exit first
    {
        let out = &mut core.out;
        let (off, items) = (&mut out.box_off, &mut out.box_items);
        let junctions = core.net.junctions.len();
        fill_lists(
            &core.pool,
            junctions,
            Some(&out.box_active),
            off,
            items,
            &|jx, f| {
                let net = &core.net;
                let j = &net.junctions[jx];
                for m in j.mov_off..j.mov_off + j.mov_len {
                    let l = net.movements[m as usize].lane;
                    for &x in core.lists.lane(l) {
                        let v = &core.veh[x as usize];
                        if v.phase == Phase::Driving && v.lane == l {
                            f(x);
                        }
                    }
                }
            },
            &|a, b| {
                let lanes = &core.net.lanes;
                let (va, vb) = (&core.veh[a as usize], &core.veh[b as usize]);
                let ra = lanes[va.lane as usize].length - va.s;
                let rb = lanes[vb.lane as usize].length - vb.s;
                ra.total_cmp(&rb).then(crate::state::given_first(va, vb))
            },
        );
    }
    // ---- per lot curve and direction, front first (CONTRACT 14.5)
    {
        let out = &mut core.out;
        let (off, items) = (&mut out.lot_off, &mut out.lot_items);
        let lists = core.net.lot_list_lane.len();
        if !core.net.lot_lists_any {
            // No lot list has a lane (the embedded mode): every list is empty. The offsets
            // are all 0, written again only when they are not (the last is the total).
            if off.len() != lists + 1 || off[lists] != 0 {
                off.clear();
                off.resize(lists + 1, 0);
            }
            items.clear();
        } else {
            fill_lists(
                &core.pool,
                core.net.lot_list_lane.len(),
                None,
                off,
                items,
                &|li, f| {
                    let l = core.net.lot_list_lane[li];
                    if l == NONE {
                        return;
                    }
                    for &x in core.lists.lane(l) {
                        let v = &core.veh[x as usize];
                        if v.phase == Phase::InLot && v.lane == l {
                            f(x);
                        }
                    }
                },
                &|a, b| crate::state::front_first(&core.veh[a as usize], &core.veh[b as usize]),
            );
        }
    }
    // ---- per building with a lot, its queue in trip order (CONTRACT 14.5; one counting pass)
    {
        let out = &mut core.out;
        let buildings = core.net.building_node.len();
        let off = &mut out.queue_off;
        off.clear();
        off.resize(buildings + 1, 0);
        let queued = |x: u32| {
            let v = &core.veh[x as usize];
            v.phase == Phase::Waiting
                && v.origin != NONE
                && v.flags & (flag::KERB_START | flag::GIVEN_START) == 0
                && !core.net.exits_of(v.origin).is_empty()
        };
        for &x in &core.lists.order {
            if queued(x) {
                off[core.veh[x as usize].origin as usize + 1] += 1;
            }
        }
        for b in 0..buildings {
            off[b + 1] += off[b];
        }
        out.queue_items.clear();
        out.queue_items
            .resize(off[buildings] as usize, ListEntry::default());
        for &x in &core.lists.order {
            if queued(x) {
                let b = core.veh[x as usize].origin as usize;
                out.queue_items[off[b] as usize] = ListEntry {
                    slot: VehicleSlot(x),
                    alive: true,
                };
                off[b] += 1;
            }
        }
        for b in (1..=buildings).rev() {
            off[b] = off[b - 1];
        }
        off[0] = 0;
    }
    // ---- census: per type, in processing order (one counting pass)
    {
        let out = &mut core.out;
        let types = core.lists.types.len();
        let off = &mut out.census_off;
        off.clear();
        off.resize(types + 1, 0);
        for &x in &core.lists.order {
            let v = &core.veh[x as usize];
            if matches!(v.phase, Phase::Driving | Phase::InLot) {
                off[v.type_ix as usize + 1] += 1;
            }
        }
        for t in 0..types {
            off[t + 1] += off[t];
        }
        out.census_items.clear();
        out.census_items
            .resize(off[types] as usize, ListEntry::default());
        // off[t] is the cursor of type t during the fill, then shifted back.
        for &x in &core.lists.order {
            let v = &core.veh[x as usize];
            if matches!(v.phase, Phase::Driving | Phase::InLot) {
                let t = v.type_ix as usize;
                out.census_items[off[t] as usize] = ListEntry {
                    slot: VehicleSlot(x),
                    alive: true,
                };
                off[t] += 1;
            }
        }
        for t in (1..=types).rev() {
            off[t] = off[t - 1];
        }
        off[0] = 0;
    }
    let net = &core.net;
    let out = &mut core.out;
    // ---- signals
    for (k, &j) in net.signals.iter().enumerate() {
        let s = &core.sig[k];
        let view = &mut out.signals[k];
        *view = SignalView {
            junction: j,
            groups: [
                traffic_contract::GroupState {
                    light: s.lights[0],
                    timer_s: s.timers[0],
                },
                traffic_contract::GroupState {
                    light: s.lights[1],
                    timer_s: s.timers[1],
                },
            ],
            requests: core.sig_req[k],
            box_hold: core.sig_hold[k],
        };
    }
}

/// Gives list `i`'s slots to the callback.
type ListSource<'a> = dyn Fn(usize, &mut dyn FnMut(u32)) + Sync + 'a;

/// Lists in one flat array, `lists` of them: `each(i, push)` gives list `i`'s slots, `cmp`
/// orders a list. Counted, then filled and sorted in parallel chunks of lists.
/// `active`: the lists that may be non-empty, ascending without repeats (`None`: every list).
#[allow(clippy::too_many_arguments)]
fn fill_lists(
    pool: &crate::pool::Pool,
    lists: usize,
    active: Option<&[u32]>,
    off: &mut Vec<u32>,
    items: &mut Vec<ListEntry>,
    each: &ListSource<'_>,
    cmp: &(dyn Fn(u32, u32) -> std::cmp::Ordering + Sync),
) {
    const PER: usize = 256;
    off.clear();
    off.resize(lists + 1, 0);
    // The k-th list to fill: the k-th active one, or list k.
    let count = active.map_or(lists, <[u32]>::len);
    let at = |k: usize| active.map_or(k, |a| a[k] as usize);
    {
        let o = SyncPtr::new(off);
        pool.run(count.div_ceil(PER), &|k, _w| {
            for i in (k * PER..(k * PER + PER).min(count)).map(at) {
                let mut cnt = 0u32;
                each(i, &mut |_| cnt += 1);
                // SAFETY: each list is counted by one chunk.
                unsafe { *o.get(i + 1) = cnt };
            }
        });
    }
    for i in 0..lists {
        off[i + 1] += off[i];
    }
    items.clear();
    items.resize(off[lists] as usize, ListEntry::default());
    let it = SyncPtr::new(items);
    let off: &[u32] = off;
    pool.run(count.div_ceil(PER), &|k, _w| {
        for i in (k * PER..(k * PER + PER).min(count)).map(at) {
            let (a, b) = (off[i] as usize, off[i + 1] as usize);
            // SAFETY: lists own disjoint ranges `off[i]..off[i + 1]`.
            let dst = unsafe { it.slice(a, b - a) };
            let mut w = 0;
            each(i, &mut |x| {
                dst[w] = ListEntry {
                    slot: VehicleSlot(x),
                    alive: true,
                };
                w += 1;
            });
            dst.sort_unstable_by(|p, q| cmp(p.slot.0, q.slot.0));
        }
    });
}

pub(crate) fn view(core: &Core) -> StepOutput<'_> {
    let out = &core.out;
    let on_network = if core.emb.on && !core.p.emb_poses {
        core.lists.order.len() as u32
    } else {
        out.on_network
    };
    let mut stats = core.stats;
    stats.vehicles_on_network = on_network;
    stats.waiting_at_origin = out.waiting;
    StepOutput {
        now: core.now(),
        vehicles: &out.views,
        segment_lists: OrderedLists {
            offsets: &out.seg_off,
            entries: &out.seg_items,
        },
        box_lists: OrderedLists {
            offsets: &out.box_off,
            entries: &out.box_items,
        },
        lot_lists: OrderedLists {
            offsets: &out.lot_off,
            entries: &out.lot_items,
        },
        building_queues: OrderedLists {
            offsets: &out.queue_off,
            entries: &out.queue_items,
        },
        census: Census {
            vehicles: on_network,
            waiting: out.waiting,
            types: &out.census_types,
            by_type: OrderedLists {
                offsets: &out.census_off,
                entries: &out.census_items,
            },
        },
        signals: &out.signals,
        events: &out.events,
        phase_ns: &core.phase_ns,
        book: &core.taken,
        stats,
    }
}
