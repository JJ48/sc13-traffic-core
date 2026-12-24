//! Building and rebuilding (CONTRACT.md 4.5). The first call sizes everything; later calls
//! are road edits: state is carried over by identity (segment ids, junction ids, seat group
//! ids, turn keys), vehicles on a removed lane or box are placed again at their origin's
//! curb (giving their seat back), vehicles whose route no longer exists plan again, and
//! junctions whose approaches changed are reset (section 6.5).

use std::collections::HashMap;

use traffic_contract::{Event, Network, RequestFlags, SeatGroupId, SignalView};

use crate::net::Net;
use crate::rules::{PlanScratch, RefreshScratch, SignalState, NONE};
use crate::state::{flag, DriveKey, Phase, MAX_COMMITS};
use crate::Core;

/// (segment id, direction index) of a node.
fn node_key(net: &Net, node: u32) -> (u32, u32) {
    (
        net.segment_ids[net.node_segment[node as usize] as usize],
        node % 2,
    )
}

/// (segment id, direction, lane number) of a road lane, or a movement key for a box lane.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
enum LaneKey {
    Road(u32, u32, u8),
    Box(u32, (u32, u32, u8), (u32, u32, u8)),
    /// A lot lane: building id, curve index in its lot, leaving.
    Lot(u32, u16, bool),
    /// A crossing lane (CONTRACT 22.14): building id, the curve index of the entry it joins.
    Cross(u32, u16),
}

fn road_key(net: &Net, lane: u32) -> (u32, u32, u8) {
    let l = &net.lanes[lane as usize];
    let (s, d) = node_key(net, l.node);
    (s, d, l.lane_no)
}

fn lane_key(net: &Net, lane: u32) -> LaneKey {
    let l = &net.lanes[lane as usize];
    if l.is_lot() {
        let ll = &net.lot_lanes[l.lot as usize];
        if ll.cross != NONE {
            LaneKey::Cross(net.building_id_of[ll.building as usize], ll.curve)
        } else {
            LaneKey::Lot(net.building_id_of[ll.building as usize], ll.curve, ll.exit)
        }
    } else if l.is_box() {
        let m = &net.movements[l.movement as usize];
        LaneKey::Box(
            net.junction_ids[m.junction as usize],
            road_key(net, m.from_lane),
            road_key(net, m.to_lane),
        )
    } else {
        let (s, d, k) = road_key(net, lane);
        LaneKey::Road(s, d, k)
    }
}

fn edge_key(net: &Net, e: u32) -> (u32, u32, u32, u32, u32) {
    let (fs, fd) = node_key(net, net.edge_from[e as usize]);
    let (ts, td) = node_key(net, net.edge_to[e as usize]);
    (
        fs,
        fd,
        ts,
        td,
        net.junction_ids[net.edge_junction[e as usize] as usize],
    )
}

/// The approaches of a junction with their groups, for deciding whether its signal resets.
fn approach_key(net: &Net, j: usize) -> Vec<(u32, u32, u8)> {
    let jc = &net.junctions[j];
    let mut v: Vec<_> = net.app_nodes[jc.app_off as usize..(jc.app_off + jc.app_len) as usize]
        .iter()
        .map(|&n| {
            let (s, d) = node_key(net, n);
            (s, d, net.node_group[n as usize])
        })
        .collect();
    v.sort_unstable();
    v
}

pub(crate) fn rebuild(core: &mut Core, network: &Network) {
    rebuild_as(core, network, false);
}

/// [`rebuild`]; `embedding`: called while the embedded mode is being built (`emb.on` is not
/// set yet, so the flow pack's auto setting must not read the step as stand-alone).
pub(crate) fn rebuild_as(core: &mut Core, network: &Network, embedding: bool) {
    // Events of an edit happen between calls (section 3.5: tick 0, the time of the edit).
    core.event_clock = (0, core.now());
    // Lane and movement numbers change: no compute result, queued request or pending job carries
    // over.
    core.drive_keys.fill(DriveKey::STALE);
    // The lanes' places change: no pose carries over by its inputs.
    core.pose_key.fill([NONE; 6]);
    core.reqs.clear();
    core.req_out.fill(None);
    core.jobs.clear();
    core.plan_asks.clear();
    core.s13_seen.fill((NONE, NONE));
    core.joins_pending = 0;
    core.watch_ix = NONE;
    if core.built {
        core.edit_age = 0;
    }
    let old = std::mem::take(&mut core.net);
    let prev = (core.built && core.emb.on).then_some(&old);
    let mut net = Net::build_planned_reuse(network, &core.cfg.net, core.lane_plan.as_ref(), prev);
    // With the flow pack on, curves (box lanes, lot
    // curves, crossings) take at least `FLOW_TURN_LATERAL_ACCEL`. Read at every build, so a
    // host that sets `flow_pack` before `build_embedded` gets it; `cfg.net` (the config
    // digest) is never changed.
    let flow = if embedding {
        core.p.flow_pack == 1
    } else {
        core.flow_on()
    };
    if flow && core.cfg.net.lateral_accel < crate::FLOW_TURN_LATERAL_ACCEL {
        net.set_curve_caps(crate::FLOW_TURN_LATERAL_ACCEL, &core.cfg.net);
    } else if flow {
        net.uncap_straight_seams();
    }
    let first = !core.built;
    let lanes = net.lanes.len();
    let nodes = net.node_lanes.len();
    let movs = net.movements.len();

    // ---- maps from old to new
    let mut new_lane: HashMap<LaneKey, u32> = HashMap::new();
    for l in 0..lanes as u32 {
        new_lane.insert(lane_key(&net, l), l);
    }
    let mut new_node: HashMap<(u32, u32), u32> = HashMap::new();
    for n in 0..nodes as u32 {
        if net.node_lanes[n as usize] > 0 {
            new_node.insert(node_key(&net, n), n);
        }
    }
    let mut new_edge: HashMap<(u32, u32, u32, u32, u32), u32> = HashMap::new();
    for e in 0..net.edge_to.len() as u32 {
        new_edge.insert(edge_key(&net, e), e);
    }
    let map_lane = |l: u32| -> u32 {
        if l == NONE || first {
            return NONE;
        }
        new_lane.get(&lane_key(&old, l)).copied().unwrap_or(NONE)
    };
    let map_mov = |m: u32| -> u32 {
        if m == NONE {
            return NONE;
        }
        let l = map_lane(old.movements[m as usize].lane);
        if l == NONE {
            NONE
        } else {
            net.lanes[l as usize].movement
        }
    };

    // ---- route costs carried by edge identity
    let mut edge_s = vec![f32::NAN; net.edge_to.len()];
    let mut node_s = vec![f32::NAN; nodes];
    if !first {
        for e in 0..old.edge_to.len() as u32 {
            if let Some(&ne) = new_edge.get(&edge_key(&old, e)) {
                if let Some(&c) = core.costs.edge_s.get(e as usize) {
                    edge_s[ne as usize] = c;
                }
            }
        }
        for n in 0..old.node_lanes.len() as u32 {
            if old.node_lanes[n as usize] == 0 {
                continue;
            }
            if let Some(&nn) = new_node.get(&node_key(&old, n)) {
                if let Some(&c) = core.costs.node_s.get(n as usize) {
                    node_s[nn as usize] = c;
                }
            }
        }
    }
    // The planner's habit, block by block (CONTRACT 13: it outlives a road edit).
    let old_edges = old.edge_to.len();
    let k = if first || old_edges == 0 {
        0
    } else {
        core.costs.habit.len() / old_edges
    };
    let mut habit = vec![f32::NAN; net.edge_to.len() * k];
    if k > 0 {
        for e in 0..old_edges as u32 {
            if let Some(&ne) = new_edge.get(&edge_key(&old, e)) {
                let (o, n) = (e as usize * k, ne as usize * k);
                habit[n..n + k].copy_from_slice(&core.costs.habit[o..o + k]);
            }
        }
    }
    core.costs.edge_s = edge_s;
    core.costs.node_s = node_s;
    core.costs.habit = habit;
    core.rules.planner.init_costs(&net.graph(), &mut core.costs);

    // ---- the book, by seat group id
    let new_group: HashMap<u32, u32> = network
        .seat_groups
        .iter()
        .enumerate()
        .map(|(i, g)| (g.id.0, i as u32))
        .collect();
    let mut taken = vec![0u32; network.seat_groups.len()];
    let mut free = vec![0u32; network.seat_groups.len()];
    for (gi, &gid) in core.group_ids.iter().enumerate() {
        if let Some(&ng) = new_group.get(&gid) {
            free[ng as usize] = core.free[gi];
        }
    }
    let old_group_ids = std::mem::replace(
        &mut core.group_ids,
        network.seat_groups.iter().map(|g| g.id.0).collect(),
    );

    // ---- signals, by junction id; reset when the approaches changed (section 6.5)
    // OPEN: 6.5 says a rebuild resets "the junction": read as the junctions the edit
    // changed. Every request and every box hold is cleared at every junction.
    let mut sig = vec![SignalState::default(); net.signals.len()];
    let mut sig_reset = vec![false; net.signals.len()];
    let hold = vec![false; net.signals.len()];
    let old_sig: HashMap<u32, usize> = if first {
        HashMap::new()
    } else {
        old.signals
            .iter()
            .enumerate()
            .map(|(k, &j)| (old.junction_ids[j as usize], k))
            .collect()
    };
    for (k, &j) in net.signals.iter().enumerate() {
        let id = net.junction_ids[j as usize];
        match old_sig.get(&id) {
            Some(&ok)
                if approach_key(&old, old.signals[ok] as usize)
                    == approach_key(&net, j as usize) =>
            {
                // CONTRACT 0.3, 6.5: a rebuild clears every request, the box hold included
                // (the rail system sets it again); the junction's phase carries over.
                sig[k] = core.sig[ok];
                sig[k].latched = Default::default();
            }
            _ => {
                core.rules.signals.reset(&mut sig[k]);
                sig_reset[k] = true;
            }
        }
    }
    core.sig = sig;
    core.sig_hold = hold;
    core.sig_req = vec![[RequestFlags::default(); 2]; net.signals.len()];
    core.sig_end = vec![[false; 2]; net.signals.len()];
    // CONTRACT 22.8: the signal pairs joined by a short exit lane, each signal's through group
    // being the group of a straight movement into that lane at the upstream signal, and of the
    // lane's own approach at the downstream one. A signal keeps its first partner.
    core.sig_partner = vec![NONE; net.signals.len()];
    core.sig_through = vec![0; net.signals.len()];
    core.sig_chain_hold_s = vec![0.0; net.signals.len()];
    core.sig_chain_clearing = vec![[false; 2]; net.signals.len()];
    core.sig_chain_held = vec![[false; 2]; net.signals.len()];
    {
        // The signal a road lane ends at, or `NONE`.
        let signal_of = |l: &crate::net::Lane| -> u32 {
            if l.node == NONE
                || l.junction == NONE
                || net.node_control[l.node as usize] != traffic_contract::Control::Signal
            {
                return NONE;
            }
            net.junctions[l.junction as usize].signal
        };
        for m in &net.movements {
            if m.kind != crate::net::TurnKind::Straight {
                continue;
            }
            let to = &net.lanes[m.to_lane as usize];
            let from = &net.lanes[m.from_lane as usize];
            if to.is_box() || to.length >= core.p.couple_below_m || to.junction == NONE {
                continue;
            }
            let (sa, sb) = (signal_of(from), signal_of(to));
            if sa == NONE || sb == NONE || sa == sb {
                continue;
            }
            let (a, b) = (sa as usize, sb as usize);
            if core.sig_partner[a] == NONE && core.sig_partner[b] == NONE {
                core.sig_partner[a] = sb;
                core.sig_partner[b] = sa;
                core.sig_through[a] = net.node_group[from.node as usize];
                core.sig_through[b] = net.node_group[to.node as usize];
            }
        }
    }
    core.sig_presence = vec![[false; 2]; net.signals.len()];
    core.sig_press = vec![([0.0; 2], false); net.signals.len()];
    // Per signal: approach nodes of group 0, of group 1; nodes fed by group 0, by group 1.
    core.sig_nodes_off = vec![0];
    core.sig_nodes = Vec::new();
    for &j in &net.signals {
        let jc = net.junctions[j as usize];
        let apps = &net.app_nodes[jc.app_off as usize..(jc.app_off + jc.app_len) as usize];
        for g in 0..2u8 {
            for &n in apps {
                if net.node_group[n as usize] == g
                    && net.node_control[n as usize] == traffic_contract::Control::Signal
                {
                    core.sig_nodes.push(n);
                }
            }
            core.sig_nodes_off.push(core.sig_nodes.len() as u32);
        }
        for g in 0..2u8 {
            let start = core.sig_nodes.len();
            for &n in apps {
                if net.node_group[n as usize] != g {
                    continue;
                }
                for e in net.edge_offsets[n as usize]..net.edge_offsets[n as usize + 1] {
                    let to = net.edge_to[e as usize];
                    if net.edge_junction[e as usize] == j && !core.sig_nodes[start..].contains(&to)
                    {
                        core.sig_nodes.push(to);
                    }
                }
            }
            core.sig_nodes_off.push(core.sig_nodes.len() as u32);
        }
    }

    // N2 (NEMA 8-phase): arm the 4-way multi-lane signals (two groups of two opposing
    // approaches, one approach of two lanes or more). Zero hot-path allocations.
    core.nema = vec![crate::NemaSig::default(); net.signals.len()];
    core.nema_prot = vec![u64::MAX; net.movements.len()];
    core.nema_ovl = vec![u64::MAX; net.movements.len()];
    let mut armed = 0u64;
    for s in 0..net.signals.len() {
        let g0 = &core.sig_nodes
            [core.sig_nodes_off[s * 4] as usize..core.sig_nodes_off[s * 4 + 1] as usize];
        let g1 = &core.sig_nodes
            [core.sig_nodes_off[s * 4 + 1] as usize..core.sig_nodes_off[s * 4 + 2] as usize];
        if g0.len() != 2 || g1.len() != 2 {
            continue;
        }
        let max_lanes = g0
            .iter()
            .chain(g1.iter())
            .map(|&n| net.node_lanes[n as usize])
            .max()
            .unwrap_or(0);
        if max_lanes < 2 {
            continue;
        }
        let ns = &mut core.nema[s];
        ns.arms = [[g0[0], g0[1]], [g1[0], g1[1]]];
        ns.armed = true;
        armed += 1;
    }
    core.nema_stats[0] = armed;

    // N1: precompute 3-way T-junction Continuous Green T (CGT) movements: the mainline's
    // straights and rights that no movement out of the stem crosses or merges with. One the
    // stem's left only merges with is none: from the first vehicle granted on it the stem's
    // left finds its conflict held, and the mainline streams on through the stem's green.
    // Zero hot-path allocations.
    core.mov_cgt = vec![false; net.movements.len()];
    for (s, &j) in net.signals.iter().enumerate() {
        let jc = net.junctions[j as usize];
        let g0 = &core.sig_nodes
            [core.sig_nodes_off[s * 4] as usize..core.sig_nodes_off[s * 4 + 1] as usize];
        let g1 = &core.sig_nodes
            [core.sig_nodes_off[s * 4 + 1] as usize..core.sig_nodes_off[s * 4 + 2] as usize];
        // 3-way T-junction: one mainline group with 2 approaches, one stem group with 1 approach.
        let t_groups = match (g0.len(), g1.len()) {
            (2, 1) => Some((0u8, g1[0])),
            (1, 2) => Some((1u8, g0[0])),
            _ => None,
        };
        if let Some((g_main, stem_node)) = t_groups {
            for m in jc.mov_off..jc.mov_off + jc.mov_len {
                let mv = &net.movements[m as usize];
                if !matches!(
                    mv.kind,
                    crate::net::TurnKind::Straight | crate::net::TurnKind::Right
                ) {
                    continue;
                }
                let from_node = net.lanes[mv.from_lane as usize].node;
                if from_node == NONE
                    || net.node_control[from_node as usize] != traffic_contract::Control::Signal
                    || net.node_group[from_node as usize] != g_main
                {
                    continue;
                }
                core.mov_cgt[m as usize] = net.conflicts_of(m).iter().all(|&c| {
                    let from = net.movements[c as usize].from_lane;
                    net.lanes[from as usize].node != stem_node
                });
            }
        }
    }

    // ---- per-lane, per-movement, per-node arrays
    core.lists.lane_off = vec![0; lanes + 1];
    core.lists.fill_cur = vec![0; lanes + 1];
    core.lists.occupied = vec![0; lanes];
    core.lists.occupied_len = 0;
    core.lists.last_exit = vec![NONE; lanes];
    core.lists.last_exit_odo = vec![0.0; lanes];
    core.lists.last_exit_trip = vec![NONE; lanes];
    core.lists.last_exit_given = vec![0; lanes];
    core.lists.last_exit_mov = vec![NONE; lanes];
    core.lists.reserved = vec![0.0; lanes];
    core.lists.incoming = vec![0.0; lanes];
    core.lists.insert_tick = vec![u64::MAX; lanes];
    core.lists.merge_front = vec![f32::INFINITY; lanes];
    core.lists.let_in = vec![crate::state::LetIn::NONE; lanes];
    core.lists.insert_src = vec![NONE; lanes];
    core.lists.join_wait = vec![u64::MAX; lanes];
    core.lists.join_turn = vec![0; lanes];
    core.lists.join_first = vec![u64::MAX; lanes];
    core.lists.road_wait = vec![u64::MAX; lanes];
    core.lists.road_first = vec![u64::MAX; lanes];
    core.join_turn_lane = vec![0; lanes];
    core.lists.occupants = vec![0; movs];
    core.lists.node_vehicles = vec![0; nodes];
    core.lists.node_standing = vec![0; nodes];
    core.lists.node_oldest = vec![0.0; nodes];
    core.mov_eta = vec![f32::INFINITY; movs];
    if core.head_replans.len() != net.junctions.len() {
        core.head_replans = vec![[0; 5]; net.junctions.len()];
        core.let_stats = vec![[0; 3]; net.junctions.len()];
    }
    if core.head_dead.len() != lanes {
        core.head_dead = vec![0; lanes];
    }
    core.mov_class = vec![0; movs];
    core.mov_stand = vec![u64::MAX; movs];
    core.mov_stand_class = vec![0; movs];
    core.left_end_prot = vec![u64::MAX; movs];
    core.left_end_who = vec![u32::MAX; movs];
    core.left_end_shut = vec![u64::MAX; movs];
    core.left_end_used = vec![false; lanes];
    core.left_end_list = Vec::with_capacity(movs);
    core.lane_front = vec![[f32::INFINITY, 0.0, 0.0]; lanes];
    core.scratch = (0..core.pool.threads())
        .map(|_| PlanScratch::new(nodes, net.edge_to.len()))
        .collect();
    core.scratch2 = (0..core.pool.threads())
        .map(|_| PlanScratch::new(nodes, net.edge_to.len()))
        .collect();
    // The planner's background parts start again on the new graph.
    core.refresh = (0..core.rules.planner.refresh_parts())
        .map(|_| RefreshScratch::new(nodes, net.edge_to.len()))
        .collect();
    core.target_demand = vec![0; nodes];

    // ---- output buffers
    core.out.seg_off = Vec::with_capacity(nodes + 1);
    core.out.box_off = Vec::with_capacity(net.junctions.len() + 1);
    // One push per occupied lane before the dedup (`output::build`): sized by lanes, not by
    // directions and junctions (I7: with 27.1 and 27.3 more box lanes of one junction are
    // occupied at once, and `box_active` grew in steady state).
    let boxes = net.lanes.iter().filter(|l| l.is_box()).count();
    core.out.seg_active = Vec::with_capacity(net.lanes.len() - boxes);
    core.out.box_active = Vec::with_capacity(boxes);
    core.out.lot_off = Vec::with_capacity(net.lot_list_lane.len() + 1);
    core.out.queue_off = Vec::with_capacity(network.buildings.len() + 1);
    // Releases start afresh: lot lane numbers change.
    core.last_release = vec![u64::MAX; net.lot_lanes.len()];
    core.exit_room = vec![(0, 0, 0.0); net.lot_lanes.len()];
    core.launch_epoch = 0;
    core.lot_owed = vec![(NONE, NONE); net.lot_lanes.len()];
    // CONTRACT 22.14 (K17): the crossings' prices start at their free time.
    let nc = net.crossings.len();
    core.cross_free = net
        .crossings
        .iter()
        .map(|c| {
            let l = &net.lanes[c.lane as usize];
            l.length / l.v_cap.max(0.5)
        })
        .collect();
    core.cross_meas = vec![f32::INFINITY; nc];
    // The crossings are numbered anew: a reach recorded before is no one's sample.
    core.cross_reach.fill((u64::MAX, NONE));
    // The lanes are numbered anew; a join plans again as before.
    core.join_plan_lane.fill(NONE);
    core.cross_last = vec![0; nc];
    core.cross_price = core.cross_free.clone();
    // K18: the turns back beyond a far-side stop, priced from their free time.
    let ng = net.group_turn.len();
    core.turn_free = (0..ng)
        .map(|g| {
            let e = net.group_turn[g];
            if e == NONE {
                return 0.0;
            }
            let own = net.group_node[g] as usize;
            let v = net.node_free_speed[own].max(0.1);
            net.edge_box_length[e as usize] / v + net.group_offset[g] / v
        })
        .collect();
    core.turn_meas = vec![f32::INFINITY; ng];
    core.turn_last = vec![0; ng];
    core.turn_price = core.turn_free.clone();
    core.turn_stats.per_junction.resize(net.junctions.len(), 0);
    core.cross_stats
        .wait_ticks
        .resize(network.segments.len(), 0);
    core.cross_stats.far_join.resize(network.segments.len(), 0);
    core.out.signals = vec![SignalView::default(); net.signals.len()];

    // ---- vehicles
    let mut relaunched = 0u64;
    let mut emb_dropped = false;
    for k in 0..core.lists.order.len() {
        let i = core.lists.order[k] as usize;
        let mut v = core.veh[i];
        for c in 0..v.ncand as usize {
            v.cand[c] = net.dest_index(v.trip.candidates[c].0);
        }
        v.origin = net.building_index(v.trip.origin.0);
        if v.seat != NONE {
            let gid = old_group_ids[v.seat as usize];
            match new_group.get(&gid) {
                Some(&ng) => {
                    v.seat = ng;
                    taken[ng as usize] += 1;
                    v.dest_node = net.group_node[ng as usize];
                    v.dest_off = net.group_offset[ng as usize];
                }
                None => {
                    v.seat = NONE;
                    v.flags |= flag::NEEDS_PLAN;
                    core.push_event(Event::SeatReturned {
                        trip: v.trip.trip,
                        seat_group: SeatGroupId(gid),
                    });
                }
            }
        } else if v.dest_node != NONE {
            // Embedded mode (`EMB_STOP`): remap the stop's node by segment identity.
            v.dest_node = if first || v.dest_node as usize >= old.node_lanes.len() {
                NONE
            } else {
                new_node
                    .get(&node_key(&old, v.dest_node))
                    .copied()
                    .unwrap_or(NONE)
            };
            if v.dest_node == NONE {
                v.flags &= !flag::EMB_STOP;
            }
        }
        if v.exclude != NONE {
            v.exclude = if first || v.exclude as usize >= old_group_ids.len() {
                NONE
            } else {
                new_group
                    .get(&old_group_ids[v.exclude as usize])
                    .copied()
                    .unwrap_or(NONE)
            };
        }
        if v.start_node != NONE {
            v.start_node = if first || v.start_node as usize >= old.node_lanes.len() {
                NONE
            } else {
                new_node
                    .get(&node_key(&old, v.start_node))
                    .copied()
                    .unwrap_or(NONE)
            };
        }
        // The route, node by node; a missing node or turn means planning again.
        let mut route_ok = true;
        for r in 0..v.route_len as usize {
            let n = core.routes[i][r];
            let nn = if first || n == NONE || n as usize >= old.node_lanes.len() {
                NONE
            } else {
                new_node.get(&node_key(&old, n)).copied().unwrap_or(NONE)
            };
            core.routes[i][r] = nn;
            if nn == NONE {
                route_ok = false;
            } else if r > 0 {
                let prev = core.routes[i][r - 1];
                if prev == NONE
                    || !net.edge_to[net.edge_offsets[prev as usize] as usize
                        ..net.edge_offsets[prev as usize + 1] as usize]
                        .contains(&nn)
                {
                    route_ok = false;
                }
            }
        }
        // Edge, lane, node and junction numbers changed: transient indices start afresh.
        v.turn_ix = u8::MAX;
        v.prev_turn = NONE;
        v.prev_turn_node = NONE;
        v.frontier = NONE;
        v.ask_lane = NONE;
        v.ask_tick = 0;
        v.ask_green = 0;
        v.ask_done_node = NONE;
        v.answer = NONE;
        v.let_node = NONE;
        v.head_skip = 0;
        v.head_skip_lane = NONE;
        v.head_far_lane = NONE;
        v.head_far_depth = 0;
        if core.emb.on {
            let lane = if v.phase == Phase::Driving {
                map_lane(v.lane)
            } else {
                NONE
            };
            if lane == NONE {
                // Embedded vehicle on a removed road lane or box: free the slot cleanly rather
                // than leaving a zombie `Phase::Waiting` record with no origin building.
                v.phase = Phase::Free;
                v.flags = 0;
                v.route_len = 0;
                v.route_pos = 0;
                v.ncommit = 0;
                v.commits = [NONE; MAX_COMMITS];
                v.rear_mov = NONE;
                v.clear_rear_up();
                v.prev_lane = NONE;
                v.lane = NONE;
                v.dest_node = NONE;
                v.cross_edge = NONE;
                core.veh[i] = v;
                core.next[i] = crate::state::Next::idle();
                core.out.views[i] = Default::default();
                core.free_slots.push(i as u32);
                emb_dropped = true;
                continue;
            }
            v.lane = lane;
            v.prev_lane = map_lane(v.prev_lane);
            v.rear_mov = map_mov(v.rear_mov);
            v.remap_rear_up(map_mov, map_lane);
            let mut kept = 0usize;
            for c in 0..v.ncommit as usize {
                let m = map_mov(v.commits[c]);
                if m == NONE {
                    break;
                }
                v.commits[kept] = m;
                kept += 1;
                let sj = net.junctions[net.movements[m as usize].junction as usize].signal;
                if sj != NONE && sig_reset[sj as usize] {
                    v.flags |= flag::EDIT_GRANT;
                }
            }
            v.ncommit = kept as u8;
            v.commits[kept..MAX_COMMITS].fill(NONE);
            v.cross_edge = if v.cross_edge == NONE || first {
                NONE
            } else {
                new_edge
                    .get(&edge_key(&old, v.cross_edge))
                    .copied()
                    .unwrap_or(NONE)
            };
            // Keep the longest valid remapped route prefix from the vehicle's current node,
            // with no `NONE` holes; never trigger stand-alone `NEEDS_PLAN` in embedded mode.
            let cur = &net.lanes[lane as usize];
            let cur_node = if cur.is_box() {
                net.lanes[net.movements[cur.movement as usize].to_lane as usize].node
            } else {
                cur.node
            };
            let pos = v.route_pos as usize;
            let len = v.route_len as usize;
            let mut new_len = 0usize;
            if pos < len && core.routes[i][pos] == cur_node {
                core.routes[i][0] = cur_node;
                new_len = 1;
                let mut prev = cur_node;
                for r in pos + 1..len {
                    let nn = core.routes[i][r];
                    if nn == NONE
                        || !net.edge_to[net.edge_offsets[prev as usize] as usize
                            ..net.edge_offsets[prev as usize + 1] as usize]
                            .contains(&nn)
                    {
                        break;
                    }
                    core.routes[i][new_len] = nn;
                    new_len += 1;
                    prev = nn;
                }
            }
            if new_len == 0 {
                core.routes[i][0] = cur_node;
                new_len = 1;
            }
            if pos + new_len < len {
                v.flags &= !flag::ROUTE_CUT;
            }
            v.route_pos = 0;
            v.route_len = new_len as u8;
            v.flags &= !(flag::EMB_EXIT_TABLE | flag::NEEDS_PLAN | flag::EDIT_REPLAN);
            // E19: with the step's own routes, a vehicle whose route the edit cut plans again
            // by itself, within the tick's budget (`own_plan_budget`); it drives on what is
            // left meanwhile, and its segments are handed back as any change.
            if core.emb.own_routes && v.flags & flag::EMB_STOP != 0 && pos + new_len < len {
                v.flags |= flag::NEEDS_PLAN;
                v.retry_tick = 0;
                v.plan_ask = u64::MAX;
                core.emb.stats.own_rebuild_cut += 1;
            }
            core.next[i] = crate::state::Next::idle();
            core.veh[i] = v;
            continue;
        }
        if matches!(v.phase, Phase::Driving | Phase::InLot) {
            let lane = map_lane(v.lane);
            if lane == NONE {
                // On a removed segment, box or lot curve: back to the origin, keeping the
                // trip.
                if v.seat != NONE {
                    taken[v.seat as usize] -= 1;
                    core.push_event(Event::SeatReturned {
                        trip: v.trip.trip,
                        seat_group: SeatGroupId(core.group_ids[v.seat as usize]),
                    });
                    v.seat = NONE;
                }
                v.phase = Phase::Waiting;
                v.flags = flag::NEEDS_PLAN | (v.flags & (flag::KERB_START | flag::GIVEN_START));
                v.route_len = 0;
                v.ncommit = 0;
                v.rear_mov = NONE;
                v.clear_rear_up();
                v.lane = NONE;
                relaunched += 1;
                core.veh[i] = v;
                continue;
            }
            v.lane = lane;
            v.s = v.s.min(net.lanes[lane as usize].length - 0.01).max(0.0);
            v.prev_lane = map_lane(v.prev_lane);
            v.rear_mov = map_mov(v.rear_mov);
            v.remap_rear_up(map_mov, map_lane);
            let mut kept = 0usize;
            for c in 0..v.ncommit as usize {
                let m = map_mov(v.commits[c]);
                if m == NONE {
                    break;
                }
                v.commits[kept] = m;
                kept += 1;
                let sj = net.junctions[net.movements[m as usize].junction as usize].signal;
                if sj != NONE && sig_reset[sj as usize] {
                    v.flags |= flag::EDIT_GRANT;
                }
            }
            v.ncommit = kept as u8;
            v.commits[kept..MAX_COMMITS].fill(NONE);
            v.cross_edge = if v.cross_edge == NONE || first {
                NONE
            } else {
                new_edge
                    .get(&edge_key(&old, v.cross_edge))
                    .copied()
                    .unwrap_or(NONE)
            };
        }
        if !route_ok {
            v.flags |= flag::NEEDS_PLAN | flag::EDIT_REPLAN;
        }
        core.veh[i] = v;
    }
    if emb_dropped {
        core.compact_order();
    }
    core.stats.relaunched_by_edit += relaunched;
    core.taken = taken;
    core.free = free;
    core.net = net;
    core.sync_chain_budget();

    // ---- box bookkeeping from the vehicles
    for k in 0..core.lists.order.len() {
        let i = core.lists.order[k] as usize;
        let v = core.veh[i];
        if v.phase != Phase::Driving {
            continue;
        }
        let res = crate::junction::promise_m(&core.p, &v);
        let l = core.net.lanes[v.lane as usize];
        if l.is_box() {
            core.lists.occupants[l.movement as usize] += 1;
            core.lists.reserved[core.net.movements[l.movement as usize].to_lane as usize] += res;
        }
        if v.rear_mov != NONE {
            core.lists.occupants[v.rear_mov as usize] += 1;
        }
        for m in v.rear_up_movs() {
            core.lists.occupants[m as usize] += 1;
        }
        for &m in &v.commits[..v.ncommit as usize] {
            core.lists.occupants[m as usize] += 1;
            core.lists.reserved[core.net.movements[m as usize].to_lane as usize] += res;
        }
    }
    core.built = true;
    core.rebuild_lists();
}
