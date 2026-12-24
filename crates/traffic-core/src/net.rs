//! The network as the step drives it, built from a contract [`Network`] at rebuild (the
//! only place that allocates besides construction).
//!
//! - **Nodes**: segment directions, index `segment index * 2 + direction` (a direction with
//!   no lanes is a node with 0 lanes).
//! - **Lanes**: every road lane and every turning curve ("box lane") is a lane: a polyline
//!   with a length, so the same following law drives both (CONTRACT.md 8.1).
//! - **Movements**: one per turning curve; its box lane, its from and to road lanes, the
//!   graph edge it belongs to, its turn kind, and its precomputed conflicts.
//! - **Edges**: the road graph for routes, one per (from node, to node, junction).

use std::collections::HashMap;

use traffic_contract::{Control, Curve, Direction, Network, SegmentEnd, Vec3};

use crate::rules::{RoadGraph, NONE};

/// Parameters of the geometry rules.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NetParams {
    /// Two turning curves of different entry lanes conflict if they pass closer than this
    /// (metres, centre line to centre line). Curves that end in the same lane always conflict.
    pub conflict_distance_m: f32,
    /// Lateral acceleration a turn allows, m/s² in simulated seconds (sets a box lane's speed cap).
    pub lateral_accel: f32,
    /// A road's speed when its type has no free speed (CONTRACT.md 9.7), for route estimates only;
    /// vehicles drive at their own top speed.
    pub free_speed_fallback: f32,
    /// Points per road lane polyline (segments between them).
    pub road_subdivisions: usize,
    pub box_subdivisions: usize,
    /// CONTRACT 14: buildings with a lot launch and receive through their lots' connectors
    /// (false: every building at its kerb, as before milestone 3).
    pub lots: bool,
    /// CONTRACT 10.4 / 14.1: a connector end farther than this from its road point is not
    /// used, metres.
    pub lot_snap_m: f32,
    /// Lot curves are centre lines; a curve driven both ways (entry and exit on one curve)
    /// gives each direction a lane this far to the right of it, metres (drawing only).
    pub lot_lane_offset_m: f32,
    /// A lot curve's speed limit, m/s (CONTRACT 2.5 scale), below its curvature's.
    pub lot_speed_m_s: f32,
    pub lot_subdivisions: usize,
    /// A connector whose road lane is shorter than this is not used (no vehicle could join
    /// it or stop on it without standing in a junction box), metres. 0 since I2 (CONTRACT
    /// 22.1, `StepParams::join_chain`): no connector is dropped for its lane's length; 15.0
    /// before.
    pub lot_min_lane_m: f32,
    /// A connector joins the road in the direction whose right-hand side it lies on; with
    /// this on, if fewer than half as many nodes can be reached from that direction (an exit)
    /// or reach it (an entry) as from the other, the other: a dead end (a road out of the
    /// map) is not where a lot's traffic goes. OPEN: the contract does not say a connector's
    /// direction of travel.
    pub lot_dead_end_flip: bool,
    /// CONTRACT 11.9: two movements out of one entry lane share one path up to where their
    /// box curves are this far apart (a vehicle's width; the bench's checker uses 1.8 m).
    pub split_width_m: f32,
    /// CONTRACT 27: the lane rules fixed with the network.
    pub lane_use: crate::rules::lane_use::LaneUseParams,
    /// CONTRACT 22.14 (K17): a crossing lane per lot entry on a segment its seat groups may
    /// be reached on from either direction, whose road type has no strip between the
    /// directions (`first_lane_offset_m` 0): the left across the road into the lot. Off: none.
    pub cross_left: bool,
    /// K17: a crossing's zone on a lane it crosses (and the lane's zone on the crossing) is
    /// where the two centre lines are closer than `split_width_m` plus this, metres.
    pub cross_margin_m: f32,
    /// K17: a crossing starts one turning radius (its sideways distance to the entry) before
    /// the point across from the entry; no crossing where that start is nearer the far
    /// lane's start than this, metres (a waiting crosser would stand in the junction).
    pub cross_min_start_m: f32,
    /// K17: a crossing is a left turn: its curve turns left by between the angle whose cosine
    /// is this and 180 degrees less (0.5: 60 to 120 degrees), from the far lane's heading to
    /// the entry's. A lot lane that leaves the road along it, or back, gets none.
    pub cross_turn_cos: f32,
    /// K18: a seat group on a divided segment (a road
    /// type with `first_lane_offset_m` != 0) may be reached from the far direction by turning
    /// back at that direction's end junction, where the turn back from its innermost lane is
    /// a movement, as the route's last movement before the stop (not as a route edge). On by
    /// default (landed after four days, docs/k18/results.md); off: none.
    pub turn_beyond: bool,
}

impl Default for NetParams {
    fn default() -> Self {
        Self {
            conflict_distance_m: 2.5,
            lateral_accel: 0.15,
            free_speed_fallback: 5.0,
            road_subdivisions: 16,
            box_subdivisions: 8,
            lots: true,
            lot_snap_m: 320.0,
            lot_lane_offset_m: 1.75,
            lot_speed_m_s: 3.0,
            lot_subdivisions: 8,
            lot_min_lane_m: 0.0,
            lot_dead_end_flip: true,
            split_width_m: 1.8,
            lane_use: crate::rules::lane_use::LaneUseParams::default(),
            cross_left: false,
            cross_margin_m: 1.0,
            cross_min_start_m: 12.0,
            cross_turn_cos: 0.5,
            turn_beyond: true,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum TurnKind {
    Straight,
    Right,
    Left,
    UTurn,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Lane {
    pub length: f32,
    /// Road lane: its node. Box lane: `NONE`.
    pub node: u32,
    pub lane_no: u8,
    /// Box lane: its movement. Road lane: `NONE`.
    pub movement: u32,
    /// Road lane: the junction at its end (stop line). Box lane: its junction.
    pub junction: u32,
    pub pt_off: u32,
    pub pt_len: u32,
    /// Speed cap from the curve (box lanes); `f32::INFINITY` on roads.
    pub v_cap: f32,
    /// Lot lane: its index in `Net::lot_lanes`. Road and box lanes: `NONE`.
    pub lot: u32,
}

impl Lane {
    pub fn is_box(&self) -> bool {
        self.movement != NONE
    }
    pub fn is_lot(&self) -> bool {
        self.lot != NONE
    }
}

/// CONTRACT 14: one direction of a lot curve a vehicle drives: an exit curve (from the lot
/// to the road) or an entry curve (from the road into the lot).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LotLane {
    /// Its lane in `Net::lanes`.
    pub lane: u32,
    /// The building index, the lot index and the curve index in that lot.
    pub building: u32,
    pub lot: u32,
    pub curve: u16,
    pub exit: bool,
    /// Where it meets the road: a node (the direction whose right-hand side the lot is on)
    /// and an offset along that node's kerb lane.
    pub join_node: u32,
    pub join_off: f32,
    /// CONTRACT 22.11: the same point across the road, in the other direction's innermost
    /// lane (`NONE` node: the segment has no other direction).
    pub join_node2: u32,
    pub join_off2: f32,
    /// Joined to the other direction than the side its curve lies on (`lot_dead_end_flip`).
    pub flipped: bool,
    /// K17: the crossing this lane is (`Net::crossings`), or `NONE` (a lot curve).
    pub cross: u32,
}

/// CONTRACT 22.14 (K17): a left across the road into a lot. Its lane is a lot lane (driven
/// as one) from the far direction's innermost lane, at the point across from the entry's
/// join, to the road end of the entry's lot lane.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Crossing {
    /// Its lane in `Net::lanes`.
    pub lane: u32,
    /// The entry lot lane (`Net::lot_lanes`) it leads onto.
    pub entry: u32,
    /// Where it starts: the far node and the offset along its innermost lane.
    pub far_node: u32,
    pub far_off: f32,
    /// The lanes it crosses: `crossed[cl_off .. cl_off + cl_len]`.
    pub cl_off: u32,
    pub cl_len: u32,
}

/// K17: one lane a crossing crosses, and the two zones where they meet: on that lane
/// (`lane_in .. lane_out`, metres along it) and on the crossing (`cross_in .. cross_out`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CrossedLane {
    pub crossing: u32,
    pub lane: u32,
    pub lane_in: f32,
    pub lane_out: f32,
    pub cross_in: f32,
    pub cross_out: f32,
}

/// v1.0 J67: the most plain two-leg seams looked past in one go (a ring of them ends there).
pub const SEAM_HOPS: usize = 8;

/// Flow pack: how many ticks in all, on one road drawn over plain seams, a vehicle in a lane that
/// does not lead to its ramp holds back its request for the last seam before the ramp's link, to
/// find a place in one that does. Then it goes on in its own lane.
pub const SEAM_HOLD_TICKS: u8 = 6;
/// Metres kept to a seam's line beyond a tick's way and the braking distance when a vehicle that
/// must change lanes puts off asking for it.
pub const SEAM_ASK_MARGIN_M: f32 = 5.0;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Movement {
    pub junction: u32,
    /// Index into the contract junction's `turns`.
    pub turn: u32,
    pub from_lane: u32,
    pub to_lane: u32,
    /// The box lane.
    pub lane: u32,
    pub edge: u32,
    pub kind: TurnKind,
    pub conf_off: u32,
    pub conf_len: u32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct JunctionC {
    pub mov_off: u32,
    pub mov_len: u32,
    /// Index into `Net::signals`, or `NONE`.
    pub signal: u32,
    /// The arriving nodes: `app_nodes[app_off .. app_off + app_len]`.
    pub app_off: u32,
    pub app_len: u32,
}

#[derive(Debug, Default)]
pub struct Net {
    // nodes
    pub node_segment: Vec<u32>,
    pub node_lanes: Vec<u8>,
    /// First lane index of the node; its lanes are consecutive by lane number.
    pub node_lane0: Vec<u32>,
    pub node_length: Vec<f32>,
    pub node_free_speed: Vec<f32>,
    pub node_lane_width: Vec<f32>,
    pub node_end_junction: Vec<u32>,
    pub node_control: Vec<Control>,
    pub node_group: Vec<u8>,
    // lanes
    pub lanes: Vec<Lane>,
    pub pts: Vec<[f32; 3]>,
    pub pts_s: Vec<f32>,
    /// Road lane -> its movements: `lane_movs[lane_mov_off[l] .. lane_mov_off[l + 1]]`.
    pub lane_mov_off: Vec<u32>,
    pub lane_movs: Vec<u32>,
    /// CONTRACT 11.9, per movement: metres along its box to where it is `split_width_m` from
    /// each movement out of the same lane, in `movements_of_lane` order:
    /// `mov_split[mov_split_off[m] ..]`.
    pub mov_split_off: Vec<u32>,
    pub mov_split: Vec<f32>,
    /// CONTRACT 27.1: per movement, the exit lane number its approach lane is named into
    /// (`rules::lane_use::pair_exits`); empty when the rule is off.
    pub mov_named_exit: Vec<u8>,
    /// CONTRACT 27.1: the (approach node, exit node) pairs whose two or more turning lanes the
    /// network's movements cannot pair in order (reported), and how many such pairs there are.
    pub pair_unmet: Vec<(u32, u32)>,
    pub pair_multi: u32,
    /// ... and of those paired, how many have an outer turning lane offered an exit lane
    /// further out than the least-curve pairing names: re-paired onto the outermost, and kept
    /// (no pairing in order with it).
    pub pair_further: (u32, u32),
    /// CONTRACT 27.5 as a table: the approaches it governs and the movements it removed.
    pub plan_approaches: u32,
    pub plan_removed: u32,
    /// CONTRACT 27: the lane rules' table, as the network was built with it (the step reads
    /// 27.3's part each tick).
    pub lane_use: crate::rules::lane_use::LaneUseParams,
    /// The flow pack is on (`Core::flow_on`, set by the step before it reads
    /// the network each tick): a vehicle may hold up to `state::MAX_COMMITS` grants and a way
    /// on (27.6) is looked for within that same budget ([`Net::commit_budget`]). Off: the
    /// classic four, as before.
    pub flow_chains: bool,
    /// `lane_flow::ENTER` is in force (set with `flow_chains`): `follow::choose_movement`
    /// prefers the exit lane the movement after needs.
    pub needed_exit: bool,
    // movements, junctions
    pub movements: Vec<Movement>,
    pub conflicts: Vec<u32>,
    /// Beside `conflicts`: metres along the conflicting movement's curve to its first point
    /// within `conflict_distance_m` of the movement's own curve (its length if none).
    pub conflict_at: Vec<f32>,
    /// Flow pack, beside `conflicts`: metres along the conflicting movement's curve
    /// its vehicle's rear must have passed for the movement to be clear of it: the last point
    /// of that curve within `CLEAR_DISTANCE_M` of the movement's own curve, plus
    /// `CLEAR_MARGIN_M` ([`clear_point`]). `f32::INFINITY` where the two curves end in the
    /// same lane (a merge) or the point is not inside the box: the conflict holds until the
    /// rear has left the box, as without the flow pack.
    pub conflict_clear: Vec<f32>,
    pub junctions: Vec<JunctionC>,
    pub app_nodes: Vec<u32>,
    /// Signalled junction indices.
    pub signals: Vec<u32>,
    /// Per signal, the dataset's recorded timing of each group (`signal_groups`, information
    /// only, CONTRACT 6.1): green and yellow, s, `None` where the record has none.
    pub signal_green_s: Vec<[Option<f32>; 2]>,
    pub signal_yellow_s: Vec<[Option<f32>; 2]>,
    // graph
    pub edge_offsets: Vec<u32>,
    pub edge_from: Vec<u32>,
    pub edge_to: Vec<u32>,
    pub edge_junction: Vec<u32>,
    pub edge_box_length: Vec<f32>,
    pub in_offsets: Vec<u32>,
    pub in_edges: Vec<u32>,
    // seats, buildings, destinations
    pub group_node: Vec<u32>,
    pub group_offset: Vec<f32>,
    /// CONTRACT 15.5: the other side of a seat group reached from either direction
    /// (`NONE`: one side only).
    pub group_node2: Vec<u32>,
    pub group_offset2: Vec<f32>,
    /// Per seat group: its building's index (`NONE`: unknown building).
    pub group_building: Vec<u32>,
    pub dest_offsets: Vec<u32>,
    pub dest_groups: Vec<u32>,
    /// (destination id, index), sorted by id.
    pub dest_ids: Vec<(u32, u32)>,
    /// (building id, index), sorted by id.
    pub building_ids: Vec<(u32, u32)>,
    /// Per building: curb node and offset (`NONE` node: no curb on the network).
    pub building_node: Vec<u32>,
    pub building_offset: Vec<f32>,
    /// Per building: its kerb as given (`Building::curb`), kept when a lot's first exit
    /// replaces `building_node` (CONTRACT 22.3, a trip that starts at the kerb).
    pub building_kerb_node: Vec<u32>,
    pub building_kerb_offset: Vec<f32>,
    /// CONTRACT 22.11: per building, `building_node` and `building_kerb_node` across the road
    /// (the other direction's innermost lane; `NONE`: none).
    pub building_node2: Vec<u32>,
    pub building_offset2: Vec<f32>,
    pub building_kerb_node2: Vec<u32>,
    pub building_kerb_offset2: Vec<f32>,
    /// Identity keys, for carrying state over a rebuild.
    pub segment_ids: Vec<u32>,
    pub junction_ids: Vec<u32>,
    // lots (CONTRACT 14)
    pub lot_lanes: Vec<LotLane>,
    /// Per building: its exit lot lanes, `bld_exits[bld_exit_off[b] .. bld_exit_off[b + 1]]`
    /// (empty: it launches at its kerb).
    pub bld_exit_off: Vec<u32>,
    pub bld_exits: Vec<u32>,
    /// Per seat group: the entry lot lane its vehicles arrive by, or `NONE` (the kerb).
    pub group_entry: Vec<u32>,
    /// Per lot: the index of its first curve in the flattened per-curve lists.
    pub lot_curve_base: Vec<u32>,
    /// Building ids per building index (identity keys of lot lanes).
    pub building_id_of: Vec<u32>,
    /// Per lot-curve list (`lot_list_index`): its lot lane, or `NONE` (a curve not driven
    /// that way).
    pub lot_list_lane: Vec<u32>,
    /// Whether any lot-curve list has a lane (none in the embedded mode: the lots are the
    /// host's, 12.9).
    pub lot_lists_any: bool,
    /// CONTRACT 26.1: per segment, whether its road type admits vehicles.
    pub seg_open: Vec<bool>,
    /// `node_lanes` with 0 on the nodes of segments that do not admit vehicles: the route
    /// graph's view (`graph`), so no route passes over them.
    pub route_lanes: Vec<u8>,
    /// v1.0: the other half: per node closed to vehicles its lanes, 0 for an open one
    /// (`RoadGraph::closed_lanes`).
    pub closed_lanes: Vec<u8>,
    /// CONTRACT 26.1: what was moved off segments that do not admit vehicles, as
    /// (kind, id, metres): kind 0 a seat group's kerb point (seat group id), 1 a building's
    /// kerb point (building id), 2 a lot connector's road point moved (building id), 3 a lot
    /// connector left out because its lot has another on an admitting segment (building id).
    pub admit_moves: Vec<(u8, u32, f32)>,
    /// CONTRACT 26.4: per node, the bit of its segment's road type (`1 << index` in
    /// `Network::road_types`; 0 for a type closed to vehicles; every bit for an index past
    /// 63, which no mask can exclude).
    pub node_bit: Vec<u64>,
    /// CONTRACT 26.4: per destination index, the bits of the road types its vehicles may use
    /// (`u64::MAX` when the destination gives no set).
    pub dest_mask: Vec<u64>,
    /// CONTRACT 22.14 (K17): the crossings, the lanes they cross, and per lane the crossed
    /// zones on it (`crossed` indices, `lane_cross[lane_cross_off[l] .. lane_cross_off[l + 1]]`,
    /// by `lane_in`; empty when there is no crossing).
    pub crossings: Vec<Crossing>,
    pub crossed: Vec<CrossedLane>,
    pub lane_cross_off: Vec<u32>,
    pub lane_cross: Vec<u32>,
    /// Per seat group: the crossing its far side is reached by, or `NONE` (with
    /// `group_node2` then the far node and the crossing's start).
    pub group_cross: Vec<u32>,
    /// K18 (`turn_beyond`), per seat group: the graph edge of the turn back that reaches it
    /// from its far direction (`group_node2` then the far node and its stop line), or `NONE`.
    pub group_turn: Vec<u32>,
    /// K18's count of the seat groups on divided segments: given a turn; none, one-way (no
    /// far direction); none, no turn back from the far direction's innermost lane at its end;
    /// none, the far side already reached otherwise (a kerb reached from either direction).
    pub turn_groups: [u32; 4],
    /// Per lot lane: the crossing into it (an entry), or `NONE`.
    pub lot_cross: Vec<u32>,
    /// K17's count of the lot entries either-direction seat groups arrive by: given a
    /// crossing; none, flipped to the other side; none, one-way (no far direction); none, the
    /// seat group's kerb on another segment; none, a strip between the directions (0.59);
    /// none, its start within `cross_min_start_m` of the far lane's start, or a near lane's
    /// zone at that lane's start; none, the curve not a left turn of 60 to 120 degrees.
    pub cross_entries: [u32; 7],
    /// K17: per crossing, the crossings whose curves come near it (`cross_conf[off[c]..off[c+1]]`).
    pub cross_conf_off: Vec<u32>,
    pub cross_conf: Vec<u32>,
    /// Per lane, the movements into it (`lane_in_movs[lane_in_off[l] .. lane_in_off[l + 1]]`;
    /// built with the crossings, and without them for K20's look upstream of a join).
    pub lane_in_off: Vec<u32>,
    pub lane_in_movs: Vec<u32>,
    /// v1.0 J67: per movement, whether it goes straight on through a true two-leg seam
    /// ([`Net::build_seams`]): no vehicle on it can stand in anyone's way but one turning back.
    pub mov_seam: Vec<bool>,
    /// v1.0 J67: per lane, the seam movement into it (`NONE`: it does not start at a seam).
    pub seam_into: Vec<u32>,
    /// Per lane, the seam movement out of it (`NONE`: it does not end at a seam).
    pub seam_out: Vec<u32>,
    /// Per movement: its lane is a second choice for the road it leads to
    /// (`rules::lane_use::LanePlan::prefer`).
    pub mov_second: Vec<bool>,
    /// Per node: the lane plan marks first-choice lanes on it.
    pub node_marked: Vec<bool>,
    /// CONTRACT 25.2 (a): signalled road-lane left and U-turn movements, each as
    /// `(mov, from_lane, signal_idx, group)` in ascending movement order so
    /// `left_green_end_marks` scans only them rather than every movement in `movements`.
    pub signal_left_movs: Vec<(u32, u32, u32, u8)>,
    /// Parameter bits that produced `conflicts`/`conflict_at` and `mov_split`, so a warm
    /// rebuild can verify exact equivalence before reusing unchanged tables.
    pub(crate) conflict_distance_m_bits: u32,
    pub(crate) split_width_m_bits: u32,
    pub(crate) box_subdivisions_built: u32,
    /// Diagnostic counts of unchanged junctions/lanes whose conflict or split tables were
    /// reused from the previous `Net` at this build.
    pub reused_conflict_junctions: u32,
    pub reused_split_lanes: u32,
}

/// CONTRACT 26.1: the network with every kerb point and lot connector given on a segment
/// that does not admit vehicles moved to the nearest point of a segment that does (a lot
/// connector is left out instead when its lot has another car connector wholly on admitting
/// segments), and the moves. `None`: every road type admits vehicles, nothing to do.
/// (kind, id, metres) per move: see `Net::admit_moves`.
type Moves = Vec<(u8, u32, f32)>;

fn admit(net: &Network) -> Option<(Network, Moves)> {
    let closed: Vec<u32> = net
        .road_types
        .iter()
        .filter(|r| !r.vehicles)
        .map(|r| r.id.0)
        .collect();
    if closed.is_empty() {
        return None;
    }
    let open: Vec<bool> = net
        .segments
        .iter()
        .map(|s| !closed.contains(&s.road_type.0))
        .collect();
    let seg_index: HashMap<u32, usize> = net
        .segments
        .iter()
        .enumerate()
        .map(|(i, s)| (s.id.0, i))
        .collect();
    let is_open = |id: traffic_contract::SegmentId| seg_index.get(&id.0).is_none_or(|&i| open[i]);
    let d2 =
        |a: [f32; 3], b: [f32; 3]| (a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1]);
    // The nearest point of an admitting segment with lanes: (segment index, param, distance).
    let nearest = |q: [f32; 3]| -> Option<(usize, f32, f32)> {
        let mut best: Option<(usize, f32, f32)> = None;
        for (si, seg) in net.segments.iter().enumerate() {
            if !open[si] || (seg.lanes_a_to_b.is_empty() && seg.lanes_b_to_a.is_empty()) {
                continue;
            }
            const K: usize = 64;
            let (mut bt, mut bd) = (0.0, f32::INFINITY);
            for k in 0..=K {
                let t = k as f32 / K as f32;
                let d = d2(bezier(&seg.curve, t).0, q);
                if d < bd {
                    (bt, bd) = (t, d);
                }
            }
            let (mut lo, mut hi) = (
                (bt - 1.0 / K as f32).max(0.0),
                (bt + 1.0 / K as f32).min(1.0),
            );
            for _ in 0..30 {
                let (a, b) = (lo + (hi - lo) / 3.0, hi - (hi - lo) / 3.0);
                if d2(bezier(&seg.curve, a).0, q) < d2(bezier(&seg.curve, b).0, q) {
                    hi = b;
                } else {
                    lo = a;
                }
            }
            let t = 0.5 * (lo + hi);
            let dt = d2(bezier(&seg.curve, t).0, q);
            let (t, d) = if dt < bd { (t, dt) } else { (bt, bd) };
            if best.is_none_or(|x| d < x.2) {
                best = Some((si, t, d));
            }
        }
        best.map(|(si, t, d)| (si, t, d.sqrt()))
    };
    let at = |id: traffic_contract::SegmentId, t: f32| {
        seg_index
            .get(&id.0)
            .map(|&i| bezier(&net.segments[i].curve, t.clamp(0.0, 1.0)).0)
    };
    // A kerb point moved: the side of the new segment the old point lies on (left of a to b
    // is b to a's kerb, as for a lot connector).
    let kerb = |c: &traffic_contract::CurbAccess| -> Option<(traffic_contract::CurbAccess, f32)> {
        if is_open(c.segment) {
            return None;
        }
        let q = at(c.segment, c.param)?;
        let (si, t, d) = nearest(q)?;
        let seg = &net.segments[si];
        let (pos, der) = bezier(&seg.curve, t);
        let cross = der[0] * (q[1] - pos[1]) - der[1] * (q[0] - pos[0]);
        let mut direction = if cross > 0.0 {
            Direction::BToA
        } else {
            Direction::AToB
        };
        let has = |dir| match dir {
            Direction::AToB => !seg.lanes_a_to_b.is_empty(),
            Direction::BToA => !seg.lanes_b_to_a.is_empty(),
        };
        if !has(direction) {
            direction = match direction {
                Direction::AToB => Direction::BToA,
                Direction::BToA => Direction::AToB,
            };
        }
        Some((
            traffic_contract::CurbAccess {
                segment: seg.id,
                direction,
                param: t,
            },
            d,
        ))
    };
    let mut out = net.clone();
    let mut moves = Vec::new();
    for g in &mut out.seat_groups {
        if let Some((c, d)) = kerb(&g.curb) {
            g.curb = c;
            moves.push((0, g.id.0, d));
        }
    }
    for b in &mut out.buildings {
        if let Some((c, d)) = b.curb.as_ref().and_then(&kerb) {
            b.curb = Some(c);
            moves.push((1, b.id.0, d));
        }
    }
    for lot in &mut out.lots {
        let whole = |c: &traffic_contract::LotConnector| {
            c.serves_cars && is_open(c.exit_road.segment) && is_open(c.entry_road.segment)
        };
        let other = lot.connectors.iter().any(whole);
        for k in 0..lot.connectors.len() {
            let c = lot.connectors[k];
            if !c.serves_cars || whole(&c) {
                continue;
            }
            if other {
                lot.connectors[k].serves_cars = false;
                moves.push((3, lot.building.0, 0.0));
                continue;
            }
            for exit in [true, false] {
                let (ci, rp) = if exit {
                    (c.exit_curve, c.exit_road)
                } else {
                    (c.entry_curve, c.entry_road)
                };
                if is_open(rp.segment) {
                    continue;
                }
                // From the end of the curve nearer the road point given.
                let (Some(cv), Some(r)) = (lot.curves.get(ci as usize), at(rp.segment, rp.param))
                else {
                    continue;
                };
                let (p0, p3) = (v3(cv.curve.points[0]), v3(cv.curve.points[3]));
                let q = if d2(p3, r) <= d2(p0, r) { p3 } else { p0 };
                let Some((si, t, d)) = nearest(q) else {
                    continue;
                };
                let np = traffic_contract::RoadPoint {
                    segment: net.segments[si].id,
                    param: t,
                };
                if exit {
                    lot.connectors[k].exit_road = np;
                } else {
                    lot.connectors[k].entry_road = np;
                }
                moves.push((2, lot.building.0, d));
            }
        }
    }
    Some((out, moves))
}

/// Distance in the ground plane.
fn dist_xy(a: [f32; 3], b: [f32; 3]) -> f32 {
    let (dx, dy) = (a[0] - b[0], a[1] - b[1]);
    (dx * dx + dy * dy).sqrt()
}

fn sub(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn v3(p: Vec3) -> [f32; 3] {
    [p.x, p.y, p.z]
}

fn bezier(c: &Curve, t: f32) -> ([f32; 3], [f32; 3]) {
    let p = c.points.map(v3);
    let u = 1.0 - t;
    let mut pos = [0.0; 3];
    let mut der = [0.0; 3];
    for k in 0..3 {
        pos[k] = u * u * u * p[0][k]
            + 3.0 * u * u * t * p[1][k]
            + 3.0 * u * t * t * p[2][k]
            + t * t * t * p[3][k];
        der[k] = 3.0 * u * u * (p[1][k] - p[0][k])
            + 6.0 * u * t * (p[2][k] - p[1][k])
            + 3.0 * t * t * (p[3][k] - p[2][k]);
    }
    (pos, der)
}

impl Net {
    /// The grants a vehicle may hold at once, a chain through short lanes
    /// (CONTRACT 20.1) included: `state::MAX_COMMITS` with the flow pack, else
    /// `state::CLASSIC_COMMITS`.
    #[inline]
    #[must_use]
    pub fn commit_budget(&self) -> usize {
        if self.flow_chains {
            crate::state::MAX_COMMITS
        } else {
            crate::state::CLASSIC_COMMITS
        }
    }

    /// How many lanes beyond a movement's exit lane a way on (27.6,
    /// [`crate::follow::way_on`]) may lead through. With the flow pack, one fewer than
    /// [`Net::commit_budget`]: the movement itself takes one grant, so a route is found to
    /// have a way on exactly when its chain can be granted ([`crate::Core`]'s
    /// `through_grant`). Classic: `CLASSIC_COMMITS` lanes beyond (one grant more than the
    /// budget), as before.
    #[inline]
    #[must_use]
    pub fn way_depth(&self) -> usize {
        if self.flow_chains {
            crate::state::MAX_COMMITS - 1
        } else {
            crate::state::CLASSIC_COMMITS
        }
    }

    /// The speed caps of the box lanes, the lot curves (below `NetParams::lot_speed_m_s`) and
    /// the crossings again, for the lateral acceleration `lateral_accel` instead of
    /// `p.lateral_accel` (as [`Net::build`] computes them; road lanes have none). A plain seam
    /// that goes straight on has none either ([`Net::uncap_straight_seams`]).
    pub(crate) fn set_curve_caps(&mut self, lateral_accel: f32, p: &NetParams) {
        let mut crossing = vec![false; self.lanes.len()];
        for c in &self.crossings {
            crossing[c.lane as usize] = true;
        }
        for (l, ln) in self.lanes.iter_mut().enumerate() {
            let r = ln.pt_off as usize..(ln.pt_off + ln.pt_len) as usize;
            let cap = || curve_cap(&self.pts[r.clone()], &self.pts_s[r.clone()], lateral_accel);
            if ln.movement != NONE || crossing[l] {
                ln.v_cap = cap();
            } else if ln.lot != NONE {
                ln.v_cap = cap().min(p.lot_speed_m_s);
            }
        }
        self.uncap_straight_seams();
    }

    /// Flow pack: a plain seam ([`Net::build_seams`]) whose two roads meet at less than
    /// [`SEAM_STRAIGHT_COS`]'s angle is the road going on, and has no speed cap. Its connector is
    /// often a few centimetres long: the bend read from such points is their rounding, and capped
    /// a road at the 0.5 m/s floor. So the roads' own lanes are compared, never the connector. A
    /// sharper corner between two roads keeps its cap.
    pub(crate) fn uncap_straight_seams(&mut self) {
        for m in 0..self.movements.len() {
            let mv = &self.movements[m];
            if self.mov_seam[m] && self.goes_straight(mv.from_lane, mv.to_lane) {
                self.lanes[self.movements[m].lane as usize].v_cap = f32::INFINITY;
            }
        }
    }

    /// Whether road lane `to` starts in the direction road lane `from` ends in, within
    /// [`SEAM_STRAIGHT_COS`]. False where either has no length to tell.
    fn goes_straight(&self, from: u32, to: u32) -> bool {
        let pts = |l: u32| {
            let ln = &self.lanes[l as usize];
            &self.pts[ln.pt_off as usize..(ln.pt_off + ln.pt_len) as usize]
        };
        let apart = |a: [f32; 3], b: [f32; 3]| {
            let d = [b[0] - a[0], b[1] - a[1]];
            (d[0] * d[0] + d[1] * d[1] > 1e-4).then_some(d)
        };
        let (a, b) = (pts(from), pts(to));
        let end = (a.last()).and_then(|&e| a.iter().rev().find_map(|&q| apart(q, e)));
        let start = (b.first()).and_then(|&s| b.iter().find_map(|&q| apart(s, q)));
        let (Some(u), Some(w)) = (end, start) else {
            return false;
        };
        let len2 = (u[0] * u[0] + u[1] * u[1]) * (w[0] * w[0] + w[1] * w[1]);
        u[0] * w[0] + u[1] * w[1] > SEAM_STRAIGHT_COS * len2.sqrt()
    }
}

/// The cosine of 30 degrees: two roads that meet at a plain seam at less than this angle are one
/// road going on (the lane plans' own limit for "straight on").
const SEAM_STRAIGHT_COS: f32 = 0.866_025_4;

/// The speed cap a polyline's sharpest bend allows (`lateral_accel` / curvature).
fn curve_cap(pts: &[[f32; 3]], pts_s: &[f32], lateral_accel: f32) -> f32 {
    let heading = |a: [f32; 3], b: [f32; 3]| crate::math::atan2(b[1] - a[1], b[0] - a[0]);
    let wrap = |mut a: f32| {
        while a > std::f32::consts::PI {
            a -= 2.0 * std::f32::consts::PI;
        }
        while a < -std::f32::consts::PI {
            a += 2.0 * std::f32::consts::PI;
        }
        a
    };
    let k = pts.len();
    let mut max_curv = 0.0f32;
    for w in 1..k.saturating_sub(1) {
        let a = wrap(heading(pts[w], pts[w + 1]) - heading(pts[w - 1], pts[w])).abs();
        let d = pts_s[w + 1] - pts_s[w - 1];
        if d > 1e-3 {
            max_curv = max_curv.max(a / (0.5 * d));
        }
    }
    if max_curv > 1e-4 {
        (lateral_accel / max_curv).sqrt().max(0.5)
    } else {
        f32::INFINITY
    }
}

/// Squared 2D distance between point `p` and segment `s0s1`.
#[inline]
fn pt_seg_dist2(p: [f32; 3], s0: [f32; 3], s1: [f32; 3]) -> f32 {
    let d = sub(s1, s0);
    let l2 = d[0] * d[0] + d[1] * d[1];
    let t = if l2 > 0.0 {
        (((p[0] - s0[0]) * d[0] + (p[1] - s0[1]) * d[1]) / l2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let x = s0[0] + d[0] * t - p[0];
    let y = s0[1] + d[1] * t - p[1];
    x * x + y * y
}

/// Squared 2D distance between segments `a0a1` and `b0b1` (zero if they cross).
fn seg_dist2(a0: [f32; 3], a1: [f32; 3], b0: [f32; 3], b1: [f32; 3]) -> f32 {
    let cross = |o: [f32; 3], p: [f32; 3], q: [f32; 3]| {
        (p[0] - o[0]) * (q[1] - o[1]) - (p[1] - o[1]) * (q[0] - o[0])
    };
    let d1 = cross(a0, a1, b0);
    let d2 = cross(a0, a1, b1);
    let d3 = cross(b0, b1, a0);
    let d4 = cross(b0, b1, a1);
    if ((d1 > 0.0 && d2 < 0.0) || (d1 < 0.0 && d2 > 0.0))
        && ((d3 > 0.0 && d4 < 0.0) || (d3 < 0.0 && d4 > 0.0))
    {
        return 0.0;
    }
    pt_seg_dist2(a0, b0, b1)
        .min(pt_seg_dist2(a1, b0, b1))
        .min(pt_seg_dist2(b0, a0, a1))
        .min(pt_seg_dist2(b1, a0, a1))
}

/// True when two 2D AABBs `[min_x, max_x, min_y, max_y]` are strictly farther than `pad`
/// apart along X or Y (always false if any coordinate is NaN).
#[inline]
fn aabb_far(a: [f32; 4], b: [f32; 4], pad: f32) -> bool {
    b[0] - a[1] > pad || a[0] - b[1] > pad || b[2] - a[3] > pad || a[2] - b[3] > pad
}

/// Flow pack, [`Net::conflict_clear`]: centre lines this far apart, metres, leave
/// room between two bodies passing abreast (the widest vehicles are about 2.5 m).
pub const CLEAR_DISTANCE_M: f32 = 4.0;
/// Metres beyond the last close point a rear must be past.
pub const CLEAR_MARGIN_M: f32 = 1.0;

/// [`Net::conflict_clear`] for curve `pb` (arc lengths `pbs`, box length `len_b`) against curve
/// `pa`: `pb` sampled every 0.25 m; the last sample within `CLEAR_DISTANCE_M` of `pa`, plus
/// `CLEAR_MARGIN_M` (0 if none is), or `f32::INFINITY` if that is not short of `len_b`.
pub fn clear_point(pa: &[[f32; 3]], pb: &[[f32; 3]], pbs: &[f32], len_b: f32) -> f32 {
    if pa.len() < 2 || pb.len() < 2 {
        return f32::INFINITY;
    }
    let d2 = CLEAR_DISTANCE_M * CLEAR_DISTANCE_M;
    let s0 = pbs[0];
    let mut last = -1.0f32;
    for (w, ws) in pb.windows(2).zip(pbs.windows(2)) {
        let (sa, len) = (ws[0] - s0, (ws[1] - ws[0]).max(0.0));
        let n = ((len / 0.25).ceil() as usize).max(1);
        for t in 0..=n {
            let f = t as f32 / n as f32;
            let p = [
                w[0][0] + f * (w[1][0] - w[0][0]),
                w[0][1] + f * (w[1][1] - w[0][1]),
                0.0,
            ];
            if pa.windows(2).any(|u| pt_seg_dist2(p, u[0], u[1]) < d2) {
                last = last.max(sa + f * len);
            }
        }
    }
    let x = if last < 0.0 {
        0.0
    } else {
        last + CLEAR_MARGIN_M
    };
    if x < len_b {
        x
    } else {
        f32::INFINITY
    }
}

/// Linearly interpolated position at arc-length `s` along a polyline (identical to `point_at`
/// without computing the unused heading).
#[inline]
fn pos_at(p: &[[f32; 3]], ps: &[f32], s: f32) -> [f32; 3] {
    let n = p.len();
    let s = s.clamp(0.0, ps[n - 1]);
    let mut lo = 0usize;
    let mut hi = n - 1;
    while hi - lo > 1 {
        let mid = (lo + hi) / 2;
        if ps[mid] <= s {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let span = ps[hi] - ps[lo];
    let f = if span > 0.0 { (s - ps[lo]) / span } else { 0.0 };
    let a = p[lo];
    let b = p[hi];
    [
        a[0] + (b[0] - a[0]) * f,
        a[1] + (b[1] - a[1]) * f,
        a[2] + (b[2] - a[2]) * f,
    ]
}

/// Stable `(segment_id, direction_index, lane_no)` identity of a road lane.
#[inline]
fn road_lane_key(n: &Net, lane: u32) -> (u32, u32, u8) {
    let l = &n.lanes[lane as usize];
    (
        n.segment_ids[n.node_segment[l.node as usize] as usize],
        l.node % 2,
        l.lane_no,
    )
}

/// Bit-exact equality of two sampled polylines (`pts` is never altered by `emb_set_length`).
#[inline]
fn pts_bits_eq(a: &[[f32; 3]], b: &[[f32; 3]]) -> bool {
    a.len() == b.len()
        && a.iter().zip(b.iter()).all(|(p, q)| {
            p[0].to_bits() == q[0].to_bits()
                && p[1].to_bits() == q[1].to_bits()
                && p[2].to_bits() == q[2].to_bits()
        })
}

/// Copies and rebases junction `ji`'s conflict table from `old` if stable junction identity,
/// ordered movement endpoints, and exact sampled curve coordinates all match.
fn try_reuse_junction_conflicts(
    n: &mut Net,
    ji: usize,
    old: &Net,
    old_junc_index: &HashMap<u32, usize>,
) -> bool {
    let Some(&old_ji) = old_junc_index.get(&n.junction_ids[ji]) else {
        return false;
    };
    let j = n.junctions[ji];
    let oj = old.junctions[old_ji];
    if j.mov_len != oj.mov_len {
        return false;
    }
    let oj_end = oj.mov_off + oj.mov_len;
    for k in 0..j.mov_len {
        let nm = n.movements[(j.mov_off + k) as usize];
        let om = old.movements[(oj.mov_off + k) as usize];
        if road_lane_key(n, nm.from_lane) != road_lane_key(old, om.from_lane)
            || road_lane_key(n, nm.to_lane) != road_lane_key(old, om.to_lane)
            || !pts_bits_eq(n.lane_pts(nm.lane).0, old.lane_pts(om.lane).0)
        {
            return false;
        }
        let oc0 = om.conf_off as usize;
        let oc1 = oc0 + om.conf_len as usize;
        if oc1 > old.conflicts.len()
            || oc1 > old.conflict_at.len()
            || oc1 > old.conflict_clear.len()
            || !old.conflicts[oc0..oc1]
                .iter()
                .all(|&ob| ob >= oj.mov_off && ob < oj_end)
        {
            return false;
        }
    }
    for k in 0..j.mov_len {
        let a = (j.mov_off + k) as usize;
        let om = old.movements[(oj.mov_off + k) as usize];
        let oc0 = om.conf_off as usize;
        let oc1 = oc0 + om.conf_len as usize;
        let conf_off = n.conflicts.len() as u32;
        n.conflicts.extend(
            old.conflicts[oc0..oc1]
                .iter()
                .map(|&ob| j.mov_off + (ob - oj.mov_off)),
        );
        n.conflict_at.extend_from_slice(&old.conflict_at[oc0..oc1]);
        n.conflict_clear
            .extend_from_slice(&old.conflict_clear[oc0..oc1]);
        let m = &mut n.movements[a];
        m.conf_off = conf_off;
        m.conf_len = om.conf_len;
    }
    true
}

/// Copies road lane `l`'s `mov_split` entries from `old` if stable road-lane identity, ordered
/// outgoing movement identities/endpoints, and exact sampled curve coordinates all match.
fn try_reuse_lane_splits(
    n: &mut Net,
    l: u32,
    old: &Net,
    old_seg_index: &HashMap<u32, usize>,
) -> bool {
    let r0 = n.lane_mov_off[l as usize] as usize;
    let r1 = n.lane_mov_off[l as usize + 1] as usize;
    let count = r1 - r0;
    let (seg_id, dir_ix, lane_no) = road_lane_key(n, l);
    let Some(&old_si) = old_seg_index.get(&seg_id) else {
        return false;
    };
    let old_node = (old_si * 2 + dir_ix as usize) as u32;
    if old_node as usize >= old.node_lanes.len() {
        return false;
    }
    let old_l = old.lane_of(old_node, lane_no);
    if old_l == NONE {
        return false;
    }
    let old_movs = old.movements_of_lane(old_l);
    if old_movs.len() != count {
        return false;
    }
    for k in 0..count {
        let nm = n.movements[n.lane_movs[r0 + k] as usize];
        let om = old.movements[old_movs[k] as usize];
        if n.junction_ids[nm.junction as usize] != old.junction_ids[om.junction as usize]
            || road_lane_key(n, nm.from_lane) != road_lane_key(old, om.from_lane)
            || road_lane_key(n, nm.to_lane) != road_lane_key(old, om.to_lane)
            || !pts_bits_eq(n.lane_pts(nm.lane).0, old.lane_pts(om.lane).0)
        {
            return false;
        }
        let o_off = old.mov_split_off[old_movs[k] as usize] as usize;
        if o_off + count > old.mov_split.len() {
            return false;
        }
    }
    for k in 0..count {
        let a = n.lane_movs[r0 + k] as usize;
        let o_off = old.mov_split_off[old_movs[k] as usize] as usize;
        n.mov_split_off[a] = n.mov_split.len() as u32;
        n.mov_split
            .extend_from_slice(&old.mov_split[o_off..o_off + count]);
    }
    true
}

impl Net {
    pub fn graph(&self) -> RoadGraph<'_> {
        RoadGraph {
            node_length_m: &self.node_length,
            node_lanes: &self.route_lanes,
            node_free_speed: &self.node_free_speed,
            edge_offsets: &self.edge_offsets,
            edge_from: &self.edge_from,
            edge_to: &self.edge_to,
            edge_junction: &self.edge_junction,
            edge_box_length_m: &self.edge_box_length,
            in_offsets: &self.in_offsets,
            in_edges: &self.in_edges,
            node_bit: &self.node_bit,
            closed_lanes: &self.closed_lanes,
        }
    }

    pub fn lane_pts(&self, lane: u32) -> (&[[f32; 3]], &[f32]) {
        let l = &self.lanes[lane as usize];
        let r = l.pt_off as usize..(l.pt_off + l.pt_len) as usize;
        (&self.pts[r.clone()], &self.pts_s[r])
    }

    /// Point and unit tangent (xy heading in radians) at `s` metres along `lane`.
    pub fn point_at(&self, lane: u32, s: f32) -> ([f32; 3], f32) {
        let (p, ps) = self.lane_pts(lane);
        let n = p.len();
        let s = s.clamp(0.0, ps[n - 1]);
        // Binary search for the polyline piece.
        let mut lo = 0usize;
        let mut hi = n - 1;
        while hi - lo > 1 {
            let mid = (lo + hi) / 2;
            if ps[mid] <= s {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        let span = ps[hi] - ps[lo];
        let f = if span > 0.0 { (s - ps[lo]) / span } else { 0.0 };
        let a = p[lo];
        let b = p[hi];
        let pos = [
            a[0] + (b[0] - a[0]) * f,
            a[1] + (b[1] - a[1]) * f,
            a[2] + (b[2] - a[2]) * f,
        ];
        let heading = crate::math::atan2(b[1] - a[1], b[0] - a[0]);
        (pos, heading)
    }

    pub fn node_of(seg_index: usize, dir: Direction) -> u32 {
        (seg_index * 2 + dir.index()) as u32
    }

    /// CONTRACT 27.13 (a): the place on road lane `to` abreast of the place `s` metres along
    /// road lane `from` of the same direction: the same fraction of each lane's length (on a
    /// bend the lanes are not equally long). Lanes of one length keep `s` to the bit.
    pub fn abreast(&self, from: u32, to: u32, s: f32) -> f32 {
        let (lf, lt) = (
            self.lanes[from as usize].length,
            self.lanes[to as usize].length,
        );
        if lf == lt {
            s
        } else if s <= lf {
            // Not past the end by a rounding: (c).
            (s * (lt / lf)).min(lt)
        } else {
            s * (lt / lf)
        }
    }

    /// 27.13 (a), from a lane's end: metres to the end of lane `to` abreast of a place
    /// `to_end` metres before the end of lane `from`.
    pub fn abreast_to_end(&self, from: u32, to: u32, to_end: f32) -> f32 {
        let (lf, lt) = (
            self.lanes[from as usize].length,
            self.lanes[to as usize].length,
        );
        if lf == lt {
            to_end
        } else {
            to_end * (lt / lf)
        }
    }

    pub fn lane_of(&self, node: u32, lane_no: u8) -> u32 {
        if lane_no >= self.node_lanes[node as usize] {
            return NONE;
        }
        self.node_lane0[node as usize] + lane_no as u32
    }

    /// CONTRACT 11.9: metres along movement `a`'s box to where it leaves the shared path with
    /// movement `b` out of the same lane (0 for movements out of different lanes).
    pub fn split_m(&self, a: u32, b: u32) -> f32 {
        let from = self.movements[a as usize].from_lane;
        if self.movements[b as usize].from_lane != from {
            return 0.0;
        }
        match self.movements_of_lane(from).iter().position(|&x| x == b) {
            Some(k) => self.mov_split[self.mov_split_off[a as usize] as usize + k],
            None => 0.0,
        }
    }

    /// Where movement `a`'s box curve first lies `width` from movement `b`'s (metres along
    /// `a`), or `a`'s box length (at build).
    fn split_along(&self, a: u32, b: u32, width: f32) -> f32 {
        let la = self.movements[a as usize].lane;
        let (pa, pas) = self.lane_pts(la);
        let (pb, _) = self.lane_pts(self.movements[b as usize].lane);
        let dist = |s: f32| {
            let q = pos_at(pa, pas, s);
            let mut best = f32::INFINITY;
            for w in pb.windows(2) {
                best = best.min(pt_seg_dist2(q, w[0], w[1]));
            }
            best.sqrt()
        };
        let len = self.lanes[la as usize].length;
        let step = 0.25;
        let n = (len / step).ceil().max(1.0) as usize;
        let mut lo = 0.0;
        for k in 1..=n {
            let s = (k as f32 * step).min(len);
            if dist(s) >= width {
                let mut hi = s;
                for _ in 0..8 {
                    let mid = 0.5 * (lo + hi);
                    if dist(mid) >= width {
                        hi = mid;
                    } else {
                        lo = mid;
                    }
                }
                return hi;
            }
            lo = s;
        }
        len
    }

    /// The movements whose exit lane is `lane` (K17, K20).
    pub fn movements_into(&self, lane: u32) -> &[u32] {
        match (
            self.lane_in_off.get(lane as usize),
            self.lane_in_off.get(lane as usize + 1),
        ) {
            (Some(&a), Some(&b)) => &self.lane_in_movs[a as usize..b as usize],
            _ => &[],
        }
    }

    /// CONTRACT 22.14 (K17): the crossing a vehicle holding seat group `seat`, its stop on
    /// node `dest_node`, crosses by, or `NONE`.
    pub fn crossing_of(&self, seat: u32, dest_node: u32) -> u32 {
        if seat == NONE {
            return NONE;
        }
        match self.group_cross.get(seat as usize).copied() {
            Some(c) if c != NONE && self.crossings[c as usize].far_node == dest_node => c,
            _ => NONE,
        }
    }

    pub fn movements_of_lane(&self, lane: u32) -> &[u32] {
        &self.lane_movs[self.lane_mov_off[lane as usize] as usize
            ..self.lane_mov_off[lane as usize + 1] as usize]
    }

    /// The offset along `lane` of its point nearest `p` (in the ground plane).
    pub fn nearest_s(&self, lane: u32, p: [f32; 3]) -> f32 {
        let (pts, ps) = self.lane_pts(lane);
        let mut best = (f32::INFINITY, 0.0f32);
        for k in 0..pts.len().saturating_sub(1) {
            let (a, b) = (pts[k], pts[k + 1]);
            let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
            let l2 = dx * dx + dy * dy;
            let f = if l2 > 0.0 {
                (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let (qx, qy) = (a[0] + dx * f - p[0], a[1] + dy * f - p[1]);
            let d2 = qx * qx + qy * qy;
            if d2 < best.0 {
                best = (d2, ps[k] + (ps[k + 1] - ps[k]) * f);
            }
        }
        best.1
    }

    /// CONTRACT 26.4: whether node `n`'s road type is in the set `mask`.
    pub fn admits(&self, n: u32, mask: u64) -> bool {
        self.node_bit.get(n as usize).is_none_or(|&b| b & mask != 0)
    }

    /// CONTRACT 26.4: the road types a trip with candidates `cands` may use now: the set of
    /// the id it holds seat group `seat` of (the first candidate that has the group), else
    /// the union of its candidates' sets (every type when it has none).
    pub fn trip_mask(&self, cands: &[u32], seat: u32) -> u64 {
        let mask = |d: u32| self.dest_mask.get(d as usize).copied().unwrap_or(u64::MAX);
        if seat != NONE {
            let id = cands.iter().copied().find(|&d| {
                let d = d as usize;
                d + 1 < self.dest_offsets.len()
                    && self.dest_groups
                        [self.dest_offsets[d] as usize..self.dest_offsets[d + 1] as usize]
                        .contains(&seat)
            });
            if let Some(d) = id {
                return mask(d);
            }
        }
        if cands.is_empty() {
            u64::MAX
        } else {
            cands.iter().fold(0, |m, &d| m | mask(d))
        }
    }

    /// CONTRACT 26.4: the first of `building`'s exit lot lanes whose road admits `mask`
    /// (the first exit when none does; `None`: no exits).
    pub fn start_exit(&self, building: u32, mask: u64) -> Option<u32> {
        let ex = self.exits_of(building);
        ex.iter()
            .copied()
            .find(|&e| self.admits(self.lot_lanes[e as usize].join_node, mask))
            .or(ex.first().copied())
    }

    /// A building's exit lot lanes (empty: it launches at its kerb).
    pub fn exits_of(&self, building: u32) -> &[u32] {
        if building as usize + 1 >= self.bld_exit_off.len() {
            return &[];
        }
        &self.bld_exits[self.bld_exit_off[building as usize] as usize
            ..self.bld_exit_off[building as usize + 1] as usize]
    }

    /// The lot-curve list index of a lot lane: `2 * curve + 1` leaving, `2 * curve` entering.
    pub fn lot_list_index(&self, ll: &LotLane) -> usize {
        2 * (self.lot_curve_base[ll.lot as usize] as usize + ll.curve as usize) + ll.exit as usize
    }

    /// `conflicts_of(mov)` and, beside each, metres along that movement's curve to where it
    /// first comes close to `mov` (`conflict_at`).
    pub fn conflicts_at(&self, mov: u32) -> impl Iterator<Item = (u32, f32)> + '_ {
        let m = &self.movements[mov as usize];
        let r = m.conf_off as usize..(m.conf_off + m.conf_len) as usize;
        self.conflicts[r.clone()]
            .iter()
            .copied()
            .zip(self.conflict_at[r].iter().copied())
    }

    pub fn conflicts_of(&self, mov: u32) -> &[u32] {
        let m = &self.movements[mov as usize];
        &self.conflicts[m.conf_off as usize..(m.conf_off + m.conf_len) as usize]
    }

    pub fn dest_index(&self, id: u32) -> u32 {
        match self.dest_ids.binary_search_by_key(&id, |x| x.0) {
            Ok(i) => self.dest_ids[i].1,
            Err(_) => NONE,
        }
    }

    pub fn building_index(&self, id: u32) -> u32 {
        match self.building_ids.binary_search_by_key(&id, |x| x.0) {
            Ok(i) => self.building_ids[i].1,
            Err(_) => NONE,
        }
    }

    fn push_polyline(&mut self, points: impl Iterator<Item = [f32; 3]>) -> (u32, u32, f32) {
        let off = self.pts.len() as u32;
        let mut s = 0.0f32;
        let mut last: Option<[f32; 3]> = None;
        for p in points {
            if let Some(q) = last {
                let d = sub(p, q);
                s += (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
            }
            self.pts.push(p);
            self.pts_s.push(s);
            last = Some(p);
        }
        (off, self.pts.len() as u32 - off, s)
    }

    /// Builds the step's network. Ids that the contract network references but does not
    /// define are dropped (their records are ignored).
    pub fn build(net: &Network, p: &NetParams) -> Net {
        Net::build_planned(net, p, None)
    }

    /// [`Net::build`] with CONTRACT 27.5's lane table (`rules::lane_use::LanePlan`): the
    /// movements it does not allow are not built.
    pub fn build_planned(
        net: &Network,
        p: &NetParams,
        plan: Option<&crate::rules::lane_use::LanePlan>,
    ) -> Net {
        Net::build_planned_reuse(net, p, plan, None)
    }

    /// [`Net::build_planned`] that optionally reuses unchanged per-junction conflict tables and
    /// per-road-lane split tables from `prev` whenever stable identities, ordered movement
    /// endpoints, exact sampled curve coordinates, and geometry parameter bits all match.
    pub fn build_planned_reuse(
        net: &Network,
        p: &NetParams,
        plan: Option<&crate::rules::lane_use::LanePlan>,
        prev: Option<&Net>,
    ) -> Net {
        let admitted = admit(net);
        let net = admitted.as_ref().map_or(net, |a| &a.0);
        let box_sub = p.box_subdivisions.max(1) as u32;
        let mut n = Net {
            admit_moves: admitted.as_ref().map_or(Vec::new(), |a| a.1.clone()),
            conflict_distance_m_bits: p.conflict_distance_m.to_bits(),
            split_width_m_bits: p.split_width_m.to_bits(),
            box_subdivisions_built: box_sub,
            ..Net::default()
        };
        let seg_index: HashMap<u32, usize> = net
            .segments
            .iter()
            .enumerate()
            .map(|(i, s)| (s.id.0, i))
            .collect();
        let junc_index: HashMap<u32, usize> = net
            .junctions
            .iter()
            .enumerate()
            .map(|(i, j)| (j.id.0, i))
            .collect();
        let road_type: HashMap<u32, usize> = net
            .road_types
            .iter()
            .enumerate()
            .map(|(i, r)| (r.id.0, i))
            .collect();
        n.segment_ids = net.segments.iter().map(|s| s.id.0).collect();
        n.junction_ids = net.junctions.iter().map(|j| j.id.0).collect();

        // ---- nodes and road lanes
        let nodes = net.segments.len() * 2;
        n.node_segment = vec![NONE; nodes];
        n.node_lanes = vec![0; nodes];
        n.node_lane0 = vec![NONE; nodes];
        n.node_length = vec![0.0; nodes];
        n.node_free_speed = vec![p.free_speed_fallback; nodes];
        n.node_lane_width = vec![3.5; nodes];
        n.node_end_junction = vec![NONE; nodes];
        n.node_control = vec![Control::Uncontrolled; nodes];
        n.node_group = vec![0; nodes];
        n.seg_open = vec![true; net.segments.len()];
        for (si, seg) in net.segments.iter().enumerate() {
            let rt = road_type.get(&seg.road_type.0).map(|&i| &net.road_types[i]);
            n.seg_open[si] = rt.is_none_or(|r| r.vehicles);
            let (width, first) = rt
                .map(|r| (r.lane_width_m, r.first_lane_offset_m))
                .unwrap_or((3.5, 0.0));
            let free = rt
                .and_then(|r| r.free_speed_m_s)
                .unwrap_or(p.free_speed_fallback);
            for dir in [Direction::AToB, Direction::BToA] {
                let node = Net::node_of(si, dir) as usize;
                let (lanes, end_j) = match dir {
                    Direction::AToB => (&seg.lanes_a_to_b, seg.junction_b),
                    Direction::BToA => (&seg.lanes_b_to_a, seg.junction_a),
                };
                n.node_segment[node] = si as u32;
                n.node_free_speed[node] = free;
                n.node_lane_width[node] = width;
                n.node_end_junction[node] = junc_index.get(&end_j.0).map_or(NONE, |&j| j as u32);
                let mut sorted: Vec<_> = lanes.clone();
                sorted.sort_by_key(|l| l.lane);
                sorted.truncate(4);
                n.node_lanes[node] = sorted.len() as u8;
                if sorted.is_empty() {
                    continue;
                }
                n.node_lane0[node] = n.lanes.len() as u32;
                let mut node_len = 0.0f32;
                for (k, ls) in sorted.iter().enumerate() {
                    let offset = first + width * (k as f32 + 0.5);
                    let sub_n = p.road_subdivisions.max(1);
                    let (t0, t1) = (ls.start_param, ls.stop_param);
                    let sign = if dir == Direction::AToB { 1.0 } else { -1.0 };
                    let pts = (0..=sub_n).map(|i| {
                        let t = t0 + (t1 - t0) * i as f32 / sub_n as f32;
                        let (pos, der) = bezier(&seg.curve, t);
                        let (dx, dy) = (der[0] * sign, der[1] * sign);
                        let l = (dx * dx + dy * dy).sqrt().max(1e-9);
                        // Right-hand normal of (dx, dy) is (dy, -dx).
                        [pos[0] + dy / l * offset, pos[1] - dx / l * offset, pos[2]]
                    });
                    let (off, len, length) = n.push_polyline(pts);
                    node_len += length;
                    n.lanes.push(Lane {
                        length: length.max(0.5),
                        node: node as u32,
                        lane_no: k as u8,
                        movement: NONE,
                        junction: n.node_end_junction[node],
                        pt_off: off,
                        pt_len: len,
                        v_cap: f32::INFINITY,
                        lot: NONE,
                    });
                }
                n.node_length[node] = node_len / sorted.len() as f32;
            }
        }
        let road_lanes = n.lanes.len();

        // ---- junctions, approaches, movements
        let mut edge_key: HashMap<(u32, u32, u32), u32> = HashMap::new();
        let mut edge_list: Vec<(u32, u32, u32, f32)> = Vec::new();
        let mut lane_movs: Vec<Vec<u32>> = vec![Vec::new(); road_lanes];
        for (ji, j) in net.junctions.iter().enumerate() {
            let app_off = n.app_nodes.len() as u32;
            for leg in &j.legs {
                let Some(&si) = seg_index.get(&leg.segment.0) else {
                    continue;
                };
                // The direction that arrives here: AToB arrives at end B.
                let dir = if leg.end == SegmentEnd::B {
                    Direction::AToB
                } else {
                    Direction::BToA
                };
                let node = Net::node_of(si, dir);
                if n.node_lanes[node as usize] == 0
                    || n.app_nodes[app_off as usize..].contains(&node)
                {
                    continue;
                }
                n.app_nodes.push(node);
                let app = j
                    .approaches
                    .iter()
                    .find(|a| a.segment == leg.segment && a.end == leg.end);
                if let Some(a) = app {
                    n.node_control[node as usize] = a.control;
                    n.node_group[node as usize] = a.signal_group.unwrap_or(0).min(1);
                }
            }
            let signal = if j.signal.is_some() {
                n.signals.push(ji as u32);
                let h = j.signal.unwrap_or_default();
                n.signal_green_s.push(h.map(|g| g.green_s));
                n.signal_yellow_s.push(h.map(|g| g.yellow_s));
                n.signals.len() as u32 - 1
            } else {
                NONE
            };
            let mov_off = n.movements.len() as u32;
            for (ti, t) in j.turns.iter().enumerate() {
                let (Some(&fs), Some(&ts)) = (
                    seg_index.get(&t.from_segment.0),
                    seg_index.get(&t.to_segment.0),
                ) else {
                    continue;
                };
                let from_node = Net::node_of(fs, t.from_direction);
                let to_node = Net::node_of(ts, t.to_direction);
                let from_lane = n.lane_of(from_node, t.from_lane);
                let to_lane = n.lane_of(to_node, t.to_lane);
                if from_lane == NONE || to_lane == NONE {
                    continue;
                }
                if let Some(plan) = plan {
                    if !plan.allows(
                        (t.from_segment.0, t.from_direction, t.from_lane),
                        (t.to_segment.0, t.to_direction, t.to_lane),
                    ) {
                        n.plan_removed += 1;
                        continue;
                    }
                    n.plan_approaches = plan.approaches() as u32;
                }
                let sub_n = p.box_subdivisions.max(1);
                let pts = (0..=sub_n).map(|i| bezier(&t.curve, i as f32 / sub_n as f32).0);
                let (off, len, length) = n.push_polyline(pts);
                // Turn kind and curvature from the polyline.
                let (bp, _) = (&n.pts[off as usize..(off + len) as usize], ());
                let heading =
                    |a: [f32; 3], b: [f32; 3]| crate::math::atan2(b[1] - a[1], b[0] - a[0]);
                let wrap = |mut a: f32| {
                    while a > std::f32::consts::PI {
                        a -= 2.0 * std::f32::consts::PI;
                    }
                    while a < -std::f32::consts::PI {
                        a += 2.0 * std::f32::consts::PI;
                    }
                    a
                };
                let k = bp.len();
                let total_turn = wrap(heading(bp[k - 2], bp[k - 1]) - heading(bp[0], bp[1]));
                let kind = if total_turn.abs() > 2.6 {
                    TurnKind::UTurn
                } else if total_turn > 0.5 {
                    TurnKind::Left
                } else if total_turn < -0.5 {
                    TurnKind::Right
                } else {
                    TurnKind::Straight
                };
                let mut max_curv = 0.0f32;
                for w in 1..k - 1 {
                    let a = wrap(heading(bp[w], bp[w + 1]) - heading(bp[w - 1], bp[w])).abs();
                    let d = n.pts_s[off as usize + w + 1] - n.pts_s[off as usize + w - 1];
                    if d > 1e-3 {
                        max_curv = max_curv.max(a / (0.5 * d));
                    }
                }
                let v_cap = if max_curv > 1e-4 {
                    (p.lateral_accel / max_curv).sqrt().max(0.5)
                } else {
                    f32::INFINITY
                };
                let key = (from_node, to_node, ji as u32);
                let edge = *edge_key.entry(key).or_insert_with(|| {
                    edge_list.push((from_node, to_node, ji as u32, length));
                    edge_list.len() as u32 - 1
                });
                let el = &mut edge_list[edge as usize].3;
                *el = el.min(length);
                let lane = n.lanes.len() as u32;
                let mov = n.movements.len() as u32;
                n.lanes.push(Lane {
                    length: length.max(0.5),
                    node: NONE,
                    lane_no: 0,
                    movement: mov,
                    junction: ji as u32,
                    pt_off: off,
                    pt_len: len,
                    v_cap,
                    lot: NONE,
                });
                lane_movs[from_lane as usize].push(mov);
                n.movements.push(Movement {
                    junction: ji as u32,
                    turn: ti as u32,
                    from_lane,
                    to_lane,
                    lane,
                    edge,
                    kind,
                    conf_off: 0,
                    conf_len: 0,
                });
            }
            n.junctions.push(JunctionC {
                mov_off,
                mov_len: n.movements.len() as u32 - mov_off,
                signal,
                app_off,
                app_len: n.app_nodes.len() as u32 - app_off,
            });
        }
        // Conflicts per junction (reusing unchanged junctions from `prev` when exact).
        let can_reuse_conf = prev.is_some_and(|old| {
            old.conflict_distance_m_bits == n.conflict_distance_m_bits
                && old.box_subdivisions_built == box_sub
                && !old.junctions.is_empty()
        });
        let old_junc_index: HashMap<u32, usize> = if can_reuse_conf {
            prev.unwrap()
                .junction_ids
                .iter()
                .enumerate()
                .map(|(i, &id)| (id, i))
                .collect()
        } else {
            HashMap::new()
        };
        let cd2 = p.conflict_distance_m * p.conflict_distance_m;
        // 1 mm safety margin on AABB rejection keeps exact `seg_dist2 < cd2` results even under
        // worst-case f32 rounding at large map coordinates.
        let cd_pad = p.conflict_distance_m.abs() + 1e-3;
        let mut curve_aabb: Vec<[f32; 4]> = Vec::new();
        let mut seg_aabb: Vec<[f32; 4]> = Vec::new();
        let mut seg_off: Vec<usize> = Vec::new();
        for ji in 0..n.junctions.len() {
            if can_reuse_conf
                && try_reuse_junction_conflicts(&mut n, ji, prev.unwrap(), &old_junc_index)
            {
                n.reused_conflict_junctions += 1;
                continue;
            }
            let j = n.junctions[ji];
            curve_aabb.clear();
            seg_aabb.clear();
            seg_off.clear();
            for m_idx in j.mov_off..j.mov_off + j.mov_len {
                let (pts, _) = n.lane_pts(n.movements[m_idx as usize].lane);
                seg_off.push(seg_aabb.len());
                if pts.is_empty() {
                    curve_aabb.push([0.0; 4]);
                    continue;
                }
                let mut min_x = pts[0][0];
                let mut max_x = pts[0][0];
                let mut min_y = pts[0][1];
                let mut max_y = pts[0][1];
                for w in pts.windows(2) {
                    let (x0, x1) = if w[0][0] <= w[1][0] {
                        (w[0][0], w[1][0])
                    } else {
                        (w[1][0], w[0][0])
                    };
                    let (y0, y1) = if w[0][1] <= w[1][1] {
                        (w[0][1], w[1][1])
                    } else {
                        (w[1][1], w[0][1])
                    };
                    seg_aabb.push([x0, x1, y0, y1]);
                    if x0 < min_x || x0.is_nan() {
                        min_x = x0;
                    }
                    if x1 > max_x || x1.is_nan() {
                        max_x = x1;
                    }
                    if y0 < min_y || y0.is_nan() {
                        min_y = y0;
                    }
                    if y1 > max_y || y1.is_nan() {
                        max_y = y1;
                    }
                }
                curve_aabb.push([min_x, max_x, min_y, max_y]);
            }
            for ai in 0..j.mov_len as usize {
                let a = j.mov_off + ai as u32;
                let conf_off = n.conflicts.len() as u32;
                let ma = n.movements[a as usize];
                let ca = curve_aabb[ai];
                let sa_off = seg_off[ai];
                for bi in 0..j.mov_len as usize {
                    if ai == bi {
                        continue;
                    }
                    let b = j.mov_off + bi as u32;
                    let mb = n.movements[b as usize];
                    if ma.from_lane == mb.from_lane {
                        continue;
                    }
                    // The first close point along b's curve.
                    let mut at = None;
                    if !aabb_far(ca, curve_aabb[bi], cd_pad) {
                        let (pa, _) = n.lane_pts(ma.lane);
                        let (pb, pbs) = n.lane_pts(mb.lane);
                        let sb_off = seg_off[bi];
                        'outer: for (i, y) in pb.windows(2).enumerate() {
                            let yb = seg_aabb[sb_off + i];
                            if aabb_far(yb, ca, cd_pad) {
                                continue;
                            }
                            for (k, x) in pa.windows(2).enumerate() {
                                if aabb_far(yb, seg_aabb[sa_off + k], cd_pad) {
                                    continue;
                                }
                                if seg_dist2(x[0], x[1], y[0], y[1]) < cd2 {
                                    at = Some(pbs[i]);
                                    break 'outer;
                                }
                            }
                        }
                    }
                    if at.is_none() && ma.to_lane == mb.to_lane {
                        at = Some(n.lanes[mb.lane as usize].length);
                    }
                    if let Some(at) = at {
                        let clear = if ma.to_lane == mb.to_lane {
                            f32::INFINITY
                        } else {
                            let (pa, _) = n.lane_pts(ma.lane);
                            let (pb, pbs) = n.lane_pts(mb.lane);
                            clear_point(pa, pb, pbs, n.lanes[mb.lane as usize].length)
                        };
                        n.conflicts.push(b);
                        n.conflict_at.push(at);
                        n.conflict_clear.push(clear);
                    }
                }
                let m = &mut n.movements[a as usize];
                m.conf_off = conf_off;
                m.conf_len = n.conflicts.len() as u32 - conf_off;
            }
        }
        // Lane -> movements (CSR), road lanes first; box lanes have none.
        n.lane_mov_off = Vec::with_capacity(n.lanes.len() + 1);
        n.lane_mov_off.push(0);
        for movs in lane_movs.iter() {
            n.lane_movs.extend_from_slice(movs);
            n.lane_mov_off.push(n.lane_movs.len() as u32);
        }
        for _ in road_lanes..n.lanes.len() {
            n.lane_mov_off.push(n.lane_movs.len() as u32);
        }
        // CONTRACT 11.9: where movements out of one lane split (reusing unchanged lanes when exact).
        let can_reuse_split = prev.is_some_and(|old| {
            old.split_width_m_bits == n.split_width_m_bits
                && old.box_subdivisions_built == box_sub
                && !old.mov_split.is_empty()
        });
        let old_seg_index: HashMap<u32, usize> = if can_reuse_split {
            prev.unwrap()
                .segment_ids
                .iter()
                .enumerate()
                .map(|(i, &id)| (id, i))
                .collect()
        } else {
            HashMap::new()
        };
        n.mov_split_off = vec![0; n.movements.len()];
        let mut movs_buf: Vec<u32> = Vec::new();
        for l in 0..road_lanes as u32 {
            let r0 = n.lane_mov_off[l as usize] as usize;
            let r1 = n.lane_mov_off[l as usize + 1] as usize;
            let count = r1 - r0;
            if count == 0 {
                continue;
            }
            if count == 1 {
                let a = n.lane_movs[r0] as usize;
                n.mov_split_off[a] = n.mov_split.len() as u32;
                n.mov_split.push(0.0);
                continue;
            }
            if can_reuse_split && try_reuse_lane_splits(&mut n, l, prev.unwrap(), &old_seg_index) {
                n.reused_split_lanes += 1;
                continue;
            }
            movs_buf.clear();
            movs_buf.extend_from_slice(&n.lane_movs[r0..r1]);
            for &a in &movs_buf {
                n.mov_split_off[a as usize] = n.mov_split.len() as u32;
                for &b in &movs_buf {
                    let s = if a == b {
                        0.0
                    } else {
                        n.split_along(a, b, p.split_width_m)
                    };
                    n.mov_split.push(s);
                }
            }
        }

        // CONTRACT 26.1: the route graph does not see the segments closed to vehicles.
        n.route_lanes = (0..nodes)
            .map(|i| {
                if n.seg_open[i / 2] {
                    n.node_lanes[i]
                } else {
                    0
                }
            })
            .collect();
        n.closed_lanes = (0..nodes)
            .map(|i| n.node_lanes[i] - n.route_lanes[i])
            .collect();
        // CONTRACT 26.4: the road type bits, per node and per destination.
        let bit = |t: u32| match road_type.get(&t) {
            Some(&i) if !net.road_types[i].vehicles => 0,
            Some(&i) if i < 64 => 1u64 << i,
            _ => u64::MAX,
        };
        n.node_bit = (0..nodes)
            .map(|i| bit(net.segments[i / 2].road_type.0))
            .collect();
        n.dest_mask = net
            .destinations
            .iter()
            .map(|d| {
                if d.road_types.is_empty() {
                    u64::MAX
                } else {
                    d.road_types.iter().fold(0, |m, t| m | bit(t.0))
                }
            })
            .collect();

        // ---- graph: edges sorted by from node (stable on creation order), CSR
        let mut order: Vec<u32> = (0..edge_list.len() as u32).collect();
        order.sort_by_key(|&e| (edge_list[e as usize].0, e));
        let mut remap = vec![0u32; edge_list.len()];
        for (new, &old) in order.iter().enumerate() {
            remap[old as usize] = new as u32;
            let (f, t, j, l) = edge_list[old as usize];
            n.edge_from.push(f);
            n.edge_to.push(t);
            n.edge_junction.push(j);
            n.edge_box_length.push(l);
        }
        for m in &mut n.movements {
            m.edge = remap[m.edge as usize];
        }
        n.edge_offsets = vec![0; nodes + 1];
        for &f in &n.edge_from {
            n.edge_offsets[f as usize + 1] += 1;
        }
        for i in 0..nodes {
            n.edge_offsets[i + 1] += n.edge_offsets[i];
        }
        n.in_offsets = vec![0; nodes + 1];
        for &t in &n.edge_to {
            n.in_offsets[t as usize + 1] += 1;
        }
        for i in 0..nodes {
            n.in_offsets[i + 1] += n.in_offsets[i];
        }
        n.in_edges = vec![0; n.edge_to.len()];
        let mut fill = n.in_offsets.clone();
        for (e, &t) in n.edge_to.iter().enumerate() {
            n.in_edges[fill[t as usize] as usize] = e as u32;
            fill[t as usize] += 1;
        }

        // ---- curbs: seat groups and buildings
        let curb = |n: &Net, c: &traffic_contract::CurbAccess| -> (u32, f32) {
            let Some(&si) = seg_index.get(&c.segment.0) else {
                return (NONE, 0.0);
            };
            let node = Net::node_of(si, c.direction);
            let lanes = n.node_lanes[node as usize];
            if lanes == 0 {
                return (NONE, 0.0);
            }
            // The curb lane is the outermost.
            let seg = &net.segments[si];
            let ls = match c.direction {
                Direction::AToB => &seg.lanes_a_to_b,
                Direction::BToA => &seg.lanes_b_to_a,
            };
            let outer = ls.iter().max_by_key(|l| l.lane).copied();
            let lane = n.lane_of(node, lanes - 1);
            let len = n.lanes[lane as usize].length;
            let f = outer.map_or(0.5, |o| {
                let span = o.stop_param - o.start_param;
                if span.abs() < 1e-6 {
                    0.5
                } else {
                    ((c.param - o.start_param) / span).clamp(0.0, 1.0)
                }
            });
            (node, (f * len).clamp(0.0, len))
        };
        // CONTRACT 22.11: a curb point seen from the other direction, on that direction's
        // innermost lane (the mirror of a stop, 15.5 and 21.1).
        let across = |n: &Net, c: &traffic_contract::CurbAccess| -> (u32, f32) {
            let other = traffic_contract::CurbAccess {
                direction: match c.direction {
                    Direction::AToB => Direction::BToA,
                    Direction::BToA => Direction::AToB,
                },
                ..*c
            };
            let (node, off) = curb(n, &other);
            if node == NONE {
                return (NONE, 0.0);
            }
            let lanes = n.node_lanes[node as usize];
            let outer = n.lanes[n.lane_of(node, lanes - 1) as usize].length;
            let inner = n.lanes[n.lane_of(node, 0) as usize].length;
            (node, (off / outer.max(1e-3) * inner).clamp(0.0, inner))
        };
        for g in &net.seat_groups {
            let (node, off) = curb(&n, &g.curb);
            n.group_node.push(node);
            n.group_offset.push(off);
            let (node2, off2) = if g.either_direction {
                let other = traffic_contract::CurbAccess {
                    direction: match g.curb.direction {
                        Direction::AToB => Direction::BToA,
                        Direction::BToA => Direction::AToB,
                    },
                    ..g.curb
                };
                curb(&n, &other)
            } else {
                (NONE, 0.0)
            };
            n.group_node2.push(node2);
            n.group_offset2.push(off2);
        }
        n.dest_offsets.push(0);
        for (di, d) in net.destinations.iter().enumerate() {
            n.dest_groups.extend(
                d.seat_groups
                    .iter()
                    .copied()
                    .filter(|&g| (g as usize) < net.seat_groups.len()),
            );
            n.dest_offsets.push(n.dest_groups.len() as u32);
            n.dest_ids.push((d.id.0, di as u32));
        }
        n.dest_ids.sort_unstable();
        for (bi, b) in net.buildings.iter().enumerate() {
            n.building_ids.push((b.id.0, bi as u32));
            let (node, off) = b.curb.map_or((NONE, 0.0), |c| curb(&n, &c));
            n.building_node.push(node);
            n.building_offset.push(off);
            n.building_kerb_node.push(node);
            n.building_kerb_offset.push(off);
            let (node2, off2) = b.curb.map_or((NONE, 0.0), |c| across(&n, &c));
            n.building_node2.push(node2);
            n.building_offset2.push(off2);
            n.building_kerb_node2.push(node2);
            n.building_kerb_offset2.push(off2);
        }
        n.building_ids.sort_unstable();
        for g in &net.seat_groups {
            let b = n.building_index(g.building.0);
            n.group_building.push(b);
        }
        n.build_lots(net, p, &seg_index, &curb);
        n.build_crossings(net, p, &seg_index);
        n.build_turns(net, p);
        n.lane_use = p.lane_use;
        if p.lane_use.pair_exits {
            let x = crate::rules::lane_use::pair_exits(&n);
            (n.mov_named_exit, n.pair_unmet) = (x.named, x.unmet);
            (n.pair_multi, n.pair_further) = (x.multi, x.further);
        }
        // CONTRACT 25.2 (a): precompute signalled road-lane left and U-turn movements.
        n.signal_left_movs.clear();
        for (m, mv) in n.movements.iter().enumerate() {
            if !matches!(mv.kind, TurnKind::Left | TurnKind::UTurn) {
                continue;
            }
            let fl = mv.from_lane;
            let ln = &n.lanes[fl as usize];
            if ln.is_box() || ln.node == NONE || n.node_control[ln.node as usize] != Control::Signal
            {
                continue;
            }
            let sj = n.junctions[mv.junction as usize].signal;
            if sj == NONE {
                continue;
            }
            let g = n.node_group[ln.node as usize];
            n.signal_left_movs.push((m as u32, fl, sj, g));
        }
        n.build_seams(net);
        n.build_choices(plan);
        n
    }

    /// The first-choice marks of the lane plan, per movement and node.
    fn build_choices(&mut self, plan: Option<&crate::rules::lane_use::LanePlan>) {
        use traffic_contract::Direction::{AToB, BToA};
        self.mov_second = vec![false; self.movements.len()];
        self.node_marked = vec![false; self.node_lanes.len()];
        let Some(plan) = plan else { return };
        let at = |ids: &[u32], node: u32| {
            let dir = if node.is_multiple_of(2) { AToB } else { BToA };
            (ids[node as usize / 2], dir)
        };
        for (k, m) in self.node_marked.iter_mut().enumerate() {
            let (seg, dir) = at(&self.segment_ids, k as u32);
            *m = plan.marked(seg, dir);
        }
        for (m, mv) in self.movements.iter().enumerate() {
            let (fl, tl) = (
                &self.lanes[mv.from_lane as usize],
                &self.lanes[mv.to_lane as usize],
            );
            // Not the turn back: no lane is marked for it.
            if self.node_marked[fl.node as usize] && fl.node / 2 != tl.node / 2 {
                let (seg, dir) = at(&self.segment_ids, fl.node);
                self.mov_second[m] =
                    !plan.prefers((seg, dir, fl.lane_no), at(&self.segment_ids, tl.node));
            }
        }
    }

    /// v1.0 J67: the movements that go on through a true two-leg seam, a place where one road is
    /// merely drawn as two segments. All of these must hold:
    ///
    /// - the junction joins exactly two segment ends, of two segments, has no signal, and no
    ///   approach of it has a control (no stop, yield, merge or priority line);
    /// - the movement goes from the one segment to the other, and is the only one that does out
    ///   of its lane and the only one into its exit lane (no fork, no lane drop: nothing merges);
    /// - it conflicts with turns back into the segment they came from only (the other direction
    ///   passes clear of it).
    ///
    /// A vehicle standing across such a seam blocks no crossing road, so the junction's
    /// keep-clear rule has nothing to protect there; every other junction keeps it.
    fn build_seams(&mut self, net: &Network) {
        self.mov_seam = vec![false; self.movements.len()];
        self.seam_into = vec![NONE; self.lanes.len()];
        self.seam_out = vec![NONE; self.lanes.len()];
        for (j, c) in self.junctions.iter().zip(&net.junctions) {
            if c.legs.len() != 2
                || c.legs[0].segment == c.legs[1].segment
                || c.signal.is_some()
                || j.signal != NONE
                || c.approaches
                    .iter()
                    .any(|a| a.control != Control::Uncontrolled)
            {
                continue;
            }
            let seg = |l: u32| self.lanes[l as usize].node / 2;
            let back = |m: &Movement| seg(m.from_lane) == seg(m.to_lane);
            let of = j.mov_off as usize..(j.mov_off + j.mov_len) as usize;
            for k in of.clone() {
                let m = &self.movements[k];
                let alone = of.clone().all(|q| {
                    let o = &self.movements[q];
                    q == k || back(o) || (o.from_lane != m.from_lane && o.to_lane != m.to_lane)
                });
                if !back(m)
                    && alone
                    && self
                        .conflicts_of(k as u32)
                        .iter()
                        .all(|&x| back(&self.movements[x as usize]))
                {
                    self.mov_seam[k] = true;
                    self.seam_into[m.to_lane as usize] = k as u32;
                    self.seam_out[m.from_lane as usize] = k as u32;
                }
            }
        }
    }

    /// K18: with `turn_beyond`, each seat group on a divided segment whose far direction ends
    /// at a junction with a turn back from its innermost lane into the group's own direction
    /// gets that far direction as its other side, reached at its stop line and then by that
    /// turn back (`group_turn`).
    fn build_turns(&mut self, net: &Network, p: &NetParams) {
        let n = self;
        n.group_turn = vec![NONE; n.group_node.len()];
        n.turn_groups = [0; 4];
        if !p.turn_beyond {
            return;
        }
        let offset_of: HashMap<u32, f32> = net
            .road_types
            .iter()
            .map(|r| (r.id.0, r.first_lane_offset_m))
            .collect();
        for gi in 0..n.group_node.len() {
            let own = n.group_node[gi];
            if own == NONE {
                continue;
            }
            let si = (own / 2) as usize;
            let strip = offset_of
                .get(&net.segments[si].road_type.0)
                .copied()
                .unwrap_or(0.0);
            if strip == 0.0 {
                continue;
            }
            if n.group_node2[gi] != NONE {
                n.turn_groups[3] += 1;
                continue;
            }
            let far = own ^ 1;
            let lf = if n.node_lanes[far as usize] == 0 {
                NONE
            } else {
                n.lane_of(far, 0)
            };
            if lf == NONE {
                n.turn_groups[1] += 1;
                continue;
            }
            let turn = n
                .movements_of_lane(lf)
                .iter()
                .map(|&m| &n.movements[m as usize])
                .find(|m| n.lanes[m.to_lane as usize].node == own)
                .map_or(NONE, |m| m.edge);
            if turn == NONE {
                n.turn_groups[2] += 1;
                continue;
            }
            n.turn_groups[0] += 1;
            n.group_turn[gi] = turn;
            n.group_node2[gi] = far;
            n.group_offset2[gi] = n.node_length[far as usize];
        }
    }

    /// CONTRACT 22.14 (K17, 0.58, 0.59): with `cross_left`, a crossing lane per lot entry that
    /// a seat group reached from either direction arrives by, where the entry's segment has no
    /// strip between its directions (`first_lane_offset_m` 0) and the entry joins the side its
    /// curve lies on: a curve from the far direction's innermost lane, at the point across
    /// from the entry's join (22.11), to the road end of the entry's lot lane, leaving along
    /// the far direction and arriving along the lot lane, each control point a third of the
    /// chord out. Those seat groups get the far node and that point as their other side.
    fn build_crossings(&mut self, net: &Network, p: &NetParams, seg_index: &HashMap<u32, usize>) {
        let n = self;
        n.group_cross = vec![NONE; net.seat_groups.len()];
        n.crossings.clear();
        n.crossed.clear();
        n.cross_entries = [0; 7];
        if p.cross_left && n.lot_lists_any {
            let first_new = n.lanes.len();
            let offset_of: HashMap<u32, f32> = net
                .road_types
                .iter()
                .map(|r| (r.id.0, r.first_lane_offset_m))
                .collect();
            let w = p.split_width_m + p.cross_margin_m;
            let mut of_entry = vec![NONE; n.lot_lanes.len()];
            let mut why_of = vec![u8::MAX; n.lot_lanes.len()];
            for (gi, g) in net.seat_groups.iter().enumerate() {
                let e = n.group_entry.get(gi).copied().unwrap_or(NONE);
                if e == NONE || !g.either_direction {
                    continue;
                }
                let ll = n.lot_lanes[e as usize];
                if ll.exit {
                    continue;
                }
                let si = n.node_segment[ll.join_node as usize] as usize;
                let strip = offset_of
                    .get(&net.segments[si].road_type.0)
                    .copied()
                    .unwrap_or(0.0);
                let why = if ll.flipped {
                    1
                } else if ll.join_node2 == NONE {
                    2
                } else if seg_index.get(&g.curb.segment.0) != Some(&si) {
                    3
                } else if strip != 0.0 {
                    4
                } else {
                    0
                };
                if why_of[e as usize] == u8::MAX {
                    why_of[e as usize] = why;
                    n.cross_entries[why as usize] += 1;
                }
                if why != 0 {
                    continue;
                }
                if of_entry[e as usize] == NONE {
                    match n.add_crossing(p, e, w) {
                        Ok(c) => of_entry[e as usize] = c,
                        Err(why) => {
                            n.cross_entries[0] -= 1;
                            n.cross_entries[why as usize] += 1;
                            of_entry[e as usize] = NONE - 1;
                        }
                    }
                }
                let c = of_entry[e as usize];
                if c == NONE - 1 {
                    continue;
                }
                if c != NONE {
                    n.group_cross[gi] = c;
                    let cr = n.crossings[c as usize];
                    n.group_node2[gi] = cr.far_node;
                    n.group_offset2[gi] = cr.far_off;
                }
            }
            for _ in first_new..n.lanes.len() {
                n.lane_mov_off.push(n.lane_movs.len() as u32);
            }
        }
        // Per lot lane, the crossing into it; per lane, the movements into it.
        // Crossings whose curves come within `w` of each other: one at a time.
        n.cross_conf_off.clear();
        n.cross_conf.clear();
        if !n.crossings.is_empty() {
            let w = p.split_width_m + p.cross_margin_m;
            let nc = n.crossings.len();
            let mut pairs: Vec<(u32, u32)> = Vec::new();
            for a in 0..nc {
                for b in a + 1..nc {
                    let (ca, cb) = (n.crossings[a], n.crossings[b]);
                    if n.node_segment[ca.far_node as usize] != n.node_segment[cb.far_node as usize]
                    {
                        continue;
                    }
                    let (pa, _) = n.lane_pts(ca.lane);
                    let (pb, _) = n.lane_pts(cb.lane);
                    let near = pa.windows(2).any(|x| {
                        pb.windows(2)
                            .any(|y| seg_dist2(x[0], x[1], y[0], y[1]) < w * w)
                    });
                    if near {
                        pairs.push((a as u32, b as u32));
                        pairs.push((b as u32, a as u32));
                    }
                }
            }
            pairs.sort_unstable();
            n.cross_conf_off = vec![0; nc + 1];
            for &(a, _) in &pairs {
                n.cross_conf_off[a as usize + 1] += 1;
            }
            for k in 0..nc {
                n.cross_conf_off[k + 1] += n.cross_conf_off[k];
            }
            n.cross_conf = pairs.iter().map(|x| x.1).collect();
        }
        n.lot_cross = vec![NONE; n.lot_lanes.len()];
        for (k, c) in n.crossings.iter().enumerate() {
            n.lot_cross[c.entry as usize] = k as u32;
        }
        n.lane_in_off.clear();
        n.lane_in_movs.clear();
        {
            let lanes = n.lanes.len();
            let mut count = vec![0u32; lanes + 1];
            for m in &n.movements {
                count[m.to_lane as usize + 1] += 1;
            }
            for l in 0..lanes {
                count[l + 1] += count[l];
            }
            let mut cur = count.clone();
            n.lane_in_movs = vec![0; n.movements.len()];
            for (k, m) in n.movements.iter().enumerate() {
                n.lane_in_movs[cur[m.to_lane as usize] as usize] = k as u32;
                cur[m.to_lane as usize] += 1;
            }
            n.lane_in_off = count;
        }
        // Per lane, its crossed zones by `lane_in`.
        let lanes = n.lanes.len();
        let mut count = vec![0u32; lanes + 1];
        for c in &n.crossed {
            count[c.lane as usize + 1] += 1;
        }
        for l in 0..lanes {
            count[l + 1] += count[l];
        }
        n.lane_cross = vec![0; n.crossed.len()];
        let mut cur = count.clone();
        for (k, c) in n.crossed.iter().enumerate() {
            n.lane_cross[cur[c.lane as usize] as usize] = k as u32;
            cur[c.lane as usize] += 1;
        }
        for l in 0..lanes {
            let r = count[l] as usize..count[l + 1] as usize;
            let crossed = &n.crossed;
            n.lane_cross[r].sort_by(|&a, &b| {
                crossed[a as usize]
                    .lane_in
                    .total_cmp(&crossed[b as usize].lane_in)
                    .then(a.cmp(&b))
            });
        }
        n.lane_cross_off = count;
    }

    /// K17: the crossing lane into entry lot lane `e` and its zones on the lanes it crosses
    /// (zone width `w`), or `NONE` when the far side has no innermost lane or the curve is
    /// degenerate.
    /// The crossing into lot entry `e`, or why there is none (5: too near a junction; 6: not
    /// a left turn of 60 to 120 degrees).
    fn add_crossing(&mut self, p: &NetParams, e: u32, w: f32) -> Result<u32, u8> {
        let n = self;
        let ll = n.lot_lanes[e as usize];
        let (far, across) = (ll.join_node2, ll.join_off2);
        let lf = n.lane_of(far, 0);
        if lf == NONE {
            return Err(5);
        }
        let (p3, t3) = {
            let (pts, _) = n.lane_pts(ll.lane);
            let a = pts[0];
            let b = pts[1.min(pts.len() - 1)];
            let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
            let l = (dx * dx + dy * dy).sqrt();
            if l <= 1e-6 {
                return Err(5);
            }
            (a, [dx / l, dy / l])
        };
        // A left turn starts before the point across from the entry: one turning radius (the
        // sideways distance to the entry) upstream, so that the curve is a quarter turn, its
        // control points 0.552 of the radius out (a quarter circle's Bezier).
        let radius = dist_xy(n.point_at(lf, across).0, p3);
        let far_off = across - radius;
        if radius < 1.0 || far_off < p.cross_min_start_m {
            return Err(5);
        }
        let (p0, h0) = n.point_at(lf, far_off);
        let (sn, cs) = crate::math::sin_cos(h0);
        let t0 = [cs, sn];
        // A left turn of 60 to 120 degrees, from the far lane's heading to the entry's.
        let (dot, crs) = (t0[0] * t3[0] + t0[1] * t3[1], t0[0] * t3[1] - t0[1] * t3[0]);
        if crs <= 0.0 || dot.abs() > p.cross_turn_cos {
            return Err(6);
        }
        let k = 0.552 * radius;
        let c1 = [p0[0] + t0[0] * k, p0[1] + t0[1] * k, p0[2]];
        let c2 = [p3[0] - t3[0] * k, p3[1] - t3[1] * k, p3[2]];
        let curve = traffic_contract::Curve {
            points: [
                traffic_contract::Vec3 {
                    x: p0[0],
                    y: p0[1],
                    z: p0[2],
                },
                traffic_contract::Vec3 {
                    x: c1[0],
                    y: c1[1],
                    z: c1[2],
                },
                traffic_contract::Vec3 {
                    x: c2[0],
                    y: c2[1],
                    z: c2[2],
                },
                traffic_contract::Vec3 {
                    x: p3[0],
                    y: p3[1],
                    z: p3[2],
                },
            ],
        };
        let sub = p.box_subdivisions.max(2) * 2;
        let pts = (0..=sub).map(|k| bezier(&curve, k as f32 / sub as f32).0);
        // What is pushed from here on, to take back if a zone lies in a junction.
        let undo = (
            n.pts.len(),
            n.lanes.len(),
            n.lot_lanes.len(),
            n.crossed.len(),
        );
        let (off_pts, len_pts, length) = n.push_polyline(pts);
        let r = off_pts as usize..(off_pts + len_pts) as usize;
        // Drawn across the road: its curvature caps its speed, as a box curve's does.
        let cap = curve_cap(&n.pts[r.clone()], &n.pts_s[r], p.lateral_accel);
        let ci = n.crossings.len() as u32;
        let lane = n.lanes.len() as u32;
        let idx = n.lot_lanes.len() as u32;
        n.lanes.push(Lane {
            length: length.max(0.5),
            node: NONE,
            lane_no: 0,
            movement: NONE,
            junction: NONE,
            pt_off: off_pts,
            pt_len: len_pts,
            v_cap: cap,
            lot: idx,
        });
        n.lot_lanes.push(LotLane {
            lane,
            building: ll.building,
            lot: ll.lot,
            curve: ll.curve,
            exit: false,
            join_node: far,
            join_off: far_off,
            join_node2: NONE,
            join_off2: 0.0,
            flipped: false,
            cross: ci,
        });
        // The zones: its own lane where it leaves it, and every lane of the near direction.
        let cl_off = n.crossed.len() as u32;
        let near = ll.join_node;
        let mut crossed_lanes = [NONE; 5];
        crossed_lanes[0] = lf;
        for k in 0..n.node_lanes[near as usize].min(4) {
            crossed_lanes[1 + k as usize] = n.lane_of(near, k);
        }
        let c_len = n.lanes[lane as usize].length;
        for &kl in crossed_lanes.iter().filter(|&&x| x != NONE) {
            let k_len = n.lanes[kl as usize].length;
            // On the crossing: where its centre line is within `w` of the lane's.
            let (mut c_in, mut c_out) = (f32::INFINITY, f32::NEG_INFINITY);
            let (mut k_lo, mut k_hi) = (f32::INFINITY, f32::NEG_INFINITY);
            let step = 0.25f32;
            let mut s = 0.0f32;
            while s <= c_len + 1e-3 {
                let (q, _) = n.point_at(lane, s);
                let sk = n.nearest_s(kl, q);
                let (qk, _) = n.point_at(kl, sk);
                if dist_xy(q, qk) < w {
                    c_in = c_in.min(s);
                    c_out = c_out.max(s);
                    k_lo = k_lo.min(sk);
                    k_hi = k_hi.max(sk);
                }
                s += step;
            }
            if !c_in.is_finite() {
                continue;
            }
            // On the lane: where its centre line is within `w` of the crossing's.
            let (mut l_in, mut l_out) = (f32::INFINITY, f32::NEG_INFINITY);
            let mut s = (k_lo - 2.0 * w - 10.0).max(0.0);
            let s_end = (k_hi + 2.0 * w + 10.0).min(k_len);
            while s <= s_end + 1e-3 {
                let (q, _) = n.point_at(kl, s);
                let sc = n.nearest_s(lane, q);
                let (qc, _) = n.point_at(lane, sc);
                if dist_xy(q, qc) < w {
                    l_in = l_in.min(s);
                    l_out = l_out.max(s);
                }
                s += step;
            }
            if !l_in.is_finite() {
                continue;
            }
            // A near lane's zone at its very start: the curve reaches into the junction.
            if kl != lf && l_in <= 0.0 {
                n.pts.truncate(undo.0);
                n.pts_s.truncate(undo.0);
                n.lanes.truncate(undo.1);
                n.lot_lanes.truncate(undo.2);
                n.crossed.truncate(undo.3);
                return Err(5);
            }
            n.crossed.push(CrossedLane {
                crossing: ci,
                lane: kl,
                lane_in: l_in,
                lane_out: l_out,
                cross_in: c_in,
                cross_out: c_out,
            });
        }
        n.crossings.push(Crossing {
            lane,
            entry: e,
            far_node: far,
            far_off,
            cl_off,
            cl_len: n.crossed.len() as u32 - cl_off,
        });
        Ok(ci)
    }

    /// CONTRACT 14: the lot lanes (each car connector's exit and entry curve within the snap
    /// radius), the buildings' exits, the seat groups' entries. A building with no usable exit
    /// keeps its kerb; a seat group of a building with no usable entry keeps its kerb.
    fn build_lots(
        &mut self,
        net: &Network,
        p: &NetParams,
        seg_index: &HashMap<u32, usize>,
        curb: &dyn Fn(&Net, &traffic_contract::CurbAccess) -> (u32, f32),
    ) {
        let n = self;
        n.building_id_of = net.buildings.iter().map(|b| b.id.0).collect();
        n.group_entry = vec![NONE; net.seat_groups.len()];
        n.lot_curve_base = Vec::with_capacity(net.lots.len() + 1);
        let mut base = 0u32;
        for l in &net.lots {
            n.lot_curve_base.push(base);
            base += l.curves.len() as u32;
        }
        n.lot_curve_base.push(base);
        n.lot_list_lane = vec![NONE; 2 * base as usize];
        let mut exits_of: Vec<Vec<u32>> = vec![Vec::new(); net.buildings.len()];
        let mut entries_of: Vec<Vec<u32>> = vec![Vec::new(); net.buildings.len()];
        let first_lot_lane = n.lanes.len();
        // Node adjacency by the movements, forward and backward (the dead-end test).
        let nn = n.node_lanes.len();
        let (mut fwd, mut rev) = (vec![Vec::new(); nn], vec![Vec::new(); nn]);
        if p.lots && p.lot_dead_end_flip {
            for m in &n.movements {
                let a = n.lanes[m.from_lane as usize].node;
                let b = n.lanes[m.to_lane as usize].node;
                if a != NONE && b != NONE {
                    fwd[a as usize].push(b);
                    rev[b as usize].push(a);
                }
            }
        }
        let mut reach_cache: HashMap<(u32, bool), usize> = HashMap::new();
        let mut reach = |node: u32, forward: bool| -> usize {
            if node == NONE {
                return 0;
            }
            *reach_cache.entry((node, forward)).or_insert_with(|| {
                let adj = if forward { &fwd } else { &rev };
                let mut seen = vec![false; nn];
                let mut stack = vec![node];
                seen[node as usize] = true;
                let mut k = 0;
                while let Some(x) = stack.pop() {
                    k += 1;
                    for &y in &adj[x as usize] {
                        if !seen[y as usize] {
                            seen[y as usize] = true;
                            stack.push(y);
                        }
                    }
                }
                k
            })
        };
        if p.lots {
            for (bi, b) in net.buildings.iter().enumerate() {
                let Some(li) = b.lot else { continue };
                let Some(lot) = net.lots.get(li as usize) else {
                    continue;
                };
                for c in &lot.connectors {
                    if !c.serves_cars {
                        continue;
                    }
                    for exit in [true, false] {
                        let (ci, rp) = if exit {
                            (c.exit_curve, c.exit_road)
                        } else {
                            (c.entry_curve, c.entry_road)
                        };
                        let Some(cv) = lot.curves.get(ci as usize) else {
                            continue;
                        };
                        let list = 2 * (n.lot_curve_base[li as usize] + ci as u32) as usize
                            + exit as usize;
                        let have = n.lot_list_lane[list];
                        if have != NONE {
                            // Two connectors share the curve: one lane.
                            let idx = n.lanes[have as usize].lot;
                            let to = if exit {
                                &mut exits_of[bi]
                            } else {
                                &mut entries_of[bi]
                            };
                            if !to.contains(&idx) {
                                to.push(idx);
                            }
                            continue;
                        }
                        let Some(&si) = seg_index.get(&rp.segment.0) else {
                            continue;
                        };
                        let seg = &net.segments[si];
                        let (rpos, rder) = bezier(&seg.curve, rp.param.clamp(0.0, 1.0));
                        let (p0, p3) = (v3(cv.curve.points[0]), v3(cv.curve.points[3]));
                        let d2 = |a: [f32; 3]| {
                            let (dx, dy) = (a[0] - rpos[0], a[1] - rpos[1]);
                            (dx * dx + dy * dy).sqrt()
                        };
                        // The end nearer the road meets it.
                        let (road_at_t1, q, d) = if d2(p3) <= d2(p0) {
                            (true, p3, d2(p3))
                        } else {
                            (false, p0, d2(p0))
                        };
                        if d > p.lot_snap_m {
                            continue;
                        }
                        // The side: left of a->b joins b_to_a (its right-hand side), right
                        // of it a_to_b.
                        let cross = rder[0] * (q[1] - rpos[1]) - rder[1] * (q[0] - rpos[0]);
                        let (dir, other) = if cross > 0.0 {
                            (Direction::BToA, Direction::AToB)
                        } else {
                            (Direction::AToB, Direction::BToA)
                        };
                        let at = |n: &Net, direction| {
                            curb(
                                n,
                                &traffic_contract::CurbAccess {
                                    segment: rp.segment,
                                    direction,
                                    param: rp.param,
                                },
                            )
                        };
                        let (mut node, mut off) = at(n, dir);
                        let mut near = dir;
                        if p.lot_dead_end_flip {
                            let (n2, o2) = at(n, other);
                            if n2 != NONE && 2 * reach(node, exit) < reach(n2, exit) {
                                (node, off) = (n2, o2);
                                near = other;
                            }
                        }
                        // CONTRACT 22.11: the same point across the road, on the other
                        // direction's innermost lane.
                        let (join_node2, join_off2) = {
                            let far = if near == dir { other } else { dir };
                            let (n2, o2) = at(n, far);
                            if n2 == NONE {
                                (NONE, 0.0)
                            } else {
                                let lanes = n.node_lanes[n2 as usize];
                                let outer = n.lanes[n.lane_of(n2, lanes - 1) as usize].length;
                                let inner = n.lanes[n.lane_of(n2, 0) as usize].length;
                                (n2, (o2 / outer.max(1e-3) * inner).clamp(0.0, inner))
                            }
                        };
                        if node == NONE {
                            continue;
                        }
                        let kerb = n.lane_of(node, n.node_lanes[node as usize] - 1);
                        if n.lanes[kerb as usize].length < p.lot_min_lane_m {
                            continue;
                        }
                        // Driven from the lot to the road (exit) or from the road in (entry).
                        let toward_t1 = exit == road_at_t1;
                        let shared = c.entry_curve == c.exit_curve;
                        let sub = p.lot_subdivisions.max(1);
                        let side = if shared { p.lot_lane_offset_m } else { 0.0 };
                        let pts = (0..=sub).map(|k| {
                            let f = k as f32 / sub as f32;
                            let t = if toward_t1 { f } else { 1.0 - f };
                            let (pos, der) = bezier(&cv.curve, t);
                            let sign = if toward_t1 { 1.0 } else { -1.0 };
                            let (dx, dy) = (der[0] * sign, der[1] * sign);
                            let l = (dx * dx + dy * dy).sqrt().max(1e-9);
                            [pos[0] + dy / l * side, pos[1] - dx / l * side, pos[2]]
                        });
                        let (off_pts, len_pts, length) = n.push_polyline(pts);
                        let r = off_pts as usize..(off_pts + len_pts) as usize;
                        let cap = curve_cap(&n.pts[r.clone()], &n.pts_s[r], p.lateral_accel)
                            .min(p.lot_speed_m_s);
                        let lane = n.lanes.len() as u32;
                        let idx = n.lot_lanes.len() as u32;
                        n.lanes.push(Lane {
                            length: length.max(0.5),
                            node: NONE,
                            lane_no: 0,
                            movement: NONE,
                            junction: NONE,
                            pt_off: off_pts,
                            pt_len: len_pts,
                            v_cap: cap,
                            lot: idx,
                        });
                        n.lot_list_lane[list] = lane;
                        n.lot_lists_any = true;
                        n.lot_lanes.push(LotLane {
                            lane,
                            building: bi as u32,
                            lot: li,
                            curve: ci,
                            exit,
                            join_node: node,
                            join_off: off,
                            join_node2,
                            join_off2,
                            flipped: near != dir,
                            cross: NONE,
                        });
                        if exit {
                            exits_of[bi].push(idx);
                        } else {
                            entries_of[bi].push(idx);
                        }
                    }
                }
            }
        }
        for _ in first_lot_lane..n.lanes.len() {
            n.lane_mov_off.push(n.lane_movs.len() as u32);
        }
        n.bld_exit_off = Vec::with_capacity(net.buildings.len() + 1);
        n.bld_exit_off.push(0);
        for (bi, ex) in exits_of.iter().enumerate() {
            n.bld_exits.extend_from_slice(ex);
            n.bld_exit_off.push(n.bld_exits.len() as u32);
            // Waiting trips plan from the first exit's join point.
            if let Some(&e) = ex.first() {
                let ll = n.lot_lanes[e as usize];
                n.building_node[bi] = ll.join_node;
                n.building_offset[bi] = ll.join_off;
                n.building_node2[bi] = ll.join_node2;
                n.building_offset2[bi] = ll.join_off2;
            }
        }
        // A seat group of a building with entries arrives by the entry whose join point is
        // nearest its own kerb point (same node first).
        let bidx: HashMap<u32, usize> = net
            .buildings
            .iter()
            .enumerate()
            .map(|(i, b)| (b.id.0, i))
            .collect();
        for (gi, g) in net.seat_groups.iter().enumerate() {
            let Some(&bi) = bidx.get(&g.building.0) else {
                continue;
            };
            let (gn, go) = (n.group_node[gi], n.group_offset[gi]);
            let best = entries_of[bi].iter().copied().min_by(|&a, &b| {
                let (la, lb) = (n.lot_lanes[a as usize], n.lot_lanes[b as usize]);
                let ka = (la.join_node != gn, (la.join_off - go).abs());
                let kb = (lb.join_node != gn, (lb.join_off - go).abs());
                ka.0.cmp(&kb.0).then(ka.1.total_cmp(&kb.1)).then(a.cmp(&b))
            });
            if let Some(e) = best {
                let ll = n.lot_lanes[e as usize];
                n.group_entry[gi] = e;
                n.group_node[gi] = ll.join_node;
                n.group_offset[gi] = ll.join_off;
                // Its lot's entry decides the side (CONTRACT 15.5 is for a stop at the kerb).
                if let Some(x) = n.group_node2.get_mut(gi) {
                    *x = NONE;
                }
            }
        }
    }
}

#[cfg(test)]
#[allow(clippy::disallowed_methods)]
mod seam_cap_tests {
    use super::*;

    /// Two one-lane roads over one seam connector 5 cm long, `deg` apart.
    fn net(deg: f32) -> Net {
        let (s, c) = deg.to_radians().sin_cos();
        let mut n = Net::default();
        let mut lane = |pts: &[[f32; 3]], movement: u32| {
            let off = n.pts.len() as u32;
            let mut s = 0.0;
            for (k, p) in pts.iter().enumerate() {
                if k > 0 {
                    s += (p[0] - pts[k - 1][0]).hypot(p[1] - pts[k - 1][1]);
                }
                n.pts.push(*p);
                n.pts_s.push(s);
            }
            n.lanes.push(Lane {
                length: s,
                node: if movement == NONE { 0 } else { NONE },
                lane_no: 0,
                movement,
                junction: NONE,
                pt_off: off,
                pt_len: pts.len() as u32,
                v_cap: 0.5,
                lot: NONE,
            });
        };
        lane(&[[0.0, 0.0, 0.0], [50.0, 0.0, 0.0]], NONE);
        lane(
            &[[50.05, 0.0, 0.0], [50.05 + 50.0 * c, 50.0 * s, 0.0]],
            NONE,
        );
        // Rounding turns the connector back on itself.
        lane(
            &[
                [50.0, 0.0, 0.0],
                [50.03, 0.02, 0.0],
                [50.02, 0.0, 0.0],
                [50.05, 0.0, 0.0],
            ],
            0,
        );
        n.movements.push(Movement {
            junction: 0,
            turn: 0,
            from_lane: 0,
            to_lane: 1,
            lane: 2,
            edge: 0,
            kind: TurnKind::Straight,
            conf_off: 0,
            conf_len: 0,
        });
        n.mov_seam = vec![true];
        n
    }

    #[test]
    fn caps_survive_a_second_set_curve_caps() {
        let p = NetParams::default();
        for (deg, capped) in [
            (0.0, false),
            (29.0, false),
            (-29.0, false),
            (31.0, true),
            (90.0, true),
        ] {
            let mut n = net(deg);
            for _ in 0..2 {
                n.set_curve_caps(1.5, &p);
                assert_eq!(n.lanes[2].v_cap.is_finite(), capped, "{deg}");
                assert_eq!(n.lanes[0].v_cap, 0.5, "a road lane is not touched");
            }
        }
        // Not a seam: the bend of its own points.
        let mut n = net(0.0);
        n.mov_seam = vec![false];
        n.set_curve_caps(1.5, &p);
        assert!(n.lanes[2].v_cap <= 1.0);
    }
}
