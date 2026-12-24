//! The overlap check and the list checks, run on what the step leaves after every frame.
//!
//! - No two vehicles overlap on a lane (same segment, direction and lane), in a box (same
//!   turning curve: along it; different curves: their bodies' centre lines come closer than
//!   `width_m`), or on a lot curve (one list per curve and direction: along it, as a lane).
//! - Section 14: no vehicle stands on a lot curve longer than `lot_stand_s` without a break.
//! - `CONTRACT.md` 11.9: two turns that leave one lane share one path up to the point where
//!   their curves are `width_m` apart (computed per pair at each rebuild, see
//!   [`Checker::divergence`]). On that shared part only the spacing along the path counts:
//!   two bodies overlap there when their stretches of the path overlap (bumper to bumper is
//!   fine, side by side is not). Past it, the parts of the bodies beyond the divergence are
//!   checked by their centre lines as for any two curves.
//! - No vehicle stands in a box it cannot leave: standing (speed below `standing_m_s`) on a
//!   turning curve whose exit lane has less free room at its start than the vehicle's length.
//! - Lists: front first, alive entries name live vehicles whose place is that list's, every
//!   live vehicle with a place is in its list once.
//!
//! A body runs from `offset_m - length` to `offset_m` along its curve (the place names the
//! front). In a box, the part of a body still on the approach lane is not checked against
//! the box (nor the part of a body on the exit lane still in the box).

use crate::driver::{Frame, Observer};
use crate::tcgeom::{self, CurveTable};
use std::collections::HashMap;
use traffic_contract as tc;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Kind {
    LaneOverlap = 0,
    BoxOverlap,
    LotOverlap,
    StuckInBox,
    ListOrder,
    ListPlace,
    ListMissing,
    DeadSlot,
    LotStand,
    /// CONTRACT 22.14: a vehicle on a crossing lane touches another vehicle's body.
    CrossOverlap,
    /// CONTRACT 27.13 (c): a road vehicle's front further along its lane than the lane is
    /// long (by the step's own lengths, [`Checker::set_lane_lengths`]; not checked without).
    PastLaneEnd,
}

pub const N_KINDS: usize = 11;

pub const KINDS: [&str; N_KINDS] = [
    "lane overlap",
    "box overlap",
    "lot overlap",
    "standing in a box it cannot leave",
    "list not front first",
    "list entry with another place",
    "live vehicle missing from its list",
    "list names a free or unknown slot",
    "standing on a lot curve beyond the limit",
    "crossing overlap",
    "past_lane_end",
];

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Violation {
    pub kind: Kind,
    pub frame: u64,
    pub now: tc::SimTime,
    pub trips: (u32, u32),
    /// Overlap in metres, or the missing room, or 0.
    pub amount: f32,
}

#[derive(Clone, Debug)]
pub struct CheckParams {
    /// Two bodies on different curves overlap when their centre lines come closer than this.
    pub width_m: f32,
    pub standing_m_s: f32,
    /// Overlaps up to this are float noise.
    pub tolerance_m: f32,
    /// A vehicle standing on a lot curve longer than this without a break is flagged once,
    /// seconds (section 14: nothing stands for ever on a lot curve).
    pub lot_stand_s: f64,
    /// CONTRACT 27.13 (c): check `PastLaneEnd` against the lane lengths the core computes
    /// (`Checker::computed_lane_lengths`; another step measures its lanes otherwise: off).
    pub lane_ends: bool,
}

impl Default for CheckParams {
    fn default() -> Self {
        CheckParams {
            width_m: 1.8,
            standing_m_s: 0.05,
            tolerance_m: 0.01,
            lot_stand_s: 3600.0,
            lane_ends: false,
        }
    }
}

pub struct Checker {
    pub p: CheckParams,
    pub counts: [u64; N_KINDS],
    pub examples: Vec<Violation>,
    box_examples: Vec<Violation>,
    /// 27.13 (c): the first examples of `PastLaneEnd` (the shared list fills with others).
    pub past_end_examples: Vec<Violation>,
    /// Per segment list (`segment * 2 + direction`), per lane: its length as the step uses
    /// it. Empty: `PastLaneEnd` is not checked.
    lane_len: Vec<[f32; MAX_LANES]>,
    /// The lengths came from `set_lane_lengths` (a rebuild keeps them).
    lengths_given: bool,
    pub frames: u64,
    turn_tables: Vec<Vec<CurveTable>>,
    lot_tables: Vec<Vec<CurveTable>>,
    /// Per lot: the number of curves of the lots before it (`tc::lot_list_index`).
    lot_base: Vec<usize>,
    /// Per slot: (trip, standing on a lot curve since, flagged), `since` NaN when not.
    lot_stand: Vec<(u32, f64, bool)>,
    seg_index: HashMap<u32, u32>,
    seen: Vec<u32>,
    scratch: Vec<(u32, u32, f32)>,
    /// (junction, lower turn, higher turn) of two turns leaving one lane: where each curve
    /// leaves the shared path (metres along it).
    diverge: HashMap<(u32, u32, u32), (f32, f32)>,
    /// The first crossing overlaps, described (diagnostics).
    pub cross_examples: Vec<String>,
}

const MAX_EXAMPLES: usize = 64;
/// Sampling of a curve when finding where two turns from one lane part (then bisected).
const DIVERGE_STEP_M: f32 = 1.0;
/// Added to the width when finding where two curves part: the bodies' five-point centre
/// lines cut corners by up to a few centimetres.
const DIVERGE_MARGIN_M: f32 = 0.05;

/// A body's centre line, rear to front.
type Body = [[f32; 2]; 5];
pub const MAX_LANES: usize = 8;

impl Default for Checker {
    fn default() -> Self {
        Self::new(CheckParams::default())
    }
}

impl Checker {
    pub fn new(p: CheckParams) -> Self {
        Checker {
            p,
            counts: [0; N_KINDS],
            examples: Vec::with_capacity(MAX_EXAMPLES),
            box_examples: Vec::new(),
            past_end_examples: Vec::new(),
            lane_len: Vec::new(),
            lengths_given: false,
            frames: 0,
            turn_tables: Vec::new(),
            lot_tables: Vec::new(),
            lot_base: Vec::new(),
            lot_stand: Vec::new(),
            seg_index: HashMap::new(),
            seen: Vec::new(),
            scratch: Vec::new(),
            diverge: HashMap::new(),
            cross_examples: Vec::new(),
        }
    }

    pub fn total(&self) -> u64 {
        self.counts.iter().sum()
    }

    pub fn overlaps(&self) -> u64 {
        self.counts[Kind::LaneOverlap as usize]
            + self.counts[Kind::BoxOverlap as usize]
            + self.counts[Kind::LotOverlap as usize]
            + self.counts[Kind::CrossOverlap as usize]
    }

    /// CONTRACT 27.13 (c) with 12.10: the host's lane lengths, where it gives them, in place
    /// of the computed ones (`computed_lane_lengths`; a lane not listed keeps its computed
    /// length), for `Kind::PastLaneEnd` (a front further along its lane than the lane is
    /// long, beyond `tolerance_m`). A rebuild keeps them.
    pub fn set_lane_lengths(&mut self, n: &tc::Network, l: &tc::embedded::LaneLengths) {
        self.lane_len = Self::computed_lane_lengths(n);
        self.lengths_given = true;
        for r in &l.roads {
            let i = r.segment as usize * 2 + r.direction.index();
            if i < self.lane_len.len() && (r.lane as usize) < MAX_LANES {
                self.lane_len[i][r.lane as usize] = r.length_m;
            }
        }
        self.past_end_examples.reserve(MAX_EXAMPLES);
    }

    /// The road lanes' lengths as the step computes them in the full mode (its lane `k` of a
    /// direction, lanes sorted by number, `first_lane_offset_m + lane_width_m * (k + 0.5)` to
    /// the right of the centre line, from its start to its stop param, 16 straight pieces in
    /// three dimensions, at least 0.5 m), by the same arithmetic, so the lengths are equal to
    /// the bit (`m3_lots` compares them with the core's at the end of a run).
    pub fn computed_lane_lengths(n: &tc::Network) -> Vec<[f32; MAX_LANES]> {
        const SUB: usize = 16;
        let mut out = vec![[f32::INFINITY; MAX_LANES]; n.segments.len() * 2];
        for (si, seg) in n.segments.iter().enumerate() {
            let rt = n.road_types.iter().find(|r| r.id == seg.road_type);
            let (width, first) = rt.map_or((3.5, 0.0), |r| (r.lane_width_m, r.first_lane_offset_m));
            for dir in [tc::Direction::AToB, tc::Direction::BToA] {
                let mut sorted = tcgeom::lanes(seg, dir).to_vec();
                sorted.sort_by_key(|l| l.lane);
                sorted.truncate(4);
                let p = seg.curve.points.map(|v| [v.x, v.y, v.z]);
                let sign = if dir == tc::Direction::AToB {
                    1.0
                } else {
                    -1.0
                };
                for (k, ls) in sorted.iter().enumerate() {
                    let offset = first + width * (k as f32 + 0.5);
                    let (t0, t1) = (ls.start_param, ls.stop_param);
                    let mut s = 0.0f32;
                    let mut last: Option<[f32; 3]> = None;
                    for i in 0..=SUB {
                        let t = t0 + (t1 - t0) * i as f32 / SUB as f32;
                        let u = 1.0 - t;
                        let mut pos = [0.0f32; 3];
                        let mut der = [0.0f32; 3];
                        for c in 0..3 {
                            pos[c] = u * u * u * p[0][c]
                                + 3.0 * u * u * t * p[1][c]
                                + 3.0 * u * t * t * p[2][c]
                                + t * t * t * p[3][c];
                            der[c] = 3.0 * u * u * (p[1][c] - p[0][c])
                                + 6.0 * u * t * (p[2][c] - p[1][c])
                                + 3.0 * t * t * (p[3][c] - p[2][c]);
                        }
                        let (dx, dy) = (der[0] * sign, der[1] * sign);
                        let l = (dx * dx + dy * dy).sqrt().max(1e-9);
                        let q = [pos[0] + dy / l * offset, pos[1] - dx / l * offset, pos[2]];
                        if let Some(r) = last {
                            let d = [q[0] - r[0], q[1] - r[1], q[2] - r[2]];
                            s += (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
                        }
                        last = Some(q);
                    }
                    if k < MAX_LANES {
                        out[si * 2 + dir.index()][k] = s.max(0.5);
                    }
                }
            }
        }
        out
    }

    /// The lengths `PastLaneEnd` is checked against: per segment list, per lane.
    pub fn lane_lengths(&self) -> &[[f32; MAX_LANES]] {
        &self.lane_len
    }

    /// Whether `PastLaneEnd` is checked (the lengths were given).
    pub fn checks_lane_ends(&self) -> bool {
        !self.lane_len.is_empty()
    }

    /// The box overlaps flagged, up to 256 (diagnostics).
    pub fn box_examples(&self) -> &[Violation] {
        &self.box_examples
    }

    fn flag(&mut self, kind: Kind, f: &Frame, trips: (u32, u32), amount: f32) {
        self.counts[kind as usize] += 1;
        if kind == Kind::BoxOverlap && self.box_examples.len() < 256 {
            self.box_examples.push(Violation {
                kind,
                frame: f.index,
                now: f.now,
                trips,
                amount,
            });
        }
        if kind == Kind::PastLaneEnd && self.past_end_examples.len() < MAX_EXAMPLES {
            self.past_end_examples.push(Violation {
                kind,
                frame: f.index,
                now: f.now,
                trips,
                amount,
            });
        }
        if self.examples.len() < MAX_EXAMPLES {
            self.examples.push(Violation {
                kind,
                frame: f.index,
                now: f.now,
                trips,
                amount,
            });
        }
    }

    /// The centre line of a body between `rear` and `front` (metres along its curve, clamped
    /// to the curve): five points.
    fn body(c: &tc::Curve, table: &CurveTable, front: f32, rear: f32) -> Body {
        let front = front.min(table.length()).max(0.0);
        let rear = rear.max(0.0).min(front);
        [0.0f32, 0.25, 0.5, 0.75, 1.0]
            .map(|k| tcgeom::bez(c, table.param_at(rear + k * (front - rear))))
    }

    fn bodies_touch(a: &Body, b: &Body, width: f32) -> bool {
        for i in 0..a.len() - 1 {
            for j in 0..b.len() - 1 {
                if tcgeom::seg_seg_dist(a[i], a[i + 1], b[j], b[j + 1]) < width {
                    return true;
                }
            }
        }
        false
    }

    fn length_of(f: &Frame, out: &tc::StepOutput, slot: u32) -> f32 {
        let v = &out.vehicles[slot as usize];
        if v.length_m > 0.0 {
            return v.length_m;
        }
        f.script
            .trips
            .get(v.trip.0 as usize)
            .map_or(0.0, |t| t.vehicle.length_m)
    }

    /// `CONTRACT.md` 11.9: for two turns of junction `junction` that leave one lane, the
    /// metres along each where its curve is `width_m` from the other; `None` for turns that
    /// do not leave one lane.
    pub fn divergence(&self, junction: u32, a: u32, b: u32) -> Option<(f32, f32)> {
        if a < b {
            self.diverge.get(&(junction, a, b)).copied()
        } else {
            self.diverge
                .get(&(junction, b, a))
                .map(|&(db, da)| (da, db))
        }
    }

    /// Where curve `a` first lies `width` from curve `b` (metres along `a`), or its length.
    fn leaves(a: &tc::Curve, ta: &CurveTable, b: &[[f32; 2]], width: f32) -> f32 {
        let dist = |m: f32| {
            let p = tcgeom::bez(a, ta.param_at(m));
            b.windows(2)
                .map(|w| tcgeom::seg_seg_dist(p, p, w[0], w[1]))
                .fold(f32::INFINITY, f32::min)
        };
        let len = ta.length();
        let n = (len / DIVERGE_STEP_M).ceil().max(1.0) as usize;
        let mut lo = 0.0;
        for k in 1..=n {
            let m = (k as f32 * DIVERGE_STEP_M).min(len);
            if dist(m) >= width {
                // Bisect between the last sample inside and this one.
                let mut hi = m;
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
            lo = m;
        }
        len
    }

    fn polyline(c: &tc::Curve, t: &CurveTable) -> Vec<[f32; 2]> {
        let n = (t.length() / DIVERGE_STEP_M).ceil().max(1.0) as usize;
        (0..=n)
            .map(|k| tcgeom::bez(c, t.param_at(t.length() * k as f32 / n as f32)))
            .collect()
    }

    fn build_divergence(&mut self, n: &tc::Network) {
        self.diverge.clear();
        let width = self.p.width_m + DIVERGE_MARGIN_M;
        for (ji, j) in n.junctions.iter().enumerate() {
            let tables = &self.turn_tables[ji];
            let lines: Vec<Vec<[f32; 2]>> = j
                .turns
                .iter()
                .zip(tables)
                .map(|(t, tt)| Self::polyline(&t.curve, tt))
                .collect();
            for (a, ta) in j.turns.iter().enumerate() {
                for (b, tb) in j.turns.iter().enumerate().skip(a + 1) {
                    if (ta.from_segment, ta.from_direction, ta.from_lane)
                        != (tb.from_segment, tb.from_direction, tb.from_lane)
                    {
                        continue;
                    }
                    let da = Self::leaves(&ta.curve, &tables[a], &lines[b], width);
                    let db = Self::leaves(&tb.curve, &tables[b], &lines[a], width);
                    self.diverge
                        .insert((ji as u32, a as u32, b as u32), (da, db));
                }
            }
        }
    }

    fn check_lists(&mut self, f: &Frame, out: &tc::StepOutput) {
        // Segment lists: per lane, front first, no overlap.
        self.seen.clear();
        self.seen.resize(out.vehicles.len(), 0);
        for i in 0..out.segment_lists.len() {
            let mut last: [Option<(f32, u32)>; MAX_LANES] = [None; MAX_LANES];
            let mut prev_front = f32::INFINITY;
            for e in out.segment_lists.list(i) {
                let Some(v) = out.vehicles.get(e.slot.0 as usize) else {
                    self.flag(Kind::DeadSlot, f, (u32::MAX, u32::MAX), 0.0);
                    continue;
                };
                if !e.alive {
                    continue;
                }
                if v.state == tc::VehicleState::Free {
                    self.flag(Kind::DeadSlot, f, (v.trip.0, v.trip.0), 0.0);
                    continue;
                }
                self.seen[e.slot.0 as usize] += 1;
                let tc::Place::Road {
                    segment,
                    direction,
                    lane,
                    offset_m,
                } = v.place
                else {
                    self.flag(Kind::ListPlace, f, (v.trip.0, v.trip.0), 0.0);
                    continue;
                };
                if segment as usize * 2 + direction.index() != i {
                    self.flag(Kind::ListPlace, f, (v.trip.0, v.trip.0), 0.0);
                    continue;
                }
                if offset_m > prev_front + self.p.tolerance_m {
                    self.flag(
                        Kind::ListOrder,
                        f,
                        (v.trip.0, v.trip.0),
                        offset_m - prev_front,
                    );
                }
                prev_front = offset_m;
                let len = Self::length_of(f, out, e.slot.0);
                let l = (lane as usize).min(MAX_LANES - 1);
                if let Some(ll) = self.lane_len.get(i) {
                    if offset_m > ll[l] + self.p.tolerance_m {
                        self.flag(
                            Kind::PastLaneEnd,
                            f,
                            (v.trip.0, segment * 2 + direction.index() as u32),
                            offset_m - ll[l],
                        );
                    }
                }
                if let Some((rear, trip)) = last[l] {
                    if offset_m > rear + self.p.tolerance_m {
                        self.flag(Kind::LaneOverlap, f, (trip, v.trip.0), offset_m - rear);
                    }
                }
                // Keep the hindmost rear: an overlap further back is still found.
                let rear = offset_m - len;
                last[l] = Some(match last[l] {
                    Some((r, t)) if r < rear => (r, t),
                    _ => (rear, v.trip.0),
                });
            }
        }
        // Box and lot lists: count membership here, check geometry below.
        for lists in [&out.box_lists, &out.lot_lists] {
            for i in 0..lists.len() {
                for e in lists.list(i) {
                    if e.alive {
                        match out.vehicles.get(e.slot.0 as usize) {
                            Some(v) if v.state != tc::VehicleState::Free => {
                                self.seen[e.slot.0 as usize] += 1
                            }
                            _ => self.flag(Kind::DeadSlot, f, (u32::MAX, u32::MAX), 0.0),
                        }
                    }
                }
            }
        }
        for (slot, v) in out.vehicles.iter().enumerate() {
            // A vehicle on a crossing lane (CONTRACT 22.14) is in no list.
            let placed = !matches!(v.place, tc::Place::Nowhere | tc::Place::Crossing { .. });
            let live = matches!(
                v.state,
                tc::VehicleState::OnRoad | tc::VehicleState::InBox | tc::VehicleState::InLot
            );
            if live && placed && self.seen[slot] != 1 {
                self.flag(Kind::ListMissing, f, (v.trip.0, self.seen[slot]), 0.0);
            }
        }
    }

    /// Section 14.5: each lot list holds one curve driven in one direction: along it, as a
    /// lane. Then the vehicles standing on lot curves.
    fn check_lots(&mut self, f: &Frame, out: &tc::StepOutput) {
        let lists = out.lot_lists;
        for i in 0..lists.len() {
            self.scratch.clear();
            for e in lists.list(i) {
                if !e.alive {
                    continue;
                }
                let Some(v) = out.vehicles.get(e.slot.0 as usize) else {
                    continue;
                };
                match v.place {
                    tc::Place::Lot {
                        lot,
                        curve,
                        leaving,
                        offset_m,
                    } if self
                        .lot_base
                        .get(lot as usize)
                        .is_some_and(|&b| 2 * (b + curve as usize) + leaving as usize == i) =>
                    {
                        self.scratch.push((e.slot.0, curve as u32, offset_m))
                    }
                    _ => self.flag(Kind::ListPlace, f, (v.trip.0, v.trip.0), 0.0),
                }
            }
            for a in 0..self.scratch.len() {
                let (sa, _, oa) = self.scratch[a];
                let la = Self::length_of(f, out, sa);
                for b in a + 1..self.scratch.len() {
                    let (sb, _, ob) = self.scratch[b];
                    let lb = Self::length_of(f, out, sb);
                    let (front, front_len, back) =
                        if oa >= ob { (oa, la, ob) } else { (ob, lb, oa) };
                    let front_rear = front - front_len;
                    if back > front_rear + self.p.tolerance_m {
                        let ta = out.vehicles[sa as usize].trip.0;
                        let tb = out.vehicles[sb as usize].trip.0;
                        self.flag(Kind::LotOverlap, f, (ta, tb), back - front_rear);
                    }
                }
            }
        }
        if self.lot_stand.len() < out.vehicles.len() {
            self.lot_stand
                .resize(out.vehicles.len(), (u32::MAX, f64::NAN, false));
        }
        let now = f.now.as_secs_f64();
        for (slot, v) in out.vehicles.iter().enumerate() {
            let standing =
                v.state == tc::VehicleState::InLot && v.speed_m_s.abs() < self.p.standing_m_s;
            let st = self.lot_stand[slot];
            if !standing {
                self.lot_stand[slot].1 = f64::NAN;
            } else if st.0 != v.trip.0 || st.1.is_nan() {
                self.lot_stand[slot] = (v.trip.0, now, false);
            } else if !st.2 && now - st.1 > self.p.lot_stand_s {
                self.lot_stand[slot].2 = true;
                self.flag(Kind::LotStand, f, (v.trip.0, v.trip.0), (now - st.1) as f32);
            }
        }
    }

    fn check_curves(&mut self, f: &Frame, out: &tc::StepOutput, boxes: bool) {
        let lists = if boxes { out.box_lists } else { out.lot_lists };
        for i in 0..lists.len() {
            // (slot, curve, offset) of the alive vehicles in this box or lot.
            self.scratch.clear();
            for e in lists.list(i) {
                if !e.alive {
                    continue;
                }
                let Some(v) = out.vehicles.get(e.slot.0 as usize) else {
                    continue;
                };
                match (boxes, v.place) {
                    (
                        true,
                        tc::Place::Box {
                            junction,
                            turn,
                            offset_m,
                        },
                    ) if junction as usize == i => self.scratch.push((e.slot.0, turn, offset_m)),
                    (
                        false,
                        tc::Place::Lot {
                            lot,
                            curve,
                            offset_m,
                            ..
                        },
                    ) if lot as usize == i => self.scratch.push((e.slot.0, curve as u32, offset_m)),
                    _ => self.flag(Kind::ListPlace, f, (v.trip.0, v.trip.0), 0.0),
                }
            }
            let kind = if boxes {
                Kind::BoxOverlap
            } else {
                Kind::LotOverlap
            };
            for a in 0..self.scratch.len() {
                let (sa, ca, oa) = self.scratch[a];
                let la = Self::length_of(f, out, sa);
                let (curve_a, table_a) = if boxes {
                    (
                        &f.network.junctions[i].turns[ca as usize].curve,
                        self.turn_tables[i][ca as usize],
                    )
                } else {
                    (
                        &f.network.lots[i].curves[ca as usize].curve,
                        self.lot_tables[i][ca as usize],
                    )
                };
                let body_a = Self::body(curve_a, &table_a, oa, oa - la);
                for b in a + 1..self.scratch.len() {
                    let (sb, cb, ob) = self.scratch[b];
                    let lb = Self::length_of(f, out, sb);
                    let hit = if ca == cb {
                        let (front, front_len, back) =
                            if oa >= ob { (oa, la, ob) } else { (ob, lb, oa) };
                        let front_rear = front - front_len;
                        (back > front_rear + self.p.tolerance_m).then_some(back - front_rear)
                    } else if let Some((da, db)) =
                        boxes.then(|| self.divergence(i as u32, ca, cb)).flatten()
                    {
                        // 11.9: along the shared path, then the parts beyond it.
                        let (ra, rb) = ((oa - la).max(0.0), (ob - lb).max(0.0));
                        let shared = oa.min(da).min(ob.min(db)) - ra.max(rb);
                        let curve_b = &f.network.junctions[i].turns[cb as usize].curve;
                        let table_b = self.turn_tables[i][cb as usize];
                        let w = self.p.width_m;
                        if ra < oa.min(da) && rb < ob.min(db) && shared > self.p.tolerance_m {
                            Some(shared)
                        } else if (oa > da
                            && Self::bodies_touch(
                                &Self::body(curve_a, &table_a, oa, ra.max(da)),
                                &Self::body(curve_b, &table_b, ob, rb),
                                w,
                            ))
                            || (ob > db
                                && Self::bodies_touch(
                                    &Self::body(curve_b, &table_b, ob, rb.max(db)),
                                    &Self::body(curve_a, &table_a, oa, ra),
                                    w,
                                ))
                        {
                            Some(0.0)
                        } else {
                            None
                        }
                    } else {
                        let (curve_b, table_b) = if boxes {
                            (
                                &f.network.junctions[i].turns[cb as usize].curve,
                                self.turn_tables[i][cb as usize],
                            )
                        } else {
                            (
                                &f.network.lots[i].curves[cb as usize].curve,
                                self.lot_tables[i][cb as usize],
                            )
                        };
                        let body_b = Self::body(curve_b, &table_b, ob, ob - lb);
                        Self::bodies_touch(&body_a, &body_b, self.p.width_m).then_some(0.0)
                    };
                    if let Some(amount) = hit {
                        let ta = out.vehicles[sa as usize].trip.0;
                        let tb = out.vehicles[sb as usize].trip.0;
                        self.flag(kind, f, (ta, tb), amount);
                    }
                }
                if boxes && out.vehicles[sa as usize].speed_m_s.abs() < self.p.standing_m_s {
                    let turn = &f.network.junctions[i].turns[ca as usize];
                    if let Some(missing) = self.exit_room_missing(f, out, turn, la) {
                        let ta = out.vehicles[sa as usize].trip.0;
                        self.flag(Kind::StuckInBox, f, (ta, ta), missing);
                    }
                }
            }
        }
    }

    /// Metres missing at the start of a turn's exit lane for a vehicle of length `len`, if any.
    fn exit_room_missing(
        &self,
        f: &Frame,
        out: &tc::StepOutput,
        turn: &tc::Turn,
        len: f32,
    ) -> Option<f32> {
        let seg = *self.seg_index.get(&turn.to_segment.0)?;
        let list = out
            .segment_lists
            .list(seg as usize * 2 + turn.to_direction.index());
        let s = &f.network.segments[seg as usize];
        let mut room = tcgeom::lane_length(s, turn.to_direction, turn.to_lane);
        for e in list.iter().filter(|e| e.alive) {
            let v = &out.vehicles[e.slot.0 as usize];
            if let tc::Place::Road { lane, offset_m, .. } = v.place {
                if lane == turn.to_lane {
                    room = room.min(offset_m - Self::length_of(f, out, e.slot.0));
                }
            }
        }
        (room < len).then_some(len - room)
    }
}

impl Observer for Checker {
    fn rebuilt(&mut self, n: &tc::Network) {
        self.turn_tables = n
            .junctions
            .iter()
            .map(|j| j.turns.iter().map(|t| CurveTable::new(&t.curve)).collect())
            .collect();
        self.lot_base = n
            .lots
            .iter()
            .scan(0usize, |acc, l| {
                let b = *acc;
                *acc += l.curves.len();
                Some(b)
            })
            .collect();
        self.lot_tables = n
            .lots
            .iter()
            .map(|l| l.curves.iter().map(|c| CurveTable::new(&c.curve)).collect())
            .collect();
        self.seg_index = n
            .segments
            .iter()
            .enumerate()
            .map(|(i, s)| (s.id.0, i as u32))
            .collect();
        if self.p.lane_ends && !self.lengths_given {
            self.lane_len = Self::computed_lane_lengths(n);
        }
        self.past_end_examples.reserve(MAX_EXAMPLES);
        self.build_divergence(n);
    }

    fn frame(&mut self, f: &Frame, out: &tc::StepOutput) {
        self.frames += 1;
        if self.seen.capacity() < out.vehicles.len() {
            self.seen.reserve(out.vehicles.len());
        }
        self.check_lists(f, out);
        self.check_curves(f, out, true);
        self.check_lots(f, out);
        self.check_crossings(f, out);
    }
}

impl Checker {
    /// The centre line of a body from its drawn pose: a straight piece from the rear to the
    /// front (the pose names the point `front_m` behind the front).
    fn pose_body(f: &Frame, out: &tc::StepOutput, slot: usize) -> [[f32; 2]; 2] {
        let v = &out.vehicles[slot];
        let len = Self::length_of(f, out, slot as u32);
        let front_m = f
            .script
            .trips
            .get(v.trip.0 as usize)
            .map_or(0.0, |t| t.vehicle.front_m);
        let (s, c) = v.pose.heading.sin_cos();
        let (x, y) = (v.pose.position.x, v.pose.position.y);
        let fr = [x + c * front_m, y + s * front_m];
        [[fr[0] - c * len, fr[1] - s * len], fr]
    }

    /// How deep two bodies overlap, metres (0 when apart): each a rectangle `width` wide from
    /// its rear to its front, by the separating axes. A crossing leaves its lane along it, so
    /// a crosser and the vehicle behind it are in line: the end-to-end gap is what counts, not
    /// the distance of their centre lines.
    fn rect_overlap(a: [[f32; 2]; 2], b: [[f32; 2]; 2], width: f32) -> f32 {
        let corners = |r: [[f32; 2]; 2]| -> [[f32; 2]; 4] {
            let (dx, dy) = (r[1][0] - r[0][0], r[1][1] - r[0][1]);
            let l = (dx * dx + dy * dy).sqrt().max(1e-6);
            let (nx, ny) = (-dy / l * width * 0.5, dx / l * width * 0.5);
            [
                [r[0][0] + nx, r[0][1] + ny],
                [r[0][0] - nx, r[0][1] - ny],
                [r[1][0] - nx, r[1][1] - ny],
                [r[1][0] + nx, r[1][1] + ny],
            ]
        };
        let (ca, cb) = (corners(a), corners(b));
        let mut depth = f32::INFINITY;
        for r in [a, b] {
            let (dx, dy) = (r[1][0] - r[0][0], r[1][1] - r[0][1]);
            let l = (dx * dx + dy * dy).sqrt().max(1e-6);
            for axis in [[dx / l, dy / l], [-dy / l, dx / l]] {
                let proj = |c: &[[f32; 2]; 4]| {
                    c.iter()
                        .fold((f32::INFINITY, f32::NEG_INFINITY), |(lo, hi), p| {
                            let x = p[0] * axis[0] + p[1] * axis[1];
                            (lo.min(x), hi.max(x))
                        })
                };
                let (pa, pb) = (proj(&ca), proj(&cb));
                let o = pa.1.min(pb.1) - pa.0.max(pb.0);
                if o <= 0.0 {
                    return 0.0;
                }
                depth = depth.min(o);
            }
        }
        depth
    }

    /// CONTRACT 22.14: a vehicle on a crossing lane against every other placed vehicle near
    /// it, by the bodies' drawn poses (as rectangles, `rect_overlap`).
    fn check_crossings(&mut self, f: &Frame, out: &tc::StepOutput) {
        let crossers: Vec<usize> = out
            .vehicles
            .iter()
            .enumerate()
            .filter(|(_, v)| {
                matches!(v.place, tc::Place::Crossing { .. }) && v.state == tc::VehicleState::InLot
            })
            .map(|(i, _)| i)
            .collect();
        for &a in &crossers {
            let ba = Self::pose_body(f, out, a);
            let pa = out.vehicles[a].pose.position;
            for (b, vb) in out.vehicles.iter().enumerate() {
                if b == a
                    || matches!(vb.place, tc::Place::Nowhere)
                    || !matches!(
                        vb.state,
                        tc::VehicleState::OnRoad
                            | tc::VehicleState::InBox
                            | tc::VehicleState::InLot
                    )
                    || (matches!(vb.place, tc::Place::Crossing { .. }) && b < a)
                {
                    continue;
                }
                let (dx, dy) = (vb.pose.position.x - pa.x, vb.pose.position.y - pa.y);
                if dx * dx + dy * dy > 400.0 {
                    continue;
                }
                // A vehicle on a lot curve is off the road: the crosser joins the entry
                // curve at its end, where the lot list's own check holds.
                if matches!(vb.place, tc::Place::Lot { .. }) {
                    continue;
                }
                let bb = Self::pose_body(f, out, b);
                let d = Self::rect_overlap(ba, bb, self.p.width_m);
                if d > self.p.tolerance_m {
                    let (ta, tb) = (out.vehicles[a].trip.0, vb.trip.0);
                    if self.cross_examples.len() < 64 {
                        let va = &out.vehicles[a];
                        self.cross_examples.push(format!(
                            "t {:.0} crosser {} {:?} v {:.2} body {:?} | other {} {:?} {:?} v {:.2} hold {:?} body {:?} | d {:.2}",
                            f.now.as_secs_f64(),
                            ta,
                            va.place,
                            va.speed_m_s,
                            ba,
                            tb,
                            vb.state,
                            vb.place,
                            vb.speed_m_s,
                            vb.hold,
                            bb,
                            d
                        ));
                    }
                    self.flag(Kind::CrossOverlap, f, (ta, tb), d);
                }
            }
        }
    }
}
