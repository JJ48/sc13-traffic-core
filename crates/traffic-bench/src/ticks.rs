//! Instruments that look at every tick boundary (`CONTRACT.md` 3.6), through the driver's
//! tick observers: crossings at signals with the light at the tick of the crossing, and
//! braking beyond a type's limit with its cause.
//!
//! **Which light a crossing is held to.** A vehicle that crosses a stop line during tick
//! `t` (on the approach at boundary `t - 1`, past the line at boundary `t`) is held to the
//! light its group showed at boundary `t - 1`: the state published before it moved, which is
//! all a vehicle can have read (the core moves its vehicles before it advances its
//! controllers, and so does the null step). The light at boundary `t` is recorded beside it.
//!
//! **A right to cross from before the change.** The step's grants are not in its output. The
//! bench stands in for them with what it can see: when a group's green ends (green at
//! boundary `t - 1`, not green at `t`), each vehicle then on one of its approach lanes is
//! marked if it could not have stopped before the line at its type's braking
//! (`v² / 2b` beyond the distance to the line). A crossing on red by a marked vehicle, before
//! the group is green again, is counted as `on red, could not have stopped`.

use crate::driver::{Frame, Observer, TickCtx};
use crate::measures::signal_view;
use crate::tcgeom;
use std::collections::HashMap;
use traffic_contract as tc;

const NONE: u32 = u32::MAX;
const NEVER: u64 = u64::MAX;
const MAX_EXAMPLES: usize = 64;
/// The step's stop line is this far before its lane's end (its `line_margin_m`): a vehicle
/// stopped there with a lane shorter than its length plus this cannot stand in it (22.6).
const STOP_LINE_M: f32 = 0.5;
/// How many roads before a signal's approach the deciding red test looks at a green's end
/// (the step holds at most four grants: the fourth junction is three roads ahead).
const UPSTREAM: usize = 3;

fn road_of(p: &tc::Place) -> u32 {
    match *p {
        tc::Place::Road {
            segment, direction, ..
        } => segment * 2 + direction.index() as u32,
        _ => NONE,
    }
}

fn length_of(script: &crate::trips::Script, trip: usize) -> f32 {
    script.trips.get(trip).map_or(0.0, |t| t.vehicle.length_m)
}

fn braking_of(script: &crate::trips::Script, trip: usize) -> f32 {
    script
        .trips
        .get(trip)
        .map_or(0.1, |t| t.vehicle.braking_m_s2.max(1e-3))
}

fn is_moving_state(s: tc::VehicleState) -> bool {
    matches!(
        s,
        tc::VehicleState::OnRoad | tc::VehicleState::InBox | tc::VehicleState::InLot
    )
}

/// The network's signal approaches and lane lengths, by road (segment index * 2 + direction).
#[derive(Default)]
struct Approaches {
    /// Per road: (signal index, group) of the signal it arrives at, or `(NONE, 0)`.
    signal: Vec<(u32, u8)>,
    /// Per signal index: its junction index.
    junction: Vec<u32>,
    /// Per signal index and group: its approach roads.
    roads: Vec<[Vec<u32>; 2]>,
    /// Per road: where its lanes' lengths start in `lane_len`.
    lane_base: Vec<u32>,
    lane_len: Vec<f32>,
    /// Per junction index and turn: the road and lane it leads onto, and its length.
    turn_to: Vec<Vec<(u32, u8, f32)>>,
    /// Per junction index and turn: whether the turn is a right turn (CONTRACT 16.6 RTOR).
    turn_is_right: Vec<Vec<bool>>,
    /// Per junction index: `(from_road, to_road)` pairs whose turn is a right turn.
    right_pairs: HashMap<(u32, u32, u32), bool>,
    /// Per road: the turns onto it, as (from road, from lane, to lane, the turn's length).
    into: Vec<Vec<(u32, u8, u8, f32)>>,
}

fn bezier_xy(c: &tc::Curve, t: f32) -> (f32, f32) {
    let p = &c.points;
    let u = 1.0 - t;
    let x = u * u * u * p[0].x
        + 3.0 * u * u * t * p[1].x
        + 3.0 * u * t * t * p[2].x
        + t * t * t * p[3].x;
    let y = u * u * u * p[0].y
        + 3.0 * u * u * t * p[1].y
        + 3.0 * u * t * t * p[2].y
        + t * t * t * p[3].y;
    (x, y)
}

/// Match `traffic-core`'s `Net::build` turn-kind classification (`box_subdivisions = 8`).
fn turn_is_right_curve(c: &tc::Curve) -> bool {
    let (x0, y0) = bezier_xy(c, 0.0);
    let (x1, y1) = bezier_xy(c, 1.0 / 8.0);
    let (x7, y7) = bezier_xy(c, 7.0 / 8.0);
    let (x8, y8) = bezier_xy(c, 1.0);
    let h0 = (y1 - y0).atan2(x1 - x0);
    let h1 = (y8 - y7).atan2(x8 - x7);
    let mut a = h1 - h0;
    while a > std::f32::consts::PI {
        a -= 2.0 * std::f32::consts::PI;
    }
    while a < -std::f32::consts::PI {
        a += 2.0 * std::f32::consts::PI;
    }
    a.abs() <= 2.6 && a < -0.5
}

impl Approaches {
    fn build(n: &tc::Network) -> Self {
        let seg_index: HashMap<u32, u32> = n
            .segments
            .iter()
            .enumerate()
            .map(|(i, s)| (s.id.0, i as u32))
            .collect();
        let mut a = Approaches {
            signal: vec![(NONE, 0); n.segments.len() * 2],
            into: vec![Vec::new(); n.segments.len() * 2],
            ..Default::default()
        };
        for j in &n.junctions {
            for t in &j.turns {
                let (Some(&fs), Some(&ts)) = (
                    seg_index.get(&t.from_segment.0),
                    seg_index.get(&t.to_segment.0),
                ) else {
                    continue;
                };
                let to = ts * 2 + t.to_direction.index() as u32;
                a.into[to as usize].push((
                    fs * 2 + t.from_direction.index() as u32,
                    t.from_lane,
                    t.to_lane,
                    t.length_m,
                ));
            }
        }
        for (ji, j) in n.junctions.iter().enumerate() {
            a.turn_to.push(
                j.turns
                    .iter()
                    .map(|t| {
                        let road = seg_index
                            .get(&t.to_segment.0)
                            .map_or(NONE, |&si| si * 2 + t.to_direction.index() as u32);
                        (road, t.to_lane, t.length_m)
                    })
                    .collect(),
            );
            let mut is_r = Vec::with_capacity(j.turns.len());
            for t in &j.turns {
                let r = turn_is_right_curve(&t.curve);
                is_r.push(r);
                if r {
                    if let (Some(&fs), Some(&ts)) = (
                        seg_index.get(&t.from_segment.0),
                        seg_index.get(&t.to_segment.0),
                    ) {
                        let fr = fs * 2 + t.from_direction.index() as u32;
                        let tr = ts * 2 + t.to_direction.index() as u32;
                        a.right_pairs.insert((ji as u32, fr, tr), true);
                    }
                }
            }
            a.turn_is_right.push(is_r);
        }
        for (ji, j) in n.junctions.iter().enumerate() {
            if j.signal.is_none() {
                continue;
            }
            let k = a.junction.len() as u32;
            a.junction.push(ji as u32);
            a.roads.push([Vec::new(), Vec::new()]);
            for ap in &j.approaches {
                let (Some(g), Some(&si)) = (ap.signal_group, seg_index.get(&ap.segment.0)) else {
                    continue;
                };
                // A vehicle on direction A to B arrives at end B.
                let d = match ap.end {
                    tc::SegmentEnd::B => tc::Direction::AToB,
                    tc::SegmentEnd::A => tc::Direction::BToA,
                };
                let road = si * 2 + d.index() as u32;
                a.signal[road as usize] = (k, g.min(1));
                a.roads[k as usize][g.min(1) as usize].push(road);
            }
        }
        for s in &n.segments {
            for d in [tc::Direction::AToB, tc::Direction::BToA] {
                a.lane_base.push(a.lane_len.len() as u32);
                for lane in 0..tcgeom::lanes(s, d).len() {
                    a.lane_len.push(tcgeom::lane_length(s, d, lane as u8));
                }
            }
        }
        a.lane_base.push(a.lane_len.len() as u32);
        a
    }

    /// Metres from a front at `offset_m` to the end of its lane.
    fn to_line(&self, road: u32, lane: u8, offset_m: f32) -> f32 {
        let i = self.lane_base[road as usize] + lane as u32;
        if i >= self.lane_base[road as usize + 1] {
            return f32::INFINITY;
        }
        self.lane_len[i as usize] - offset_m
    }

    /// Metres from the start of each (road, lane) to the stop line of signal `k`'s group `g`:
    /// its approach lanes, and up to `UPSTREAM` roads back along the shortest turns. A vehicle
    /// can hold grants that far ahead (the step's chain of commitments), so one a road or more
    /// before the approach when the green ends may be unable to stop too (L1: two such entries
    /// on red were counted as ones that could have stopped).
    fn to_line_from(&self, k: usize, g: usize) -> HashMap<(u32, u8), f32> {
        let mut d: HashMap<(u32, u8), f32> = HashMap::new();
        let mut front: Vec<(u32, u8)> = Vec::new();
        for &r in &self.roads[k][g] {
            let n = self.lane_base[r as usize + 1] - self.lane_base[r as usize];
            for l in 0..n as u8 {
                d.insert((r, l), self.to_line(r, l, 0.0));
                front.push((r, l));
            }
        }
        for _ in 0..UPSTREAM {
            let mut next = Vec::new();
            for &(r, l) in &front {
                let dr = d[&(r, l)];
                for &(fr, fl, tl, len) in &self.into[r as usize] {
                    if tl != l || self.signal[fr as usize] == (k as u32, g as u8) {
                        continue;
                    }
                    let x = self.to_line(fr, fl, 0.0) + len + dr;
                    if d.get(&(fr, fl)).is_none_or(|&y| x < y) {
                        d.insert((fr, fl), x);
                        next.push((fr, fl));
                    }
                }
            }
            front = next;
        }
        d
    }

    /// The vehicle cannot stand in this lane with its rear clear of the box behind (22.6).
    fn too_short(&self, road: u32, lane: u8, length_m: f32) -> bool {
        self.to_line(road, lane, 0.0) - STOP_LINE_M < length_m
    }

    /// CONTRACT 16.6: `lane` is the kerb lane of `from_road` and the crossing entered a right
    /// turn at junction `jx`.
    fn is_kerb_right(&self, jx: u32, from_road: u32, lane: u8, place: &tc::Place) -> bool {
        let n = self.lane_base[from_road as usize + 1] - self.lane_base[from_road as usize];
        if n == 0 || lane as u32 + 1 != n {
            return false;
        }
        match *place {
            tc::Place::Box { junction, turn, .. } => self
                .turn_is_right
                .get(junction as usize)
                .and_then(|v| v.get(turn as usize))
                .copied()
                .unwrap_or(false),
            tc::Place::Road {
                segment, direction, ..
            } => {
                let to_road = segment * 2 + direction.index() as u32;
                self.right_pairs
                    .get(&(jx, from_road, to_road))
                    .copied()
                    .unwrap_or(false)
            }
            _ => false,
        }
    }
}

/// One crossing of a signal's stop line.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Crossing {
    /// The tick boundary at which the vehicle was first seen past the line.
    pub tick: u64,
    pub now: tc::SimTime,
    pub trip: u32,
    /// Junction index.
    pub junction: u32,
    pub group: u8,
    /// The group's light and timer at the boundary before the crossing (held to) and at it.
    pub before: (tc::Light, f32),
    pub after: (tc::Light, f32),
    /// It could not have stopped before the line when the group's green ended.
    pub committed: bool,
    pub speed_m_s: f32,
    /// The lane it came out of, metres (the bench's centre-line measure), and the boundary
    /// since which it could not stop clear of every box (`u64::MAX`: it could) against the
    /// one its green ended at.
    pub lane_m: f32,
    pub stuck_since: u64,
    pub green_ended: u64,
}

/// Crossings of signals' stop lines, by the light at the tick of the crossing.
pub struct RedCrossings {
    ap: Approaches,
    /// Per trip: the road last seen on, the boundary it was seen at, and the green end
    /// (signal index * 2 + group, tick) at which it was marked as unable to stop.
    last_road: Vec<u32>,
    last_tick: Vec<u64>,
    /// Per trip: its lane on `last_road`; the first boundary since which it could not stop
    /// clear of every box (in a box, on a lane it cannot stand in, or on another lane with
    /// its stopping distance beyond the line), `NEVER` while it could.
    last_lane: Vec<u8>,
    stuck_since: Vec<u64>,
    /// Per trip: `(road, lane)` where the vehicle was observed standing (`speed_m_s < 0.05`)
    /// within `6.0 m` of the lane end (CONTRACT 16.6 RTOR stop-before-turn check).
    stood_at_line: Vec<(u32, u8)>,
    committed: Vec<(u32, u64)>,
    /// Per signal index and group: light and timer at the last boundary; the tick its last
    /// green ended.
    prev: Vec<[(tc::Light, f32); 2]>,
    green_ended: Vec<[u64; 2]>,
    have_prev: bool,
    /// The step's `released_all_red_entries` at the last tick.
    prev_released: u64,
    /// The step's `right_turns_on_red` at the last tick.
    prev_rtor: u64,
    /// The moving vehicles at the last boundary: (trip, place, speed). A green that ends at
    /// this boundary is judged from them: the boundary before is the green's last, where
    /// the step made its last decision in the green (2026-12-07).
    last_boundary: Vec<(u32, tc::Place, f32)>,
    pub ticks: u64,
    pub crossings: u64,
    pub on_green: u64,
    pub on_yellow: u64,
    pub on_red: u64,
    /// Of `on_red`: by vehicles that could not have stopped when the green ended.
    pub on_red_committed: u64,
    /// Of `on_red`: the group turned green at the crossing's own boundary.
    pub on_red_turning_green: u64,
    /// Not in `on_red`: crossings in the all-red by left turns released at the green's end
    /// (`StepParams::left_release`). The step counts them (`released_all_red_entries`) and
    /// the bench cannot tell a vehicle's grant: a tick's crossings in the all-red (both groups
    /// red at the boundary before) are taken as released, up to the step's new count.
    pub released_all_red: u64,
    /// Not in `on_red`: CONTRACT 16.6 right turns on red from the kerb lane
    /// (`StepParams::right_turn_on_red`), matched to kerb-lane right turns up to the step's new
    /// `right_turns_on_red` count.
    pub right_turns_on_red: u64,
    /// Not in `on_red`: CONTRACT 20.4's committed entries after the green. Out of a lane it
    /// cannot stand in (22.6), by a vehicle that could not stop clear of every box any more
    /// when the green ended (in the box behind that lane, or before that box and unable to
    /// stop at its line).
    pub committed_after_green: u64,
    /// Crossings on red per junction index.
    pub on_red_at: HashMap<u32, u64>,
    pub examples: Vec<Crossing>,
}

impl Default for RedCrossings {
    fn default() -> Self {
        RedCrossings {
            ap: Approaches::default(),
            last_road: Vec::new(),
            last_tick: Vec::new(),
            last_lane: Vec::new(),
            stuck_since: Vec::new(),
            stood_at_line: Vec::new(),
            committed: Vec::new(),
            prev: Vec::new(),
            green_ended: Vec::new(),
            have_prev: false,
            prev_released: 0,
            prev_rtor: 0,
            last_boundary: Vec::new(),
            ticks: 0,
            crossings: 0,
            on_green: 0,
            on_yellow: 0,
            on_red: 0,
            on_red_committed: 0,
            on_red_turning_green: 0,
            released_all_red: 0,
            right_turns_on_red: 0,
            committed_after_green: 0,
            on_red_at: HashMap::new(),
            examples: Vec::with_capacity(MAX_EXAMPLES),
        }
    }
}

impl RedCrossings {
    /// On red, by vehicles that could have stopped when the green ended.
    pub fn on_red_could_stop(&self) -> u64 {
        self.on_red - self.on_red_committed
    }

    fn sized(&mut self, trips: usize) {
        if self.last_road.len() < trips {
            self.last_road.resize(trips, NONE);
            self.last_tick.resize(trips, NEVER);
            self.committed.resize(trips, (NONE, NEVER));
            self.last_lane.resize(trips, 0);
            self.stuck_since.resize(trips, NEVER);
            self.stood_at_line.resize(trips, (NONE, 0));
        }
    }
}

impl Observer for RedCrossings {
    fn frame(&mut self, _f: &Frame, _out: &tc::StepOutput) {}

    fn rebuilt(&mut self, n: &tc::Network) {
        self.ap = Approaches::build(n);
        self.last_road.iter_mut().for_each(|r| *r = NONE);
        self.stood_at_line.iter_mut().for_each(|x| *x = (NONE, 0));
        self.prev = vec![[(tc::Light::Red, 0.0); 2]; self.ap.junction.len()];
        self.green_ended = vec![[NEVER; 2]; self.ap.junction.len()];
        self.have_prev = false;
    }

    fn wants_ticks(&self) -> bool {
        true
    }

    fn tick(&mut self, ctx: &TickCtx, out: &tc::StepOutput) {
        self.ticks += 1;
        self.sized(ctx.script.trips.len());
        let tick = out.stats.ticks;
        let mut released = out
            .stats
            .released_all_red_entries
            .saturating_sub(self.prev_released);
        self.prev_released = out.stats.released_all_red_entries;
        let mut rtor = out.stats.right_turns_on_red.saturating_sub(self.prev_rtor);
        self.prev_rtor = out.stats.right_turns_on_red;
        for v in out.vehicles {
            let t = v.trip.0 as usize;
            if t >= self.last_road.len() || !is_moving_state(v.state) {
                continue;
            }
            let road = road_of(&v.place);
            let prev = if self.last_tick[t] != NEVER && self.last_tick[t] + 1 == tick {
                self.last_road[t]
            } else {
                NONE
            };
            if prev != NONE && road != prev && self.have_prev {
                let (k, g) = self.ap.signal[prev as usize];
                let into_junction = k != NONE
                    && match v.place {
                        tc::Place::Box { junction, .. } => junction == self.ap.junction[k as usize],
                        tc::Place::Road { .. } => true,
                        tc::Place::Lot { .. } | tc::Place::Crossing { .. } | tc::Place::Nowhere => {
                            false
                        }
                    };
                if into_junction {
                    let ku = k as usize;
                    let jx = self.ap.junction[ku];
                    let before = self.prev[ku][g as usize];
                    let after = signal_view(out, ku, jx).map_or((tc::Light::Red, 0.0), |s| {
                        let gs = s.groups[g as usize];
                        (gs.light, gs.timer_s)
                    });
                    let ended = self.green_ended[ku][g as usize];
                    let committed = self.committed[t] == (k * 2 + g as u32, ended);
                    // Stuck since the green's last boundary (the one before `ended`) or earlier.
                    let chained =
                        self.ap
                            .too_short(prev, self.last_lane[t], length_of(ctx.script, t))
                            && ended != NEVER
                            && self.stuck_since[t] < ended;
                    self.crossings += 1;
                    match before.0 {
                        tc::Light::Green => self.on_green += 1,
                        tc::Light::Yellow => self.on_yellow += 1,
                        // Before the released lefts: the step's released count is matched to
                        // all-red entries by number, and a chain's entry in the same tick
                        // would otherwise take a released left's place.
                        tc::Light::Red if chained => self.committed_after_green += 1,
                        tc::Light::Red
                            if rtor > 0
                                && self.stood_at_line[t] == (prev, self.last_lane[t])
                                && self.ap.is_kerb_right(jx, prev, self.last_lane[t], &v.place) =>
                        {
                            rtor -= 1;
                            self.right_turns_on_red += 1;
                        }
                        tc::Light::Red
                            if released > 0
                                && self.prev[ku].iter().all(|x| x.0 == tc::Light::Red) =>
                        {
                            released -= 1;
                            self.released_all_red += 1;
                        }
                        tc::Light::Red => {
                            self.on_red += 1;
                            self.on_red_committed += committed as u64;
                            self.on_red_turning_green += (after.0 == tc::Light::Green) as u64;
                            *self.on_red_at.entry(jx).or_insert(0) += 1;
                            if self.examples.len() < MAX_EXAMPLES {
                                self.examples.push(Crossing {
                                    tick,
                                    now: out.now,
                                    trip: v.trip.0,
                                    junction: jx,
                                    group: g,
                                    before,
                                    after,
                                    committed,
                                    speed_m_s: v.speed_m_s,
                                    lane_m: self.ap.to_line(prev, self.last_lane[t], 0.0),
                                    stuck_since: self.stuck_since[t],
                                    green_ended: ended,
                                });
                            }
                        }
                    }
                    self.committed[t] = (NONE, NEVER);
                }
            }
            let stuck = match v.place {
                tc::Place::Road { lane, offset_m, .. } => {
                    self.last_lane[t] = lane;
                    let to_line = self.ap.to_line(road, lane, offset_m);
                    if self.stood_at_line[t] != (road, lane) {
                        self.stood_at_line[t] = (NONE, 0);
                    }
                    if v.speed_m_s < 0.05 && to_line <= 6.0 {
                        self.stood_at_line[t] = (road, lane);
                    }
                    let stop = v.speed_m_s * v.speed_m_s / (2.0 * braking_of(ctx.script, t));
                    self.ap.too_short(road, lane, length_of(ctx.script, t))
                        || stop > to_line - STOP_LINE_M
                }
                tc::Place::Box { .. } => {
                    self.stood_at_line[t] = (NONE, 0);
                    true
                }
                tc::Place::Lot { .. } | tc::Place::Crossing { .. } | tc::Place::Nowhere => {
                    self.stood_at_line[t] = (NONE, 0);
                    false
                }
            };
            if !stuck {
                self.stuck_since[t] = NEVER;
            } else if self.stuck_since[t] == NEVER {
                self.stuck_since[t] = tick;
            }
            self.last_road[t] = road;
            self.last_tick[t] = tick;
        }
        // Greens that end at this boundary: mark the vehicles that cannot stop.
        for k in 0..self.ap.junction.len() {
            let Some(s) = signal_view(out, k, self.ap.junction[k]) else {
                continue;
            };
            for g in 0..2 {
                let now = (s.groups[g].light, s.groups[g].timer_s);
                if self.have_prev
                    && self.prev[k][g].0 == tc::Light::Green
                    && now.0 != tc::Light::Green
                {
                    self.green_ended[k][g] = tick;
                    // Judged from each vehicle's state at the green's last boundary (the one
                    // before this), where the step made its last decision in the green: one
                    // that could still stop there was not committed, whatever it did since.
                    // Every test measures to the stop line, `STOP_LINE_M` before the lane's
                    // end, where the step stops (I7: one that needed 93.73 m had 94.17 m to
                    // the lane's end and 93.67 m to the line, was counted as able to stop, and
                    // the step rightly kept its grant on yellow), in the contract's geometry.
                    let up = self.ap.to_line_from(k, g);
                    let me = (k as u32, g as u8);
                    for &(trip, place, speed) in &self.last_boundary {
                        let t = trip as usize;
                        if t >= self.committed.len() {
                            continue;
                        }
                        let dist = match place {
                            // On an approach lane of this group: to its line; up to `UPSTREAM`
                            // roads before it, by the shortest way to the line.
                            tc::Place::Road { lane, offset_m, .. } => {
                                let road = road_of(&place);
                                if self.ap.signal[road as usize] == me {
                                    Some(self.ap.to_line(road, lane, offset_m))
                                } else {
                                    up.get(&(road, lane)).map(|d| d - offset_m)
                                }
                            }
                            // In a box onto such a road: the rest of the turn and that lane
                            // ahead (S6: a heavy vehicle 20 m before its approach lane needed
                            // 114 m to stop and had 107 m); onto a road further back, the
                            // shortest way on.
                            tc::Place::Box {
                                junction,
                                turn,
                                offset_m,
                            } => self
                                .ap
                                .turn_to
                                .get(junction as usize)
                                .and_then(|x| x.get(turn as usize))
                                .filter(|&&(road, _, _)| road != NONE)
                                .and_then(|&(road, lane, len)| {
                                    if self.ap.signal[road as usize] == me {
                                        Some(len - offset_m + self.ap.to_line(road, lane, 0.0))
                                    } else {
                                        up.get(&(road, lane)).map(|d| len - offset_m + d)
                                    }
                                }),
                            _ => None,
                        };
                        let Some(dist) = dist else {
                            continue;
                        };
                        let b = braking_of(ctx.script, t);
                        if speed * speed / (2.0 * b) > dist - STOP_LINE_M {
                            self.committed[t] = (k as u32 * 2 + g as u32, tick);
                        }
                    }
                }
                self.prev[k][g] = now;
            }
        }
        self.have_prev = true;
        // The state at this boundary, for a green that ends at the next.
        self.last_boundary.clear();
        for v in out.vehicles {
            if (v.trip.0 as usize) < self.committed.len() && is_moving_state(v.state) {
                self.last_boundary.push((v.trip.0, v.place, v.speed_m_s));
            }
        }
    }
}

/// What made a vehicle brake harder than its type allows, as far as the bench can see.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Cause {
    /// A vehicle ahead in its lane (or on its turn) within its stopping distance + 10 m.
    Leader = 0,
    /// First in its lane, within its stopping distance + 10 m of a signal's line not green.
    Light,
    /// First in its lane near a line without a red (a yield, a stop, no room or no grant),
    /// or crossing a line in this tick, or in a box with no one ahead on its turn.
    Junction,
    /// The host removed a trip that was on its road at the last boundary, or its seat was
    /// taken back or changed in this tick.
    Removal,
    /// The first tick after a rebuild.
    Edit,
    /// None of the above.
    Other,
}

pub const CAUSES: [&str; 6] = [
    "leader",
    "light",
    "a line without a red, crossing a line, or in a box",
    "removal",
    "edit",
    "none found",
];

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HardBrake {
    pub tick: u64,
    pub now: tc::SimTime,
    pub trip: u32,
    pub place: tc::Place,
    pub speed_before: f32,
    pub speed_after: f32,
    /// The type's braking times the tick, m/s.
    pub limit_m_s: f32,
    pub cause: Cause,
}

/// Braking beyond a type's limit in one tick: a speed drop over `braking × tick`.
pub struct HardBrakes {
    ap: Approaches,
    speed: Vec<f32>,
    last_tick: Vec<u64>,
    last_road: Vec<u32>,
    seat: Vec<u32>,
    /// A drop counts when over the limit by more than this share (float noise).
    pub tolerance: f32,
    pub ticks: u64,
    /// Vehicle-ticks over the limit, by cause.
    pub counts: [u64; 6],
    pub examples: Vec<HardBrake>,
    /// Up to 8 examples per cause.
    per_cause: [u8; 6],
}

impl Default for HardBrakes {
    fn default() -> Self {
        HardBrakes {
            ap: Approaches::default(),
            speed: Vec::new(),
            last_tick: Vec::new(),
            last_road: Vec::new(),
            seat: Vec::new(),
            tolerance: 1e-3,
            ticks: 0,
            counts: [0; 6],
            examples: Vec::with_capacity(MAX_EXAMPLES),
            per_cause: [0; 6],
        }
    }
}

const LOOK_M: f32 = 10.0;

impl HardBrakes {
    pub fn total(&self) -> u64 {
        self.counts.iter().sum()
    }

    fn sized(&mut self, trips: usize) {
        if self.speed.len() < trips {
            self.speed.resize(trips, 0.0);
            self.last_tick.resize(trips, NEVER);
            self.last_road.resize(trips, NONE);
            self.seat.resize(trips, NONE);
        }
    }

    /// The gap to the vehicle ahead of `slot` in its lane or on its turn, if any.
    fn gap_ahead(out: &tc::StepOutput, slot: usize, script: &crate::trips::Script) -> Option<f32> {
        let me = &out.vehicles[slot];
        let len_of = |v: &tc::VehicleView| {
            if v.length_m > 0.0 {
                v.length_m
            } else {
                script
                    .trips
                    .get(v.trip.0 as usize)
                    .map_or(0.0, |t| t.vehicle.length_m)
            }
        };
        let (list, same, my_off) = match me.place {
            tc::Place::Road {
                segment,
                direction,
                lane,
                offset_m,
            } => (
                out.segment_lists
                    .list(segment as usize * 2 + direction.index()),
                (0u32, lane as u32),
                offset_m,
            ),
            tc::Place::Box {
                junction,
                turn,
                offset_m,
            } => (out.box_lists.list(junction as usize), (1, turn), offset_m),
            _ => return None,
        };
        let mut best: Option<f32> = None;
        for e in list.iter().filter(|e| e.alive && e.slot.0 as usize != slot) {
            let Some(o) = out.vehicles.get(e.slot.0 as usize) else {
                continue;
            };
            let (key, off) = match o.place {
                tc::Place::Road { lane, offset_m, .. } => ((0u32, lane as u32), offset_m),
                tc::Place::Box { turn, offset_m, .. } => ((1, turn), offset_m),
                _ => continue,
            };
            if key == same && off > my_off {
                let gap = off - len_of(o) - my_off;
                best = Some(best.map_or(gap, |b| b.min(gap)));
            }
        }
        best
    }

    #[allow(clippy::too_many_arguments)]
    fn cause(
        &self,
        ctx: &TickCtx,
        out: &tc::StepOutput,
        slot: usize,
        t: usize,
        road: u32,
        before: f32,
        seat_now: u32,
    ) -> Cause {
        if ctx.after_edit {
            return Cause::Edit;
        }
        let lost_seat = self.seat[t] != NONE && self.seat[t] != seat_now;
        let removed_ahead = ctx.first_in_frame
            && road != NONE
            && ctx
                .removed
                .iter()
                .any(|r| self.last_road.get(r.0 as usize).is_some_and(|&x| x == road));
        if lost_seat || removed_ahead {
            return Cause::Removal;
        }
        let v = &out.vehicles[slot];
        let b = braking_of(ctx.script, t);
        let reach = before * before / (2.0 * b) + LOOK_M;
        if Self::gap_ahead(out, slot, ctx.script).is_some_and(|g| g < reach) {
            return Cause::Leader;
        }
        // It crossed a line in this tick: it braked for that line or for the turn.
        if self.last_road[t] != road {
            return Cause::Junction;
        }
        match v.place {
            tc::Place::Road { lane, offset_m, .. } => {
                if self.ap.to_line(road, lane, offset_m) > reach {
                    return Cause::Other;
                }
                let (k, g) = self.ap.signal[road as usize];
                if k != NONE {
                    let green = signal_view(out, k as usize, self.ap.junction[k as usize])
                        .is_some_and(|s| s.groups[g as usize].light == tc::Light::Green);
                    if !green {
                        return Cause::Light;
                    }
                }
                Cause::Junction
            }
            tc::Place::Box { .. } => Cause::Junction,
            _ => Cause::Other,
        }
    }
}

impl Observer for HardBrakes {
    fn frame(&mut self, _f: &Frame, _out: &tc::StepOutput) {}

    fn rebuilt(&mut self, n: &tc::Network) {
        self.ap = Approaches::build(n);
        self.last_road.iter_mut().for_each(|r| *r = NONE);
    }

    fn wants_ticks(&self) -> bool {
        true
    }

    fn tick(&mut self, ctx: &TickCtx, out: &tc::StepOutput) {
        self.ticks += 1;
        self.sized(ctx.script.trips.len());
        let tick = out.stats.ticks;
        let dt = ctx.tick_s as f32;
        // Causes first (they read the last boundary's roads), then the update.
        for (slot, v) in out.vehicles.iter().enumerate() {
            let t = v.trip.0 as usize;
            if t >= self.speed.len() || !is_moving_state(v.state) {
                continue;
            }
            if self.last_tick[t] == NEVER || self.last_tick[t] + 1 != tick {
                continue;
            }
            let before = self.speed[t];
            let limit = braking_of(ctx.script, t) * dt;
            if before - v.speed_m_s > limit * (1.0 + self.tolerance) + 1e-4 {
                let road = road_of(&v.place);
                let seat_now = v.seat.map_or(NONE, |s| s.0);
                let cause = self.cause(ctx, out, slot, t, road, before, seat_now);
                self.counts[cause as usize] += 1;
                if self.per_cause[cause as usize] < 8 && self.examples.len() < MAX_EXAMPLES {
                    self.per_cause[cause as usize] += 1;
                    self.examples.push(HardBrake {
                        tick,
                        now: out.now,
                        trip: v.trip.0,
                        place: v.place,
                        speed_before: before,
                        speed_after: v.speed_m_s,
                        limit_m_s: limit,
                        cause,
                    });
                }
            }
        }
        for v in out.vehicles {
            let t = v.trip.0 as usize;
            if t >= self.speed.len() || !is_moving_state(v.state) {
                continue;
            }
            self.speed[t] = v.speed_m_s;
            self.last_tick[t] = tick;
            self.last_road[t] = road_of(&v.place);
            self.seat[t] = v.seat.map_or(NONE, |s| s.0);
        }
    }
}
