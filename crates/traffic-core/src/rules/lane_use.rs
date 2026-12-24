//! The use of lanes (CONTRACT.md 27).
//!
//! **27.1, two entry lanes never turn into one exit lane** (contract 0.46). For each approach
//! node and each exit road, the approach lanes with a movement into that road are its turning
//! lanes, in order from the inside. They are paired with exit lanes in order (the innermost
//! turning lane into an exit lane inside the next one's, and so on), using only the movements
//! the network gives, and of those pairings the one whose curves are the shortest in sum: a
//! single turning lane lands in its nearest exit lane (the innermost for a left, the kerb lane
//! for a right), and several lefts pair from the inside, several rights from the kerb. Where
//! the network's movements allow no such pairing (more turning lanes than exit lanes, or a
//! missing movement), each turning lane keeps its shortest curve, and the approach is reported
//! (`Net::pair_unmet`). The movement choice (`follow::choose_movement`) takes, of the
//! network's movements from the lane into the road, the one whose exit lane is nearest the
//! named one.
//!
//! **27.3, a queue is not a reason to stand in it.** A vehicle whose own leader holds (under
//! `hold_speed_m_s`, at most `look_m` ahead), with a lane beside it from which its next
//! movement can be made and more room ahead there (at least its own gap plus `gain_m`), wants
//! that lane; the step makes the change when an ordinary lane change is safe. Of two such
//! lanes, the outer one unless the inner one has `gain_m` more room. The step runs it each
//! tick (`follow::drive`) with the network's copy of this table (`Net::lane_use`).

use std::collections::HashSet;

use traffic_contract::Direction;

use crate::net::Net;

/// 27.5 as a table (a stand-in for the step's own rule, to measure what a discipline is
/// worth first): per governed approach (segment, direction), the movements its lanes may
/// make, as (from lane, exit segment, exit direction, exit lane). An approach not in the table
/// keeps every movement the network gives. Applied when the network is built: a movement the
/// table does not allow is not built (nor is its edge, if no other lane makes that turn).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct LanePlan {
    governed: HashSet<(u32, u8)>,
    allowed: HashSet<(u32, u8, u8, u32, u8, u8)>,
    /// `(segment, direction, lane, exit segment, its direction)`: the lanes marked first choice.
    first: HashSet<(u32, u8, u8, u32, u8)>,
}

impl LanePlan {
    /// Governs approach `(segment, direction)` (its lanes then make only what is added).
    pub fn govern(&mut self, segment: u32, dir: Direction) {
        self.governed.insert((segment, dir.index() as u8));
    }

    /// Allows lane `lane` of approach `(segment, dir)` into lane `to_lane` of `(to, to_dir)`.
    pub fn allow(
        &mut self,
        (segment, dir, lane): (u32, Direction, u8),
        (to, to_dir, to_lane): (u32, Direction, u8),
    ) {
        self.govern(segment, dir);
        self.allowed.insert((
            segment,
            dir.index() as u8,
            lane,
            to,
            to_dir.index() as u8,
            to_lane,
        ));
    }

    /// Marks lane `lane` of approach `(segment, dir)` as a first choice for the exit
    /// `(to, to_dir)`. On an approach with such marks every other allowed lane is a second
    /// choice: as good a way on, but a vehicle that has the time and the room takes a first
    /// one. The marks remove nothing.
    pub fn prefer(
        &mut self,
        (segment, dir, lane): (u32, Direction, u8),
        (to, to_dir): (u32, Direction),
    ) {
        self.first
            .insert((segment, dir.index() as u8, lane, to, to_dir.index() as u8));
    }

    /// Whether approach `(segment, dir)` has first-choice marks ([`Self::prefer`]).
    pub fn marked(&self, segment: u32, dir: Direction) -> bool {
        let d = dir.index() as u8;
        self.first.iter().any(|f| (f.0, f.1) == (segment, d))
    }

    /// Whether lane `lane` of `(segment, dir)` is marked first choice for `(to, to_dir)`.
    pub fn prefers(
        &self,
        (segment, dir, lane): (u32, Direction, u8),
        (to, to_dir): (u32, Direction),
    ) -> bool {
        self.first
            .contains(&(segment, dir.index() as u8, lane, to, to_dir.index() as u8))
    }

    /// Whether the movement from lane `lane` of `(segment, dir)` into lane `to_lane` of
    /// `(to, to_dir)` is built.
    pub fn allows(
        &self,
        (segment, dir, lane): (u32, Direction, u8),
        (to, to_dir, to_lane): (u32, Direction, u8),
    ) -> bool {
        let d = dir.index() as u8;
        !self.governed.contains(&(segment, d))
            || self
                .allowed
                .contains(&(segment, d, lane, to, to_dir.index() as u8, to_lane))
    }

    /// The governed approaches.
    pub fn approaches(&self) -> usize {
        self.governed.len()
    }
}

/// The parameter table of the lane rules.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LaneUseParams {
    /// 27.1: name each turning lane's exit lane (false: the network's first movement whose
    /// exit lane reaches the next turn, the innermost on a tie, as before L1). On by default
    /// since I7.
    pub pair_exits: bool,
    /// 27.3: change lanes round a holding leader. On by default since I7.
    pub queue_change: bool,
    /// 27.3: a leader under this speed holds, m/s (a leader creeping in a queue holds too).
    pub hold_speed_m_s: f32,
    /// 27.3: only a leader this close holds, metres (about four car lengths: a leader far
    /// ahead is not a queue the vehicle stands in yet).
    pub look_m: f32,
    /// 27.3: the lane beside must have this much more room ahead than its own gap, metres
    /// (two car lengths: less is not worth a change, and it keeps a vehicle from changing
    /// back and forth between two queues of about the same length).
    pub gain_m: f32,
    /// 27.6: a movement into a lane too short to stand in reaches the route's next node only
    /// if that lane has a movement on toward the node after it (and so on along the chain);
    /// every choice of movement prefers one whose chain is complete.
    pub way_on: bool,
    /// 27.8: the head of a lane that does not reach its route's next node (or whose chain
    /// has no way on) plans again at once from the lane it is in, over the movements of that
    /// lane that have a way on; off: it waits `StepParams::wrong_lane_wait_s` as before.
    pub head_goes: bool,
    /// 27.10: a queue lets a vehicle over.
    pub let_over: bool,
    /// 27.10: the asker creeps on in its own lane at no more than this, m/s.
    pub ask_creep_m_s: f32,
    /// 27.10 where no signal gives the junction a cycle: the ask lapses after this, s.
    pub ask_lapse_s: f32,
    /// 27.12 (Part A): a vehicle whose lane reaches its next node but whose exit lane there is
    /// not the one nearest a lane that turns toward the node after changes toward a lane that
    /// enters nearer it (a look-ahead of two movements), unless that lane has less room ahead
    /// than its own by more than `gain_m` (27.11: a free lane before a full one). It does not
    /// ask for such a change.
    pub look_ahead: bool,
    /// 27.12 (Part A (2)), a switch, off by default until its seeds decide: a change the vehicle
    /// needs, refused by a vehicle of the lane beside (its follower or its leader there), is
    /// asked for at once, whether that vehicle stands, creeps or moves. Off: only when it stands
    /// or creeps (`hold_speed_m_s`).
    pub ask_moving: bool,
    /// Part A (2), a switch to be measured (off by default): an asker nobody answers creeps no
    /// slower than the vehicle of the wanted lane level with it (beside a moving lane it keeps
    /// pace instead of creeping at `ask_creep_m_s`).
    pub ask_keep_pace: bool,
    /// B1 (CONTRACT 27.10, 27.12, 0.67): an answered asker keeps the speed it has and stops
    /// level with the place's front (the rear of the answerer's leader less `s_min` and
    /// `place_margin_m`) instead of creeping past it.
    pub hold_to_place: bool,
    /// B1: an answered asker stops this much short of the place's front, metres (so that the
    /// change's own gap test, `s_min` to the leader there, passes at a stand).
    pub place_margin_m: f32,
    /// B2 (1) (CONTRACT 27.10 as written): a lane holds a let-in per asker — each vehicle
    /// answers the earliest ask whose rear lies between its front and its leader's front.
    pub let_many: bool,
}

impl Default for LaneUseParams {
    fn default() -> Self {
        Self {
            pair_exits: true,
            queue_change: true,
            hold_speed_m_s: 1.0,
            look_m: 30.0,
            gain_m: 15.0,
            way_on: true,
            head_goes: true,
            let_over: true,
            ask_creep_m_s: 2.0,
            ask_lapse_s: 90.0,
            look_ahead: true,
            ask_moving: false,
            ask_keep_pace: false,
            hold_to_place: true,
            place_margin_m: 0.5,
            let_many: true,
        }
    }
}

/// 27.10: whether a lane change the vehicle needs, refused (`lane_change_refusal`'s code)
/// because of a vehicle at `x_v`, is one to ask for: the follower or the leader there stands
/// or creeps; with `ask_moving` (27.12, Part A (2)), whatever its speed.
pub fn asks(p: &LaneUseParams, refusal: u8, x_v: f32) -> bool {
    p.let_over && matches!(refusal, 4 | 5) && (p.ask_moving || x_v < p.hold_speed_m_s)
}

/// Part A (2) (`ask_keep_pace`): the most an unanswered asker may drive while it asks, given the
/// speed of the wanted lane's vehicle level with it (`None`: none).
pub fn ask_cap(p: &LaneUseParams, beside_v: Option<f32>) -> f32 {
    match beside_v {
        Some(b) if p.ask_keep_pace => p.ask_creep_m_s.max(b),
        _ => p.ask_creep_m_s,
    }
}

/// 27.10 (and, parked, 22.13): the gap a vehicle of the wanted lane, its front `my_to_end`
/// from the lane's end and its leader's front `lead_to_end` (`-INFINITY`: none), keeps to
/// the place of a vehicle let in ahead of it, whose front is `in_to_end` from the end and
/// whose length is `in_len`. It answers if it is the first vehicle of the lane behind that
/// place: its front behind the place's rear, its leader's not. A vehicle beside the place
/// (its front between the place's rear and front) does not answer: it goes on, and so opens
/// the place. `None` if it does not answer.
pub fn let_in_gap(
    my_to_end: f32,
    lead_to_end: f32,
    in_to_end: f32,
    in_len: f32,
    s_min: f32,
) -> Option<f32> {
    let rear = in_to_end + in_len;
    (my_to_end > rear && lead_to_end <= rear).then(|| (my_to_end - rear - s_min).max(0.0))
}

/// B1 (27.10, 0.67): the room an answered asker, its front `my_to_end` from its lane's end,
/// may still drive before it is level with the place's front: the rear of the answerer's
/// leader (`lead_rear_to_end` from the end, in the asker's own lane's metres) less `s_min`
/// and `place_margin_m`. Zero if it is level with it or past it.
pub fn place_gap(p: &LaneUseParams, my_to_end: f32, lead_rear_to_end: f32, s_min: f32) -> f32 {
    (my_to_end - lead_rear_to_end - s_min - p.place_margin_m).max(0.0)
}

/// 27.3: whether the rule looks at the lanes beside: it is on, and the vehicle's own leader
/// holds.
pub fn queue_held(p: &LaneUseParams, lead_gap: f32, lead_v: f32) -> bool {
    p.queue_change && lead_v < p.hold_speed_m_s && lead_gap <= p.look_m
}

/// 27.3: the side to change to (-1 inward, +1 outward, 0 stay) for a vehicle whose own leader
/// is `lead_gap` ahead at `lead_v`, given the room ahead in the lane inside and the lane
/// outside (`None`: no such lane, or its movements do not reach the vehicle's next segment).
pub fn queue_side(
    p: &LaneUseParams,
    lead_gap: f32,
    lead_v: f32,
    inside: Option<f32>,
    outside: Option<f32>,
) -> i8 {
    if !queue_held(p, lead_gap, lead_v) {
        return 0;
    }
    let need = lead_gap.max(0.0) + p.gain_m;
    match (
        inside.filter(|&r| r >= need),
        outside.filter(|&r| r >= need),
    ) {
        (Some(a), Some(b)) if a >= b + p.gain_m => -1,
        (_, Some(_)) => 1,
        (Some(_), None) => -1,
        (None, None) => 0,
    }
}

/// No named exit lane (the rule is off, or the movement is not a road lane's).
pub const UNNAMED: u8 = u8::MAX;

/// The most lanes a direction the pairing looks at (an approach or exit road with more is
/// left unnamed).
pub const MAX_LANES: usize = 16;

/// 27.1: the pairing in order of `k` turning lanes with `m` exit lanes. `cost[i][j]` is the
/// length of turning lane i's curve into exit lane j (`f32::INFINITY`: the network has none).
/// Per turning lane, its exit lane, strictly increasing from the inside, the curves shortest in
/// sum (ties: the inner exit lanes); `None` when there is none (k > m, or missing curves).
pub fn pair_in_order(
    cost: &[[f32; MAX_LANES]; MAX_LANES],
    k: usize,
    m: usize,
) -> Option<[u8; MAX_LANES]> {
    if k == 0 || k > m || m > MAX_LANES {
        return None;
    }
    // best[i][j]: the least sum for lanes 0..=i with lane i into exit lane j; from: lane i-1's.
    let mut best = [[f32::INFINITY; MAX_LANES]; MAX_LANES];
    let mut from = [[0u8; MAX_LANES]; MAX_LANES];
    best[0][..m].copy_from_slice(&cost[0][..m]);
    for i in 1..k {
        let (mut run, mut run_j) = (f32::INFINITY, 0u8);
        for j in 1..m {
            if best[i - 1][j - 1] < run {
                run = best[i - 1][j - 1];
                run_j = (j - 1) as u8;
            }
            best[i][j] = run + cost[i][j];
            from[i][j] = run_j;
        }
    }
    let mut j = 0;
    for jj in 1..m {
        if best[k - 1][jj] < best[k - 1][j] {
            j = jj;
        }
    }
    if !best[k - 1][j].is_finite() {
        return None;
    }
    let mut out = [0u8; MAX_LANES];
    for i in (0..k).rev() {
        out[i] = j as u8;
        j = from[i][j] as usize;
    }
    Some(out)
}

/// What [`pair_exits`] finds: see there.
pub struct Pairing {
    pub named: Vec<u8>,
    pub unmet: Vec<(u32, u32)>,
    pub multi: u32,
    pub further: (u32, u32),
}

/// 27.1 built with the network: per movement, the exit lane number its approach lane is named
/// into ([`UNNAMED`] where the rule does not look); the (approach node, exit node) pairs with
/// two or more turning lanes the network's movements cannot pair in order; how many such pairs
/// there are in all; and of those paired, how many have an outer turning lane the network
/// offers an exit lane further out than the least-curve pairing names: those re-paired with the
/// outer turning lane on its outermost exit lane and the rest in order inside it (I7, the
/// answer on 27.1), and those that cannot be (kept as they were). The movements
/// and lanes must be final.
pub fn pair_exits(net: &Net) -> Pairing {
    let mut out = vec![UNNAMED; net.movements.len()];
    let mut unmet = Vec::new();
    let mut multi = 0u32;
    let mut further = (0u32, 0u32);
    let mut exits: Vec<u32> = Vec::new();
    for node in 0..net.node_lanes.len() as u32 {
        let n = net.node_lanes[node as usize] as usize;
        if n > MAX_LANES {
            continue;
        }
        exits.clear();
        for k in 0..n {
            for &mv in net.movements_of_lane(net.lane_of(node, k as u8)) {
                let to = net.lanes[net.movements[mv as usize].to_lane as usize].node;
                if !exits.contains(&to) {
                    exits.push(to);
                }
            }
        }
        for &to in &exits {
            let m = net.node_lanes[to as usize] as usize;
            if m > MAX_LANES {
                continue;
            }
            // The turning lanes (approach lane numbers) and their curves' lengths.
            let mut turning = [0u8; MAX_LANES];
            let mut cost = [[f32::INFINITY; MAX_LANES]; MAX_LANES];
            let mut k = 0;
            for a in 0..n {
                let mut any = false;
                for &mv in net.movements_of_lane(net.lane_of(node, a as u8)) {
                    let x = &net.movements[mv as usize];
                    let tl = &net.lanes[x.to_lane as usize];
                    if tl.node != to {
                        continue;
                    }
                    any = true;
                    let c = &mut cost[k][tl.lane_no as usize];
                    *c = c.min(net.lanes[x.lane as usize].length);
                }
                if any {
                    turning[k] = a as u8;
                    k += 1;
                }
            }
            let mut pairs = pair_in_order(&cost, k, m);
            if k >= 2 {
                multi += 1;
                match pairs {
                    None => unmet.push((node, to)),
                    Some(p) => {
                        // The outer turning lane takes the outermost exit lane it is offered.
                        if let Some(jmax) = (p[k - 1] as usize + 1..m)
                            .rev()
                            .find(|&j| cost[k - 1][j].is_finite())
                        {
                            let mut c = cost;
                            for (j, x) in c[k - 1].iter_mut().enumerate() {
                                if j != jmax {
                                    *x = f32::INFINITY;
                                }
                            }
                            match pair_in_order(&c, k, m) {
                                Some(p2) => {
                                    pairs = Some(p2);
                                    further.0 += 1;
                                }
                                None => further.1 += 1,
                            }
                        }
                    }
                }
            }
            for i in 0..k {
                let named = match pairs {
                    Some(p) => p[i],
                    // Its shortest curve (the inner exit lane on a tie).
                    None => {
                        (0..m).fold(0, |b, j| if cost[i][j] < cost[i][b] { j } else { b }) as u8
                    }
                };
                for &mv in net.movements_of_lane(net.lane_of(node, turning[i])) {
                    if net.lanes[net.movements[mv as usize].to_lane as usize].node == to {
                        out[mv as usize] = named;
                    }
                }
            }
        }
    }
    Pairing {
        named: out,
        unmet,
        multi,
        further,
    }
}

#[cfg(test)]
mod tests {
    use super::{pair_in_order, queue_side, LaneUseParams, MAX_LANES};

    #[test]
    fn queue_side_wants_room() {
        let p = LaneUseParams::default();
        // Off, a moving leader, a leader far ahead: stay.
        let off = LaneUseParams {
            queue_change: false,
            ..LaneUseParams::default()
        };
        assert_eq!(queue_side(&off, 2.0, 0.0, None, Some(500.0)), 0);
        assert_eq!(queue_side(&p, 2.0, 5.0, None, Some(500.0)), 0);
        assert_eq!(queue_side(&p, 40.0, 0.0, None, Some(500.0)), 0);
        // Not enough more room beside: stay.
        assert_eq!(queue_side(&p, 2.0, 0.0, Some(16.0), Some(16.9)), 0);
        // Room on one side.
        assert_eq!(queue_side(&p, 2.0, 0.0, Some(17.0), None), -1);
        assert_eq!(queue_side(&p, 2.0, 0.0, None, Some(17.0)), 1);
        // Both: outward, unless inward has gain_m more.
        assert_eq!(queue_side(&p, 2.0, 0.0, Some(40.0), Some(30.0)), 1);
        assert_eq!(queue_side(&p, 2.0, 0.0, Some(45.0), Some(30.0)), -1);
    }

    #[test]
    fn pairs_in_order_shortest() {
        let inf = f32::INFINITY;
        let mut c = [[inf; MAX_LANES]; MAX_LANES];
        // One lane turning left into three (inner curves shorter): the innermost.
        c[0][..3].copy_from_slice(&[10.0, 13.0, 16.0]);
        assert_eq!(pair_in_order(&c, 1, 3).map(|p| p[0]), Some(0));
        // ... turning right (outer curves shorter): the kerb lane.
        c[0][..3].copy_from_slice(&[16.0, 13.0, 10.0]);
        assert_eq!(pair_in_order(&c, 1, 3).map(|p| p[0]), Some(2));
        // Two lefts into three: from the inside.
        c[0][..3].copy_from_slice(&[10.0, 13.0, 16.0]);
        c[1][..3].copy_from_slice(&[12.0, 9.0, 12.0]);
        assert_eq!(pair_in_order(&c, 2, 3).map(|p| (p[0], p[1])), Some((0, 1)));
        // Case 2's pattern, three lanes into two (0 -> 0; 1 -> 0 or 1; 2 -> 1): none.
        let mut d = [[inf; MAX_LANES]; MAX_LANES];
        d[0][0] = 10.0;
        d[1][..2].copy_from_slice(&[12.0, 11.0]);
        d[2][1] = 10.0;
        assert_eq!(pair_in_order(&d, 3, 2), None);
        // Two of them (lanes 0 and 1) into two: 0 -> 0, 1 -> 1.
        assert_eq!(pair_in_order(&d, 2, 2).map(|p| (p[0], p[1])), Some((0, 1)));
        // A missing movement: lane 1 has only exit lane 0, lane 0 only exit lane 0.
        let mut e = [[inf; MAX_LANES]; MAX_LANES];
        e[0][0] = 10.0;
        e[1][0] = 10.0;
        assert_eq!(pair_in_order(&e, 2, 2), None);
    }
}
