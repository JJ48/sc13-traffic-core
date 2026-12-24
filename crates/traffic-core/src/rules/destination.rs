//! The destination chooser and the seat (CONTRACT.md 2.3, 4.1 to 4.3, 8.1).
//!
//! **Choice, the priority order** ([`CandidateOrder::Priority`], the default; contract 0.9,
//! 2.3). The trip is for its first id. The ids are taken in the trip's order, and the
//! first id with a seat group that has a seat free for this vehicle (taken < free, or the
//! seat it already holds) and a finite planned arrival is chosen. A later id is looked at
//! only when no seat group of the ids before it has one. **"None"** means exactly that, at
//! the moment of the choice: every group of the id is full, excluded (see the refusal
//! below), or not reachable from where the vehicle is. The fall to the next id is
//! immediate, with no wait: the host's free seats change on a scale of 30 minutes, and
//! the vehicle would otherwise stand at its origin. A vehicle that holds a seat keeps it
//! and is not chosen for again (the step re-routes to its seat), so a vehicle sent to a
//! later id does not go back to the first when a seat frees up there. Within the id: let
//! m be the lowest arrival; of the groups arriving within `seat_tie_s` of m, the one with
//! more seats free wins (it is less likely to be lowered away before the vehicle arrives),
//! then the earlier arrival, then the lower group index.
//!
//! **The old rule** ([`CandidateOrder::Penalty`], contract 0.8 and before): over all ids at
//! once, every eligible group is scored by its travel time plus `rank_penalty_s` per place
//! down the trip's list, and the same tie rule picks among the scores within `seat_tie_s`
//! of the lowest.
//!
//! Both: `NoFreeSeat` if no id has an eligible group but a group of some id is reachable
//! (the step waits `seat_retry_s` and chooses again, from the first id, until
//! `max_wait_s`, then cancels); `Unreachable` if none is reachable.
//!
//! **Work.** A group whose lower bound (`Arrivals::bound`, no search) plus its rank
//! penalty is above the lowest score found so far plus `seat_tie_s` cannot be in the final
//! set, so it is never searched toward. The result is the same as evaluating every group.
//!
//! **The seat** ([`SeatLedger`], fixed memory) is taken when the vehicle commits to the
//! choice (in the serial commit, never above the free seats) and given back exactly once:
//! when the vehicle gives up (chooses again, or its trip is cancelled or removed), when it
//! is delivered (section 4.2: ask, give back, deliver), or when the host lowers the free
//! seats below the taken ones (section 4.1: latest taken first, until the count fits; each
//! vehicle that lost its seat chooses again).
//!
//! **A refusal** (section 4.2) keeps the seat: the vehicle waits at the curb and asks again
//! after `refusal_retry_s`; after `max_refusals` refusals in a row it gives the seat back and
//! chooses again without that seat group (`ChooseQuery::exclude`). **No seat anywhere**:
//! the vehicle waits and chooses again every `no_seat_retry_s`; after `no_seat_limit_s` its
//! trip is cancelled (section 4.3). **Unreachable**: cancelled at once.

use super::{Arrivals, Choice, ChooseQuery, DestinationChooser, SeatView, NONE};

/// How the trip's candidate ids are read.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum CandidateOrder {
    /// Contract 0.9, 2.3: the first id with a reachable free seat group; a later id only
    /// when the ids before it have none.
    #[default]
    Priority,
    /// Contract 0.8: the nearest free seat over all ids, `rank_penalty_s` per place down
    /// the list. Kept to compare.
    Penalty,
}

/// The chooser's parameter table. Simulated seconds.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ChooserParams {
    /// How the candidate list is read.
    pub order: CandidateOrder,
    /// `Penalty` only. A later candidate wins only if it is this much faster per place
    /// down the list: a quarter of the median recorded trip (2220 s, `data/baseline`), so the trip's order
    /// decides unless a later candidate saves a large part of the trip.
    pub rank_penalty_s: f32,
    /// Arrivals this close count as equal and the seat group with more free seats wins:
    /// the time to drive one median segment (126 m at 5 m/s, 25 s), rounded.
    pub seat_tie_s: f32,
    /// Leave out the seat groups of the trip's own origin building: CONTRACT 0.10, 15.1, a
    /// trip does not end at its own building. On by default.
    pub skip_origin_building: bool,
}

impl Default for ChooserParams {
    fn default() -> Self {
        Self {
            order: CandidateOrder::Priority,
            rank_penalty_s: 600.0,
            seat_tie_s: 30.0,
            skip_origin_building: true,
        }
    }
}

/// The seat policy table (what the step does around the chooser). Simulated seconds.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SeatParams {
    /// Wait before asking again after a refusal: about 5 frames at the fastest setting
    /// (8 to 12 s each), so a refusal is not asked again every frame, and short against
    /// the 960 s of the shortest quarter of trips.
    pub refusal_retry_s: f32,
    /// Refusals in a row before giving the seat back and choosing again elsewhere:
    /// 3 x 60 s = 3 min, the time a car takes to drive a long block (560 m, 90th percentile
    /// segment, at 5 m/s is 112 s) and come back.
    pub max_refusals: u8,
    /// Wait before choosing again when no candidate has a seat: the time the host's seat
    /// counts were seen to change on (30 min samples) is far longer; 120 s keeps the work
    /// low (one choice per 120 s per waiting vehicle).
    pub no_seat_retry_s: f32,
    /// Cancel the trip (4.3) after waiting this long for a seat: the 25th percentile trip
    /// (960 s) plus the median (2220 s) rounded down to 30 min: a vehicle that waited as
    /// long as a typical trip lasts is not served.
    pub no_seat_limit_s: f32,
}

impl Default for SeatParams {
    fn default() -> Self {
        Self {
            refusal_retry_s: 60.0,
            max_refusals: 3,
            no_seat_retry_s: 120.0,
            no_seat_limit_s: 1800.0,
        }
    }
}

/// What to do after the host refused the hand-over.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum AfterRefusal {
    /// Keep the seat; ask again after this many seconds.
    AskAgainIn(f32),
    /// Give the seat back and choose again, leaving this seat group out.
    ChooseAgain,
}

/// `refusals`: refusals in a row, this one included.
pub fn after_refusal(p: &SeatParams, refusals: u8) -> AfterRefusal {
    if refusals >= p.max_refusals {
        AfterRefusal::ChooseAgain
    } else {
        AfterRefusal::AskAgainIn(p.refusal_retry_s)
    }
}

/// What to do with a choice.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum AfterChoice {
    /// Commit: take a seat in the group (the ledger may still say no if another vehicle
    /// took the last seat earlier in the same commit; then choose again next tick).
    Commit { group: u32 },
    /// Wait and choose again after this many seconds.
    ChooseAgainIn(f32),
    /// Cancel the trip (section 4.3).
    Cancel,
}

/// `waited_s`: seconds the vehicle has waited for a seat so far.
pub fn after_choice(p: &SeatParams, choice: Choice, waited_s: f32) -> AfterChoice {
    match choice {
        Choice::Seat { group, .. } => AfterChoice::Commit { group },
        Choice::NoFreeSeat if waited_s + p.no_seat_retry_s <= p.no_seat_limit_s => {
            AfterChoice::ChooseAgainIn(p.no_seat_retry_s)
        }
        Choice::NoFreeSeat | Choice::Unreachable => AfterChoice::Cancel,
    }
}

/// The lowest bound over the places a seat group is reached at (one side, or two where
/// it may be reached from either direction).
fn bound_of(seats: &SeatView, arr: &mut dyn Arrivals, g: u32) -> f32 {
    let mut b = f32::INFINITY;
    for (k, (n, o)) in seats.sides(g).into_iter().enumerate() {
        if n != NONE {
            b = b.min(arr.bound(n, o) + seats.side_extra_s(g, k));
        }
    }
    b
}

/// Speed C: whether a seat group's arrival is known without more search (at every place).
fn known_of(seats: &SeatView, arr: &dyn Arrivals, g: u32) -> bool {
    seats
        .sides(g)
        .into_iter()
        .all(|(n, _)| n == NONE || arr.known(n))
}

/// The earliest arrival over the places a seat group is reached at.
pub fn arrival_of(seats: &SeatView, arr: &mut dyn Arrivals, g: u32) -> f32 {
    let mut a = f32::INFINITY;
    for (k, (n, o)) in seats.sides(g).into_iter().enumerate() {
        if n != NONE {
            a = a.min(arr.arrival(n, o) + seats.side_extra_s(g, k));
        }
    }
    a
}

/// Chooses by travel time and free seats.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TimeAndSeats {
    pub params: ChooserParams,
}

impl TimeAndSeats {
    /// Calls `f(group, rank penalty, available seats)` for every seat group with a seat
    /// free for this vehicle, of the candidates `ranks`, in the trip's order.
    fn eligible(
        q: &ChooseQuery,
        seats: &SeatView,
        ranks: core::ops::Range<usize>,
        pen: f32,
        skip_origin: bool,
        mut f: impl FnMut(u32, f32, u32),
    ) {
        let start = ranks.start;
        let ids = q.candidates.get(ranks).unwrap_or(&[]);
        for (i, &d) in ids.iter().enumerate() {
            let rank = start + i;
            if d == NONE || d as usize + 1 >= seats.dest_offsets.len() {
                continue;
            }
            for &g in seats.groups_of(d) {
                let gi = g as usize;
                if g == q.exclude || gi >= seats.group_node.len() || seats.group_node[gi] == NONE {
                    continue;
                }
                if skip_origin
                    && q.origin != NONE
                    && seats.group_building.get(gi) == Some(&q.origin)
                {
                    continue;
                }
                let avail = seats.free[gi].saturating_sub(seats.taken[gi]) + u32::from(g == q.held);
                if avail > 0 {
                    f(g, rank as f32 * pen, avail);
                }
            }
        }
    }
}

impl TimeAndSeats {
    /// The best eligible group of the candidates `ranks` (scores: arrival plus `pen` per
    /// place down the list), or `None` if none of them has a reachable free seat.
    fn best(
        &self,
        q: &ChooseQuery,
        seats: &SeatView,
        arr: &mut dyn Arrivals,
        ranks: core::ops::Range<usize>,
        pen: f32,
    ) -> Option<Choice> {
        let tie = self.params.seat_tie_s;
        let skip = self.params.skip_origin_building;
        // The lowest score m, searching only toward groups that may reach it.
        // Speed C: in rounds. A round takes the groups whose arrival is known; one whose bound
        // is above m + tie is left out (its arrival is too); while a group is neither, the
        // search goes a step further (bounds rise, arrivals become known). m is the lowest
        // score of all groups, as when each is searched toward in turn; a planner that knows
        // every arrival at once makes it in one round, as before.
        let mut m = f32::INFINITY;
        let mut every = false;
        loop {
            let mut pending = false;
            Self::eligible(q, seats, ranks.clone(), pen, skip, |g, p, _| {
                if bound_of(seats, arr, g) + p > m + tie {
                    return;
                }
                if !every && !known_of(seats, arr, g) {
                    pending = true;
                    return;
                }
                let a = arrival_of(seats, arr, g);
                if a.is_finite() {
                    m = m.min(a + p);
                }
            });
            if !pending {
                break;
            }
            if !arr.advance() {
                // Nothing more to search step by step: every group left, searched toward.
                every = true;
            }
        }
        if !m.is_finite() {
            return None;
        }
        // Within the tie window, most seats, then lowest score, then group.
        // Every group read here was searched in pass 1 (its bound was below a higher m).
        let mut best: Option<(u32, f32, u32, f32)> = None; // avail, score, group, arrival
        Self::eligible(q, seats, ranks, pen, skip, |g, p, avail| {
            if bound_of(seats, arr, g) + p > m + tie {
                return;
            }
            let a = arrival_of(seats, arr, g);
            let s = a + p;
            if s.is_nan() || s > m + tie {
                return;
            }
            let wins = match best {
                None => true,
                Some((ba, bs, bg, _)) => {
                    avail > ba || (avail == ba && (s < bs || (s == bs && g < bg)))
                }
            };
            if wins {
                best = Some((avail, s, g, a));
            }
        });
        best.map(|(_, _, group, arrival_s)| Choice::Seat { group, arrival_s })
    }
}

impl DestinationChooser for TimeAndSeats {
    fn choose(&self, q: &ChooseQuery, seats: &SeatView, arr: &mut dyn Arrivals) -> Choice {
        let n = q.candidates.len();
        let found = match self.params.order {
            CandidateOrder::Priority => {
                (0..n).find_map(|k| self.best(q, seats, arr, k..k + 1, 0.0))
            }
            CandidateOrder::Penalty => self.best(q, seats, arr, 0..n, self.params.rank_penalty_s),
        };
        if let Some(c) = found {
            return c;
        }
        // Nothing with a seat: is any candidate reachable at all?
        for &d in q.candidates {
            if d == NONE || d as usize + 1 >= seats.dest_offsets.len() {
                continue;
            }
            for &g in seats.groups_of(d) {
                if g == q.exclude || seats.group_node[g as usize] == NONE {
                    continue;
                }
                if bound_of(seats, arr, g).is_finite() && arrival_of(seats, arr, g).is_finite() {
                    return Choice::NoFreeSeat;
                }
            }
        }
        Choice::Unreachable
    }
}

// ---------------------------------------------------------------------------------------
// The book
// ---------------------------------------------------------------------------------------

/// The reservation book (section 4.1) in fixed memory: taken seats per seat group, the
/// group each vehicle slot holds, and per group its holders in the order they took their
/// seats (an intrusive list, so the latest taken is given back first in O(1)).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SeatLedger {
    pub taken: Vec<u32>,
    pub free: Vec<u32>,
    /// Per vehicle slot: the group held, or `NONE`.
    pub held: Vec<u32>,
    prev: Vec<u32>,
    next: Vec<u32>,
    head: Vec<u32>,
    tail: Vec<u32>,
    /// Seats taken and given back since construction (equal when nobody holds one).
    pub takes: u64,
    pub returns: u64,
}

impl SeatLedger {
    /// At construction or rebuild only.
    pub fn new(groups: usize, vehicle_slots: usize) -> Self {
        Self {
            taken: vec![0; groups],
            free: vec![0; groups],
            held: vec![NONE; vehicle_slots],
            prev: vec![NONE; vehicle_slots],
            next: vec![NONE; vehicle_slots],
            head: vec![NONE; groups],
            tail: vec![NONE; groups],
            takes: 0,
            returns: 0,
        }
    }

    /// The commit: `veh` takes a seat in `group` if the book allows (the chooser's
    /// `take_seat` decides). A vehicle that holds another seat gives it back first.
    pub fn take(&mut self, chooser: &dyn DestinationChooser, veh: u32, group: u32) -> bool {
        let (v, g) = (veh as usize, group as usize);
        if v >= self.held.len() || g >= self.taken.len() {
            return false;
        }
        if self.held[v] == group {
            return true;
        }
        if self.held[v] != NONE {
            self.give_back(veh);
        }
        if !chooser.take_seat(&mut self.taken[g], self.free[g]) {
            return false;
        }
        self.held[v] = group;
        self.prev[v] = self.tail[g];
        self.next[v] = NONE;
        match self.tail[g] {
            NONE => self.head[g] = veh,
            t => self.next[t as usize] = veh,
        }
        self.tail[g] = veh;
        self.takes += 1;
        true
    }

    /// Gives `veh`'s seat back, if it holds one. Returns the group.
    pub fn give_back(&mut self, veh: u32) -> Option<u32> {
        let v = veh as usize;
        let g = *self.held.get(v)?;
        if g == NONE {
            return None;
        }
        let gi = g as usize;
        let (p, n) = (self.prev[v], self.next[v]);
        match p {
            NONE => self.head[gi] = n,
            p => self.next[p as usize] = n,
        }
        match n {
            NONE => self.tail[gi] = p,
            n => self.prev[n as usize] = p,
        }
        self.prev[v] = NONE;
        self.next[v] = NONE;
        self.held[v] = NONE;
        self.taken[gi] -= 1;
        self.returns += 1;
        Some(g)
    }

    /// Section 4.1: the host sets a group's free seats. If the taken seats no longer fit,
    /// the latest taken are given back until they do; their vehicles are written to
    /// `lost` (latest first) and must choose again. Returns how many lost their seat; if
    /// `lost` is too short the rest are still given back but not listed (the count says).
    pub fn set_free(&mut self, group: u32, free: u32, lost: &mut [u32]) -> usize {
        let g = group as usize;
        if g >= self.free.len() {
            return 0;
        }
        self.free[g] = free;
        let mut k = 0;
        while self.taken[g] > free {
            let v = self.tail[g];
            if v == NONE {
                break;
            }
            self.give_back(v);
            if let Some(slot) = lost.get_mut(k) {
                *slot = v;
            }
            k += 1;
        }
        k
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rules::signal_core::testkit::mix;
    use crate::rules::FnArrivals;

    /// Arrivals from a function, with the trivial bound 0 (prunes nothing).
    fn fa<F: FnMut(u32, f32) -> f32>(f: F) -> FnArrivals<impl Fn(u32, f32) -> f32, F> {
        FnArrivals {
            bound: |_: u32, _: f32| 0.0,
            arrival: f,
        }
    }
    use crate::rules::test_alloc;

    struct Dests {
        off: Vec<u32>,
        groups: Vec<u32>,
        node: Vec<u32>,
        offset: Vec<f32>,
    }

    impl Dests {
        /// `d` destinations; destination `i` holds groups `per * i .. per * (i + 1)`.
        fn new(d: u32, per: u32) -> Self {
            let n = (d * per) as usize;
            Dests {
                off: (0..=d).map(|i| i * per).collect(),
                groups: (0..d * per).collect(),
                node: (0..n as u32).collect(),
                offset: vec![0.0; n],
            }
        }
        fn view<'a>(&'a self, taken: &'a [u32], free: &'a [u32]) -> SeatView<'a> {
            SeatView {
                dest_offsets: &self.off,
                dest_groups: &self.groups,
                group_node: &self.node,
                group_offset_m: &self.offset,
                group_node2: &[],
                group_offset2_m: &[],
                group_building: &[],
                taken,
                free,
                group_cross: &[],
                cross_price_s: &[],
                group_turn: &[],
                turn_price_s: &[],
                no_cross: false,
                no_turn_at: NONE,
            }
        }
    }

    /// Would prove it wrong: a full group chosen; the trip's order ignored for a small
    /// gain; a large gain ignored; the tie not going to more free seats; the held seat not
    /// counted; the excluded group chosen; `NoFreeSeat` / `Unreachable` confused.
    #[test]
    fn chooses_by_time_order_and_seats() {
        let c = TimeAndSeats {
            params: ChooserParams {
                order: CandidateOrder::Penalty,
                ..ChooserParams::default()
            },
        };
        let ds = Dests::new(3, 2); // groups 0,1 | 2,3 | 4,5
        let times = [500.0, 520.0, 300.0, 900.0, 100.0, f32::INFINITY];
        let arr = |n: u32, _o: f32| times[n as usize];
        let q = ChooseQuery {
            candidates: &[0, 1, 2],
            exclude: NONE,
            held: NONE,
            origin: NONE,
        };
        let taken = [0u32; 6];
        let free = [5, 9, 5, 5, 5, 5];
        // Scores: g0 500, g1 520 (more seats, within 30 s), g2 900, g4 1300.
        assert_eq!(
            c.choose(&q, &ds.view(&taken, &free), &mut fa(arr)),
            Choice::Seat {
                group: 1,
                arrival_s: 520.0
            }
        );
        // Destination 0 full: g2 (300 + 600 = 900) beats g4 (100 + 1200).
        let taken = [5, 9, 0, 0, 0, 0];
        assert!(matches!(
            c.choose(&q, &ds.view(&taken, &free), &mut fa(arr)),
            Choice::Seat { group: 2, .. }
        ));
        // Holding g0: its own seat counts.
        let q_held = ChooseQuery { held: 0, ..q };
        assert!(matches!(
            c.choose(&q_held, &ds.view(&taken, &free), &mut fa(arr)),
            Choice::Seat { group: 0, .. }
        ));
        // Excluding g2 too: g3 (900 + 600) vs g4 (1300): g4.
        let q_ex = ChooseQuery { exclude: 2, ..q };
        assert!(matches!(
            c.choose(&q_ex, &ds.view(&taken, &free), &mut fa(arr)),
            Choice::Seat { group: 4, .. }
        ));
        let full = [5, 9, 5, 5, 5, 5];
        assert_eq!(
            c.choose(&q, &ds.view(&full, &free), &mut fa(arr)),
            Choice::NoFreeSeat
        );
        let q_far = ChooseQuery {
            candidates: &[NONE, 2],
            ..q
        };
        let never = |_: u32, _: f32| f32::INFINITY;
        assert_eq!(
            c.choose(&q_far, &ds.view(&taken, &free), &mut fa(never)),
            Choice::Unreachable
        );
    }

    /// The priority order (contract 0.9, 2.3). Would prove it wrong: a nearer group of a
    /// later id chosen while the first id has a reachable free group; within the id, the
    /// tie not going to more free seats; no fall to the next id when every group of the
    /// first is full, excluded or unreachable; a fall past an id that has one; the held
    /// seat not counted; `NoFreeSeat` / `Unreachable` confused.
    #[test]
    fn priority_order_takes_the_first_id_that_has_a_seat() {
        let c = TimeAndSeats::default();
        assert_eq!(c.params.order, CandidateOrder::Priority);
        let ds = Dests::new(3, 2); // groups 0,1 | 2,3 | 4,5
        let times = [5000.0, 5020.0, 300.0, 900.0, 100.0, f32::INFINITY];
        let arr = |n: u32, _o: f32| times[n as usize];
        let q = ChooseQuery {
            candidates: &[0, 1, 2],
            exclude: NONE,
            held: NONE,
            origin: NONE,
        };
        let free = [5, 9, 5, 5, 5, 5];
        let none = [0u32; 6];
        // The first id, however far: g1 (more seats, within 30 s of g0), not g4 at 100 s.
        assert_eq!(
            c.choose(&q, &ds.view(&none, &free), &mut fa(arr)),
            Choice::Seat {
                group: 1,
                arrival_s: 5020.0
            }
        );
        // The first id full: the second (g2 at 300 s), not the nearer g4 of the third.
        let full0 = [5, 9, 0, 0, 0, 0];
        assert!(matches!(
            c.choose(&q, &ds.view(&full0, &free), &mut fa(arr)),
            Choice::Seat { group: 2, .. }
        ));
        // One seat of g0 left: the first id again.
        let one0 = [4, 9, 0, 0, 0, 0];
        assert!(matches!(
            c.choose(&q, &ds.view(&one0, &free), &mut fa(arr)),
            Choice::Seat { group: 0, .. }
        ));
        // Holding g0 when it is full: its own seat counts.
        let q_held = ChooseQuery { held: 0, ..q };
        assert!(matches!(
            c.choose(&q_held, &ds.view(&full0, &free), &mut fa(arr)),
            Choice::Seat { group: 0, .. }
        ));
        // The first id unreachable: the second.
        let cut0 = |n: u32, o: f32| if n < 2 { f32::INFINITY } else { arr(n, o) };
        assert!(matches!(
            c.choose(&q, &ds.view(&none, &free), &mut fa(cut0)),
            Choice::Seat { group: 2, .. }
        ));
        // The first id full and the second's g2 excluded: g3 of the second, not g4.
        let q_ex = ChooseQuery { exclude: 2, ..q };
        assert!(matches!(
            c.choose(&q_ex, &ds.view(&full0, &free), &mut fa(arr)),
            Choice::Seat { group: 3, .. }
        ));
        // A missing id is passed over.
        let q_gap = ChooseQuery {
            candidates: &[NONE, 2, 0],
            ..q
        };
        assert!(matches!(
            c.choose(&q_gap, &ds.view(&none, &free), &mut fa(arr)),
            Choice::Seat { group: 4, .. }
        ));
        let full = [5, 9, 5, 5, 5, 5];
        assert_eq!(
            c.choose(&q, &ds.view(&full, &free), &mut fa(arr)),
            Choice::NoFreeSeat
        );
        let never = |_: u32, _: f32| f32::INFINITY;
        assert_eq!(
            c.choose(&q, &ds.view(&none, &free), &mut fa(never)),
            Choice::Unreachable
        );
    }

    /// CONTRACT 15.5. Would prove it wrong: a seat group reached from either direction
    /// judged by its own side only (unreachable there, or slower there), or a second side
    /// used where there is none.
    #[test]
    fn a_seat_group_is_reached_from_either_side() {
        let c = TimeAndSeats::default();
        let ds = Dests::new(2, 1); // group 0 (id 0), group 1 (id 1)
        let free = [5, 5];
        let none = [0u32; 2];
        let q = ChooseQuery {
            candidates: &[0, 1],
            exclude: NONE,
            held: NONE,
            origin: NONE,
        };
        // Node 0 (group 0's side) unreachable; node 7 (its other side) at 400 s.
        let arr = |n: u32, _o: f32| match n {
            0 => f32::INFINITY,
            7 => 400.0,
            _ => 100.0,
        };
        let one_side = ds.view(&none, &free);
        assert!(matches!(
            c.choose(&q, &one_side, &mut fa(arr)),
            Choice::Seat { group: 1, .. }
        ));
        let node2 = [7, NONE];
        let off2 = [0.0, 0.0];
        let both = SeatView {
            group_node2: &node2,
            group_offset2_m: &off2,
            ..one_side
        };
        assert_eq!(
            c.choose(&q, &both, &mut fa(arr)),
            Choice::Seat {
                group: 0,
                arrival_s: 400.0
            }
        );
    }

    /// Would prove the book wrong, over a run of 20,000 ticks with 3,000 vehicle slots,
    /// 60 seat groups, refusals (40 % of hand-overs), trips removed by the host at any
    /// time, and the host lowering and raising seats: a group whose taken seats exceed its
    /// free seats after any call; a seat given back by a vehicle that did not hold one;
    /// a vehicle ending its trip still holding a seat; takes != returns at the end; any
    /// allocation in the run.
    #[test]
    fn every_seat_given_back_exactly_once() {
        const SLOTS: usize = 3000;
        const GROUPS: u32 = 60;
        let c = TimeAndSeats::default();
        let sp = SeatParams::default();
        let ds = Dests::new(GROUPS / 3, 3);
        let mut book = SeatLedger::new(GROUPS as usize, SLOTS);
        for g in 0..GROUPS {
            book.set_free(g, 4 + g % 7, &mut []);
        }
        #[derive(Clone, Copy, PartialEq)]
        enum St {
            Idle,
            Choosing { waited: f32 },
            Driving { left: f32 },
            AtCurb { refusals: u8, wait: f32 },
        }
        let mut st = vec![St::Idle; SLOTS];
        let mut exclude = vec![NONE; SLOTS];
        let mut shadow = vec![NONE; SLOTS]; // what the vehicle believes it holds
        let mut lost = [0u32; 64];
        let (mut delivered, mut cancelled, mut removed, mut refusals_n) = (0u64, 0u64, 0, 0);
        let dt = 2.0f32;
        let r = |k: u64| mix(k) % 1000;
        let before = test_alloc::allocations();
        for tick in 0..20_000u64 {
            let rk = |v: usize, k: u64| r(tick * 1_000_003 + v as u64 * 17 + k);
            // Host: lower or raise a group's seats now and then.
            if rk(0, 9) < 100 {
                let g = (rk(1, 10) % GROUPS as u64) as u32;
                let free = (rk(2, 11) % 9) as u32;
                let n = book.set_free(g, free, &mut lost);
                for &v in &lost[..n.min(lost.len())] {
                    assert_eq!(shadow[v as usize], g);
                    shadow[v as usize] = NONE;
                    st[v as usize] = St::Choosing { waited: 0.0 };
                }
                assert!(n <= lost.len());
            }
            for v in 0..SLOTS {
                let vu = v as u32;
                // Host removes trips at any time.
                if st[v] != St::Idle && rk(v, 1) < 2 {
                    if let Some(g) = book.give_back(vu) {
                        assert_eq!(shadow[v], g);
                    }
                    shadow[v] = NONE;
                    st[v] = St::Idle;
                    removed += 1;
                    continue;
                }
                st[v] = match st[v] {
                    St::Idle if rk(v, 2) < 5 => {
                        exclude[v] = NONE;
                        St::Choosing { waited: 0.0 }
                    }
                    St::Idle => St::Idle,
                    St::Choosing { waited } => {
                        let cands = [
                            (rk(v, 3) % 20) as u32,
                            (rk(v, 4) % 20) as u32,
                            NONE,
                            (rk(v, 5) % 20) as u32,
                        ];
                        let q = ChooseQuery {
                            candidates: &cands,
                            exclude: exclude[v],
                            held: NONE,
                            origin: NONE,
                        };
                        let arr = |n: u32, _: f32| {
                            if mix(n as u64 ^ v as u64).is_multiple_of(10) {
                                f32::INFINITY
                            } else {
                                100.0 + (mix(n as u64 + v as u64) % 2000) as f32
                            }
                        };
                        let ch = c.choose(&q, &book_view(&ds, &book), &mut fa(arr));
                        match after_choice(&sp, ch, waited) {
                            AfterChoice::Commit { group } => {
                                if book.take(&c, vu, group) {
                                    shadow[v] = group;
                                    St::Driving {
                                        left: (rk(v, 6) % 600) as f32,
                                    }
                                } else {
                                    St::Choosing {
                                        waited: waited + dt,
                                    }
                                }
                            }
                            AfterChoice::ChooseAgainIn(_) => St::Choosing {
                                waited: waited + dt,
                            },
                            AfterChoice::Cancel => {
                                assert_eq!(book.give_back(vu), None);
                                cancelled += 1;
                                St::Idle
                            }
                        }
                    }
                    St::Driving { left } if left > dt => St::Driving { left: left - dt },
                    St::Driving { .. } => St::AtCurb {
                        refusals: 0,
                        wait: 0.0,
                    },
                    St::AtCurb { refusals, wait } if wait > 0.0 => St::AtCurb {
                        refusals,
                        wait: wait - dt,
                    },
                    St::AtCurb { refusals, .. } => {
                        // 4.2: ask; give the seat back; deliver.
                        if rk(v, 7) < 600 {
                            let g = book.give_back(vu);
                            assert_eq!(g, Some(shadow[v]), "delivered without a seat");
                            shadow[v] = NONE;
                            delivered += 1;
                            St::Idle
                        } else {
                            refusals_n += 1;
                            match after_refusal(&sp, refusals + 1) {
                                AfterRefusal::AskAgainIn(s) => St::AtCurb {
                                    refusals: refusals + 1,
                                    wait: s,
                                },
                                AfterRefusal::ChooseAgain => {
                                    exclude[v] = shadow[v];
                                    assert_eq!(book.give_back(vu), Some(shadow[v]));
                                    shadow[v] = NONE;
                                    St::Choosing { waited: 0.0 }
                                }
                            }
                        }
                    }
                };
                // A vehicle not holding in the shadow holds nothing in the book.
                assert_eq!(book.held[v], shadow[v]);
            }
            for g in 0..GROUPS as usize {
                assert!(book.taken[g] <= book.free[g], "tick {tick} group {g}");
            }
        }
        let allocs = test_alloc::allocations() - before;
        // End of the run: the host removes every trip left.
        for v in 0..SLOTS as u32 {
            book.give_back(v);
        }
        eprintln!(
            "seats: {} taken, {} given back, {delivered} delivered, {cancelled} cancelled, \
             {removed} removed, {refusals_n} refusals",
            book.takes, book.returns
        );
        assert_eq!(book.takes, book.returns);
        assert!(book.taken.iter().all(|&t| t == 0));
        assert!(delivered > 1000 && refusals_n > 1000 && removed > 1000 && cancelled > 0);
        assert_eq!(allocs, 0, "allocated in steady state");
    }

    fn book_view<'a>(ds: &'a Dests, b: &'a SeatLedger) -> SeatView<'a> {
        ds.view(&b.taken, &b.free)
    }

    /// Would prove it wrong: lowering the seats not giving back the latest taken first, or
    /// giving back more than needed.
    #[test]
    fn lowering_gives_back_latest_first() {
        let c = TimeAndSeats::default();
        let mut b = SeatLedger::new(2, 10);
        b.set_free(0, 5, &mut []);
        for v in [3, 1, 4, 0, 2] {
            assert!(b.take(&c, v, 0));
        }
        assert!(!b.take(&c, 9, 0), "above the free seats");
        b.give_back(4);
        let mut lost = [NONE; 4];
        assert_eq!(b.set_free(0, 2, &mut lost), 2);
        assert_eq!(&lost[..2], &[2, 0]);
        assert_eq!(b.taken[0], 2);
        assert_eq!(b.held[3], 0);
        assert_eq!(b.held[1], 0);
    }
}
