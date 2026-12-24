//! L1 point 1 (CONTRACT 27.4, diagnostics, off by default; measure only): the use of lanes.
//! Per road with two and with three lanes a direction, the vehicle-ticks, the adjacent pairs
//! and the entries per lane (over the day and two peak windows); the lane a vehicle is launched
//! into or joins from a lot; the movements taken out of each approach lane and how often two
//! lanes of one approach land in one exit lane while another exit lane stays unused; the lane
//! changes by reason; the vehicles standing over a minute behind a standing leader, whether a
//! lane beside them serves their next node, and whether they asked for it; the requests
//! refused for room in their exit lane while another lane of that road has room (27.4); and,
//! per signalled approach, which turns each lane allows and whether they cross (27.5). Nothing
//! here changes the state: the counts run in the step's serial passes and read only.

#![allow(clippy::needless_range_loop)]

use std::fmt::Write as _;

use crate::net::{Net, TurnKind};
use crate::state::{Next, Phase, Veh};
use crate::NONE;

/// The windows: the whole run, 07:00 to 08:00, 17:30 to 18:30 (seconds of the run's clock).
pub const WINDOWS: [(&str, f64, f64); 3] = [
    ("the day", f64::NEG_INFINITY, f64::INFINITY),
    ("07:00 to 08:00", 25_200.0, 28_800.0),
    ("17:30 to 18:30", 63_000.0, 66_600.0),
];
/// Lane-change reasons (`follow::lane_want`'s order).
pub mod lc_why {
    pub const DEST_KERB: u8 = 1;
    pub const KERB_APPROACH: u8 = 2;
    pub const NEXT_NODE: u8 = 3;
    pub const NAMES: [&str; 4] = [
        "none of the step's reasons",
        "to the kerb on its destination's segment",
        "toward the lane that turns into its stop's kerb lane",
        "its lane has no movement to its next segment",
    ];
}

/// Minute buffers: one taken movement each.
const MINUTE_S: f64 = 60.0;

#[derive(Clone, Debug, Default)]
pub struct LaneCount {
    pub on: bool,
    prev_lane: Vec<u32>,
    prev_phase: Vec<Phase>,
    /// Per window, per lanes a direction (2, 3), per lane number: vehicle-ticks, adjacent pairs,
    /// entries from a box.
    vt: [[[u64; 3]; 2]; 3],
    /// The same, standing (under the standing speed).
    stand: [[[u64; 3]; 2]; 3],
    /// Standing vehicle-ticks on road lanes (per window): all, and at approaches whose
    /// movements cross (27.5: a lane inside one that turns more to the right).
    stand_cross: [[u64; 2]; 3],
    /// Per node: its lanes' movements cross.
    cross_node: Vec<bool>,
    /// Per approach node over the day: 27.4 refusals with another exit lane free (request-ticks),
    /// and standing vehicle-ticks on its lanes.
    room_node: Vec<u64>,
    stand_node: Vec<u64>,
    pairs: [[[u64; 3]; 2]; 3],
    entries: [[[u64; 3]; 2]; 3],
    /// Launches at a kerb (0) and joins from a lot (1), per lanes a direction (1, 2, 3) and lane.
    launch: [[[u64; 3]; 3]; 2],
    /// Lane changes per reason, inward (0) and outward (1).
    lc: [[u64; 2]; 4],
    /// Standing over a minute behind a standing leader on its lane: vehicle-ticks per [a lane
    /// beside serves its next node][it wants to change], and the episodes (first tick).
    queue: [[u64; 2]; 2],
    queue_ep: [[u64; 2]; 2],
    queue_last: Vec<u64>,
    /// Requests refused for the room beyond (27.4): another lane of the same exit road has
    /// room: none (0), one its own lane has a movement to (1), one only another lane of its
    /// approach has a movement to (2), one no lane of its approach reaches (3). Vehicle-ticks and
    /// episodes.
    room: [u64; 4],
    room_ep: [u64; 4],
    room_last: Vec<u64>,
    /// Taken movements over the day and in the morning window.
    mov_taken: [Vec<u64>; 2],
    /// This minute's taken movements, and the minute.
    minute: Vec<u32>,
    minute_no: i64,
    minute_in_am: bool,
    /// Taken movements (day, morning): all; landing in an exit lane another lane of the same
    /// approach used for the same exit in the same minute while another exit lane of that road
    /// was unused by them and reachable from one of the two; crossing a movement another lane
    /// of the same approach took in the same minute (27.5).
    two_into_one: [[u64; 3]; 2],
    /// Scratch: vehicles per lane this tick.
    lane_n: Vec<u16>,
    touched: Vec<u32>,
}

/// Left to right: the turn back, left, through, right.
pub fn rank(k: TurnKind) -> u8 {
    match k {
        TurnKind::UTurn => 0,
        TurnKind::Left => 1,
        TurnKind::Straight => 2,
        TurnKind::Right => 3,
    }
}

fn k_ix(lanes: u8) -> Option<usize> {
    match lanes {
        2 => Some(0),
        3 => Some(1),
        _ => None,
    }
}

impl LaneCount {
    pub fn enable(&mut self, slots: usize, net: &Net) {
        self.on = true;
        self.prev_lane = vec![NONE; slots];
        self.prev_phase = vec![Phase::Free; slots];
        self.queue_last = vec![u64::MAX - 1; slots];
        self.room_last = vec![u64::MAX - 1; slots];
        self.minute = Vec::with_capacity(65_536);
        self.minute_no = i64::MIN;
        self.touched = Vec::with_capacity(slots);
        self.fit(net);
    }

    /// The tables sized by the network (it may be built after `enable`, or rebuilt by an edit).
    fn fit(&mut self, net: &Net) {
        if self.lane_n.len() != net.lanes.len() {
            self.lane_n = vec![0; net.lanes.len()];
        }
        if self.mov_taken[0].len() != net.movements.len() {
            self.mov_taken = [vec![0; net.movements.len()], vec![0; net.movements.len()]];
        }
        if self.room_node.len() != net.node_lanes.len() {
            self.room_node = vec![0; net.node_lanes.len()];
            self.stand_node = vec![0; net.node_lanes.len()];
        }
        if self.cross_node.len() != net.node_lanes.len() {
            self.cross_node = (0..net.node_lanes.len() as u32)
                .map(|n| crosses(net, n))
                .collect();
        }
    }

    /// After the decide: lane changes by reason, and the standing queues. `want_why` gives the
    /// reason of vehicle `i`'s lane-change wish (the drive's own function).
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn after_decide(
        &mut self,
        net: &Net,
        veh: &[Veh],
        next: &[Next],
        order: &[u32],
        lane_items: &dyn Fn(u32) -> (usize, Option<u32>),
        next_node: &dyn Fn(usize) -> u32,
        want_why: &dyn Fn(usize) -> u8,
        tick: u64,
        standing_speed: f32,
    ) {
        for &k in order {
            let i = k as usize;
            let v = &veh[i];
            if v.phase != Phase::Driving {
                continue;
            }
            let ln = &net.lanes[v.lane as usize];
            if ln.is_box() || ln.node == NONE {
                continue;
            }
            let nx = &next[i];
            if nx.lc != 0 {
                let w = want_why(i) as usize;
                self.lc[w.min(3)][usize::from(nx.lc > 0)] += 1;
            }
            if v.stand_s >= 60.0 {
                let (pos, lead) = lane_items(k);
                let held = pos > 0 && lead.is_some_and(|l| veh[l as usize].v < standing_speed);
                if held {
                    let nn = next_node(i);
                    let beside = nn != NONE
                        && [-1i16, 1].iter().any(|d| {
                            let k = ln.lane_no as i16 + d;
                            k >= 0
                                && k < net.node_lanes[ln.node as usize] as i16
                                && crate::follow::lane_reaches(
                                    net,
                                    net.lane_of(ln.node, k as u8),
                                    nn,
                                )
                        });
                    let (a, b) = (usize::from(beside), usize::from(nx.want != 0));
                    self.queue[a][b] += 1;
                    if self.queue_last[i] != tick.wrapping_sub(1) {
                        self.queue_ep[a][b] += 1;
                    }
                    self.queue_last[i] = tick;
                }
            }
        }
    }

    /// In the grants: vehicle `i`'s request for movement `m` refused for the room beyond.
    /// `room_ok(lane)`: whether exit lane `lane` has the room this vehicle needs.
    pub(crate) fn room_refused(
        &mut self,
        net: &Net,
        i: usize,
        m: u32,
        tick: u64,
        room_ok: &dyn Fn(u32) -> bool,
    ) {
        let mv = &net.movements[m as usize];
        let to = &net.lanes[mv.to_lane as usize];
        let from = &net.lanes[mv.from_lane as usize];
        let mut best = 0usize;
        for k in 0..net.node_lanes[to.node as usize] {
            let l2 = net.lane_of(to.node, k);
            if l2 == mv.to_lane || !room_ok(l2) {
                continue;
            }
            let own = net
                .movements_of_lane(mv.from_lane)
                .iter()
                .any(|&x| net.movements[x as usize].to_lane == l2);
            let other = (0..net.node_lanes[from.node as usize]).any(|a| {
                net.movements_of_lane(net.lane_of(from.node, a))
                    .iter()
                    .any(|&x| net.movements[x as usize].to_lane == l2)
            });
            let c = if own {
                1
            } else if other {
                2
            } else {
                3
            };
            best = if best == 0 { c } else { best.min(c) };
        }
        self.room[best] += 1;
        if best == 1 || best == 2 {
            if let Some(x) = self.room_node.get_mut(from.node as usize) {
                *x += 1;
            }
        }
        if self.room_last[i] != tick.wrapping_sub(1) && self.room_last[i] != tick {
            self.room_ep[best] += 1;
        }
        self.room_last[i] = tick;
    }

    /// At the tick's end (after the commit): the census, the entries, launches and joins, the
    /// movements taken. `t_s`: the tick's start, seconds of the run's clock.
    pub(crate) fn end_tick(
        &mut self,
        net: &Net,
        veh: &[Veh],
        order: &[u32],
        t_s: f64,
        standing_speed: f32,
    ) {
        self.fit(net);
        let win: [bool; 3] = core::array::from_fn(|w| t_s >= WINDOWS[w].1 && t_s < WINDOWS[w].2);
        let minute = (t_s / MINUTE_S).floor() as i64;
        if minute != self.minute_no {
            self.flush_minute(net);
            self.minute_no = minute;
            self.minute_in_am = win[1];
        }
        for &k in order {
            let i = k as usize;
            let v = &veh[i];
            let (pl, pp) = (self.prev_lane[i], self.prev_phase[i]);
            let on = v.phase == Phase::Driving || v.phase == Phase::InLot;
            self.prev_lane[i] = if on { v.lane } else { NONE };
            self.prev_phase[i] = v.phase;
            if !on {
                continue;
            }
            let ln = &net.lanes[v.lane as usize];
            if ln.is_box() {
                if pl != v.lane {
                    // A movement taken.
                    self.mov_taken[0][ln.movement as usize] += 1;
                    if win[1] {
                        self.mov_taken[1][ln.movement as usize] += 1;
                    }
                    self.minute.push(ln.movement);
                }
                continue;
            }
            if ln.is_lot() || ln.node == NONE {
                continue;
            }
            let lanes = net.node_lanes[ln.node as usize];
            let no = (ln.lane_no as usize).min(2);
            let standing = v.v < standing_speed;
            if standing {
                let c = self.cross_node[ln.node as usize];
                self.stand_node[ln.node as usize] += 1;
                for w in 0..3 {
                    if win[w] {
                        self.stand_cross[w][0] += 1;
                        self.stand_cross[w][1] += u64::from(c);
                    }
                }
            }
            if pl != v.lane {
                let came = if pl == NONE || pp == Phase::Waiting {
                    Some(0)
                } else if net.lanes[pl as usize].is_lot() {
                    Some(1)
                } else {
                    None
                };
                if let Some(src) = came {
                    self.launch[src][(lanes as usize).clamp(1, 3) - 1][no] += 1;
                } else if net.lanes[pl as usize].is_box() {
                    if let Some(kx) = k_ix(lanes) {
                        for w in 0..3 {
                            if win[w] {
                                self.entries[w][kx][no] += 1;
                            }
                        }
                    }
                }
            }
            if let Some(kx) = k_ix(lanes) {
                for w in 0..3 {
                    if win[w] {
                        self.vt[w][kx][no] += 1;
                        if standing {
                            self.stand[w][kx][no] += 1;
                        }
                    }
                }
                if self.lane_n[v.lane as usize] == 0 {
                    self.touched.push(v.lane);
                }
                self.lane_n[v.lane as usize] += 1;
            }
        }
        for t in 0..self.touched.len() {
            let l = self.touched[t];
            let n = self.lane_n[l as usize];
            let ln = &net.lanes[l as usize];
            if let Some(kx) = k_ix(net.node_lanes[ln.node as usize]) {
                if n >= 2 {
                    for w in 0..3 {
                        if win[w] {
                            self.pairs[w][kx][(ln.lane_no as usize).min(2)] += u64::from(n - 1);
                        }
                    }
                }
            }
            self.lane_n[l as usize] = 0;
        }
        self.touched.clear();
    }

    /// One minute's taken movements: two lanes into one exit lane, and crossings, per approach.
    fn flush_minute(&mut self, net: &Net) {
        let am = self.minute_in_am;
        let key = |m: u32| {
            let mv = &net.movements[m as usize];
            (net.lanes[mv.from_lane as usize].node, m)
        };
        self.minute.sort_unstable_by_key(|&m| key(m));
        let ms = &self.minute;
        let mut a = 0;
        while a < ms.len() {
            let node = key(ms[a]).0;
            let mut b = a;
            while b < ms.len() && key(ms[b]).0 == node {
                b += 1;
            }
            let grp = &ms[a..b];
            for &m in grp {
                let mv = &net.movements[m as usize];
                let exit = net.lanes[mv.to_lane as usize].node;
                // Another lane of this approach into the same exit lane this minute.
                let shared = grp.iter().any(|&o| {
                    let ov = &net.movements[o as usize];
                    ov.from_lane != mv.from_lane && ov.to_lane == mv.to_lane
                });
                let mut flagged = false;
                if shared {
                    // An exit lane of the same road unused by this approach this minute that
                    // this lane, or one of the lanes sharing, reaches.
                    for k in 0..net.node_lanes[exit as usize] {
                        let l2 = net.lane_of(exit, k);
                        if l2 == mv.to_lane
                            || grp.iter().any(|&o| net.movements[o as usize].to_lane == l2)
                        {
                            continue;
                        }
                        let reach = |from: u32| {
                            net.movements_of_lane(from)
                                .iter()
                                .any(|&x| net.movements[x as usize].to_lane == l2)
                        };
                        if reach(mv.from_lane)
                            || grp.iter().any(|&o| {
                                let ov = &net.movements[o as usize];
                                ov.to_lane == mv.to_lane && reach(ov.from_lane)
                            })
                        {
                            flagged = true;
                            break;
                        }
                    }
                }
                let lno = net.lanes[mv.from_lane as usize].lane_no;
                let crosses = grp.iter().any(|&o| {
                    let ov = &net.movements[o as usize];
                    let ono = net.lanes[ov.from_lane as usize].lane_no;
                    (ono < lno && rank(ov.kind) > rank(mv.kind))
                        || (ono > lno && rank(ov.kind) < rank(mv.kind))
                });
                for (w, on) in [(0, true), (1, am)] {
                    if on {
                        self.two_into_one[w][0] += 1;
                        self.two_into_one[w][1] += u64::from(flagged);
                        self.two_into_one[w][2] += u64::from(crosses);
                    }
                }
            }
            a = b;
        }
        self.minute.clear();
    }

    /// Ends the run (the last minute).
    pub fn finish(&mut self, net: &Net) {
        self.flush_minute(net);
    }

    /// The report (markdown). `signalled(node)`: whether the approach `node` ends at a signal.
    pub fn report(&self, title: &str, net: &Net, signalled: &dyn Fn(u32) -> bool) -> String {
        let mut o = String::new();
        let _ = writeln!(o, "### {title}: the use of lanes (L1, CONTRACT 27.4)\n");
        let pct = |x: u64, n: u64| 100.0 * x as f64 / n.max(1) as f64;
        let _ = writeln!(
            o,
            "Shares per lane (lane 0 the innermost, the last the kerb lane), of the vehicle-ticks on road lanes, of the adjacent pairs per tick (the recording's measure: two successive vehicles of one lane), and of the entries from a junction.\n\n| lanes a direction | window | measure | lane 0 | lane 1 | lane 2 | all |\n|---|---|---|---|---|---|---|"
        );
        for kx in 0..2 {
            let nl = kx + 2;
            for (w, win) in WINDOWS.iter().enumerate() {
                for (name, t) in [
                    ("vehicle-ticks", &self.vt),
                    ("standing vehicle-ticks", &self.stand),
                    ("pairs", &self.pairs),
                    ("entries", &self.entries),
                ] {
                    let row = t[w][kx];
                    let n: u64 = row.iter().sum();
                    let cells: Vec<String> = (0..3)
                        .map(|l| {
                            if l < nl {
                                format!("{:.1} %", pct(row[l], n))
                            } else {
                                "–".into()
                            }
                        })
                        .collect();
                    let _ = writeln!(
                        o,
                        "| {nl} | {} | {name} | {} | {} | {} | {n} |",
                        win.0, cells[0], cells[1], cells[2]
                    );
                }
            }
        }
        let _ = writeln!(
            o,
            "\n(a) The lane a vehicle starts on the road in.\n\n| from | lanes a direction | lane 0 | lane 1 | lane 2 |\n|---|---|---|---|---|"
        );
        for (src, name) in ["a kerb", "a lot"].iter().enumerate() {
            for k in 0..3 {
                let row = self.launch[src][k];
                if row.iter().sum::<u64>() == 0 {
                    continue;
                }
                let _ = writeln!(
                    o,
                    "| {name} | {} | {} | {} | {} |",
                    k + 1,
                    row[0],
                    row[1],
                    row[2]
                );
            }
        }
        // (b) Movements out of each approach lane toward each exit road.
        let mut opts = [[0u64; 3]; 4]; // by the number of options (1..3+): taken the k-th from the inside
        let mut pairs_n = [0u64; 4];
        for l in 0..net.lanes.len() as u32 {
            let ln = &net.lanes[l as usize];
            if ln.is_box() || ln.is_lot() || ln.node == NONE {
                continue;
            }
            let ms = net.movements_of_lane(l);
            let mut done: Vec<u32> = Vec::new();
            for &m in ms {
                let e = net.lanes[net.movements[m as usize].to_lane as usize].node;
                if done.contains(&e) {
                    continue;
                }
                done.push(e);
                let mut to: Vec<(u8, u32)> = ms
                    .iter()
                    .filter(|&&x| net.lanes[net.movements[x as usize].to_lane as usize].node == e)
                    .map(|&x| {
                        (
                            net.lanes[net.movements[x as usize].to_lane as usize].lane_no,
                            x,
                        )
                    })
                    .collect();
                to.sort_unstable();
                let n = to.len().min(4);
                pairs_n[n - 1] += 1;
                for (r, &(_, x)) in to.iter().enumerate() {
                    opts[n - 1][r.min(2)] += self.mov_taken[0][x as usize];
                }
            }
        }
        let _ = writeln!(
            o,
            "\n(b) Per (approach lane, exit road): how many movements the network gives, and which the step took (the exit lanes from the inside; taken movements over the day).\n\n| movements given | (lane, exit road) pairs | taken: innermost exit lane | second | third |\n|---|---|---|---|---|"
        );
        for n in 0..4 {
            if pairs_n[n] == 0 {
                continue;
            }
            let t: u64 = opts[n].iter().sum();
            let _ = writeln!(
                o,
                "| {}{} | {} | {} ({:.1} %) | {} | {} |",
                n + 1,
                if n == 3 { "+" } else { "" },
                pairs_n[n],
                opts[n][0],
                pct(opts[n][0], t),
                if n >= 1 {
                    format!("{} ({:.1} %)", opts[n][1], pct(opts[n][1], t))
                } else {
                    "–".into()
                },
                if n >= 2 {
                    format!("{} ({:.1} %)", opts[n][2], pct(opts[n][2], t))
                } else {
                    "–".into()
                },
            );
        }
        for (w, name) in ["the day", "07:00 to 08:00"].iter().enumerate() {
            let t = self.two_into_one[w];
            let _ = writeln!(
                o,
                "\nTaken movements, {name}: {}; into an exit lane another lane of the same approach used in the same minute for the same road while an exit lane of that road went unused and was reachable from one of them: {} ({:.1} %); crossing a movement another lane of the same approach took in the same minute (27.5): {} ({:.1} %).",
                t[0],
                t[1],
                pct(t[1], t[0]),
                t[2],
                pct(t[2], t[0])
            );
        }
        let _ = writeln!(
            o,
            "\n(c) Lane changes made, by the step's reason.\n\n| reason | inward | outward |\n|---|---|---|"
        );
        for (w, name) in lc_why::NAMES.iter().enumerate() {
            let _ = writeln!(o, "| {name} | {} | {} |", self.lc[w][0], self.lc[w][1]);
        }
        let _ = writeln!(
            o,
            "\nStanding over a minute behind a standing leader on its lane (vehicle-ticks; episodes):\n\n| a lane beside reaches its next segment | it wants a lane change | vehicle-ticks | episodes |\n|---|---|---|---|"
        );
        for a in [1, 0] {
            for b in [1, 0] {
                let _ = writeln!(
                    o,
                    "| {} | {} | {} | {} |",
                    if a == 1 { "yes" } else { "no" },
                    if b == 1 { "yes" } else { "no" },
                    self.queue[a][b],
                    self.queue_ep[a][b]
                );
            }
        }
        let rn: u64 = self.room.iter().sum();
        let _ = writeln!(
            o,
            "\n27.4: requests refused for the room in their exit lane: {rn} request-ticks ({} episodes). Another lane of the same road and direction had the room: none {} ({:.1} %); reachable from its own lane {} ({:.1} %); only from another lane of its approach {} ({:.1} %); from no lane of its approach {} ({:.1} %). Episodes in the same order: {} / {} / {} / {}.",
            self.room_ep.iter().sum::<u64>(),
            self.room[0],
            pct(self.room[0], rn),
            self.room[1],
            pct(self.room[1], rn),
            self.room[2],
            pct(self.room[2], rn),
            self.room[3],
            pct(self.room[3], rn),
            self.room_ep[0],
            self.room_ep[1],
            self.room_ep[2],
            self.room_ep[3],
        );
        for (w, win) in WINDOWS.iter().enumerate() {
            let [all, c] = self.stand_cross[w];
            let _ = writeln!(
                o,
                "
Standing vehicle-ticks on road lanes, {}: {all}; on the approaches whose movements cross (27.5, any approach, signalled or not): {c} ({:.1} %).",
                win.0,
                pct(c, all)
            );
        }
        o.push_str(&self.room_by_approach());
        o.push_str(&pair_report(net));
        o.push_str(&approaches(net, signalled, &self.mov_taken[0]));
        o
    }
}

impl LaneCount {
    /// 27.4 per approach: how many approaches had refusals with another exit lane free, how
    /// concentrated they are, and the standing time on those approaches.
    fn room_by_approach(&self) -> String {
        let pct = |x: u64, n: u64| 100.0 * x as f64 / n.max(1) as f64;
        let mut v: Vec<(u64, u64)> = self
            .room_node
            .iter()
            .zip(&self.stand_node)
            .filter(|(r, _)| **r > 0)
            .map(|(r, s)| (*r, *s))
            .collect();
        v.sort_unstable_by(|a, b| b.cmp(a));
        let rn: u64 = v.iter().map(|x| x.0).sum();
        let stand: u64 = self.stand_node.iter().sum();
        let top = |n: usize| -> (u64, u64) {
            v.iter().take(n).fold((0, 0), |a, x| (a.0 + x.0, a.1 + x.1))
        };
        let (r10, s10) = top(10);
        let (r50, s50) = top(50);
        let (_, sall) = top(v.len());
        format!(
            "
27.4 per approach (the day): {} approaches had a refusal for room while another lane of the exit road had it ({rn} request-ticks). The 10 with the most: {:.1} % of those request-ticks, their lanes {:.1} % of all standing vehicle-ticks on road lanes; the 50 with the most: {:.1} % and {:.1} %; all of them: standing {:.1} %.
",
            v.len(),
            pct(r10, rn),
            pct(s10, stand),
            pct(r50, rn),
            pct(s50, stand),
            pct(sall, stand),
        )
    }
}

/// 27.1 (with the rule on): the approach and exit-road pairs the network's movements cannot
/// pair in order, as segment and direction (a to b: the even node).
fn pair_report(net: &Net) -> String {
    let mut s = String::new();
    if net.plan_approaches > 0 {
        s.push_str(&format!(
            "
27.5 as a table: {} approaches governed; {} of the network's movements not built.
",
            net.plan_approaches, net.plan_removed
        ));
    }
    if net.mov_named_exit.is_empty() {
        return s;
    }
    let name = |node: u32| {
        let seg = net.node_segment[node as usize];
        let id = net.segment_ids.get(seg as usize).copied().unwrap_or(NONE);
        format!(
            "{id} {}",
            if node.is_multiple_of(2) {
                "a to b"
            } else {
                "b to a"
            }
        )
    };
    s.push_str(&format!(
        "
27.1: approach and exit-road pairs with two or more turning lanes: {}; whose outer turning lane is offered an exit lane further out than the least-curve pairing names, re-paired with it on the outermost and the rest in order inside it: {} (could not be: {}); those the network's movements cannot pair in order (each turning lane keeps its shortest curve): {}",
        net.pair_multi,
        net.pair_further.0,
        net.pair_further.1,
        net.pair_unmet.len()
    ));
    for (k, &(a, b)) in net.pair_unmet.iter().enumerate() {
        s.push_str(if k == 0 { ": " } else { "; " });
        s.push_str(&format!("{} into {}", name(a), name(b)));
    }
    s.push_str(
        ".
",
    );
    s
}

/// 27.5: whether the movements out of approach `node`'s lanes cross: a lane with a movement
/// more to the right than a movement of a lane outside it.
pub fn crosses(net: &Net, node: u32) -> bool {
    let nl = net.node_lanes[node as usize];
    let r: Vec<(u8, u8)> = (0..nl)
        .map(|k| {
            let rs = net
                .movements_of_lane(net.lane_of(node, k))
                .iter()
                .map(|&m| rank(net.movements[m as usize].kind));
            (rs.clone().min().unwrap_or(9), rs.max().unwrap_or(0))
        })
        .collect();
    (0..r.len()).any(|a| (a + 1..r.len()).any(|b| r[b].0 != 9 && r[a].1 > r[b].0))
}

/// 27.5: per signalled approach with two or three lanes, which turns each lane allows, and
/// whether they cross; what the taken movements were there.
fn approaches(net: &Net, signalled: &dyn Fn(u32) -> bool, taken: &[u64]) -> String {
    let mut o = String::new();
    let names = ["U", "L", "T", "R"];
    // Per lanes a direction: approaches, crossing ones, two lanes into one exit lane; the
    // patterns of allowed turns per lane; taken movements by lane and turn.
    let mut n_app = [0u64; 2];
    let mut n_cross = [0u64; 2];
    let mut n_merge = [0u64; 2];
    let mut patterns: [std::collections::BTreeMap<String, u64>; 2] = Default::default();
    let mut by_lane = [[[0u64; 4]; 3]; 2];
    let mut by_lane_cross = [[[0u64; 4]; 3]; 2];
    for node in 0..net.node_lanes.len() as u32 {
        let nl = net.node_lanes[node as usize];
        let Some(kx) = k_ix(nl) else { continue };
        if !signalled(node) {
            continue;
        }
        let lanes: Vec<u32> = (0..nl).map(|k| net.lane_of(node, k)).collect();
        if lanes.iter().all(|&l| net.movements_of_lane(l).is_empty()) {
            continue;
        }
        n_app[kx] += 1;
        let ranks: Vec<(u8, u8)> = lanes
            .iter()
            .map(|&l| {
                let rs = net
                    .movements_of_lane(l)
                    .iter()
                    .map(|&m| rank(net.movements[m as usize].kind));
                (rs.clone().min().unwrap_or(9), rs.max().unwrap_or(0))
            })
            .collect();
        let cross = (0..lanes.len()).any(|a| {
            (a + 1..lanes.len())
                .any(|b| ranks[a].1 != 0 && ranks[b].0 != 9 && ranks[a].1 > ranks[b].0)
        });
        let mut merge = false;
        for a in 0..lanes.len() {
            for b in a + 1..lanes.len() {
                for &m in net.movements_of_lane(lanes[a]) {
                    let t = net.movements[m as usize].to_lane;
                    if net
                        .movements_of_lane(lanes[b])
                        .iter()
                        .any(|&x| net.movements[x as usize].to_lane == t)
                    {
                        merge = true;
                    }
                }
            }
        }
        n_cross[kx] += u64::from(cross);
        n_merge[kx] += u64::from(merge);
        let pat: Vec<String> = lanes
            .iter()
            .map(|&l| {
                let mut ks = [false; 4];
                for &m in net.movements_of_lane(l) {
                    ks[rank(net.movements[m as usize].kind) as usize] = true;
                }
                let s: String = (0..4).filter(|&r| ks[r]).map(|r| names[r]).collect();
                if s.is_empty() {
                    "-".into()
                } else {
                    s
                }
            })
            .collect();
        *patterns[kx].entry(pat.join(" | ")).or_default() += 1;
        for (k, &l) in lanes.iter().enumerate() {
            for &m in net.movements_of_lane(l) {
                let r = rank(net.movements[m as usize].kind) as usize;
                by_lane[kx][k][r] += taken[m as usize];
                if cross {
                    by_lane_cross[kx][k][r] += taken[m as usize];
                }
            }
        }
    }
    let _ = writeln!(
        o,
        "\n27.5: signalled approaches (the network's movements, `turns.json`).\n\n| lanes a direction | approaches | whose movements cross (a lane inside one that turns more to the right) | with two lanes into one exit lane |\n|---|---|---|---|"
    );
    for kx in 0..2 {
        let _ = writeln!(
            o,
            "| {} | {} | {} | {} |",
            kx + 2,
            n_app[kx],
            n_cross[kx],
            n_merge[kx]
        );
    }
    for kx in 0..2 {
        let _ = writeln!(
            o,
            "\nThe turns each lane allows, {} lanes (from the innermost; U the turn back, L left, T through, R right), the commonest patterns:\n\n| pattern | approaches |\n|---|---|",
            kx + 2
        );
        let mut v: Vec<(&String, &u64)> = patterns[kx].iter().collect();
        v.sort_by(|a, b| b.1.cmp(a.1).then(a.0.cmp(b.0)));
        for (p, n) in v.iter().take(12) {
            let _ = writeln!(o, "| {p} | {n} |");
        }
        let _ = writeln!(
            o,
            "\nWhat the step's vehicles took there over the day, {} lanes, per lane (U / L / T / R); in brackets, at the approaches whose movements cross:\n\n| lane | U | L | T | R |\n|---|---|---|---|---|",
            kx + 2
        );
        for k in 0..kx + 2 {
            let r = by_lane[kx][k];
            let c = by_lane_cross[kx][k];
            let _ = writeln!(
                o,
                "| {k} | {} ({}) | {} ({}) | {} ({}) | {} ({}) |",
                r[0], c[0], r[1], c[1], r[2], c[2], r[3], c[3]
            );
        }
    }
    o
}
