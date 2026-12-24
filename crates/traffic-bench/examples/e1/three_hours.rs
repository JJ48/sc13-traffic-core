//! The first hours against the host's (`--three-hours`): one tally for the stand-alone day
//! (`m3_lots`) and the mock host (`e15_host`), read from the core's state at every tick
//! (its `tick_hook`), so both drives are measured alike. A measure only: no effect on the
//! step.
//!
//! - Vehicles: on a road lane or in a box (`Phase::Driving`, not a lot curve), at each
//!   frame's end (every `ticks_per_frame`-th tick). Standing: speed under 0.05 m/s (also
//!   under 0.5 m/s). Mean speed: over the vehicles at a frame's end, pooled over frames
//!   (vehicle-weighted), and the time-mean of each frame's mean.
//! - Box entries: a vehicle seen in a junction's box at a tick's end that was not in it at
//!   the tick before, or seen on a road beyond a junction it was approaching at the tick
//!   before (passed through within a tick). Exits: seen out of a box it was in, or the pass
//!   within a tick. All junctions, and junctions of three legs or more apart (a junction of
//!   two legs is a bend or a join).
//! - Trip times: first on a road or in a box (a tick's end) to delivery (the driver's).
//! - The whole run: from the window's start (`window.0`) to the drive's end.
//! - Waiting at the origin: given by the driver at the window's end.

use traffic_contract::Direction;
use traffic_core::junction;
use traffic_core::net::Net;
use traffic_core::rules::NONE;
use traffic_core::state::Phase;
use traffic_core::Core;

/// What a vehicle is on, by the core's lanes.
#[derive(Clone, Copy, PartialEq, Eq)]
enum At {
    Other,
    /// A road lane: its node (the approach; a lane change keeps it), the junction at its end.
    Road(u32, u32),
    /// A box: its junction.
    Box(u32),
}

#[derive(Clone, Default)]
pub struct Acc {
    pub frames: u64,
    pub veh: u64,
    pub stand_005: u64,
    pub stand_05: u64,
    pub speed_sum: f64,
    pub frame_mean_sum: f64,
    pub frames_with_veh: u64,
    /// Entries and exits: all junctions; junctions of three legs or more.
    pub box_in: [u64; 2],
    pub box_out: [u64; 2],
    pub delivered: u64,
    pub delivered_same_seg: u64,
    /// Trip times (first on a road to delivery), s, of the trips delivered.
    pub times: Vec<f64>,
}

pub struct ThreeHours {
    /// The tallied window (06:00 to 09:00): `(w0, w1]`.
    pub window: (f64, f64),
    pub ticks_per_frame: u64,
    /// Seconds added to the core's clock (`Core::now`) for the drive's simulated time.
    pub clock_offset_s: f64,
    /// The drive's simulated time at the start of its first tick, if the core's clock does
    /// not run from midnight (the embedded mode): sets `clock_offset_s` at the first tick.
    pub start_s: Option<f64>,
    /// Junctions of three legs or more, by the core's junction index.
    big: Vec<bool>,
    last: Vec<At>,
    pub first_road: Vec<Option<f64>>,
    delivered: Vec<bool>,
    /// [0] the window, [1] the whole run.
    pub acc: [Acc; 2],
    pub first_tick_s: Option<f64>,
    pub last_tick_s: f64,
    pub waiting_at_w1: Option<u64>,
    tick_no: u64,
    seen: Vec<u64>,
    /// Trips on a road or in a box at the last tick.
    active: Vec<u32>,
    stand_since: Vec<Option<f64>>,
    /// At the last frame's end: vehicles on a road or in a box; trips waiting at the origin
    /// (the driver may set its own count, `waiting_end`).
    pub veh_now: u64,
    pub waiting_now: u64,
    pub waiting_end: Option<u64>,
    /// On each hour from the window's start: (s, vehicles, standing 10 min or more, waiting).
    pub hourly: Vec<(f64, u64, u64, u64)>,
    /// Segment 31 inbound, segment 128 inbound into junction 131.
    pub cor: Corridor,
    /// The host's scorecard: 06:00 to 09:00, the whole run, 07:20 to 09:00.
    pub card: HostCard,
    /// Segment 132 inbound into the junction at its end (`THREEH cor2`, `j2`).
    pub cor2: Corridor,
    /// Wait-for cycles on the hour (`THREEH ring`).
    pub rings: Vec<String>,
    /// `--trace-at`: day seconds at which the heads of `trace_node` are traced (`TRACE`).
    pub trace_at: Vec<f64>,
    pub trace_node: u32,
    /// `--watch-132 FROM,TO`: every way into segment 132's four lanes, every grant into them
    /// with CONTRACT 19.6's walk redone after it, and the lanes' state (`WATCH`).
    pub watch: Option<LaneWatch>,
}

impl ThreeHours {
    pub fn new(window: (f64, f64), trips: usize, legs: &[usize]) -> Self {
        Self {
            window,
            ticks_per_frame: 4,
            clock_offset_s: 0.0,
            start_s: None,
            big: legs.iter().map(|&n| n >= 3).collect(),
            last: vec![At::Other; trips],
            first_road: vec![None; trips],
            delivered: vec![false; trips],
            acc: [Acc::default(), Acc::default()],
            first_tick_s: None,
            last_tick_s: f64::NAN,
            waiting_at_w1: None,
            tick_no: 0,
            seen: vec![0; trips],
            active: Vec::with_capacity(8192),
            stand_since: vec![None; trips],
            veh_now: 0,
            waiting_now: 0,
            waiting_end: None,
            hourly: Vec::with_capacity(64),
            card: HostCard::new(
                trips,
                [
                    window,
                    (window.0, f64::INFINITY),
                    (window.0 + 4800.0, window.1),
                ],
            ),
            cor2: {
                let n = Net::node_of(132, Direction::AToB);
                let mut x = Corridor::new(n, n, NONE);
                x.tag = ("cor2", "j2");
                x
            },
            rings: Vec::new(),
            trace_at: Vec::new(),
            trace_node: Net::node_of(132, Direction::AToB),
            watch: None,
            cor: Corridor::new(
                Net::node_of(31, Direction::AToB),
                Net::node_of(128, Direction::AToB),
                131,
            ),
        }
    }

    fn in_window(&self, t: f64) -> bool {
        t > self.window.0 && t <= self.window.1 + 1e-6
    }

    fn big(&self, j: u32) -> bool {
        self.big.get(j as usize).copied().unwrap_or(false)
    }

    fn count(&mut self, t: f64, j: u32, entry: bool) {
        let k = usize::from(self.big(j));
        if entry && k == 1 {
            self.card.box_entry_3legs(t);
        }
        let w = self.in_window(t);
        let all = t > self.window.0;
        for (a, on) in [(0, w), (1, all)] {
            if on {
                let x = if entry {
                    &mut self.acc[a].box_in
                } else {
                    &mut self.acc[a].box_out
                };
                x[0] += 1;
                if k == 1 {
                    x[1] += 1;
                }
            }
        }
    }

    /// At every tick's end (the core's `tick_hook`).
    pub fn tick(&mut self, c: &Core) {
        if self.first_tick_s.is_none() {
            // The junction split needs the core's junctions to be the network's.
            if c.net.junctions.len() != self.big.len() {
                self.big.clear();
            }
            if let Some(s0) = self.start_s {
                self.clock_offset_s = s0 + f64::from(c.tick_s()) - c.now().as_secs_f64();
            }
        }
        let t = c.now().as_secs_f64() + self.clock_offset_s;
        self.first_tick_s.get_or_insert(t);
        self.last_tick_s = t;
        self.tick_no += 1;
        let k = self.tick_no;
        let net = &c.net;
        // Only driving slots: a freed slot may still carry a trip that lives elsewhere.
        for v in c.veh.iter() {
            if v.phase != Phase::Driving {
                continue;
            }
            let i = v.trip.trip.0 as usize;
            if i >= self.last.len() {
                continue;
            }
            let l = &net.lanes[v.lane as usize];
            let at = if l.is_lot() {
                At::Other
            } else if l.is_box() {
                At::Box(l.junction)
            } else {
                At::Road(l.node, l.junction)
            };
            if at == At::Other {
                continue;
            }
            self.seen[i] = k;
            self.first_road[i].get_or_insert(t);
            if v.v < 0.05 {
                self.stand_since[i].get_or_insert(t);
            } else {
                self.stand_since[i] = None;
            }
            let prev = self.last[i];
            if prev == At::Other {
                self.active.push(i as u32);
            }
            self.moved(t, prev, at);
            self.last[i] = at;
        }
        // Those no longer on a road or in a box.
        let mut a = 0;
        while a < self.active.len() {
            let i = self.active[a] as usize;
            if self.seen[i] == k {
                a += 1;
                continue;
            }
            let prev = self.last[i];
            self.moved(t, prev, At::Other);
            self.last[i] = At::Other;
            self.stand_since[i] = None;
            self.active.swap_remove(a);
        }
        let frame_end = c.ticks.is_multiple_of(self.ticks_per_frame);
        let on_hour =
            frame_end && t > self.window.0 && (t / 3600.0 - (t / 3600.0).round()).abs() < 1e-9;
        self.cor.tick(c, t, frame_end, on_hour);
        self.card.tick(c, t);
        self.cor2.tick(c, t, frame_end, on_hour);
        if on_hour {
            let r = rings(c, 600.0);
            self.rings
                .push(format!("THREEH ring hour {:.0} | {r}", t / 3600.0));
        }
        let half = 0.5 * f64::from(c.tick_s());
        if self.trace_at.iter().any(|&x| (x - t).abs() < half) {
            trace(c, t, self.trace_node);
            eprintln!("TRACE {t:.0} rings {}", rings(c, 600.0));
        }
        if let Some(w) = self.watch.as_mut() {
            w.tick(c, t);
        }
        // A frame's end: the vehicles and their speeds.
        if frame_end {
            let (mut n, mut s005, mut s05, mut sp) = (0u64, 0u64, 0u64, 0.0f64);
            for v in c.veh.iter() {
                if v.phase != Phase::Driving || net.lanes[v.lane as usize].is_lot() {
                    continue;
                }
                n += 1;
                s005 += u64::from(v.v < 0.05);
                s05 += u64::from(v.v < 0.5);
                sp += f64::from(v.v);
            }
            let waiting = c.veh.iter().filter(|v| v.phase == Phase::Waiting).count() as u64;
            self.veh_now = n;
            self.waiting_now = waiting;
            let w = self.in_window(t);
            let all = t > self.window.0;
            for (a, on) in [(0, w), (1, all)] {
                if !on {
                    continue;
                }
                let x = &mut self.acc[a];
                x.frames += 1;
                x.veh += n;
                x.stand_005 += s005;
                x.stand_05 += s05;
                x.speed_sum += sp;
                if n > 0 {
                    x.frames_with_veh += 1;
                    x.frame_mean_sum += sp / n as f64;
                }
            }
            if (t - self.window.1).abs() < 1e-6 {
                self.waiting_at_w1.get_or_insert(waiting);
            }
            // On the hour: the vehicles standing 10 minutes or more.
            if all && (t / 3600.0 - (t / 3600.0).round()).abs() < 1e-9 {
                let long = self
                    .active
                    .iter()
                    .filter(|&&i| self.stand_since[i as usize].is_some_and(|s| t - s >= 600.0))
                    .count() as u64;
                self.hourly.push((t, n, long, waiting));
            }
        }
    }

    fn moved(&mut self, t: f64, prev: At, at: At) {
        if prev == at {
            return;
        }
        match (prev, at) {
            (At::Box(j), At::Box(k)) => {
                self.count(t, j, false);
                self.count(t, k, true);
            }
            (_, At::Box(k)) => self.count(t, k, true),
            (At::Box(j), _) => self.count(t, j, false),
            // Passed a junction within the tick.
            (At::Road(n, j), At::Road(m, _)) if n != m && j != NONE => {
                self.count(t, j, true);
                self.count(t, j, false);
            }
            _ => {}
        }
    }

    /// The driver's own count of trips waiting at the origin on the hour `t` (the host's).
    #[allow(dead_code)] // e15_host only
    pub fn set_waiting_hour(&mut self, t: f64, waiting: u64) {
        if let Some(x) = self.hourly.iter_mut().find(|x| (x.0 - t).abs() < 1e-6) {
            x.3 = waiting;
        }
    }

    /// A delivery at `at` s (once per trip).
    pub fn delivered(&mut self, at: f64, trip: usize, same_segment: bool) {
        if trip >= self.delivered.len() || self.delivered[trip] {
            return;
        }
        self.delivered[trip] = true;
        let d = self.first_road[trip].map(|a| at - a);
        let w = self.in_window(at);
        let all = at > self.window.0;
        for (a, on) in [(0, w), (1, all)] {
            if !on {
                continue;
            }
            let x = &mut self.acc[a];
            x.delivered += 1;
            x.delivered_same_seg += u64::from(same_segment);
            if let Some(d) = d {
                x.times.push(d);
            }
        }
    }

    /// The report's lines (`THREEH key window whole`, one per measure), for a table.
    pub fn lines(&mut self) -> String {
        let mut o = String::new();
        let q = |v: &mut Vec<f64>, p: f64| -> f64 {
            if v.is_empty() {
                return f64::NAN;
            }
            v.sort_by(|a, b| a.total_cmp(b));
            let x = (v.len() - 1) as f64 * p;
            let (lo, hi) = (x.floor() as usize, x.ceil() as usize);
            v[lo] + (v[hi] - v[lo]) * (x - lo as f64)
        };
        let mut row = |k: &str, f: &dyn Fn(&mut Acc) -> String, acc: &mut [Acc; 2]| {
            let (a, b) = acc.split_at_mut(1);
            o.push_str(&format!(
                "THREEH {k} | {} | {}\n",
                f(&mut a[0]),
                f(&mut b[0])
            ));
        };
        let acc = &mut self.acc;
        row("frames", &|x| x.frames.to_string(), acc);
        row("delivered", &|x| x.delivered.to_string(), acc);
        row(
            "delivered_same_segment",
            &|x| x.delivered_same_seg.to_string(),
            acc,
        );
        row(
            "delivered_other",
            &|x| (x.delivered - x.delivered_same_seg).to_string(),
            acc,
        );
        row(
            "trip_time_p50_s",
            &|x| format!("{:.0}", q(&mut x.times, 0.5)),
            acc,
        );
        row(
            "trip_time_p90_s",
            &|x| format!("{:.0}", q(&mut x.times, 0.9)),
            acc,
        );
        row(
            "vehicles_mean",
            &|x| format!("{:.1}", x.veh as f64 / x.frames.max(1) as f64),
            acc,
        );
        row(
            "standing_share_005",
            &|x| format!("{:.3}", x.stand_005 as f64 / x.veh.max(1) as f64),
            acc,
        );
        row(
            "standing_share_05",
            &|x| format!("{:.3}", x.stand_05 as f64 / x.veh.max(1) as f64),
            acc,
        );
        row(
            "speed_mean_pooled_m_s",
            &|x| format!("{:.2}", x.speed_sum / x.veh.max(1) as f64),
            acc,
        );
        row(
            "speed_time_mean_m_s",
            &|x| format!("{:.2}", x.frame_mean_sum / x.frames_with_veh.max(1) as f64),
            acc,
        );
        row("box_in_all", &|x| x.box_in[0].to_string(), acc);
        row("box_out_all", &|x| x.box_out[0].to_string(), acc);
        row("box_in_3legs", &|x| x.box_in[1].to_string(), acc);
        row("box_out_3legs", &|x| x.box_out[1].to_string(), acc);
        o.push_str(&format!(
            "THREEH end | vehicles {} | waiting_at_origin {} |
",
            self.veh_now,
            self.waiting_end.unwrap_or(self.waiting_now)
        ));
        for &(t, n, long, w) in &self.hourly {
            o.push_str(&format!(
                "THREEH hour {:.0} | vehicles {n} | standing_10min {long} | waiting {w} |
",
                t / 3600.0
            ));
        }
        // The hour from which the count standing 10 minutes or more never falls again.
        let h = &self.hourly;
        let mut from = h.len().saturating_sub(1);
        while from > 0 && h[from].2 >= h[from - 1].2 {
            from -= 1;
        }
        if let Some(&(t, ..)) = h.get(from) {
            o.push_str(&format!(
                "THREEH standing_10min_never_falls_from_hour {:.0}
",
                t / 3600.0
            ));
        }
        o.push_str(&format!(
            "THREEH clock first_tick {:.0} last_tick {:.0} window {:.0}..{:.0} waiting_at_w1 {:?} legs_split {}\n",
            self.first_tick_s.unwrap_or(f64::NAN),
            self.last_tick_s,
            self.window.0,
            self.window.1,
            self.waiting_at_w1,
            !self.big.is_empty()
        ));
        o.push_str(&self.cor.lines());
        o.push_str(&self.card.lines());
        o.push_str(&self.cor2.lines());
        for r in &self.rings {
            o.push_str(r);
            o.push('\n');
        }
        o
    }
}

/// The head states at one approach (`THREEH j`): granted and in the box at the next tick;
/// granted and still on the approach at the next tick; refused by the light; a conflicting
/// movement held; a gap or priority; the room beyond; the movement beyond a short exit lane
/// (a chain not granted through); no request decided at the tick.
pub const HEAD_STATES: [&str; 8] = [
    "granted_entered",
    "granted_not_entered",
    "light",
    "conflict_held",
    "gap_or_priority",
    "room_beyond",
    "short_exit",
    "no_request",
];
const MAX_EXITS: usize = 8;
/// On the hour: (s, at rest on the rest node, on the approach, on each exit, head states so far).
pub type CorHour = (f64, u64, u64, Vec<u64>, [u64; 8]);

/// The corridor (`THREEH cor` and `THREEH j`): vehicles at rest on one node on the hour, and
/// at one approach to a junction the head of each lane at every tick: its state
/// (`HEAD_STATES`) by the exit it asks for (its granted movement's, or the movement of its
/// request), and the longest unbroken stand of a head (the same vehicle at the front of its
/// lane, under 0.05 m/s).
pub struct Corridor {
    /// The node whose vehicles at rest are counted (segment 31 inbound).
    pub rest_node: u32,
    /// The approach (segment 128 inbound) and its junction (131).
    pub head_node: u32,
    pub junction: u32,
    lanes: Vec<u32>,
    /// Exit nodes of the junction from the approach (filled at the first tick).
    pub exits: Vec<u32>,
    /// `[state][exit + 1]` (0: no exit known), head-ticks over the whole run.
    pub counts: [[u64; MAX_EXITS + 1]; 8],
    /// Per lane: the head (slot, trip) and its exit, granted at the last tick.
    pending: Vec<Option<(u32, u32, usize)>>,
    /// Per lane: the head's trip and the start of its stand.
    stand: Vec<(u32, Option<f64>)>,
    /// The longest stand: seconds, its end (s), the trip.
    pub longest: (f64, f64, u32),
    /// On the hour: (s, at rest on `rest_node`, on `head_node`, on each exit, head states so far).
    pub hourly: Vec<CorHour>,
    heads: Vec<Option<(usize, f32)>>,
    in_box: Vec<u32>,
    /// At the last frame's end: (s, at rest on `rest_node`).
    pub last_rest: (f64, u64),
    /// The tags of its lines (`cor`, `j`), for a second approach (`cor2`, `j2`).
    pub tag: (&'static str, &'static str),
}

impl Corridor {
    pub fn new(rest_node: u32, head_node: u32, junction: u32) -> Self {
        Self {
            rest_node,
            head_node,
            junction,
            lanes: Vec::new(),
            exits: Vec::new(),
            counts: [[0; MAX_EXITS + 1]; 8],
            pending: Vec::new(),
            stand: Vec::new(),
            longest: (0.0, f64::NAN, u32::MAX),
            hourly: Vec::with_capacity(64),
            heads: Vec::new(),
            in_box: Vec::with_capacity(64),
            last_rest: (f64::NAN, 0),
            tag: ("cor", "j"),
        }
    }

    fn exit_of(&self, c: &Core, m: u32) -> usize {
        if m == NONE {
            return 0;
        }
        let mv = &c.net.movements[m as usize];
        if mv.junction != self.junction {
            return 0;
        }
        let n = c.net.lanes[mv.to_lane as usize].node;
        self.exits.iter().position(|&x| x == n).map_or(0, |k| k + 1)
    }

    pub fn tick(&mut self, c: &Core, t: f64, frame_end: bool, on_hour: bool) {
        let net = &c.net;
        if self.lanes.is_empty() {
            for (k, l) in net.lanes.iter().enumerate() {
                if l.node == self.head_node && !l.is_box() && !l.is_lot() {
                    self.lanes.push(k as u32);
                }
            }
            if self.junction == NONE {
                if let Some(&l) = self.lanes.first() {
                    self.junction = net.lanes[l as usize].junction;
                }
            }
            for mv in &net.movements {
                let from = net.lanes[mv.from_lane as usize].node;
                let to = net.lanes[mv.to_lane as usize].node;
                if from == self.head_node
                    && mv.junction == self.junction
                    && !self.exits.contains(&to)
                    && self.exits.len() < MAX_EXITS
                {
                    self.exits.push(to);
                }
            }
            self.pending = vec![None; self.lanes.len()];
            self.stand = vec![(u32::MAX, None); self.lanes.len()];
            self.heads = vec![None; self.lanes.len()];
        }
        self.heads.iter_mut().for_each(|h| *h = None);
        self.in_box.clear();
        for (slot, v) in c.veh.iter().enumerate() {
            if v.phase != Phase::Driving {
                continue;
            }
            let l = &net.lanes[v.lane as usize];
            if l.is_box() && l.junction == self.junction {
                self.in_box.push(v.trip.trip.0);
            }
            if l.node != self.head_node {
                continue;
            }
            if let Some(k) = self.lanes.iter().position(|&x| x == v.lane) {
                if self.heads[k].is_none_or(|(_, s)| v.s > s) {
                    self.heads[k] = Some((slot, v.s));
                }
            }
        }
        // Grants of the last tick: in the box now, or not.
        for k in 0..self.lanes.len() {
            if let Some((_, trip, e)) = self.pending[k].take() {
                let st = usize::from(!self.in_box.contains(&trip));
                self.counts[st][e] += 1;
            }
        }
        for k in 0..self.lanes.len() {
            let Some((slot, _)) = self.heads[k] else {
                self.stand[k] = (u32::MAX, None);
                continue;
            };
            let v = &c.veh[slot];
            let trip = v.trip.trip.0;
            // Its stand at the front.
            if self.stand[k].0 != trip {
                self.stand[k] = (trip, None);
            }
            if v.v < 0.05 {
                let since = *self.stand[k].1.get_or_insert(t);
                if t - since > self.longest.0 {
                    self.longest = (t - since, t, trip);
                }
            } else {
                self.stand[k].1 = None;
            }
            let granted =
                v.ncommit > 0 && net.movements[v.commits[0] as usize].junction == self.junction;
            if granted {
                let e = self.exit_of(c, v.commits[0]);
                self.pending[k] = Some((slot as u32, trip, e));
                continue;
            }
            let e = self.exit_of(c, c.debug_want(slot).1);
            let st = match c.grant_refusal(slot) {
                Some(r) => 1 + usize::from(r.clamp(1, 5)),
                None => 7,
            };
            self.counts[st][e] += 1;
        }
        if frame_end {
            let mut rest = 0u64;
            let mut on_head = 0u64;
            let mut on_exit = vec![0u64; self.exits.len()];
            for v in c.veh.iter() {
                if v.phase != Phase::Driving {
                    continue;
                }
                let l = &net.lanes[v.lane as usize];
                if l.is_box() || l.is_lot() {
                    continue;
                }
                rest += u64::from(l.node == self.rest_node && v.v < 0.05);
                on_head += u64::from(l.node == self.head_node);
                if let Some(x) = self.exits.iter().position(|&n| n == l.node) {
                    on_exit[x] += 1;
                }
            }
            self.last_rest = (t, rest);
            if on_hour {
                let mut tot = [0u64; 8];
                for (s, row) in self.counts.iter().enumerate() {
                    tot[s] = row.iter().sum();
                }
                self.hourly.push((t, rest, on_head, on_exit, tot));
            }
        }
    }

    pub fn lines(&self) -> String {
        let o = self.lines_cor();
        if self.tag == ("cor", "j") {
            return o;
        }
        o.replace("THREEH cor ", &format!("THREEH {} ", self.tag.0))
            .replace("THREEH j ", &format!("THREEH {} ", self.tag.1))
    }

    fn lines_cor(&self) -> String {
        let end = Some(self.last_rest);
        let mut o = String::new();
        let seg = |n: u32| format!("{}{}", n / 2, if n.is_multiple_of(2) { "AB" } else { "BA" });
        let exits: Vec<String> = self.exits.iter().map(|&n| seg(n)).collect();
        o.push_str(&format!(
            "THREEH cor rest_node {} head_node {} junction {} exits {:?} lanes {}\n",
            seg(self.rest_node),
            seg(self.head_node),
            self.junction,
            exits,
            self.lanes.len()
        ));
        for (t, rest, on_head, on_exit, _) in &self.hourly {
            o.push_str(&format!(
                "THREEH cor hour {:.0} | rest {rest} | on_head {on_head} | on_exits {on_exit:?} |\n",
                t / 3600.0
            ));
        }
        if let Some((t, rest)) = end {
            o.push_str(&format!(
                "THREEH cor end {:.0} | rest {rest} |\n",
                t / 3600.0
            ));
        }
        o.push_str(&format!(
            "THREEH cor head_longest_stand_s {:.0} start {:.0} ending {:.0} trip {}\n",
            self.longest.0,
            self.longest.1 - self.longest.0,
            self.longest.1,
            self.longest.2
        ));
        let mut head = String::from("THREEH j state | all | no_exit");
        for e in &exits {
            head.push_str(&format!(" | {e}"));
        }
        o.push_str(&head);
        o.push('\n');
        for (s, name) in HEAD_STATES.iter().enumerate() {
            let row = &self.counts[s];
            let all: u64 = row.iter().sum();
            o.push_str(&format!("THREEH j {name} | {all}"));
            for x in row.iter().take(self.exits.len() + 1) {
                o.push_str(&format!(" | {x}"));
            }
            o.push('\n');
        }
        for (t, .., tot) in &self.hourly {
            o.push_str(&format!("THREEH j hour {:.0} | {tot:?}\n", t / 3600.0));
        }
        o
    }
}

/// The host's own scorecard (`THREEHC`), counted the host's way, from samples every
/// `every_s` of simulated time only:
/// - a trip done: caught by some sample on a road lane (not a box, not a lot curve) and not
///   found driving anywhere by a later sample, created at or after `created_from_s`; its time
///   is the last sample that saw it on a road minus its creation; it counts in the span of
///   the sample that no longer finds it;
/// - vehicles on road lanes only; stopped: under `stopped_m_s`; the mean speed over the same
///   vehicle-samples, the stopped included;
/// - spans: `spans[k]`, `(from, to]`.
pub struct HostCard {
    pub every_s: f64,
    pub stopped_m_s: f32,
    pub created_from_s: f64,
    pub spans: [(f64, f64); 3],
    /// Per trip (by trip id): its creation, s (NaN: unknown, not counted).
    pub created_s: Vec<f64>,
    last_road: Vec<f64>,
    present: Vec<u64>,
    active: Vec<u32>,
    sample_no: u64,
    pub done: [u64; 3],
    pub times: [Vec<f64>; 3],
    pub samples: [u64; 3],
    pub road_veh: [u64; 3],
    pub stopped: [u64; 3],
    pub speed_sum: [f64; 3],
    /// Box entries at junctions of 3+ legs (every tick, as `Acc::box_in`), per span.
    pub box_in_3legs: [u64; 3],
}

impl HostCard {
    pub fn new(trips: usize, spans: [(f64, f64); 3]) -> Self {
        Self {
            every_s: 120.0,
            stopped_m_s: 0.008,
            created_from_s: spans[1].0,
            spans,
            created_s: vec![f64::NAN; trips],
            last_road: vec![f64::NAN; trips],
            present: vec![0; trips],
            active: Vec::with_capacity(8192),
            sample_no: 0,
            done: [0; 3],
            times: [Vec::new(), Vec::new(), Vec::new()],
            samples: [0; 3],
            road_veh: [0; 3],
            stopped: [0; 3],
            speed_sum: [0.0; 3],
            box_in_3legs: [0; 3],
        }
    }

    fn spans_of(&self, t: f64) -> [bool; 3] {
        self.spans.map(|(a, b)| t > a + 1e-6 && t <= b + 1e-6)
    }

    pub fn box_entry_3legs(&mut self, t: f64) {
        let on = self.spans_of(t);
        for k in 0..3 {
            self.box_in_3legs[k] += u64::from(on[k]);
        }
    }

    /// At every tick's end; samples when `t` is a multiple of `every_s`.
    pub fn tick(&mut self, c: &Core, t: f64) {
        let r = t / self.every_s;
        if (r - r.round()).abs() > 1e-9 {
            return;
        }
        self.sample_no += 1;
        let n = self.sample_no;
        let on = self.spans_of(t);
        let (mut veh, mut st, mut sp) = (0u64, 0u64, 0.0f64);
        for v in c.veh.iter() {
            if v.phase != Phase::Driving {
                continue;
            }
            let i = v.trip.trip.0 as usize;
            if i >= self.present.len() {
                continue;
            }
            self.present[i] = n;
            let l = &c.net.lanes[v.lane as usize];
            if l.is_box() || l.is_lot() {
                continue;
            }
            if self.last_road[i].is_nan() {
                self.active.push(i as u32);
            }
            self.last_road[i] = t;
            veh += 1;
            st += u64::from(v.v < self.stopped_m_s);
            sp += f64::from(v.v);
        }
        for k in 0..3 {
            if on[k] {
                self.samples[k] += 1;
                self.road_veh[k] += veh;
                self.stopped[k] += st;
                self.speed_sum[k] += sp;
            }
        }
        let mut a = 0;
        while a < self.active.len() {
            let i = self.active[a] as usize;
            if self.present[i] == n {
                a += 1;
                continue;
            }
            self.active.swap_remove(a);
            let cr = self.created_s[i];
            if cr.is_nan() || cr < self.created_from_s - 1e-6 {
                continue;
            }
            for k in 0..3 {
                if on[k] {
                    self.done[k] += 1;
                    self.times[k].push(self.last_road[i] - cr);
                }
            }
        }
    }

    pub fn lines(&mut self) -> String {
        let q = |v: &mut Vec<f64>, p: f64| -> f64 {
            if v.is_empty() {
                return f64::NAN;
            }
            v.sort_by(|a, b| a.total_cmp(b));
            let x = (v.len() - 1) as f64 * p;
            let (lo, hi) = (x.floor() as usize, x.ceil() as usize);
            v[lo] + (v[hi] - v[lo]) * (x - lo as f64)
        };
        let mut o = String::new();
        let mut row = |k: &str, f: &mut dyn FnMut(usize) -> String| {
            o.push_str(&format!("THREEHC {k} | {} | {} | {}\n", f(0), f(1), f(2)));
        };
        let s = &mut *self;
        row("samples", &mut |k| s.samples[k].to_string());
        row("trips_done", &mut |k| s.done[k].to_string());
        row("time_p50_s", &mut |k| {
            format!("{:.0}", q(&mut s.times[k], 0.5))
        });
        row("time_p90_s", &mut |k| {
            format!("{:.0}", q(&mut s.times[k], 0.9))
        });
        row("road_vehicles_mean", &mut |k| {
            format!("{:.1}", s.road_veh[k] as f64 / s.samples[k].max(1) as f64)
        });
        row("stopped_share", &mut |k| {
            format!("{:.3}", s.stopped[k] as f64 / s.road_veh[k].max(1) as f64)
        });
        row("speed_m_s", &mut |k| {
            format!("{:.3}", s.speed_sum[k] / s.road_veh[k].max(1) as f64)
        });
        row("box_in_3legs", &mut |k| s.box_in_3legs[k].to_string());
        o
    }
}

/// "segment:direction:lane" of a road lane.
fn lane_name(c: &Core, lane: u32) -> String {
    let l = &c.net.lanes[lane as usize];
    if l.is_box() {
        return format!("box{}@{}", lane, l.junction);
    }
    let n = l.node;
    format!(
        "{}:{}:{}",
        n / 2,
        if n.is_multiple_of(2) { "AB" } else { "BA" },
        l.lane_no
    )
}

/// Per road lane, its head (the front vehicle driving on it): slot.
fn heads_of(c: &Core) -> Vec<u32> {
    let mut h = vec![NONE; c.net.lanes.len()];
    for (k, v) in c.veh.iter().enumerate() {
        if v.phase != Phase::Driving {
            continue;
        }
        let x = &mut h[v.lane as usize];
        if *x == NONE || c.veh[*x as usize].s < v.s {
            *x = k as u32;
        }
    }
    h
}

/// The movement a vehicle holds or asks for: its first grant, else its request.
fn mov_of(c: &Core, slot: usize) -> u32 {
    let v = &c.veh[slot];
    if v.ncommit > 0 {
        v.commits[0]
    } else {
        c.debug_want(slot).1
    }
}

/// Wait-for cycles as the stand-alone anatomy counts them (`m3_lots`, hourly rows): a head of
/// a road lane standing over `over_s` waits for the lane its movement leads to; an edge when
/// that lane's head stands over `over_s` too. Returns "cycles N heads M | lanes ...".
pub fn rings(c: &Core, over_s: f32) -> String {
    let heads = heads_of(c);
    let stood = |l: u32| -> bool {
        let h = heads[l as usize];
        h != NONE && {
            let v = &c.veh[h as usize];
            v.v < 0.05 && v.stand_s > over_s && !c.net.lanes[l as usize].is_box()
        }
    };
    let n = heads.len();
    let next: Vec<u32> = (0..n as u32)
        .map(|l| {
            if !stood(l) {
                return NONE;
            }
            let m = mov_of(c, heads[l as usize] as usize);
            if m == NONE {
                return NONE;
            }
            let to = c.net.movements[m as usize].to_lane;
            if stood(to) {
                to
            } else {
                NONE
            }
        })
        .collect();
    let mut state = vec![0u8; n];
    let (mut cycles, mut inc) = (0u32, 0u32);
    let mut names = Vec::new();
    for s0 in 0..n {
        if state[s0] != 0 || next[s0] == NONE {
            continue;
        }
        let mut path = Vec::new();
        let mut x = s0 as u32;
        loop {
            let xu = x as usize;
            if state[xu] == 1 {
                let from = path.iter().position(|&y| y == x).unwrap();
                cycles += 1;
                inc += (path.len() - from) as u32;
                let ring: Vec<String> = path[from..]
                    .iter()
                    .map(|&y| format!("{}@{}", lane_name(c, y), c.net.lanes[y as usize].junction))
                    .collect();
                names.push(ring.join(" "));
                break;
            }
            if state[xu] == 2 {
                break;
            }
            state[xu] = 1;
            path.push(x);
            if next[xu] == NONE {
                break;
            }
            x = next[xu];
        }
        for y in path {
            state[y as usize] = 2;
        }
    }
    format!("cycles {cycles} heads {inc} | {}", names.join(" / "))
}

/// One vehicle as the trace prints it.
fn trace_line(c: &Core, slot: usize, depth: usize) -> String {
    let v = &c.veh[slot];
    let m = mov_of(c, slot);
    let (kind, to, j) = if m == NONE {
        ("-".to_string(), "-".to_string(), -1)
    } else {
        let mv = &c.net.movements[m as usize];
        (
            format!("{:?}", mv.kind),
            lane_name(c, mv.to_lane),
            mv.junction as i64,
        )
    };
    let why = match c.grant_refusal(slot) {
        Some(1) => "light",
        Some(2) => "conflict_held",
        Some(3) => "gap",
        Some(4) => "room_beyond",
        Some(5) => "short_exit",
        Some(_) => "other",
        None if v.ncommit > 0 => "granted",
        None => "no_request",
    };
    format!(
        "{}trip {} on {} s {:.1} v {:.2} stood {:.0} s | mov {} {kind} at j {j} to {to} | {why} | ncommit {} | dest {}",
        "  ".repeat(depth),
        v.trip.trip.0,
        lane_name(c, v.lane),
        v.s,
        v.v,
        v.stand_s,
        m as i64,
        v.ncommit,
        if v.dest_node == NONE {
            "-".to_string()
        } else {
            format!(
                "{}:{}",
                v.dest_node / 2,
                if v.dest_node.is_multiple_of(2) { "AB" } else { "BA" }
            )
        }
    )
}

/// The trips the vehicle waits for, from the core's own view (`Core::debug_trip`) of its
/// requested movement: the holders of conflicting movements held, the vehicles holding the
/// movement itself, and the exit lane's tail.
fn waits_for(c: &Core, slot: usize) -> Vec<u32> {
    let v = &c.veh[slot];
    let m = mov_of(c, slot);
    let text = c.debug_trip(v.trip.trip.0);
    let mut out = Vec::new();
    let mut inside = false;
    for l in text.lines() {
        let t = l.trim_start();
        if t.starts_with("movement ") {
            inside = m != NONE && t.starts_with(&format!("movement {m}:"));
            continue;
        }
        if t.starts_with("on lane") || t.starts_with("gap view") {
            inside = false;
        }
        if !inside {
            continue;
        }
        if t.starts_with("holds it: trip ")
            || t.starts_with("holder of ")
            || t.starts_with("exit lane tail: trip ")
        {
            if let Some(x) = t.split("trip ").nth(1).and_then(|r| r.split(' ').next()) {
                if let Ok(x) = x.parse::<u32>() {
                    if x != v.trip.trip.0 && !out.contains(&x) {
                        out.push(x);
                    }
                }
            }
        }
    }
    out
}

/// `TRACE`: the heads of `node`'s lanes and what they wait for, followed three steps deep.
pub fn trace(c: &Core, t: f64, node: u32) {
    let heads = heads_of(c);
    let slot_of = |trip: u32| {
        c.veh
            .iter()
            .position(|v| v.phase == Phase::Driving && v.trip.trip.0 == trip)
    };
    for (l, ln) in c.net.lanes.iter().enumerate() {
        if ln.node != node || ln.is_box() || heads[l] == NONE {
            continue;
        }
        let h = heads[l] as usize;
        eprintln!("TRACE {t:.0} head of {}:", lane_name(c, l as u32));
        let mut seen = vec![c.veh[h].trip.trip.0];
        let mut level = vec![(h, 0usize)];
        while let Some((s, d)) = level.pop() {
            eprintln!("TRACE {t:.0} {}", trace_line(c, s, d));
            if d >= 3 {
                continue;
            }
            for x in waits_for(c, s).into_iter().rev() {
                if seen.contains(&x) || seen.len() >= 16 {
                    continue;
                }
                seen.push(x);
                if let Some(k) = slot_of(x) {
                    level.push((k, d + 1));
                }
            }
        }
        for line in c.debug_trip(c.veh[h].trip.trip.0).lines() {
            let tt = line.trim_start();
            if tt.starts_with("movement ")
                || tt.starts_with("route nodes")
                || tt.starts_with("holder of ")
                || tt.starts_with("holds it")
                || tt.starts_with("exit lane tail")
                || tt.starts_with("grant test")
                || tt.starts_with("beyond the requested")
            {
                eprintln!("TRACE {t:.0}   | {line}");
            }
        }
    }
}

/// `WATCH`: segment 132's lanes over a window (a diagnosis of CONTRACT 19.6; measures only).
pub struct LaneWatch {
    pub window: (f64, f64),
    /// The segment watched (132 by default).
    pub seg: u32,
    lanes: Vec<u32>,
    /// By trip: (lane, ncommit, tick) when last seen driving.
    prev: Vec<(u32, u8, u64)>,
    n: u64,
    ring_refusals: u64,
    state: Vec<String>,
    /// Per lane of 132: the cycle of waits through it at the last tick (lanes), and the
    /// edges of every lane at the last tick (to-lane or NONE).
    cycle: Vec<Vec<u32>>,
    edges: Vec<u32>,
}

impl LaneWatch {
    pub fn new(window: (f64, f64)) -> Self {
        Self {
            window,
            seg: 132,
            lanes: Vec::new(),
            prev: Vec::new(),
            n: 0,
            ring_refusals: 0,
            state: Vec::new(),
            cycle: Vec::new(),
            edges: Vec::new(),
        }
    }

    fn head(c: &Core, l: u32) -> Option<usize> {
        c.lists
            .lane(l)
            .iter()
            .copied()
            .find(|&x| {
                let v = &c.veh[x as usize];
                v.phase == Phase::Driving && v.lane == l
            })
            .map(|x| x as usize)
    }

    /// The bench's copy of CONTRACT 19.6's walk (`tick.rs`, `wait_walk`), from `b`'s head
    /// back to `b`, at most four steps, as text.
    fn walk(c: &Core, b: u32) -> String {
        let mut out = String::new();
        let mut l = b;
        for _ in 0..4 {
            let Some(h) = Self::head(c, l) else {
                out += &format!(" {} no head: stops", lane_name(c, l));
                return out;
            };
            let hv = &c.veh[h];
            let m = c.debug_want(h).1;
            if hv.ncommit > 0 || m == NONE {
                out += &format!(
                    " {} head {} {}: stops",
                    lane_name(c, l),
                    hv.trip.trip.0,
                    if hv.ncommit > 0 {
                        "holds a grant"
                    } else {
                        "wants nothing"
                    }
                );
                return out;
            }
            let w = c.net.movements[m as usize].to_lane;
            let room = junction::grant_room(&c.net, &c.p, &c.veh, &c.lists, w);
            let need = junction::room_needed(&c.net, &c.p, hv, w);
            out += &format!(
                " {} head {} wants {} (room {:.1} need {:.1})",
                lane_name(c, l),
                hv.trip.trip.0,
                lane_name(c, w),
                room,
                need
            );
            if w == b {
                out += ": back to B, closes";
                return out;
            }
            if room >= need {
                out += ": has room, stops";
                return out;
            }
            l = w;
        }
        out += ": four steps, stops";
        out
    }

    pub fn tick(&mut self, c: &Core, t: f64) {
        if t < self.window.0 - 10.0 || t > self.window.1 {
            return;
        }
        if self.lanes.is_empty() {
            for (k, l) in c.net.lanes.iter().enumerate() {
                if !l.is_box() && !l.is_lot() && l.node / 2 == self.seg {
                    self.lanes.push(k as u32);
                }
            }
            self.state = vec![String::new(); self.lanes.len()];
            self.cycle = vec![Vec::new(); self.lanes.len()];
            eprintln!(
                "WATCH segment {}: {}",
                self.seg,
                c.debug_segment(self.seg).replace('\n', " | ")
            );
        }
        let show = t >= self.window.0;
        let rr = c.ring_refusals;
        if show && rr != self.ring_refusals {
            eprintln!("WATCH {t:.0} ring refusals +{}", rr - self.ring_refusals);
        }
        self.ring_refusals = rr;
        self.n += 1;
        let n = self.n;
        for v in c.veh.iter() {
            if v.phase != Phase::Driving {
                continue;
            }
            let i = v.trip.trip.0 as usize;
            if i >= self.prev.len() {
                self.prev.resize(i + 1, (NONE, 0, 0));
            }
            let (pl, pn, stamp) = self.prev[i];
            let was = stamp + 1 == n;
            if show && self.lanes.contains(&v.lane) && (!was || pl != v.lane) {
                let from = if !was {
                    if pl == NONE {
                        "never seen driving before: a launch or a join".to_string()
                    } else {
                        format!(
                            "not driving the tick before; last seen driving on {} {} ticks ago (ncommit {pn}): a put",
                            lane_name(c, pl),
                            n - stamp
                        )
                    }
                } else {
                    let fl = &c.net.lanes[pl as usize];
                    let kind = if fl.is_box() {
                        "out of the box: a grant"
                    } else if fl.is_lot() {
                        "off a lot curve: a join"
                    } else if fl.node == c.net.lanes[v.lane as usize].node {
                        "a lane change"
                    } else {
                        "a jump: the host's put or relocation"
                    };
                    format!("from {} ({kind})", lane_name(c, pl))
                };
                let room = junction::grant_room(&c.net, &c.p, &c.veh, &c.lists, v.lane);
                eprintln!(
                    "WATCH {t:.0} enter {} trip {} s {:.1} v {:.1} {from} | room left {room:.1}",
                    lane_name(c, v.lane),
                    v.trip.trip.0,
                    v.s,
                    v.v
                );
            }
            let new_from = if was { pn } else { 0 };
            if show && v.ncommit > new_from {
                for q in new_from as usize..v.ncommit as usize {
                    let m = v.commits[q];
                    let mv = &c.net.movements[m as usize];
                    if !self.lanes.contains(&mv.to_lane) {
                        continue;
                    }
                    let b = mv.to_lane;
                    let room = junction::grant_room(&c.net, &c.p, &c.veh, &c.lists, b);
                    let need = junction::room_needed(&c.net, &c.p, v, b);
                    eprintln!(
                        "WATCH {t:.0} grant trip {} on {} mov {m} {:?} at j {} into {} | room after {room:.1} need {need:.1}{} | walk:{}",
                        v.trip.trip.0,
                        lane_name(c, v.lane),
                        mv.kind,
                        mv.junction,
                        lane_name(c, b),
                        if room < need { " LAST ROOM" } else { "" },
                        Self::walk(c, b)
                    );
                }
            }
            self.prev[i] = (v.lane, v.ncommit, n);
        }
        // Waits on full lanes: a head without a grant, wanting a lane with no room for it.
        let edges: Vec<u32> = (0..c.net.lanes.len() as u32)
            .map(|l| {
                if c.net.lanes[l as usize].is_box() {
                    return NONE;
                }
                let Some(h) = Self::head(c, l) else {
                    return NONE;
                };
                let hv = &c.veh[h];
                let m = c.debug_want(h).1;
                if hv.ncommit > 0 || m == NONE {
                    return NONE;
                }
                let w = c.net.movements[m as usize].to_lane;
                let full = junction::grant_room(&c.net, &c.p, &c.veh, &c.lists, w)
                    < junction::room_needed(&c.net, &c.p, hv, w);
                if full {
                    w
                } else {
                    NONE
                }
            })
            .collect();
        for k in 0..self.lanes.len() {
            let start = self.lanes[k];
            let mut cyc = vec![start];
            let mut x = edges[start as usize];
            while x != NONE && x != start && cyc.len() < 64 && !cyc.contains(&x) {
                cyc.push(x);
                x = edges[x as usize];
            }
            if x != start {
                cyc.clear();
            }
            if show && cyc != self.cycle[k] && !cyc.is_empty() {
                let names: Vec<String> = cyc
                    .iter()
                    .map(|&l| {
                        let was = !self.edges.is_empty() && self.edges[l as usize] != NONE;
                        format!("{}{}", lane_name(c, l), if was { "" } else { "(new)" })
                    })
                    .collect();
                eprintln!(
                    "WATCH {t:.0} cycle through {} closes: {} lanes, waits new this tick marked: {}",
                    lane_name(c, start),
                    cyc.len(),
                    names.join(" ")
                );
            } else if show && cyc.is_empty() && !self.cycle[k].is_empty() {
                eprintln!("WATCH {t:.0} cycle through {} opens", lane_name(c, start));
            }
            self.cycle[k] = cyc;
        }
        self.edges = edges;
        if !show {
            return;
        }
        for (k, &l) in self.lanes.iter().enumerate() {
            let n = c
                .lists
                .lane(l)
                .iter()
                .filter(|&&x| {
                    c.veh[x as usize].phase == Phase::Driving && c.veh[x as usize].lane == l
                })
                .count();
            let room = junction::grant_room(&c.net, &c.p, &c.veh, &c.lists, l);
            let st = match Self::head(c, l) {
                Some(h) => {
                    let hv = &c.veh[h];
                    let m = mov_of(c, h);
                    let to = if m == NONE {
                        "-".to_string()
                    } else {
                        lane_name(c, c.net.movements[m as usize].to_lane)
                    };
                    format!(
                        "n {n} room {:.0} head {} wants {to}{} v {:.1}",
                        room.max(-99.0),
                        hv.trip.trip.0,
                        if hv.ncommit > 0 { " (granted)" } else { "" },
                        if hv.v < 0.05 { 0.0 } else { 1.0 }
                    )
                }
                None => format!("n {n} room {:.0} no head", room.max(-99.0)),
            };
            if st != self.state[k] {
                eprintln!("WATCH {t:.0} lane {} {st}", lane_name(c, l));
                self.state[k] = st;
            }
        }
    }
}
