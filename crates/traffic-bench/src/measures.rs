//! Traffic measures, from what the step leaves after every frame: trips finished, waiting,
//! cancelled; durations; vehicles standing longer than 5 simulated minutes; re-routes;
//! vehicles per green at the busiest signals; and the trace of the turn-pocket corridor.
//!
//! Everything is observed at frame ends, so it is as fine as the frames: a vehicle that
//! crosses a junction is counted when a frame first shows it in the box or past it, and is
//! credited to the current green of its group if that group showed green or yellow at
//! either end of the frame; otherwise it is counted as crossing on red.

use crate::driver::{Frame, Observer};
use crate::stats::percentile_sorted;
use std::collections::HashMap;
use traffic_contract as tc;

pub const STANDING_LIMIT_S: f64 = 300.0;
const STANDING_M_S: f32 = 0.05;

#[derive(Clone, Copy, Debug, Default)]
struct SlotTrack {
    trip: u32,
    /// Since when the vehicle stands, if it does.
    standing_since: Option<tc::SimTime>,
    /// The road (segment index * 2 + direction) last seen on.
    last_road: Option<u32>,
    /// The junction whose box it was last seen in (the crossing is already counted).
    in_box: Option<u32>,
}

#[derive(Clone, Debug, Default)]
pub struct GreenStats {
    pub junction: u32,
    /// Vehicles per completed green (green + yellow), per group.
    pub per_green: Vec<u32>,
    pub crossings: u64,
    pub on_red: u64,
}

pub struct Measures {
    pub delivered: u64,
    pub cancelled: [u64; 5],
    pub refused: u64,
    pub seats_taken: u64,
    pub seats_returned: u64,
    /// Per trip id: first time seen on the network (a frame end), delivery time (the
    /// event's tick).
    pub first_on: Vec<Option<tc::SimTime>>,
    pub finished: Vec<Option<tc::SimTime>>,
    /// Per trip id: 0 not ended, 1 delivered, 2 + reason cancelled.
    pub ended: Vec<u8>,
    pub standing_over_limit: u64,
    pub over_limit_trips: Vec<bool>,
    pub max_standing_s: f64,
    pub peak_on_network: u32,
    pub last_waiting: u32,
    pub last_on_network: u32,
    pub reroutes: u64,
    pub relaunched_by_edit: u64,
    /// (time s, on network, waiting) every `sample_every_s`.
    pub series: Vec<(f64, u32, u32)>,
    pub sample_every_s: f64,
    next_sample: f64,
    slots: Vec<SlotTrack>,
    // Signals.
    head_junction: Vec<u32>,
    /// (junction index, segment id, end) -> group.
    approach_group: HashMap<(u32, u32, u8), u8>,
    seg_id: Vec<u32>,
    seg_index: HashMap<u32, u32>,
    junction_index: HashMap<u32, u32>,
    signal_of_junction: HashMap<u32, usize>,
    pub greens: Vec<GreenStats>,
    current: Vec<[u32; 2]>,
    was_on: Vec<[bool; 2]>,
    /// Per signal and group: its approach roads (segment index * 2 + direction).
    group_roads: Vec<[Vec<u32>; 2]>,
    /// Per road: vehicles through it in its group's current green.
    approach_now: Vec<u32>,
    /// Vehicles through one approach per ended green of its group (zeros included).
    pub approach_greens: Vec<u32>,
}

impl Measures {
    pub fn new(trips: usize) -> Self {
        Measures {
            delivered: 0,
            cancelled: [0; 5],
            refused: 0,
            seats_taken: 0,
            seats_returned: 0,
            first_on: vec![None; trips],
            finished: vec![None; trips],
            ended: vec![0; trips],
            standing_over_limit: 0,
            over_limit_trips: vec![false; trips],
            max_standing_s: 0.0,
            peak_on_network: 0,
            last_waiting: 0,
            last_on_network: 0,
            reroutes: 0,
            relaunched_by_edit: 0,
            series: Vec::new(),
            sample_every_s: 60.0,
            next_sample: 0.0,
            slots: Vec::new(),
            head_junction: Vec::new(),
            approach_group: HashMap::new(),
            seg_id: Vec::new(),
            seg_index: HashMap::new(),
            junction_index: HashMap::new(),
            signal_of_junction: HashMap::new(),
            greens: Vec::new(),
            current: Vec::new(),
            was_on: Vec::new(),
            group_roads: Vec::new(),
            approach_now: Vec::new(),
            approach_greens: Vec::new(),
        }
    }

    pub fn cancelled_total(&self) -> u64 {
        self.cancelled.iter().sum()
    }

    /// Trip durations in seconds: from creation to delivery, and from first seen on the
    /// network to delivery (the baseline's definition).
    pub fn durations(&self, created_at: &[tc::SimTime]) -> (Vec<f64>, Vec<f64>) {
        let mut from_created = Vec::new();
        let mut from_road = Vec::new();
        for (t, end) in self.finished.iter().enumerate() {
            if let Some(end) = end {
                from_created.push(end.as_secs_f64() - created_at[t].as_secs_f64());
                if let Some(on) = self.first_on[t] {
                    from_road.push(end.as_secs_f64() - on.as_secs_f64());
                }
            }
        }
        from_created.sort_by(|a, b| a.total_cmp(b));
        from_road.sort_by(|a, b| a.total_cmp(b));
        (from_created, from_road)
    }

    /// The vehicle standing longest at the last frame: (trip, since).
    pub fn longest_standing(&self) -> Option<(u32, tc::SimTime)> {
        self.slots
            .iter()
            .filter(|t| t.trip != u32::MAX)
            .filter_map(|t| t.standing_since.map(|s| (t.trip, s)))
            .min_by_key(|&(trip, s)| (s, trip))
    }

    /// When trip `t` was first seen on the network, if it was.
    pub fn first_on_at(&self, t: usize) -> Option<tc::SimTime> {
        self.first_on.get(t).copied().flatten()
    }

    /// When trip `t` was delivered, if it was.
    pub fn finished_at(&self, t: usize) -> Option<tc::SimTime> {
        self.finished.get(t).copied().flatten()
    }

    /// Trip `t` stood longer than the limit (5 minutes) at least once.
    pub fn stood_over_limit(&self, t: usize) -> bool {
        self.over_limit_trips.get(t).copied().unwrap_or(false)
    }

    /// Trips created that never reached the network by the end.
    pub fn never_on_network(&self) -> usize {
        self.first_on.iter().filter(|x| x.is_none()).count()
    }

    /// The busiest signals by crossings: (junction index, crossings, greens, mean and p50 of
    /// vehicles per green, crossings on red).
    pub fn busiest_signals(&self, n: usize) -> Vec<(u32, u64, usize, f64, u32, u64)> {
        let mut v: Vec<_> = self
            .greens
            .iter()
            .map(|g| {
                let mut s = g.per_green.clone();
                s.sort_unstable();
                let mean = if s.is_empty() {
                    0.0
                } else {
                    s.iter().sum::<u32>() as f64 / s.len() as f64
                };
                (
                    g.junction,
                    g.crossings,
                    s.len(),
                    mean,
                    percentile_sorted(&s, 50.0).unwrap_or(0),
                    g.on_red,
                )
            })
            .collect();
        v.sort_by(|a, b| b.1.cmp(&a.1).then(a.0.cmp(&b.0)));
        v.truncate(n);
        v
    }

    fn count_crossing(
        &mut self,
        junction: u32,
        seg_index: u32,
        dir: tc::Direction,
        out: &tc::StepOutput,
    ) {
        let Some(&k) = self.signal_of_junction.get(&junction) else {
            return;
        };
        let end = match dir {
            tc::Direction::AToB => 1u8,
            tc::Direction::BToA => 0u8,
        };
        let Some(&g) = self
            .approach_group
            .get(&(junction, self.seg_id[seg_index as usize], end))
        else {
            return;
        };
        self.greens[k].crossings += 1;
        let light =
            signal_view(out, k, junction).map_or(tc::Light::Red, |s| s.groups[g as usize].light);
        // Lights are seen at frame ends: the crossing happened while the group was green or
        // yellow if it was so at either end of the frame.
        if light == tc::Light::Red && !self.was_on[k][g as usize] {
            self.greens[k].on_red += 1;
        } else {
            self.current[k][g as usize] += 1;
            let road = (seg_index * 2 + dir.index() as u32) as usize;
            if let Some(x) = self.approach_now.get_mut(road) {
                *x += 1;
            }
        }
    }
}

/// The signal view of junction `j`, expected at position `k` (signalled junctions in network
/// order); found by search if the step orders them otherwise.
pub fn signal_view<'a>(out: &tc::StepOutput<'a>, k: usize, j: u32) -> Option<&'a tc::SignalView> {
    match out.signals.get(k) {
        Some(s) if s.junction == j => Some(s),
        _ => out.signals.iter().find(|s| s.junction == j),
    }
}

fn arrives_at(s: &tc::Segment, d: tc::Direction) -> tc::JunctionId {
    match d {
        tc::Direction::AToB => s.junction_b,
        tc::Direction::BToA => s.junction_a,
    }
}

impl Observer for Measures {
    fn rebuilt(&mut self, n: &tc::Network) {
        self.junction_index = n
            .junctions
            .iter()
            .enumerate()
            .map(|(i, j)| (j.id.0, i as u32))
            .collect();
        self.seg_id = n.segments.iter().map(|s| s.id.0).collect();
        self.seg_index = n
            .segments
            .iter()
            .enumerate()
            .map(|(i, s)| (s.id.0, i as u32))
            .collect();
        self.head_junction = n
            .segments
            .iter()
            .flat_map(|s| {
                [tc::Direction::AToB, tc::Direction::BToA].map(|d| {
                    self.junction_index
                        .get(&arrives_at(s, d).0)
                        .copied()
                        .unwrap_or(u32::MAX)
                })
            })
            .collect();
        self.approach_group.clear();
        let mut signalled = Vec::new();
        for (ji, j) in n.junctions.iter().enumerate() {
            if j.signal.is_none() {
                continue;
            }
            signalled.push(ji as u32);
            for a in &j.approaches {
                if let Some(g) = a.signal_group {
                    let end = matches!(a.end, tc::SegmentEnd::B) as u8;
                    self.approach_group.insert((ji as u32, a.segment.0, end), g);
                }
            }
        }
        // Keep the counts of signals that stay; the road edit keeps junction indices.
        if self.greens.len() != signalled.len() {
            self.greens = signalled
                .iter()
                .map(|&j| GreenStats {
                    junction: j,
                    ..Default::default()
                })
                .collect();
            self.current = vec![[0; 2]; signalled.len()];
            self.was_on = vec![[false; 2]; signalled.len()];
        }
        self.signal_of_junction = signalled.iter().enumerate().map(|(k, &j)| (j, k)).collect();
        // Approach roads per signal and group.
        let seg_of: HashMap<u32, u32> = n
            .segments
            .iter()
            .enumerate()
            .map(|(i, s)| (s.id.0, i as u32))
            .collect();
        self.group_roads = vec![[Vec::new(), Vec::new()]; signalled.len()];
        for (k, &ji) in signalled.iter().enumerate() {
            for a in &n.junctions[ji as usize].approaches {
                if let (Some(g), Some(&si)) = (a.signal_group, seg_of.get(&a.segment.0)) {
                    let d = match a.end {
                        tc::SegmentEnd::B => tc::Direction::AToB,
                        tc::SegmentEnd::A => tc::Direction::BToA,
                    };
                    self.group_roads[k][g.min(1) as usize].push(si * 2 + d.index() as u32);
                }
            }
        }
        self.approach_now = vec![0; n.segments.len() * 2];
        for s in &mut self.slots {
            s.last_road = None;
            s.in_box = None;
        }
    }

    fn frame(&mut self, f: &Frame, out: &tc::StepOutput) {
        for e in out.events {
            match e.event {
                tc::Event::SeatTaken { .. } => self.seats_taken += 1,
                tc::Event::SeatReturned { .. } => self.seats_returned += 1,
                tc::Event::Refused { .. } => self.refused += 1,
                tc::Event::Delivered { trip, .. } => {
                    self.delivered += 1;
                    if let Some(x) = self.finished.get_mut(trip.0 as usize) {
                        *x = Some(e.at);
                    }
                    if let Some(x) = self.ended.get_mut(trip.0 as usize) {
                        *x = 1;
                    }
                }
                tc::Event::Cancelled { trip, reason } => {
                    self.cancelled[reason as usize] += 1;
                    if let Some(x) = self.ended.get_mut(trip.0 as usize) {
                        *x = 2 + reason as u8;
                    }
                }
            }
        }
        if self.slots.len() < out.vehicles.len() {
            self.slots.resize(
                out.vehicles.len(),
                SlotTrack {
                    trip: u32::MAX,
                    ..Default::default()
                },
            );
        }
        for (slot, v) in out.vehicles.iter().enumerate() {
            let on = matches!(
                v.state,
                tc::VehicleState::OnRoad | tc::VehicleState::InBox | tc::VehicleState::InLot
            );
            let mut tr = self.slots[slot];
            if tr.trip != v.trip.0 || !on {
                tr = SlotTrack {
                    trip: if on { v.trip.0 } else { u32::MAX },
                    ..Default::default()
                };
            }
            if on {
                let t = v.trip.0 as usize;
                if t < self.first_on.len() && self.first_on[t].is_none() {
                    self.first_on[t] = Some(out.now);
                }
                // Standing.
                if v.speed_m_s.abs() < STANDING_M_S {
                    let since = *tr.standing_since.get_or_insert(out.now);
                    let s = out.now.as_secs_f64() - since.as_secs_f64();
                    self.max_standing_s = self.max_standing_s.max(s);
                    if s > STANDING_LIMIT_S
                        && t < self.over_limit_trips.len()
                        && !self.over_limit_trips[t]
                    {
                        self.over_limit_trips[t] = true;
                        self.standing_over_limit += 1;
                    }
                } else {
                    tr.standing_since = None;
                }
                // Crossings at signals.
                match v.place {
                    tc::Place::Road {
                        segment, direction, ..
                    } => {
                        let road = segment * 2 + direction.index() as u32;
                        if let Some(prev) = tr.last_road {
                            if prev != road && tr.in_box.is_none() {
                                let j = self
                                    .head_junction
                                    .get(prev as usize)
                                    .copied()
                                    .unwrap_or(u32::MAX);
                                let d = if prev % 2 == 0 {
                                    tc::Direction::AToB
                                } else {
                                    tc::Direction::BToA
                                };
                                self.count_crossing(j, prev / 2, d, out);
                            }
                        }
                        tr.last_road = Some(road);
                        tr.in_box = None;
                    }
                    tc::Place::Box { junction, turn, .. } if tr.in_box != Some(junction) => {
                        let from = f
                            .network
                            .junctions
                            .get(junction as usize)
                            .and_then(|j| j.turns.get(turn as usize))
                            .and_then(|t| {
                                let si = *self.seg_index.get(&t.from_segment.0)?;
                                Some((si, t.from_direction))
                            });
                        if let Some((si, d)) = from {
                            self.count_crossing(junction, si, d, out);
                        }
                        tr.in_box = Some(junction);
                    }
                    _ => {}
                }
            }
            self.slots[slot] = tr;
        }
        // Close greens that ended.
        for k in 0..self.greens.len() {
            let Some(s) = signal_view(out, k, self.greens[k].junction) else {
                continue;
            };
            for g in 0..2 {
                let on = s.groups[g].light != tc::Light::Red;
                if self.was_on[k][g] && !on {
                    self.greens[k].per_green.push(self.current[k][g]);
                    self.current[k][g] = 0;
                    for &road in &self.group_roads[k][g] {
                        let x = &mut self.approach_now[road as usize];
                        self.approach_greens.push(*x);
                        *x = 0;
                    }
                }
                self.was_on[k][g] = on;
            }
        }
        self.peak_on_network = self.peak_on_network.max(out.census.vehicles);
        self.last_on_network = out.census.vehicles;
        self.last_waiting = out.census.waiting;
        self.reroutes = out.stats.reroutes;
        self.relaunched_by_edit = out.stats.relaunched_by_edit;
        let now_s = out.now.as_secs_f64();
        if now_s >= self.next_sample {
            self.series
                .push((now_s, out.census.vehicles, out.census.waiting));
            self.next_sample = now_s + self.sample_every_s;
        }
    }
}

/// One frame of the pocket corridor's trace.
#[derive(Clone, Debug)]
pub struct PocketRow {
    pub now_s: f64,
    /// The light and timer of the pocket approach's group.
    pub light: tc::Light,
    pub timer_s: f32,
    /// (trip, 'U' upstream or 'P' pocket segment, lane, offset, speed), front first.
    pub vehicles: Vec<(u32, char, u8, f32, f32)>,
}

/// The trace of the turn-pocket corridor: the segment before the pocket and the pocket
/// segment, toward the signal; and the case to watch, the last car before the pocket
/// standing with a green ahead.
pub struct PocketTrace {
    pub upstream: u32,
    pub pocket: u32,
    pub dir: tc::Direction,
    pub signal_junction: u32,
    group: Option<u8>,
    signal_k: Option<usize>,
    pub rows: Vec<PocketRow>,
    /// Simulated seconds the group showed green while the front vehicle of the upstream
    /// segment's innermost lane stood within `near_m` of the lane's end.
    pub blocked_green_s: f64,
    /// Simulated seconds the pocket lane (lane 0 of the pocket segment) was full.
    pub pocket_full_s: f64,
    pub near_m: f32,
}

impl PocketTrace {
    pub fn new(upstream: u32, pocket: u32, dir: tc::Direction, signal_junction: u32) -> Self {
        PocketTrace {
            upstream,
            pocket,
            dir,
            signal_junction,
            group: None,
            signal_k: None,
            rows: Vec::new(),
            blocked_green_s: 0.0,
            pocket_full_s: 0.0,
            near_m: 15.0,
        }
    }

    pub fn to_csv(&self) -> String {
        let mut s = String::from("now_s,light,timer_s,trip,segment,lane,offset_m,speed_m_s\n");
        for r in &self.rows {
            if r.vehicles.is_empty() {
                s += &format!("{:.1},{:?},{:.1},,,,,\n", r.now_s, r.light, r.timer_s);
            }
            for &(trip, seg, lane, off, v) in &r.vehicles {
                s += &format!(
                    "{:.1},{:?},{:.1},{trip},{seg},{lane},{off:.2},{v:.3}\n",
                    r.now_s, r.light, r.timer_s
                );
            }
        }
        s
    }
}

impl Observer for PocketTrace {
    fn rebuilt(&mut self, n: &tc::Network) {
        let j = &n.junctions[self.signal_junction as usize];
        let pocket_id = n.segments[self.pocket as usize].id;
        let end = if self.dir == tc::Direction::AToB {
            tc::SegmentEnd::B
        } else {
            tc::SegmentEnd::A
        };
        self.group = j
            .approaches
            .iter()
            .find(|a| a.segment == pocket_id && a.end == end)
            .and_then(|a| a.signal_group);
        self.signal_k = n.junctions[..self.signal_junction as usize]
            .iter()
            .filter(|j| j.signal.is_some())
            .count()
            .into();
    }

    fn frame(&mut self, f: &Frame, out: &tc::StepOutput) {
        let view = self
            .signal_k
            .and_then(|k| signal_view(out, k, self.signal_junction));
        let (light, timer_s) = match (view, self.group) {
            (Some(s), Some(g)) => (s.groups[g as usize].light, s.groups[g as usize].timer_s),
            _ => (tc::Light::Red, 0.0),
        };
        let mut row = PocketRow {
            now_s: out.now.as_secs_f64(),
            light,
            timer_s,
            vehicles: Vec::new(),
        };
        let d = self.dir.index();
        let mut front_inner_upstream: Option<(f32, f32)> = None;
        let mut pocket_used = 0.0f32;
        for (seg, tag) in [(self.pocket, 'P'), (self.upstream, 'U')] {
            for e in out
                .segment_lists
                .list(seg as usize * 2 + d)
                .iter()
                .filter(|e| e.alive)
            {
                let v = &out.vehicles[e.slot.0 as usize];
                if let tc::Place::Road { lane, offset_m, .. } = v.place {
                    row.vehicles
                        .push((v.trip.0, tag, lane, offset_m, v.speed_m_s));
                    let len = f
                        .script
                        .trips
                        .get(v.trip.0 as usize)
                        .map_or(6.0, |t| t.vehicle.length_m);
                    if tag == 'U' && lane == 0 && front_inner_upstream.is_none() {
                        front_inner_upstream = Some((offset_m, v.speed_m_s));
                    }
                    if tag == 'P' && lane == 0 {
                        pocket_used += len + 2.0;
                    }
                }
            }
        }
        let upstream_len =
            crate::tcgeom::lane_length(&f.network.segments[self.upstream as usize], self.dir, 0);
        let pocket_len =
            crate::tcgeom::lane_length(&f.network.segments[self.pocket as usize], self.dir, 0);
        if let Some((off, v)) = front_inner_upstream {
            if light == tc::Light::Green
                && v.abs() < STANDING_M_S
                && off > upstream_len - self.near_m
            {
                self.blocked_green_s += f.delta_s;
            }
        }
        if pocket_used >= 0.8 * pocket_len {
            self.pocket_full_s += f.delta_s;
        }
        self.rows.push(row);
    }
}
