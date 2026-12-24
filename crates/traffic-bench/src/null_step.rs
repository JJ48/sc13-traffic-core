//! The null step: a trivial implementation of `TrafficStep`, so that every instrument can be
//! tested before the core exists.
//!
//! A vehicle appears at the kerb of its origin when it can take a seat at one of its
//! candidates, drives along that kerb lane at a fixed speed (keeping behind its leader),
//! waits at the stop line, and is handed over a fixed time after it appeared. A fixed-time
//! controller runs the signals. Everything runs on a fixed tick fed by an accumulator, in
//! trip-id order, so the state at a tick boundary does not depend on the frames.
//!
//! Faults, for testing the instruments: [`Fault::FrameDependent`] checks arrivals once per
//! frame instead of once per tick; [`Fault::IgnoreLeader`] lets vehicles drive through each
//! other; [`Fault::AllocEveryFrame`] allocates in every call; [`Fault::RunRed`] ignores the
//! lights.
//!
//! Within a tick the vehicles move under the lights of the previous tick boundary, then the
//! controller advances (the core's order: a vehicle can only have read the published state).

use crate::tcgeom;
use std::collections::HashMap;
use traffic_contract as tc;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    None,
    FrameDependent,
    IgnoreLeader,
    AllocEveryFrame,
    /// Turns at the stop line whatever the light.
    RunRed,
}

#[derive(Clone, Debug)]
pub struct NullParams {
    pub tick: tc::SimDuration,
    /// Simulated seconds from appearing to the hand-over.
    pub trip_time_s: f64,
    pub speed_m_s: f32,
    /// Gap kept behind the leader's rear, and needed to appear at the kerb.
    pub gap_m: f32,
    pub slots: usize,
    pub queue: usize,
    pub events: usize,
    pub green_s: f32,
    pub yellow_s: f32,
    /// A trip with no seat for this long is cancelled (`NoSeat`).
    pub seat_wait_limit_s: f64,
    /// A trip refused this often is cancelled (`Refused`).
    pub max_refusals: u16,
    pub fault: Fault,
}

impl Default for NullParams {
    fn default() -> Self {
        NullParams {
            tick: tc::SimDuration::from_micros(1_000_000),
            trip_time_s: 240.0,
            speed_m_s: 4.0,
            gap_m: 2.0,
            slots: 20_000,
            queue: 20_000,
            events: 50_000,
            green_s: 40.0,
            yellow_s: 4.0,
            seat_wait_limit_s: 1800.0,
            max_refusals: 30,
            fault: Fault::None,
        }
    }
}

#[derive(Clone, Copy, Debug)]
enum Queued {
    Activate(u32),
    /// Slot and the trip it held when the host asked (CONTRACT 0.2, 4.4).
    Remove(u32, tc::TripId),
    Seats {
        group: u32,
        free: u32,
    },
    Request {
        signal: u32,
        group: u8,
        flags: u8,
    },
    EndNow {
        signal: u32,
        group: u8,
    },
    BoxHold {
        signal: u32,
        hold: bool,
    },
}

#[derive(Clone, Copy, Debug)]
struct Veh {
    spec: tc::TripSpec,
    state: tc::VehicleState,
    seg: u32,
    dir: tc::Direction,
    lane: u8,
    offset: f32,
    prev_offset: f32,
    speed: f32,
    seat: Option<u32>,
    launched_us: u64,
    waiting_since_us: u64,
    refusals: u16,
    ended_call: u64,
    /// The vehicle left a list during the current call (for its dead entry).
    left_list: Option<u32>,
}

struct Net {
    network: tc::Network,
    seg_index: HashMap<u32, u32>,
    building_index: HashMap<u32, u32>,
    road_type_index: HashMap<u32, u32>,
    dest_index: HashMap<u32, u32>,
    /// First lane key of each segment direction; `lane_base[segdir + 1] - lane_base[segdir]`
    /// is its lane count.
    lane_base: Vec<u32>,
    signal_junctions: Vec<u32>,
    junction_signal: Vec<i32>,
    /// Per lane key: the range of `turn_targets` it can take at its stop line.
    lane_turns: Vec<(u32, u32)>,
    /// (to segment index, to direction, to lane, to lane key).
    turn_targets: Vec<(u32, tc::Direction, u8, u32)>,
    /// Per segment direction arriving at a signal: (signal index, group); (-1, 0) otherwise.
    approach_signal: Vec<(i32, u8)>,
    /// Per lane key: its length.
    lane_len: Vec<f32>,
}

impl Net {
    fn build(n: &tc::Network) -> Net {
        let seg_index = n
            .segments
            .iter()
            .enumerate()
            .map(|(i, s)| (s.id.0, i as u32))
            .collect();
        let building_index = n
            .buildings
            .iter()
            .enumerate()
            .map(|(i, b)| (b.id.0, i as u32))
            .collect();
        let road_type_index = n
            .road_types
            .iter()
            .enumerate()
            .map(|(i, r)| (r.id.0, i as u32))
            .collect();
        let dest_index = n
            .destinations
            .iter()
            .enumerate()
            .map(|(i, d)| (d.id.0, i as u32))
            .collect();
        let mut lane_base = vec![0u32];
        for s in &n.segments {
            for l in [&s.lanes_a_to_b, &s.lanes_b_to_a] {
                lane_base.push(lane_base.last().unwrap() + l.len() as u32);
            }
        }
        let mut junction_signal = vec![-1; n.junctions.len()];
        let mut signal_junctions = Vec::new();
        for (i, j) in n.junctions.iter().enumerate() {
            if j.signal.is_some() {
                junction_signal[i] = signal_junctions.len() as i32;
                signal_junctions.push(i as u32);
            }
        }
        let seg_index: HashMap<u32, u32> = seg_index;
        let junction_index: HashMap<u32, u32> = n
            .junctions
            .iter()
            .enumerate()
            .map(|(i, j)| (j.id.0, i as u32))
            .collect();
        let key = |seg: u32, d: tc::Direction, lane: u8| {
            lane_base[seg as usize * 2 + d.index()] + lane as u32
        };
        let nl = *lane_base.last().unwrap() as usize;
        let mut per_lane: Vec<Vec<(u32, tc::Direction, u8, u32)>> = vec![Vec::new(); nl];
        let mut approach_signal = vec![(-1i32, 0u8); n.segments.len() * 2];
        for (ji, j) in n.junctions.iter().enumerate() {
            for t in &j.turns {
                let (Some(&fs), Some(&ts)) = (
                    seg_index.get(&t.from_segment.0),
                    seg_index.get(&t.to_segment.0),
                ) else {
                    continue;
                };
                let (nf, nt) = (
                    tcgeom::lanes(&n.segments[fs as usize], t.from_direction).len(),
                    tcgeom::lanes(&n.segments[ts as usize], t.to_direction).len(),
                );
                if (t.from_lane as usize) < nf && (t.to_lane as usize) < nt {
                    per_lane[key(fs, t.from_direction, t.from_lane) as usize].push((
                        ts,
                        t.to_direction,
                        t.to_lane,
                        key(ts, t.to_direction, t.to_lane),
                    ));
                }
            }
            if junction_signal[ji] >= 0 {
                for a in &j.approaches {
                    let (Some(&si), Some(g)) = (seg_index.get(&a.segment.0), a.signal_group) else {
                        continue;
                    };
                    let d = if a.end == tc::SegmentEnd::B {
                        tc::Direction::AToB
                    } else {
                        tc::Direction::BToA
                    };
                    approach_signal[si as usize * 2 + d.index()] = (junction_signal[ji], g);
                }
            }
        }
        let _ = junction_index;
        let mut lane_turns = Vec::with_capacity(nl);
        let mut turn_targets = Vec::new();
        for l in per_lane {
            let a = turn_targets.len() as u32;
            turn_targets.extend(l);
            lane_turns.push((a, turn_targets.len() as u32));
        }
        let mut lane_len = Vec::with_capacity(nl);
        for s in &n.segments {
            for d in [tc::Direction::AToB, tc::Direction::BToA] {
                for l in 0..tcgeom::lanes(s, d).len() {
                    lane_len.push(tcgeom::lane_length(s, d, l as u8));
                }
            }
        }
        Net {
            network: n.clone(),
            seg_index,
            building_index,
            road_type_index,
            dest_index,
            lane_base,
            signal_junctions,
            junction_signal,
            lane_turns,
            turn_targets,
            approach_signal,
            lane_len,
        }
    }

    fn lane_key(&self, seg: u32, dir: tc::Direction, lane: u8) -> u32 {
        self.lane_base[seg as usize * 2 + dir.index()] + lane as u32
    }

    fn lane_count(&self) -> usize {
        *self.lane_base.last().unwrap() as usize
    }

    fn road_type(&self, s: &tc::Segment) -> &tc::RoadType {
        let i = self
            .road_type_index
            .get(&s.road_type.0)
            .copied()
            .unwrap_or(0);
        &self.network.road_types[i as usize]
    }

    /// The kerb lane place of a curb access: (segment index, direction, lane, offset).
    fn curb_place(&self, c: &tc::CurbAccess) -> Option<(u32, tc::Direction, u8, f32)> {
        let si = *self.seg_index.get(&c.segment.0)?;
        let s = &self.network.segments[si as usize];
        let lanes = tcgeom::lanes(s, c.direction);
        if lanes.is_empty() {
            return None;
        }
        let lane = lanes.len() as u8 - 1;
        let len = tcgeom::lane_length(s, c.direction, lane);
        let off = tcgeom::lane_offset_of_param(s, c.direction, lane, c.param).clamp(0.0, len);
        Some((si, c.direction, lane, off))
    }
}

#[derive(Clone, Copy, Debug, Default)]
struct Signal {
    green: u8,
    yellow: bool,
    timer: f32,
    requests: [u8; 2],
    end_now: [bool; 2],
    hold: bool,
}

pub struct NullStep {
    p: NullParams,
    net: Option<Net>,
    now_us: u64,
    acc_us: u64,
    call: u64,
    veh: Vec<Veh>,
    free_slots: Vec<u32>,
    /// Activated vehicles (not Free, not Scheduled), in trip-id order.
    active: Vec<u32>,
    queue: Vec<(u64, Queued)>,
    queue_head: usize,
    free_seats: Vec<u32>,
    book: Vec<u32>,
    signals: Vec<Signal>,
    events: Vec<tc::TimedEvent>,
    pending_events: Vec<tc::TimedEvent>,
    stats: tc::StepStats,
    // Scratch for lanes, lists and output.
    lane_start: Vec<u32>,
    lane_fill: Vec<u32>,
    lane_entries: Vec<u32>,
    out_vehicles: Vec<tc::VehicleView>,
    seg_offsets: Vec<u32>,
    seg_entries: Vec<tc::ListEntry>,
    seg_fill: Vec<u32>,
    box_offsets: Vec<u32>,
    lot_offsets: Vec<u32>,
    types: Vec<tc::VehicleTypeId>,
    type_offsets: Vec<u32>,
    type_entries: Vec<tc::ListEntry>,
    signal_views: Vec<tc::SignalView>,
    census_vehicles: u32,
    census_waiting: u32,
    launched: Vec<(u32, f32, f32)>,
    entered_rear: Vec<f32>,
    leak: Vec<Vec<u64>>,
}

const MAX_TYPES: usize = 64;

impl NullStep {
    pub fn new(p: NullParams) -> Self {
        let slots = p.slots;
        NullStep {
            veh: Vec::with_capacity(slots),
            free_slots: Vec::with_capacity(slots),
            active: Vec::with_capacity(slots),
            queue: Vec::with_capacity(p.queue),
            queue_head: 0,
            events: Vec::with_capacity(p.events),
            pending_events: Vec::with_capacity(p.events),
            lane_entries: Vec::with_capacity(slots),
            out_vehicles: Vec::with_capacity(slots),
            seg_entries: Vec::with_capacity(slots),
            types: Vec::with_capacity(MAX_TYPES),
            type_offsets: Vec::with_capacity(MAX_TYPES + 1),
            type_entries: Vec::with_capacity(slots),
            launched: Vec::with_capacity(slots),
            entered_rear: Vec::new(),
            leak: Vec::new(),
            p,
            net: None,
            now_us: 0,
            acc_us: 0,
            call: 0,
            free_seats: Vec::new(),
            book: Vec::new(),
            signals: Vec::new(),
            stats: tc::StepStats::default(),
            lane_start: Vec::new(),
            lane_fill: Vec::new(),
            seg_offsets: Vec::new(),
            seg_fill: Vec::new(),
            box_offsets: Vec::new(),
            lot_offsets: Vec::new(),
            signal_views: Vec::new(),
            census_vehicles: 0,
            census_waiting: 0,
        }
    }

    fn push_event(&mut self, e: tc::Event) {
        if self.events.len() < self.events.capacity() {
            self.events.push(tc::TimedEvent {
                at: tc::SimTime(self.now_us),
                tick: self.stats.ticks,
                event: e,
            });
        } else {
            self.stats.events_dropped += 1;
        }
    }

    fn enqueue(&mut self, at: tc::SimTime, q: Queued) -> Result<(), tc::StepError> {
        if self.queue.len() >= self.queue.capacity() {
            // Compact the consumed head before giving up.
            if self.queue_head > 0 {
                self.queue.drain(..self.queue_head);
                self.queue_head = 0;
            }
            if self.queue.len() >= self.queue.capacity() {
                return Err(tc::StepError::QueueFull);
            }
        }
        self.queue.push((at.0, q));
        Ok(())
    }

    fn signal_index(&self, junction: u32) -> Result<u32, tc::StepError> {
        let net = self.net.as_ref().ok_or(tc::StepError::BadInput)?;
        match net.junction_signal.get(junction as usize) {
            Some(&s) if s >= 0 => Ok(s as u32),
            _ => Err(tc::StepError::UnknownId),
        }
    }

    fn reset_signals(&mut self) {
        let n = self.net.as_ref().map_or(0, |n| n.signal_junctions.len());
        self.signals.clear();
        self.signals.resize(
            n,
            Signal {
                green: 0,
                yellow: false,
                timer: self.p.green_s,
                ..Default::default()
            },
        );
    }

    fn take_seat(&mut self, v: u32) -> bool {
        let spec = self.veh[v as usize].spec;
        let found = {
            let net = self.net.as_ref().unwrap();
            let mut found = None;
            'outer: for cand in &spec.candidates[..spec.candidate_count as usize] {
                let Some(&d) = net.dest_index.get(&cand.0) else {
                    continue;
                };
                for &g in &net.network.destinations[d as usize].seat_groups {
                    if self.book[g as usize] < self.free_seats[g as usize] {
                        found = Some((g, net.network.seat_groups[g as usize].id));
                        break 'outer;
                    }
                }
            }
            found
        };
        let Some((g, sg)) = found else { return false };
        self.book[g as usize] += 1;
        self.veh[v as usize].seat = Some(g);
        self.push_event(tc::Event::SeatTaken {
            trip: spec.trip,
            seat_group: sg,
        });
        true
    }

    fn give_seat_back(&mut self, v: u32) {
        if let Some(g) = self.veh[v as usize].seat.take() {
            self.book[g as usize] -= 1;
            let sg = self.net.as_ref().unwrap().network.seat_groups[g as usize].id;
            let trip = self.veh[v as usize].spec.trip;
            self.push_event(tc::Event::SeatReturned {
                trip,
                seat_group: sg,
            });
        }
    }

    fn end(&mut self, v: u32) {
        let x = &mut self.veh[v as usize];
        if x.state == tc::VehicleState::OnRoad {
            x.left_list = Some(x.seg * 2 + x.dir.index() as u32);
        }
        x.state = tc::VehicleState::Ended;
        x.ended_call = self.call;
        x.speed = 0.0;
        if let Some(i) = self.active.iter().position(|&a| a == v) {
            self.active.remove(i);
        }
    }

    fn activate(&mut self, v: u32) {
        let trip = self.veh[v as usize].spec.trip.0;
        let pos = self
            .active
            .partition_point(|&a| self.veh[a as usize].spec.trip.0 < trip);
        self.active.insert(pos, v);
        let x = &mut self.veh[v as usize];
        x.state = tc::VehicleState::WaitingAtOrigin;
        x.waiting_since_us = self.now_us;
    }

    fn apply_inputs(&mut self) {
        while self.queue_head < self.queue.len() && self.queue[self.queue_head].0 <= self.now_us {
            let (_, q) = self.queue[self.queue_head];
            self.queue_head += 1;
            match q {
                Queued::Activate(v) => {
                    if self.veh[v as usize].state == tc::VehicleState::Scheduled {
                        self.activate(v);
                    }
                }
                Queued::Remove(v, trip) => {
                    let st = self.veh[v as usize].state;
                    if self.veh[v as usize].spec.trip == trip
                        && st != tc::VehicleState::Ended
                        && st != tc::VehicleState::Free
                    {
                        self.give_seat_back(v);
                        self.end(v);
                        self.stats.removed_by_host += 1;
                        // The host removed it: nothing to keep readable (4.4).
                        self.veh[v as usize].state = tc::VehicleState::Free;
                        self.free_slots.push(v);
                    }
                }
                Queued::Seats { group, free } => {
                    self.free_seats[group as usize] = free;
                    // Give seats back, most recent trip first, until the count fits.
                    let mut k = self.active.len();
                    while self.book[group as usize] > free && k > 0 {
                        k -= 1;
                        let v = self.active[k];
                        if self.veh[v as usize].seat == Some(group) {
                            self.give_seat_back(v);
                        }
                    }
                }
                Queued::Request {
                    signal,
                    group,
                    flags,
                } => self.signals[signal as usize].requests[group as usize] |= flags,
                Queued::EndNow { signal, group } => {
                    self.signals[signal as usize].end_now[group as usize] = true
                }
                Queued::BoxHold { signal, hold } => self.signals[signal as usize].hold = hold,
            }
        }
    }

    fn tick_signals(&mut self, dt: f32) {
        let (green_s, yellow_s) = (self.p.green_s, self.p.yellow_s);
        for s in &mut self.signals {
            if s.hold {
                continue;
            }
            let g = s.green as usize;
            // A pedestrian call on the green group asks it to turn red soon.
            if s.requests[g] & tc::RequestFlags::PED_CALL != 0 && !s.yellow {
                s.timer = s.timer.min(5.0);
            }
            if s.end_now[g] {
                s.timer = 0.0;
            }
            s.requests = [0, 0];
            s.end_now = [false, false];
            s.timer -= dt;
            if s.timer <= 0.0 {
                if s.yellow {
                    s.yellow = false;
                    s.green = 1 - s.green;
                    s.timer = green_s;
                } else {
                    s.yellow = true;
                    s.timer = yellow_s;
                }
            }
        }
    }

    /// Sort on-road vehicles into lanes, front first (offset descending, then trip id).
    fn sort_lanes(&mut self) {
        let net = self.net.as_ref().unwrap();
        let nl = net.lane_count();
        self.lane_start.clear();
        self.lane_start.resize(nl + 1, 0);
        for &v in &self.active {
            let x = &self.veh[v as usize];
            if x.state == tc::VehicleState::OnRoad {
                self.lane_start[net.lane_key(x.seg, x.dir, x.lane) as usize + 1] += 1;
            }
        }
        for i in 0..nl {
            self.lane_start[i + 1] += self.lane_start[i];
        }
        self.lane_fill.clear();
        self.lane_fill.extend_from_slice(&self.lane_start[..nl]);
        self.lane_entries.clear();
        self.lane_entries.resize(self.lane_start[nl] as usize, 0);
        for &v in &self.active {
            let x = &self.veh[v as usize];
            if x.state == tc::VehicleState::OnRoad {
                let k = net.lane_key(x.seg, x.dir, x.lane) as usize;
                self.lane_entries[self.lane_fill[k] as usize] = v;
                self.lane_fill[k] += 1;
            }
        }
        let veh = &self.veh;
        for i in 0..nl {
            let (a, b) = (self.lane_start[i] as usize, self.lane_start[i + 1] as usize);
            let l = &mut self.lane_entries[a..b];
            // Insertion sort: lanes are short and nearly sorted from the last tick.
            for j in 1..l.len() {
                let mut k = j;
                while k > 0 && ahead(&veh[l[k] as usize], &veh[l[k - 1] as usize]) {
                    l.swap(k, k - 1);
                    k -= 1;
                }
            }
        }
    }

    fn lane_has_room(&self, key: u32, offset: f32, length: f32) -> bool {
        let gap = self.p.gap_m;
        let clear = |front: f32, rear: f32| front + gap < offset - length || rear - gap > offset;
        let (a, b) = (
            self.lane_start[key as usize] as usize,
            self.lane_start[key as usize + 1] as usize,
        );
        self.lane_entries[a..b].iter().all(|&o| {
            let y = &self.veh[o as usize];
            clear(y.offset, y.offset - y.spec.vehicle.length_m)
        }) && self
            .launched
            .iter()
            .all(|&(k, front, len)| k != key || clear(front, front - len))
    }

    fn launch_waiting(&mut self) {
        let limit_us = (self.p.seat_wait_limit_s * 1e6) as u64;
        self.launched.clear();
        let mut k = 0;
        while k < self.active.len() {
            let v = self.active[k];
            k += 1;
            if self.veh[v as usize].state != tc::VehicleState::WaitingAtOrigin {
                continue;
            }
            let spec = self.veh[v as usize].spec;
            let curb = {
                let net = self.net.as_ref().unwrap();
                net.building_index
                    .get(&spec.origin.0)
                    .and_then(|&b| net.network.buildings[b as usize].curb)
                    .and_then(|c| net.curb_place(&c))
                    .map(|(seg, dir, lane, off)| {
                        (seg, dir, lane, off, net.lane_key(seg, dir, lane))
                    })
            };
            let Some((seg, dir, lane, off, key)) = curb else {
                self.push_event(tc::Event::Cancelled {
                    trip: spec.trip,
                    reason: tc::CancelReason::NoOrigin,
                });
                self.stats.cancelled += 1;
                self.end(v);
                k -= 1;
                continue;
            };
            if !self.lane_has_room(key, off, spec.vehicle.length_m) {
                continue;
            }
            if self.veh[v as usize].seat.is_none() && !self.take_seat(v) {
                if self.now_us - self.veh[v as usize].waiting_since_us >= limit_us {
                    self.push_event(tc::Event::Cancelled {
                        trip: spec.trip,
                        reason: tc::CancelReason::NoSeat,
                    });
                    self.stats.cancelled += 1;
                    self.end(v);
                    k -= 1;
                }
                continue;
            }
            let x = &mut self.veh[v as usize];
            x.state = tc::VehicleState::OnRoad;
            x.seg = seg;
            x.dir = dir;
            x.lane = lane;
            x.offset = off;
            x.prev_offset = off;
            x.speed = 0.0;
            x.launched_us = self.now_us;
            self.launched.push((key, off, spec.vehicle.length_m));
        }
    }

    fn move_vehicles(&mut self, dt: f32) {
        let net = self.net.as_ref().unwrap();
        let nl = net.lane_count();
        // Rears of vehicles that entered a lane during this tick, per lane key.
        self.entered_rear.clear();
        self.entered_rear.resize(nl, f32::INFINITY);
        for i in 0..nl {
            let (a, b) = (self.lane_start[i] as usize, self.lane_start[i + 1] as usize);
            let mut leader_rear = f32::INFINITY;
            for j in a..b {
                let v = self.lane_entries[j] as usize;
                let x = &self.veh[v];
                let end = net.lane_len[i];
                let mut target = (x.offset + self.p.speed_m_s * dt).min(end);
                if self.p.fault != Fault::IgnoreLeader {
                    target = target.min(leader_rear - self.p.gap_m).max(x.offset);
                }
                let x = &mut self.veh[v];
                x.prev_offset = x.offset;
                x.speed = (target - x.offset) / dt;
                x.offset = target;
                leader_rear = x.offset - x.spec.vehicle.length_m;
                // At the stop line: take a turn when the signal allows and the exit has room.
                if x.offset < end - 0.01 {
                    continue;
                }
                let (sig, group) = net.approach_signal[(x.seg * 2) as usize + x.dir.index()];
                if sig >= 0 && self.p.fault != Fault::RunRed {
                    let s = &self.signals[sig as usize];
                    if s.hold || s.yellow || s.green != group {
                        continue;
                    }
                }
                let (t0, t1) = net.lane_turns[i];
                if t1 == t0 {
                    continue;
                }
                let pick = t0
                    + (crate::rng::mix64(x.spec.trip.0 as u64 ^ ((i as u64) << 32))
                        % (t1 - t0) as u64) as u32;
                let (ts, td, tl, tk) = net.turn_targets[pick as usize];
                let len = x.spec.vehicle.length_m;
                // Room at the exit lane's start: behind its hindmost vehicle.
                let (ea, eb) = (
                    self.lane_start[tk as usize] as usize,
                    self.lane_start[tk as usize + 1] as usize,
                );
                let mut room = net.lane_len[tk as usize].min(self.entered_rear[tk as usize]);
                if eb > ea {
                    let y = &self.veh[self.lane_entries[eb - 1] as usize];
                    if y.state == tc::VehicleState::OnRoad
                        && net.lane_key(y.seg, y.dir, y.lane) == tk
                    {
                        room = room.min(y.offset - y.spec.vehicle.length_m);
                    }
                }
                if room < len + self.p.gap_m || tk as usize == i {
                    continue;
                }
                let x = &mut self.veh[v];
                x.seg = ts;
                x.dir = td;
                x.lane = tl;
                x.offset = len;
                x.prev_offset = len;
                self.entered_rear[tk as usize] = 0.0;
                leader_rear = f32::INFINITY;
            }
        }
    }

    fn try_hand_over(&mut self, host: &mut dyn tc::Host, now_us: u64) {
        let due_us = (self.p.trip_time_s * 1e6) as u64;
        let mut k = 0;
        while k < self.active.len() {
            let v = self.active[k];
            k += 1;
            let x = self.veh[v as usize];
            if x.state != tc::VehicleState::OnRoad || now_us < x.launched_us + due_us {
                continue;
            }
            let Some(g) = x.seat else {
                // Its seat was taken back: choose again.
                self.take_seat(v);
                continue;
            };
            let sg = self.net.as_ref().unwrap().network.seat_groups[g as usize].id;
            if host.accepts(tc::SimTime(now_us), x.spec.trip, sg) {
                self.give_seat_back(v);
                self.push_event(tc::Event::Delivered {
                    trip: x.spec.trip,
                    seat_group: sg,
                });
                self.stats.delivered += 1;
                self.end(v);
                k -= 1;
            } else {
                self.push_event(tc::Event::Refused {
                    trip: x.spec.trip,
                    seat_group: sg,
                });
                self.stats.refused += 1;
                self.veh[v as usize].refusals += 1;
                if self.veh[v as usize].refusals > self.p.max_refusals {
                    self.give_seat_back(v);
                    self.push_event(tc::Event::Cancelled {
                        trip: x.spec.trip,
                        reason: tc::CancelReason::Refused,
                    });
                    self.stats.cancelled += 1;
                    self.end(v);
                    k -= 1;
                }
            }
        }
    }

    fn tick(&mut self, host: &mut dyn tc::Host) {
        let dt = self.p.tick.as_secs_f64() as f32;
        self.apply_inputs();
        self.sort_lanes();
        self.launch_waiting();
        if !self.launched.is_empty() {
            self.sort_lanes();
        }
        self.move_vehicles(dt);
        self.tick_signals(dt);
        self.now_us += self.p.tick.0;
        if self.p.fault != Fault::FrameDependent {
            self.try_hand_over(host, self.now_us);
        }
        self.stats.ticks += 1;
    }

    fn free_ended(&mut self) {
        for i in 0..self.veh.len() {
            let x = &mut self.veh[i];
            if x.ended_call != self.call {
                x.left_list = None;
            }
        }
    }

    fn build_output(&mut self) {
        let net = self.net.as_ref().unwrap();
        let alpha = self.acc_us as f32 / self.p.tick.0 as f32;
        self.out_vehicles.clear();
        let nsd = net.network.segments.len() * 2;
        self.seg_offsets.clear();
        self.seg_offsets.resize(nsd + 1, 0);
        self.types.clear();
        self.census_vehicles = 0;
        self.census_waiting = 0;
        for x in &self.veh {
            let mut view = tc::VehicleView {
                trip: x.spec.trip,
                state: x.state,
                vehicle_type: x.spec.vehicle.id,
                seat: x.seat.map(|g| net.network.seat_groups[g as usize].id),
                ..Default::default()
            };
            let on_road = x.state == tc::VehicleState::OnRoad;
            if on_road || (x.state == tc::VehicleState::Ended && x.left_list.is_some()) {
                let s = &net.network.segments[x.seg as usize];
                view.place = tc::Place::Road {
                    segment: x.seg,
                    direction: x.dir,
                    lane: x.lane,
                    offset_m: x.offset,
                };
                let shown = x.prev_offset + (x.offset - x.prev_offset) * alpha;
                let t = tcgeom::lane_param_at_offset(
                    s,
                    x.dir,
                    x.lane,
                    (shown - x.spec.vehicle.front_m).max(0.0),
                );
                let (p, h) = tcgeom::lane_pose(s, net.road_type(s), x.dir, x.lane, t);
                view.pose = tc::Pose {
                    position: tc::Vec3 {
                        x: p[0],
                        y: p[1],
                        z: 0.0,
                    },
                    heading: h,
                };
                view.speed_m_s = x.speed;
                self.seg_offsets[(x.seg * 2 + x.dir.index() as u32) as usize + 1] += 1;
            }
            if on_road {
                self.census_vehicles += 1;
                if !self.types.contains(&x.spec.vehicle.id) && self.types.len() < MAX_TYPES {
                    self.types.push(x.spec.vehicle.id);
                }
            }
            if x.state == tc::VehicleState::WaitingAtOrigin {
                self.census_waiting += 1;
            }
            self.out_vehicles.push(view);
        }
        // Segment lists: counting sort by segment direction, then front first.
        for i in 0..nsd {
            self.seg_offsets[i + 1] += self.seg_offsets[i];
        }
        self.seg_fill.clear();
        self.seg_fill.extend_from_slice(&self.seg_offsets[..nsd]);
        self.seg_entries.clear();
        self.seg_entries
            .resize(self.seg_offsets[nsd] as usize, tc::ListEntry::default());
        for (i, x) in self.veh.iter().enumerate() {
            let alive = x.state == tc::VehicleState::OnRoad;
            if alive || (x.state == tc::VehicleState::Ended && x.left_list.is_some()) {
                let k = (x.seg * 2 + x.dir.index() as u32) as usize;
                self.seg_entries[self.seg_fill[k] as usize] = tc::ListEntry {
                    slot: tc::VehicleSlot(i as u32),
                    alive,
                };
                self.seg_fill[k] += 1;
            }
        }
        let veh = &self.veh;
        for i in 0..nsd {
            let l = &mut self.seg_entries
                [self.seg_offsets[i] as usize..self.seg_offsets[i + 1] as usize];
            for j in 1..l.len() {
                let mut k = j;
                while k > 0 && ahead(&veh[l[k].slot.0 as usize], &veh[l[k - 1].slot.0 as usize]) {
                    l.swap(k, k - 1);
                    k -= 1;
                }
            }
        }
        self.box_offsets.clear();
        self.box_offsets.resize(net.network.junctions.len() + 1, 0);
        self.lot_offsets.clear();
        let curves: usize = net.network.lots.iter().map(|l| l.curves.len()).sum();
        self.lot_offsets.resize(2 * curves + 1, 0);
        // Census by type.
        self.types.sort_unstable();
        self.type_offsets.clear();
        self.type_entries.clear();
        for &t in &self.types {
            self.type_offsets.push(self.type_entries.len() as u32);
            for (i, x) in self.veh.iter().enumerate() {
                if x.state == tc::VehicleState::OnRoad && x.spec.vehicle.id == t {
                    self.type_entries.push(tc::ListEntry {
                        slot: tc::VehicleSlot(i as u32),
                        alive: true,
                    });
                }
            }
        }
        self.type_offsets.push(self.type_entries.len() as u32);
        // Signals.
        self.signal_views.clear();
        for (k, s) in self.signals.iter().enumerate() {
            let mut groups = [tc::GroupState {
                light: tc::Light::Red,
                timer_s: 0.0,
            }; 2];
            if !s.hold {
                groups[s.green as usize] = tc::GroupState {
                    light: if s.yellow {
                        tc::Light::Yellow
                    } else {
                        tc::Light::Green
                    },
                    timer_s: s.timer.max(0.0),
                };
            }
            self.signal_views.push(tc::SignalView {
                junction: net.signal_junctions[k],
                groups,
                requests: [
                    tc::RequestFlags(s.requests[0]),
                    tc::RequestFlags(s.requests[1]),
                ],
                box_hold: s.hold,
            });
        }
        self.stats.vehicles_on_network = self.census_vehicles;
        self.stats.waiting_at_origin = self.census_waiting;
    }
}

/// True when `a` is ahead of `b` in a lane list (front first; ties by trip id).
fn ahead(a: &Veh, b: &Veh) -> bool {
    a.offset > b.offset || (a.offset == b.offset && a.spec.trip.0 < b.spec.trip.0)
}

impl NullStep {
    fn run_call(
        &mut self,
        delta: tc::SimDuration,
        host: &mut dyn tc::Host,
        mut observer: Option<&mut dyn tc::TickObserver>,
    ) {
        self.call += 1;

        self.events.clear();
        self.events.append(&mut self.pending_events);
        self.free_ended();
        if self.net.is_none() {
            return;
        }
        if self.p.fault == Fault::AllocEveryFrame {
            self.leak.push(vec![self.call]);
        }
        self.acc_us += delta.0;
        while self.acc_us >= self.p.tick.0 {
            self.acc_us -= self.p.tick.0;
            self.tick(host);
            if let Some(o) = observer.as_deref_mut() {
                // At the tick boundary: no part of a tick pending.
                let acc = std::mem::replace(&mut self.acc_us, 0);
                self.build_output();
                o.tick(&tc::TrafficStep::output(self));
                self.acc_us = acc;
            }
        }
        if self.p.fault == Fault::FrameDependent {
            self.try_hand_over(host, self.now_us);
        }
        // Compact the consumed part of the input queue (no allocation).
        if self.queue_head > 0 {
            self.queue.copy_within(self.queue_head.., 0);
            self.queue.truncate(self.queue.len() - self.queue_head);
            self.queue_head = 0;
        }
        self.build_output();
    }
}

impl tc::TrafficStep for NullStep {
    fn rebuild(&mut self, network: &tc::Network) {
        let old = self.net.take();
        let net = Net::build(network);
        let ng = network.seat_groups.len();
        // Seat groups are matched by id across an edit.
        let old_ids: Vec<u32> = old.as_ref().map_or(Vec::new(), |o| {
            o.network.seat_groups.iter().map(|g| g.id.0).collect()
        });
        let new_index: HashMap<u32, u32> = network
            .seat_groups
            .iter()
            .enumerate()
            .map(|(i, g)| (g.id.0, i as u32))
            .collect();
        let mut free = vec![0; ng];
        let mut book = vec![0; ng];
        for (i, &id) in old_ids.iter().enumerate() {
            if let Some(&j) = new_index.get(&id) {
                free[j as usize] = self.free_seats[i];
                book[j as usize] = self.book[i];
            }
        }
        self.free_seats = free;
        self.book = book;
        for x in &mut self.veh {
            x.seat = x
                .seat
                .and_then(|g| new_index.get(&old_ids[g as usize]).copied());
        }
        if let Some(old) = &old {
            // In trip-id order: slots depend on call boundaries, the event order must not.
            for k in 0..self.active.len() {
                let v = self.active[k] as usize;
                let x = self.veh[v];
                if x.state != tc::VehicleState::OnRoad {
                    continue;
                }
                let id = old.network.segments[x.seg as usize].id.0;
                match net.seg_index.get(&id) {
                    Some(&si) => {
                        let s = &network.segments[si as usize];
                        let nl = tcgeom::lanes(s, x.dir).len() as u8;
                        let y = &mut self.veh[v];
                        y.seg = si;
                        y.lane = y.lane.min(nl.saturating_sub(1));
                        y.offset = y.offset.min(tcgeom::lane_length(s, y.dir, y.lane));
                        y.prev_offset = y.offset;
                    }
                    None => {
                        // On a removed segment: give the seat back, launch again at the kerb.
                        if let Some(g) = x.seat {
                            self.book[g as usize] -= 1;
                            self.pending_events.push(tc::TimedEvent {
                                at: tc::SimTime(self.now_us),
                                tick: 0,
                                event: tc::Event::SeatReturned {
                                    trip: x.spec.trip,
                                    seat_group: network.seat_groups[g as usize].id,
                                },
                            });
                        }
                        let y = &mut self.veh[v];
                        y.seat = None;
                        y.state = tc::VehicleState::WaitingAtOrigin;
                        y.waiting_since_us = self.now_us;
                        self.stats.relaunched_by_edit += 1;
                    }
                }
            }
        }
        self.lane_start = Vec::with_capacity(net.lane_count() + 1);
        self.lane_fill = Vec::with_capacity(net.lane_count());
        self.entered_rear = Vec::with_capacity(net.lane_count());
        self.seg_offsets = Vec::with_capacity(network.segments.len() * 2 + 1);
        self.seg_fill = Vec::with_capacity(network.segments.len() * 2);
        self.box_offsets = Vec::with_capacity(network.junctions.len() + 1);
        self.lot_offsets =
            Vec::with_capacity(2 * network.lots.iter().map(|l| l.curves.len()).sum::<usize>() + 1);
        self.signal_views = Vec::with_capacity(net.signal_junctions.len());
        self.net = Some(net);
        // Lanes may have become shorter (larger boxes): clamp each queue from the front so
        // that followers stay behind their leaders; a vehicle pushed off its lane's start is
        // launched again at the kerb.
        self.sort_lanes();
        let nl = self.net.as_ref().unwrap().lane_count();
        for i in 0..nl {
            let mut leader_rear = f32::INFINITY;
            for j in self.lane_start[i] as usize..self.lane_start[i + 1] as usize {
                let v = self.lane_entries[j] as usize;
                let x = &mut self.veh[v];
                x.offset = x.offset.min(leader_rear - self.p.gap_m);
                x.prev_offset = x.offset;
                if x.offset < 0.0 {
                    if let Some(g) = x.seat.take() {
                        self.book[g as usize] -= 1;
                        let seat_group =
                            self.net.as_ref().unwrap().network.seat_groups[g as usize].id;
                        self.pending_events.push(tc::TimedEvent {
                            at: tc::SimTime(self.now_us),
                            tick: 0,
                            event: tc::Event::SeatReturned {
                                trip: x.spec.trip,
                                seat_group,
                            },
                        });
                    }
                    x.state = tc::VehicleState::WaitingAtOrigin;
                    x.waiting_since_us = self.now_us;
                    self.stats.relaunched_by_edit += 1;
                    continue;
                }
                leader_rear = x.offset - x.spec.vehicle.length_m;
            }
        }
        // Section 6.5: a rebuild resets every junction.
        self.reset_signals();
        self.build_output();
    }

    fn add_trip(
        &mut self,
        at: tc::SimTime,
        trip: &tc::TripSpec,
    ) -> Result<tc::VehicleSlot, tc::StepError> {
        if self.queue.len() >= self.queue.capacity() && self.queue_head == 0 {
            return Err(tc::StepError::QueueFull);
        }
        let slot = match self.free_slots.pop() {
            Some(s) => s,
            None if self.veh.len() < self.veh.capacity() => {
                self.veh.push(Veh {
                    spec: *trip,
                    state: tc::VehicleState::Free,
                    seg: 0,
                    dir: tc::Direction::AToB,
                    lane: 0,
                    offset: 0.0,
                    prev_offset: 0.0,
                    speed: 0.0,
                    seat: None,
                    launched_us: 0,
                    waiting_since_us: 0,
                    refusals: 0,
                    ended_call: 0,
                    left_list: None,
                });
                self.veh.len() as u32 - 1
            }
            None => return Err(tc::StepError::Full),
        };
        let x = &mut self.veh[slot as usize];
        x.spec = *trip;
        x.state = tc::VehicleState::Scheduled;
        x.seat = None;
        x.refusals = 0;
        x.speed = 0.0;
        x.left_list = None;
        self.enqueue(at, Queued::Activate(slot))?;
        Ok(tc::VehicleSlot(slot))
    }

    fn remove_trip(&mut self, at: tc::SimTime, slot: tc::VehicleSlot) -> Result<(), tc::StepError> {
        // CONTRACT 0.2, 4.4: unknown is a no-op; an ended trip's removal frees its record.
        let Some(x) = self.veh.get_mut(slot.0 as usize) else {
            return Ok(());
        };
        match x.state {
            tc::VehicleState::Free => Ok(()),
            tc::VehicleState::Ended => {
                x.state = tc::VehicleState::Free;
                self.free_slots.push(slot.0);
                Ok(())
            }
            _ => {
                let trip = x.spec.trip;
                self.enqueue(at, Queued::Remove(slot.0, trip))
            }
        }
    }

    fn set_free_seats(
        &mut self,
        at: tc::SimTime,
        seat_group: u32,
        free: u32,
    ) -> Result<(), tc::StepError> {
        if seat_group as usize >= self.free_seats.len() {
            return Err(tc::StepError::UnknownId);
        }
        self.enqueue(
            at,
            Queued::Seats {
                group: seat_group,
                free,
            },
        )
    }

    fn signal_request(
        &mut self,
        junction: u32,
        group: u8,
        flags: tc::RequestFlags,
    ) -> Result<(), tc::StepError> {
        let s = self.signal_index(junction)?;
        if group > 1 {
            return Err(tc::StepError::UnknownId);
        }
        let at = tc::SimTime(self.now_us);
        self.enqueue(
            at,
            Queued::Request {
                signal: s,
                group,
                flags: flags.0,
            },
        )
    }

    fn signal_end_now(&mut self, junction: u32, group: u8) -> Result<(), tc::StepError> {
        let s = self.signal_index(junction)?;
        if group > 1 {
            return Err(tc::StepError::UnknownId);
        }
        let at = tc::SimTime(self.now_us);
        self.enqueue(at, Queued::EndNow { signal: s, group })
    }

    fn set_box_hold(&mut self, junction: u32, hold: bool) -> Result<(), tc::StepError> {
        let s = self.signal_index(junction)?;
        let at = tc::SimTime(self.now_us);
        self.enqueue(at, Queued::BoxHold { signal: s, hold })
    }

    fn config(&self) -> tc::StepConfig {
        tc::StepConfig {
            tick_s: self.p.tick.as_secs_f64(),
            seed: 0,
            threads: 1,
            max_vehicles: self.veh.len(),
        }
    }

    fn step(&mut self, delta: tc::SimDuration, host: &mut dyn tc::Host) {
        self.run_call(delta, host, None);
    }

    fn step_observed(
        &mut self,
        delta: tc::SimDuration,
        host: &mut dyn tc::Host,
        observer: &mut dyn tc::TickObserver,
    ) {
        self.run_call(delta, host, Some(observer));
    }

    fn output(&self) -> tc::StepOutput<'_> {
        tc::StepOutput {
            now: tc::SimTime(self.now_us + self.acc_us),
            vehicles: &self.out_vehicles,
            segment_lists: tc::OrderedLists {
                offsets: &self.seg_offsets,
                entries: &self.seg_entries,
            },
            box_lists: tc::OrderedLists {
                offsets: &self.box_offsets,
                entries: &[],
            },
            lot_lists: tc::OrderedLists {
                offsets: &self.lot_offsets,
                entries: &[],
            },
            building_queues: tc::OrderedLists {
                offsets: &[],
                entries: &[],
            },
            census: tc::Census {
                vehicles: self.census_vehicles,
                waiting: self.census_waiting,
                types: &self.types,
                by_type: tc::OrderedLists {
                    offsets: &self.type_offsets,
                    entries: &self.type_entries,
                },
            },
            signals: &self.signal_views,
            events: &self.events,
            book: &self.book,
            stats: self.stats,
            phase_ns: &[],
        }
    }

    fn export_records(&self, out: &mut Vec<tc::VehicleRecord>) {
        out.clear();
        for &v in &self.active {
            let x = &self.veh[v as usize];
            out.push(tc::VehicleRecord {
                trip: x.spec,
                state: x.state,
                place: self
                    .out_vehicles
                    .get(v as usize)
                    .map_or(tc::Place::Nowhere, |o| o.place),
                speed_m_s: x.speed,
                seat: x
                    .seat
                    .map(|g| self.net.as_ref().unwrap().network.seat_groups[g as usize].id),
            });
        }
    }

    fn import_records(&mut self, records: &[tc::VehicleRecord]) -> Result<(), tc::StepError> {
        let net = self.net.as_ref().ok_or(tc::StepError::BadInput)?;
        let sg_index: HashMap<u32, u32> = net
            .network
            .seat_groups
            .iter()
            .enumerate()
            .map(|(i, g)| (g.id.0, i as u32))
            .collect();
        self.veh.clear();
        self.free_slots.clear();
        self.active.clear();
        self.book.iter_mut().for_each(|b| *b = 0);
        for r in records {
            let slot = self.add_trip(tc::SimTime(self.now_us), &r.trip)?;
            let v = slot.0;
            self.queue.pop();
            self.activate(v);
            let seat = r.seat.and_then(|s| sg_index.get(&s.0).copied());
            if let Some(g) = seat {
                self.book[g as usize] += 1;
            }
            let x = &mut self.veh[v as usize];
            x.seat = seat;
            if let tc::Place::Road {
                segment,
                direction,
                lane,
                offset_m,
            } = r.place
            {
                x.state = tc::VehicleState::OnRoad;
                x.seg = segment;
                x.dir = direction;
                x.lane = lane;
                x.offset = offset_m;
                x.prev_offset = offset_m;
                x.speed = r.speed_m_s;
                x.launched_us = self.now_us;
            }
        }
        self.build_output();
        Ok(())
    }
}
