//! The mock host: plays a [`Script`] into a step, answers the hand-over (refusing
//! sometimes), removes cancelled trips, keeps its own view of the reservation book from
//! the events and checks it against the step's, and logs every call in order.
//!
//! The host allocates nothing while it plays: its buffers are reserved before the run.

use crate::alloc;
use crate::hash::StateHasher;
use crate::rng::mix64;
use crate::trips::{Input, Script};
use traffic_contract as tc;

/// One call between host and step, as logged.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Call {
    Rebuild {
        at: tc::SimTime,
    },
    AddTrip {
        at: tc::SimTime,
        trip: tc::TripId,
        slot: Option<tc::VehicleSlot>,
    },
    RemoveTrip {
        at: tc::SimTime,
        trip: tc::TripId,
        slot: tc::VehicleSlot,
    },
    SetFreeSeats {
        at: tc::SimTime,
        seat_group: u32,
        free: u32,
    },
    Signal {
        at: tc::SimTime,
        junction: u32,
        group: u8,
        flags: u8,
    },
    EndNow {
        at: tc::SimTime,
        junction: u32,
        group: u8,
    },
    Step {
        delta: tc::SimDuration,
    },
    Accepts {
        now: tc::SimTime,
        trip: tc::TripId,
        seat_group: tc::SeatGroupId,
        accepted: bool,
    },
    Event(tc::Event),
    Error {
        call: CallKind,
        error: tc::StepError,
    },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum CallKind {
    Step = 0,
    AddTrip = 1,
    RemoveTrip = 2,
    SetFreeSeats = 3,
    Signal = 4,
    Rebuild = 5,
}

pub const CALL_KINDS: [&str; 6] = [
    "step",
    "add_trip",
    "remove_trip",
    "set_free_seats",
    "signal calls",
    "rebuild",
];

/// Every call in order, in a buffer reserved up front. Past its capacity the log keeps
/// counting and hashing but stores nothing more.
pub struct CallLog {
    pub entries: Vec<Call>,
    pub count: u64,
    pub dropped: u64,
    hash: StateHasher,
}

impl CallLog {
    pub fn with_capacity(n: usize) -> Self {
        CallLog {
            entries: Vec::with_capacity(n),
            count: 0,
            dropped: 0,
            hash: StateHasher::new(),
        }
    }

    pub fn push(&mut self, c: Call) {
        self.count += 1;
        // Hash a fixed-size image of the call, without formatting (no allocation).
        let mut h = StateHasher::new();
        hash_call(&mut h, &c);
        self.hash.u64(h.finish());
        if self.entries.len() < self.entries.capacity() {
            self.entries.push(c);
        } else {
            self.dropped += 1;
        }
    }

    /// A digest of every call so far, in order.
    pub fn digest(&self) -> u64 {
        self.hash.finish()
    }
}

fn hash_call(h: &mut StateHasher, c: &Call) {
    match *c {
        Call::Rebuild { at } => {
            h.u32(0);
            h.u64(at.0);
        }
        Call::AddTrip { at, trip, slot } => {
            h.u32(1);
            h.u64(at.0);
            h.u32(trip.0);
            h.u64(slot.map_or(u64::MAX, |s| s.0 as u64));
        }
        Call::RemoveTrip { at, trip, slot } => {
            h.u32(2);
            h.u64(at.0);
            h.u32(trip.0);
            h.u32(slot.0);
        }
        Call::SetFreeSeats {
            at,
            seat_group,
            free,
        } => {
            h.u32(3);
            h.u64(at.0);
            h.u32(seat_group);
            h.u32(free);
        }
        Call::Signal {
            at,
            junction,
            group,
            flags,
        } => {
            h.u32(4);
            h.u64(at.0);
            h.u32(junction);
            h.u32(group as u32);
            h.u32(flags as u32);
        }
        Call::EndNow {
            at,
            junction,
            group,
        } => {
            h.u32(5);
            h.u64(at.0);
            h.u32(junction);
            h.u32(group as u32);
        }
        Call::Step { delta } => {
            h.u32(6);
            h.u64(delta.0);
        }
        Call::Accepts {
            now,
            trip,
            seat_group,
            accepted,
        } => {
            h.u32(7);
            h.u64(now.0);
            h.u32(trip.0);
            h.u32(seat_group.0);
            h.bool(accepted);
        }
        Call::Event(e) => {
            h.u32(8);
            crate::digest::hash_event(h, &e);
        }
        Call::Error { call, error } => {
            h.u32(9);
            h.u32(call as u32);
            h.u32(error as u32);
        }
    }
}

/// Counts allocations made inside the step's calls after warm-up, per call kind.
#[derive(Clone, Copy, Debug, Default)]
pub struct AllocGate {
    pub on: bool,
    pub per_call: [u64; 6],
    pub bytes: u64,
}

impl AllocGate {
    pub fn total(&self) -> u64 {
        self.per_call.iter().sum()
    }

    fn run<R>(&mut self, kind: CallKind, f: impl FnOnce() -> R) -> R {
        if !self.on {
            return f();
        }
        let before = alloc::snapshot();
        alloc::resume();
        let r = f();
        alloc::pause();
        let after = alloc::snapshot();
        self.per_call[kind as usize] +=
            (after.allocs + after.reallocs) - (before.allocs + before.reallocs);
        self.bytes += after.bytes - before.bytes;
        r
    }
}

/// The hand-over answer: refuses with probability `refuse_p`, decided by a hash of
/// (seed, trip, seat group, time) so that it does not depend on the order of calls.
pub struct Answerer {
    pub refuse_p: f64,
    pub seed: u64,
    pub log: CallLog,
    pub asked: u64,
    pub refused: u64,
}

impl tc::Host for Answerer {
    fn accepts(&mut self, now: tc::SimTime, trip: tc::TripId, seat_group: tc::SeatGroupId) -> bool {
        let h =
            mix64(self.seed ^ mix64(((trip.0 as u64) << 32) ^ seat_group.0 as u64 ^ mix64(now.0)));
        let accepted = (h >> 11) as f64 * (1.0 / (1u64 << 53) as f64) >= self.refuse_p;
        self.asked += 1;
        self.refused += (!accepted) as u64;
        self.log.push(Call::Accepts {
            now,
            trip,
            seat_group,
            accepted,
        });
        accepted
    }
}

/// Contract violations the host sees from its side.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct HostChecks {
    /// The step's book differs from the sum of its SeatTaken and SeatReturned events.
    pub book_mismatch: u64,
    /// Taken seats above the free seats, after the change had time to apply.
    pub over_free: u64,
    /// A trip with more than one Delivered or Cancelled event.
    pub double_end: u64,
    /// Delivered while the trip still held a seat (4.2: the seat is given back first).
    pub delivered_with_seat: u64,
    /// A seat returned that was not held, or taken while one was held.
    pub seat_order: u64,
    /// The census or a list names a slot whose trip the host does not know.
    pub unknown_trip: u64,
}

impl HostChecks {
    pub fn total(&self) -> u64 {
        self.book_mismatch
            + self.over_free
            + self.double_end
            + self.delivered_with_seat
            + self.seat_order
            + self.unknown_trip
    }
}

pub struct MockHost {
    pub answers: Answerer,
    pub gate: AllocGate,
    next_input: usize,
    /// Per trip id: its slot, once added.
    pub slot_of: Vec<Option<tc::VehicleSlot>>,
    /// Per trip id: ended (delivered, cancelled, or removed by this host).
    pub ended: Vec<bool>,
    /// Per trip id: the seat group index it holds, by the events.
    held: Vec<Option<u32>>,
    /// Per trip id: Delivered and Cancelled events seen.
    terminal: Vec<u8>,
    /// Per seat group index: free seats as last set, and since when.
    free: Vec<u32>,
    free_since: Vec<tc::SimTime>,
    /// Per seat group index: the book by the events.
    book: Vec<i64>,
    seat_index_of_id: Vec<u32>,
    pub checks: HostChecks,
    /// Seconds a seat change may take to apply (one tick at most; two for safety).
    pub grace_s: f64,
    pub errors: u64,
    pub removed: u64,
    pub add_rejected: u64,
    /// Trips removed by the last `deliver` (they take effect at the frame's first tick).
    pub removed_now: Vec<tc::TripId>,
}

impl MockHost {
    pub fn new(
        script: &Script,
        network: &tc::Network,
        refuse_p: f64,
        seed: u64,
        log_capacity: usize,
    ) -> Self {
        let n = script.trips.len();
        let ng = network.seat_groups.len();
        let max_id = network
            .seat_groups
            .iter()
            .map(|g| g.id.0)
            .max()
            .unwrap_or(0) as usize;
        let mut seat_index_of_id = vec![u32::MAX; max_id + 1];
        for (i, g) in network.seat_groups.iter().enumerate() {
            seat_index_of_id[g.id.0 as usize] = i as u32;
        }
        MockHost {
            answers: Answerer {
                refuse_p,
                seed,
                log: CallLog::with_capacity(log_capacity),
                asked: 0,
                refused: 0,
            },
            gate: AllocGate::default(),
            next_input: 0,
            slot_of: vec![None; n],
            ended: vec![false; n],
            held: vec![None; n],
            terminal: vec![0; n],
            free: script.initial_free.clone(),
            free_since: vec![tc::SimTime(0); ng],
            book: vec![0; ng],
            seat_index_of_id,
            checks: HostChecks::default(),
            grace_s: 2.0,
            errors: 0,
            removed: 0,
            add_rejected: 0,
            removed_now: Vec::with_capacity(1024),
        }
    }

    pub fn log(&mut self, c: Call) {
        self.answers.log.push(c);
    }

    fn error(&mut self, call: CallKind, error: tc::StepError) {
        self.errors += 1;
        self.log(Call::Error { call, error });
    }

    /// The first build, and the initial free seats.
    pub fn start(&mut self, step: &mut dyn tc::TrafficStep, network: &tc::Network) {
        self.log(Call::Rebuild { at: tc::SimTime(0) });
        self.gate.run(CallKind::Rebuild, || step.rebuild(network));
        for g in 0..self.free.len() {
            let free = self.free[g];
            self.log(Call::SetFreeSeats {
                at: tc::SimTime(0),
                seat_group: g as u32,
                free,
            });
            if let Err(e) = self.gate.run(CallKind::SetFreeSeats, || {
                step.set_free_seats(tc::SimTime(0), g as u32, free)
            }) {
                self.error(CallKind::SetFreeSeats, e);
            }
        }
    }

    /// A road edit between two frames.
    pub fn edit(&mut self, step: &mut dyn tc::TrafficStep, at: tc::SimTime, network: &tc::Network) {
        self.log(Call::Rebuild { at });
        self.gate.run(CallKind::Rebuild, || step.rebuild(network));
    }

    /// Make every scripted input whose time is before `until` (the end of the coming frame).
    pub fn deliver(&mut self, step: &mut dyn tc::TrafficStep, script: &Script, until: tc::SimTime) {
        self.removed_now.clear();
        while self.next_input < script.inputs.len() && script.inputs[self.next_input].0 < until {
            let (at, input) = script.inputs[self.next_input];
            self.next_input += 1;
            match input {
                Input::AddTrip(i) => {
                    let spec = &script.trips[i as usize];
                    let r = self.gate.run(CallKind::AddTrip, || step.add_trip(at, spec));
                    self.log(Call::AddTrip {
                        at,
                        trip: spec.trip,
                        slot: r.ok(),
                    });
                    match r {
                        Ok(s) => self.slot_of[i as usize] = Some(s),
                        Err(e) => {
                            self.add_rejected += 1;
                            self.ended[i as usize] = true;
                            self.error(CallKind::AddTrip, e);
                        }
                    }
                }
                Input::RemoveTrip(trip) => {
                    let i = trip.0 as usize;
                    if let (Some(slot), false) = (self.slot_of[i], self.ended[i]) {
                        self.log(Call::RemoveTrip { at, trip, slot });
                        self.removed += 1;
                        self.removed_now.push(trip);
                        if let Err(e) = self
                            .gate
                            .run(CallKind::RemoveTrip, || step.remove_trip(at, slot))
                        {
                            self.error(CallKind::RemoveTrip, e);
                        }
                    }
                }
                Input::SetFreeSeats { seat_group, free } => {
                    self.log(Call::SetFreeSeats {
                        at,
                        seat_group,
                        free,
                    });
                    self.free[seat_group as usize] = free;
                    self.free_since[seat_group as usize] = at;
                    if let Err(e) = self.gate.run(CallKind::SetFreeSeats, || {
                        step.set_free_seats(at, seat_group, free)
                    }) {
                        self.error(CallKind::SetFreeSeats, e);
                    }
                }
                Input::Signal {
                    junction,
                    group,
                    flags,
                } => {
                    self.log(Call::Signal {
                        at,
                        junction,
                        group,
                        flags: flags.0,
                    });
                    if let Err(e) = self.gate.run(CallKind::Signal, || {
                        step.signal_request(junction, group, flags)
                    }) {
                        self.error(CallKind::Signal, e);
                    }
                }
                Input::EndNow { junction, group } => {
                    self.log(Call::EndNow {
                        at,
                        junction,
                        group,
                    });
                    if let Err(e) = self
                        .gate
                        .run(CallKind::Signal, || step.signal_end_now(junction, group))
                    {
                        self.error(CallKind::Signal, e);
                    }
                }
            }
        }
    }

    /// The frame's step call.
    pub fn step(&mut self, step: &mut dyn tc::TrafficStep, delta: tc::SimDuration) {
        self.log(Call::Step { delta });
        let answers = &mut self.answers;
        self.gate.run(CallKind::Step, || step.step(delta, answers));
    }

    /// `step` with an observer of every tick boundary (`CONTRACT.md` 3.6).
    pub fn step_observed(
        &mut self,
        step: &mut dyn tc::TrafficStep,
        delta: tc::SimDuration,
        observer: &mut dyn tc::TickObserver,
    ) {
        self.log(Call::Step { delta });
        let answers = &mut self.answers;
        self.gate.run(CallKind::Step, || {
            step.step_observed(delta, answers, observer)
        });
    }

    fn seat_index(&self, id: tc::SeatGroupId) -> Option<usize> {
        self.seat_index_of_id
            .get(id.0 as usize)
            .copied()
            .filter(|&i| i != u32::MAX)
            .map(|i| i as usize)
    }

    /// After the step: log the events, keep the book, remove every ended trip (4.3).
    pub fn after_step(&mut self, step: &mut dyn tc::TrafficStep) {
        let now = step.output().now;
        let n_events = step.output().events.len();
        for k in 0..n_events {
            let e = step.output().events[k].event;
            self.log(Call::Event(e));
            match e {
                tc::Event::SeatTaken { trip, seat_group } => {
                    let g = self.seat_index(seat_group);
                    if let Some(g) = g {
                        self.book[g] += 1;
                    }
                    let t = trip.0 as usize;
                    if t < self.held.len() {
                        if self.held[t].is_some() {
                            self.checks.seat_order += 1;
                        }
                        self.held[t] = g.map(|g| g as u32);
                    }
                }
                tc::Event::SeatReturned { trip, seat_group } => {
                    let g = self.seat_index(seat_group);
                    if let Some(g) = g {
                        self.book[g] -= 1;
                    }
                    let t = trip.0 as usize;
                    if t < self.held.len() {
                        if self.held[t] != g.map(|g| g as u32) {
                            self.checks.seat_order += 1;
                        }
                        self.held[t] = None;
                    }
                }
                tc::Event::Refused { .. } => {}
                tc::Event::Delivered { trip, .. } => {
                    let t = trip.0 as usize;
                    if t < self.held.len() {
                        if self.held[t].is_some() {
                            self.checks.delivered_with_seat += 1;
                        }
                        self.terminal[t] += 1;
                        if self.terminal[t] > 1 {
                            self.checks.double_end += 1;
                        }
                        self.ended[t] = true;
                        // 4.3 (CONTRACT 0.2): after every end the host removes the trip.
                        if let Some(slot) = self.slot_of[t] {
                            self.log(Call::RemoveTrip {
                                at: now,
                                trip,
                                slot,
                            });
                            if let Err(e) = self
                                .gate
                                .run(CallKind::RemoveTrip, || step.remove_trip(now, slot))
                            {
                                self.error(CallKind::RemoveTrip, e);
                            }
                        }
                    }
                }
                tc::Event::Cancelled { trip, .. } => {
                    let t = trip.0 as usize;
                    if t < self.held.len() {
                        self.terminal[t] += 1;
                        if self.terminal[t] > 1 {
                            self.checks.double_end += 1;
                        }
                        self.ended[t] = true;
                        // 4.3: the host removes it later in the same frame.
                        if let Some(slot) = self.slot_of[t] {
                            self.log(Call::RemoveTrip {
                                at: now,
                                trip,
                                slot,
                            });
                            if let Err(e) = self
                                .gate
                                .run(CallKind::RemoveTrip, || step.remove_trip(now, slot))
                            {
                                self.error(CallKind::RemoveTrip, e);
                            }
                        }
                    }
                }
            }
        }
        // The book: the step's must equal the events' and stay within the free seats once
        // a change has had time to apply.
        let out = step.output();
        for g in 0..self.book.len().min(out.book.len()) {
            if out.book[g] as i64 != self.book[g] {
                self.checks.book_mismatch += 1;
            }
            let settled = now.as_secs_f64() - self.free_since[g].as_secs_f64() >= self.grace_s;
            if settled && out.book[g] > self.free[g] {
                self.checks.over_free += 1;
            }
        }
    }

    pub fn log_digest(&self) -> u64 {
        self.answers.log.digest()
    }
}
