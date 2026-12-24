//! The digest of the step's visible state at a tick boundary.
//!
//! What is hashed is what must be bit-identical at a tick boundary whatever the frames
//! (`CONTRACT.md` 8.1):
//! - every live vehicle (not free, not ended, not scheduled), **keyed by trip id**, not by
//!   slot, since slots are reused at call boundaries: state, type, committed place, speed,
//!   seat;
//! - every ordered list, alive entries only (dead entries live until the next call, so they
//!   depend on the frames), as trip ids;
//! - the signals, the book, and the census counts;
//! - all events so far, in order (kept by [`Digester::absorb_events`] after every frame).
//!
//! Poses are not hashed: they are interpolated to the frame's time, which is meant to vary.

use crate::hash::{StateHasher, VehicleDigests, PARTS};
use traffic_contract as tc;

pub fn hash_event(h: &mut StateHasher, e: &tc::Event) {
    match *e {
        tc::Event::SeatTaken { trip, seat_group } => {
            h.u32(1);
            h.u32(trip.0);
            h.u32(seat_group.0);
        }
        tc::Event::SeatReturned { trip, seat_group } => {
            h.u32(2);
            h.u32(trip.0);
            h.u32(seat_group.0);
        }
        tc::Event::Refused { trip, seat_group } => {
            h.u32(3);
            h.u32(trip.0);
            h.u32(seat_group.0);
        }
        tc::Event::Delivered { trip, seat_group } => {
            h.u32(4);
            h.u32(trip.0);
            h.u32(seat_group.0);
        }
        tc::Event::Cancelled { trip, reason } => {
            h.u32(5);
            h.u32(trip.0);
            h.u32(reason as u32);
        }
    }
}

fn hash_place(h: &mut StateHasher, p: &tc::Place) {
    match *p {
        tc::Place::Nowhere => h.u32(0),
        tc::Place::Road {
            segment,
            direction,
            lane,
            offset_m,
        } => {
            h.u32(1);
            h.u32(segment);
            h.u32(direction.index() as u32);
            h.u32(lane as u32);
            h.f32(offset_m);
        }
        tc::Place::Box {
            junction,
            turn,
            offset_m,
        } => {
            h.u32(2);
            h.u32(junction);
            h.u32(turn);
            h.f32(offset_m);
        }
        tc::Place::Lot {
            lot,
            curve,
            leaving,
            offset_m,
        } => {
            h.u32(3);
            h.u32(lot);
            h.u32(curve as u32);
            h.u32(leaving as u32);
            h.f32(offset_m);
        }
        tc::Place::Crossing { crossing, offset_m } => {
            h.u32(4);
            h.u32(crossing);
            h.f32(offset_m);
        }
    }
}

pub fn is_live(s: tc::VehicleState) -> bool {
    !matches!(
        s,
        tc::VehicleState::Free | tc::VehicleState::Ended | tc::VehicleState::Scheduled
    )
}

fn hash_vehicle(v: &tc::VehicleView) -> u64 {
    let mut h = StateHasher::new();
    h.u32(v.trip.0);
    h.u32(v.state as u32);
    h.u32(v.vehicle_type.0);
    hash_place(&mut h, &v.place);
    h.f32(v.speed_m_s);
    h.u64(v.seat.map_or(u64::MAX, |s| s.0 as u64));
    h.finish()
}

/// Keeps the running hash of events and the scratch needed to digest without allocating.
pub struct Digester {
    events: StateHasher,
    order: Vec<(u32, u32)>,
}

impl Digester {
    pub fn with_capacity(vehicles: usize) -> Self {
        Digester {
            events: StateHasher::new(),
            order: Vec::with_capacity(vehicles),
        }
    }

    /// Call once after every frame, before [`Digester::digest`].
    pub fn absorb_events(&mut self, out: &tc::StepOutput) {
        for e in out.events {
            hash_event(&mut self.events, &e.event);
        }
    }

    fn sort_live(&mut self, out: &tc::StepOutput) {
        self.order.clear();
        for (slot, v) in out.vehicles.iter().enumerate() {
            if is_live(v.state) && self.order.len() < self.order.capacity() {
                self.order.push((v.trip.0, slot as u32));
            }
        }
        self.order.sort_unstable();
    }

    /// The digest's parts: vehicles, lists, signals, book (with the census), events.
    pub fn digest(&mut self, out: &tc::StepOutput) -> [u64; PARTS] {
        self.sort_live(out);
        let mut hv = StateHasher::new();
        for &(_, slot) in &self.order {
            hv.u64(hash_vehicle(&out.vehicles[slot as usize]));
        }
        let mut hl = StateHasher::new();
        for (kind, lists) in [
            (1u32, &out.segment_lists),
            (2, &out.box_lists),
            (3, &out.lot_lists),
            (4, &out.building_queues),
        ] {
            for i in 0..lists.len() {
                let l = lists.list(i);
                if l.iter().any(|e| e.alive) {
                    hl.u32(kind);
                    hl.u32(i as u32);
                    for e in l.iter().filter(|e| e.alive) {
                        let trip = out
                            .vehicles
                            .get(e.slot.0 as usize)
                            .map_or(u32::MAX, |v| v.trip.0);
                        hl.u32(trip);
                    }
                }
            }
        }
        let mut hs = StateHasher::new();
        for s in out.signals {
            hs.u32(s.junction);
            for g in 0..2 {
                hs.u32(s.groups[g].light as u32);
                hs.f32(s.groups[g].timer_s);
                hs.u32(s.requests[g].0 as u32);
            }
            hs.bool(s.box_hold);
        }
        let mut hb = StateHasher::new();
        for &b in out.book {
            hb.u32(b);
        }
        hb.u32(out.census.vehicles);
        hb.u32(out.census.waiting);
        [
            hv.finish(),
            hl.finish(),
            hs.finish(),
            hb.finish(),
            self.events.finish(),
        ]
    }

    /// Per-vehicle digests (trip id, digest), sorted by trip id: to name the first vehicle
    /// that differs.
    pub fn vehicles(&mut self, out: &tc::StepOutput) -> VehicleDigests {
        self.sort_live(out);
        VehicleDigests(
            self.order
                .iter()
                .map(|&(trip, slot)| (trip, hash_vehicle(&out.vehicles[slot as usize])))
                .collect(),
        )
    }
}
