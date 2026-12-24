//! V1: reads the step's state after a frame into a replay frame (`traffic_bench::viz`).
//! Shared by m3_lots (`--viz`) and the bench test that proves it measures only. It reads the
//! core and its output and writes nothing to either.

use std::collections::HashMap;

use traffic_bench::viz::{self, VizFrame, VizVehicle};
use traffic_contract as tc;
use traffic_core::state::Phase;
use traffic_core::Core;

/// What one standing vehicle waits for: (state code, `waits_for`), from the caller's walker.
/// Also asked for a vehicle creeping below [`CREEP_M_S`] (not on a lot curve): its code stays
/// 0, and its `waits_for` is the leader it creeps behind, so that a chain runs through a
/// creeping queue to its head (0 if it creeps behind nothing).
pub type Waits<'a> = dyn FnMut(&Core, &tc::StepOutput<'_>, usize) -> (u8, u32) + 'a;

/// The walker's creeping speed, m/s: below it a vehicle close behind its leader creeps.
pub const CREEP_M_S: f32 = 1.0;

pub struct Capture {
    /// The core's signal indices in the order of the header's `signal_junctions` (ascending
    /// junction id), and those ids.
    sig_order: Vec<usize>,
    pub signal_junctions: Vec<u32>,
    /// Core movement index -> its index in `network/turns.json`.
    mov_index: Vec<u32>,
    /// Core building index -> building id.
    pub building_id: Vec<u32>,
    /// Seat group id -> building id (a delivery's destination building).
    group_building: HashMap<u32, u32>,
    launched_seen: Vec<bool>,
    launched: Vec<(u32, u32)>,
    delivered: Vec<(u32, u32)>,
    /// The vehicles, by state code, the standing ones, and the code-0 vehicles with a
    /// `waits_for` (creeping behind a leader), of the last frame captured (the
    /// bench's own count, printed beside the file for the check).
    pub last_counts: (usize, usize, [usize; 10], usize),
}

impl Capture {
    /// `mov_index`: per core movement its index in `turns.json` (`None`: the core's own order).
    /// `group_building`: seat group id -> building id (the contract's `Network::seat_groups`).
    pub fn new(c: &Core, group_building: HashMap<u32, u32>, mov_index: Option<Vec<u32>>) -> Self {
        let n = &c.net;
        let mut sig: Vec<(u32, usize)> = n
            .junctions
            .iter()
            .enumerate()
            .filter(|(_, jc)| jc.signal != u32::MAX)
            .map(|(jx, jc)| (n.junction_ids[jx], jc.signal as usize))
            .collect();
        sig.sort_unstable();
        let mut building_id = vec![u32::MAX; n.building_ids.len()];
        for &(id, ix) in &n.building_ids {
            if (ix as usize) < building_id.len() {
                building_id[ix as usize] = id;
            }
        }
        Capture {
            sig_order: sig.iter().map(|x| x.1).collect(),
            signal_junctions: sig.iter().map(|x| x.0).collect(),
            mov_index: mov_index.unwrap_or_else(|| (0..n.movements.len() as u32).collect()),
            building_id,
            group_building,
            launched_seen: Vec::new(),
            launched: Vec::new(),
            delivered: Vec::new(),
            last_counts: (0, 0, [0; 10], 0),
        }
    }

    fn bid(&self, ix: u32) -> u32 {
        self.building_id
            .get(ix as usize)
            .copied()
            .unwrap_or(u32::MAX)
    }

    /// Every frame: the launches and deliveries since the last call (kept until `frame`).
    pub fn observe(&mut self, c: &Core, out: &tc::StepOutput<'_>) {
        for (i, ov) in out.vehicles.iter().enumerate() {
            if !matches!(
                ov.state,
                tc::VehicleState::OnRoad | tc::VehicleState::InBox | tc::VehicleState::InLot
            ) {
                continue;
            }
            let t = ov.trip.0 as usize;
            if t >= self.launched_seen.len() {
                self.launched_seen.resize(t + 1, false);
            }
            if !self.launched_seen[t] {
                self.launched_seen[t] = true;
                let b = self.bid(c.veh[i].origin);
                self.launched.push((ov.trip.0, b));
            }
        }
        for e in out.events {
            if let tc::Event::Delivered { trip, seat_group } = e.event {
                let b = self
                    .group_building
                    .get(&seat_group.0)
                    .copied()
                    .unwrap_or(u32::MAX);
                self.delivered.push((trip.0, b));
            }
        }
    }

    /// The frame to record now; `waits` names what each standing vehicle waits for.
    pub fn frame(&mut self, c: &Core, out: &tc::StepOutput<'_>, waits: &mut Waits<'_>) -> VizFrame {
        let n = &c.net;
        let mut vehicles = Vec::with_capacity(out.vehicles.len() / 2);
        let mut waiting: HashMap<u32, u32> = HashMap::new();
        let mut counts = (0usize, 0usize, [0usize; 10], 0usize);
        for (i, ov) in out.vehicles.iter().enumerate() {
            let v = &c.veh[i];
            if v.phase == Phase::Waiting {
                *waiting.entry(self.bid(v.origin)).or_default() += 1;
                continue;
            }
            if !matches!(
                ov.state,
                tc::VehicleState::OnRoad | tc::VehicleState::InBox | tc::VehicleState::InLot
            ) || v.lane == u32::MAX
            {
                continue;
            }
            let lane = &n.lanes[v.lane as usize];
            let (place_lo, place_tag) = if lane.is_box() {
                viz::place_movement(self.mov_index[lane.movement as usize])
            } else if lane.is_lot() {
                let ll = &n.lot_lanes[lane.lot as usize];
                if ll.cross != u32::MAX {
                    viz::place_crossing(ll.cross)
                } else {
                    viz::place_lot(n.lot_curve_base[ll.lot as usize] + ll.curve as u32, ll.exit)
                }
            } else {
                let node = lane.node;
                viz::place_road(
                    n.segment_ids[node as usize / 2],
                    (node % 2) as u8,
                    lane.lane_no,
                )
            };
            let standing = v.v < c.p.standing_speed;
            let (state, w) = if standing {
                waits(c, out, i)
            } else if lane.is_lot() {
                (7, 0)
            } else if v.ask_lane != traffic_core::rules::NONE
                || v.answer != traffic_core::rules::NONE
            {
                // L2 (CONTRACT 27.10): an asker or an answerer moving: codes 12 and 13.
                match waits(c, out, i) {
                    (s @ (12 | 13), w) => (s, w),
                    (_, w) if v.v < CREEP_M_S => (0, w),
                    _ => (0, 0),
                }
            } else if v.v < CREEP_M_S {
                (0, waits(c, out, i).1)
            } else {
                (0, 0)
            };
            if state == 0 && w != 0 {
                counts.3 += 1;
            }
            counts.0 += 1;
            if viz::STATES.get(state as usize).is_some_and(|s| s.2) {
                counts.1 += 1;
            }
            if (state as usize) < 10 {
                counts.2[state as usize] += 1;
            }
            vehicles.push(VizVehicle {
                trip: ov.trip.0,
                waits_for: w,
                place_lo,
                offset: viz::quant(v.s as f64, viz::OFFSET_M, 65535) as u16,
                place_tag,
                speed: viz::quant(v.v as f64, viz::SPEED_M_S, 255) as u8,
                state,
                length: viz::quant(v.trip.vehicle.length_m as f64, viz::LENGTH_M, 255) as u8,
                stand_s: viz::quant(v.stand_s as f64, viz::STAND_S, 65535) as u16,
            });
        }
        let signals = self
            .sig_order
            .iter()
            .map(|&s| {
                let sg = &c.sig[s];
                if matches!(sg.phase, traffic_core::rules::SignalPhase::AllRed { .. }) {
                    viz::colour::pack(viz::colour::ALL_RED, viz::colour::ALL_RED)
                } else {
                    let col = |l: tc::Light| match l {
                        tc::Light::Green => viz::colour::GREEN,
                        tc::Light::Yellow => viz::colour::YELLOW,
                        _ => viz::colour::RED,
                    };
                    viz::colour::pack(col(sg.lights[0]), col(sg.lights[1]))
                }
            })
            .collect();
        let mut waiting: Vec<(u16, u16)> = waiting
            .into_iter()
            .map(|(b, k)| (b.min(65535) as u16, k.min(65535) as u16))
            .collect();
        waiting.sort_unstable();
        self.last_counts = counts;
        VizFrame {
            time_s: out.now.as_secs_f64(),
            vehicles,
            signals,
            launched: std::mem::take(&mut self.launched),
            delivered: std::mem::take(&mut self.delivered),
            waiting,
        }
    }
}
