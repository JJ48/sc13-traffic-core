//! The trip generator and the host's script of inputs.
//!
//! Every input the mock host will make is generated before the run, each with the
//! simulated time `at` it belongs to. The script therefore does not depend on how frames
//! fall, and the host allocates nothing while it plays it.

use crate::city::{BuildingKind, City};
use crate::rng::Rng;
use traffic_contract as tc;

/// A vehicle type with the spread of its vehicles: (min, max) of acceleration, braking and
/// top speed, in m/s² and m/s of simulated time (`CONTRACT.md` 2.5).
#[derive(Clone, Copy, Debug)]
pub struct TypeRange {
    pub id: u32,
    pub length_m: f32,
    pub front_m: f32,
    pub accel: (f32, f32),
    pub braking: (f32, f32),
    pub top_speed: (f32, f32),
    /// Relative frequency.
    pub weight: u32,
}

/// Types inside the ranges of `CONTRACT.md` 2.5 (top speed 3 to 6.5 m/s, acceleration 0.04
/// to 0.07 m/s², braking 0.09 to 0.13 m/s²), with lengths from 2.2 m to 12 m.
pub const VEHICLE_TYPES: [TypeRange; 8] = [
    TypeRange {
        id: 12,
        length_m: 5.78,
        front_m: 3.96,
        accel: (0.066, 0.070),
        braking: (0.122, 0.128),
        top_speed: (4.3, 5.6),
        weight: 30,
    },
    TypeRange {
        id: 23,
        length_m: 6.94,
        front_m: 5.10,
        accel: (0.066, 0.070),
        braking: (0.122, 0.128),
        top_speed: (4.3, 5.8),
        weight: 20,
    },
    TypeRange {
        id: 64,
        length_m: 6.33,
        front_m: 4.93,
        accel: (0.066, 0.070),
        braking: (0.121, 0.128),
        top_speed: (4.2, 5.8),
        weight: 20,
    },
    TypeRange {
        id: 150,
        length_m: 2.24,
        front_m: 1.93,
        accel: (0.067, 0.070),
        braking: (0.123, 0.126),
        top_speed: (4.6, 5.3),
        weight: 5,
    },
    TypeRange {
        id: 158,
        length_m: 7.55,
        front_m: 5.42,
        accel: (0.049, 0.062),
        braking: (0.105, 0.118),
        top_speed: (3.0, 3.7),
        weight: 10,
    },
    TypeRange {
        id: 117,
        length_m: 11.89,
        front_m: 9.05,
        accel: (0.049, 0.050),
        braking: (0.105, 0.106),
        top_speed: (3.0, 3.0),
        weight: 5,
    },
    TypeRange {
        id: 297,
        length_m: 11.34,
        front_m: 5.67,
        accel: (0.057, 0.057),
        braking: (0.128, 0.130),
        top_speed: (5.1, 5.1),
        weight: 5,
    },
    TypeRange {
        id: 3,
        length_m: 6.56,
        front_m: 4.65,
        accel: (0.067, 0.070),
        braking: (0.121, 0.128),
        top_speed: (6.0, 6.45),
        weight: 5,
    },
];

pub fn draw_vehicle(rng: &mut Rng) -> tc::VehicleType {
    let total: u32 = VEHICLE_TYPES.iter().map(|t| t.weight).sum();
    let mut k = rng.below(total);
    let t = VEHICLE_TYPES
        .iter()
        .find(|t| {
            if k < t.weight {
                true
            } else {
                k -= t.weight;
                false
            }
        })
        .unwrap();
    let mut r = |(lo, hi): (f32, f32)| lo + (hi - lo) * rng.f32();
    tc::VehicleType {
        id: tc::VehicleTypeId(t.id),
        length_m: t.length_m,
        front_m: t.front_m,
        acceleration_m_s2: r(t.accel),
        braking_m_s2: r(t.braking),
        top_speed_m_s: r(t.top_speed),
    }
}

#[derive(Clone, Debug)]
pub struct TripParams {
    /// Simulated seconds of trip creation.
    pub duration_s: f64,
    /// Trips created per simulated second at full rate.
    pub rate_per_s: f64,
    /// Seconds over which the rate ramps up from zero (a city filling).
    pub ramp_s: f64,
    /// Fraction of candidate lists whose last entry is the exit at the map's edge.
    pub exit_last_frac: f64,
    /// Fraction of trips that start at an exit (traffic coming into the city).
    pub from_exit_frac: f64,
    /// Fraction of trips the host removes at random while they run.
    pub removed_frac: f64,
    /// Every this many seconds, a fraction of seat groups get new free seats.
    pub seat_change_every_s: f64,
    pub seat_change_frac: f64,
    /// Pedestrian calls per signalled junction per simulated second.
    pub ped_calls_per_s: f64,
}

impl TripParams {
    /// A rate that holds about `vehicles` on the roads at once when a trip lasts about
    /// `mean_trip_s` simulated seconds (Little's law).
    pub fn holding(vehicles: u32, mean_trip_s: f64, duration_s: f64) -> Self {
        TripParams {
            duration_s,
            rate_per_s: vehicles as f64 / mean_trip_s,
            ramp_s: (mean_trip_s / 2.0).min(duration_s / 4.0),
            exit_last_frac: 0.4,
            from_exit_frac: 0.1,
            removed_frac: 0.02,
            seat_change_every_s: 300.0,
            seat_change_frac: 0.03,
            ped_calls_per_s: 1.0 / 120.0,
        }
    }
}

/// One input of the host.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Input {
    /// Index into `Script::trips` (= the trip id).
    AddTrip(u32),
    RemoveTrip(tc::TripId),
    SetFreeSeats {
        seat_group: u32,
        free: u32,
    },
    Signal {
        junction: u32,
        group: u8,
        flags: tc::RequestFlags,
    },
    EndNow {
        junction: u32,
        group: u8,
    },
}

#[derive(Clone, Debug)]
pub struct Script {
    /// Trip `i` has id `TripId(i)`.
    pub trips: Vec<tc::TripSpec>,
    pub created_at: Vec<tc::SimTime>,
    /// Inputs sorted by time; ties keep generation order.
    pub inputs: Vec<(tc::SimTime, Input)>,
    /// Free seats per seat group at the start.
    pub initial_free: Vec<u32>,
}

fn at(s: f64) -> tc::SimTime {
    tc::SimTime((s * 1e6).round() as u64)
}

/// The script of a run on `city` (seat groups = buildings, signalled junctions as in
/// [`crate::network::to_network`]).
pub fn generate(city: &City, p: &TripParams, seed: u64) -> Script {
    let root = Rng::new(seed).fork(0x7819);
    let mut rng = root.fork(1);
    let ordinary: Vec<u32> = city
        .buildings
        .iter()
        .filter(|b| b.kind == BuildingKind::Ordinary)
        .map(|b| b.id)
        .collect();
    let exits: Vec<u32> = city
        .buildings
        .iter()
        .filter(|b| b.kind == BuildingKind::Exit)
        .map(|b| b.id)
        .collect();
    let dests: Vec<u32> = city
        .destinations
        .iter()
        .map(|d| d.id)
        .filter(|&d| d != city.exit_destination)
        .collect();

    let mut trips = Vec::new();
    let mut created_at = Vec::new();
    let mut inputs = Vec::new();
    let mut t = 0.0;
    loop {
        // Poisson arrivals with a rate ramping up over `ramp_s`.
        let ramp = if p.ramp_s > 0.0 {
            (t / p.ramp_s).clamp(0.05, 1.0)
        } else {
            1.0
        };
        let rate = p.rate_per_s * ramp;
        t += -(1.0 - rng.f64()).ln() / rate;
        if t >= p.duration_s {
            break;
        }
        let id = trips.len() as u32;
        let origin = if !exits.is_empty() && rng.chance(p.from_exit_frac) {
            *rng.pick(&exits)
        } else {
            *rng.pick(&ordinary)
        };
        let n = match rng.below(100) {
            0..=29 => 1,
            30..=49 => 2,
            50..=69 => 3,
            70..=84 => 4,
            85..=94 => 5,
            _ => 6,
        };
        let mut candidates = [tc::DestinationId(0); tc::MAX_CANDIDATES];
        let exit_last = rng.chance(p.exit_last_frac);
        for (k, c) in candidates.iter_mut().enumerate().take(n) {
            *c = if exit_last && k == n - 1 {
                tc::DestinationId(city.exit_destination)
            } else {
                tc::DestinationId(*rng.pick(&dests))
            };
        }
        trips.push(tc::TripSpec {
            trip: tc::TripId(id),
            origin: tc::BuildingId(origin),
            vehicle: draw_vehicle(&mut rng),
            candidates,
            candidate_count: n as u8,
            start: Default::default(),
            start_on: None,
        });
        created_at.push(at(t));
        inputs.push((at(t), Input::AddTrip(id)));
        if rng.chance(p.removed_frac) {
            let later = t + rng.range_f64(30.0, 1500.0);
            inputs.push((at(later), Input::RemoveTrip(tc::TripId(id))));
        }
    }

    // Seats: the host changes some groups' free seats now and then, sometimes below what
    // is taken.
    let initial_free: Vec<u32> = city.buildings.iter().map(|b| b.seats).collect();
    let mut rng = root.fork(2);
    let mut ts = p.seat_change_every_s;
    while p.seat_change_every_s > 0.0 && ts < p.duration_s {
        for (g, b) in city.buildings.iter().enumerate() {
            if b.kind == BuildingKind::Ordinary && rng.chance(p.seat_change_frac) {
                let free = (b.seats as f64 * rng.range_f64(0.0, 1.3)).round() as u32;
                inputs.push((
                    at(ts),
                    Input::SetFreeSeats {
                        seat_group: g as u32,
                        free,
                    },
                ));
            }
        }
        ts += p.seat_change_every_s;
    }

    // Pedestrian calls and an occasional "end this now" at signals.
    let mut rng = root.fork(3);
    let signalled: Vec<u32> = city
        .junctions
        .iter()
        .filter(|j| j.signal_groups.is_some())
        .map(|j| j.id)
        .collect();
    if p.ped_calls_per_s > 0.0 {
        for (k, &j) in signalled.iter().enumerate() {
            let mut tj = 0.0;
            loop {
                tj += -(1.0 - rng.f64()).ln() / p.ped_calls_per_s;
                if tj >= p.duration_s {
                    break;
                }
                let group = rng.below(2) as u8;
                // Junction indices in the contract's network are positions among all
                // junctions; `j` is that position.
                let input = if rng.chance(0.05) {
                    Input::EndNow { junction: j, group }
                } else {
                    Input::Signal {
                        junction: j,
                        group,
                        flags: tc::RequestFlags(tc::RequestFlags::PED_CALL),
                    }
                };
                inputs.push((at(tj), input));
            }
            let _ = k;
        }
    }

    inputs.sort_by_key(|(t, _)| *t);
    Script {
        trips,
        created_at,
        inputs,
        initial_free,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::city::{generate as city, CityParams};

    #[test]
    fn types_in_contract_ranges() {
        let mut r = Rng::new(1);
        for _ in 0..1000 {
            let v = draw_vehicle(&mut r);
            assert!((3.0..=6.5).contains(&v.top_speed_m_s), "{v:?}");
            assert!((0.04..=0.07).contains(&v.acceleration_m_s2), "{v:?}");
            assert!((0.09..=0.13).contains(&v.braking_m_s2), "{v:?}");
            assert!(v.front_m > 0.0 && v.front_m < v.length_m);
        }
    }

    #[test]
    fn script_holds_ten_thousand() {
        let c = city(&CityParams::sized(7000), 1);
        let p = TripParams::holding(10_000, 900.0, 3600.0);
        let s = generate(&c, &p, 9);
        // At full rate, rate × mean duration = 10,000.
        assert!((p.rate_per_s * 900.0 - 10_000.0).abs() < 1e-6);
        let n = s.trips.len() as f64;
        assert!(n > 0.7 * p.rate_per_s * 3600.0, "{n}");
        let exit_last = s
            .trips
            .iter()
            .filter(|t| t.candidates[t.candidate_count as usize - 1].0 == c.exit_destination)
            .count() as f64;
        assert!((exit_last / n - 0.4).abs() < 0.03);
        assert!(s.trips.iter().all(|t| (1..=6).contains(&t.candidate_count)));
        assert!(s.inputs.windows(2).all(|w| w[0].0 <= w[1].0));
        assert!(s
            .inputs
            .iter()
            .any(|(_, i)| matches!(i, Input::RemoveTrip(_))));
        assert!(s
            .inputs
            .iter()
            .any(|(_, i)| matches!(i, Input::SetFreeSeats { .. })));
        assert!(s
            .inputs
            .iter()
            .any(|(_, i)| matches!(i, Input::Signal { .. })));
    }

    #[test]
    fn deterministic() {
        let c = city(&CityParams::sized(200), 1);
        let p = TripParams::holding(500, 600.0, 900.0);
        let a = generate(&c, &p, 4);
        let b = generate(&c, &p, 4);
        assert_eq!(a.trips, b.trips);
        assert_eq!(a.inputs, b.inputs);
    }
}
