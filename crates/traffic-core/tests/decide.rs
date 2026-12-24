//! The core's own deciding tests on a small grid (the full synthetic city is lane 2's):
//! frame independence, determinism across runs and thread counts, safety after every call.
//! Written before the runs; see docs/m1_predictions.md for what would prove the design wrong.
mod common;

use common::*;
use traffic_contract::*;
use traffic_core::rules::{Rules, SignalKind};
use traffic_core::{Config, Core};

/// The rule sets under test: the stand-ins, lane 3 with each signal controller.
const RULES: [&str; 4] = ["standin", "actuated", "pressure", "tables"];

fn rules(name: &str) -> Rules {
    match name {
        "standin" => Rules::standin(),
        "actuated" => Rules::lane3(SignalKind::Actuated),
        "tables" => Rules::lane3_tables(SignalKind::Actuated),
        _ => Rules::lane3(SignalKind::Pressure),
    }
}

/// A deterministic host: refuses one hand-over in ten (by trip and time), accepts the rest.
struct Picky;
impl Host for Picky {
    fn accepts(&mut self, now: SimTime, trip: TripId, _g: SeatGroupId) -> bool {
        let h = (trip.0 as u64).wrapping_mul(0x9e37_79b9_7f4a_7c15) ^ now.0;
        !h.wrapping_mul(0xbf58_476d_1ce4_e5b9).is_multiple_of(10)
    }
}

/// Section 4.3: the host removes every ended trip in the same frame and forgets its handle.
fn host_removes_ended(core: &mut Core, slots: &mut std::collections::HashMap<u32, VehicleSlot>) {
    let ended: Vec<u32> = core
        .output()
        .events
        .iter()
        .filter_map(|e| match e.event {
            Event::Delivered { trip, .. } | Event::Cancelled { trip, .. } => Some(trip.0),
            _ => None,
        })
        .collect();
    let now = core.now();
    for t in ended {
        if let Some(s) = slots.remove(&t) {
            core.remove_trip(now, s).unwrap();
        }
    }
}

/// One host input, by simulated time.
enum In {
    Trip(TripSpec),
    Remove(u32),
    Seats(u32, u32),
    Request(u32, u8),
}

/// The day: trips every 3 s for 40 minutes, some removed later, seats lowered and raised,
/// pedestrian calls at a signal.
/// Requests to a signal from other systems are read once per frame (CONTRACT 6.2), so a day
/// with them depends on the frames by definition: `requests` leaves them out.
fn day(g: &Grid, requests: bool) -> Vec<(u64, In)> {
    let groups = g.net.seat_groups.len() as u32;
    let mut v = Vec::new();
    for gi in 0..groups {
        v.push((0, In::Seats(gi, 3)));
    }
    for k in 0..800u32 {
        let at = k as u64 * 3_000_000;
        let origin = (k.wrapping_mul(7919)) % groups;
        let dest = (k.wrapping_mul(104_729) + 13) % groups;
        let top = 4.2 + (k % 5) as f32 * 0.5;
        v.push((
            at,
            In::Trip(trip(
                k,
                origin,
                &[dest, (dest + 7) % groups, (dest + 19) % groups],
                top,
            )),
        ));
        if k % 17 == 0 {
            v.push((at + 400_000_000, In::Remove(k)));
        }
        if k % 50 == 0 {
            v.push((at + 1_000_000, In::Seats(dest, 1)));
            v.push((at + 900_000_000, In::Seats(dest, 4)));
        }
    }
    let sig_j = g
        .net
        .junctions
        .iter()
        .position(|j| j.signal.is_some())
        .unwrap() as u32;
    for k in 0..40u64 {
        if requests {
            v.push((k * 97_000_000, In::Request(sig_j, (k % 2) as u8)));
        }
    }
    v.sort_by_key(|x| x.0);
    v
}

/// Drives the day with the given frame deltas (cycled), returns every tick's hash.
fn drive(
    rules_name: &str,
    tick_s: f64,
    threads: usize,
    deltas: &[f64],
    until_s: f64,
    check: bool,
    requests: bool,
) -> Vec<(u64, u64)> {
    let mut g = grid(5, 4, 150.0, 2, &[(1, 1), (3, 2), (2, 1)], false);
    add_lots(&mut g.net, 2);
    let mut core = Core::new(
        Config {
            tick_s,
            threads,
            max_vehicles: 2048,
            record_tick_hashes: true,
            seed: 42,
            ..Config::default()
        },
        rules(rules_name),
    );
    core.rebuild(&g.net);
    let inputs = day(&g, requests);
    let mut slots: std::collections::HashMap<u32, VehicleSlot> = Default::default();
    let mut next = 0usize;
    let mut now = 0.0f64;
    let mut k = 0usize;
    let mut hashes = Vec::new();
    while now < until_s {
        let d = deltas[k % deltas.len()];
        k += 1;
        let end_us = ((now + d) * 1e6).round() as u64;
        // The host makes every input due before the end of this frame, stamped with its time.
        while next < inputs.len() && inputs[next].0 < end_us {
            let (at, ref inp) = inputs[next];
            let at = SimTime(at);
            match inp {
                In::Trip(t) => {
                    slots.insert(t.trip.0, core.add_trip(at, t).unwrap());
                }
                In::Remove(t) => {
                    if let Some(s) = slots.remove(t) {
                        let _ = core.remove_trip(at, s);
                    }
                }
                In::Seats(gi, n) => core.set_free_seats(at, *gi, *n).unwrap(),
                In::Request(j, gr) => core
                    .signal_request(*j, *gr, RequestFlags(RequestFlags::PED_CALL))
                    .unwrap(),
            }
            next += 1;
        }
        core.step(SimDuration::from_secs_f64(d), &mut Picky);
        now += d;
        hashes.extend_from_slice(core.tick_hashes());
        host_removes_ended(&mut core, &mut slots);
        if check {
            if let Err(e) = core.check_invariants() {
                panic!("t={now}: {e}");
            }
            assert_eq!(
                core.output().stats.box_stands,
                0,
                "a vehicle stands in a box at t={now}"
            );
        }
    }
    hashes
}

fn hitches(seed: u64, n: usize) -> Vec<f64> {
    // Fastest setting at 30 fps with random hitches up to 12 s.
    let mut x = seed;
    (0..n)
        .map(|_| {
            x = x
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            if (x >> 33).is_multiple_of(7) {
                8.0 + ((x >> 40) % 4000) as f64 / 1000.0
            } else {
                8.0
            }
        })
        .collect()
}

const DAY_S: f64 = 3.0 * 3600.0;

fn compare(a: &[(u64, u64)], b: &[(u64, u64)], what: &str) {
    let n = a.len().min(b.len());
    assert!(n > 1000, "{what}: too few ticks ({n})");
    for i in 0..n {
        assert_eq!(a[i], b[i], "{what}: first difference at tick {}", a[i].0);
    }
}

#[test]
fn frame_independence() {
    for (r, tick) in RULES.iter().flat_map(|r| [0.5, 1.0, 2.0].map(|t| (*r, t))) {
        let base = drive(r, tick, 1, &[8.0], DAY_S, true, false);
        for (name, deltas) in [
            ("12 s", vec![12.0]),
            ("4 s", vec![4.0]),
            ("2.67 s", vec![8.0 / 3.0]),
            ("1.67 s", vec![1.0 / 0.6]),
            ("1.3 s", vec![1.3]),
            ("hitches", hitches(7, 4096)),
        ] {
            let other = drive(r, tick, 1, &deltas, DAY_S, false, false);
            compare(&base, &other, &format!("{r}, tick {tick}, frames {name}"));
        }
        println!(
            "{r}, tick {tick}: {} tick boundaries identical across 7 frame schedules",
            base.len()
        );
    }
}

#[test]
fn determinism_runs_and_threads() {
    for (r, tick) in RULES.iter().flat_map(|r| [1.0, 2.0].map(|t| (*r, t))) {
        let a = drive(r, tick, 1, &[8.0], DAY_S, false, true);
        let b = drive(r, tick, 1, &[8.0], DAY_S, false, true);
        compare(&a, &b, &format!("{r}, tick {tick}: run twice"));
        let c = drive(r, tick, 4, &[8.0], DAY_S, false, true);
        compare(&a, &c, &format!("{r}, tick {tick}: 1 thread vs 4"));
        println!(
            "{r}, tick {tick}: {} ticks identical (twice, 1 and 4 threads)",
            a.len()
        );
    }
}

/// Runs the day with `deltas` then one last frame to `stop_s`; returns every vehicle's record.
fn dump(tick_s: f64, deltas: &[f64], stop_s: f64) -> Vec<String> {
    let mut g = grid(5, 4, 150.0, 2, &[(1, 1), (3, 2), (2, 1)], false);
    add_lots(&mut g.net, 2);
    let mut core = Core::new(
        Config {
            tick_s,
            threads: 1,
            max_vehicles: 2048,
            seed: 42,
            ..Config::default()
        },
        Rules::standin(),
    );
    core.rebuild(&g.net);
    let inputs = day(&g, false);
    let mut slots: std::collections::HashMap<u32, VehicleSlot> = Default::default();
    let mut next = 0usize;
    let mut now = 0.0f64;
    let mut k = 0usize;
    while now < stop_s - 1e-9 {
        let mut d = deltas[k % deltas.len()];
        k += 1;
        if now + d > stop_s {
            d = stop_s - now;
        }
        let end_us = ((now + d) * 1e6).round() as u64;
        while next < inputs.len() && inputs[next].0 < end_us {
            let (at, ref inp) = inputs[next];
            let at = SimTime(at);
            match inp {
                In::Trip(t) => {
                    slots.insert(t.trip.0, core.add_trip(at, t).unwrap());
                }
                In::Remove(t) => {
                    if let Some(s) = slots.remove(t) {
                        let _ = core.remove_trip(at, s);
                    }
                }
                In::Seats(gi, n) => core.set_free_seats(at, *gi, *n).unwrap(),
                In::Request(j, gr) => core
                    .signal_request(*j, *gr, RequestFlags(RequestFlags::PED_CALL))
                    .unwrap(),
            }
            next += 1;
        }
        core.step(SimDuration::from_secs_f64(d), &mut Picky);
        now += d;
        host_removes_ended(&mut core, &mut slots);
    }
    let mut out: Vec<String> = core
        .lists
        .order
        .iter()
        .map(|&s| {
            let mut v = core.veh[s as usize];
            v.flags &= !4;
            format!("{v:?}")
        })
        .collect();
    out.sort();
    for (k, t) in core.taken.iter().enumerate() {
        out.push(format!("taken {k} {t} free {}", core.free[k]));
    }
    for (k, sg) in core.sig.iter().enumerate() {
        out.push(format!("sig {k} {sg:?}"));
    }
    out
}

#[test]
#[ignore]
fn trace_frames() {
    let t: f64 = std::env::var("TRACE_T")
        .ok()
        .and_then(|x| x.parse().ok())
        .unwrap_or(396.5);
    let a = dump(0.5, &[8.0], t);
    let b = dump(0.5, &[12.0], t);
    println!("{} vs {} vehicles", a.len(), b.len());
    let mut n = 0;
    for x in &a {
        if !b.contains(x) {
            println!("A: {x}");
            n += 1;
        }
    }
    for x in &b {
        if !a.contains(x) {
            println!("B: {x}");
            n += 1;
        }
    }
    println!("{n} differ");
}

#[test]
#[ignore]
fn trace_hashes() {
    let a = drive("standin", 0.5, 1, &[8.0], 600.0, false, false);
    let a2 = drive("standin", 0.5, 1, &[8.0], 600.0, true, false);
    let b = drive("standin", 0.5, 1, &[12.0], 600.0, false, false);
    let d: Vec<u64> = a
        .iter()
        .zip(&b)
        .filter(|(x, y)| x != y)
        .map(|(x, _)| x.0)
        .collect();
    let d2: Vec<u64> = a
        .iter()
        .zip(&a2)
        .filter(|(x, y)| x != y)
        .map(|(x, _)| x.0)
        .collect();
    println!("8 vs 12: {} differ: {:?}", d.len(), &d[..d.len().min(40)]);
    println!(
        "8 vs 8 checked: {} differ: {:?}",
        d2.len(),
        &d2[..d2.len().min(40)]
    );
}
