//! CONTRACT 14 on the small grid with lots (`common::add_lots`): trips leave and arrive by
//! lot curves, nothing overlaps on a lot curve, every seat taken is given back exactly once,
//! the lot lists and the queues name the right vehicles, a building without a lot keeps its
//! kerb, and nothing stands for ever on a lot curve (all drained once demand has passed).
mod common;

use std::collections::HashMap;

use common::*;
use traffic_contract::*;
use traffic_core::{rules::Rules, Config, Core};

#[test]
fn lots_launch_receive_and_give_seats_back_once() {
    let mut g = grid(4, 4, 140.0, 2, &[(1, 1), (2, 2)], true);
    add_lots(&mut g.net, 2);
    let net = g.net.clone();
    let mut core = Core::new(
        Config {
            tick_s: 2.0,
            threads: 2,
            max_vehicles: 2048,
            ..Config::default()
        },
        Rules::standin(),
    );
    core.rebuild(&net);
    let groups = net.seat_groups.len() as u32;
    for gi in 0..groups {
        core.set_free_seats(SimTime(0), gi, 50).unwrap();
    }
    // Bursts: 40 trips from each of a few lot buildings within a minute, and a steady
    // stream from everywhere.
    let mut origin_of = HashMap::new();
    let mut k = 0u32;
    for b in [0u32, 4, 8, 12] {
        for q in 0..40u32 {
            let dest = (b * 7 + q * 13 + 3) % groups;
            let at = SimTime(q as u64 * 1_500_000);
            core.add_trip(at, &trip(k, b, &[dest], 5.0)).unwrap();
            origin_of.insert(k, b);
            k += 1;
        }
    }
    for q in 0..400u32 {
        let origin = (q * 7919) % groups;
        let dest = (q * 104_729 + 13) % groups;
        let at = SimTime(q as u64 * 4_000_000);
        core.add_trip(at, &trip(k, origin, &[dest], 5.0)).unwrap();
        origin_of.insert(k, origin);
        k += 1;
    }
    let lot_of: Vec<Option<u32>> = net.buildings.iter().map(|b| b.lot).collect();
    let (mut taken, mut returned) = (HashMap::<u32, i32>::new(), HashMap::<u32, i32>::new());
    let (mut delivered, mut seen_leaving, mut seen_entering, mut queued_max) = (0, 0, 0, 0);
    let mut lot_stand_max = 0.0f32;
    for f in 0..1500 {
        core.step(SimDuration::from_secs_f64(8.0), &mut AcceptAll);
        let out = core.output();
        for e in out.events {
            match e.event {
                Event::SeatTaken { trip, .. } => {
                    let t = taken.entry(trip.0).or_default();
                    *t += 1;
                    // Taken again only after it was given back.
                    assert_eq!(*t - returned.get(&trip.0).copied().unwrap_or(0), 1);
                }
                Event::SeatReturned { trip, .. } => {
                    let r = returned.entry(trip.0).or_default();
                    *r += 1;
                    assert_eq!(
                        taken.get(&trip.0).copied().unwrap_or(0) - *r,
                        0,
                        "trip {}",
                        trip.0
                    );
                }
                Event::Delivered { .. } => delivered += 1,
                _ => {}
            }
        }
        // Every vehicle on a lot curve is in that curve's list once; only lot buildings'
        // trips leave by a lot.
        let mut in_lists = vec![0u32; out.vehicles.len()];
        for li in 0..out.lot_lists.len() {
            let mut prev = f32::INFINITY;
            for e in out.lot_lists.list(li) {
                in_lists[e.slot.0 as usize] += 1;
                let v = &out.vehicles[e.slot.0 as usize];
                let Place::Lot {
                    lot,
                    curve,
                    leaving,
                    offset_m,
                } = v.place
                else {
                    panic!("frame {f}: lot list {li} names {:?}", v.place);
                };
                assert_eq!(lot_list_index(&net.lots, lot, curve, leaving), li);
                assert!(offset_m <= prev, "lot list {li} not front first");
                prev = offset_m;
            }
        }
        for (slot, v) in out.vehicles.iter().enumerate() {
            if v.state != VehicleState::InLot {
                continue;
            }
            assert_eq!(in_lists[slot], 1, "frame {f}: trip {} lists", v.trip.0);
            if let Place::Lot { lot, leaving, .. } = v.place {
                if leaving {
                    seen_leaving += 1;
                    assert_eq!(lot_of[origin_of[&v.trip.0] as usize], Some(lot));
                } else {
                    seen_entering += 1;
                }
            }
        }
        // Queues: waiting trips of lot buildings only, each in its origin's queue.
        assert_eq!(out.building_queues.len(), lot_of.len());
        for (b, lot) in lot_of.iter().enumerate() {
            let q = out.building_queues.list(b);
            queued_max = queued_max.max(q.len());
            if !q.is_empty() {
                assert!(lot.is_some(), "building {b} has no lot but a queue");
            }
            for e in q {
                let v = &out.vehicles[e.slot.0 as usize];
                assert_eq!(v.state, VehicleState::WaitingAtOrigin);
                assert_eq!(origin_of[&v.trip.0], b as u32);
            }
        }
        lot_stand_max = lot_stand_max.max(out.stats.lot_max_standing_s);
        remove_ended(&mut core);
        if let Err(e) = core.check_invariants() {
            panic!("frame {f}: {e}");
        }
    }
    // Every seat taken is given back exactly once, or still held.
    let out = core.output();
    let held: HashMap<u32, i32> = out
        .vehicles
        .iter()
        .filter(|v| v.seat.is_some())
        .map(|v| (v.trip.0, 1))
        .collect();
    for (t, &n) in &taken {
        let r = returned.get(t).copied().unwrap_or(0);
        assert_eq!(n, r + held.get(t).copied().unwrap_or(0), "trip {t}");
    }
    println!(
        "delivered {delivered}, vehicle-frames leaving {seen_leaving} entering \
         {seen_entering}, longest queue {queued_max}, longest stand on a lot curve \
         {lot_stand_max} s, stats {:?}",
        out.stats
    );
    // The bursts make a jam (14.8), but nothing stands for ever: once demand has passed,
    // every lot curve and every queue is empty.
    assert_eq!(out.stats.on_lot_curves, 0, "vehicles left on lot curves");
    assert_eq!(out.census.waiting, 0, "trips left waiting");
    assert!(delivered > 450, "only {delivered} delivered");
    assert!(seen_leaving > 0 && seen_entering > 0);
    assert!(queued_max > 1, "the bursts never queued");
}

/// S12 / CONTRACT 19.2: a short vehicle (2.24 m, shorter than `jam_spacing_m = 3.0`) whose
/// destination lot connector sits at the very start of its exit lane (`param = 0.0`,
/// `stop_off = 2.34 m < 3.0 m`) still leaves the box, clears it, and turns into the lot.
/// Would prove it wrong: the motorcycle stuck in the box or not delivered.
#[test]
fn short_vehicle_reaches_near_start_lot_without_stopping_in_box() {
    let mut g = grid(3, 3, 140.0, 2, &[(1, 1)], true);
    add_lots(&mut g.net, 2);
    // Put every lot's entry connector right at the start of its road segment (`param = 0.0`).
    for lot in &mut g.net.lots {
        for c in &mut lot.connectors {
            c.entry_road.param = 0.0;
        }
    }
    let net = g.net.clone();
    let mut rules = Rules::standin();
    rules.following = Box::new(traffic_core::rules::following::Idm {
        params: traffic_core::rules::following::IdmParams {
            jam_spacing_m: 3.0,
            ..Default::default()
        },
    });
    let mut core = Core::with_params(
        Config {
            tick_s: 2.0,
            threads: 1,
            max_vehicles: 128,
            ..Config::default()
        },
        traffic_core::StepParams {
            s_queue: 3.0,
            ..Default::default()
        },
        rules,
    );
    core.rebuild(&net);
    let groups = net.seat_groups.len() as u32;
    for gi in 0..groups {
        core.set_free_seats(SimTime(0), gi, 20).unwrap();
    }
    // Send 2.24 m motorcycles from every lot building to several other lot buildings.
    let lot_buildings: Vec<u32> = net
        .buildings
        .iter()
        .enumerate()
        .filter_map(|(i, b)| b.lot.map(|_| i as u32))
        .collect();
    let mut sent = 0u32;
    for (idx, &orig) in lot_buildings.iter().enumerate() {
        let dest_b = lot_buildings[(idx + 3) % lot_buildings.len()];
        let Some(sg) = net.seat_groups.iter().position(|s| s.building.0 == dest_b) else {
            continue;
        };
        let mut t = trip(sent, orig, &[sg as u32], 2.24);
        t.vehicle.front_m = 1.93;
        core.add_trip(SimTime(sent as u64 * 2_000_000), &t).unwrap();
        sent += 1;
    }
    assert!(sent >= 4);
    let mut delivered = 0u32;
    for _ in 0..300 {
        core.step(SimDuration::from_secs_f64(8.0), &mut AcceptAll);
        for e in core.output().events {
            if matches!(e.event, Event::Delivered { .. }) {
                delivered += 1;
            }
        }
        remove_ended(&mut core);
        core.check_invariants().expect("invariants");
    }
    assert_eq!(delivered, sent, "delivered {delivered} of {sent}");
    assert_eq!(core.output().stats.box_stands, 0, "vehicle stood in box");
}
