//! K18: the turn back beyond a far-side stop on a divided road. On the small grid made
//! divided (`first_lane_offset_m` 4) with a turn back from lane 0 at every approach and lots
//! on every other building, trips to lot buildings may reach a stop on the far side of their
//! segment by driving to that direction's end and turning back there, as the route's last
//! movement. Checked: off by default (no group gets a turn, none is made); on, turns are made,
//! every trip arrives, the invariants hold every frame, and the result is the same on 1 and
//! 3 threads.
mod common;

use common::*;
use traffic_contract::*;
use traffic_core::{rules::Rules, Config, Core, StepParams};

struct Outcome {
    delivered: u32,
    trips: u32,
    made: u64,
    planned: u64,
    vehicle_s: f64,
    hashes: Vec<u64>,
}

/// Adds, at every approach of every junction, a turn back from lane 0 into lane 0 of the
/// same segment's other direction (a U-turn of 8 m beyond the stop line and back).
fn add_turn_backs(net: &mut Network, width: f32, offset: f32) {
    let segs = net.segments.clone();
    for j in &mut net.junctions {
        for a in j.approaches.clone() {
            let seg = &segs[a.segment.0 as usize];
            let (p, q) = (seg.curve.points[0], seg.curve.points[3]);
            let (from, to, in_dir, out_dir) = match a.end {
                SegmentEnd::B => (p, q, Direction::AToB, Direction::BToA),
                SegmentEnd::A => (q, p, Direction::BToA, Direction::AToB),
            };
            let (ex, ey) = (to.x - from.x, to.y - from.y);
            let l = (ex * ex + ey * ey).sqrt();
            let (dx, dy) = ((to.x - from.x) / l, (to.y - from.y) / l);
            let off = offset + width * 0.5;
            // The end of lane 0 of the arriving direction, and the start of lane 0 of the
            // leaving one (on the other side of the centre line).
            let p0 = v(to.x + dy * off, to.y - dx * off);
            let p3 = v(to.x - dy * off, to.y + dx * off);
            let c = 8.0;
            j.turns.push(Turn {
                from_segment: a.segment,
                from_direction: in_dir,
                from_lane: 0,
                to_segment: a.segment,
                to_direction: out_dir,
                to_lane: 0,
                curve: Curve {
                    points: [
                        p0,
                        v(p0.x + dx * c, p0.y + dy * c),
                        v(p3.x + dx * c, p3.y + dy * c),
                        p3,
                    ],
                },
                length_m: 2.0 * c + 2.0 * off,
            });
        }
    }
}

fn v(x: f32, y: f32) -> Vec3 {
    Vec3 { x, y, z: 0.0 }
}

fn run(on: bool, threads: usize) -> Outcome {
    let mut g = grid(4, 3, 220.0, 2, &[], false);
    for rt in &mut g.net.road_types {
        rt.first_lane_offset_m = 4.0;
    }
    add_turn_backs(&mut g.net, 3.5, 4.0);
    add_lots(&mut g.net, 2);
    let net = g.net.clone();
    let mut cfg = Config {
        tick_s: 2.0,
        threads,
        max_vehicles: 2048,
        ..Config::default()
    };
    cfg.net.turn_beyond = on;
    let mut core = Core::with_params(cfg, StepParams::default(), Rules::standin());
    core.rebuild(&net);
    let groups = net.seat_groups.len() as u32;
    for gi in 0..groups {
        core.set_free_seats(SimTime(0), gi, 60).unwrap();
    }
    // Horizontal segments come first: (nx - 1) * ny of them, two buildings each.
    let horizontal = 3 * 3 * 2u32;
    let lot_dests: Vec<u32> = (0..horizontal)
        .filter(|&b| net.buildings[b as usize].lot.is_some())
        .collect();
    let origins: Vec<u32> = (horizontal..net.buildings.len() as u32).collect();
    let mut k = 0u32;
    for q in 0..300u32 {
        let origin = origins[(q as usize * 7) % origins.len()];
        let dest = lot_dests[(q as usize * 5 + q as usize / 7) % lot_dests.len()];
        let at = SimTime(q as u64 * 6_000_000);
        core.add_trip(at, &trip(k, origin, &[dest], 5.0)).unwrap();
        k += 1;
    }
    let (mut delivered, mut vehicle_s) = (0u32, 0.0f64);
    let mut hashes = Vec::with_capacity(1600);
    for f in 0..1600u32 {
        core.step(SimDuration::from_secs_f64(8.0), &mut AcceptAll);
        let out = core.output();
        for e in out.events {
            if let Event::Delivered { .. } = e.event {
                delivered += 1;
            }
        }
        vehicle_s += 8.0
            * out
                .vehicles
                .iter()
                .filter(|v| matches!(v.state, VehicleState::OnRoad | VehicleState::InBox))
                .count() as f64;
        remove_ended(&mut core);
        if let Err(e) = core.check_invariants() {
            panic!("frame {f}: {e}");
        }
        hashes.push(core.state_hash());
    }
    let st = core.turn_stats();
    Outcome {
        delivered,
        trips: k,
        made: st.made,
        planned: st.planned,
        vehicle_s,
        hashes,
    }
}

#[test]
fn turn_beyond_on_by_default_and_reaches_far_side_stops() {
    assert!(traffic_core::net::NetParams::default().turn_beyond);
    let off = run(false, 2);
    let on = run(true, 3);
    println!(
        "off: delivered {}/{} vehicle-s {:.0}; on: delivered {}/{} vehicle-s {:.0}, planned {} made {}",
        off.delivered, off.trips, off.vehicle_s, on.delivered, on.trips, on.vehicle_s, on.planned, on.made
    );
    assert_eq!(off.made, 0);
    assert_eq!(off.planned, 0);
    assert_eq!(off.delivered, off.trips);
    assert!(on.made > 10, "only {} turns made", on.made);
    assert_eq!(on.delivered, on.trips);
    // The trips that turn back no longer go round a block: less time on the road.
    assert!(
        on.vehicle_s < off.vehicle_s,
        "on {:.0} s against off {:.0} s",
        on.vehicle_s,
        off.vehicle_s
    );
    // The same on 1 thread as on 3, tick for tick.
    let one = run(true, 1);
    assert_eq!(one.hashes, on.hashes);
}
