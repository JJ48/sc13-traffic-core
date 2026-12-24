//! CONTRACT 22.14 (K17): the left across the road into a lot, on the small grid with lots
//! (`common::add_lots`), every seat group reached from either direction. Each of the five
//! conditions of 0.58 is checked here:
//! 1. the gap test: no vehicle on a lane the crossing crosses slows for a crosser (the scene
//!    has no launches near the crossed lanes, so every vehicle there was present and tested);
//! 2. a crosser on its curve is an obstacle: no body touches a crosser's (by the drawn
//!    poses, as rectangles 1.8 m wide);
//! 3. the entry curve takes it as a near-side entry: no two bodies overlap on an entry curve;
//! 4. its wait is counted per segment (lane-ticks), and 17.3's bound sends it on;
//! 5. one not in the innermost lane at the point drives on; every trip is delivered.
mod common;

use common::*;
use traffic_contract::*;
use traffic_core::{rules::Rules, Config, Core, StepParams};

/// How deep two bodies overlap (each a rectangle `width` wide from its rear to its front).
fn rect_overlap(a: [[f32; 2]; 2], b: [[f32; 2]; 2], width: f32) -> f32 {
    let corners = |r: [[f32; 2]; 2]| -> [[f32; 2]; 4] {
        let (dx, dy) = (r[1][0] - r[0][0], r[1][1] - r[0][1]);
        let l = (dx * dx + dy * dy).sqrt().max(1e-6);
        let (nx, ny) = (-dy / l * width * 0.5, dx / l * width * 0.5);
        [
            [r[0][0] + nx, r[0][1] + ny],
            [r[0][0] - nx, r[0][1] - ny],
            [r[1][0] - nx, r[1][1] - ny],
            [r[1][0] + nx, r[1][1] + ny],
        ]
    };
    let (ca, cb) = (corners(a), corners(b));
    let mut depth = f32::INFINITY;
    for r in [a, b] {
        let (dx, dy) = (r[1][0] - r[0][0], r[1][1] - r[0][1]);
        let l = (dx * dx + dy * dy).sqrt().max(1e-6);
        for axis in [[dx / l, dy / l], [-dy / l, dx / l]] {
            let proj = |c: &[[f32; 2]; 4]| {
                c.iter()
                    .fold((f32::INFINITY, f32::NEG_INFINITY), |(lo, hi), p| {
                        let x = p[0] * axis[0] + p[1] * axis[1];
                        (lo.min(x), hi.max(x))
                    })
            };
            let (pa, pb) = (proj(&ca), proj(&cb));
            let o = pa.1.min(pb.1) - pa.0.max(pb.0);
            if o <= 0.0 {
                return 0.0;
            }
            depth = depth.min(o);
        }
    }
    depth
}

// The test's own geometry, not the step's (CONTRACT 18.23 is the step's platform math).
#[allow(clippy::disallowed_methods)]
fn body(v: &VehicleView) -> [[f32; 2]; 2] {
    let ty = car(5.0);
    let (s, c) = v.pose.heading.sin_cos();
    let (x, y) = (v.pose.position.x, v.pose.position.y);
    let f = [x + c * ty.front_m, y + s * ty.front_m];
    [[f[0] - c * ty.length_m, f[1] - s * ty.length_m], f]
}

struct Outcome {
    delivered: u32,
    trips: u32,
    stats: traffic_core::CrossStats,
    crossings: usize,
}

/// A 4 x 3 grid, 220 m blocks, two lanes a direction, lots on every other building. Trips
/// start from the buildings of the vertical segments only (no launch beside the crossed
/// horizontal lanes) and go to lot buildings of the horizontal segments. `bound_s`: 17.3's
/// bound for a crosser.
fn run(cross: bool, bound_s: f32, check: &mut dyn FnMut(u32, &StepOutput)) -> Outcome {
    let mut g = grid(4, 3, 220.0, 2, &[], false);
    add_lots(&mut g.net, 2);
    for s in &mut g.net.seat_groups {
        s.either_direction = true;
    }
    let net = g.net.clone();
    let mut cfg = Config {
        tick_s: 2.0,
        threads: 2,
        max_vehicles: 2048,
        ..Config::default()
    };
    cfg.net.cross_left = cross;
    let mut p = StepParams::default();
    p.cross.bound_s = bound_s;
    let mut core = Core::with_params(cfg, p, Rules::standin());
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
    for q in 0..360u32 {
        let origin = origins[(q as usize * 7) % origins.len()];
        let dest = lot_dests[(q as usize * 5 + q as usize / 7) % lot_dests.len()];
        let at = SimTime(q as u64 * 5_000_000);
        core.add_trip(at, &trip(k, origin, &[dest], 5.0)).unwrap();
        k += 1;
    }
    let mut delivered = 0u32;
    for f in 0..1800u32 {
        core.step(SimDuration::from_secs_f64(8.0), &mut AcceptAll);
        let out = core.output();
        for e in out.events {
            if let Event::Delivered { .. } = e.event {
                delivered += 1;
            }
        }
        check(f, &out);
        remove_ended(&mut core);
        if let Err(e) = core.check_invariants() {
            panic!("frame {f}: {e}");
        }
    }
    Outcome {
        delivered,
        trips: k,
        stats: core.cross_stats().clone(),
        crossings: core.crossing_count(),
    }
}

#[test]
fn off_by_default_builds_no_crossing() {
    let o = run(false, 300.0, &mut |_, out| {
        assert!(out
            .vehicles
            .iter()
            .all(|v| !matches!(v.place, Place::Crossing { .. })));
    });
    assert_eq!(o.crossings, 0);
    assert_eq!(o.stats.made, 0);
    assert_eq!(o.delivered, o.trips);
}

#[test]
fn crossers_cross_unbraked_untouched_and_alone_on_the_entry() {
    let mut crossing_frames = 0u32;
    let o = run(true, 300.0, &mut |f, out| {
        let placed: Vec<usize> = (0..out.vehicles.len())
            .filter(|&i| {
                matches!(
                    out.vehicles[i].state,
                    VehicleState::OnRoad | VehicleState::InBox | VehicleState::InLot
                ) && !matches!(out.vehicles[i].place, Place::Nowhere | Place::Lot { .. })
            })
            .collect();
        for &a in &placed {
            let va = &out.vehicles[a];
            if !matches!(va.place, Place::Crossing { .. }) {
                continue;
            }
            crossing_frames += 1;
            // Condition 2: nothing touches a crosser.
            for &b in &placed {
                if b == a {
                    continue;
                }
                let d = rect_overlap(body(va), body(&out.vehicles[b]), 1.8);
                assert!(
                    d <= 0.01,
                    "frame {f}: trip {} on {:?} touches trip {} on {:?} by {d} m",
                    va.trip.0,
                    va.place,
                    out.vehicles[b].trip.0,
                    out.vehicles[b].place
                );
            }
        }
        // Condition 3: on every entry curve, front first and no two bodies overlap.
        for li in 0..out.lot_lists.len() {
            let mut rear = f32::INFINITY;
            for e in out.lot_lists.list(li) {
                let v = &out.vehicles[e.slot.0 as usize];
                if let Place::Lot { offset_m, .. } = v.place {
                    assert!(
                        offset_m <= rear + 0.01,
                        "frame {f}: lot list {li} overlaps at trip {}",
                        v.trip.0
                    );
                    rear = offset_m - car(5.0).length_m;
                }
            }
        }
    });
    println!(
        "crossings {} made {} bound {} not inner {} braked for {} own {} frames on a crossing {crossing_frames} delivered {}/{}",
        o.crossings,
        o.stats.made,
        o.stats.bound,
        o.stats.not_inner,
        o.stats.braked_for,
        o.stats.braked_own,
        o.delivered,
        o.trips
    );
    assert!(o.crossings > 0, "no crossing built");
    assert!(o.stats.made > 10, "only {} crossed", o.stats.made);
    // Condition 1: no vehicle on a crossed lane slowed for a crosser.
    assert_eq!(o.stats.braked_for, 0);
    // Condition 5 and the fallback: every trip arrives.
    assert_eq!(o.delivered, o.trips);
}

#[test]
fn the_bound_sends_waiting_crossers_on_and_their_wait_is_counted() {
    // A bound of 4 s: most crossers that must wait give up and take today's route.
    let o = run(true, 4.0, &mut |_, _| {});
    println!(
        "made {} bound {} not inner {} lane-ticks {} delivered {}/{}",
        o.stats.made,
        o.stats.bound,
        o.stats.not_inner,
        o.stats.wait_ticks.iter().sum::<u64>(),
        o.delivered,
        o.trips
    );
    assert!(o.stats.bound > 0, "the bound never fired");
    assert!(
        o.stats.wait_ticks.iter().sum::<u64>() > 0,
        "no wait counted"
    );
    // Those sent on by the bound (and those not in the innermost lane) still arrive.
    assert_eq!(o.delivered, o.trips);
}
