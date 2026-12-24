//! Flow pack: each vehicle drives at its own type's acceleration times
//! `FLOW_ACCEL_SCALE` (3x), up to `FLOW_ACCEL_CAP` (0.30 m/s²) and never below its own, in place
//! of one floor for every type (`FLOW_MIN_ACCEL`, 0.21 m/s²). The factor is applied where
//! the acceleration is read (`flow_accel`), never stored: the vehicle's type stays as the host
//! gave it, so re-importing it cannot compound the factor, and with the flow pack off every
//! read is the type's own figure bit for bit.
mod common;

use common::*;
use traffic_contract::*;
use traffic_core::rules::Rules;
use traffic_core::{
    flow_accel, same_vehicle_type, sane_accel, Config, Core, FLOW_ACCEL_CAP, FLOW_ACCEL_SCALE,
    MIN_ACCEL,
};

/// The dataset's classes (`data-p7e-lv-30h/vehicles/vehicle_types.csv`, 0.021-0.090 m/s²), a
/// type at the cap's edge, and synthetic fast ones.
const SEMI: f32 = 0.028;
const BUS: f32 = 0.056;
const SEDAN: f32 = 0.069;
const FAST: f32 = 0.084;
const SYNTH: f32 = 0.50;

#[test]
fn flow_accel_scales_every_class_by_three_and_never_shrinks_or_blows_up() {
    assert_eq!(FLOW_ACCEL_SCALE, 3.0);
    assert_eq!(FLOW_ACCEL_CAP, 0.30);
    // Below the cap / 3: exactly 3x (bit for bit `a * 3.0`), every class and its spread kept.
    for (raw, want) in [
        (0.021, 0.063),
        (SEMI, 0.084),
        (0.035, 0.105),
        (BUS, 0.168),
        (0.0625, 0.1875),
        (SEDAN, 0.207),
        (0.0764, 0.2292),
        (FAST, 0.252),
        (0.0902, 0.2706),
    ] {
        let got = flow_accel(true, raw);
        assert_eq!(got.to_bits(), (raw * 3.0).to_bits(), "{raw}");
        assert!((got - want).abs() < 1e-6, "{raw}: {got} vs {want}");
    }
    // Between the cap / 3 and the cap: raised to the cap, never past it.
    assert_eq!(flow_accel(true, 0.10), FLOW_ACCEL_CAP);
    assert_eq!(flow_accel(true, 0.2), FLOW_ACCEL_CAP);
    assert_eq!(flow_accel(true, FLOW_ACCEL_CAP), FLOW_ACCEL_CAP);
    // At or above the cap: its own, bit for bit (never shrunk, never blown up).
    for raw in [0.30001, SYNTH, 1.5, 2.0, 10.0] {
        assert_eq!(flow_accel(true, raw).to_bits(), raw.to_bits(), "{raw}");
    }
    // Never below the type's own, and the order of the types is kept.
    let mut prev = 0.0f32;
    for k in 0..=3000 {
        let raw = k as f32 * 0.001;
        let got = flow_accel(true, raw);
        assert!(got >= raw && got >= prev, "{raw}: {got} (prev {prev})");
        assert!(got <= raw.max(FLOW_ACCEL_CAP), "{raw}: {got}");
        prev = got;
    }
    // Off: the type's own figure, bit for bit, for every well-formed type (finite, at least
    // `MIN_ACCEL`).
    for raw in [MIN_ACCEL, SEMI, BUS, SEDAN, FAST, 0.21, SYNTH, 2.0, 1e6] {
        assert_eq!(flow_accel(false, raw).to_bits(), raw.to_bits(), "{raw}");
    }
    // A malformed figure (zero, negative, below the floor, NaN, infinite) reads as the floor,
    // on and off: never NaN, infinite or negative.
    for raw in [
        0.0f32,
        -0.0,
        -0.5,
        1e-9,
        f32::NAN,
        f32::INFINITY,
        f32::NEG_INFINITY,
    ] {
        assert_eq!(sane_accel(raw).to_bits(), MIN_ACCEL.to_bits(), "{raw}");
        assert_eq!(
            flow_accel(false, raw).to_bits(),
            MIN_ACCEL.to_bits(),
            "{raw}"
        );
        let on = flow_accel(true, raw);
        assert_eq!(on.to_bits(), (MIN_ACCEL * 3.0).to_bits(), "{raw}");
    }
}

/// Odd figures through `flow_accel` with the pack on and off: always
/// finite and positive, the well-formed ones as the factor drives them.
#[test]
fn malformed_accelerations_read_as_the_floor_and_well_formed_ones_unchanged() {
    let cases: [(f32, f32, f32); 7] = [
        // raw, off, on
        (0.0, MIN_ACCEL, MIN_ACCEL * 3.0),
        (-0.5, MIN_ACCEL, MIN_ACCEL * 3.0),
        (f32::NAN, MIN_ACCEL, MIN_ACCEL * 3.0),
        (f32::INFINITY, MIN_ACCEL, MIN_ACCEL * 3.0),
        (0.001, 0.001, 0.001 * 3.0),
        (0.069, 0.069, 0.069 * 3.0),
        (0.50, 0.50, 0.50),
    ];
    for (raw, off, on) in cases {
        for (flow, want) in [(false, off), (true, on)] {
            let got = flow_accel(flow, raw);
            assert!(got.is_finite() && got > 0.0, "{raw} {flow}: {got}");
            assert_eq!(
                got.to_bits(),
                want.to_bits(),
                "{raw} {flow}: {got} vs {want}"
            );
        }
    }
}

/// A vehicle type NaN in a figure is the same type when given again (the embedded
/// mode's keep and hand-back tests), and differs from any other figure; other types compare as
/// `==` does.
#[test]
fn a_nan_type_is_the_same_type_again() {
    let base = VehicleType {
        id: VehicleTypeId(3),
        length_m: 4.5,
        front_m: 3.5,
        acceleration_m_s2: 0.069,
        braking_m_s2: 0.3,
        top_speed_m_s: 15.0,
    };
    assert!(same_vehicle_type(&base, &base));
    for a in [0.0f32, -0.5, f32::NAN, f32::INFINITY, 0.001, 0.069, 0.50] {
        let t = VehicleType {
            acceleration_m_s2: a,
            ..base
        };
        assert!(
            same_vehicle_type(&t, &t.clone()),
            "{a}: the same type again"
        );
        assert_eq!(
            same_vehicle_type(&t, &base),
            a == 0.069,
            "{a} against 0.069"
        );
    }
    // -0.0 == 0.0 as before (the test is `==` but for NaN).
    let z = VehicleType {
        acceleration_m_s2: 0.0,
        ..base
    };
    let nz = VehicleType {
        acceleration_m_s2: -0.0,
        ..base
    };
    assert!(same_vehicle_type(&z, &nz));
    let other = VehicleType {
        id: VehicleTypeId(4),
        ..base
    };
    assert!(!same_vehicle_type(&base, &other));
}

/// The 4 x 4 grid of `smoke.rs` with 300 trips; trip `k` (id `k + 1`) of acceleration
/// `accel(k)`, the flow pack `flow_pack`. Checks the stored type of every vehicle after every
/// frame; returns each slot's lane, metres and speed (bits) and the deliveries.
fn run(flow_pack: u8, frames: usize, accel: &dyn Fn(u32) -> f32) -> (Vec<(u32, u32, u32)>, u64) {
    let mut g = grid(4, 4, 140.0, 2, &[(1, 1), (2, 2)], true);
    add_lots(&mut g.net, 2);
    let mut core = Core::new(
        Config {
            tick_s: 1.0,
            threads: 2,
            max_vehicles: 2048,
            ..Config::default()
        },
        Rules::standin(),
    );
    core.p.flow_pack = flow_pack;
    core.rebuild(&g.net);
    assert_eq!(core.flow_on(), flow_pack == 1);
    let groups = g.net.seat_groups.len() as u32;
    for gi in 0..groups {
        core.set_free_seats(SimTime(0), gi, 50).unwrap();
    }
    for k in 0..300u32 {
        let origin = (k * 7919) % groups;
        let dest = (k * 104_729 + 13) % groups;
        let mut t = trip(k + 1, origin, &[dest, (dest + 5) % groups], 5.0);
        t.vehicle.acceleration_m_s2 = accel(k);
        core.add_trip(SimTime(k as u64 * 4_000_000), &t).unwrap();
    }
    let mut delivered = 0;
    for f in 0..frames {
        core.step(SimDuration::from_secs_f64(8.0), &mut AcceptAll);
        delivered += core
            .output()
            .events
            .iter()
            .filter(|e| matches!(e.event, Event::Delivered { .. }))
            .count() as u64;
        // Never stored: every vehicle's type is the one the host gave, whatever the pack.
        for v in &core.veh {
            let id = v.trip.trip.0;
            if (1..=300).contains(&id) {
                assert_eq!(
                    v.trip.vehicle.acceleration_m_s2.to_bits(),
                    accel(id - 1).to_bits(),
                    "frame {f}: trip {id}'s stored acceleration"
                );
            }
        }
        remove_ended(&mut core);
        if let Err(e) = core.check_invariants() {
            panic!("frame {f}: {e}");
        }
    }
    let state = core
        .veh
        .iter()
        .map(|v| (v.lane, v.s.to_bits(), v.v.to_bits()))
        .collect();
    (state, delivered)
}

/// A city of every class: the step stores each type's own figure (with the pack on and off)
/// and delivers its trips.
#[test]
fn mixed_classes_keep_their_own_type_with_the_pack_on_and_off() {
    let classes = [SEMI, BUS, SEDAN, FAST, SYNTH];
    let mix = |k: u32| classes[k as usize % classes.len()];
    let (_, on) = run(1, 600, &mix);
    let (_, off) = run(2, 600, &mix);
    println!("mixed classes delivered: on {on}, off {off}");
    assert!(on > 150 && off > 150, "on {on}, off {off}");
}

/// With the pack on, a type of 0.10 and one of 0.30 both drive at the cap: the same city of
/// either drives bit for bit alike (the factor is read everywhere the acceleration is). With it
/// off they differ. A city of semis and one of sedans differ with the pack on (one floor
/// drove both at 0.21, bit for bit alike).
#[test]
fn the_pack_reads_the_scaled_figure_everywhere_and_keeps_the_classes_apart() {
    let frames = 300;
    let at = |a: f32| move |_k: u32| a;
    let on_010 = run(1, frames, &at(0.10));
    let on_030 = run(1, frames, &at(0.30));
    assert_eq!(on_010, on_030, "on: 0.10 drives as 0.30 (both at the cap)");
    let off_010 = run(2, frames, &at(0.10));
    let off_030 = run(2, frames, &at(0.30));
    assert_ne!(off_010.0, off_030.0, "off: each its own");
    let on_semi = run(1, frames, &at(SEMI));
    let on_sedan = run(1, frames, &at(SEDAN));
    assert_ne!(on_semi.0, on_sedan.0, "on: a semi is not a sedan");
    // 3 x 0.069 = 0.207 < the cap: a sedan city on is not the capped one.
    assert_ne!(
        on_sedan.0, on_030.0,
        "on: 0.069 is scaled, not floored to the cap"
    );
    // Above the cap the pack leaves the figure alone: 0.5 and 2.0 drive as their own.
    let on_synth = run(1, frames, &at(SYNTH));
    let on_two = run(1, frames, &at(2.0));
    assert_ne!(on_synth.0, on_two.0, "on: 0.5 and 2.0 each their own");
}
