//! S14 (CONTRACT 20.4): bounded short-lane chain green-clearance hold & chain-grant gate.
//!
//! Models an unsignalized upstream junction J1 = (1, 1) joined by a 7.7 m short lane to a
//! signalized downstream junction J2 = (2, 1) running short clearance (yellow = 12 s,
//! all-red = 4 s) with 3x braking and stock acceleration — the geometry of J365->J328 and
//! J366->J329, where signal-to-signal coupling cannot apply.
mod common;

use common::*;
use traffic_contract::*;
use traffic_core::rules::actuated::{Actuated, ActuatedParams};
use traffic_core::rules::signal_core::SignalTiming;
use traffic_core::rules::{Rules, SignalKind};
use traffic_core::{Config, Core};

const XS: [f32; 4] = [0.0, 150.0, 181.7, 331.7];
const YS: [f32; 3] = [0.0, 150.0, 300.0];
const SHORT: u32 = 4;
const FROM_SOUTH: u32 = 20;
const FROM_NORTH: u32 = 31;
const EAST: u32 = 10;
const SOUTH: u32 = 23;
const CHAIN: u32 = 50_000;

fn run_short_yellow(chain_hold_max_s: f32) -> (u64, u64, u64, u64, u64, u32, u32, f32) {
    // Only J2 = (2, 1) is signalized; J1 = (1, 1) is unsignalized (like J366 -> J329).
    let net = grid_at(&XS, &YS, 1, &[(2, 1)], false).net;
    assert!(net.segments[SHORT as usize].length_m < 8.0);
    let cfg = Config {
        tick_s: 2.0,
        threads: 2,
        max_vehicles: 4096,
        ..Config::default()
    };
    let timing = SignalTiming {
        min_green_s: 32.0,
        max_green_s: 60.0,
        yellow_s: 12.0,
        all_red_s: 4.0,
        gap_s: 10.0,
        ..SignalTiming::default()
    };
    let mut rules = Rules::lane3(SignalKind::Actuated);
    rules.signals = Box::new(Actuated {
        params: ActuatedParams { timing },
    });
    let mut core = Core::new(cfg, rules);
    core.p.chain_hold_max_s = chain_hold_max_s;
    // Built on the stock slow acceleration (below): the flow pack (`FLOW_ACCEL_SCALE`) off.
    core.p.flow_pack = 2;
    core.rebuild(&net);
    for gi in 0..net.seat_groups.len() as u32 {
        core.set_free_seats(SimTime(0), gi, 10_000).unwrap();
    }

    let make_trip = |id: u32, from: u32, to: u32, speed: f32| {
        let mut t = trip(id, from, &[to], speed);
        t.vehicle.length_m = 7.55; // 7.7 - 0.5 (line_margin) = 7.2 < 7.55 => !stops_clear
        t.vehicle.acceleration_m_s2 = 0.069; // stock slow acceleration
        t.vehicle.braking_m_s2 = 0.375; // 3x stock braking
        t
    };

    let mut id = 0u32;
    let mut chains_offered = 0u32;
    let secs = 3600u32;
    for t in (0..secs).step_by(2) {
        // Steady cross traffic at J2 so J2 repeatedly ends group 0 green at max_green_s
        if t % 20 == 0 {
            core.add_trip(
                SimTime(u64::from(t) * 1_000_000),
                &make_trip(id, FROM_NORTH, SOUTH, 5.0),
            )
            .unwrap();
            id += 1;
        }
        // Slow turning chains from J1 (south -> right into 7.7 m short lane -> straight at J2),
        // traversing ~22 m at ~1.0 m/s (~22 s > 12 s yellow)
        if t % 12 == 2 {
            core.add_trip(
                SimTime(u64::from(t) * 1_000_000),
                &make_trip(CHAIN + chains_offered, FROM_SOUTH, EAST, 1.0),
            )
            .unwrap();
            chains_offered += 1;
        }
    }

    let s2 = core.net.junctions[6].signal as usize;
    let mut prev_lights = core.sig[s2].lights;
    let mut green_run = 0.0f32;
    let mut max_green_seen = 0.0f32;
    let mut yellow_run = 0.0f32;
    let mut chains_done = 0u32;
    let mut cross_done = 0u32;

    for _ in 0..((secs + 600) / 2) {
        core.step(SimDuration::from_secs_f64(2.0), &mut AcceptAll);
        let lights = core.sig[s2].lights;
        // SignalView safety invariants:
        // 1. At most one group green.
        assert!(!(lights[0] == Light::Green && lights[1] == Light::Green));
        // 2. Never green straight to red (yellow must intervene).
        for g in 0..2 {
            assert!(
                !(prev_lights[g] == Light::Green && lights[g] == Light::Red),
                "green straight to red on group {g}"
            );
        }
        // 3. Yellow lasts full yellow_s (12 s).
        if lights[0] == Light::Yellow || lights[1] == Light::Yellow {
            yellow_run += 2.0;
        } else if yellow_run > 0.0 {
            assert!(
                yellow_run >= timing.yellow_s - 1e-3,
                "short yellow {yellow_run} s"
            );
            yellow_run = 0.0;
        }
        // 4. Track maximum green length to prove bounded non-starvation.
        if lights[0] == Light::Green {
            green_run += 2.0;
            max_green_seen = max_green_seen.max(green_run);
        } else {
            green_run = 0.0;
        }
        prev_lights = lights;

        for e in core.output().events {
            if let Event::Delivered { trip, .. } = e.event {
                if trip.0 >= CHAIN {
                    chains_done += 1;
                } else {
                    cross_done += 1;
                }
            }
        }
        remove_ended(&mut core);
    }

    let st = core.output().stats;
    (
        st.committed_after_green_entries,
        st.red_crossings,
        core.s13_kept,
        core.chain_holds,
        core.chain_hold_cap_hits,
        chains_done,
        cross_done,
        max_green_seen,
    )
}

#[test]
fn short_lane_chain_hold_clears_20_4_and_stays_bounded() {
    let off = run_short_yellow(0.0);
    let on = run_short_yellow(36.0);
    println!("chain_hold=0:  {off:?}");
    println!("chain_hold=36: {on:?}");
    let (c204_off, _, _, _, _, chains_off, cross_off, _) = off;
    let (c204_on, red_on, kept_on, holds, cap_hits, chains_done, cross_done, max_green) = on;
    assert!(
        c204_off > 0,
        "baseline without chain hold must reproduce 20.4: {off:?}"
    );
    assert_eq!(
        c204_on, 0,
        "expected 0 committed_after_green_entries with chain hold"
    );
    assert_eq!(red_on, 0, "expected 0 red_crossings with chain hold");
    assert_eq!(kept_on, 0, "expected 0 s13_kept with chain hold");
    assert!(holds > 0, "expected chain hold to engage");
    assert_eq!(cap_hits, 0, "expected 0 cap hits under bounded drain");
    assert!(chains_done >= 40, "chains must flow: {chains_done}");
    assert!(
        chains_done + cross_done >= chains_off + cross_off,
        "total throughput must not regress: {} vs {}",
        chains_done + cross_done,
        chains_off + cross_off
    );
    assert!(
        cross_done > cross_off,
        "cross group must not starve: {cross_done} vs {cross_off}"
    );
    assert!(
        max_green <= 60.0 + 36.0,
        "green length exceeded max_green + chain_hold_max_s: {max_green}"
    );
}

#[test]
fn short_lane_chain_hold_strictly_respects_cap() {
    let tight = run_short_yellow(6.0);
    println!("chain_hold=6:  {tight:?}");
    let (_c204, red, _kept, holds, cap_hits, _chains, cross_done, max_green) = tight;
    assert_eq!(red, 0);
    assert!(holds > 0);
    assert!(
        cap_hits > 0,
        "tight 6 s cap should trigger cap_hits: {tight:?}"
    );
    assert!(
        max_green <= 60.0 + 6.0,
        "green length exceeded max_green + 6 s cap: {max_green}"
    );
    assert!(
        cross_done > 40,
        "cross group served under tight cap: {cross_done}"
    );
}
