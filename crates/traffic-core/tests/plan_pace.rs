//! Route pacing (`FLOW_PLAN_PACE`, `Core::plan_pace`; flow pack only): at most that many plan jobs
//! a tick; the asks held back go in later ticks in the order they were made, none for ever;
//! with the flow pack off, or under the cap, the step is as without it.
mod common;

use common::*;
use traffic_contract::*;
use traffic_core::{rules::Rules, Config, Core};

const TRIPS: u32 = 60;

/// A 4 x 4 grid with `TRIPS` trips added at once; flow pack `fp`, pacing `pace`.
fn burst(fp: u8, pace: usize) -> Core {
    let g = grid(4, 4, 124.0, 1, &[], false);
    let mut core = Core::new(
        Config {
            tick_s: 1.0,
            threads: 1,
            max_vehicles: 128,
            ..Config::default()
        },
        Rules::standin(),
    );
    core.p.flow_pack = fp;
    core.plan_pace = pace;
    core.rebuild(&g.net);
    for gi in 0..g.net.seat_groups.len() as u32 {
        core.set_free_seats(SimTime(0), gi, 50).unwrap();
    }
    let nb = g.net.buildings.len() as u32;
    for k in 0..TRIPS {
        let (o, d) = (k % nb, (k * 7 + 3) % nb);
        core.add_trip(
            SimTime(0),
            &trip(k, o, &[if d == o { (d + 1) % nb } else { d }], 12.0),
        )
        .unwrap();
    }
    core
}

/// Steps `ticks` single ticks; the plan jobs of each.
fn jobs_per_tick(core: &mut Core, ticks: usize) -> Vec<u64> {
    let mut out = Vec::new();
    for t in 0..ticks {
        let j0 = core.route_stats().jobs;
        core.step(SimDuration::from_secs_f64(1.0), &mut AcceptAll);
        if let Err(e) = core.check_invariants() {
            panic!("tick {t}: {e}");
        }
        remove_ended(core);
        out.push(core.route_stats().jobs - j0);
    }
    out
}

#[test]
fn the_pace_caps_the_jobs_of_a_tick_and_serves_every_ask() {
    const PACE: usize = 8;
    let mut core = burst(1, PACE);
    let jobs = jobs_per_tick(&mut core, 40);
    println!("jobs per tick {jobs:?}; {:?}", core.pace);
    assert!(jobs.iter().all(|&j| j <= PACE as u64), "{jobs:?}");
    assert!(core.pace.ticks_capped > 0 && core.pace.held > 0);
    // Every trip's first plan served, none held for longer than the burst needs.
    assert!(core.pace.served[0] >= TRIPS as u64, "{:?}", core.pace);
    let drain = (TRIPS as u64).div_ceil(PACE as u64);
    assert!(
        core.pace.wait_max[0] <= drain,
        "{:?} (drain {drain})",
        core.pace
    );
}

#[test]
fn without_the_flow_pack_the_pace_does_nothing() {
    let mut a = burst(2, 8);
    let mut b = burst(2, 0);
    let ja = jobs_per_tick(&mut a, 30);
    let jb = jobs_per_tick(&mut b, 30);
    assert_eq!(ja, jb);
    assert!(ja[0] > 8, "{ja:?}");
    assert_eq!(a.pace.ticks_capped, 0);
    assert_eq!(a.state_hash(), b.state_hash());
}

#[test]
fn under_the_cap_the_step_is_as_without_it() {
    let mut a = burst(1, TRIPS as usize + 1);
    let mut b = burst(1, 0);
    let ja = jobs_per_tick(&mut a, 60);
    let jb = jobs_per_tick(&mut b, 60);
    assert_eq!(ja, jb);
    assert_eq!(a.pace.ticks_capped, 0);
    assert_eq!(a.state_hash(), b.state_hash());
}

#[test]
fn a_paced_run_is_deterministic() {
    let mut a = burst(1, 8);
    let mut b = burst(1, 8);
    jobs_per_tick(&mut a, 60);
    jobs_per_tick(&mut b, 60);
    assert_eq!(a.state_hash(), b.state_hash());
    assert_eq!(a.pace, b.pace);
}
