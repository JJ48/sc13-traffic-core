//! CONTRACT 23.35 (b) in the full mode: a speed whose move in one tick cannot change the
//! vehicle's place is zero. The following law has a fixed point: a vehicle braking to a
//! standing leader or its line can be left with a speed so small (6.5e-8 m/s in the embedded
//! day that found it) that no tick moves it; it never reaches 0, so it never counts as at rest
//! for the tests of exactly zero (the follower's sleep, the launch from rest), nor do the
//! vehicles behind it.
//!
//! Would prove the rule wrong (or not built): after any tick, a driving vehicle with a speed
//! above zero that a tick's move would not take off its place.
mod common;

use common::*;
use traffic_contract::*;
use traffic_core::state::Phase;
use traffic_core::{rules::Rules, Config, Core};

#[test]
fn no_vehicle_keeps_a_speed_that_cannot_move_it() {
    let tick_s = 2.0;
    let mut g = grid(4, 4, 140.0, 2, &[(1, 1), (2, 2)], true);
    add_lots(&mut g.net, 2);
    let mut core = Core::new(
        Config {
            tick_s,
            threads: 1,
            max_vehicles: 2048,
            ..Config::default()
        },
        Rules::standin(),
    );
    core.rebuild(&g.net);
    let groups = g.net.seat_groups.len() as u32;
    for gi in 0..groups {
        core.set_free_seats(SimTime(0), gi, 50).unwrap();
    }
    for k in 0..400u32 {
        let origin = (k * 7919) % groups;
        let dest = (k * 104_729 + 13) % groups;
        let at = SimTime(k as u64 * 4_000_000);
        core.add_trip(at, &trip(k, origin, &[dest, (dest + 5) % groups], 5.0))
            .unwrap();
    }
    let tau = tick_s as f32;
    let (mut crawls, mut first) = (0u64, None);
    let mut moving = 0u64;
    for f in 0..1800 {
        core.step(SimDuration::from_secs_f64(8.0), &mut AcceptAll);
        remove_ended(&mut core);
        for v in &core.veh {
            if v.phase != Phase::Driving && v.phase != Phase::InLot {
                continue;
            }
            if v.v > 0.0 {
                moving += 1;
                if v.s + v.v * tau == v.s {
                    crawls += 1;
                    first.get_or_insert((f, v.trip.trip, v.lane, v.s, v.v));
                }
            }
        }
    }
    assert!(moving > 0, "nothing moved: the test tests nothing");
    assert_eq!(
        crawls, 0,
        "vehicle-frames with a speed that cannot move them (first: frame, trip, lane, s, v = \
         {first:?})"
    );
}
