//! The launch at a kerb point close to its lane's start: the vehicle goes on the road just
//! past the start, clear of it by the spacing, and does not wait for ever on an empty road.
mod common;

use common::*;
use traffic_contract::*;
use traffic_core::{rules::Rules, Config, Core};

/// A straight road of two 100 m segments; building 0's kerb is 0.5 m past the start of its
/// lane (segment 0, a to b), the trip's destination is the kerb of segment 1 (a to b).
fn launch_at(param: f32) -> Option<usize> {
    let mut g = grid(3, 1, 124.0, 1, &[], false);
    let curb = CurbAccess {
        segment: SegmentId(0),
        direction: Direction::AToB,
        param,
    };
    g.net.buildings[0].curb = Some(curb);
    let mut core = Core::new(
        Config {
            tick_s: 1.0,
            threads: 1,
            max_vehicles: 16,
            ..Config::default()
        },
        Rules::standin(),
    );
    core.rebuild(&g.net);
    for gi in 0..g.net.seat_groups.len() as u32 {
        core.set_free_seats(SimTime(0), gi, 5).unwrap();
    }
    core.add_trip(SimTime(0), &trip(0, 0, &[2], 10.0)).unwrap();
    for f in 0..30 {
        core.step(SimDuration::from_secs_f64(1.0), &mut AcceptAll);
        if let Err(e) = core.check_invariants() {
            panic!("frame {f}: {e}");
        }
        if core
            .output()
            .vehicles
            .iter()
            .any(|v| v.state == VehicleState::OnRoad)
        {
            return Some(f);
        }
    }
    None
}

#[test]
fn a_kerb_at_the_lane_start_launches() {
    // 0.5 m and 0 m from the start (the kerb point at junction a), and mid-block as a check.
    for param in [0.005, 0.0, 0.5] {
        let f = launch_at(param);
        assert!(
            f.is_some_and(|f| f <= 3),
            "kerb at param {param}: launched at frame {f:?}"
        );
    }
}
