//! `head_far` on the 8-to-9 boundary (CONTRACT 27.8 with the flow pack's
//! eight grants, `MAX_COMMITS`): a plan from beyond a chain of short exit lanes starts at the
//! far lane only if the movement out of it, the chain's `depth + 1`-th grant, fits the budget.
//! At `depth == MAX_COMMITS` the remaining way-on depth saturated to 0 and `way_on_any(.., 0)`
//! accepted a ninth movement that `through_grant` refuses.
//!
//! The city: one row of junctions with eight 2 m links between J1 and J9 (a T junction each,
//! a 176 m road down from it), 176 m roads before J1 and after J9. From the road before J1,
//! link `d` is `d` movements in. Out of link `d` there is always a movement into a lane a car
//! stands in (the road down, or after J9 the road on), so the far lane is planned from exactly
//! when the budget allows its movement out.
use traffic_contract::*;

use crate::net::Net;
use crate::rear_hold_tests::common;
use crate::rules::{Rules, NONE};
use crate::state::{MAX_COMMITS, REAR_UP_MAX};
use crate::{Config, Core};

const LINKS: usize = 8;

fn city() -> Network {
    let mut xs = vec![0.0f32, 200.0];
    for _ in 1..=LINKS {
        let x = xs[xs.len() - 1] + 2.0 * 12.0 + 2.0;
        xs.push(x);
    }
    let x = xs[xs.len() - 1] + 200.0;
    xs.push(x);
    common::grid_at(&xs, &[0.0, 200.0], 1, &[], false).net
}

/// The full-mode core on the city, flow pack `flow_pack`, a car in slot 0 standing on the road
/// before J1 whose 27.8 memory names link `depth` as its far lane, `depth` movements in.
fn core_at(flow_pack: u8, depth: usize) -> (Core, u32) {
    let net = city();
    let mut c = Core::new(
        Config {
            tick_s: 1.0,
            threads: 1,
            max_vehicles: 8,
            ..Config::default()
        },
        Rules::standin(),
    );
    c.p.flow_pack = flow_pack;
    c.rebuild(&net);
    c.sync_chain_budget();
    let lane = |seg: usize| c.net.lane_of(Net::node_of(seg, Direction::AToB), 0);
    let (l0, far) = (lane(0), lane(depth));
    for d in 1..=LINKS {
        assert!((c.net.lanes[lane(d) as usize].length - 2.0).abs() < 0.01);
    }
    let v = &mut c.veh[0];
    v.trip.vehicle = common::car(12.0);
    v.lane = l0;
    v.s = c.net.lanes[l0 as usize].length - 1.0;
    v.head_skip_lane = l0;
    v.head_skip = 0;
    v.head_far_lane = far;
    v.head_far_depth = depth as u8;
    (c, l0)
}

#[test]
fn head_far_plans_from_a_far_lane_only_within_the_grant_budget() {
    assert_eq!(MAX_COMMITS, LINKS);
    assert_eq!(REAR_UP_MAX + 1, MAX_COMMITS);
    for depth in 1..=LINKS {
        let (c, l0) = core_at(1, depth);
        assert!(c.net.flow_chains);
        assert_eq!(c.net.commit_budget(), MAX_COMMITS);
        let got = c.head_far(0, l0, 0);
        println!(
            "flow pack, depth {depth}: {:?}",
            got.map(|g| (g.0, g.1, g.3))
        );
        if depth < MAX_COMMITS {
            let (far, skip, nodes, d) = got.expect("within the budget: planned from far");
            assert_eq!(far, c.veh[0].head_far_lane);
            assert_eq!(d as usize, depth);
            assert_eq!(nodes[0], c.net.lanes[l0 as usize].node);
            assert!(nodes[..depth].iter().all(|&n| n != NONE));
            assert!(!c.all_skipped(far, skip), "a movement out of far is left");
        } else {
            // The 8-to-9 boundary: the movement out of link 8 would be the ninth grant.
            assert!(got.is_none(), "depth {depth}: a ninth movement accepted");
        }
    }
}

#[test]
fn head_far_with_the_flow_pack_off_is_unchanged() {
    // Classic budget (four): as before, depth up to `CLASSIC_COMMITS` is taken (bit for bit).
    for depth in 1..=LINKS {
        let (c, l0) = core_at(2, depth);
        assert!(!c.net.flow_chains);
        let most = c.net.commit_budget();
        let got = c.head_far(0, l0, 0);
        assert_eq!(got.is_some(), depth <= most, "flow pack off, depth {depth}");
    }
}

#[test]
fn no_way_on_leads_over_a_closed_road() {
    // From link 1 the way on is the road down from its junction, or the links after it to
    // another: with those closed to the vehicle there is none.
    let (c, _) = core_at(1, 1);
    let v = c.veh[0];
    let link = |d: usize| Net::node_of(d, Direction::AToB);
    let l1 = c.net.lane_of(link(1), 0);
    let on = |open: &dyn Fn(u32) -> bool| {
        crate::follow::way_on_any(&c.net, &c.p, &v, l1, c.net.way_depth(), &|n| open(n))
    };
    assert!(on(&|_| true));
    assert!(!on(&|n| (1..=LINKS).any(|d| n == link(d))));
    assert!(!on(&|n| n != link(1)));
}
