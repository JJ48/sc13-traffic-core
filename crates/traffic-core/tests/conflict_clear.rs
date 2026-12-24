//! With the flow pack running, a request is not held by
//! a conflict whose every holder's rear has passed the conflict's clear point
//! (`Net::conflict_clear`: the last point of the conflicting curve within `CLEAR_DISTANCE_M` of
//! the request's own curve, plus `CLEAR_MARGIN_M`). The table is built with the network
//! whatever the flow pack (no digest reads it); only `Core::flow_on` uses it.
mod common;

use common::*;
use traffic_contract::TrafficStep;
use traffic_core::net::{clear_point, CLEAR_DISTANCE_M, CLEAR_MARGIN_M};
use traffic_core::rules::{Rules, SignalKind};
use traffic_core::{Config, Core};

fn line(a: [f32; 2], b: [f32; 2], n: usize) -> (Vec<[f32; 3]>, Vec<f32>) {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let len = (dx * dx + dy * dy).sqrt();
    let pts = (0..=n)
        .map(|k| {
            let f = k as f32 / n as f32;
            [a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]), 0.0]
        })
        .collect();
    let s = (0..=n).map(|k| len * k as f32 / n as f32).collect();
    (pts, s)
}

#[test]
fn clear_point_of_a_crossing_a_far_curve_and_a_curve_close_to_its_end() {
    let (pa, _) = line([-10.0, 0.0], [10.0, 0.0], 8);
    // Crossing at its middle: clear 4 m past the crossing, plus the margin.
    let (pb, sb) = line([0.0, -10.0], [0.0, 10.0], 8);
    let x = clear_point(&pa, &pb, &sb, 20.0);
    let want = 10.0 + CLEAR_DISTANCE_M + CLEAR_MARGIN_M;
    assert!((x - want).abs() < 0.3, "crossing: {x} vs {want}");
    // Never within the distance: clear from its start.
    let (pf, sf) = line([-10.0, 20.0], [10.0, 20.0], 8);
    assert_eq!(clear_point(&pa, &pf, &sf, 20.0), 0.0);
    // Close up to its end: never clear inside the box.
    let (pe, se) = line([0.0, -10.0], [0.0, 2.0], 8);
    assert!(clear_point(&pa, &pe, &se, 12.0).is_infinite());
}

#[test]
fn every_conflict_has_a_clear_point_past_its_conflict_point_merges_never() {
    let mut g = grid(3, 3, 150.0, 2, &[(1, 1)], true);
    add_lots(&mut g.net, 1);
    let cfg = Config {
        tick_s: 1.0,
        threads: 1,
        max_vehicles: 1024,
        ..Config::default()
    };
    let mut c = Core::new(cfg, Rules::lane3(SignalKind::default()));
    c.rebuild(&g.net);
    let net = &c.net;
    assert_eq!(net.conflict_clear.len(), net.conflicts.len());
    let (mut finite, mut merges) = (0usize, 0usize);
    for m in &net.movements {
        for e in m.conf_off as usize..(m.conf_off + m.conf_len) as usize {
            let b = &net.movements[net.conflicts[e] as usize];
            let x = net.conflict_clear[e];
            if b.to_lane == m.to_lane {
                assert!(x.is_infinite(), "a merge clears only out of the box");
                merges += 1;
            } else if x.is_finite() {
                assert!(
                    x >= net.conflict_at[e],
                    "clear {x} before the conflict at {}",
                    net.conflict_at[e]
                );
                assert!(x < net.lanes[b.lane as usize].length);
                finite += 1;
            }
        }
    }
    assert!(finite > 0 && merges > 0, "finite {finite}, merges {merges}");
}
