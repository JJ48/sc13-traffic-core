//! A host's log: "step: refused, short exit lane's chain"
//! for 30 hours. Live, three heads stood at the line of a pass-through node for 32,117 to
//! 60,340 of the run's 61,010 reads, their chain of short exit lanes refused at every tick
//! (`grant_why` 5: `through_grant` found no grant):
//!
//! - chain A, `142 → 151 → 154 → 155 → J138`: links 151 (12.78 m), 154 (24.20 m) and 155
//!   (42.39 m) meet at two-leg nodes 148, 149, 150 and end at signal J138 (`rec` 19); ti 2041
//!   at 154/0 → 155/0 (60,340 reads), ti 4051 behind it at 142/0 → 151/0 (59,664);
//! - chain B, `305 → 234 → J199`: link 305 (33.27 m) to two-leg node 33, link 234 (23.53 m) to
//!   signal J199 (`rec` 69); ti 607 at 305/0 → 234/1 (32,117 reads), and J250 behind it.
//!
//! The cause. A road lane's length in the step is its link's less the junctions' boxes, so a
//! link of tens of metres can be a lane too short to stand in (or to change lanes in). Its
//! movement is then granted only with the movements beyond it, in one go, up to the first lane
//! the vehicle can stand in (CONTRACT 20.1, `Core::through_grant`). At a signal the lane plan
//! gives each lane of the approach its own turns, and at a
//! two-leg node every lane goes on in its own lane. A vehicle that came into the chain's lanes
//! in the lane whose turn at the signal is not its route's had no movement at the chain's end:
//! `through_grant` returned `None` at every tick (the head's "short exit lane's chain"), and
//!
//! - the lane change logic never ran for it: only a vehicle with no request may change lanes,
//!   and the head at its line asks at every tick;
//! - the 2-hop look-ahead before a short link (B3) sees the turn after the first short link
//!   only (straight on, every lane), not the signal's after two or three;
//! - CONTRACT 27.8's re-plan had nothing to leave out at the head's lane (one movement, the
//!   pass-through's) and gave up (`HEAD_GAVE_UP`): it kept the wait for good.
//!
//! The fix (flow pack only, `follow::chain_dead_want`): a vehicle whose lane leads into such a
//! dead chain (through lanes it cannot change lanes in, to a lane with no movement on its
//! route within the grant budget) changes toward the nearest lane of its road whose chain is
//! not dead, before its line or standing at it (asking for nothing while it changes); and no
//! other lane change (27.3's rounding, 27.12's look-ahead) takes it into a dead chain. No
//! grant, conflict, gap or room test is changed: `check_invariants` runs every tick.
//!
//! The bench: a row of junctions (two lanes each way; the left turn from the inner lane only,
//! the right from the kerb lane only, straight on from both, as a lane plan gives them) whose
//! two-leg nodes join the short links (every other leg closed) and whose last junction but one
//! is a signal with a third leg. Lane lengths are the step's (the link's less its boxes).
mod common;

use common::*;
use traffic_contract::*;
use traffic_core::rules::{Rules, SignalKind};
use traffic_core::state::Phase;
use traffic_core::{Config, Core};

const ON: u8 = 1;
const OFF: u8 = 2;

/// Where the trips go after the signal.
#[derive(Clone, Copy, Debug)]
enum Turn {
    /// The third leg on the left (from the inner lane only).
    Left,
    /// The third leg on the right (from the kerb lane only).
    Right,
    /// Straight on (both lanes).
    Straight,
}

struct City {
    net: Network,
    /// Buildings: the trips' origin, the left / right leg's, straight on's.
    origin: u32,
    side: u32,
    straight: u32,
}

/// A 176 m approach, then road lanes of `lanes_m` joined by two-leg nodes, a signal with its
/// third leg on the `turn` side (left: north of the row; right: south), and 176 m on.
fn city(lanes_m: &[f32], side: Turn) -> City {
    let mut xs = vec![0.0f32, 200.0];
    for l in lanes_m {
        xs.push(xs[xs.len() - 1] + 24.0 + l);
    }
    xs.push(xs[xs.len() - 1] + 200.0);
    let nx = xs.len();
    let sig = nx - 2;
    // The row of the trips: 0 with the leg to the north (left), 1 with it to the south.
    let row = match side {
        Turn::Right => 1,
        _ => 0,
    };
    let mut net = grid_at(&xs, &[0.0, 150.0], 2, &[(sig, row)], false).net;
    net.road_types.push(RoadType {
        id: RoadTypeId(1),
        lane_width_m: 3.5,
        first_lane_offset_m: 0.0,
        free_speed_m_s: None,
        vehicles: false,
    });
    let first = row * (nx - 1);
    let leg = 2 * (nx - 1) + sig;
    for (k, s) in net.segments.iter_mut().enumerate() {
        if !(first..first + nx - 1).contains(&k) && k != leg {
            s.road_type = RoadTypeId(1);
        }
    }
    for (k, l) in lanes_m.iter().enumerate() {
        let len = net.segments[first + 1 + k].length_m;
        assert!((len - l).abs() < 0.01, "lane {k}: {len} m");
    }
    // Buildings: segment `k`, a→b `2k`, b→a `2k + 1` (the leg: a south, b north).
    City {
        net,
        origin: (2 * first) as u32,
        side: (2 * leg + row) as u32,
        straight: (2 * (first + nx - 2)) as u32,
    }
}

#[derive(Debug, Default)]
struct Run {
    delivered: u32,
    /// The longest a vehicle stood with its request refused by the chain beyond a short exit
    /// lane (`grant_refusal` 5) without a break, s.
    short_exit_s: f32,
    /// Vehicle-seconds with that refusal.
    short_exit_vs: u32,
    /// The longest stand of any vehicle, s.
    stood_s: f32,
    /// Still on the road at the end.
    left_over: u32,
}

/// `n` trips from the approach's kerb, `every_s` apart, alternating over `turns`, for `secs`
/// one-second ticks.
fn run(flow: u8, lanes_m: &[f32], side: Turn, turns: &[Turn], n: u32, secs: u32) -> Run {
    let c = city(lanes_m, side);
    let mut cfg = Config {
        tick_s: 1.0,
        threads: 1,
        max_vehicles: 256,
        ..Config::default()
    };
    cfg.net.lane_use.head_goes = true;
    let mut core = Core::new(cfg, Rules::lane3(SignalKind::Actuated));
    core.p.flow_pack = flow;
    core.rebuild(&c.net);
    assert_eq!(core.flow_on(), flow == ON);
    for g in 0..c.net.seat_groups.len() as u32 {
        core.set_free_seats(SimTime(0), g, 100).unwrap();
    }
    for q in 0..n {
        let dest = match turns[q as usize % turns.len()] {
            Turn::Straight => c.straight,
            _ => c.side,
        };
        let at = SimTime(u64::from(q) * 15_000_000);
        core.add_trip(at, &trip(q, c.origin, &[dest], 10.0))
            .unwrap();
    }
    let mut out = Run::default();
    let mut refused_s = vec![0.0f32; n as usize];
    for t in 0..secs {
        core.step(SimDuration::from_secs_f64(1.0), &mut AcceptAll);
        for e in core.output().events {
            if let Event::Delivered { .. } = e.event {
                out.delivered += 1;
            }
        }
        remove_ended(&mut core);
        if let Err(e) = core.check_invariants() {
            panic!("t {t}: {e}");
        }
        for (i, v) in core.veh.iter().enumerate() {
            if v.phase != Phase::Driving {
                continue;
            }
            let q = v.trip.trip.0 as usize;
            out.stood_s = out.stood_s.max(v.stand_s);
            if core.grant_refusal(i) == Some(5) {
                refused_s[q] += 1.0;
                out.short_exit_vs += 1;
                out.short_exit_s = out.short_exit_s.max(refused_s[q]);
            } else {
                refused_s[q] = 0.0;
            }
        }
    }
    out.left_over = core
        .veh
        .iter()
        .filter(|v| v.phase == Phase::Driving)
        .count() as u32;
    out
}

/// Chain A (Twain 151 → 154 → 155 → J138) as the step sees it: a lane too short to stand in,
/// one it stands in but cannot change lanes in (ti 2041's, 154/0), one too short to stand in,
/// then the signal; half the trips turn left there (the inner lane's turn).
const CHAIN_A: [f32; 3] = [3.0, 8.5, 5.0];
/// The same with the middle lane long enough to change lanes in, and all three short.
const CHAIN_A_LONG_MID: [f32; 3] = [3.0, 16.0, 5.0];
const CHAIN_A_SHORT: [f32; 3] = [0.5, 4.0, 5.0];
/// Chain B (Twain 305 → 234 → J199): a lane it stands in (ti 607's, 305/0), one too short to
/// stand in, then the signal.
const CHAIN_B: [f32; 2] = [25.0, 5.0];

const N: u32 = 40;
const SECS: u32 = 3600;
/// Nothing but the chain holds a vehicle long here (one signal, 40 trips 15 s apart).
const STAND_MAX_S: f32 = 300.0;

/// Every case is run and printed first, then checked: every trip delivered, none left on the
/// road, and no head stood long for the chain.
fn check_fixed(cases: &[(&str, Run)]) {
    for (name, r) in cases {
        println!("{name}, flow pack on: {r:?}");
    }
    for (name, r) in cases {
        assert_eq!(r.delivered, N, "{name}: every trip delivered: {r:?}");
        assert_eq!(r.left_over, 0, "{name}: {r:?}");
        assert!(
            r.short_exit_s < STAND_MAX_S && r.stood_s < STAND_MAX_S,
            "{name}: no head stands for the chain: {r:?}"
        );
    }
}

#[test]
fn chain_a_heads_change_lanes_before_a_dead_chain() {
    let cases = [
        ("chain A", &CHAIN_A),
        ("chain A, middle lane 16 m", &CHAIN_A_LONG_MID),
        ("chain A, all short", &CHAIN_A_SHORT),
    ]
    .map(|(name, lanes)| {
        let turns = [Turn::Left, Turn::Straight];
        (name, run(ON, lanes, Turn::Left, &turns, N, SECS))
    });
    check_fixed(&cases);
}

#[test]
fn chain_b_heads_change_lanes_before_a_dead_chain() {
    let cases = [
        ("chain B, left", Turn::Left, [Turn::Left, Turn::Straight]),
        ("chain B, right", Turn::Right, [Turn::Right, Turn::Straight]),
    ]
    .map(|(name, side, turns)| (name, run(ON, &CHAIN_B, side, &turns, N, SECS)));
    check_fixed(&cases);
}

#[test]
fn with_the_flow_pack_off_the_chain_is_as_before() {
    // Classic, bit for bit: the head in the wrong lane still asks for its dead chain for good
    // and the vehicles behind it with it (the stand the flow pack's fix takes away).
    let r = run(
        OFF,
        &CHAIN_A,
        Turn::Left,
        &[Turn::Left, Turn::Straight],
        N,
        SECS,
    );
    println!("chain A, flow pack off: {r:?}");
    assert!(r.delivered < N, "{r:?}");
    assert!(r.short_exit_s > 3000.0, "{r:?}");
}
