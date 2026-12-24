//! Flow pack: a plain two-leg seam that goes straight on is no bend. The game's connectors there
//! are a few centimetres long, and the bend read from their rounding capped the road at the
//! 0.5 m/s floor. A real corner keeps its cap, and a turn right after a seam is still seen.

// The test's own geometry, not the step's (CONTRACT 18.23 is the step's platform math).
#![allow(clippy::disallowed_methods)]

use traffic_contract::{embedded::*, *};
use traffic_core::rules::Rules;
use traffic_core::state::Phase;
use traffic_core::{Config, Core};

use Direction::{AToB, BToA};

/// A straight road from `p0` to `p3`, three lanes each way, whole length.
struct Road {
    id: u32,
    a: u32,
    b: u32,
    p0: [f32; 2],
    p3: [f32; 2],
}

/// One way over a junction: from `(road, direction)` to `(road, direction)`, lane by lane; the
/// connectors' curves, or the lane ends' own.
type Way<'a> = (
    u32,
    (u32, Direction),
    (u32, Direction),
    Option<&'a [[[f32; 2]; 4]; 3]>,
);

fn v(p: [f32; 2]) -> Vec3 {
    Vec3 {
        x: p[0],
        y: p[1],
        z: 0.0,
    }
}

/// Lane `k` of `r` in direction `d`: where it starts or ends, and its heading.
fn lane_pt(r: &Road, d: Direction, k: u8, end: bool) -> ([f32; 2], [f32; 2]) {
    let (mut dx, mut dy) = (r.p3[0] - r.p0[0], r.p3[1] - r.p0[1]);
    let l = (dx * dx + dy * dy).sqrt();
    if d == BToA {
        (dx, dy) = (-dx, -dy);
    }
    let h = [dx / l, dy / l];
    let c = if (d == AToB) == end { r.p3 } else { r.p0 };
    let off = 6.0 + 7.0 * (f32::from(k) + 0.5);
    ([c[0] + h[1] * off, c[1] - h[0] * off], h)
}

fn network(roads: &[Road], ways: &[Way]) -> Network {
    let mut net = Network {
        road_types: vec![RoadType {
            id: RoadTypeId(1),
            lane_width_m: 7.0,
            first_lane_offset_m: 6.0,
            free_speed_m_s: None,
            vehicles: true,
        }],
        ..Default::default()
    };
    for r in roads {
        let m = (r.p3[0] - r.p0[0]).hypot(r.p3[1] - r.p0[1]);
        let at = |t: f32| {
            v([
                r.p0[0] + (r.p3[0] - r.p0[0]) * t,
                r.p0[1] + (r.p3[1] - r.p0[1]) * t,
            ])
        };
        let lanes = |a: f32, b: f32| {
            (0..3)
                .map(|lane| LaneSpec {
                    lane,
                    start_param: a,
                    stop_param: b,
                })
                .collect()
        };
        let mut arc = [0.0f32; 11];
        for (q, x) in arc.iter_mut().enumerate() {
            *x = m * q as f32 / 10.0;
        }
        net.segments.push(Segment {
            id: SegmentId(r.id),
            junction_a: JunctionId(r.a),
            junction_b: JunctionId(r.b),
            curve: Curve {
                points: [at(0.0), at(1.0 / 3.0), at(2.0 / 3.0), at(1.0)],
            },
            length_m: m,
            arc_length_at_param: arc,
            road_type: RoadTypeId(1),
            lanes_a_to_b: lanes(0.0, 1.0),
            lanes_b_to_a: lanes(1.0, 0.0),
        });
    }
    let road = |id: u32| roads.iter().find(|r| r.id == id).expect("road");
    let mut ids: Vec<u32> = roads.iter().flat_map(|r| [r.a, r.b]).collect();
    ids.sort_unstable();
    ids.dedup();
    for id in ids {
        let legs: Vec<Leg> = roads
            .iter()
            .flat_map(|r| [(r, r.a, SegmentEnd::A), (r, r.b, SegmentEnd::B)])
            .filter(|x| x.1 == id)
            .map(|(r, _, end)| Leg {
                segment: SegmentId(r.id),
                end,
                heading_deg: 0.0,
            })
            .collect();
        let mut turns = Vec::new();
        for &(_, (f, fd), (t, td), own) in ways.iter().filter(|w| w.0 == id) {
            for k in 0..3u8 {
                let (p0, h0) = lane_pt(road(f), fd, k, true);
                let (p3, h3) = lane_pt(road(t), td, k, false);
                let d = (p3[0] - p0[0]).hypot(p3[1] - p0[1]) * 0.4;
                let curve = own.map_or(
                    [
                        p0,
                        [p0[0] + h0[0] * d, p0[1] + h0[1] * d],
                        [p3[0] - h3[0] * d, p3[1] - h3[1] * d],
                        p3,
                    ],
                    |c| c[usize::from(k)],
                );
                turns.push(Turn {
                    from_segment: SegmentId(f),
                    from_direction: fd,
                    from_lane: k,
                    to_segment: SegmentId(t),
                    to_direction: td,
                    to_lane: k,
                    curve: Curve {
                        points: curve.map(v),
                    },
                    length_m: (2.6 * d).max(0.047),
                });
            }
        }
        net.junctions.push(Junction {
            id: JunctionId(id),
            position: v([0.0, 0.0]),
            legs,
            approaches: Vec::new(),
            signal: None,
            turns,
        });
    }
    net
}

/// The highway node of the live city whose connectors are 5 to 14 cm long, as the game gives
/// them: the road before it, the interchange's link after it, and the six ways straight on.
fn highway() -> Network {
    const IN: u32 = 85;
    const OUT: u32 = 157;
    let there = [
        [
            [1658.085, -115.155],
            [1658.09, -115.14],
            [1658.065, -115.215],
            [1658.07, -115.2],
        ],
        [
            [1664.754, -117.282],
            [1664.762, -117.256],
            [1664.72, -117.386],
            [1664.729, -117.36],
        ],
        [
            [1671.423, -119.409],
            [1671.435, -119.372],
            [1671.375, -119.557],
            [1671.387, -119.52],
        ],
    ];
    let back = [
        [
            [1639.998, -109.338],
            [1639.993, -109.353],
            [1639.988, -109.368],
            [1639.983, -109.383],
        ],
        [
            [1633.339, -107.178],
            [1633.331, -107.204],
            [1633.322, -107.23],
            [1633.314, -107.256],
        ],
        [
            [1626.681, -105.018],
            [1626.669, -105.055],
            [1626.657, -105.092],
            [1626.645, -105.129],
        ],
    ];
    network(
        &[
            Road {
                id: IN,
                a: 341,
                b: 91,
                p0: [1629.92, -172.26],
                p3: [1649.034, -112.269],
            },
            Road {
                id: OUT,
                a: 160,
                b: 91,
                p0: [1688.53, 9.485],
                p3: [1649.034, -112.269],
            },
        ],
        &[
            (91, (IN, AToB), (OUT, BToA), Some(&there)),
            (91, (OUT, AToB), (IN, BToA), Some(&back)),
        ],
    )
}

/// `63 m`, a seam, then a road of `after` m; `corner` degrees between the two; with `turn`, a
/// square turn to a third road at its end.
fn strip(after: f32, corner: f32, turn: bool) -> Network {
    let (s, c) = corner.to_radians().sin_cos();
    let e = [63.0 + c * after, s * after];
    let mut roads = vec![
        Road {
            id: 1,
            a: 1,
            b: 2,
            p0: [0.0, 0.0],
            p3: [63.0, 0.0],
        },
        Road {
            id: 2,
            a: 2,
            b: 3,
            p0: [63.0, 0.0],
            p3: e,
        },
    ];
    let mut ways: Vec<Way> = vec![(2, (1, AToB), (2, AToB), None)];
    if turn {
        roads.push(Road {
            id: 3,
            a: 3,
            b: 4,
            p0: e,
            p3: [e[0], e[1] - 150.0],
        });
        ways.push((3, (2, AToB), (3, AToB), None));
    }
    network(&roads, &ways)
}

fn core(net: &Network, flow_pack: u8, lateral: f32) -> Core {
    let mut cfg = Config::host_default(1, 64, 1);
    cfg.net.lateral_accel = lateral;
    let mut c = Core::new(cfg, Rules::host_default());
    c.p.flow_pack = flow_pack;
    c.p.s_queue = 2.0;
    c.p.own_plan_budget = 64;
    c.set_own_routes(12);
    c.set_hold_arrivals(true);
    let mut l = LaneLengths::default();
    for (q, j) in net.junctions.iter().enumerate() {
        for (k, t) in j.turns.iter().enumerate() {
            l.turns.push(TurnLength {
                junction: q as u32,
                turn: k as u32,
                length_m: t.length_m,
            });
        }
    }
    c.build_embedded(net, &l);
    c.take_over(c.clock(), &[]);
    c
}

/// The caps of the ways over junction `id`: `(a seam, its cap)`.
fn caps(c: &Core, id: u32) -> Vec<(bool, f32)> {
    let n = &c.net;
    (n.movements.iter().zip(&n.mov_seam))
        .filter(|(m, _)| n.junction_ids[m.junction as usize] == id)
        .map(|(m, &s)| (s, n.lanes[m.lane as usize].v_cap))
        .collect()
}

/// The speeds of one free car, tick by tick, from 5 m into the first road at `v0`, with the
/// lane it is in; it is bound for the end of road index `to`.
fn drive(c: &mut Core, v0: f32, to: (u32, Direction)) -> Vec<(u32, f32, f32)> {
    c.begin_frame(&[], &[]);
    c.put(&VehicleImport {
        key: VehicleKey { slot: 1, stamp: 1 },
        trip: TripId(1),
        vehicle: VehicleType {
            id: VehicleTypeId(12),
            length_m: 5.78,
            front_m: 3.96,
            acceleration_m_s2: 0.07,
            braking_m_s2: 0.36,
            top_speed_m_s: 5.0,
        },
        place: Place::Road {
            segment: 0,
            direction: AToB,
            lane: 1,
            offset_m: 7.0,
        },
        speed_m_s: v0,
        route: Route {
            len: 0,
            stop: Some(Stop {
                segment: to.0,
                direction: to.1,
                offset_m: 90.0,
                road_types: u64::MAX,
                reach_before_m: 4.0,
                either_direction: false,
            }),
            ..Default::default()
        },
        entering: false,
    })
    .expect("put");
    let mut out = Vec::new();
    for t in 0..60 {
        if t > 0 {
            c.begin_frame(&[], &[]);
        }
        c.advance(SimDuration(2_000_000));
        c.check_invariants().expect("invariants");
        let u = &c.veh[0];
        if u.phase != Phase::Driving {
            break;
        }
        out.push((u.lane, u.s, u.v));
    }
    out
}

#[test]
fn a_centimetre_seam_has_no_speed_cap() {
    let c = core(&highway(), 1, 0.15);
    let got = caps(&c, 91);
    assert_eq!(got.len(), 6);
    assert!(
        got.iter().all(|&(s, cap)| s && cap == f32::INFINITY),
        "{got:?}"
    );
    // The bend its points give is the floor: that is what the road was capped at. Without the
    // flow pack every cap is as it was.
    let old = caps(&core(&highway(), 2, 0.15), 91);
    assert!(old.iter().filter(|x| x.1 <= 1.0).count() >= 3, "{old:?}");
    // Also where the host's own turn speed is above the flow pack's.
    let hot = caps(&core(&highway(), 1, 3.0), 91);
    assert!(hot.iter().all(|x| x.1 == f32::INFINITY), "{hot:?}");
}

#[test]
fn a_free_car_keeps_its_speed_over_a_seam() {
    let mut c = core(&highway(), 1, 0.15);
    let rows = drive(&mut c, 5.0, (1, BToA));
    let node = |l: u32| c.net.lanes[l as usize].node;
    let end = rows
        .iter()
        .position(|r| node(r.0) == 3)
        .expect("never over the seam");
    // From 18 m before the seam (put on the road at speed, it first asks for its way on).
    let from = rows.iter().position(|r| r.1 > 45.0).expect("on its way");
    let slowest = (rows[from..end + 5].iter())
        .map(|r| r.2)
        .fold(f32::INFINITY, f32::min);
    let top = rows.iter().map(|r| r.2).fold(0.0, f32::max);
    assert!(
        top > 4.5 && slowest >= 0.98 * top,
        "{slowest} m/s: {rows:?}"
    );
}

/// A square turn 10 m after a seam: braked for from before the seam, and taken at the speed of the
/// same road drawn in one piece.
#[test]
fn a_bend_right_after_a_seam_is_still_braked_for() {
    // The speed and the cap on each tick in the turn, and every speed.
    let run = |net: &Network, to: u32| {
        let mut c = core(net, 1, 0.15);
        let rows = drive(&mut c, 5.0, (to, AToB));
        let boxes: Vec<_> = (rows.iter())
            .map(|r| (r.2, c.net.lanes[r.0 as usize].v_cap))
            .filter(|x| x.1.is_finite())
            .collect();
        (boxes, rows)
    };
    let seam = strip(10.0, 0.0, true);
    assert_eq!(caps(&core(&seam, 1, 0.15), 2)[1], (true, f32::INFINITY));
    let (boxes, rows) = run(&seam, 2);
    let (cap, first) = (boxes[0].1, boxes[0].0);
    assert!(cap < 2.0 && boxes.len() > 3, "nothing to show: {boxes:?}");
    // It comes in within one tick's braking of the cap, and holds the cap from there.
    assert!(first <= cap + 0.36 * 2.0, "{boxes:?}");
    assert!(boxes[1..].iter().all(|x| x.0 <= cap + 1e-3), "{boxes:?}");
    assert!(
        rows.windows(2)
            .all(|w| w[1].2 >= w[0].2 - 2.0 * 0.36 - 1e-3),
        "harder than its own braking: {rows:?}"
    );
    let e = [73.0, 0.0];
    let one = network(
        &[
            Road {
                id: 1,
                a: 1,
                b: 3,
                p0: [0.0, 0.0],
                p3: e,
            },
            Road {
                id: 3,
                a: 3,
                b: 4,
                p0: e,
                p3: [73.0, -150.0],
            },
        ],
        &[(3, (1, AToB), (3, AToB), None)],
    );
    let whole = run(&one, 1).0;
    assert!(
        first <= whole[0].0 + 0.25,
        "{first}, in one piece {whole:?}"
    );
}

#[test]
fn a_corner_between_two_roads_keeps_its_cap() {
    let (on, off) = (
        caps(&core(&strip(100.0, 45.0, false), 1, 3.0), 2),
        caps(&core(&strip(100.0, 45.0, false), 2, 3.0), 2),
    );
    assert!(on.iter().all(|x| x.0 && x.1.is_finite()), "{on:?}");
    assert_eq!(on, off);
    // Under 30 degrees the road goes on.
    let bent = caps(&core(&strip(100.0, 25.0, false), 1, 0.15), 2);
    assert!(bent.iter().all(|x| x.1 == f32::INFINITY), "{bent:?}");
}
