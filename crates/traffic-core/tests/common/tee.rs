//! A signalled T-junction in right-hand traffic: an avenue west to east with three lanes each
//! way (signal group 0) and a side road of two lanes each way from the south (the stem, group
//! 1). The eastbound lanes lie on the stem's side: its left turn crosses them. The westbound
//! ones lie beyond: its left turn ends in one of them and never meets the others.
//!
//! With a `link` the avenue goes on east of the signal over a road of that length to a second
//! junction, where a right turn south leaves it from the kerb lane only, to a town that the
//! avenue reaches too, the long way round.
#![allow(dead_code)]

use traffic_contract::{embedded::*, *};

use Direction::{AToB, BToA};

/// The avenue west of the signal (a to b: eastbound), east of it, and the stem (a to b: to the
/// signal).
pub const WEST: u32 = 1;
pub const EAST: u32 = 2;
pub const STEM: u32 = 3;
/// With a `link` ([`EAST`] is the link): the avenue beyond it, the road south at its end (b to
/// a: southbound), the way back from the avenue's end, and the town's road both lead to.
pub const BEYOND: u32 = 4;
pub const SOUTH: u32 = 5;
pub const BACK: u32 = 6;
pub const TOWN: u32 = 7;

/// Junction ids: the signal, the link's end.
pub const TEE: u32 = 1;
pub const CORNER: u32 = 2;

#[derive(Clone, Copy, Debug, Default)]
pub struct Shape {
    /// The stem's kerb lane turns left too, into the second westbound lane.
    pub dual_left: bool,
    /// The length of the avenue's piece between the signal and the corner; `None`: no corner.
    pub link: Option<f32>,
    /// The corner has a signal too (the avenue group 0, the road south group 1).
    pub corner_signal: bool,
}

/// `(lanes, lane width, first lane offset)`: the avenue, the side roads.
const AVENUE: (u8, f32, f32) = (3, 4.5, 6.0);
const SIDE: (u8, f32, f32) = (2, 4.4, 0.0);

struct Road {
    id: u32,
    ends: [u32; 2],
    at: [[f32; 2]; 2],
    /// Metres of the road inside the junction at each end.
    cut: [f32; 2],
    ty: usize,
}

impl Road {
    fn shape(&self) -> (u8, f32, f32) {
        [AVENUE, SIDE][self.ty]
    }
    fn len(&self) -> f32 {
        let [a, b] = self.at;
        length(b[0] - a[0], b[1] - a[1])
    }
    /// The curve parameters where the lanes start and end, a to b.
    fn span(&self) -> (f32, f32) {
        (self.cut[0] / self.len(), 1.0 - self.cut[1] / self.len())
    }
    fn at(&self, t: f32) -> Vec3 {
        let [a, b] = self.at;
        v3(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)
    }
    /// The centre of lane `k` where it starts or ends, and its heading.
    fn lane(&self, d: Direction, k: u8, end: bool) -> (Vec3, [f32; 2]) {
        let (s, e) = self.span();
        let c = self.at(if (d == AToB) == end { e } else { s });
        let sign = if d == AToB { 1.0 } else { -1.0 };
        let [a, b] = self.at;
        let h = [
            sign * (b[0] - a[0]) / self.len(),
            sign * (b[1] - a[1]) / self.len(),
        ];
        let (_, w, o) = self.shape();
        let off = o + w * (f32::from(k) + 0.5);
        (v3(c.x + h[1] * off, c.y - h[0] * off), h)
    }
}

fn length(x: f32, y: f32) -> f32 {
    (x * x + y * y).sqrt()
}

fn v3(x: f32, y: f32) -> Vec3 {
    Vec3 { x, y, z: 0.0 }
}

fn roads(s: Shape) -> Vec<Road> {
    let road = |id, ends, at, cut, ty| Road {
        id,
        ends,
        at,
        cut,
        ty,
    };
    let x = s.link.unwrap_or(0.0) + 24.0;
    let mut v = vec![
        road(WEST, [10, TEE], [[-300.0, 0.0], [0.0, 0.0]], [0.0, 12.0], 0),
        road(STEM, [30, TEE], [[0.0, -250.0], [0.0, 0.0]], [0.0, 22.0], 1),
    ];
    if s.link.is_some() {
        v.push(road(
            EAST,
            [TEE, CORNER],
            [[0.0, 0.0], [x, 0.0]],
            [12.0; 2],
            0,
        ));
        v.push(road(
            BEYOND,
            [CORNER, 20],
            [[x, 0.0], [x + 300.0, 0.0]],
            [12.0, 22.0],
            0,
        ));
        v.push(road(
            SOUTH,
            [40, CORNER],
            [[x, -250.0], [x, 0.0]],
            [22.0; 2],
            1,
        ));
        v.push(road(
            BACK,
            [20, 40],
            [[x + 300.0, 0.0], [x, -250.0]],
            [22.0; 2],
            1,
        ));
        v.push(road(
            TOWN,
            [40, 50],
            [[x, -250.0], [x, -500.0]],
            [22.0, 0.0],
            1,
        ));
    } else {
        v.push(road(
            EAST,
            [TEE, 20],
            [[0.0, 0.0], [300.0, 0.0]],
            [12.0, 0.0],
            0,
        ));
    }
    v
}

type Move = (u32, Direction, u8, u32, Direction, u8);

fn moves(s: Shape) -> Vec<(u32, Move)> {
    let mut v = Vec::new();
    for k in 0..3 {
        v.push((TEE, (WEST, AToB, k, EAST, AToB, k)));
        v.push((TEE, (EAST, BToA, k, WEST, BToA, k)));
    }
    v.push((TEE, (WEST, AToB, 2, STEM, BToA, 1)));
    v.push((TEE, (EAST, BToA, 0, STEM, BToA, 0)));
    v.push((TEE, (STEM, AToB, 0, WEST, BToA, 0)));
    v.push((TEE, (STEM, AToB, 1, EAST, AToB, 2)));
    if s.dual_left {
        v.push((TEE, (STEM, AToB, 1, WEST, BToA, 1)));
    }
    if s.link.is_some() {
        for k in 0..3 {
            v.push((CORNER, (EAST, AToB, k, BEYOND, AToB, k)));
            v.push((CORNER, (BEYOND, BToA, k, EAST, BToA, k)));
        }
        v.push((CORNER, (EAST, AToB, 2, SOUTH, BToA, 1)));
        v.push((CORNER, (SOUTH, AToB, 1, BEYOND, AToB, 2)));
        for (k, to) in [(0, 0), (1, 0), (2, 1)] {
            v.push((20, (BEYOND, AToB, k, BACK, AToB, to)));
        }
        for k in 0..2 {
            v.push((40, (SOUTH, BToA, k, TOWN, AToB, k)));
            v.push((40, (BACK, AToB, k, TOWN, AToB, k)));
        }
    }
    v
}

/// The network index of road `id`.
pub fn ix(s: Shape, id: u32) -> u32 {
    roads(s).iter().position(|r| r.id == id).expect("road") as u32
}

/// The core's node of road `id` in direction `d`.
pub fn node(s: Shape, id: u32, d: Direction) -> u32 {
    ix(s, id) * 2 + u32::from(d == BToA)
}

pub fn network(s: Shape) -> Network {
    let roads = roads(s);
    let road = |id: u32| roads.iter().find(|r| r.id == id).expect("road");
    let mut net = Network {
        road_types: [AVENUE, SIDE]
            .iter()
            .enumerate()
            .map(|(k, &(_, w, o))| RoadType {
                id: RoadTypeId(k as u32),
                lane_width_m: w,
                first_lane_offset_m: o,
                free_speed_m_s: None,
                vehicles: true,
            })
            .collect(),
        ..Default::default()
    };
    for r in &roads {
        let (a, b) = r.span();
        let lanes = |from: f32, to: f32| {
            (0..r.shape().0)
                .map(|lane| LaneSpec {
                    lane,
                    start_param: from,
                    stop_param: to,
                })
                .collect()
        };
        let mut arc = [0.0f32; 11];
        for (q, x) in arc.iter_mut().enumerate() {
            *x = r.len() * q as f32 / 10.0;
        }
        net.segments.push(Segment {
            id: SegmentId(r.id),
            junction_a: JunctionId(r.ends[0]),
            junction_b: JunctionId(r.ends[1]),
            curve: Curve {
                points: [r.at(0.0), r.at(1.0 / 3.0), r.at(2.0 / 3.0), r.at(1.0)],
            },
            length_m: r.len(),
            arc_length_at_param: arc,
            road_type: RoadTypeId(r.ty as u32),
            lanes_a_to_b: lanes(a, b),
            lanes_b_to_a: lanes(b, a),
        });
    }
    let mut ids: Vec<u32> = roads.iter().flat_map(|r| r.ends).collect();
    ids.sort_unstable();
    ids.dedup();
    for id in ids {
        let legs: Vec<(&Road, SegmentEnd)> = roads
            .iter()
            .filter_map(|r| match r.ends {
                [a, _] if a == id => Some((r, SegmentEnd::A)),
                [_, b] if b == id => Some((r, SegmentEnd::B)),
                _ => None,
            })
            .collect();
        let turns = moves(s)
            .into_iter()
            .filter(|m| m.0 == id)
            .map(|(_, (f, fd, fl, t, td, tl))| {
                let (p0, h0) = road(f).lane(fd, fl, true);
                let (p3, h1) = road(t).lane(td, tl, false);
                let c = 0.4 * length(p3.x - p0.x, p3.y - p0.y);
                Turn {
                    from_segment: SegmentId(f),
                    from_direction: fd,
                    from_lane: fl,
                    to_segment: SegmentId(t),
                    to_direction: td,
                    to_lane: tl,
                    curve: Curve {
                        points: [
                            p0,
                            v3(p0.x + h0[0] * c, p0.y + h0[1] * c),
                            v3(p3.x - h1[0] * c, p3.y - h1[1] * c),
                            p3,
                        ],
                    },
                    length_m: 2.5 * c,
                }
            })
            .collect();
        let sig = id == TEE || id == CORNER && s.corner_signal;
        net.junctions.push(Junction {
            id: JunctionId(id),
            position: legs[0]
                .0
                .at(if legs[0].1 == SegmentEnd::A { 0.0 } else { 1.0 }),
            legs: legs
                .iter()
                .map(|&(r, end)| Leg {
                    segment: SegmentId(r.id),
                    end,
                    heading_deg: 0.0,
                })
                .collect(),
            approaches: legs
                .iter()
                .map(|&(r, end)| Approach {
                    segment: SegmentId(r.id),
                    end,
                    control: if sig {
                        Control::Signal
                    } else {
                        Control::Uncontrolled
                    },
                    signal_group: sig.then_some(r.ty as u8),
                })
                .collect(),
            signal: sig.then_some([SignalTimingHint::default(); 2]),
            turns,
        });
    }
    net
}

/// The network indices of the signalled junctions.
pub fn signals(net: &Network) -> Vec<u32> {
    (0..net.junctions.len() as u32)
        .filter(|&j| net.junctions[j as usize].signal.is_some())
        .collect()
}

/// A car (or a longer vehicle) at `from` = (road, direction, lane, metres), bound for `to`.
pub fn vehicle(
    s: Shape,
    id: u32,
    length_m: f32,
    from: (u32, Direction, u8, f32),
    to: (u32, Direction, f32),
) -> VehicleImport {
    VehicleImport {
        key: VehicleKey { slot: id, stamp: 1 },
        trip: TripId(id),
        vehicle: VehicleType {
            id: VehicleTypeId(12),
            length_m,
            front_m: 0.68 * length_m,
            acceleration_m_s2: 0.07,
            braking_m_s2: 0.36,
            top_speed_m_s: 5.0,
        },
        place: Place::Road {
            segment: ix(s, from.0),
            direction: from.1,
            lane: from.2,
            offset_m: from.3,
        },
        speed_m_s: 3.0,
        route: Route {
            len: 0,
            stop: Some(Stop {
                segment: ix(s, to.0),
                direction: to.1,
                offset_m: to.2,
                road_types: u64::MAX,
                reach_before_m: 4.0,
                either_direction: false,
            }),
            ..Default::default()
        },
        entering: false,
    }
}
