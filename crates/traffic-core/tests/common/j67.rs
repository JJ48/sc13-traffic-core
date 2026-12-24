//! Junction 67 (node 240) of the live v1.0 city, from its own numbers: the side road
//! `762 -> n180 -> 181 -> n178 -> 180 -> n240` (type 149, two lanes each way; n180 and n178 are
//! plain two-leg seams, their straight-on connectors 1 to 2 mm long), the avenue `257` / `258`
//! (type 56, three lanes each way, signal group 0) and the streetcar depot track
//! `261 -> 260 -> 259 -> 178` to the dead end n244 (type 53, one lane each way), which shares
//! group 1 with the side road. Coordinates, lengths, stop-line parameters and connector lengths
//! are the live network's; the two roads beyond the avenue's ends only take its traffic away.
#![allow(dead_code)]

use traffic_contract::{embedded::*, *};
use traffic_core::rules::lane_use::LanePlan;

use Direction::{AToB, BToA};

/// Segment ids.
pub const SIDE: [u32; 3] = [762, 181, 180];
pub const EAST: u32 = 257;
pub const WEST: u32 = 258;
pub const TRACK: [u32; 4] = [261, 260, 259, 178];
/// Beyond the avenue's ends (node 176, node 179).
pub const EAST_OUT: u32 = 279;
pub const WEST_OUT: u32 = 179;
/// The signalled junction.
pub const J67: u32 = 240;

/// Road types: the side road's, the avenue's, the streetcar track's (indices 0, 1, 2).
pub const TYPES: [u32; 3] = [149, 56, 53];
pub const TRACK_BIT: u64 = 1 << 2;

struct Seg {
    id: u32,
    a: u32,
    b: u32,
    len: f32,
    ty: u32,
    p0: [f32; 2],
    p3: [f32; 2],
    /// `(start_param, stop_param)` a to b, b to a.
    ab: (f32, f32),
    ba: (f32, f32),
}

const FULL: (f32, f32) = (0.0, 1.0);
const FULL_BACK: (f32, f32) = (1.0, 0.0);

#[rustfmt::skip]
const SEGS: [Seg; 11] = [
    Seg { id: 762, a: 180, b: 667, len: 152.214, ty: 149, p0: [1355.233, -918.702], p3: [1261.549, -798.733], ab: FULL, ba: FULL_BACK },
    Seg { id: 181, a: 178, b: 180, len: 79.678, ty: 149, p0: [1404.265, -981.49], p3: [1355.233, -918.702], ab: FULL, ba: FULL_BACK },
    Seg { id: 180, a: 240, b: 178, len: 40.966, ty: 149, p0: [1429.42, -1013.704], p3: [1404.265, -981.49], ab: (0.584585, 1.0), ba: (1.0, 0.584509) },
    Seg { id: 257, a: 176, b: 240, len: 69.179, ty: 56, p0: [1483.174, -970.174], p3: [1429.42, -1013.704], ab: (0.174551, 0.830583), ba: (0.835839, 0.173169) },
    Seg { id: 258, a: 179, b: 240, len: 57.247, ty: 56, p0: [1383.81, -1048.279], p3: [1429.42, -1013.704], ab: (0.0, 0.781123), ba: (0.784272, 0.0) },
    Seg { id: 261, a: 243, b: 240, len: 29.424, ty: 53, p0: [1446.713, -1037.448], p3: [1429.42, -1013.704], ab: (0.0, 0.263151), ba: (0.263151, 0.0) },
    Seg { id: 260, a: 242, b: 243, len: 55.0, ty: 53, p0: [1479.093, -1081.906], p3: [1446.713, -1037.448], ab: FULL, ba: FULL_BACK },
    Seg { id: 259, a: 241, b: 242, len: 24.096, ty: 53, p0: [1475.21, -1102.053], p3: [1479.093, -1081.906], ab: FULL, ba: FULL_BACK },
    Seg { id: 178, a: 244, b: 241, len: 90.0, ty: 53, p0: [1402.46, -1155.039], p3: [1475.21, -1102.053], ab: FULL, ba: FULL_BACK },
    Seg { id: 279, a: 900, b: 176, len: 150.0, ty: 56, p0: [1599.8, -875.8], p3: [1483.174, -970.174], ab: (0.0, 1.0), ba: (1.0, 0.0) },
    Seg { id: 179, a: 901, b: 179, len: 150.0, ty: 56, p0: [1264.3, -1138.9], p3: [1383.81, -1048.279], ab: (0.0, 1.0), ba: (1.0, 0.0) },
];

/// The connectors of n240 (from segment, direction, lane, to segment, direction, lane, m).
#[rustfmt::skip]
const N240: &[(u32, Direction, u8, u32, Direction, u8, f32)] = &[
    (257, AToB, 0, 257, BToA, 0, 20.063), (257, AToB, 1, 257, BToA, 1, 31.006), (257, AToB, 2, 257, BToA, 2, 41.95),
    (257, AToB, 0, 258, BToA, 0, 23.969), (257, AToB, 1, 258, BToA, 1, 23.964), (257, AToB, 2, 258, BToA, 2, 23.959),
    (257, AToB, 0, 261, BToA, 0, 37.496), (257, AToB, 1, 261, BToA, 0, 42.052), (257, AToB, 2, 261, BToA, 0, 46.682),
    (257, AToB, 0, 180, AToB, 0, 19.919), (257, AToB, 1, 180, AToB, 0, 15.981), (257, AToB, 1, 180, AToB, 1, 13.417),
    (257, AToB, 2, 180, AToB, 1, 9.261),
    (258, AToB, 0, 257, BToA, 0, 23.985), (258, AToB, 1, 257, BToA, 1, 23.99), (258, AToB, 2, 257, BToA, 2, 23.994),
    (258, AToB, 0, 258, BToA, 0, 20.06), (258, AToB, 1, 258, BToA, 1, 31.002), (258, AToB, 2, 258, BToA, 2, 41.944),
    (258, AToB, 0, 261, BToA, 0, 21.372), (258, AToB, 1, 261, BToA, 0, 17.77), (258, AToB, 2, 261, BToA, 0, 14.957),
    (258, AToB, 0, 180, AToB, 0, 38.549), (258, AToB, 1, 180, AToB, 0, 43.11), (258, AToB, 1, 180, AToB, 1, 45.046),
    (258, AToB, 2, 180, AToB, 1, 49.36),
    (261, AToB, 0, 257, BToA, 0, 21.562), (261, AToB, 0, 257, BToA, 1, 17.921), (261, AToB, 0, 257, BToA, 2, 15.036),
    (261, AToB, 0, 258, BToA, 0, 37.298), (261, AToB, 0, 258, BToA, 1, 41.847), (261, AToB, 0, 258, BToA, 2, 46.473),
    (261, AToB, 0, 261, BToA, 0, 0.002), (261, AToB, 0, 180, AToB, 1, 48.492),
    (180, BToA, 0, 257, BToA, 0, 38.046), (180, BToA, 0, 257, BToA, 1, 42.609), (180, BToA, 1, 257, BToA, 1, 44.426), (180, BToA, 1, 257, BToA, 2, 48.744),
    (180, BToA, 0, 258, BToA, 0, 20.292), (180, BToA, 0, 258, BToA, 1, 16.347), (180, BToA, 1, 258, BToA, 1, 13.667),
    (180, BToA, 1, 258, BToA, 2, 9.536),
    (180, BToA, 0, 261, BToA, 0, 47.885), (180, BToA, 1, 261, BToA, 0, 48.259),
    (180, BToA, 0, 180, AToB, 0, 5.349), (180, BToA, 1, 180, AToB, 1, 16.047),
];

/// The live plan's governed movements of the signal's approaches (`sig+dual40`): the side road
/// turns left from its inner lane, right from its kerb lane.
#[rustfmt::skip]
const PLAN: [(u32, Direction, u8, u32, Direction, u8); 14] = [
    (180, BToA, 0, 257, BToA, 0), (180, BToA, 0, 257, BToA, 1),
    (180, BToA, 1, 258, BToA, 1), (180, BToA, 1, 258, BToA, 2),
    (257, AToB, 0, 257, BToA, 0), (257, AToB, 0, 258, BToA, 0), (257, AToB, 1, 258, BToA, 1),
    (257, AToB, 2, 258, BToA, 2), (257, AToB, 2, 180, AToB, 1),
    (258, AToB, 0, 258, BToA, 0), (258, AToB, 0, 180, AToB, 0), (258, AToB, 0, 257, BToA, 0),
    (258, AToB, 1, 257, BToA, 1), (258, AToB, 2, 257, BToA, 2),
];

fn lanes_of(ty: u32) -> u8 {
    match ty {
        149 => 2,
        56 => 3,
        _ => 1,
    }
}

/// `(lane width, first lane offset)`.
fn width_of(ty: u32) -> (f32, f32) {
    match ty {
        149 => (4.4, 0.0),
        56 => (4.5, 6.0),
        _ => (0.0, 0.0),
    }
}

fn v3(x: f32, y: f32) -> Vec3 {
    Vec3 { x, y, z: 0.0 }
}

fn seg(id: u32) -> &'static Seg {
    SEGS.iter().find(|s| s.id == id).expect("segment")
}

/// The network index of segment `id`.
pub fn ix(id: u32) -> u32 {
    SEGS.iter().position(|s| s.id == id).expect("segment") as u32
}

/// The core's node of segment `id` in direction `d`.
pub fn node(id: u32, d: Direction) -> usize {
    ix(id) as usize * 2 + usize::from(d == BToA)
}

/// The centre of lane `k` where it starts or ends, and its heading.
fn lane_pt(s: &Seg, d: Direction, k: u8, end: bool) -> (Vec3, [f32; 2]) {
    let p = match (d, end) {
        (AToB, false) => s.ab.0,
        (AToB, true) => s.ab.1,
        (BToA, false) => s.ba.0,
        (BToA, true) => s.ba.1,
    };
    let c = [
        s.p0[0] + (s.p3[0] - s.p0[0]) * p,
        s.p0[1] + (s.p3[1] - s.p0[1]) * p,
    ];
    let (mut dx, mut dy) = (s.p3[0] - s.p0[0], s.p3[1] - s.p0[1]);
    if d == BToA {
        (dx, dy) = (-dx, -dy);
    }
    let l = (dx * dx + dy * dy).sqrt();
    let h = [dx / l, dy / l];
    let (w, o) = width_of(s.ty);
    let off = o + w * (f32::from(k) + 0.5);
    (v3(c[0] + h[1] * off, c[1] - h[0] * off), h)
}

fn turn(f: u32, fd: Direction, fl: u8, t: u32, td: Direction, tl: u8, len: f32) -> Turn {
    let (p0, h0) = lane_pt(seg(f), fd, fl, true);
    let (p3, h1) = lane_pt(seg(t), td, tl, false);
    let (dx, dy) = (p3.x - p0.x, p3.y - p0.y);
    let c = (dx * dx + dy * dy).sqrt() * if f == t { 0.6 } else { 0.4 };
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
        length_m: len,
    }
}

/// The network. `track_open`: the streetcar track is a type some vehicle may use.
pub fn network(track_open: bool) -> Network {
    let mut net = Network {
        road_types: TYPES
            .iter()
            .map(|&t| {
                let (w, o) = width_of(t);
                RoadType {
                    id: RoadTypeId(t),
                    lane_width_m: w,
                    first_lane_offset_m: o,
                    free_speed_m_s: None,
                    vehicles: t != 53 || track_open,
                }
            })
            .collect(),
        ..Default::default()
    };
    for s in &SEGS {
        let p = |t: f32| {
            v3(
                s.p0[0] + (s.p3[0] - s.p0[0]) * t,
                s.p0[1] + (s.p3[1] - s.p0[1]) * t,
            )
        };
        let lanes = |r: (f32, f32)| {
            (0..lanes_of(s.ty))
                .map(|lane| LaneSpec {
                    lane,
                    start_param: r.0,
                    stop_param: r.1,
                })
                .collect()
        };
        let mut arc = [0.0f32; 11];
        for (q, x) in arc.iter_mut().enumerate() {
            *x = s.len * q as f32 / 10.0;
        }
        net.segments.push(Segment {
            id: SegmentId(s.id),
            junction_a: JunctionId(s.a),
            junction_b: JunctionId(s.b),
            curve: Curve {
                points: [p(0.0), p(1.0 / 3.0), p(2.0 / 3.0), p(1.0)],
            },
            length_m: s.len,
            arc_length_at_param: arc,
            road_type: RoadTypeId(s.ty),
            lanes_a_to_b: lanes(s.ab),
            lanes_b_to_a: lanes(s.ba),
        });
    }
    let mut ids: Vec<u32> = SEGS.iter().flat_map(|s| [s.a, s.b]).collect();
    ids.sort_unstable();
    ids.dedup();
    for id in ids {
        let legs: Vec<(&Seg, SegmentEnd)> = SEGS
            .iter()
            .flat_map(|s| {
                let a = (s.a == id).then_some((s, SegmentEnd::A));
                let b = (s.b == id).then_some((s, SegmentEnd::B));
                a.into_iter().chain(b)
            })
            .collect();
        let arrive = |e: SegmentEnd| if e == SegmentEnd::B { AToB } else { BToA };
        let leave = |e: SegmentEnd| if e == SegmentEnd::A { AToB } else { BToA };
        let mut turns = Vec::new();
        if id == J67 {
            for &(f, fd, fl, t, td, tl, m) in N240 {
                turns.push(turn(f, fd, fl, t, td, tl, m));
            }
        } else {
            // A plain seam: straight on lane by lane, and a turn back in every lane (5.35 m,
            // 16.05 m). A dead end: the turn back only.
            for &(s, e) in &legs {
                for &(t, te) in &legs {
                    for k in 0..lanes_of(s.ty) {
                        let back = s.id == t.id;
                        let m = match (back, k) {
                            (false, _) => 0.001,
                            (true, 0) if s.ty == 53 => 0.002,
                            (true, 0) => 5.349,
                            (true, 1) => 16.047,
                            _ => 27.0,
                        };
                        turns.push(turn(s.id, arrive(e), k, t.id, leave(te), k, m));
                    }
                }
            }
        }
        let sig = id == J67;
        let pos = legs[0];
        let at = if pos.1 == SegmentEnd::A {
            pos.0.p0
        } else {
            pos.0.p3
        };
        net.junctions.push(Junction {
            id: JunctionId(id),
            position: v3(at[0], at[1]),
            legs: legs
                .iter()
                .map(|&(s, end)| Leg {
                    segment: SegmentId(s.id),
                    end,
                    heading_deg: 0.0,
                })
                .collect(),
            approaches: legs
                .iter()
                .map(|&(s, end)| Approach {
                    segment: SegmentId(s.id),
                    end,
                    control: if sig {
                        Control::Signal
                    } else {
                        Control::Uncontrolled
                    },
                    signal_group: sig.then_some(u8::from(s.ty != 56)),
                })
                .collect(),
            signal: sig.then_some([SignalTimingHint::default(); 2]),
            turns,
        });
    }
    net
}

/// The live lane plan at the signal.
pub fn plan() -> LanePlan {
    let mut p = LanePlan::default();
    for &(f, d, l, t, td, tl) in &PLAN {
        p.govern(f, d);
        p.allow((f, d, l), (t, td, tl));
    }
    p
}

/// The step's lane lengths as the live host gives them: the connectors' own.
pub fn lengths(net: &Network) -> LaneLengths {
    let mut l = LaneLengths::default();
    for j in &net.junctions {
        for (k, t) in j.turns.iter().enumerate() {
            l.turns.push(TurnLength {
                junction: j.id.0,
                turn: k as u32,
                length_m: t.length_m,
            });
        }
    }
    l
}

/// The network index of the signalled junction.
pub fn j67_ix(net: &Network) -> u32 {
    net.junctions
        .iter()
        .position(|j| j.id.0 == J67)
        .expect("n240") as u32
}

/// Cars standing in the box of a junction of `at` with no room for them beyond it.
pub fn box_stands(c: &traffic_core::Core, at: impl Fn(u32) -> bool) -> u32 {
    let net = &c.net;
    let stands = |v: &&traffic_core::state::Veh| {
        if v.phase != traffic_core::state::Phase::Driving || v.v.abs() >= 0.05 {
            return false;
        }
        let l = &net.lanes[v.lane as usize];
        l.is_box() && at(l.junction) && {
            let to = net.movements[l.movement as usize].to_lane;
            traffic_core::junction::free_at_start(net, &c.veh, &c.lists, to)
                < v.trip.vehicle.length_m
        }
    };
    c.veh.iter().filter(stands).count() as u32
}
