//! Geometry over the contract's network types: lanes, offsets, curve points.
//!
//! A road place's `offset_m` is the metres of the vehicle's front from the lane's start
//! (`traffic_contract::Place::Road`), measured along the centre line by its arc-length table.

use traffic_contract as tc;

pub fn bez(c: &tc::Curve, t: f32) -> [f32; 2] {
    let [p0, p1, p2, p3] = c.points;
    let u = 1.0 - t;
    let (a, b, cc, d) = (u * u * u, 3.0 * u * u * t, 3.0 * u * t * t, t * t * t);
    [
        a * p0.x + b * p1.x + cc * p2.x + d * p3.x,
        a * p0.y + b * p1.y + cc * p2.y + d * p3.y,
    ]
}

pub fn bez_tangent(c: &tc::Curve, t: f32) -> [f32; 2] {
    let [p0, p1, p2, p3] = c.points;
    let u = 1.0 - t;
    let (a, b, cc) = (3.0 * u * u, 6.0 * u * t, 3.0 * t * t);
    [
        a * (p1.x - p0.x) + b * (p2.x - p1.x) + cc * (p3.x - p2.x),
        a * (p1.y - p0.y) + b * (p2.y - p1.y) + cc * (p3.y - p2.y),
    ]
}

/// Metres from t = 0 at centre-line param `t` (linear between the 11 samples).
pub fn arc_at(s: &tc::Segment, t: f32) -> f32 {
    let x = (t.clamp(0.0, 1.0) * 10.0).min(9.999_999);
    let i = x as usize;
    let f = x - i as f32;
    s.arc_length_at_param[i] + f * (s.arc_length_at_param[i + 1] - s.arc_length_at_param[i])
}

/// The centre-line param at `m` metres from t = 0.
pub fn param_at_arc(s: &tc::Segment, m: f32) -> f32 {
    let a = &s.arc_length_at_param;
    if m <= a[0] {
        return 0.0;
    }
    for i in 0..10 {
        if m <= a[i + 1] {
            let span = a[i + 1] - a[i];
            let f = if span > 0.0 { (m - a[i]) / span } else { 0.0 };
            return (i as f32 + f) / 10.0;
        }
    }
    1.0
}

pub fn lanes(s: &tc::Segment, d: tc::Direction) -> &[tc::LaneSpec] {
    match d {
        tc::Direction::AToB => &s.lanes_a_to_b,
        tc::Direction::BToA => &s.lanes_b_to_a,
    }
}

/// Lane length in metres (centre line), from its start to its stop line.
pub fn lane_length(s: &tc::Segment, d: tc::Direction, lane: u8) -> f32 {
    let l = &lanes(s, d)[lane as usize];
    (arc_at(s, l.stop_param) - arc_at(s, l.start_param)).abs()
}

/// Metres from the lane's start of centre-line param `t`.
pub fn lane_offset_of_param(s: &tc::Segment, d: tc::Direction, lane: u8, t: f32) -> f32 {
    let l = &lanes(s, d)[lane as usize];
    match d {
        tc::Direction::AToB => arc_at(s, t) - arc_at(s, l.start_param),
        tc::Direction::BToA => arc_at(s, l.start_param) - arc_at(s, t),
    }
}

/// Centre-line param at `offset` metres from the lane's start.
pub fn lane_param_at_offset(s: &tc::Segment, d: tc::Direction, lane: u8, offset: f32) -> f32 {
    let l = &lanes(s, d)[lane as usize];
    let m0 = arc_at(s, l.start_param);
    match d {
        tc::Direction::AToB => param_at_arc(s, m0 + offset),
        tc::Direction::BToA => param_at_arc(s, m0 - offset),
    }
}

/// Distance of lane `lane` to the right of the centre line.
pub fn lane_lateral(rt: &tc::RoadType, lane: u8) -> f32 {
    rt.first_lane_offset_m + rt.lane_width_m * (lane as f32 + 0.5)
}

/// World point and heading (radians) of lane `lane` of direction `d` at param `t`.
pub fn lane_pose(
    s: &tc::Segment,
    rt: &tc::RoadType,
    d: tc::Direction,
    lane: u8,
    t: f32,
) -> ([f32; 2], f32) {
    let p = bez(&s.curve, t);
    let mut tan = bez_tangent(&s.curve, t);
    if d == tc::Direction::BToA {
        tan = [-tan[0], -tan[1]];
    }
    let n = (tan[0] * tan[0] + tan[1] * tan[1]).sqrt().max(1e-9);
    let (tx, ty) = (tan[0] / n, tan[1] / n);
    let off = lane_lateral(rt, lane);
    // Right-hand normal of (tx, ty) is (ty, -tx).
    ([p[0] + ty * off, p[1] - tx * off], ty.atan2(tx))
}

/// Cumulative arc length of a curve sampled in 16 pieces, to place points by metres.
#[derive(Clone, Copy, Debug)]
pub struct CurveTable {
    pub cum: [f32; 17],
}

impl CurveTable {
    pub fn new(c: &tc::Curve) -> Self {
        let mut cum = [0.0; 17];
        let mut prev = bez(c, 0.0);
        for (i, slot) in cum.iter_mut().enumerate().skip(1) {
            let p = bez(c, i as f32 / 16.0);
            *slot = (p[0] - prev[0]).hypot(p[1] - prev[1]);
            prev = p;
        }
        for i in 1..17 {
            cum[i] += cum[i - 1];
        }
        CurveTable { cum }
    }

    pub fn length(&self) -> f32 {
        self.cum[16]
    }

    /// The param at `m` metres from the start (clamped).
    pub fn param_at(&self, m: f32) -> f32 {
        if m <= 0.0 {
            return 0.0;
        }
        for i in 0..16 {
            if m <= self.cum[i + 1] {
                let span = self.cum[i + 1] - self.cum[i];
                let f = if span > 0.0 {
                    (m - self.cum[i]) / span
                } else {
                    0.0
                };
                return (i as f32 + f) / 16.0;
            }
        }
        1.0
    }
}

/// Distance between two line segments in the plane.
pub fn seg_seg_dist(a0: [f32; 2], a1: [f32; 2], b0: [f32; 2], b1: [f32; 2]) -> f32 {
    fn pt_seg(p: [f32; 2], a: [f32; 2], b: [f32; 2]) -> f32 {
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let l2 = dx * dx + dy * dy;
        let t = if l2 > 0.0 {
            (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        (p[0] - a[0] - t * dx).hypot(p[1] - a[1] - t * dy)
    }
    fn cross(o: [f32; 2], a: [f32; 2], b: [f32; 2]) -> f32 {
        (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    }
    let d1 = cross(b0, b1, a0);
    let d2 = cross(b0, b1, a1);
    let d3 = cross(a0, a1, b0);
    let d4 = cross(a0, a1, b1);
    if ((d1 > 0.0) != (d2 > 0.0)) && ((d3 > 0.0) != (d4 > 0.0)) {
        return 0.0;
    }
    pt_seg(a0, b0, b1)
        .min(pt_seg(a1, b0, b1))
        .min(pt_seg(b0, a0, a1))
        .min(pt_seg(b1, a0, a1))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn seg() -> tc::Segment {
        let p = |x: f32| tc::Vec3 { x, y: 0.0, z: 0.0 };
        tc::Segment {
            id: tc::SegmentId(0),
            junction_a: tc::JunctionId(0),
            junction_b: tc::JunctionId(1),
            curve: tc::Curve {
                points: [p(0.0), p(33.333_332), p(66.666_664), p(100.0)],
            },
            length_m: 100.0,
            arc_length_at_param: std::array::from_fn(|i| i as f32 * 10.0),
            road_type: tc::RoadTypeId(0),
            lanes_a_to_b: vec![tc::LaneSpec {
                lane: 0,
                start_param: 0.1,
                stop_param: 0.9,
            }],
            lanes_b_to_a: vec![tc::LaneSpec {
                lane: 0,
                start_param: 0.9,
                stop_param: 0.1,
            }],
        }
    }

    #[test]
    fn lane_offsets_both_ways() {
        let s = seg();
        assert!((lane_length(&s, tc::Direction::AToB, 0) - 80.0).abs() < 1e-3);
        assert!((lane_length(&s, tc::Direction::BToA, 0) - 80.0).abs() < 1e-3);
        let t = lane_param_at_offset(&s, tc::Direction::BToA, 0, 30.0);
        assert!((t - 0.6).abs() < 1e-5);
        assert!((lane_offset_of_param(&s, tc::Direction::BToA, 0, t) - 30.0).abs() < 1e-3);
        let rt = tc::RoadType {
            id: tc::RoadTypeId(0),
            lane_width_m: 4.0,
            first_lane_offset_m: 0.0,
            free_speed_m_s: None,
            vehicles: true,
        };
        let (p, h) = lane_pose(&s, &rt, tc::Direction::BToA, 0, 0.5);
        assert!((p[1] - 2.0).abs() < 1e-4, "right of -x is +y: {p:?}");
        assert!((h.abs() - std::f32::consts::PI).abs() < 1e-4);
    }

    #[test]
    fn segment_distance() {
        assert_eq!(
            seg_seg_dist([0.0, 0.0], [2.0, 2.0], [0.0, 2.0], [2.0, 0.0]),
            0.0
        );
        assert!((seg_seg_dist([0.0, 0.0], [1.0, 0.0], [0.0, 1.0], [1.0, 1.0]) - 1.0).abs() < 1e-6);
    }
}
