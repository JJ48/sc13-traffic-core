//! A small grid city for the core's own tests (the full synthetic city is lane 2's).
#![allow(dead_code)]

use traffic_contract::*;

pub struct Grid {
    pub net: Network,
    pub nx: usize,
    pub ny: usize,
}

fn v(x: f32, y: f32) -> Vec3 {
    Vec3 { x, y, z: 0.0 }
}

fn line(a: Vec3, b: Vec3) -> Curve {
    let p = |t: f32| v(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t);
    Curve {
        points: [a, p(1.0 / 3.0), p(2.0 / 3.0), b],
    }
}

/// `nx` x `ny` junctions, `spacing` metres apart, `lanes` per direction. Junctions in
/// `signals` are signalled (horizontal approaches group 0, vertical group 1); others are
/// all-way stops if `stops`, else uncontrolled. Every direction of every segment has a seat
/// group (its own destination id = 1000 + index) and a building with a curb.
pub fn grid(
    nx: usize,
    ny: usize,
    spacing: f32,
    lanes: u8,
    signals: &[(usize, usize)],
    stops: bool,
) -> Grid {
    let xs: Vec<f32> = (0..nx).map(|i| i as f32 * spacing).collect();
    let ys: Vec<f32> = (0..ny).map(|j| j as f32 * spacing).collect();
    grid_at(&xs, &ys, lanes, signals, stops)
}

/// `grid` with the junctions' columns at `xs` and rows at `ys` (metres, ascending): a
/// segment is the junctions' distance less 12 m at each end.
pub fn grid_at(xs: &[f32], ys: &[f32], lanes: u8, signals: &[(usize, usize)], stops: bool) -> Grid {
    let (nx, ny) = (xs.len(), ys.len());
    let width = 3.5f32;
    let setback = 12.0f32;
    let jid = |i: usize, j: usize| (j * nx + i) as u32;
    let jpos = |i: usize, j: usize| v(xs[i], ys[j]);
    let mut net = Network {
        road_types: vec![RoadType {
            id: RoadTypeId(0),
            lane_width_m: width,
            first_lane_offset_m: 0.0,
            free_speed_m_s: None,
            vehicles: true,
        }],
        ..Default::default()
    };
    // Segments: horizontal then vertical.
    let mut segs: Vec<((usize, usize), (usize, usize))> = Vec::new();
    for j in 0..ny {
        for i in 0..nx - 1 {
            segs.push(((i, j), (i + 1, j)));
        }
    }
    for j in 0..ny - 1 {
        for i in 0..nx {
            segs.push(((i, j), (i, j + 1)));
        }
    }
    for (k, &(a, b)) in segs.iter().enumerate() {
        let (pa, pb) = (jpos(a.0, a.1), jpos(b.0, b.1));
        let dist = (pb.x - pa.x) + (pb.y - pa.y);
        let d = ((pb.x - pa.x) / dist, (pb.y - pa.y) / dist);
        let s = v(pa.x + d.0 * setback, pa.y + d.1 * setback);
        let e = v(pb.x - d.0 * setback, pb.y - d.1 * setback);
        let len = dist - 2.0 * setback;
        let mut arc = [0.0f32; 11];
        for (q, x) in arc.iter_mut().enumerate() {
            *x = len * q as f32 / 10.0;
        }
        net.segments.push(Segment {
            id: SegmentId(k as u32),
            junction_a: JunctionId(jid(a.0, a.1)),
            junction_b: JunctionId(jid(b.0, b.1)),
            curve: line(s, e),
            length_m: len,
            arc_length_at_param: arc,
            road_type: RoadTypeId(0),
            lanes_a_to_b: (0..lanes)
                .map(|l| LaneSpec {
                    lane: l,
                    start_param: 0.0,
                    stop_param: 1.0,
                })
                .collect(),
            lanes_b_to_a: (0..lanes)
                .map(|l| LaneSpec {
                    lane: l,
                    start_param: 1.0,
                    stop_param: 0.0,
                })
                .collect(),
        });
    }
    // Lane end points (centre of lane at its stop line / start), right-hand offsets.
    let lane_pt = |seg: &Segment, dir: Direction, lane: u8, at_end: bool| -> (Vec3, (f32, f32)) {
        let (a, b) = (seg.curve.points[0], seg.curve.points[3]);
        let (from, to) = match dir {
            Direction::AToB => (a, b),
            Direction::BToA => (b, a),
        };
        let l = {
            let (dx, dy) = (to.x - from.x, to.y - from.y);
            (dx * dx + dy * dy).sqrt()
        };
        let (dx, dy) = ((to.x - from.x) / l, (to.y - from.y) / l);
        let off = width * (lane as f32 + 0.5);
        let base = if at_end { to } else { from };
        (v(base.x + dy * off, base.y - dx * off), (dx, dy))
    };
    for j in 0..ny {
        for i in 0..nx {
            let id = jid(i, j);
            let mut legs = Vec::new();
            for (k, s) in net.segments.iter().enumerate() {
                if s.junction_a.0 == id {
                    legs.push((k, SegmentEnd::A));
                }
                if s.junction_b.0 == id {
                    legs.push((k, SegmentEnd::B));
                }
            }
            let signalled = signals.contains(&(i, j));
            let mut approaches = Vec::new();
            let mut turns = Vec::new();
            for &(k, end) in &legs {
                let seg = &net.segments[k];
                let horizontal = (seg.curve.points[0].y - seg.curve.points[3].y).abs() < 1.0;
                approaches.push(Approach {
                    segment: SegmentId(k as u32),
                    end,
                    control: if signalled {
                        Control::Signal
                    } else if stops && legs.len() > 2 {
                        Control::AllWayStop
                    } else {
                        Control::Uncontrolled
                    },
                    signal_group: signalled.then_some(if horizontal { 0 } else { 1 }),
                });
                let in_dir = if end == SegmentEnd::B {
                    Direction::AToB
                } else {
                    Direction::BToA
                };
                for &(k2, end2) in &legs {
                    if k2 == k {
                        continue;
                    }
                    let seg2 = &net.segments[k2];
                    let out_dir = if end2 == SegmentEnd::A {
                        Direction::AToB
                    } else {
                        Direction::BToA
                    };
                    let (_, din) = lane_pt(seg, in_dir, 0, true);
                    let (_, dout) = lane_pt(seg2, out_dir, 0, false);
                    let cross = din.0 * dout.1 - din.1 * dout.0;
                    let kind = if cross > 0.5 {
                        'L'
                    } else if cross < -0.5 {
                        'R'
                    } else {
                        'S'
                    };
                    let pairs: Vec<(u8, u8)> = match kind {
                        'L' => vec![(0, 0)],
                        'R' => vec![(lanes - 1, lanes - 1)],
                        _ => (0..lanes).map(|l| (l, l)).collect(),
                    };
                    for (fl, tl) in pairs {
                        let (p0, t0) = lane_pt(seg, in_dir, fl, true);
                        let (p3, t1) = lane_pt(seg2, out_dir, tl, false);
                        let d = {
                            let (dx, dy) = (p3.x - p0.x, p3.y - p0.y);
                            (dx * dx + dy * dy).sqrt()
                        };
                        let c = d * 0.4;
                        let curve = Curve {
                            points: [
                                p0,
                                v(p0.x + t0.0 * c, p0.y + t0.1 * c),
                                v(p3.x - t1.0 * c, p3.y - t1.1 * c),
                                p3,
                            ],
                        };
                        turns.push(Turn {
                            from_segment: SegmentId(k as u32),
                            from_direction: in_dir,
                            from_lane: fl,
                            to_segment: SegmentId(k2 as u32),
                            to_direction: out_dir,
                            to_lane: tl,
                            curve,
                            length_m: d,
                        });
                    }
                }
            }
            net.junctions.push(Junction {
                id: JunctionId(id),
                position: jpos(i, j),
                legs: legs
                    .iter()
                    .map(|&(k, end)| Leg {
                        segment: SegmentId(k as u32),
                        end,
                        heading_deg: 0.0,
                    })
                    .collect(),
                approaches,
                signal: signalled.then_some([SignalTimingHint::default(); 2]),
                turns,
            });
        }
    }
    // Buildings, seat groups, destinations: one per segment direction, at mid-block.
    for k in 0..net.segments.len() {
        for (d, dir) in [Direction::AToB, Direction::BToA].into_iter().enumerate() {
            let idx = (k * 2 + d) as u32;
            let curb = CurbAccess {
                segment: SegmentId(k as u32),
                direction: dir,
                param: 0.5,
            };
            net.buildings.push(Building {
                id: BuildingId(idx),
                lot: None,
                curb: Some(curb),
            });
            net.seat_groups.push(SeatGroup {
                id: SeatGroupId(idx),
                building: BuildingId(idx),
                curb,
                either_direction: false,
            });
            net.destinations.push(Destination {
                id: DestinationId(1000 + idx),
                seat_groups: vec![idx],
                road_types: Vec::new(),
            });
        }
    }
    Grid { net, nx, ny }
}

/// Gives every `every`-th building (by index) a lot beside its kerb: one connector whose
/// entry and exit are one curve, 25 m long, at the curb's parameter; every `2 * every`-th
/// also a second connector with an exit curve and an entry curve of their own, at 0.3 and
/// 0.7. Buildings in between keep their kerb (section 14.6).
pub fn add_lots(net: &mut Network, every: usize) {
    let width = 3.5f32;
    for b in 0..net.buildings.len() {
        if b % every != 0 {
            continue;
        }
        let Some(curb) = net.buildings[b].curb else {
            continue;
        };
        let seg = &net.segments[curb.segment.0 as usize];
        let lanes = seg.lanes_a_to_b.len() as f32;
        let (a, e) = (seg.curve.points[0], seg.curve.points[3]);
        let l = {
            let (dx, dy) = (e.x - a.x, e.y - a.y);
            (dx * dx + dy * dy).sqrt()
        };
        let (mut dx, mut dy) = ((e.x - a.x) / l, (e.y - a.y) / l);
        if curb.direction == Direction::BToA {
            (dx, dy) = (-dx, -dy);
        }
        // Right-hand side of the direction driven.
        let (nx, ny) = (dy, -dx);
        let at = |t: f32| v(a.x + (e.x - a.x) * t, a.y + (e.y - a.y) * t);
        let curve_at = |t: f32| {
            let p = at(t);
            let near = width * lanes + 1.0;
            let far = near + 25.0;
            let q0 = v(p.x + nx * far, p.y + ny * far);
            let q3 = v(p.x + nx * near, p.y + ny * near);
            LotCurve {
                nodes: [0, 1],
                connector: 0,
                curve: line(q0, q3),
                length_m: 25.0,
            }
        };
        let rp = |t: f32| RoadPoint {
            segment: curb.segment,
            param: t,
        };
        let mut curves = vec![curve_at(curb.param)];
        let mut connectors = vec![LotConnector {
            entry_curve: 0,
            entry_road: rp(curb.param),
            exit_curve: 0,
            exit_road: rp(curb.param),
            serves_cars: true,
        }];
        if b % (2 * every) == 0 {
            curves.push(curve_at(0.3));
            curves.push(curve_at(0.7));
            connectors.push(LotConnector {
                entry_curve: 2,
                entry_road: rp(0.7),
                exit_curve: 1,
                exit_road: rp(0.3),
                serves_cars: true,
            });
        }
        net.buildings[b].lot = Some(net.lots.len() as u32);
        net.lots.push(Lot {
            building: net.buildings[b].id,
            shape: LotShapeId(0),
            nodes: vec![],
            curves,
            connectors,
        });
    }
}

pub fn car(top: f32) -> VehicleType {
    VehicleType {
        id: VehicleTypeId(12),
        length_m: 5.78,
        front_m: 3.96,
        acceleration_m_s2: 0.07,
        braking_m_s2: 0.12,
        top_speed_m_s: top,
    }
}

pub fn trip(id: u32, origin: u32, dests: &[u32], top: f32) -> TripSpec {
    let mut candidates = [DestinationId(0); MAX_CANDIDATES];
    for (k, d) in dests.iter().enumerate() {
        candidates[k] = DestinationId(1000 + d);
    }
    TripSpec {
        trip: TripId(id),
        origin: BuildingId(origin),
        vehicle: car(top),
        candidates,
        candidate_count: dests.len() as u8,
        start: Default::default(),
        start_on: None,
    }
}

/// Section 4.3: after every end of a trip the host removes it, later in the same frame.
/// Scans the views (allocates nothing).
pub fn remove_ended(core: &mut traffic_core::Core) {
    let now = core.now();
    let n = core.output().vehicles.len();
    for i in 0..n {
        if core.output().vehicles[i].state == VehicleState::Ended {
            core.remove_trip(now, VehicleSlot(i as u32)).unwrap();
        }
    }
}

pub struct AcceptAll;
impl Host for AcceptAll {
    fn accepts(&mut self, _now: SimTime, _trip: TripId, _g: SeatGroupId) -> bool {
        true
    }
}
