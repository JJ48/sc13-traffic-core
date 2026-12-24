//! The synthetic city in the contract's types, and the road edit of a run.

use crate::city::{self, BuildingKind, City, Control, Dir, End, RoadClass, LANE_WIDTH_M};
use crate::geom::{Bezier, P2};
use traffic_contract as tc;

pub fn v3(p: P2) -> tc::Vec3 {
    tc::Vec3 {
        x: p.x as f32,
        y: p.y as f32,
        z: 0.0,
    }
}

pub fn curve(b: &Bezier) -> tc::Curve {
    tc::Curve {
        points: b.0.map(v3),
    }
}

pub fn dir(d: Dir) -> tc::Direction {
    match d {
        Dir::AtoB => tc::Direction::AToB,
        Dir::BtoA => tc::Direction::BToA,
    }
}

fn end(e: End) -> tc::SegmentEnd {
    match e {
        End::A => tc::SegmentEnd::A,
        End::B => tc::SegmentEnd::B,
    }
}

fn control(c: Control) -> tc::Control {
    match c {
        Control::Signal => tc::Control::Signal,
        Control::AllWayStop => tc::Control::AllWayStop,
        Control::Yield => tc::Control::Yield,
        Control::Priority => tc::Control::Priority,
        Control::Uncontrolled => tc::Control::Uncontrolled,
    }
}

/// Road types: one per (class, lanes per direction), id = class * 10 + lanes.
fn road_type_id(class: RoadClass, lanes: u8) -> u32 {
    let c = match class {
        RoadClass::Minor => 0,
        RoadClass::Main => 1,
        RoadClass::Highway => 2,
    };
    c * 10 + lanes as u32
}

/// Convert a synthetic city to the contract's network. Indices equal ids for segments,
/// junctions, buildings and destinations; seat groups are one per building (seat group id
/// = building id); lots are indexed in building order.
pub fn to_network(c: &City) -> tc::Network {
    let sid = |pos: u32| tc::SegmentId(c.segments[pos as usize].host_id);
    let mut types: Vec<u32> = Vec::new();
    for s in &c.segments {
        let id = road_type_id(s.class, s.lanes[0].max(s.lanes[1]));
        if !types.contains(&id) {
            types.push(id);
        }
    }
    types.sort_unstable();
    let road_types = types
        .iter()
        .map(|&id| tc::RoadType {
            id: tc::RoadTypeId(id),
            lane_width_m: LANE_WIDTH_M as f32,
            first_lane_offset_m: 0.0,
            free_speed_m_s: None,
            vehicles: true,
        })
        .collect();

    let segments = c
        .segments
        .iter()
        .map(|s| {
            let lanes = |d: Dir| {
                s.lane_ends[d.idx()]
                    .iter()
                    .enumerate()
                    .map(|(i, e)| tc::LaneSpec {
                        lane: i as u8,
                        start_param: e.start_param as f32,
                        stop_param: e.stop_param as f32,
                    })
                    .collect()
            };
            // Straight segments: arc length is linear in the param.
            let arc = std::array::from_fn(|i| (s.length_m * i as f64 / 10.0) as f32);
            tc::Segment {
                id: tc::SegmentId(s.host_id),
                junction_a: tc::JunctionId(s.junction_a),
                junction_b: tc::JunctionId(s.junction_b),
                curve: curve(&s.curve),
                length_m: s.length_m as f32,
                arc_length_at_param: arc,
                road_type: tc::RoadTypeId(road_type_id(s.class, s.lanes[0].max(s.lanes[1]))),
                lanes_a_to_b: lanes(Dir::AtoB),
                lanes_b_to_a: lanes(Dir::BtoA),
            }
        })
        .collect();

    let junctions = c
        .junctions
        .iter()
        .map(|j| {
            let group_of = |k: usize| {
                j.signal_groups
                    .as_ref()
                    .and_then(|g| g.iter().position(|v| v.contains(&k)).map(|x| x as u8))
            };
            tc::Junction {
                id: tc::JunctionId(j.id),
                position: v3(j.pos),
                legs: j
                    .legs
                    .iter()
                    .map(|l| tc::Leg {
                        segment: sid(l.segment),
                        end: end(l.end),
                        heading_deg: l.heading.to_degrees() as f32,
                    })
                    .collect(),
                approaches: j
                    .legs
                    .iter()
                    .enumerate()
                    .filter(|(_, l)| l.control != Control::Uncontrolled)
                    .map(|(k, l)| tc::Approach {
                        segment: sid(l.segment),
                        end: end(l.end),
                        control: control(l.control),
                        signal_group: group_of(k),
                    })
                    .collect(),
                signal: j
                    .signal_groups
                    .as_ref()
                    .map(|_| [tc::SignalTimingHint::default(); 2]),
                turns: j
                    .movements
                    .iter()
                    .map(|m| tc::Turn {
                        from_segment: sid(m.from_segment),
                        from_direction: dir(m.from_dir),
                        from_lane: m.from_lane,
                        to_segment: sid(m.to_segment),
                        to_direction: dir(m.to_dir),
                        to_lane: m.to_lane,
                        curve: curve(&m.curve),
                        length_m: m.length_m as f32,
                    })
                    .collect(),
            }
        })
        .collect();

    let mut lots = Vec::new();
    let mut buildings = Vec::new();
    let mut seat_groups = Vec::new();
    for b in &c.buildings {
        let curb = tc::CurbAccess {
            segment: sid(b.segment),
            direction: dir(b.dir),
            param: b.param as f32,
        };
        let lot = b.lot.as_ref().map(|lot| {
            let shape = &c.lot_shapes[lot.shape as usize];
            let idx = lots.len() as u32;
            lots.push(tc::Lot {
                building: tc::BuildingId(b.id),
                shape: tc::LotShapeId(shape.id),
                nodes: shape.nodes.iter().map(|&p| v3(lot.to_world(p))).collect(),
                curves: shape
                    .curves
                    .iter()
                    .map(|(a, z, bz)| {
                        let w = Bezier(bz.0.map(|p| lot.to_world(p)));
                        tc::LotCurve {
                            nodes: [*a as u16, *z as u16],
                            connector: 0,
                            length_m: w.length() as f32,
                            curve: curve(&w),
                        }
                    })
                    .collect(),
                connectors: vec![tc::LotConnector {
                    entry_curve: shape.entry_curve as u16,
                    entry_road: tc::RoadPoint {
                        segment: sid(b.segment),
                        param: b.param as f32,
                    },
                    exit_curve: shape.exit_curve as u16,
                    exit_road: tc::RoadPoint {
                        segment: sid(b.segment),
                        param: b.exit_param as f32,
                    },
                    serves_cars: true,
                }],
            });
            idx
        });
        buildings.push(tc::Building {
            id: tc::BuildingId(b.id),
            lot,
            curb: Some(curb),
        });
        seat_groups.push(tc::SeatGroup {
            id: tc::SeatGroupId(b.id),
            building: tc::BuildingId(b.id),
            curb,
            either_direction: false,
        });
    }
    let destinations = c
        .destinations
        .iter()
        .map(|d| tc::Destination {
            id: tc::DestinationId(d.id),
            seat_groups: d.buildings.clone(),
            road_types: Vec::new(),
        })
        .collect();

    tc::Network {
        road_types,
        segments,
        junctions,
        lots,
        buildings,
        seat_groups,
        destinations,
    }
}

/// Seats per seat group index of a network made by [`to_network`].
pub fn capacities(c: &City) -> Vec<u32> {
    c.buildings.iter().map(|b| b.seats).collect()
}

/// The road edit of a run: segment `seg` is removed and replaced by a new segment (a new
/// id, one more lane each way, as when a player upgrades a road) between the same
/// junctions. The boxes at both ends are rebuilt; buildings along the old segment move to
/// the new one. Vehicles on the old segment or in the two boxes must be launched again.
///
/// Returns the edited city and the new segment's id.
pub fn upgrade_segment(c: &City, seg: u32) -> (City, u32) {
    let mut e = c.clone();
    let new_id = c.segments.iter().map(|s| s.host_id).max().unwrap_or(0) + 1;
    let s = &mut e.segments[seg as usize];
    s.host_id = new_id;
    let lanes = (s.lanes[0].max(s.lanes[1]) + 1).min(4);
    s.lanes = [lanes, lanes];
    s.pocket = [false, false];
    city::rebuild_after_edit(&mut e);
    (e, new_id)
}

/// An interior minor segment with no part in the pocket corridor: the target of the edit.
pub fn pick_edit_segment(c: &City) -> u32 {
    let mid = P2::new(
        c.junctions.iter().map(|j| j.pos.x).sum::<f64>() / c.junctions.len() as f64,
        c.junctions.iter().map(|j| j.pos.y).sum::<f64>() / c.junctions.len() as f64,
    );
    let pocket: Vec<u32> = c
        .pocket
        .iter()
        .flat_map(|p| [p.upstream_segment, p.pocket_segment])
        .collect();
    c.segments
        .iter()
        .filter(|s| s.class != RoadClass::Highway && !pocket.contains(&s.id))
        .filter(|s| {
            s.lanes[0] < 4
                && c.buildings
                    .iter()
                    .all(|b| b.kind != BuildingKind::Exit || b.segment != s.id)
        })
        .min_by(|a, b| {
            let da = a.curve.at(0.5).dist(mid);
            let db = b.curve.at(0.5).dist(mid);
            da.total_cmp(&db)
        })
        .map(|s| s.id)
        .unwrap()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::city::{generate, CityParams};

    #[test]
    fn network_indices_and_counts() {
        let c = generate(&CityParams::sized(300), 2);
        let n = to_network(&c);
        assert_eq!(n.segments.len(), c.segments.len());
        for (i, s) in n.segments.iter().enumerate() {
            assert_eq!(s.id.0 as usize, i);
            assert!(!s.lanes_a_to_b.is_empty() && s.lanes_a_to_b.len() <= 4);
        }
        let turns: usize = n.junctions.iter().map(|j| j.turns.len()).sum();
        assert_eq!(turns, c.summary().movements);
        let signalled = n.junctions.iter().filter(|j| j.signal.is_some()).count();
        assert_eq!(signalled, c.summary().signalled);
        for j in &n.junctions {
            if j.signal.is_some() {
                let g: Vec<_> = j
                    .approaches
                    .iter()
                    .map(|a| a.signal_group.unwrap())
                    .collect();
                assert!(g.contains(&0) && g.contains(&1));
            }
        }
        assert_eq!(n.seat_groups.len(), n.buildings.len());
        assert_eq!(n.lots.len(), c.summary().with_lot);
        let exit = &n.destinations[c.exit_destination as usize];
        assert!(!exit.seat_groups.is_empty());
    }

    #[test]
    fn edit_replaces_one_segment() {
        let c = generate(&CityParams::sized(300), 2);
        let seg = pick_edit_segment(&c);
        let (e, new_id) = upgrade_segment(&c, seg);
        assert_eq!(e.segments.len(), c.segments.len());
        assert!(e.segments.iter().all(|s| s.host_id != seg));
        assert_eq!(e.segments[seg as usize].host_id, new_id);
        assert!(e.strongly_connected());
        let n = to_network(&e);
        let old = to_network(&c);
        // Only the two boxes at the edited segment's ends change their turns.
        let changed = n
            .junctions
            .iter()
            .zip(&old.junctions)
            .filter(|(a, b)| a.turns != b.turns)
            .count();
        assert_eq!(changed, 2);
        let ids: Vec<u32> = n.segments.iter().map(|s| s.id.0).collect();
        assert!(ids.contains(&new_id));
    }
}
