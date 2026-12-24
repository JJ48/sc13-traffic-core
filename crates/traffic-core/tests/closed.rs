//! CONTRACT 26.1: segments whose road type does not admit vehicles. The route graph does
//! not see them, kerb points given on them are moved to an admitting segment, and no vehicle
//! is ever on one.
mod common;

use common::*;
use traffic_contract::*;
use traffic_core::net::{Net, NetParams};
use traffic_core::rules::{Rules, SignalKind};
use traffic_core::{Config, Core};

/// A 3 x 3 grid with the middle row's two horizontal segments (indices 2 and 3) of a road
/// type closed to vehicles.
fn city() -> (Network, Vec<u32>) {
    let mut g = grid(3, 3, 100.0, 1, &[], false);
    g.net.road_types.push(RoadType {
        id: RoadTypeId(1),
        vehicles: false,
        ..g.net.road_types[0]
    });
    let closed = vec![2u32, 3];
    for &s in &closed {
        g.net.segments[s as usize].road_type = RoadTypeId(1);
    }
    (g.net, closed)
}

#[test]
fn closed_segments_are_not_routed_and_kerbs_move_off_them() {
    let (net, closed) = city();
    let n = Net::build(&net, &NetParams::default());
    for node in 0..n.node_lanes.len() {
        let shut = closed.contains(&((node / 2) as u32));
        assert_eq!(n.seg_open[node / 2], !shut);
        let want = if shut { 0 } else { n.node_lanes[node] };
        assert_eq!(n.route_lanes[node], want, "node {node}");
        assert!(n.node_lanes[node] > 0, "the lanes themselves stay");
    }
    let on_closed = |node: u32| node != u32::MAX && closed.contains(&(node / 2));
    assert!(n.group_node.iter().all(|&x| !on_closed(x)));
    assert!(n.building_node.iter().all(|&x| !on_closed(x)));
    let given_groups = net
        .seat_groups
        .iter()
        .filter(|g| closed.contains(&g.curb.segment.0))
        .count();
    let given_buildings = net
        .buildings
        .iter()
        .filter(|b| b.curb.is_some_and(|c| closed.contains(&c.segment.0)))
        .count();
    assert!(given_groups > 0 && given_buildings > 0);
    let moved = |k: u8| n.admit_moves.iter().filter(|m| m.0 == k).count();
    assert_eq!(moved(0), given_groups);
    assert_eq!(moved(1), given_buildings);
    // Every kerb point lies on a segment's centre line, which starts 12 m back from its
    // junctions: the nearest admitting point is at most (50^2 + 12^2)^0.5 = 51.4 m away.
    assert!(
        n.admit_moves.iter().all(|m| m.2 <= 51.5),
        "{:?}",
        n.admit_moves
    );

    // Every road type open: nothing moves and the route graph is the network.
    let mut open = net.clone();
    open.road_types[1].vehicles = true;
    let o = Net::build(&open, &NetParams::default());
    assert!(o.admit_moves.is_empty());
    assert_eq!(o.route_lanes, o.node_lanes);
}

#[test]
fn no_vehicle_is_ever_on_a_closed_segment() {
    // The stand-in rules, and the bench's (lane 3's, the default signals).
    on_no_closed_segment(Rules::standin());
    on_no_closed_segment(Rules::lane3(SignalKind::default()));
}

fn on_no_closed_segment(rules: Rules) {
    let (net, closed) = city();
    let mut core = Core::new(
        Config {
            tick_s: 1.0,
            threads: 1,
            max_vehicles: 256,
            ..Config::default()
        },
        rules,
    );
    core.rebuild(&net);
    let groups = net.seat_groups.len() as u32;
    for gi in 0..groups {
        core.set_free_seats(SimTime(0), gi, 50).unwrap();
    }
    // From every building to a seat group across the city, so the shortest ways would cross
    // the middle row.
    let buildings = net.buildings.len() as u32;
    for k in 0..buildings {
        let dest = (k * 7 + 5) % groups;
        core.add_trip(SimTime(0), &trip(k, k, &[dest], 12.0))
            .unwrap();
    }
    let mut delivered = 0;
    for f in 0..900 {
        core.step(SimDuration::from_secs_f64(1.0), &mut AcceptAll);
        if let Err(e) = core.check_invariants() {
            panic!("frame {f}: {e}");
        }
        let out = core.output();
        for v in out.vehicles {
            if let Place::Road { segment, .. } = v.place {
                assert!(
                    !closed.contains(&segment),
                    "frame {f}: trip {} on closed segment {segment}: {}",
                    v.trip.0,
                    core.debug_trip(v.trip.0)
                );
            }
        }
        delivered += out
            .events
            .iter()
            .filter(|e| matches!(e.event, Event::Delivered { .. }))
            .count();
        remove_ended(&mut core);
    }
    assert!(
        delivered as u32 >= buildings * 3 / 4,
        "delivered {delivered} of {buildings}"
    );
}

/// CONTRACT 26.4: the middle row's road type is open only to the odd destination ids. A
/// vehicle bound for an even id never enters it; one bound for an odd id may.
#[test]
fn a_road_type_open_to_some_ids_only() {
    let mut g = grid(3, 3, 100.0, 1, &[], false);
    g.net.road_types.push(RoadType {
        id: RoadTypeId(1),
        ..g.net.road_types[0]
    });
    let row = [2u32, 3];
    for &s in &row {
        g.net.segments[s as usize].road_type = RoadTypeId(1);
    }
    for (k, d) in g.net.destinations.iter_mut().enumerate() {
        d.road_types = if k % 2 == 1 {
            vec![RoadTypeId(0), RoadTypeId(1)]
        } else {
            vec![RoadTypeId(0)]
        };
    }
    let net = g.net;
    let mut core = Core::new(
        Config {
            tick_s: 1.0,
            threads: 1,
            max_vehicles: 256,
            ..Config::default()
        },
        Rules::lane3(SignalKind::default()),
    );
    core.rebuild(&net);
    let groups = net.seat_groups.len() as u32;
    for gi in 0..groups {
        core.set_free_seats(SimTime(0), gi, 50).unwrap();
    }
    // From buildings not on the middle row, to the seat group across the city.
    let mut bound = Vec::new();
    for b in &net.buildings {
        if b.curb.is_some_and(|c| row.contains(&c.segment.0)) {
            continue;
        }
        let dest = (b.id.0 * 7 + 5) % groups;
        // Every seat group lies on a road type its own id admits (26.4): none on the row.
        if row.contains(&net.seat_groups[dest as usize].curb.segment.0) {
            continue;
        }
        let k = bound.len() as u32;
        core.add_trip(SimTime(0), &trip(k, b.id.0, &[dest], 12.0))
            .unwrap();
        bound.push(dest);
    }
    let (mut delivered, mut odd_on_row) = (0, 0);
    for f in 0..900 {
        core.step(SimDuration::from_secs_f64(1.0), &mut AcceptAll);
        if let Err(e) = core.check_invariants() {
            panic!("frame {f}: {e}");
        }
        let out = core.output();
        for v in out.vehicles {
            if let Place::Road { segment, .. } = v.place {
                if row.contains(&segment) {
                    let d = bound[v.trip.0 as usize];
                    assert!(
                        d % 2 == 1,
                        "frame {f}: trip {} bound for id {} on segment {segment}",
                        v.trip.0,
                        1000 + d
                    );
                    odd_on_row += 1;
                }
            }
        }
        delivered += out
            .events
            .iter()
            .filter(|e| matches!(e.event, Event::Delivered { .. }))
            .count();
        remove_ended(&mut core);
    }
    assert!(
        delivered >= bound.len() * 3 / 4,
        "delivered {delivered} of {}",
        bound.len()
    );
    println!("vehicle-frames on the middle row, all bound for odd ids: {odd_on_row}");
}

/// CONTRACT 26.6: a lot trip whose lot has no exit its id's set admits starts at its given
/// first place, never drives the lot's road, and is delivered; without a given place it is
/// cancelled for want of a route (counted, never driven over a road its set does not admit).
/// Would prove it wrong: a cancellation with a given place, or a vehicle of an even id on
/// the middle row.
#[test]
fn a_lot_with_no_admitted_exit_starts_at_the_given_place() {
    for given in [true, false] {
        let (delivered, no_route, n) = lot_start(given);
        println!("given {given}: trips {n}, delivered {delivered}, no route {no_route}");
        if given {
            assert_eq!(no_route, 0);
            assert!(delivered >= n * 3 / 4, "delivered {delivered} of {n}");
        } else {
            assert_eq!(no_route, n);
        }
    }
}

fn lot_start(given: bool) -> (usize, usize, usize) {
    let mut g = grid(3, 3, 100.0, 1, &[], false);
    g.net.road_types.push(RoadType {
        id: RoadTypeId(1),
        ..g.net.road_types[0]
    });
    let row = [2u32, 3];
    for &s in &row {
        g.net.segments[s as usize].road_type = RoadTypeId(1);
    }
    // Every id admits type 0 only: the row is closed to all of them.
    for d in g.net.destinations.iter_mut() {
        d.road_types = vec![RoadTypeId(0)];
    }
    add_lots(&mut g.net, 1);
    let net = g.net;
    let mut core = Core::new(
        Config {
            tick_s: 1.0,
            threads: 1,
            max_vehicles: 256,
            ..Config::default()
        },
        Rules::lane3(SignalKind::default()),
    );
    core.rebuild(&net);
    let groups = net.seat_groups.len() as u32;
    for gi in 0..groups {
        core.set_free_seats(SimTime(0), gi, 50).unwrap();
    }
    // From the buildings on the middle row (their lots' only exits are on it).
    let mut n = 0;
    for b in &net.buildings {
        if !b.curb.is_some_and(|c| row.contains(&c.segment.0)) || b.lot.is_none() {
            continue;
        }
        let dest = (b.id.0 * 7 + 5) % groups;
        if row.contains(&net.seat_groups[dest as usize].curb.segment.0) {
            continue;
        }
        let mut t = trip(n as u32, b.id.0, &[dest], 12.0);
        if given {
            t.start_on = Some((SegmentId(0), Direction::AToB));
        }
        core.add_trip(SimTime(0), &t).unwrap();
        n += 1;
    }
    assert!(n > 0);
    let (mut delivered, mut no_route) = (0, 0);
    for f in 0..900 {
        core.step(SimDuration::from_secs_f64(1.0), &mut AcceptAll);
        if let Err(e) = core.check_invariants() {
            panic!("frame {f}: {e}");
        }
        let out = core.output();
        for v in out.vehicles {
            if let Place::Road { segment, .. } = v.place {
                assert!(
                    !row.contains(&segment),
                    "frame {f}: trip {} on {segment}",
                    v.trip.0
                );
            }
        }
        for e in out.events {
            match e.event {
                Event::Delivered { .. } => delivered += 1,
                Event::Cancelled {
                    reason: CancelReason::NoRoute,
                    ..
                } => no_route += 1,
                _ => {}
            }
        }
        remove_ended(&mut core);
    }
    (delivered, no_route, n)
}

/// CONTRACT 26.4: the Tabled and Targeted planners do not apply the per-destination sets;
/// a step that has sets and one of them says so (`Core::sets_unapplied`), and the day bench
/// refuses to run it. Would prove it wrong: either reported as applying the sets.
#[test]
fn the_table_planners_do_not_apply_the_sets_and_say_so() {
    use traffic_core::rules::{route_table::Tabled, route_target::Targeted};
    let mut g = grid(3, 3, 100.0, 1, &[], false);
    g.net.road_types.push(RoadType {
        id: RoadTypeId(1),
        ..g.net.road_types[0]
    });
    g.net.segments[2].road_type = RoadTypeId(1);
    for d in g.net.destinations.iter_mut() {
        d.road_types = vec![RoadTypeId(0)];
    }
    let planners: [Box<dyn traffic_core::rules::RoutePlanner>; 3] = [
        Box::new(Tabled::default()),
        Box::new(Targeted::default()),
        Rules::lane3(SignalKind::default()).planner,
    ];
    for (k, planner) in planners.into_iter().enumerate() {
        let mut rules = Rules::lane3(SignalKind::default());
        rules.planner = planner;
        let mut core = Core::new(
            Config {
                threads: 1,
                max_vehicles: 16,
                ..Config::default()
            },
            rules,
        );
        core.rebuild(&g.net);
        assert_eq!(core.sets_unapplied(), k < 2, "planner {k}");
    }
}
