//! CONTRACT 18.10 with 23.44: a rear not known does not hold the turn back in place.
//!
//! The case is one seen in a host: a road of 4.956 m with three lanes each way between a plain
//! seam and a signal. The host gives the seam's turns back (out of the short road, back onto it)
//! no length. A car standing on the short road at the signal's red is longer than the road, so its
//! rear is not known and it held every movement into its lane, the turn back too. That one is laid
//! across the whole seam and met the way through beside it: a car coming the other way was refused
//! with nothing before it, for as long as the light was red.
mod common;

use common::*;
use traffic_contract::embedded::{
    self, ApproachLight, EmbeddedStep, RefusedBy, TripRequest, VehicleImport, VehicleKey,
};
use traffic_contract::*;
use traffic_core::rules::{Rules, SignalKind, NONE};
use traffic_core::state::{flag, Phase};
use traffic_core::{Config, Core};

const STUB_M: f32 = 4.956;
/// The junctions: the seam, the signal.
const SEAM: usize = 1;
const SIGNAL: usize = 2;
/// The segments: the long road, the short one.
const LONG: u32 = 0;
const STUB: u32 = 1;
const OURS: TripId = TripId(1);
const THEIRS: TripId = TripId(2);
const FULL: TripId = TripId(3);

/// Long road, seam, short road, signal, long road; three lanes each way. `only_back`: the short
/// road's lanes away from the seam have no way in but the turn back.
fn core(flow_pack: u8, only_back: bool) -> Core {
    let gap = STUB_M + 24.0;
    let mut g = grid_at(
        &[0.0, 200.0, 200.0 + gap, 400.0 + gap],
        &[0.0],
        3,
        &[(SIGNAL, 0)],
        false,
    );
    assert!((g.net.segments[STUB as usize].length_m - STUB_M).abs() < 1e-3);
    let turns = &mut g.net.junctions[SEAM].turns;
    if only_back {
        turns.retain(|t| t.to_segment != SegmentId(STUB));
    }
    // The way through from the seam: out of the short road's lane `k` its curve starts at `p`; the
    // turn back leaves there and comes back to the other side of the road.
    let mut lengths = embedded::LaneLengths::default();
    let ends: Vec<(u8, Vec3)> = turns
        .iter()
        .filter(|t| t.from_segment == SegmentId(STUB) && t.to_segment == SegmentId(LONG))
        .map(|t| (t.from_lane, t.curve.points[0]))
        .collect();
    assert_eq!(ends.len(), 3);
    for (k, p) in ends {
        let v = |x: f32, y: f32| Vec3 { x, y, z: p.z };
        let q = v(p.x, -p.y);
        let bulge = 4.0 / 3.0 * p.y.abs();
        lengths.turns.push(embedded::TurnLength {
            junction: SEAM as u32,
            turn: turns.len() as u32,
            length_m: 0.0,
        });
        turns.push(Turn {
            from_segment: SegmentId(STUB),
            from_direction: Direction::BToA,
            from_lane: k,
            to_segment: SegmentId(STUB),
            to_direction: Direction::AToB,
            to_lane: k,
            curve: Curve {
                points: [p, v(p.x - bulge, p.y), v(q.x - bulge, q.y), q],
            },
            length_m: std::f32::consts::PI * p.y.abs(),
        });
    }
    let mut c = Core::new(
        Config {
            tick_s: 2.0,
            max_vehicles: 8,
            ..Config::default()
        },
        Rules::lane3(SignalKind::Pressure),
    );
    c.p.flow_pack = flow_pack;
    c.build_embedded(&g.net, &lengths);
    c
}

fn car(
    id: TripId,
    segment: u32,
    direction: Direction,
    lane: u8,
    offset_m: f32,
    next: &[u32],
) -> VehicleImport {
    let mut vehicle = trip(0, 0, &[0], 6.0).vehicle;
    vehicle.front_m = 4.0;
    let mut route = embedded::Route::default();
    route.next[..next.len()].copy_from_slice(next);
    route.len = next.len() as u8;
    VehicleImport {
        key: VehicleKey {
            slot: id.0,
            stamp: 1,
        },
        trip: id,
        vehicle,
        place: Place::Road {
            segment,
            direction,
            lane,
            offset_m,
        },
        speed_m_s: 0.0,
        route,
        entering: false,
    }
}

/// The car on the short road bound for the long one, in lane 0.
fn ours() -> VehicleImport {
    car(OURS, STUB, Direction::BToA, 0, 0.0, &[LONG])
}

/// The car standing the other way, at the signal's red, in `lane`: its rear is not known.
fn theirs(lane: u8) -> VehicleImport {
    car(THEIRS, STUB, Direction::AToB, lane, 0.0, &[2])
}

fn lane_of(c: &Core, id: TripId) -> u32 {
    let i = c
        .veh
        .iter()
        .position(|v| v.phase == Phase::Driving && v.trip.trip == id)
        .expect("driving");
    c.veh[i].lane
}

/// Frames of 8 s with the signal red, the invariants checked at every tick.
fn frames(c: &mut Core, n: usize) {
    let red: Vec<ApproachLight> = (0..2)
        .map(|approach| ApproachLight {
            junction: SIGNAL as u32,
            approach,
            light: Light::Red,
            timer_s: 500.0,
        })
        .collect();
    for f in 0..n {
        c.begin_frame(&red, &[]);
        for _ in 0..4 {
            c.advance(SimDuration(2_000_000));
            c.check_invariants()
                .unwrap_or_else(|e| panic!("frame {f}: {e}"));
        }
    }
}

/// The turn back into lane `k` of the short road, and the way through out of lane 0.
fn back(c: &Core, k: u8) -> u32 {
    let to = c.net.lane_of(2 * STUB, k);
    *c.net
        .movements_of_lane(c.net.lane_of(2 * STUB + 1, k))
        .iter()
        .find(|&&m| c.net.movements[m as usize].to_lane == to)
        .expect("the turn back")
}

fn through(c: &Core) -> u32 {
    let to = c.net.lane_of(2 * LONG + 1, 0);
    *c.net
        .movements_of_lane(c.net.lane_of(2 * STUB + 1, 0))
        .iter()
        .find(|&&m| c.net.movements[m as usize].to_lane == to)
        .expect("the way through")
}

#[test]
fn a_car_on_the_short_road_does_not_shut_the_way_through() {
    for flow_pack in [0u8, 1] {
        for lane in [1u8, 2] {
            let mut c = core(flow_pack, false);
            let (m, b) = (through(&c), back(&c, lane));
            assert!(
                c.net.conflicts_of(m).contains(&b),
                "lane {lane}: the turn back lies across the way through"
            );
            let clock = c.clock();
            c.take_over(clock, &[ours(), theirs(lane)]);
            frames(&mut c, 1);
            let t = c.veh.iter().find(|v| v.trip.trip == THEIRS).unwrap();
            assert_ne!(t.flags & flag::EMB_REAR_UNKNOWN, 0, "its rear is not known");
            assert_eq!(t.rear_mov, NONE);
            assert_eq!(
                c.lists.occupants[b as usize], 0,
                "the turn back is not held"
            );
            // Its real ways in are: the seam's way through into its lane.
            let into = c.net.lane_of(2 * STUB, lane);
            let ways = c.net.movements_into(into).iter().filter(|&&x| x != b);
            for &x in ways {
                assert_eq!(c.lists.occupants[x as usize], 1, "the way in is held");
            }
            frames(&mut c, 9);
            assert_eq!(
                lane_of(&c, OURS),
                c.net.lane_of(2 * LONG + 1, 0),
                "flow {flow_pack}, lane {lane}: {:?}",
                c.why(OURS).map(|w| w.request)
            );
            assert_eq!(lane_of(&c, THEIRS), c.net.lane_of(2 * STUB, lane));
        }
    }
}

#[test]
fn a_full_road_ahead_is_still_refused_for_its_room() {
    for flow_pack in [0u8, 1] {
        for lane in [1u8, 2] {
            let mut c = core(flow_pack, false);
            // A car standing at the long road's start, which the host moves itself.
            let full = car(FULL, LONG, Direction::BToA, 0, 3.0, &[]);
            let clock = c.clock();
            c.take_over(clock, &[ours(), theirs(lane), full]);
            assert!(c.set_host_moved(FULL));
            for _ in 0..10 {
                frames(&mut c, 1);
                assert_eq!(
                    c.why(OURS).map(|w| w.request),
                    Some(TripRequest::Refused {
                        junction: SEAM as u32,
                        by: RefusedBy::Room
                    }),
                    "flow {flow_pack}, lane {lane}"
                );
            }
            assert_eq!(lane_of(&c, OURS), c.net.lane_of(2 * STUB + 1, 0));
        }
    }
}

/// Where the turn back is the only way into the lane, a rear not known is in it: it stays held.
#[test]
fn a_lane_with_no_other_way_in_still_holds_its_turn_back() {
    let mut c = core(0, true);
    let b = back(&c, 1);
    let clock = c.clock();
    c.take_over(clock, &[theirs(1)]);
    frames(&mut c, 1);
    assert_eq!(c.lists.occupants[b as usize], 1);
}
