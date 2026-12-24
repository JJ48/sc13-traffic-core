//! The road types of a vehicle's stop (CONTRACT 23.32 (h), 26.4), where the tests need the
//! step's own state:
//!
//! - The bits of a mask follow `Network::road_types`. A road of a new type, or the last of one
//!   gone, numbers them again; a vehicle kept through the rebuild with the same stop takes the
//!   new mask and plans under it (it kept the old one, which names other types).
//! - A plan from a head's lane leaves out the movements onto roads closed to the vehicle
//!   (CONTRACT 27.8, `head_skips`): a lane with no other is given up, not planned from again
//!   and again on its green.
//!
//! The network is Junction 67's (`tests/common/j67.rs`), its streetcar track the road closed to
//! a car.
use traffic_contract::{embedded::*, *};

use crate::rules::Rules;
use crate::state::flag;
use crate::{Config, Core};

#[path = "../tests/common/j67.rs"]
mod j67;

use Direction::BToA;

/// The new road type, first in the list.
const NEW: RoadTypeId = RoadTypeId(10);
/// The car's stop, on the avenue east of the signal.
const EAST: (u32, Direction, f32) = (j67::EAST_OUT, BToA, 100.0);

/// The network as the host lists it: with the road type `NEW` (the west avenue's far road is
/// the only one of it) or without.
fn network(with_new: bool) -> Network {
    let mut net = j67::network(true);
    if with_new {
        let west = net.road_types[1].clone();
        net.road_types.insert(0, RoadType { id: NEW, ..west });
        net.segments[j67::ix(j67::WEST_OUT) as usize].road_type = NEW;
    }
    net
}

/// What a car's pool admits (every type but the track's), as bits of `net`'s list.
fn car_mask(net: &Network) -> u64 {
    let types = net.road_types.iter().enumerate();
    types
        .filter(|(_, t)| t.id != RoadTypeId(j67::TYPES[2]))
        .fold(0, |m, (k, _)| m | 1 << k)
}

fn core(net: &Network) -> Core {
    let mut c = Core::new(Config::host_default(1, 256, 1), Rules::host_default());
    c.p.flow_pack = 1;
    c.p.s_queue = 2.0;
    c.set_own_routes(12);
    c.set_hold_arrivals(true);
    c.set_own_signals(&[j67::j67_ix(net)]);
    c.build_embedded(net, &j67::lengths(net));
    c.take_over(c.clock(), &[]);
    c
}

fn car(
    from: (u32, Direction, u8, f32),
    to: (u32, Direction, f32),
    road_types: u64,
) -> VehicleImport {
    VehicleImport {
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
            segment: j67::ix(from.0),
            direction: from.1,
            lane: from.2,
            offset_m: from.3,
        },
        speed_m_s: 0.0,
        route: Route {
            len: 0,
            stop: Some(Stop {
                segment: j67::ix(to.0),
                direction: to.1,
                offset_m: to.2,
                road_types,
                reach_before_m: 4.0,
                either_direction: false,
            }),
            ..Default::default()
        },
        entering: false,
    }
}

/// One frame of 2 s; the car's place and speed after it.
fn frame(c: &mut Core, put: Option<&VehicleImport>) -> Handback {
    c.begin_frame(&[], &[]);
    if let Some(v) = put {
        c.put(v).unwrap();
    }
    c.advance(SimDuration(2_000_000));
    c.check_invariants().unwrap();
    let (mut hb, mut rc) = (Vec::new(), Vec::new());
    c.handback(&mut hb);
    c.route_changes(&mut rc);
    hb[0]
}

fn slot(c: &Core) -> usize {
    c.veh.iter().position(|v| v.trip.trip.0 == 1).unwrap()
}

/// How the host gives a car's route again after a rebuild.
#[derive(Clone, Copy, Debug)]
enum Again {
    /// `set_route`, as the live host does.
    SetRoute,
    /// In a take-over's record equal to what the step handed out (a cache hit).
    TakeOver,
    /// In a take-over's record with another speed (a miss that keeps the car's plan).
    Miss,
}

const WAYS: [Again; 3] = [Again::SetRoute, Again::TakeOver, Again::Miss];

/// `c` built again on `net`, the car's stop given again with `road_types`: the car is kept.
fn rebuild(c: &mut Core, net: &Network, v: &VehicleImport, road_types: u64, how: Again) {
    c.build_embedded(net, &j67::lengths(net));
    let mut r = *v;
    r.route.stop.as_mut().unwrap().road_types = road_types;
    match how {
        Again::SetRoute => assert!(c.set_route(TripId(1), &r.route)),
        Again::TakeOver | Again::Miss => {
            let mut hb = Vec::new();
            c.handback(&mut hb);
            let miss = matches!(how, Again::Miss);
            (r.place, r.speed_m_s) = (hb[0].place, hb[0].speed_m_s);
            if miss {
                r.speed_m_s += 0.25;
            }
            let was = c.emb_stats();
            c.take_over(c.clock(), &[r]);
            let is = c.emb_stats();
            assert_eq!(is.cache_hits - was.cache_hits, u64::from(!miss));
            assert_eq!(is.own_plans_kept - was.own_plans_kept, u64::from(miss));
        }
    }
}

/// Whether the car comes to its stop within `secs`.
fn arrives(c: &mut Core, to: (u32, Direction, f32), secs: u32) -> bool {
    (0..secs / 2).any(|_| {
        let h = frame(c, None);
        matches!(h.place, Place::Road { segment, direction, offset_m, .. }
            if (segment, direction) == (j67::ix(to.0), to.1) && (offset_m - to.2).abs() < 6.0)
            && h.speed_m_s < 0.1
    })
}

#[test]
fn a_kept_car_takes_its_road_types_as_the_rebuilt_network_numbers_them() {
    // The first road of a new type, then the last of it gone.
    for (with_new, how) in [true, false].into_iter().flat_map(|n| WAYS.map(|w| (n, w))) {
        let (old, new) = (network(!with_new), network(with_new));
        let (m0, m1) = (car_mask(&old), car_mask(&new));
        assert_ne!(m0, m1);
        let v = car((762, BToA, 0, 40.0), EAST, m0);
        let mut c = core(&old);
        frame(&mut c, Some(&v));
        for _ in 0..4 {
            frame(&mut c, None);
        }
        let i = slot(&c);
        assert_eq!(c.emb.mask[i], m0);
        assert_eq!(c.veh[i].flags & flag::NEEDS_PLAN, 0);
        // The same network and the same types: nothing to plan.
        rebuild(&mut c, &old, &v, m0, how);
        assert_eq!(c.veh[slot(&c)].flags & flag::NEEDS_PLAN, 0);
        frame(&mut c, None);
        let i = slot(&c);
        c.veh[i].retry_tick = u64::MAX;
        rebuild(&mut c, &new, &v, m1, how);
        let i = slot(&c);
        assert_eq!(
            c.emb.mask[i], m1,
            "new type {with_new}, {how:?}: the old set"
        );
        assert_ne!(c.veh[i].flags & flag::NEEDS_PLAN, 0);
        assert_eq!(c.veh[i].retry_tick, 0);
        let plans = c.emb_stats().own_plans;
        frame(&mut c, None);
        assert_eq!(c.emb_stats().own_plans, plans + 1);
        assert!(arrives(&mut c, EAST, 900), "new type {with_new}, {how:?}");
        assert_eq!(c.emb_stats().own_unreachable, 0);
    }
}

#[test]
fn a_car_on_its_stops_road_takes_its_road_types_and_drives_on_to_its_stop() {
    let (old, new) = (network(false), network(true));
    let near = (762, BToA, 100.0);
    // On its way along the stop's road, and held at the stop.
    for (frames, how) in [2, 60].into_iter().flat_map(|n| WAYS.map(|w| (n, w))) {
        let v = car((762, BToA, 0, 40.0), near, car_mask(&old));
        let mut c = core(&old);
        frame(&mut c, Some(&v));
        let mut at = frame(&mut c, None);
        for _ in 0..frames {
            at = frame(&mut c, None);
        }
        assert_eq!(at.speed_m_s == 0.0, frames == 60);
        rebuild(&mut c, &new, &v, car_mask(&new), how);
        let i = slot(&c);
        assert_eq!(c.emb.mask[i], car_mask(&new));
        assert_eq!(c.veh[i].flags & flag::NEEDS_PLAN, 0);
        let plans = c.emb_stats().own_plans;
        assert!(arrives(&mut c, near, 200), "{frames} frames, {how:?}");
        assert_eq!(c.emb_stats().own_plans, plans);
    }
}

/// The side road's inner lane at the signal: `head_skips` for a car with `road_types` there, and
/// the bits of its movements onto the track. `only_track`: the lane has no other movement.
fn skips(only_track: bool, road_types: u64) -> (Option<u32>, u32) {
    let mut net = j67::network(true);
    if only_track {
        let track = SegmentId(j67::TRACK[0]);
        let j = j67::j67_ix(&net) as usize;
        net.junctions[j].turns.retain(|t| {
            (t.from_segment, t.from_lane) != (SegmentId(180), 0) || t.to_segment == track
        });
    }
    let mut c = core(&net);
    frame(&mut c, Some(&car((180, BToA, 0, 10.0), EAST, road_types)));
    let i = slot(&c);
    let lane = c.net.lane_of(j67::node(180, BToA) as u32, 0);
    let track = c.net.movements_of_lane(lane).iter().enumerate();
    let track = track.fold(0, |b, (q, &m)| {
        let to = c.net.movements[m as usize].to_lane;
        let on = c.net.lanes[to as usize].node == j67::node(j67::TRACK[0], BToA) as u32;
        b | u32::from(on) << q
    });
    assert_eq!(track.count_ones(), 1);
    (c.head_skips(i, lane), track)
}

#[test]
fn a_head_plans_over_no_movement_onto_a_road_closed_to_it() {
    let car = !j67::TRACK_BIT;
    // The lane has other movements: the one onto the track is left out, for a car only.
    let (s, track) = skips(false, car);
    assert_eq!(s.expect("movements left") & track, track);
    let (s, track) = skips(false, u64::MAX);
    assert_eq!(s.expect("movements left") & track, 0);
    // It leads onto the track only: nothing to plan from there, for a car.
    assert_eq!(skips(true, car).0, None);
    assert_eq!(skips(true, u64::MAX).0, Some(0));
}

/// A car in the lane that leads onto the track only, up to at its line, is planned over the lane
/// beside it and gets to its stop. Planned from its lane, it found no route and stood on its
/// green for good.
#[test]
fn a_car_in_a_lane_onto_a_closed_road_only_gets_out() {
    let mut net = j67::network(true);
    let track = SegmentId(j67::TRACK[0]);
    let j = j67::j67_ix(&net) as usize;
    net.junctions[j]
        .turns
        .retain(|t| (t.from_segment, t.from_lane) != (SegmentId(180), 0) || t.to_segment == track);
    for x in [2.0, 7.0, 12.5] {
        let mut c = core(&net);
        let v = car((180, BToA, 0, x), EAST, !j67::TRACK_BIT);
        frame(&mut c, Some(&v));
        assert!(arrives(&mut c, EAST, 900), "from {x} m");
        assert_eq!(c.emb_stats().own_unreachable, 0);
    }
}
