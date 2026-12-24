//! v1.0 (road types): no route goes from an open road onto a closed one; a vehicle the host puts
//! on a closed road leaves it over the fewest closed roads there are (`RoadGraph::entry_s`).
//!
//! The network is Junction 67's (`common/j67.rs`): the streetcar track (type 53) `L261 → L260 →
//! L259 → L178` runs from the signal to the depot's dead end `n244`, in the signal's own group.
#[path = "common/j67.rs"]
mod j67;

use traffic_contract::{embedded::*, *};
use traffic_core::rules::Rules;
use traffic_core::{Config, Core};

use Direction::{AToB, BToA};

/// The track, from the signal to the depot.
const TRACK: [u32; 4] = [261, 260, 259, 178];
/// A car pool's road types: all but the track's. A streetcar pool's: the track's too.
const CAR: u64 = !j67::TRACK_BIT;
const TRAM: u64 = u64::MAX;

fn on_track(segment: u32) -> bool {
    TRACK.iter().any(|&t| j67::ix(t) == segment)
}

fn core(net: &Network, plan: bool) -> Core {
    let mut c = Core::new(Config::host_default(1, 256, 1), Rules::host_default());
    c.p.flow_pack = 1;
    c.p.s_queue = 2.0;
    c.p.own_plan_budget = 256;
    if plan {
        c.lane_plan = Some(j67::plan());
    }
    c.set_own_routes(12);
    c.set_hold_arrivals(true);
    c.set_own_signals(&[j67::j67_ix(net)]);
    c.build_embedded(net, &j67::lengths(net));
    c.take_over(c.clock(), &[]);
    c
}

/// A car at `from` (segment, direction, lane, offset) with a stop on `to`, given no next road.
fn car(
    id: u32,
    from: (u32, Direction, u8, f32),
    to: (u32, Direction, f32),
    types: u64,
) -> VehicleImport {
    VehicleImport {
        key: VehicleKey { slot: id, stamp: 1 },
        trip: TripId(id),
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
                road_types: types,
                reach_before_m: 4.0,
                either_direction: false,
            }),
            ..Default::default()
        },
        entering: false,
    }
}

/// The segments a car was on, in order, and whether it came to its stop.
type Trip = (Vec<u32>, bool);

/// Runs until every car has come to its stop or `secs` pass. Per car: the segments it was on,
/// in order, and whether it came to its stop. Every route handed back is checked: once on an
/// open road, no closed one after it.
fn run(
    c: &mut Core,
    cars: &[VehicleImport],
    secs: u32,
    closed: impl Fn(u32, u32) -> bool,
) -> Vec<Trip> {
    let mut out: Vec<Trip> = vec![(Vec::new(), false); cars.len()];
    let find = |t: TripId| cars.iter().position(|v| v.trip == t).expect("trip");
    let (mut hb, mut rc) = (Vec::new(), Vec::new());
    for t in 0..secs / 2 {
        c.begin_frame(&[], &[]);
        for v in cars.iter().filter(|_| t == 0) {
            c.put(v).unwrap();
        }
        c.advance(SimDuration(2_000_000));
        c.check_invariants()
            .unwrap_or_else(|e| panic!("t {t}: {e}"));
        rc.clear();
        c.route_changes(&mut rc);
        for r in &rc {
            let next = &r.next[..usize::from(r.len)];
            for w in next.windows(2) {
                assert!(
                    closed(r.trip.0, w[0]) || !closed(r.trip.0, w[1]),
                    "trip {}: a route from an open road onto a closed one: {next:?}",
                    r.trip.0
                );
            }
        }
        hb.clear();
        c.handback(&mut hb);
        for h in &hb {
            let k = find(h.trip);
            let Place::Road {
                segment,
                direction,
                offset_m,
                ..
            } = h.place
            else {
                continue;
            };
            if out[k].0.last() != Some(&segment) {
                out[k].0.push(segment);
            }
            let stop = cars[k].route.stop.expect("stop");
            out[k].1 |= (segment, direction) == (stop.segment, stop.direction)
                && (offset_m - stop.offset_m).abs() < 6.0
                && h.speed_m_s < 0.1;
        }
        if out.iter().all(|x| x.1) {
            break;
        }
    }
    out
}

/// The track without the turns back at its plain seams: only the dead end turns a car round.
fn dead_end_only(track_open: bool) -> Network {
    let mut net = j67::network(track_open);
    for j in &mut net.junctions {
        if j.id.0 != j67::J67 && j.legs.len() == 2 {
            j.turns
                .retain(|t| t.from_segment != t.to_segment || !TRACK.contains(&t.from_segment.0));
        }
    }
    net
}

const EAST: (u32, Direction, f32) = (j67::EAST_OUT, BToA, 100.0);
const WEST: (u32, Direction, f32) = (j67::WEST_OUT, BToA, 100.0);
const SIDE: (u32, Direction, f32) = (762, AToB, 100.0);

#[test]
fn a_car_on_the_track_leaves_it_and_reaches_its_stop() {
    // Every road of the track, both ways, to each side of the junction; the track of a type a
    // streetcar pool admits (closed to the car by its mask) or that no pool does.
    for open in [true, false] {
        for (name, net) in [("", j67::network(open)), ("dead end", dead_end_only(open))] {
            for seg in TRACK {
                for dir in [AToB, BToA] {
                    let mut c = core(&net, true);
                    for (k, to) in [EAST, WEST, SIDE].into_iter().enumerate() {
                        let v = car(k as u32 + 1, (seg, dir, 0, 4.0), to, CAR);
                        let r = run(&mut c, &[v], 900, |_, s| on_track(s));
                        let (path, there) = &r[0];
                        let what = format!("open {open} {name} {seg} {dir:?} to {to:?}: {path:?}");
                        assert!(there, "{what}: not at its stop");
                        let out = path.iter().position(|&s| !on_track(s)).expect("out");
                        assert!(!path[out..].iter().any(|&s| on_track(s)), "{what}: back on");
                        // Toward the signal: straight out, no road of the track twice.
                        let toward = TRACK.iter().position(|&t| t == seg).unwrap();
                        if dir == AToB {
                            assert!(out <= toward + 1, "{what}");
                        } else if name.is_empty() {
                            // Away from it: round at the first seam, or the one after (a head
                            // at its line plans no turn back there, CONTRACT 27.8).
                            assert!(out <= toward + 3, "{what}");
                        } else {
                            assert!(path.contains(&j67::ix(178)), "{what}");
                        }
                        c.take_off(TripId(k as u32 + 1));
                    }
                    assert!(c.emb_stats().own_start_closed > 0);
                    assert_eq!(c.emb_stats().own_unreachable, 0);
                }
            }
        }
    }
}

#[test]
fn no_car_goes_onto_the_track_and_a_streetcar_does() {
    // A stop behind it on its own avenue: the way round over the depot's dead end is the only
    // one with no turn back at a node with another exit, so a car whose types have the track
    // takes it (as every car did with every type open).
    let net = j67::network(true);
    let cars = |types| {
        let mut v = Vec::new();
        for (k, (from, to)) in [
            ((257, AToB, 1, 6.0), (257, BToA, 40.0)),
            ((258, AToB, 1, 6.0), (258, BToA, 40.0)),
            ((180, BToA, 0, 6.0), (180, AToB, 12.0)),
            ((762, BToA, 1, 40.0), EAST),
            ((762, BToA, 0, 40.0), WEST),
        ]
        .into_iter()
        .enumerate()
        {
            v.push(car(k as u32 + 1, from, to, types));
        }
        v
    };
    let mut c = core(&net, false);
    let r = run(&mut c, &cars(CAR), 3000, |_, s| on_track(s));
    for (path, there) in &r {
        assert!(there, "{path:?}");
        assert!(!path.iter().any(|&s| on_track(s)), "{path:?}");
    }
    assert_eq!(c.emb_stats().own_start_closed, 0);
    let mut c = core(&net, false);
    let r = run(&mut c, &cars(TRAM), 3000, |_, _| false);
    assert!(r.iter().all(|x| x.1), "{r:?}");
    assert!(r.iter().any(|x| x.0.iter().any(|&s| on_track(s))), "{r:?}");
    // A stop on the track itself.
    let mut c = core(&net, false);
    let v = car(1, (762, BToA, 0, 40.0), (178, BToA, 40.0), TRAM);
    let r = run(&mut c, &[v], 1500, |_, _| false);
    assert!(r[0].1, "{r:?}");
    assert!(on_track(*r[0].0.last().unwrap()));
}

/// The routes out of a closed road, the same bits on every platform (pinned: 64-bit and 32-bit
/// builds both have to give these).
#[test]
fn the_way_out_gives_the_same_bits_on_every_platform() {
    let mut c = core(&dead_end_only(true), true);
    let cars = [
        car(1, (261, BToA, 0, 4.0), EAST, CAR),
        car(2, (259, AToB, 0, 4.0), WEST, CAR),
        car(3, (178, BToA, 0, 4.0), SIDE, CAR),
    ];
    let mut bits = 0u64;
    for t in 0..150 {
        c.begin_frame(&[], &[]);
        for v in cars.iter().filter(|_| t == 0) {
            c.put(v).unwrap();
        }
        c.advance(SimDuration(2_000_000));
        bits = (bits ^ c.state_hash()).wrapping_mul(0x0100_0000_01b3);
    }
    println!("bits {bits:#018x}");
    assert!(c.emb_stats().own_start_closed > 0);
    assert_eq!(bits, 0xd355_8faf_6bcf_985f);
}

#[test]
fn a_stop_on_a_closed_road_is_reached_from_it_only() {
    let net = j67::network(true);
    let stop = (178, BToA, 60.0);
    // From the avenue: no route, and the car is never sent there.
    let mut c = core(&net, false);
    let v = car(1, (257, AToB, 1, 6.0), stop, CAR);
    let r = run(&mut c, &[v], 300, |_, s| on_track(s));
    assert!(!r[0].1 && !r[0].0.iter().any(|&s| on_track(s)), "{r:?}");
    assert!(c.emb_stats().own_unreachable > 0 && c.emb_stats().own_stop_closed > 0);
    // From the track: along it.
    let mut c = core(&net, false);
    let v = car(1, (260, BToA, 0, 6.0), stop, CAR);
    let r = run(&mut c, &[v], 600, |_, _| false);
    assert!(r[0].1, "{r:?}");
}
