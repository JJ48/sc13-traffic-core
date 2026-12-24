//! S11: entries on red.
//!
//! (d) CONTRACT 23.24: past the line means the front is beyond the lane's end, or the vehicle
//! is moving and cannot stop before the lane's end within its type's braking; a vehicle
//! standing anywhere on the lane obeys the light. The host's case: a vehicle standing 0.47 m
//! before the end of a signalled lane, speed 0, taken over cold (no cache), the light red for
//! four frames and then green. It stands through the red and goes on the green; the same at
//! 0.2 m and at 0.0 m.
mod common;
#[path = "../../traffic-bench/examples/e1/host.rs"]
mod host;

use common::*;
use host::*;
use traffic_contract::embedded::{
    ApproachLight, Clock, EmbeddedStep, Route, VehicleImport, VehicleKey, MAX_NEXT,
};
use traffic_contract::*;
use traffic_core::net::{Net, NetParams};
use traffic_core::rules::{Rules, SignalKind, NONE};
use traffic_core::{Config, Core};

/// No vehicle is put inside a frame.
struct NoPuts;
impl PutSource for NoPuts {
    fn puts(&mut self, _: usize, _: f64, _: &mut Vec<VehicleImport>) {}
    fn results(&mut self, _: &[VehicleImport], _: &[bool], _: f64) {}
}

/// The vectors' test city and its host (seats chosen as at one minute).
fn city_host() -> (Network, EmbHost) {
    let mut g = grid(5, 4, 150.0, 2, &[(1, 1), (3, 2)], false);
    add_lots(&mut g.net, 2);
    let groups = g.net.seat_groups.len() as u32;
    let trips: Vec<TripSpec> = (0..1200u32)
        .map(|k| {
            trip(
                k,
                (k * 7919) % groups,
                &[(k * 104_729 + 13) % groups, (k * 31) % groups],
                5.0,
            )
        })
        .collect();
    let created_s = (0..trips.len()).map(|k| k as f64 * 0.5).collect();
    let day = HostDay {
        trips,
        created_s,
        initial_free: vec![50; groups as usize],
        seat_events: Vec::new(),
    };
    let net = g.net;
    let mut host = EmbHost::new(&net, day);
    host.inputs_until(600.0);
    host.choose_seats(600.0);
    (net, host)
}

fn place_on(net: &Net, lane: u32, s: f32) -> Place {
    let node = net.lanes[lane as usize].node;
    Place::Road {
        segment: net.node_segment[node as usize],
        direction: if node.is_multiple_of(2) {
            Direction::AToB
        } else {
            Direction::BToA
        },
        lane: net.lanes[lane as usize].lane_no,
        offset_m: s,
    }
}

/// A route that starts with `first` and goes on by the host's table toward trip `k`'s target.
fn route_via(host: &mut EmbHost, k: usize, first: u32) -> Route {
    let mut r = Route::default();
    r.next[0] = host.net.node_segment[first as usize];
    r.len = 1;
    let rest = host.route_from(k as u32, first, 0.0, false);
    for &s in rest.next_segments() {
        if r.len as usize >= MAX_NEXT {
            break;
        }
        r.next[r.len as usize] = s;
        r.len += 1;
    }
    r.stop = rest.stop;
    r
}

/// Where the vehicle is after each frame: on the lane at an offset, or elsewhere.
#[derive(Debug, Clone, Copy, PartialEq)]
enum At {
    Lane(f32),
    Elsewhere,
    Gone,
}

/// The host's case at `before_end` metres before the lane's end: where the vehicle is after
/// each of 12 frames of 8 s (ticks of 1 s), red for the first four, then green; and the
/// step's own count of crossings on red.
fn red_line_case(before_end: f32) -> (Vec<At>, u64) {
    let (net, mut host) = city_host();
    let n = Net::build(
        &net,
        &NetParams {
            lots: true,
            ..Default::default()
        },
    );
    let signalled = |l: u32| {
        let j = n.lanes[l as usize].junction;
        j != NONE && n.junctions[j as usize].signal != NONE
    };
    let lane_q = (0..n.lanes.len() as u32)
        .find(|&l| {
            let ln = &n.lanes[l as usize];
            !ln.is_box()
                && !ln.is_lot()
                && ln.length > 120.0
                && signalled(l)
                && !n.movements_of_lane(l).is_empty()
        })
        .expect("a long signalled lane");
    let ll = n.lanes[lane_q as usize].length;
    let jq = n.lanes[lane_q as usize].junction;
    let mq = n.movements_of_lane(lane_q)[0];
    let to_q = n.lanes[n.movements[mq as usize].to_lane as usize].node;
    let k = (0..host.trips().len())
        .find(|&k| host.route_from(k as u32, to_q, 0.0, false).len > 0)
        .expect("a trip through the lane");
    let t = host.trips()[k];
    let rec = VehicleImport {
        key: VehicleKey {
            slot: k as u32,
            stamp: 1,
        },
        trip: t.trip,
        vehicle: t.vehicle,
        place: place_on(&n, lane_q, ll - before_end),
        speed_m_s: 0.0,
        route: route_via(&mut host, k, to_q),
        entering: false,
    };
    let here = place_on(&n, lane_q, 0.0);
    let mut c = Core::new(
        Config {
            tick_s: 1.0,
            threads: 1,
            max_vehicles: 64,
            ..Config::default()
        },
        Rules::lane3(SignalKind::Pressure),
    );
    c.build_embedded(&net, &host.lane_lengths());
    c.take_over(Clock::default(), &[rec]);
    let mut fin = FrameIn::default();
    let mut out = FrameOut::default();
    let mut at = Vec::new();
    for f in 0..12u32 {
        fin.t = f as f64 * 8.0;
        fin.dt = SimDuration::from_secs_f64(8.0);
        fin.routes.clear();
        fin.lights.clear();
        host.lights(fin.t, &mut fin.lights);
        for l in fin.lights.iter_mut().filter(|l| l.junction == jq) {
            *l = if f < 4 {
                ApproachLight {
                    light: Light::Red,
                    timer_s: f32::NAN,
                    ..*l
                }
            } else {
                ApproachLight {
                    light: Light::Green,
                    timer_s: 60.0,
                    ..*l
                }
            };
        }
        run_frame(
            &mut c,
            &fin,
            Drive::Ticks,
            1_000_000,
            &mut NoPuts,
            &mut out,
            &mut |_| {},
        );
        at.push(match out.hb.iter().find(|h| h.trip == t.trip) {
            None => At::Gone,
            Some(h) => match (h.place, here) {
                (
                    Place::Road {
                        segment,
                        direction,
                        lane,
                        offset_m,
                    },
                    Place::Road {
                        segment: s0,
                        direction: d0,
                        lane: l0,
                        ..
                    },
                ) if segment == s0 && direction == d0 && lane == l0 => At::Lane(offset_m),
                _ => At::Elsewhere,
            },
        });
    }
    (at, c.output().stats.red_crossings)
}

#[test]
fn standing_before_the_lane_end_waits_for_the_green() {
    for d in [0.47f32, 0.2, 0.0] {
        let (at, red) = red_line_case(d);
        println!("{d} m before the lane's end: {at:?}; crossings on red {red}");
        for (f, a) in at[..4].iter().enumerate() {
            assert!(
                matches!(a, At::Lane(s) if *s > 0.0),
                "{d} m: frame {f} of the red: {a:?} ({at:?})"
            );
        }
        assert_eq!(red, 0, "{d} m: crossings on red ({at:?})");
        assert!(
            at[4..].iter().any(|a| !matches!(a, At::Lane(_))),
            "{d} m: never went on the green ({at:?})"
        );
    }
}
