//! v1.0 J67: what counts as a plain two-leg seam (`Net::build_seams`), and what stays a junction.
#[path = "common/j67.rs"]
mod j67;

use traffic_contract::{embedded::*, *};
use traffic_core::rules::{Rules, NONE};
use traffic_core::{Config, Core};

use Direction::{AToB, BToA};

/// The junction between 181 and 180, behind Junction 67's short approach.
const N178: u32 = 178;
/// A side street of the tests, into `N178`.
const STREET: u32 = 9000;

fn core(net: &Network, own_signal: bool) -> Core {
    let mut c = Core::new(Config::host_default(1, 1024, 1), Rules::host_default());
    c.p.flow_pack = 1;
    c.p.s_queue = 2.0;
    c.p.own_plan_budget = 256;
    c.set_own_routes(12);
    c.set_hold_arrivals(true);
    if own_signal {
        c.set_own_signals(&[j67::j67_ix(net)]);
    }
    c.build_embedded(net, &j67::lengths(net));
    c.take_over(c.clock(), &[]);
    c
}

fn at(net: &mut Network, id: u32) -> &mut Junction {
    net.junctions.iter_mut().find(|j| j.id.0 == id).expect("id")
}

/// The seam movements of junction `id`, as (from segment, to segment, lane).
fn seams(c: &Core, id: u32) -> Vec<(u32, u32, u8)> {
    let net = &c.net;
    let seg = |l: u32| net.segment_ids[(net.lanes[l as usize].node / 2) as usize];
    let mut v: Vec<_> = net
        .movements
        .iter()
        .zip(&net.mov_seam)
        .filter(|(m, &s)| s && net.junction_ids[m.junction as usize] == id)
        .map(|(m, _)| {
            let lane = net.lanes[m.from_lane as usize].lane_no;
            assert_eq!(lane, net.lanes[m.to_lane as usize].lane_no);
            (seg(m.from_lane), seg(m.to_lane), lane)
        })
        .collect();
    v.sort_unstable();
    v
}

/// `N178` with a third leg: a side street, joined to both roads (a T).
fn with_street() -> Network {
    let mut net = j67::network(true);
    let mut s = net.segments[j67::ix(181) as usize].clone();
    let end = net.junctions.iter().find(|j| j.id.0 == N178).expect("n178");
    let p = end.position;
    let far = Vec3 {
        x: p.x + 90.0,
        y: p.y + 70.0,
        z: 0.0,
    };
    let mix = |t: f32| Vec3 {
        x: p.x + (far.x - p.x) * t,
        y: p.y + (far.y - p.y) * t,
        z: 0.0,
    };
    s.id = SegmentId(STREET);
    s.junction_a = JunctionId(N178);
    s.junction_b = JunctionId(9001);
    s.curve = Curve {
        points: [p, mix(1.0 / 3.0), mix(2.0 / 3.0), far],
    };
    s.length_m = 114.0;
    for (k, x) in s.arc_length_at_param.iter_mut().enumerate() {
        *x = 11.4 * k as f32;
    }
    for l in &mut s.lanes_a_to_b {
        (l.start_param, l.stop_param) = (0.05, 1.0);
    }
    for l in &mut s.lanes_b_to_a {
        (l.start_param, l.stop_param) = (1.0, 0.05);
    }
    net.segments.push(s);
    let j = at(&mut net, N178);
    j.legs.push(Leg {
        segment: SegmentId(STREET),
        end: SegmentEnd::A,
        heading_deg: 45.0,
    });
    j.approaches.push(Approach {
        segment: SegmentId(STREET),
        end: SegmentEnd::A,
        control: Control::Uncontrolled,
        signal_group: None,
    });
    // Its turns: the seam's own, bent to and from the street.
    let own = j.turns.clone();
    for t in own.iter().filter(|t| t.from_segment != t.to_segment) {
        let mut from = t.clone();
        (from.from_segment, from.from_direction) = (SegmentId(STREET), BToA);
        from.curve.points[0] = mix(0.05);
        from.curve.points[1] = mix(0.03);
        from.length_m = 6.0;
        let mut to = t.clone();
        (to.to_segment, to.to_direction) = (SegmentId(STREET), AToB);
        to.curve.points[3] = mix(0.05);
        to.curve.points[2] = mix(0.03);
        to.length_m = 6.0;
        j.turns.push(from);
        j.turns.push(to);
    }
    net.junctions.push(Junction {
        id: JunctionId(9001),
        position: far,
        legs: vec![Leg {
            segment: SegmentId(STREET),
            end: SegmentEnd::B,
            heading_deg: 0.0,
        }],
        approaches: vec![Approach {
            segment: SegmentId(STREET),
            end: SegmentEnd::B,
            control: Control::Uncontrolled,
            signal_group: None,
        }],
        signal: None,
        turns: Vec::new(),
    });
    net
}

#[test]
fn a_seam_joins_two_roads_and_nothing_else() {
    let net = j67::network(true);
    let c = core(&net, true);
    // Straight on, both ways, every lane; not the turns back.
    assert_eq!(
        seams(&c, N178),
        [(180, 181, 0), (180, 181, 1), (181, 180, 0), (181, 180, 1)]
    );
    // Not the junction itself, nor the dead end.
    assert!(seams(&c, j67::J67).is_empty());
    assert!(seams(&c, 244).is_empty());
    for (l, &m) in c.net.seam_into.iter().enumerate() {
        assert!(m == NONE || c.net.movements[m as usize].to_lane as usize == l);
    }
    assert_eq!(
        c.net.seam_into.iter().filter(|&&m| m != NONE).count(),
        c.net.mov_seam.iter().filter(|&&s| s).count()
    );

    // A control on either leg: somebody waits there for a reason.
    for control in [
        Control::AllWayStop,
        Control::Yield,
        Control::Priority,
        Control::Merge,
    ] {
        let mut net = j67::network(true);
        at(&mut net, N178).approaches[0].control = control;
        assert!(seams(&core(&net, true), N178).is_empty(), "{control:?}");
    }
    // A lane that ends there: two streams merge.
    let mut net = j67::network(true);
    for t in &mut at(&mut net, N178).turns {
        if t.from_segment.0 == 181 && t.to_segment.0 == 180 {
            t.to_lane = 0;
        }
    }
    let s = seams(&core(&net, true), N178);
    assert!(!s.iter().any(|x| x.0 == 181), "{s:?}");
    // A lane with two ways on.
    let mut net = j67::network(true);
    let j = at(&mut net, N178);
    let mut t = j
        .turns
        .iter()
        .find(|t| (t.from_segment.0, t.from_lane, t.to_segment.0) == (181, 0, 180));
    let mut t = t.take().expect("turn").clone();
    t.to_lane = 1;
    j.turns.push(t);
    let s = seams(&core(&net, true), N178);
    assert!(!s.iter().any(|x| x.0 == 181), "{s:?}");
    // A third road.
    assert!(seams(&core(&with_street(), true), N178).is_empty());
}

fn car(id: u32, from: (u32, Direction, u8, f32), to: (u32, u32, Direction, f32)) -> VehicleImport {
    let ix = |s: u32| if s == STREET { to.0 } else { j67::ix(s) };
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
            segment: ix(from.0),
            direction: from.1,
            lane: from.2,
            offset_m: from.3,
        },
        speed_m_s: 2.0,
        route: Route {
            len: 0,
            stop: Some(Stop {
                segment: ix(to.1),
                direction: to.2,
                offset_m: to.3,
                road_types: u64::MAX,
                reach_before_m: 4.0,
                either_direction: false,
            }),
            ..Default::default()
        },
        entering: false,
    }
}

/// Puts `car` where there is room at its lane's start.
fn put(c: &mut Core, v: &VehicleImport) -> bool {
    let Place::Road {
        segment,
        direction,
        lane,
        offset_m,
    } = v.place
    else {
        unreachable!()
    };
    let l = c
        .net
        .lane_of(segment * 2 + u32::from(direction == BToA), lane);
    let clear = c.lists.lane(l).iter().all(|&x| {
        let u = &c.veh[x as usize];
        u.lane != l || u.s - u.trip.vehicle.length_m > offset_m + 8.0
    });
    clear && c.put(v).is_ok()
}

/// The seam made a T by a side street: the junction keeps clear as every other does. The signal
/// is held against the queue half of the time; no car ever stands in the T's box, nor in the
/// signal's, with no room beyond it, and the cars of the street get through.
#[test]
fn a_real_junction_is_kept_clear() {
    let net = with_street();
    let street = net.segments.len() as u32 - 1;
    let mut c = core(&net, true);
    let real = |j: u32| [N178, j67::J67].contains(&net.junctions[j as usize].id.0);
    let (mut id, mut stands, mut full, mut from_street) = (1u32, 0u32, 0u32, 0u32);
    let mut hb = Vec::new();
    for t in 0..3000u32 {
        c.begin_frame(&[], &[]);
        for h in &hb {
            let h: &Handback = h;
            if let Place::Road {
                segment, offset_m, ..
            } = h.place
            {
                let out = segment == j67::ix(j67::EAST_OUT) || segment == j67::ix(j67::WEST_OUT);
                if out && offset_m > 60.0 {
                    from_street += u32::from(h.trip.0.is_multiple_of(3));
                    c.take_off(h.trip);
                }
            }
        }
        if t % 3 == 0 {
            let (seg, to) = if id % 3 == 0 {
                (STREET, j67::EAST_OUT)
            } else {
                (
                    762,
                    if id % 2 == 0 {
                        j67::EAST_OUT
                    } else {
                        j67::WEST_OUT
                    },
                )
            };
            let v = car(
                id,
                (seg, BToA, (id % 2) as u8, 7.0),
                (street, to, BToA, 140.0),
            );
            id += u32::from(put(&mut c, &v) || t % 9 == 0);
        }
        c.advance(SimDuration(2_000_000));
        c.check_invariants()
            .unwrap_or_else(|e| panic!("t {t}: {e}"));
        stands += j67::box_stands(&c, real);
        let short = c.net.lane_of(j67::node(180, BToA) as u32, 0);
        full += u32::from(
            traffic_core::junction::free_at_start(&c.net, &c.veh, &c.lists, short) < 5.78,
        );
        hb.clear();
        c.handback(&mut hb);
    }
    assert!(full > 300, "the short road was full on {full} ticks only");
    assert!(from_street > 50, "{from_street} cars of the street through");
    assert_eq!(stands, 0);
}

/// A stream over the seam into a road that stays full (its first car leaves every 24 s) gives the
/// car that turns back into that road its turn. A route turns back at a seam only when the road
/// beyond it is closed to the car: that road has a type of its own here.
#[test]
fn a_turn_back_at_a_seam_is_not_starved() {
    let mut net = j67::network(true);
    let beyond = j67::ix(180) as usize;
    let mut ty = net
        .road_types
        .iter()
        .find(|r| r.id == net.segments[beyond].road_type);
    let mut ty = ty.take().expect("type").clone();
    ty.id = RoadTypeId(9);
    let closed = !(1u64 << net.road_types.len());
    net.road_types.push(ty);
    net.segments[beyond].road_type = RoadTypeId(9);
    let mut c = core(&net, true);
    let back = 1_000_000;
    let (mut id, mut given, mut done, mut left) = (1u32, None, None, 0u32);
    let mut hb = Vec::new();
    for t in 0..2500u32 {
        c.begin_frame(&[], &[]);
        for h in &hb {
            let h: &Handback = h;
            if let Place::Road {
                segment,
                direction: AToB,
                offset_m,
                ..
            } = h.place
            {
                if segment == j67::ix(181) && h.trip.0 == back {
                    done = done.or(Some(t));
                }
                if segment == j67::ix(762) && offset_m > 60.0 && t >= left + 12 {
                    left = t;
                    c.take_off(h.trip);
                }
            }
        }
        if t % 3 == 0 {
            let lane = (id % 2) as u8;
            let from = if lane == 0 {
                (258, AToB, 0, 7.0)
            } else {
                (257, AToB, 2, 7.0)
            };
            let v = car(id, from, (0, 762, AToB, 140.0));
            id += u32::from(put(&mut c, &v));
        }
        if t >= 500 && given.is_none() {
            let mut v = car(back, (181, BToA, 0, 30.0), (0, 181, AToB, 60.0));
            v.route.stop.as_mut().expect("stop").road_types = closed;
            given = put(&mut c, &v).then_some(t);
        }
        if done.is_some() {
            break;
        }
        c.advance(SimDuration(2_000_000));
        c.check_invariants()
            .unwrap_or_else(|e| panic!("t {t}: {e}"));
        hb.clear();
        c.handback(&mut hb);
    }
    let (g, d) = (given.expect("given"), done.expect("never turned back"));
    assert!(d - g < 400, "{} s", 2 * (d - g));
}
