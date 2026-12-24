//! CONTRACT 23.33: a vehicle let go from past its line does not wait for a vehicle the host has
//! behind it, although the step's own lists have that one's front in the box ahead.
//!
//! The case is one seen in a host: a road of 14.99 m whose lane stops at 3.30 m, a junction with a
//! box of 24.0 m. The first vehicle (6.4 m) stands 9.29 m along the road, so its front is 10.29 m
//! past the line. The second (6.0 m) stands 1.84 m along the same lane and is moving, so the step
//! carries its front 2.54 m into the box. The host lets no vehicle pass the one ahead of it on its
//! lane; the step braked the first one for the second. Each waited for the other for ever, and the
//! first one's grant kept the junction shut.
mod common;

use common::*;
use traffic_contract::embedded::{self, EmbeddedStep, Handback, VehicleImport, VehicleKey};
use traffic_contract::*;
use traffic_core::rules::{Rules, SignalKind};
use traffic_core::state::{flag, Phase, Veh};
use traffic_core::{Config, Core};

const LANE_M: f32 = 3.30;
const BOX_M: f32 = 23.998;
/// The host's gap between two vehicles of one lane, front to rear.
const GAP_M: f32 = 3.0;
const FIRST: TripId = TripId(15);
const SECOND: TripId = TripId(8);

/// Three junctions in a row, one lane each way; the first road's lane is 3.30 m, the box 24.0 m.
fn core(flow_pack: u8) -> Core {
    let g = grid(3, 1, 150.0, 1, &[], false);
    let turn = g.net.junctions[1]
        .turns
        .iter()
        .position(|t| t.from_segment == SegmentId(0) && t.to_segment == SegmentId(1))
        .expect("the way through");
    let lengths = embedded::LaneLengths {
        roads: vec![embedded::RoadLaneLength {
            segment: 0,
            direction: Direction::AToB,
            lane: 0,
            length_m: LANE_M,
        }],
        turns: vec![embedded::TurnLength {
            junction: 1,
            turn: turn as u32,
            length_m: BOX_M,
        }],
    };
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

fn road(offset_m: f32) -> Place {
    Place::Road {
        segment: 0,
        direction: Direction::AToB,
        lane: 0,
        offset_m,
    }
}

fn car(id: TripId, length_m: f32, front_m: f32, place: Place, speed_m_s: f32) -> VehicleImport {
    let mut vehicle = trip(0, 0, &[0], length_m).vehicle;
    vehicle.front_m = front_m;
    let mut route = embedded::Route::default();
    route.next[0] = 1;
    route.len = 1;
    VehicleImport {
        key: VehicleKey {
            slot: id.0,
            stamp: 1,
        },
        trip: id,
        vehicle,
        place,
        speed_m_s,
        route,
        entering: false,
    }
}

fn first() -> VehicleImport {
    car(FIRST, 6.4, 4.3, road(9.29), 0.0)
}

fn second(place: Place) -> VehicleImport {
    car(SECOND, 6.0, 4.0, place, 1.2)
}

fn veh(c: &Core, id: TripId) -> &Veh {
    c.veh
        .iter()
        .find(|v| v.phase == Phase::Driving && v.trip.trip == id)
        .expect("driving")
}

/// Metres from the first road's start along the way through.
fn along(p: Place) -> f32 {
    match p {
        Place::Road {
            segment: 0,
            offset_m,
            ..
        } => offset_m,
        Place::Box { offset_m, .. } => LANE_M + offset_m,
        Place::Road { offset_m, .. } => LANE_M + BOX_M + offset_m,
        _ => panic!("not on the way through"),
    }
}

fn place_at(c: &Core, x: f32) -> Place {
    if x <= LANE_M {
        return road(x);
    }
    let m = c.net.movements_of_lane(c.net.lane_of(0, 0))[0];
    let m = c.net.movements[m as usize];
    if x <= LANE_M + BOX_M {
        Place::Box {
            junction: m.junction,
            turn: m.turn,
            offset_m: x - LANE_M,
        }
    } else {
        Place::Road {
            segment: 1,
            direction: Direction::AToB,
            lane: 0,
            offset_m: x - LANE_M - BOX_M,
        }
    }
}

/// One frame of 8 s, the invariants checked at every tick; the host's writer after it: the second
/// vehicle no nearer than `GAP_M` behind the first one's rear, never moved back from `held`, and
/// given back to the step at the speed it has when it is held.
fn frame(c: &mut Core, held: &mut f32, what: &str) -> (f32, f32) {
    c.begin_frame(&[], &[]);
    for tick in 0..4 {
        c.advance(SimDuration(2_000_000));
        c.check_invariants()
            .unwrap_or_else(|e| panic!("{what}, tick {tick}: {e}"));
    }
    let mut hb: Vec<Handback> = Vec::new();
    c.handback(&mut hb);
    let at = |id| along(hb.iter().find(|h| h.trip == id).expect("handed back").place);
    let (a, b) = (at(FIRST), at(SECOND));
    let most = a - (6.4 - 4.3) - GAP_M - 4.0;
    let to = b.min(most).max(*held);
    if to != b {
        c.relocate(&second(place_at(c, to))).expect("held back");
    }
    *held = to;
    (a, to)
}

fn begin(flow_pack: u8, theirs: Place) -> Core {
    let mut c = core(flow_pack);
    let clock = c.clock();
    c.take_over(clock, &[first(), second(theirs)]);
    c
}

#[test]
fn a_vehicle_past_its_line_does_not_wait_for_the_one_behind_it() {
    for flow_pack in [0u8, 1] {
        let mut c = begin(flow_pack, road(1.84));
        // The step's view: the first past its line on the lane, the second in the box "ahead".
        let (f, s) = (*veh(&c, FIRST), *veh(&c, SECOND));
        assert_ne!(f.flags & flag::EMB_OVER_LINE, 0);
        assert!((f.s - 13.59).abs() < 1e-3, "{}", f.s);
        assert!(c.net.lanes[s.lane as usize].is_box());
        assert!((s.s - 2.54).abs() < 1e-3, "{}", s.s);

        let mut held = 1.84;
        let (mut a, mut b) = (0.0, 0.0);
        let mut left_at = None;
        for n in 0..60 {
            (a, b) = frame(&mut c, &mut held, &format!("flow {flow_pack}, frame {n}"));
            let v = veh(&c, FIRST);
            if left_at.is_none() && v.lane != c.net.lane_of(0, 0) {
                assert_eq!(v.flags & flag::EMB_OVER_LINE, 0);
                left_at = Some(n);
            }
            if b > LANE_M + BOX_M + 10.0 {
                break;
            }
        }
        assert!(
            left_at.is_some_and(|n| n <= 2),
            "flow {flow_pack}: the first stands past its line: {left_at:?}, at {a}"
        );
        assert!(
            a > LANE_M + BOX_M + 10.0 && b > LANE_M + BOX_M + 10.0,
            "flow {flow_pack}: both drive through the box: {a}, {b}"
        );
        assert_eq!(c.emb_exempt_count(), 0, "both clear of each other again");
    }
}

/// The two overlap in the step's lists (the second's front 5.60 m into the box, the first one's
/// rear 3.89 m, the numbers of the host's case at a frame's end): the first still goes, and the
/// overlap is the host's (18.12), not the step's, until the two are clear.
#[test]
fn it_goes_past_an_overlapping_one_as_a_conflict_the_host_made() {
    for flow_pack in [0u8, 1] {
        let mut c = begin(flow_pack, road(4.9));
        assert!((veh(&c, SECOND).s - 5.6).abs() < 1e-3);
        let mut exempt = 0;
        c.begin_frame(&[], &[]);
        for tick in 0..12 {
            c.advance(SimDuration(2_000_000));
            c.check_invariants()
                .unwrap_or_else(|e| panic!("flow {flow_pack}, tick {tick}: {e}"));
            exempt = exempt.max(c.emb_exempt_count());
        }
        assert_ne!(veh(&c, FIRST).lane, c.net.lane_of(0, 0), "it went");
        assert_eq!(exempt, 2, "both marked as the host's conflict");
        assert_eq!(c.emb_exempt_count(), 0, "clear of each other again");
    }
}

/// The control: the same two fronts, but the host itself has the second in the box. It is ahead,
/// and the first waits for it as before, for as long as the host keeps it there.
#[test]
fn it_still_waits_for_one_the_host_has_in_the_box() {
    for flow_pack in [0u8, 1] {
        let mut c = core(flow_pack);
        let there = place_at(&c, LANE_M + 1.6);
        let clock = c.clock();
        c.take_over(clock, &[first(), second(there)]);
        assert!((veh(&c, SECOND).s - 5.6).abs() < 1e-3);
        for n in 0..30 {
            c.begin_frame(&[], &[]);
            // One tick a frame, then back: the host keeps the second where it is.
            c.advance(SimDuration(2_000_000));
            c.check_invariants()
                .unwrap_or_else(|e| panic!("flow {flow_pack}, frame {n}: {e}"));
            let f = veh(&c, FIRST);
            assert_eq!((f.lane, f.v), (c.net.lane_of(0, 0), 0.0), "frame {n}");
            c.relocate(&second(there)).expect("kept there");
        }
    }
}

/// The second was given behind the first, but has driven on since and is now ahead of it in truth:
/// the place it was once given does not make it one to pass.
#[test]
fn a_place_given_long_ago_does_not_put_a_vehicle_behind() {
    let mut c = core(0);
    let clock = c.clock();
    c.take_over(clock, &[second(road(1.84))]);
    c.begin_frame(&[], &[]);
    c.advance(SimDuration(6_000_000));
    let s = *veh(&c, SECOND);
    let front = LANE_M + s.s;
    assert!(
        c.net.lanes[s.lane as usize].is_box() && s.s > 6.0,
        "{}",
        s.s
    );
    // The first is put with its front in the second's body and its position behind the second's.
    let at = front - 4.0 - 0.6;
    c.put(&car(FIRST, 6.4, 4.3, road(at), 0.0)).expect("put");
    c.begin_frame(&[], &[]);
    c.advance(SimDuration(2_000_000));
    assert_eq!(veh(&c, FIRST).lane, c.net.lane_of(0, 0));
    assert_eq!(veh(&c, FIRST).v, 0.0, "it waits for the one ahead");
}

/// Roads in a row before a junction with a light: every road but the last joins the next at a
/// place where the host's turn has no length, the last one (3.30 m) stops at the light. The host's
/// case: a road of 39.36 m, then the short one, so a vehicle whose front is 4.19 m or more ahead of
/// its position reaches the box while the host still has it on the road before.
struct Row {
    c: Core,
    roads: Vec<f32>,
    /// The first invariant that failed.
    broken: Option<String>,
}

const UP_M: f32 = 39.36;

fn row(roads: &[f32], flow_pack: u8) -> Row {
    let n = roads.len();
    // A road is the junctions' distance less 24 m (`grid_at`).
    let mut xs = vec![0.0f32];
    for &len in roads.iter().chain(&[100.0]) {
        xs.push(xs[xs.len() - 1] + len + 24.0);
    }
    let g = grid_at(&xs, &[0.0], 1, &[(n, 0)], false);
    let turn = |j: usize| {
        g.net.junctions[j]
            .turns
            .iter()
            .position(|t| {
                t.from_segment == SegmentId(j as u32 - 1) && t.to_segment == SegmentId(j as u32)
            })
            .expect("the way on") as u32
    };
    let lengths = embedded::LaneLengths {
        roads: roads
            .iter()
            .enumerate()
            .map(|(k, &length_m)| embedded::RoadLaneLength {
                segment: k as u32,
                direction: Direction::AToB,
                lane: 0,
                length_m,
            })
            .collect(),
        turns: (1..=n)
            .map(|j| embedded::TurnLength {
                junction: j as u32,
                turn: turn(j),
                length_m: if j == n { BOX_M } else { 0.0 },
            })
            .collect(),
    };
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
    Row {
        c,
        roads: roads.to_vec(),
        broken: None,
    }
}

impl Row {
    /// Metres from the first road's start to the line of the light.
    fn line(&self) -> f32 {
        self.roads.iter().sum()
    }

    fn stub(&self) -> u32 {
        self.c.net.lane_of(self.roads.len() as u32 * 2 - 2, 0)
    }

    /// The place `x` metres along the row, as the host has it; `over`: on that road, past the end
    /// of its lane if need be.
    fn place(&self, x: f32, over: Option<usize>) -> (u32, Place) {
        let n = self.roads.len();
        let on = |segment: usize, offset_m: f32| {
            let place = Place::Road {
                segment: segment as u32,
                direction: Direction::AToB,
                lane: 0,
                offset_m,
            };
            (segment as u32, place)
        };
        let mut at = x;
        for (k, &len) in self.roads.iter().enumerate() {
            if at <= len || over == Some(k) {
                return on(k, at);
            }
            at -= len;
        }
        if at <= BOX_M {
            let m = self.c.net.movements_of_lane(self.stub())[0];
            let m = self.c.net.movements[m as usize];
            let place = Place::Box {
                junction: m.junction,
                turn: m.turn,
                offset_m: at,
            };
            return (n as u32, place);
        }
        on(n, at - BOX_M)
    }

    fn along(&self, p: Place) -> f32 {
        match p {
            Place::Road {
                segment, offset_m, ..
            } => {
                let k = segment as usize;
                let b = if k == self.roads.len() { BOX_M } else { 0.0 };
                self.roads[..k].iter().sum::<f32>() + b + offset_m
            }
            Place::Box { offset_m, .. } => self.line() + offset_m,
            _ => panic!("not on the row"),
        }
    }

    /// Vehicle `id` (length, front) with its position `x` metres along the row.
    fn car(
        &self,
        id: TripId,
        (len, front): (f32, f32),
        x: f32,
        over: Option<usize>,
        v: f32,
    ) -> VehicleImport {
        let (segment, place) = self.place(x, over);
        let mut r = car(id, len, front, place, v);
        let n = self.roads.len() as u32;
        let first = if matches!(place, Place::Box { .. }) {
            n
        } else {
            segment + 1
        };
        r.route = embedded::Route::default();
        for (k, s) in (first..=n).enumerate() {
            r.route.next[k] = s;
            r.route.len = k as u8 + 1;
        }
        r
    }

    fn at(&self, id: TripId) -> f32 {
        let mut hb: Vec<Handback> = Vec::new();
        self.c.handback(&mut hb);
        self.along(hb.iter().find(|h| h.trip == id).expect("handed back").place)
    }

    fn frame(&mut self, ticks: u32, what: &str) {
        // The junction with the light: green for the row.
        let j = self.roads.len() as u32;
        let lights: Vec<embedded::ApproachLight> = (0..2)
            .map(|approach| embedded::ApproachLight {
                junction: j,
                approach,
                light: Light::Green,
                timer_s: 60.0,
            })
            .collect();
        self.c.begin_frame(&lights, &[]);
        for tick in 0..ticks {
            self.c.advance(SimDuration(2_000_000));
            if let (Err(e), None) = (self.c.check_invariants(), &self.broken) {
                self.broken = Some(format!("{what}, tick {tick}: {e}"));
            }
        }
    }
}

const LEAD: (f32, f32) = (6.4, 4.3);
const LONG_FRONT: (f32, f32) = (6.94, 5.10);

/// The first vehicle past the light's line, position `a` on road `on`; the second one's position `b` still on
/// the road before the short one, its front carried into the box. Each frame the host holds the
/// second back behind the first and gives it back moving. Both must get through.
fn both_get_through(roads: &[f32], (on, a): (usize, f32), (b, v): (f32, f32), what: &str) {
    for flow_pack in [0u8, 1] {
        let what = format!("{what}, flow {flow_pack}");
        let mut r = row(roads, flow_pack);
        let first = r.car(FIRST, LEAD, a, Some(on), 0.0);
        let second = r.car(SECOND, LONG_FRONT, b, None, v);
        let up = |v: &VehicleImport| matches!(v.place, Place::Road { segment: 0, .. });
        assert!(up(&second), "{what}: the host has it on the road before");
        let clock = r.c.clock();
        r.c.take_over(clock, &[first, second]);
        // The step's view: the first past its line on the short road, the second in the box.
        let (f, s) = (*veh(&r.c, FIRST), *veh(&r.c, SECOND));
        assert_ne!(f.flags & flag::EMB_OVER_LINE, 0, "{what}");
        assert_eq!(f.lane, r.stub(), "{what}");
        assert!(r.c.net.lanes[s.lane as usize].is_box(), "{what}");
        assert!(
            (s.s - (b + LONG_FRONT.1 - r.line())).abs() < 2e-3,
            "{}",
            s.s
        );

        let mut held = b;
        let mut left_at = None;
        let end = r.line() + BOX_M + 10.0;
        let (mut at_a, mut at_b) = (a, b);
        for n in 0..60 {
            r.frame(4, &format!("{what}, frame {n}"));
            (at_a, at_b) = (r.at(FIRST), r.at(SECOND));
            let most = at_a - (LEAD.0 - LEAD.1) - GAP_M - LONG_FRONT.1;
            let to = at_b.min(most).max(held);
            if to != at_b {
                let back = r.car(SECOND, LONG_FRONT, to, None, v);
                r.c.relocate(&back).expect("held back");
                at_b = to;
            }
            held = to;
            if left_at.is_none() && veh(&r.c, FIRST).lane != r.stub() {
                left_at = Some(n);
            }
            if at_b > end {
                break;
            }
        }
        assert!(
            left_at.is_some_and(|n| n <= 2),
            "{what}: the first stands past its line: {left_at:?}, at {at_a}, speed {}",
            veh(&r.c, FIRST).v
        );
        assert_eq!(r.broken, None);
        assert!(
            at_a > end && at_b > end,
            "{what}: both drive through the box: {at_a}, {at_b}"
        );
        assert_eq!(r.c.emb_exempt_count(), 0, "{what}: clear of each other");
    }
}

/// The second's front is 0.89 m into the box, its position 0.91 m before the end of the road
/// before the short one.
#[test]
fn one_still_on_the_road_before_a_short_one_is_behind() {
    let b = UP_M + LANE_M + 0.89 - 5.10;
    both_get_through(&[UP_M, LANE_M], (1, UP_M + 9.29), (b, 1.2), "one seam");
}

/// The first too is still on the road before, its front only just past the light's line; the host
/// has the second further back on that same road, so near that the two overlap.
#[test]
fn both_still_on_the_road_before_a_short_one() {
    both_get_through(&[UP_M, LANE_M], (0, 38.90), (38.00, 0.3), "both before");
}

/// Two short roads in a row, the first on the last one or, its front just past the line, on the one
/// before it.
#[test]
fn one_two_short_roads_back_is_behind() {
    let roads = [UP_M, 1.0, LANE_M];
    let b = UP_M + 1.0 + LANE_M + 0.5 - 5.10;
    both_get_through(&roads, (2, UP_M + 1.0 + 9.29), (b, 1.2), "two seams");
    both_get_through(&roads, (1, UP_M + 0.9), (b, 0.3), "two seams, just past");
}

/// The controls on the same roads: a vehicle the host has in the box is ahead, and so is one given
/// on the road before that has driven on since.
#[test]
fn one_ahead_beyond_a_short_road_is_still_waited_for() {
    for flow_pack in [0u8, 1] {
        let mut r = row(&[UP_M, LANE_M], flow_pack);
        let first = r.car(FIRST, LEAD, UP_M + 9.29, Some(1), 0.0);
        let there = r.car(SECOND, LONG_FRONT, UP_M + LANE_M + 1.6, None, 1.2);
        assert!(matches!(there.place, Place::Box { .. }));
        let clock = r.c.clock();
        r.c.take_over(clock, &[first, there]);
        for n in 0..30 {
            r.frame(1, &format!("in the box, flow {flow_pack}, frame {n}"));
            let f = veh(&r.c, FIRST);
            assert_eq!((f.lane, f.v), (r.stub(), 0.0), "frame {n}");
            r.c.relocate(&there).expect("kept there");
        }
        assert_eq!(r.broken, None);

        let mut r = row(&[UP_M, LANE_M], flow_pack);
        let second = r.car(SECOND, LONG_FRONT, 38.45, None, 1.2);
        let clock = r.c.clock();
        r.c.take_over(clock, &[second]);
        r.frame(4, "drives on");
        let s = *veh(&r.c, SECOND);
        assert!(r.c.net.lanes[s.lane as usize].is_box() && s.s > 6.0);
        // Put with its front in the second's body, its position behind the second's.
        let at = r.line() + s.s - 5.10 - 0.6;
        let first = r.car(FIRST, LEAD, at, Some(1), 0.0);
        r.c.put(&first).expect("put");
        r.frame(1, "driven on");
        let f = veh(&r.c, FIRST);
        assert_eq!((f.lane, f.v), (r.stub(), 0.0), "it waits for the one ahead");
        assert_eq!(r.broken, None);
    }
}
