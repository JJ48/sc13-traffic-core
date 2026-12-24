//! A side road's stop line at a junction whose other approaches do not
//! stop (main road yield, side road stop). Live, the side road (link 308, slot 617) froze for
//! hours behind a main road that never paused, and the district behind it jammed overnight.
//!
//! The cause: at such a junction the stop approach's request was ranked by the tick it stopped
//! (`Veh::stop_tick`, an absolute tick count) against the main road's requests ranked by their
//! ETA (seconds): every main-road vehicle, still approaching, sorted ahead of the standing side
//! head and took the movement; and the stop approach, not "at a yield", had neither 16.5 (a
//! head standing at its line goes before a vehicle still approaching) nor 17.3's lift. Under
//! the flow pack a stop approach at a junction where not every approach stops now stops and
//! then yields as a yield line does (`junction::stop_then_yield`), ranked by its ETA as its
//! peers are.
//!
//! The sibling, found on the same bench: a side head (yield or stop) against a priority or
//! uncontrolled main road was lifted above it after `yield_lift_s` (17.3) but stood on: the
//! lift only closes the main road's gap when the head "could go", and that tested the
//! conflicts the approaching main-road vehicles held. Under the flow pack a lifted head's gap
//! no longer waits for those (16.8 (a): they must yield to it); they finish and it goes.
//!
//! No conflict, gap or room test of a grant is relaxed: `check_invariants` (overlaps on lanes,
//! conflicting boxes) runs every tick. With the flow pack off the step is unchanged.
//!
//! The bench: `grid(3, 2, 200)`, junction 1 (a T: segment 0 from the west, segment 1 to the
//! east, segment 5 from the north). The side head stands at segment 5's line and turns left
//! (east) onto segment 1: across the westbound main stream and into the eastbound one.
mod common;

use std::collections::HashMap;

use common::*;
use traffic_contract::{embedded::*, *};
use traffic_core::rules::following::{Idm, IdmParams};
use traffic_core::rules::Rules;
use traffic_core::{Config, Core};

const SIDE: u32 = 1;
const TICK_S: u32 = 2;
/// The side head is put at this tick, the main streams running.
const SIDE_AT: u32 = 200;
/// A lock seen live, reproduced on this bench with the flow pack: 28,822 s.
const ON: u8 = 1;
const OFF: u8 = 2;

#[derive(Clone, Copy, PartialEq)]
enum Way {
    /// Segment 0 to 1 (main road).
    East,
    /// Segment 1 to 0 (main road).
    West,
    /// Segment 5 to 1 (the side road, a left turn).
    South,
}

#[derive(Clone, Copy)]
struct Stream {
    way: Way,
    /// Ticks between vehicles.
    period: u32,
    /// The first vehicle's tick.
    phase: u32,
}

#[derive(Debug, Default)]
struct Run {
    /// Seconds from the side head's put to its leaving the junction (`None`: still there).
    side_wait_s: Option<u32>,
    /// The side head's longest stand.
    max_stood_s: f32,
    /// Ticks its request was refused by a held conflict, a gap (16.5 among them), the room;
    /// granted.
    conflict: u32,
    gap: u32,
    room: u32,
    granted: u32,
    /// Vehicles through, per way (East, West, South; the side head apart).
    through: [u32; 3],
    /// Vehicles put, per way.
    put: [u32; 3],
    /// The longest a vehicle of each way took from its put to leaving (seconds).
    max_trip_s: [u32; 3],
}

fn way_ix(w: Way) -> usize {
    match w {
        Way::East => 0,
        Way::West => 1,
        Way::South => 2,
    }
}

fn veh(id: u32, way: Way, x: f32, v: f32) -> VehicleImport {
    let (seg, dir, next, stop_dir) = match way {
        Way::East => (0, Direction::AToB, 1, Direction::AToB),
        Way::West => (1, Direction::BToA, 0, Direction::BToA),
        Way::South => (5, Direction::BToA, 1, Direction::AToB),
    };
    let mut route = Route {
        len: 1,
        stop: Some(Stop {
            segment: next,
            direction: stop_dir,
            offset_m: 100.0,
            road_types: u64::MAX,
            reach_before_m: 4.0,
            either_direction: false,
        }),
        ..Default::default()
    };
    route.next[0] = next;
    VehicleImport {
        key: VehicleKey { slot: id, stamp: 1 },
        trip: TripId(id),
        vehicle: VehicleType {
            braking_m_s2: 0.36,
            ..car(5.0)
        },
        place: Place::Road {
            segment: seg,
            direction: dir,
            lane: 0,
            offset_m: x,
        },
        speed_m_s: v,
        route,
        entering: false,
    }
}

/// Runs the bench for `ticks` (2 s each) with junction 1's main approaches (segments 0, 1)
/// under `main` and the side approach (segment 5) under `side`. With `head`, a side head is
/// put standing 4.5 m before its line at `SIDE_AT` and the run ends when it has left.
fn run(flow: u8, main: Control, side: Control, streams: &[Stream], head: bool, ticks: u32) -> Run {
    let mut net = grid(3, 2, 200.0, 2, &[], false).net;
    for a in &mut net.junctions[1].approaches {
        a.control = if a.segment.0 == 5 { side } else { main };
    }
    let mut lengths = LaneLengths::default();
    for j in &net.junctions {
        for (k, t) in j.turns.iter().enumerate() {
            lengths.turns.push(TurnLength {
                junction: j.id.0,
                turn: k as u32,
                length_m: t.length_m,
            });
        }
    }
    let mut c = Core::new(
        Config::host_default(1, 256, 1),
        Rules {
            following: Box::new(Idm {
                params: IdmParams {
                    jam_spacing_m: 2.0,
                    ..Default::default()
                },
            }),
            ..Rules::host_default()
        },
    );
    c.p.flow_pack = flow;
    c.p.s_queue = 2.0;
    c.p.own_plan_budget = 256;
    c.set_own_routes(12);
    c.set_hold_arrivals(true);
    c.build_embedded(&net, &lengths);
    c.take_over(c.clock(), &[]);
    let mut hb = Vec::new();
    let mut rc = Vec::new();
    let mut out = Run::default();
    let mut put_at: HashMap<u32, (u32, Way)> = HashMap::new();
    let mut end = ticks;
    for t in 0..ticks {
        c.begin_frame(&[], &[]);
        let mut clear = [true; 3];
        let mut gone = false;
        for h in &hb {
            let h: &Handback = h;
            let Place::Road {
                segment,
                direction,
                offset_m,
                ..
            } = h.place
            else {
                continue;
            };
            let a_to_b = direction == Direction::AToB;
            let left = match (segment, a_to_b) {
                (1, true) | (0, false) => offset_m > 42.0,
                _ => false,
            };
            if left {
                c.take_off(h.trip);
                if h.trip.0 == SIDE {
                    gone = true;
                    out.side_wait_s = Some((t - SIDE_AT) * TICK_S);
                } else if let Some((at, w)) = put_at.remove(&h.trip.0) {
                    let k = way_ix(w);
                    out.through[k] += 1;
                    out.max_trip_s[k] = out.max_trip_s[k].max((t - at) * TICK_S);
                }
            } else if offset_m < 40.0 {
                match (segment, a_to_b) {
                    (0, true) => clear[0] = false,
                    (1, false) => clear[1] = false,
                    (5, false) => clear[2] = false,
                    _ => {}
                }
            }
        }
        if gone && head {
            end = t;
            break;
        }
        for (n, s) in streams.iter().enumerate() {
            let k = way_ix(s.way);
            if t >= s.phase && (t - s.phase) % s.period == 0 && clear[k] {
                let id = 100_000 * (n as u32 + 1) + t;
                c.put(&veh(id, s.way, 8.0, 4.0)).unwrap();
                put_at.insert(id, (t, s.way));
                out.put[k] += 1;
                clear[k] = false;
            }
        }
        if head && t == SIDE_AT {
            c.put(&veh(SIDE, Way::South, 171.5, 0.0)).unwrap();
        }
        c.advance(SimDuration(u64::from(TICK_S) * 1_000_000));
        c.check_invariants().unwrap();
        hb.clear();
        c.handback(&mut hb);
        rc.clear();
        c.route_changes(&mut rc);
        if head && t >= SIDE_AT {
            let w = c.why(TripId(SIDE)).unwrap();
            out.max_stood_s = out.max_stood_s.max(w.stood_s);
            match w.request {
                TripRequest::Refused {
                    by: RefusedBy::ConflictHeld,
                    ..
                } => out.conflict += 1,
                TripRequest::Refused {
                    by: RefusedBy::Gap, ..
                } => out.gap += 1,
                TripRequest::Refused {
                    by: RefusedBy::Room,
                    ..
                } => out.room += 1,
                TripRequest::Granted { .. } => out.granted += 1,
                _ => {}
            }
        }
    }
    // Every vehicle still held is accounted for: the longest stand of those left over.
    for (&id, &(at, w)) in &put_at {
        if c.why(TripId(id)).is_some_and(|y| y.held) {
            let k = way_ix(w);
            out.max_trip_s[k] = out.max_trip_s[k].max((end - at) * TICK_S);
        }
    }
    out
}

/// The stream: one eastbound vehicle every 12 s.
const EAST_12: Stream = Stream {
    way: Way::East,
    period: 6,
    phase: 0,
};
/// The opposing stream, every 12 s, 6 s after the eastbound one.
const WEST_12: Stream = Stream {
    way: Way::West,
    period: 6,
    phase: 3,
};
/// Continuous main road: a vehicle every 6 s each way (one in the box every 3 s).
const EAST_6: Stream = Stream {
    way: Way::East,
    period: 3,
    phase: 0,
};
const WEST_6: Stream = Stream {
    way: Way::West,
    period: 3,
    phase: 1,
};

/// A horizon long past live Twain's overnight lock would be wasted on a run that clears: a
/// head that has not left in 3,000 ticks (100 min) is starved.
const HORIZON: u32 = 3_000;

fn head(flow: u8, main: Control, side: Control, streams: &[Stream]) -> Run {
    let r = run(flow, main, side, streams, true, HORIZON);
    eprintln!("flow {flow} main {main:?} side {side:?}: {r:?}");
    r
}

/// The release blocker: main road yield, side road stop (J250's controls), flow pack on, under the
/// 12 s stream, opposing 12 s streams offset by 6 s, and a continuous main road. The
/// side head goes within a minute, as the all-yield control's does (before: never; 2,797
/// conflict refusals in 2,800 ticks).
#[test]
fn j250_stop_head_is_not_starved_by_a_yield_main_road() {
    for streams in [vec![EAST_12], vec![EAST_12, WEST_12], vec![EAST_6, WEST_6]] {
        let r = head(ON, Control::Yield, Control::AllWayStop, &streams);
        let wait = r.side_wait_s.expect("the side head leaves");
        assert!(wait <= 90, "side head waited {wait} s: {r:?}");
        assert!(r.max_stood_s <= 60.0, "{r:?}");
        assert_eq!(r.granted, 1, "{r:?}");
        let yield_ctl = head(ON, Control::Yield, Control::Yield, &streams);
        let y = yield_ctl
            .side_wait_s
            .expect("the all-yield control's head leaves");
        assert!(wait <= y + 12, "stop {wait} s against all-yield {y} s");
    }
}

/// The 12 s pair exactly: the mixed junction clears as the all-yield one does (50 s, the head
/// standing 20 s), the all-stop control as before the change (96 s).
#[test]
fn j250_against_its_controls() {
    let s = [EAST_12, WEST_12];
    let mixed = head(ON, Control::Yield, Control::AllWayStop, &s);
    let all_yield = head(ON, Control::Yield, Control::Yield, &s);
    let all_stop = head(ON, Control::AllWayStop, Control::AllWayStop, &s);
    assert_eq!(mixed.side_wait_s, Some(50));
    assert_eq!(all_yield.side_wait_s, Some(50));
    assert_eq!(all_stop.side_wait_s, Some(96));
}

/// The sibling: a side head (stop or yield) against a priority or uncontrolled main road goes
/// once lifted (`yield_lift_s`, 300 s), not never.
#[test]
fn lifted_side_head_goes_against_a_priority_main_road() {
    for main in [Control::Uncontrolled, Control::Priority] {
        for side in [Control::AllWayStop, Control::Yield] {
            for streams in [vec![EAST_12], vec![EAST_12, WEST_12]] {
                let r = head(ON, main, side, &streams);
                let wait = r.side_wait_s.expect("the lifted side head leaves");
                assert!((300..=400).contains(&wait), "{main:?}/{side:?}: {r:?}");
                assert!(r.max_stood_s < 330.0, "{r:?}");
            }
        }
    }
}

/// With the flow pack off the step is unchanged: the mixed junction's head still starves (as
/// it did before the change), the controls clear as before.
#[test]
fn classic_is_unchanged() {
    let s = [EAST_12, WEST_12];
    let mixed = head(OFF, Control::Yield, Control::AllWayStop, &s);
    assert_eq!(mixed.side_wait_s, None);
    assert_eq!(mixed.granted, 0);
    assert_eq!(mixed.conflict, 2_799);
    let lifted = head(OFF, Control::Uncontrolled, Control::Yield, &s);
    assert_eq!(lifted.side_wait_s, None);
    let all_yield = head(OFF, Control::Yield, Control::Yield, &s);
    assert_eq!(all_yield.side_wait_s, Some(72));
    let all_stop = head(OFF, Control::AllWayStop, Control::AllWayStop, &[EAST_12]);
    assert_eq!(all_stop.side_wait_s, Some(76));
}

/// A side stream (a vehicle every 60 s) against opposing 12 s main streams for an hour: the side
/// road and the main road are both served, no vehicle waits long, and the main road carries
/// what the all-yield control carries (measured: 587 main, 59 of 60 side, the longest 98 s,
/// for both; with the flow pack off no side vehicle gets through). A side stream every 40 s is
/// past what a stop line serves here (the bench's car accelerates at 0.07 m/s² from its line).
#[test]
fn j250_side_stream_and_main_road_both_flow() {
    const HOUR: u32 = 1_800;
    let side = Stream {
        way: Way::South,
        period: 30,
        phase: 7,
    };
    let s = [EAST_12, WEST_12, side];
    let mixed = run(ON, Control::Yield, Control::AllWayStop, &s, false, HOUR);
    let all_yield = run(ON, Control::Yield, Control::Yield, &s, false, HOUR);
    eprintln!("mixed {mixed:?}\nall-yield {all_yield:?}");
    // Those still on their way at the hour's end apart (a main-road trip takes about a minute).
    for k in 0..3 {
        assert!(
            mixed.through[k] + 8 >= mixed.put[k],
            "way {k}: {} of {} through: {mixed:?}",
            mixed.through[k],
            mixed.put[k]
        );
        assert!(mixed.max_trip_s[k] <= 120, "way {k}: {mixed:?}");
    }
    let main = mixed.through[0] + mixed.through[1];
    let main_y = all_yield.through[0] + all_yield.through[1];
    assert!(mixed.through[2] + 1 >= all_yield.through[2]);
    assert!(
        main * 100 >= main_y * 99,
        "main road {main} against {main_y}"
    );
}
