//! E8: the host's exit-lane table (`EmbeddedStep::set_exit_lanes`) and the speeds at a
//! piece's end (`EmbeddedStep::speeds`), on a small network: three
//! junctions in a row, two segments of 3 lanes a direction. At the middle junction, on the way
//! from segment 0 to segment 1, lane 1 has two movements (into lane 1 and into lane 2) and lane
//! 0 none, so that a vehicle put on lane 0 changes lane before it commits.
mod common;

use common::*;
use traffic_contract::embedded::{
    EmbeddedStep, ExitLanesError, Handback, LaneLengths, Route, VehicleImport, VehicleKey,
    VehicleSpeed,
};
use traffic_contract::*;
use traffic_core::rules::{Rules, SignalKind};
use traffic_core::state::{flag, Phase};
use traffic_core::{Config, Core};

const TICK_US: u64 = 1_000_000;
const FRAME_US: u64 = 4_000_000;

struct Small {
    net: Network,
    /// The direction from segment 0 into the middle junction, and from it along segment 1.
    dir_in: Direction,
    dir_out: Direction,
    /// The middle junction, and the index of the added turn (lane 1 into lane 2).
    junction: u32,
    turn_1_2: u32,
}

fn small() -> Small {
    let mut net = grid(3, 1, 150.0, 3, &[], false).net;
    let junction = (0..net.junctions.len())
        .find(|&j| net.junctions[j].legs.len() == 2)
        .expect("the middle junction");
    let turns = &mut net.junctions[junction].turns;
    let k = turns
        .iter()
        .position(|t| t.from_segment.0 == 0 && t.from_lane == 1 && t.to_lane == 1)
        .expect("lane 1 straight on from segment 0");
    let (dir_in, dir_out) = (turns[k].from_direction, turns[k].to_direction);
    assert_eq!(turns[k].to_segment.0, 1);
    let mut t = turns[k].clone();
    t.to_lane = 2;
    turns.push(t);
    turns.retain(|t| !(t.from_segment.0 == 0 && t.from_lane == 0));
    let turn_1_2 = turns
        .iter()
        .position(|t| t.from_segment.0 == 0 && t.from_lane == 1 && t.to_lane == 2)
        .unwrap() as u32;
    Small {
        net,
        dir_in,
        dir_out,
        junction: junction as u32,
        turn_1_2,
    }
}

fn core(s: &Small) -> Core {
    let mut c = Core::new(
        Config {
            tick_s: 1.0,
            threads: 1,
            max_vehicles: 64,
            ..Config::default()
        },
        Rules::lane3(SignalKind::Pressure),
    );
    c.build_embedded(&s.net, &LaneLengths::default());
    c
}

/// On segment 0, lane `lane`, `offset_m` from its start, bound for segment 1.
fn import(s: &Small, t: u32, lane: u8, offset_m: f32, speed_m_s: f32) -> VehicleImport {
    let mut route = Route::default();
    route.next[0] = 1;
    route.len = 1;
    VehicleImport {
        key: VehicleKey { slot: t, stamp: 1 },
        trip: TripId(t),
        vehicle: trip(t, 0, &[0], 5.0).vehicle,
        place: Place::Road {
            segment: 0,
            direction: s.dir_in,
            lane,
            offset_m,
        },
        speed_m_s,
        route,
        entering: false,
    }
}

/// The vehicles' turns at the middle junction and their exit lanes on segment 1, by trip,
/// over `frames` frames (from the frame's ends and from every tick's state).
#[derive(Default, Debug)]
struct Seen {
    turn: Vec<Option<u32>>,
    exit: Vec<Option<u8>>,
    first_lane: Vec<Option<u8>>,
}

fn drive(s: &Small, imports: &[VehicleImport], tables: &[&[Option<u8>]], frames: u32) -> Seen {
    let mut c = core(s);
    let n = imports.len();
    let mut seen = Seen {
        turn: vec![None; n],
        exit: vec![None; n],
        first_lane: vec![None; n],
    };
    let mut hb: Vec<Handback> = Vec::new();
    for f in 0..frames {
        c.begin_frame(&[], &[]);
        if f == 0 {
            for (k, r) in imports.iter().enumerate() {
                c.put(r).expect("put");
                if let Some(t) = tables.get(k) {
                    c.set_exit_lanes(r.trip, t)
                        .expect("a table on a real movement");
                }
            }
        }
        c.frame_ticks_left((FRAME_US / TICK_US) as u32);
        for _ in 0..FRAME_US / TICK_US {
            c.tick_decide();
            c.tick_move();
            c.tick_commit();
            for v in c.veh.iter().filter(|v| v.phase == Phase::Driving) {
                let k = imports.iter().position(|r| r.trip == v.trip.trip).unwrap();
                let l = &c.net.lanes[v.lane as usize];
                // A table is dropped when the vehicle leaves its direction.
                if l.is_box() || c.net.node_segment[l.node as usize] != 0 {
                    assert_eq!(
                        v.flags & flag::EMB_EXIT_TABLE,
                        0,
                        "a table past its direction"
                    );
                }
                if l.is_box() {
                    let m = &c.net.movements[l.movement as usize];
                    assert_eq!(m.junction, s.junction);
                    seen.turn[k].get_or_insert(m.turn);
                } else if c.net.node_segment[l.node as usize] == 0 {
                    seen.first_lane[k].get_or_insert(l.lane_no);
                }
            }
        }
        hb.clear();
        c.handback(&mut hb);
        for h in &hb {
            let k = imports.iter().position(|r| r.trip == h.trip).unwrap();
            if let Place::Road {
                segment: 1,
                direction,
                lane,
                ..
            } = h.place
            {
                assert_eq!(direction, s.dir_out);
                assert!(
                    seen.exit[k].is_none_or(|x| x == lane),
                    "a lane change on segment 1"
                );
                seen.exit[k] = Some(lane);
            }
        }
    }
    seen
}

/// The three recorded cases (the step took lane 1 into lane 1 where the host's mapping gives
/// lane 2): a vehicle standing at the line, one arriving at 8 m/s and one at 12 m/s, all on
/// lane 1. Without a table each takes lane 1 into lane 1; with the host's table (lane 1 into
/// lane 2) each takes the added turn and drives on in lane 2.
/// Would prove it wrong: any of them in lane 1 of segment 1 with the table, or the turn of
/// lane 1 into lane 1.
#[test]
fn the_host_s_exit_lane_is_taken() {
    let s = small();
    let len = s.net.segments[0].length_m;
    let imports = [
        import(&s, 1, 1, len - 30.0, 0.0),
        import(&s, 2, 1, len - 70.0, 8.0),
        import(&s, 3, 1, len - 110.0, 12.0),
    ];
    let without = drive(&s, &imports, &[], 24);
    let table: &[Option<u8>] = &[None, Some(2), None];
    let with = drive(&s, &imports, &[table, table, table], 24);
    println!("without a table: {without:?}\nwith the host's table: {with:?}");
    for k in 0..imports.len() {
        assert_eq!(without.exit[k], Some(1), "vehicle {k} without a table");
        assert_ne!(
            without.turn[k],
            Some(s.turn_1_2),
            "vehicle {k} without a table"
        );
        assert_eq!(with.exit[k], Some(2), "vehicle {k} with the table");
        assert_eq!(with.turn[k], Some(s.turn_1_2), "vehicle {k} with the table");
    }
}

/// A vehicle put on lane 0, which has no movement toward segment 1, changes into lane 1
/// inside the frame before it commits, and takes the exit the table gives lane 1 (lane 2)
/// where the step without a table takes lane 1 into lane 1.
/// Would prove it wrong: it commits from another lane than 1, or exits in a lane other than 2.
#[test]
fn a_lane_change_before_the_commit_takes_the_exit_of_the_lane_then() {
    let s = small();
    let len = s.net.segments[0].length_m;
    let imports = [import(&s, 1, 0, len - 100.0, 8.0)];
    let without = drive(&s, &imports, &[], 12);
    assert_eq!(without.first_lane[0], Some(0));
    assert_eq!(
        without.exit[0],
        Some(1),
        "without a table: lane 1 into lane 1"
    );
    let table: &[Option<u8>] = &[None, Some(2)];
    let seen = drive(&s, &imports, &[table], 12);
    println!(
        "without a table: {without:?}
with the table: {seen:?}"
    );
    assert_eq!(seen.first_lane[0], Some(0), "it starts in lane 0");
    assert_eq!(
        seen.turn[0],
        Some(s.turn_1_2),
        "it commits from lane 1 into lane 2"
    );
    assert_eq!(seen.exit[0], Some(2));
}

/// The refusals, each with nothing set: a movement the network does not have, a lane the
/// direction does not have, a trip not held, a route with no next segment, and a grant made
/// before the table into another exit lane. An empty table clears one.
#[test]
fn a_table_the_network_cannot_take_is_refused() {
    let s = small();
    let len = s.net.segments[0].length_m;
    let mut c = core(&s);
    c.begin_frame(&[], &[]);
    let r = import(&s, 1, 1, len - 60.0, 10.0);
    c.put(&r).unwrap();
    let slot = |c: &Core| {
        c.veh
            .iter()
            .position(|v| v.phase == Phase::Driving && v.trip.trip == r.trip)
            .unwrap()
    };
    let has_table = |c: &Core| c.veh[slot(c)].flags & flag::EMB_EXIT_TABLE != 0;
    let cases: [(&[Option<u8>], ExitLanesError); 5] = [
        (
            &[Some(1)],
            ExitLanesError::NoSuchMovement { entry: 0, exit: 1 },
        ),
        (
            &[None, Some(0)],
            ExitLanesError::NoSuchMovement { entry: 1, exit: 0 },
        ),
        (
            &[None, Some(3)],
            ExitLanesError::NoSuchMovement { entry: 1, exit: 3 },
        ),
        (
            &[None, None, Some(0)],
            ExitLanesError::NoSuchMovement { entry: 2, exit: 0 },
        ),
        (
            &[None, None, None, Some(1)],
            ExitLanesError::NoSuchLane { entry: 3 },
        ),
    ];
    for (t, e) in cases {
        assert_eq!(c.set_exit_lanes(r.trip, t), Err(e), "{t:?}");
        assert!(!has_table(&c));
    }
    assert_eq!(
        c.set_exit_lanes(TripId(99), &[None, Some(2)]),
        Err(ExitLanesError::NotOnRoad)
    );
    assert_eq!(c.set_exit_lanes(r.trip, &[None, Some(2)]), Ok(()));
    assert!(has_table(&c));
    assert_eq!(c.set_exit_lanes(r.trip, &[]), Ok(()));
    assert!(!has_table(&c));

    // No next segment: a second vehicle whose route is empty.
    let mut r2 = import(&s, 2, 2, 10.0, 0.0);
    r2.route = Route::default();
    c.put(&r2).unwrap();
    assert_eq!(
        c.set_exit_lanes(r2.trip, &[None, None, Some(2)]),
        Err(ExitLanesError::NoNextMovement)
    );

    // A grant from lane 1 into lane 1, made before the table, is kept.
    c.frame_ticks_left(4);
    let mut granted = false;
    for _ in 0..4 {
        c.tick_decide();
        c.tick_move();
        c.tick_commit();
        let v = &c.veh[slot(&c)];
        if v.ncommit > 0 && !c.net.lanes[v.lane as usize].is_box() {
            granted = true;
            break;
        }
    }
    assert!(granted, "it holds a grant on its lane");
    assert_eq!(
        c.set_exit_lanes(r.trip, &[None, Some(2)]),
        Err(ExitLanesError::Granted { entry: 1, exit: 1 })
    );
    assert!(!has_table(&c));
}

/// A frame of four pieces (four `advance` calls of one tick each, and a last one of half a
/// tick): after each, `speeds` gives exactly the hand-back's vehicles, order and speeds.
/// Would prove it wrong: any difference, or no vehicle moving between pieces.
#[test]
fn the_speeds_at_each_piece_s_end_are_the_hand_back_s() {
    let s = small();
    let len = s.net.segments[0].length_m;
    let mut c = core(&s);
    let mut changed = 0;
    let (mut hb, mut sp, mut last) = (Vec::<Handback>::new(), Vec::<VehicleSpeed>::new(), vec![]);
    for f in 0..6 {
        c.begin_frame(&[], &[]);
        if f == 0 {
            c.put(&import(&s, 1, 1, len - 30.0, 0.0)).unwrap();
            c.put(&import(&s, 2, 1, len - 90.0, 10.0)).unwrap();
            c.put(&import(&s, 3, 2, len - 60.0, 6.0)).unwrap();
        }
        for piece in [TICK_US, TICK_US, TICK_US, TICK_US, TICK_US / 2] {
            c.advance(SimDuration(piece));
            hb.clear();
            c.handback(&mut hb);
            sp.clear();
            c.speeds(&mut sp);
            assert_eq!(hb.len(), sp.len());
            for (h, x) in hb.iter().zip(&sp) {
                assert_eq!((h.key, h.trip), (x.key, x.trip));
                assert_eq!(h.speed_m_s.to_bits(), x.speed_m_s.to_bits());
            }
            let now: Vec<u32> = sp.iter().map(|x| x.speed_m_s.to_bits()).collect();
            changed += (now != last) as u32;
            last = now;
        }
    }
    assert!(
        changed > 10,
        "the speeds changed between pieces {changed} times"
    );
}
