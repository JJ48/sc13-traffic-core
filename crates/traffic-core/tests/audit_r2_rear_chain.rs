//! With the flow pack's budget of eight grants (`MAX_COMMITS`), a 14 m bus
//! goes through a chain of 5 to 8 short boxes (0.5 m boxes after 2 m links) with its rear still
//! in the first box while its front leaves the fifth, sixth, ... With `REAR_UP_MAX = 3`
//! upstream rear holds, `hold_rear_up` had to give up the oldest (the first box) with the rear
//! still in it. Now `REAR_UP_MAX = MAX_COMMITS - 1`: with `rear_mov` every box of the chain the
//! budget grants stays held until the bus's rear has left it, and none is ever given up
//! (`EmbStats::rear_up_evicted`).
mod common;

use common::*;
use traffic_contract::embedded::{
    EmbeddedStep, LaneLengths, Route, TurnLength, VehicleImport, VehicleKey,
};
use traffic_contract::*;
use traffic_core::net::Net;
use traffic_core::rules::{Rules, SignalKind};
use traffic_core::state::{Phase, Veh, MAX_COMMITS, REAR_UP_MAX};
use traffic_core::{Config, Core};

const BUS_LEN: f32 = 14.0;
const LINK_LEN: f32 = 2.0;
const SHORT_BOX: f32 = 0.5;
const TICK_US: u64 = 250_000;
const NONE: u32 = u32::MAX;

/// Two rows of `n + 2` junctions: the top row's segments are 176 m, `n - 1` links of 2 m (J1
/// to Jn, 26 m apart less the 12 m set-backs) and 176 m.
fn city(n: usize) -> Network {
    let mut xs = vec![0.0f32, 200.0];
    for _ in 1..n {
        let x = xs[xs.len() - 1] + 2.0 * 12.0 + LINK_LEN;
        xs.push(x);
    }
    let x = xs[xs.len() - 1] + 200.0;
    xs.push(x);
    grid_at(&xs, &[0.0, 200.0], 1, &[], false).net
}

fn bus() -> VehicleType {
    VehicleType {
        id: VehicleTypeId(40),
        length_m: BUS_LEN,
        front_m: 10.0,
        acceleration_m_s2: 0.5,
        braking_m_s2: 1.0,
        top_speed_m_s: 6.0,
    }
}

struct Way {
    /// The road lanes along the top row: before J1, the `n - 1` links, after Jn.
    roads: Vec<u32>,
    /// The straight movements through J1 .. Jn.
    movs: Vec<u32>,
}

fn way(c: &Core, n: usize) -> Way {
    let net = &c.net;
    let roads: Vec<u32> = (0..=n)
        .map(|seg| net.lane_of(Net::node_of(seg, Direction::AToB), 0))
        .collect();
    let movs = roads
        .windows(2)
        .map(|w| {
            (0..net.movements.len() as u32)
                .find(|&m| {
                    let mv = &net.movements[m as usize];
                    mv.from_lane == w[0] && mv.to_lane == w[1]
                })
                .expect("the straight movement")
        })
        .collect();
    Way { roads, movs }
}

/// The embedded core, flow pack on, 0.25 s ticks, the straight boxes through J1 .. Jn 0.5 m.
fn core(net: &Network, n: usize) -> (Core, Way) {
    let cfg = Config {
        tick_s: TICK_US as f64 / 1e6,
        threads: 1,
        max_vehicles: 64,
        ..Config::default()
    };
    let mut c = Core::new(cfg, Rules::lane3(SignalKind::default()));
    c.build_embedded(net, &LaneLengths::default());
    let w = way(&c, n);
    let turns = w
        .movs
        .iter()
        .map(|&m| {
            let mv = c.net.movements[m as usize];
            TurnLength {
                junction: mv.junction,
                turn: mv.turn,
                length_m: SHORT_BOX,
            }
        })
        .collect();
    let lengths = LaneLengths {
        roads: Vec::new(),
        turns,
    };
    let mut c = Core::new(cfg, Rules::lane3(SignalKind::default()));
    c.p.flow_pack = 1;
    c.build_embedded(net, &lengths);
    let w = way(&c, n);
    for &l in &w.roads[1..n] {
        assert!((c.net.lanes[l as usize].length - LINK_LEN).abs() < 0.01);
    }
    for &m in &w.movs {
        let b = c.net.movements[m as usize].lane;
        assert!((c.net.lanes[b as usize].length - SHORT_BOX).abs() < 0.01);
    }
    (c, w)
}

fn bus_on(n: usize, offset_m: f32, speed: f32) -> VehicleImport {
    let mut r = Route::default();
    for s in 1..=n {
        r.next[s - 1] = s as u32;
    }
    r.len = n as u8;
    VehicleImport {
        key: VehicleKey { slot: 1, stamp: 1 },
        trip: TripId(1),
        vehicle: bus(),
        place: Place::Road {
            segment: 0,
            direction: Direction::AToB,
            lane: 0,
            offset_m,
        },
        speed_m_s: speed,
        route: r,
        entering: false,
    }
}

fn bus_of(c: &Core) -> Option<Veh> {
    c.veh
        .iter()
        .find(|v| v.trip.trip.0 == 1 && v.phase == Phase::Driving)
        .copied()
}

/// The lanes of the way in order (road, box, road, box, ..., road), each with where it starts.
fn path(c: &Core, w: &Way) -> Vec<(u32, f32)> {
    let mut out = Vec::new();
    let mut at = 0.0f32;
    for (k, &r) in w.roads.iter().enumerate() {
        out.push((r, at));
        at += c.net.lanes[r as usize].length;
        if let Some(&m) = w.movs.get(k) {
            let b = c.net.movements[m as usize].lane;
            out.push((b, at));
            at += c.net.lanes[b as usize].length;
        }
    }
    out
}

/// Drives the bus from 30 m before J1 through the chain of `n` short boxes, one tick a frame,
/// and checks at every tick: the invariants; every box the bus's body still spans (its front
/// past the box's start, its rear short of its end) is held; every box its rear has left is
/// free. Returns the most boxes the body spanned at once, the most upstream rear holds held
/// at once, and the ticks the first box was held with the front out of the last box.
fn drive(n: usize) -> (usize, usize, u32) {
    let net = city(n);
    let (mut c, w) = core(&net, n);
    assert!(c.flow_on());
    let clock = c.clock();
    let first = c.net.lanes[w.roads[0] as usize].length;
    c.take_over(clock, &[bus_on(n, first - 30.0 - 10.0, 3.0)]);
    let path = path(&c, &w);
    let (mut most_spanned, mut most_up, mut first_held_late) = (0usize, 0usize, 0u32);
    for tick in 0..2000 {
        c.begin_frame(&[], &[]);
        c.advance(SimDuration(TICK_US));
        if let Err(e) = c.check_invariants() {
            panic!("n {n} tick {tick}: {e}");
        }
        let Some(v) = bus_of(&c) else {
            panic!("n {n} tick {tick}: the bus is gone");
        };
        let k = path
            .iter()
            .position(|&(l, _)| l == v.lane)
            .expect("on the way");
        let front = path[k].1 + v.s;
        let rear = front - BUS_LEN;
        let occ: Vec<u16> = w
            .movs
            .iter()
            .map(|&m| c.lists.occupants[m as usize])
            .collect();
        let what = format!(
            "n {n} tick {tick}: front on lane {} s {:.2} ({front:.2} along), rear {rear:.2}; \
             held {occ:?} (rear_mov {}, rear_up {:?})",
            v.lane,
            v.s,
            v.rear_mov,
            v.rear_up_movs().collect::<Vec<_>>()
        );
        let mut spanned = 0;
        for b in 0..n {
            let (_, start) = path[2 * b + 1];
            let end = start + SHORT_BOX;
            if front > start + 0.01 && rear < end - 0.01 {
                spanned += 1;
                assert!(
                    occ[b] >= 1,
                    "{what}: box {} let go, body still in it",
                    b + 1
                );
            }
            if rear > end + 0.01 {
                assert_eq!(occ[b], 0, "{what}: box {} still held, rear out", b + 1);
            }
        }
        most_spanned = most_spanned.max(spanned);
        most_up = most_up.max(v.rear_up_movs().count());
        let (_, last_end) = path[2 * n];
        if front > last_end + 0.01 && rear < path[1].1 + SHORT_BOX - 0.01 {
            assert!(v.holds_rear_up(w.movs[0]), "{what}: J1 by an upstream hold");
            first_held_late += 1;
        }
        assert_eq!(
            c.emb_stats().rear_up_evicted,
            0,
            "{what}: an upstream rear hold given up"
        );
        if v.lane == w.roads[n] && v.s >= BUS_LEN + 1.0 {
            for (b, &m) in w.movs.iter().enumerate() {
                assert_eq!(
                    c.lists.occupants[m as usize],
                    0,
                    "n {n}: box {} held",
                    b + 1
                );
            }
            assert!(c.lists.occupants.iter().all(|&o| o == 0));
            let v = bus_of(&c).expect("driving");
            assert!(!v.has_rear_up() && v.rear_mov == NONE);
            return (most_spanned, most_up, first_held_late);
        }
    }
    panic!("n {n}: the bus did not get through the chain");
}

#[test]
fn the_rear_hold_slots_cover_the_grant_budget() {
    assert_eq!(REAR_UP_MAX + 1, MAX_COMMITS);
}

#[test]
fn a_bus_through_five_to_eight_short_boxes_holds_each_until_its_rear_has_left_it() {
    for n in 5..=8 {
        let (spanned, up, late) = drive(n);
        println!(
            "n {n}: most boxes spanned at once {spanned}, most upstream holds {up}, \
             ticks J1 held with the front out of J{n} {late}"
        );
        // 14 m over 2.5 m a box and link: the body spans five or six boxes at once, more
        // than the three upstream slots of before plus `rear_mov`.
        assert!(spanned >= 5, "n {n}: the body spanned {spanned} boxes");
        assert!(up >= 4, "n {n}: {up} upstream holds (beyond the old three)");
        if n <= 6 {
            assert!(
                late >= 1,
                "n {n}: J1 held with the front out of the last box"
            );
        }
    }
}
