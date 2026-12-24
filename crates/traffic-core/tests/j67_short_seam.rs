//! v1.0 blocker 1, Las Vegas Junction 67: a side road whose last 41 m before the light (17 m of
//! them before the stop line) lie behind a plain two-leg seam. The signal saw the two or three
//! cars on that piece only and gave the road its minimum green, the junction's keep-clear rule
//! held the queue at the seam, and cars in the wrong lane could sort themselves on the last 80 m
//! only.
//!
//! With the flow pack a true two-leg seam is no junction (`Net::build_seams`): the signal counts
//! what is before it, up to 120 m from the line; a car goes over it behind the one ahead without
//! the room test; and a car takes the lane of its turn from the start of the road.
//!
//! The network is the game's (`common/j67.rs`), the step as the v1 preset sets it.
#![allow(clippy::too_many_lines)]
#[path = "common/j67.rs"]
mod j67;

use std::sync::{Arc, Mutex};

use traffic_contract::{embedded::*, *};
use traffic_core::rules::actuated::{Actuated, ActuatedParams};
use traffic_core::rules::following::{Idm, IdmParams};
use traffic_core::rules::signal_core::{other_waits, SignalTiming};
use traffic_core::rules::{Rules, SignalController, SignalInputs, SignalState};
use traffic_core::state::Phase;
use traffic_core::{Config, Core};

use Direction::{AToB, BToA};

const TICK_S: u32 = 2;

/// Why a green ended, in `actuated_end`'s order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Why {
    MaxGreen,
    Spillback,
    GapOut,
    Pressure,
    Other,
}

#[derive(Clone, Copy, Debug)]
struct Ended {
    group: usize,
    green_s: f32,
    why: Why,
}

/// The live actuated controller, with every green's end written down.
#[derive(Clone, Debug)]
struct Logged {
    inner: Actuated,
    log: Arc<Mutex<Vec<Ended>>>,
}

impl SignalController for Logged {
    fn reset(&self, s: &mut SignalState) {
        self.inner.reset(s);
    }
    fn timing(&self) -> Option<SignalTiming> {
        self.inner.timing()
    }
    fn update(&self, s: &mut SignalState, i: &SignalInputs) {
        let was = *s;
        self.inner.update(s, i);
        let mut log = self.log.lock().unwrap();
        for g in 0..2 {
            if was.lights[g] != Light::Green || s.lights[g] == Light::Green {
                continue;
            }
            let t = self.inner.params.timing;
            let mut b = was;
            b.in_phase_s += i.dt_s;
            let since = if i.presence[g] {
                0.0
            } else {
                was.since_presence_s[g] + i.dt_s
            };
            let (pg, ph) = (i.pressure[g], i.pressure[1 - g]);
            let why = if !other_waits(&b, i, 1 - g) {
                Why::Other
            } else if b.in_phase_s >= t.max_green_s {
                Why::MaxGreen
            } else if i.queue[g] > 0 && pg <= 0.0 && ph > 0.0 {
                Why::Spillback
            } else if since >= t.gap_s {
                Why::GapOut
            } else {
                Why::Pressure
            };
            log.push(Ended {
                group: g,
                green_s: b.in_phase_s,
                why,
            });
        }
    }
}

fn car(braking: f32) -> VehicleType {
    VehicleType {
        id: VehicleTypeId(12),
        length_m: 5.78,
        front_m: 3.96,
        acceleration_m_s2: 0.07,
        braking_m_s2: braking,
        top_speed_m_s: 5.0,
    }
}

/// The step as the v1 preset runs it (yellow 12, all-red 4, braking 3 x 0.12, standing gap 2 m,
/// the step's own routes and signals), the flow pack on or off.
fn core(net: &Network, flow: u8, log: &Arc<Mutex<Vec<Ended>>>) -> Core {
    let timing = SignalTiming {
        max_green_s: 180.0,
        yellow_s: 12.0,
        all_red_s: 4.0,
        ..SignalTiming::default()
    };
    let mut c = Core::new(
        Config::host_default(1, 1024, 1),
        Rules {
            following: Box::new(Idm {
                params: IdmParams {
                    jam_spacing_m: 2.0,
                    ..Default::default()
                },
            }),
            signals: Box::new(Logged {
                inner: Actuated {
                    params: ActuatedParams { timing },
                },
                log: log.clone(),
            }),
            ..Rules::host_default()
        },
    );
    c.p.flow_pack = flow;
    c.p.s_queue = 2.0;
    c.p.own_plan_budget = 256;
    c.lane_plan = Some(j67::plan());
    c.set_own_routes(12);
    c.set_hold_arrivals(true);
    c.set_own_signals(&[j67::j67_ix(net)]);
    c.build_embedded(net, &j67::lengths(net));
    c.take_over(c.clock(), &[]);
    c
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Way {
    /// Side road, left onto the avenue's east leg; right onto its west leg.
    SideLeft,
    SideRight,
    /// The avenue, straight on.
    FromEast,
    FromWest,
}

fn veh(id: u32, way: Way, lane: u8) -> VehicleImport {
    let (seg, dir, path, out) = match way {
        Way::SideLeft => (762, BToA, [181, 180, 257, 279], 279),
        Way::SideRight => (762, BToA, [181, 180, 258, 179], 179),
        Way::FromEast => (257, AToB, [258, 179, 0, 0], 179),
        Way::FromWest => (258, AToB, [257, 279, 0, 0], 279),
    };
    let mut route = Route {
        len: 0,
        stop: Some(Stop {
            segment: j67::ix(out),
            direction: BToA,
            offset_m: 140.0,
            road_types: u64::MAX,
            reach_before_m: 4.0,
            either_direction: false,
        }),
        ..Default::default()
    };
    for &s in path.iter().filter(|&&s| s != 0) {
        route.next[route.len as usize] = j67::ix(s);
        route.len += 1;
    }
    VehicleImport {
        key: VehicleKey { slot: id, stamp: 1 },
        trip: TripId(id),
        vehicle: car(0.36),
        place: Place::Road {
            segment: j67::ix(seg),
            direction: dir,
            lane,
            offset_m: 7.0,
        },
        speed_m_s: 3.0,
        route,
        entering: false,
    }
}

#[derive(Clone, Copy, Debug)]
struct Demand {
    /// Seconds between cars: the side road, each way of the avenue.
    side_s: f32,
    avenue_s: f32,
    /// Half of the side road's cars start in the lane they do not turn from.
    mixed: bool,
}

/// 800 cars on the side road and 350 each way on the avenue in 10,000 game s.
const LIVE: Demand = Demand {
    side_s: 12.5,
    avenue_s: 28.5,
    mixed: false,
};
const SECS: u32 = 10_000;

#[derive(Debug, Default)]
struct Run {
    /// Cars given to the step, and out of the network again: the side road's, the avenue's.
    put: [u32; 2],
    through: [u32; 2],
    /// Cars the start had no room for at the end.
    backlog: [u32; 2],
    trip_s: [f64; 2],
    /// Greens ended: per group, by reason, and their mean length.
    greens: [Vec<Ended>; 2],
    /// Greens of the side road that ended within 4 s of the minimum with 12 cars or more
    /// behind n178.
    starved: u32,
    /// Mean cars on 180, 181, 762 toward the signal.
    occ: [f64; 3],
    /// Car-seconds standing on 181 within 12 m of n178 while 180's lane ahead moves on green or
    /// has 8 m free.
    seam_stand_s: f64,
    /// Car-ticks stood in Junction 67's box with no room beyond.
    box_stands: u32,
    end_behind: Vec<u32>,
    /// Every hand-back's bits, and the state's at the end.
    bits: u64,
}

fn run(flow: u8, d: Demand, secs: u32) -> Run {
    let net = j67::network(true);
    let log = Arc::new(Mutex::new(Vec::new()));
    let mut c = core(&net, flow, &log);
    assert_eq!(c.flow_on(), flow == 1);
    let n = |id, dir| j67::node(id, dir);
    let side = [n(180, BToA), n(181, BToA), n(762, BToA)];
    let mut out = Run::default();
    let mut due = [0.0f32; 4];
    let ways = [Way::SideLeft, Way::SideRight, Way::FromEast, Way::FromWest];
    let mut wait: [Vec<Way>; 3] = Default::default();
    let mut at = std::collections::HashMap::new();
    let mut id = 1u32;
    let mut hb: Vec<Handback> = Vec::new();
    let mut rc = Vec::new();
    let mut seen = 0usize;
    due[1] = d.side_s;
    due[3] = 0.5 * d.avenue_s;
    for t in 0..secs / TICK_S {
        let now = (t * TICK_S) as f32;
        for k in 0..4 {
            let every = if k < 2 { 2.0 * d.side_s } else { d.avenue_s };
            while now >= due[k] {
                due[k] += every;
                wait[[0, 0, 1, 2][k]].push(ways[k]);
            }
        }
        c.begin_frame(&[], &[]);
        for h in &hb {
            if let Place::Road {
                segment,
                direction: BToA,
                offset_m,
                ..
            } = h.place
            {
                if (segment == j67::ix(279) || segment == j67::ix(179)) && offset_m > 60.0 {
                    c.take_off(h.trip);
                    if let Some((g, t0)) = at.remove(&h.trip.0) {
                        out.through[g] += 1;
                        out.trip_s[g] += f64::from(now) - f64::from(t0);
                    }
                }
            }
        }
        for (q, list) in wait.iter_mut().enumerate() {
            let g = usize::from(q > 0);
            let mut k = 0;
            while k < list.len() {
                let way = list[k];
                let lane = match way {
                    Way::SideLeft => u8::from(d.mixed && id % 4 < 2),
                    Way::SideRight => u8::from(!(d.mixed && id % 4 < 2)),
                    _ => (id % 3) as u8,
                };
                let seg = [762, 257, 258][q];
                let dir = if q == 0 { BToA } else { AToB };
                let node = j67::node(seg, dir) as u32;
                let clear = c.veh.iter().all(|v| {
                    v.phase != Phase::Driving
                        || v.lane != c.net.lane_of(node, lane)
                        || v.s - v.trip.vehicle.length_m > 7.0 + 8.0
                });
                if clear {
                    c.put(&veh(id, way, lane)).unwrap();
                    at.insert(id, (g, now));
                    out.put[g] += 1;
                    id += 1;
                    list.remove(k);
                } else {
                    k += 1;
                }
            }
        }
        c.advance(SimDuration(u64::from(TICK_S) * 1_000_000));
        c.check_invariants()
            .unwrap_or_else(|e| panic!("t {now}: {e}"));
        hb.clear();
        c.handback(&mut hb);
        out.bits = (out.bits ^ vectors::handback_digest(&hb)).wrapping_mul(0x0100_0000_01b3);
        rc.clear();
        c.route_changes(&mut rc);
        for (o, &nd) in out.occ.iter_mut().zip(&side) {
            *o += f64::from(c.lists.node_vehicles[nd]);
        }
        out.box_stands += j67::box_stands(&c, |j| net.junctions[j as usize].id.0 == j67::J67);
        let l180 = side[0] as u32;
        for v in c.veh.iter().filter(|v| v.phase == Phase::Driving) {
            let l = &c.net.lanes[v.lane as usize];
            if l.node == side[1] as u32 && l.length - v.s < 12.0 && v.v < c.p.standing_speed {
                let ahead = c.net.lane_of(l180, l.lane_no);
                let room = traffic_core::junction::free_at_start(&c.net, &c.veh, &c.lists, ahead);
                if room >= 8.0 {
                    out.seam_stand_s += f64::from(TICK_S);
                }
            }
        }
        let l = log.lock().unwrap();
        while seen < l.len() {
            let e = l[seen];
            seen += 1;
            if e.group == 1 {
                let behind = c.lists.node_vehicles[side[1]] + c.lists.node_vehicles[side[2]];
                out.end_behind.push(u32::from(behind));
                out.starved += u32::from(e.green_s <= 36.0 && behind >= 12);
            }
            out.greens[e.group].push(e);
        }
    }
    for o in &mut out.occ {
        *o /= f64::from(secs / TICK_S);
    }
    out.bits ^= c.state_hash();
    out.backlog = [wait[0].len() as u32, (wait[1].len() + wait[2].len()) as u32];
    out
}

fn mean_green(e: &[Ended]) -> f32 {
    e.iter().map(|x| x.green_s).sum::<f32>() / e.len().max(1) as f32
}

/// One run in a line, for `--no-capture`.
fn show(name: &str, d: Demand, r: &Run) {
    let e = &r.greens[1];
    let by = |w: Why| e.iter().filter(|x| x.why == w).count();
    println!(
        "{name}, a side car every {} s{}, an avenue car every {} s each way: side road {} through of {} (+{} with no room to start), {:.0} s each; greens {} of {:.0} s, {} at the minimum with 12 cars or more waiting; ended by max green {}, spillback {}, gap-out {}, pressure {}; cars on 180 / 181 / 762 {:.1} / {:.1} / {:.1}, {:.0} s stood at the seam with room ahead; avenue {} of {} (+{}), {:.0} s each",
        d.side_s,
        if d.mixed { " (half in the wrong lane)" } else { "" },
        d.avenue_s,
        r.through[0],
        r.put[0],
        r.backlog[0],
        r.trip_s[0] / f64::from(r.through[0].max(1)),
        e.len(),
        mean_green(e),
        r.starved,
        by(Why::MaxGreen),
        by(Why::Spillback),
        by(Why::GapOut),
        by(Why::Pressure),
        r.occ[0],
        r.occ[1],
        r.occ[2],
        r.seam_stand_s,
        r.through[1],
        r.put[1],
        r.backlog[1],
        r.trip_s[1] / f64::from(r.through[1].max(1)),
    );
}

/// The demand under which the unfixed step fell into the starved state and stayed in it: of 800
/// cars a side road of this size carries easily, 468, 585 and 536 came through, 638 of 1,250.
const COLLAPSED: [Demand; 4] = [
    Demand {
        side_s: 12.5,
        avenue_s: 14.0,
        mixed: true,
    },
    Demand {
        side_s: 12.5,
        avenue_s: 7.0,
        mixed: true,
    },
    Demand {
        side_s: 12.5,
        avenue_s: 5.0,
        mixed: true,
    },
    Demand {
        side_s: 8.0,
        avenue_s: 7.0,
        mixed: true,
    },
];

/// The side road carries its demand; no green ends at the minimum with a queue behind the seam.
fn flows(d: Demand) {
    let r = run(1, d, SECS);
    show("flow pack", d, &r);
    let asked = (SECS as f32 / d.side_s) as u32;
    // All but those still on their way at the end (100 to 250 s each).
    let under_way = (250.0 / d.side_s) as u32;
    assert_eq!(r.backlog[0], 0, "{d:?}");
    assert!(r.through[0] + under_way >= asked, "{d:?}: {}", r.through[0]);
    assert!(r.starved == 0, "{d:?}: {} starved greens", r.starved);
    // The avenue keeps its own.
    let asked = (2.0 * SECS as f32 / d.avenue_s) as u32;
    assert!(r.through[1] + 60 >= asked, "{d:?}: {}", r.through[1]);
    assert_eq!(r.box_stands, 0, "{d:?}: the junction's own keep-clear");
    // No car waits at the seam while there is room beyond it (one that comes to a stand there
    // stands a tick or two before it goes on).
    assert!(r.seam_stand_s <= 60.0, "{d:?}: {} s", r.seam_stand_s);
}

#[test]
fn the_side_road_carries_the_live_demand() {
    flows(LIVE);
}

#[test]
fn it_does_not_collapse_beside_the_avenue() {
    flows(COLLAPSED[0]);
}

#[test]
fn it_does_not_collapse_beside_a_busy_avenue() {
    flows(COLLAPSED[1]);
}

#[test]
fn it_does_not_collapse_beside_a_full_avenue() {
    flows(COLLAPSED[2]);
}

#[test]
fn it_does_not_collapse_under_a_heavier_demand() {
    flows(COLLAPSED[3]);
}

/// The same bits on every platform (pinned: 64-bit and 32-bit builds both have to give these).
#[test]
fn the_seam_rules_give_the_same_bits_on_every_platform() {
    let r = run(1, COLLAPSED[0], 3000);
    println!("bits {:#018x}", r.bits);
    assert!(r.through[0] > 100);
    assert_eq!(r.bits, 0x7d05_e396_7998_d793);
}

/// The rule is the flow pack's: with it off the seam holds the queue as before.
#[test]
fn without_the_flow_pack_nothing_changes() {
    let r = run(0, COLLAPSED[0], SECS);
    show("flow pack off", COLLAPSED[0], &r);
    assert!(r.backlog[0] > 100, "{}", r.backlog[0]);
}
