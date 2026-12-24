//! A wrong lane before a short road (CONTRACT 27.14 (i)). East of its signal the avenue of
//! `common/tee.rs` goes on over a short link to a corner, where only the kerb lane turns south to
//! the town. The town's cars come up in the middle lane, the kerb lane beside them full. Live, one
//! stood at its line on the green, and the middle lane behind it.
#[path = "common/tee.rs"]
mod tee;

use tee::{Shape, BEYOND, EAST, SOUTH, STEM, TOWN, WEST};
use traffic_contract::{embedded::*, *};
use traffic_core::rules::Rules;
use traffic_core::state::Phase;
use traffic_core::{lane_flow, Config, Core};
use Direction::{AToB, BToA};

#[derive(Debug, Default)]
struct Seen {
    turners: u32,
    arrived: u32,
    /// Seconds a turner stood, the first of its lane, on a green (or where nothing stops the
    /// road) with nobody in its way: it asked for nothing, or for a way that ends (the grant
    /// test's 5).
    dead_s: u32,
    /// The longest such stand.
    longest_s: u32,
}

/// A town car of `len` m every 60 s in the middle lane, a car every `every` s in both others.
fn run(s: Shape, flow_pack: u8, rules: u8, len: f32, every: u32) -> Seen {
    let net = tee::network(s);
    let mut c = Core::new(Config::host_default(1, 1024, 1), Rules::host_default());
    c.p.flow_pack = flow_pack;
    c.p.s_queue = 2.0;
    c.lane_flow = rules;
    c.set_own_routes(12);
    c.set_hold_arrivals(true);
    c.set_own_signals(&tee::signals(&net));
    c.build_embedded(&net, &LaneLengths::default());
    c.take_over(c.clock(), &[]);
    let (mut out, mut hb, mut id) = (Seen::default(), Vec::<Handback>::new(), 1u32);
    let mut town = std::collections::HashMap::<u32, u32>::new();
    let away = [(TOWN, AToB), (WEST, BToA), (STEM, BToA)].map(|(r, d)| (tee::ix(s, r), d));
    let beyond = (tee::ix(s, BEYOND), AToB);
    for t in (0..3000u32).step_by(2) {
        c.begin_frame(&[], &[]);
        for h in &hb {
            let Place::Road {
                segment,
                direction,
                offset_m,
                ..
            } = h.place
            else {
                continue;
            };
            let at = (segment, direction);
            let ours = town.contains_key(&h.trip.0);
            if offset_m > 60.0 && (away.contains(&at) || at == beyond && !ours) {
                out.arrived += u32::from(ours);
                c.take_off(h.trip);
            }
        }
        let mut put = |c: &mut Core, from: (u32, Direction, u8, f32), to, len| {
            let l = c.net.lane_of(tee::node(s, from.0, from.1), from.2);
            let free = c.veh.iter().all(|v| {
                v.phase != Phase::Driving || v.lane != l || v.s - v.trip.vehicle.length_m > 22.0
            });
            if free {
                c.put(&tee::vehicle(s, id, len, from, to)).unwrap();
                id += 1;
            }
            free.then_some(id - 1)
        };
        if t % every == 0 {
            for k in [0, 2] {
                put(&mut c, (WEST, AToB, k, 13.0), (BEYOND, AToB, 250.0), 5.78);
            }
        }
        if t % 60 == 30 {
            if let Some(i) = put(&mut c, (WEST, AToB, 1, 100.0), (TOWN, AToB, 200.0), len) {
                town.insert(i, 0);
                out.turners += 1;
            }
        }
        if t % 40 == 0 {
            put(&mut c, (STEM, AToB, 0, 13.0), (WEST, BToA, 250.0), 5.78);
        }
        if t % 40 == 20 && s.corner_signal {
            put(&mut c, (SOUTH, AToB, 1, 13.0), (BEYOND, AToB, 250.0), 5.78);
        }
        c.advance(SimDuration(2_000_000));
        c.check_invariants().unwrap();
        hb.clear();
        c.handback(&mut hb);
        for (i, v) in c.veh.iter().enumerate() {
            if v.phase != Phase::Driving {
                continue;
            }
            let Some(stood) = town.get_mut(&v.trip.trip.0) else {
                continue;
            };
            let l = &c.net.lanes[v.lane as usize];
            let approach = [WEST, EAST].map(|r| tee::node(s, r, AToB));
            let light = traffic_core::junction::approach_light(&c.net, &c.sig, v.lane);
            let dead = !l.is_box()
                && approach.contains(&l.node)
                && v.v < 0.05
                && v.ncommit == 0
                && light.is_none_or(|x| x == Light::Green)
                && c.lists.lane(v.lane).first() == Some(&(i as u32))
                && matches!(c.grant_refusal(i), None | Some(5));
            *stood = if dead { *stood + 2 } else { 0 };
            out.dead_s += if dead { 2 } else { 0 };
            out.longest_s = out.longest_s.max(*stood);
        }
    }
    assert_eq!(c.output().stats.red_crossings, 0);
    out
}

fn shape(link: f32, corner_signal: bool) -> Shape {
    Shape {
        link: Some(link),
        corner_signal,
        dual_left: false,
    }
}

/// A truck, no lane of the link long enough to change in: the middle lane leads onto the link
/// and no further its way. It takes its turn on, over the link, as it comes to the line.
#[test]
fn a_dead_chain_is_a_wrong_lane() {
    for every in [8, 14] {
        let s = shape(12.0, false);
        let r = run(s, 1, lane_flow::ALL, 12.0, every);
        println!("every {every} s: {r:?}");
        assert!(r.turners > 40 && r.arrived + 12 >= r.turners, "{r:?}");
        assert!(r.dead_s <= r.turners && r.longest_s <= 6, "{r:?}");
        // The rule before: it stood there.
        let before = run(s, 1, lane_flow::ALL & !lane_flow::ROLL, 12.0, every);
        println!("without: {before:?}");
        assert!(before.dead_s > 4 * r.dead_s, "{before:?}");
    }
}

/// A link of 38 m, long enough to change in with luck, whose end nothing controls: a car that
/// finds no place goes straight on without a stop.
#[test]
fn a_wrong_lane_at_an_open_end_does_not_stop() {
    for len in [5.78, 12.0] {
        for every in [8, 14] {
            let s = shape(38.0, false);
            let r = run(s, 1, lane_flow::ALL, len, every);
            println!("{len} m, every {every} s: {r:?}");
            assert!(r.turners > 40 && r.arrived + 12 >= r.turners, "{r:?}");
            assert_eq!(r.dead_s, 0, "{r:?}");
        }
    }
}

/// With a signal at the link's end too: none stands for a turn it cannot make.
#[test]
fn nor_at_a_signal() {
    for len in [5.78, 12.0] {
        for every in [8, 14] {
            let r = run(shape(38.0, true), 1, lane_flow::ALL, len, every);
            println!("{len} m, every {every} s: {r:?}");
            assert!(r.turners > 40 && r.arrived + 12 >= r.turners, "{r:?}");
            assert!(r.longest_s <= 4, "{r:?}");
        }
    }
}
