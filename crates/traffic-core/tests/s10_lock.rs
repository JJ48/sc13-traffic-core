//! S10's lock on the bench (lane 2: junctions 237 and 214 joined by segment 259, day c with
//! the lane plan). Two signals joined by a lane too short to stand in (7.7 m, as 259), a
//! chained movement each way: north into J1 = (1, 1), right into the short lane, straight on
//! at J2 = (2, 1); its mirror south into J2, right into the short lane, straight on at J1.
//! Each chain needs its own signal's cross green (group 1) with the other's through green
//! (group 0). Steady traffic on the main road through both and across each; the two actuated
//! controllers start alike, so the cross greens begin together and the chains' two greens
//! do not meet.
mod common;

use common::*;
use traffic_contract::*;
use traffic_core::rules::{Rules, SignalKind};
use traffic_core::{Config, Core};

const XS: [f32; 4] = [0.0, 150.0, 181.7, 331.7];
const YS: [f32; 3] = [0.0, 150.0, 300.0];
/// The short segment, (1, 1) to (2, 1).
const SHORT: u32 = 4;
/// Buildings (origins): segment 3 a→b (eastbound into J1), segment 5 b→a (westbound into
/// J2), segment 10 a→b (northbound into J1), segment 15 b→a (southbound into J2).
const FROM_WEST: u32 = 6;
const FROM_EAST: u32 = 11;
const FROM_SOUTH: u32 = 20;
const FROM_NORTH: u32 = 31;
/// Destinations (seat groups): segment 5 a→b (east of J2), segment 3 b→a (west of J1),
/// segment 14 a→b (north of J1), segment 11 b→a (south of J2).
const EAST: u32 = 10;
const WEST: u32 = 7;
const NORTH: u32 = 28;
const SOUTH: u32 = 23;
/// The chain trips' ids start here.
const CHAIN: u32 = 50_000;
/// The chains' approaches: segment 10 a→b into J1, segment 15 b→a into J2.
const APP_J1: (u32, Direction) = (10, Direction::AToB);
const APP_J2: (u32, Direction) = (15, Direction::BToA);

#[derive(Debug, Default)]
struct Out {
    /// Chain trips delivered, and offered.
    chains: (u32, u32),
    /// Distinct chain trips seen on the short segment `SHORT`.
    chains_short: u32,
    /// The longest a chain head stood within 8 m of its line before it left, s; the mean.
    wait_max_s: f64,
    wait_mean_s: f64,
    /// Seconds of J1's cross green, and of those with J2's through green too; the same for
    /// J2's cross green with J1's through green.
    j1_cross: (f64, f64),
    j2_cross: (f64, f64),
    /// Cross greens of each signal with a chain head waiting at its start, and of those, the
    /// ones in which no chain vehicle left that approach.
    cycles_waiting: u32,
    cycles_unserved: u32,
    /// Every trip delivered.
    delivered: u32,
    /// Right turns on red counted by the step.
    rtor: u64,
    /// Chain vehicle-ticks standing (< 0.1 m/s) on SHORT or in any box.
    chain_short_or_box_stood: u64,
    /// Step's `box_blocked_standing_ticks`.
    box_blocked_standing: u64,
}

fn run(gap_queue: u8, coupling: bool, rtor: bool, hours: f64, lanes: u8) -> Out {
    let net = grid_at(&XS, &YS, lanes, &[(1, 1), (2, 1)], false).net;
    assert!(net.segments[SHORT as usize].length_m < 8.0);
    let cfg = Config {
        tick_s: 1.0,
        threads: 2,
        max_vehicles: 4096,
        ..Config::default()
    };
    let mut core = Core::new(cfg, Rules::lane3(SignalKind::Actuated));
    core.p.gap_queue = gap_queue;
    core.p.signal_coupling = coupling;
    core.p.right_turn_on_red = rtor;
    core.rebuild(&net);
    for gi in 0..net.seat_groups.len() as u32 {
        core.set_free_seats(SimTime(0), gi, 10_000).unwrap();
    }
    let secs = (hours * 3600.0) as u32;
    let mut id = 0u32;
    let add = |core: &mut Core, at: u32, id: u32, from: u32, to: u32| {
        core.add_trip(
            SimTime(u64::from(at) * 1_000_000),
            &trip(id, from, &[to], 10.0),
        )
        .unwrap();
    };
    let mut chains = 0;
    for t in 0..secs {
        // Unequal on the two sides, so that the two controllers are not one by symmetry.
        if t % 40 == 0 {
            add(&mut core, t, id, FROM_WEST, EAST);
            id += 1;
        }
        if t % 50 == 10 {
            add(&mut core, t, id, FROM_EAST, WEST);
            id += 1;
        }
        if t % 60 == 20 {
            add(&mut core, t, id, FROM_SOUTH, NORTH);
            id += 1;
        }
        if t % 90 == 35 {
            add(&mut core, t, id, FROM_NORTH, SOUTH);
            id += 1;
        }
        if t % 180 == 50 {
            add(&mut core, t, CHAIN + chains, FROM_SOUTH, EAST);
            add(&mut core, t, CHAIN + chains + 1, FROM_NORTH, WEST);
            chains += 2;
        }
    }
    let sig = |core: &Core, j: usize| core.net.junctions[j].signal as usize;
    let (s1, s2) = (sig(&core, 5), sig(&core, 6));
    let mut out = Out {
        chains: (0, chains),
        ..Out::default()
    };
    // Per chain trip: when it first stood within 8 m of its line; per approach (J1, J2):
    // whether a head waited at its cross green's start and whether one left since.
    let mut stood: std::collections::HashMap<u32, f64> = Default::default();
    let mut waits: Vec<f64> = Vec::new();
    let mut on_app: std::collections::HashSet<u32> = Default::default();
    let mut on_short: std::collections::HashSet<u32> = Default::default();
    let mut cycle = [(false, false); 2];
    let mut was_green = [false; 2];
    let len = |seg: u32| net.segments[seg as usize].length_m;
    for f in 0..(secs + 3600) {
        core.step(SimDuration::from_secs_f64(1.0), &mut AcceptAll);
        let t = f64::from(f + 1);
        let l1 = core.sig[s1].lights;
        let l2 = core.sig[s2].lights;
        if l1[1] == Light::Green {
            out.j1_cross.0 += 1.0;
            if l2[0] == Light::Green {
                out.j1_cross.1 += 1.0;
            }
        }
        if l2[1] == Light::Green {
            out.j2_cross.0 += 1.0;
            if l1[0] == Light::Green {
                out.j2_cross.1 += 1.0;
            }
        }
        let o = core.output();
        for e in o.events {
            if let Event::Delivered { trip, .. } = e.event {
                out.delivered += 1;
                if trip.0 >= CHAIN {
                    out.chains.0 += 1;
                }
            }
        }
        let mut now_on: std::collections::HashSet<u32> = Default::default();
        let mut waiting = [false; 2];
        for v in o.vehicles {
            if v.trip.0 < CHAIN || v.state == VehicleState::Ended {
                continue;
            }
            if let Place::Road {
                segment,
                direction,
                offset_m,
                ..
            } = v.place
            {
                if segment == SHORT {
                    on_short.insert(v.trip.0);
                    // Rear still in the first box while standing on SHORT (`car` length is 4.5 m).
                    if offset_m < 4.5 && v.speed_m_s < 0.1 {
                        out.chain_short_or_box_stood += 1;
                    }
                }
                for (k, app) in [APP_J1, APP_J2].into_iter().enumerate() {
                    if (segment, direction) == app {
                        now_on.insert(v.trip.0);
                        if len(segment) - offset_m < 8.0 && v.speed_m_s < 0.1 {
                            stood.entry(v.trip.0).or_insert(t);
                            waiting[k] = true;
                        }
                    }
                }
            } else if matches!(v.place, Place::Box { .. }) && v.speed_m_s < 0.1 {
                out.chain_short_or_box_stood += 1;
            }
        }
        for trip in on_app.iter().filter(|x| !now_on.contains(x)) {
            if let Some(s) = stood.remove(trip) {
                waits.push(t - s);
            }
            // A chain vehicle left an approach: its cross green served it.
            let k = usize::from((trip - CHAIN) % 2 == 1);
            cycle[k].1 = true;
        }
        on_app = now_on;
        for (k, lights) in [l1, l2].into_iter().enumerate() {
            let green = lights[1] == Light::Green;
            if green && !was_green[k] {
                cycle[k] = (waiting[k], false);
            }
            if !green && was_green[k] && cycle[k].0 {
                out.cycles_waiting += 1;
                if !cycle[k].1 {
                    out.cycles_unserved += 1;
                }
            }
            was_green[k] = green;
        }
        remove_ended(&mut core);
    }
    // Heads still standing at the end wait until then.
    let end = f64::from(secs + 3600);
    waits.extend(stood.values().map(|s| end - s));
    out.wait_max_s = waits.iter().copied().fold(0.0, f64::max);
    out.wait_mean_s = waits.iter().sum::<f64>() / waits.len().max(1) as f64;
    let st = core.output().stats;
    out.rtor = st.right_turns_on_red;
    out.box_blocked_standing = st.box_blocked_standing_ticks;
    out.chains_short = on_short.len() as u32;
    out
}

fn show(what: &str, o: &Out) {
    println!(
        "{what}: chains delivered {}/{}, chain head wait max {:.0} s mean {:.0} s; cross greens \
         with a head waiting {} of which unserved {}; J1 cross with J2 through {:.0}/{:.0} s, J2 \
         cross with J1 through {:.0}/{:.0} s; delivered {}",
        o.chains.0,
        o.chains.1,
        o.wait_max_s,
        o.wait_mean_s,
        o.cycles_waiting,
        o.cycles_unserved,
        o.j1_cross.1,
        o.j1_cross.0,
        o.j2_cross.1,
        o.j2_cross.0,
        o.delivered
    );
}

/// The lock without the coupling, with the gap's queue (S10, form (i)) and without it; gone
/// with the coupling (CONTRACT 22.8, on by default since S10's lock): every chain served.
/// The uncoupled lock is isolated with `right_turn_on_red = false` because CONTRACT 16.6 lets
/// the right-turn chain escape on red while the far junction is green; the coupled check runs
/// with default `right_turn_on_red = true` as well.
#[test]
fn the_lock_and_the_coupling() {
    for lanes in [1u8, 2] {
        for gq in [0u8, 1] {
            let o = run(gq, false, false, 3.0, lanes);
            show(&format!("{lanes} lanes, gap_queue {gq}, uncoupled"), &o);
            assert!(
                o.cycles_unserved > 10 && o.chains.0 < o.chains.1 / 4 && o.chains_short <= 2,
                "no lock: {o:?}"
            );
            assert_eq!(o.j1_cross.1 + o.j2_cross.1, 0.0, "{o:?}");
        }
        for rtor in [false, true] {
            let o = run(1, true, rtor, 3.0, lanes);
            show(
                &format!("{lanes} lanes, gap_queue 1, coupled, rtor {rtor}"),
                &o,
            );
            assert_eq!(o.chains.0, o.chains.1, "{o:?}");
            assert_eq!(o.cycles_unserved, 0, "{o:?}");
            if !rtor {
                assert!(o.cycles_waiting > 0, "{o:?}");
            }
            assert_eq!(o.j1_cross.1, o.j1_cross.0, "{o:?}");
            assert_eq!(o.j2_cross.1, o.j2_cross.0, "{o:?}");
            assert_eq!(o.chain_short_or_box_stood, 0, "{o:?}");
            assert_eq!(o.box_blocked_standing, 0, "{o:?}");
        }
        // Uncoupled with RTOR on: any right-turn chain that leaves on red into SHORT must hold
        // a CONTRACT 20 through-grant across the far junction and never stop in SHORT or a box.
        let o = run(0, false, true, 3.0, lanes);
        show(
            &format!("{lanes} lanes, gap_queue 0, uncoupled, rtor true"),
            &o,
        );
        assert_eq!(
            o.chain_short_or_box_stood, 0,
            "uncoupled RTOR chain stood in SHORT or a box: {o:?}"
        );
        assert_eq!(
            o.box_blocked_standing, 0,
            "uncoupled RTOR had box_blocked_standing: {o:?}"
        );
    }
}
