//! The step drives a small grid end to end: trips launch, drive, and are delivered, and the
//! invariants hold after every call.
mod common;

use common::*;
use traffic_contract::*;
use traffic_core::{rules::Rules, Config, Core};

fn run(tick_s: f64, threads: usize, frames: usize, frame_s: f64, room171: bool) -> (Core, u64) {
    run_with(tick_s, threads, frames, frame_s, true, &|p| {
        p.exit_room_ahead = room171
    })
}

/// `stops`: the junctions that are not signalled are all-way stops (else uncontrolled, where
/// a left yields to the other direction); `set`: the step's parameters.
fn run_with(
    tick_s: f64,
    threads: usize,
    frames: usize,
    frame_s: f64,
    stops: bool,
    set: &dyn Fn(&mut traffic_core::StepParams),
) -> (Core, u64) {
    let mut g = grid(4, 4, 140.0, 2, &[(1, 1), (2, 2)], stops);
    add_lots(&mut g.net, 2);
    let mut core = Core::new(
        Config {
            tick_s,
            threads,
            max_vehicles: 2048,
            ..Config::default()
        },
        Rules::standin(),
    );
    set(&mut core.p);
    core.rebuild(&g.net);
    let groups = g.net.seat_groups.len() as u32;
    for gi in 0..groups {
        core.set_free_seats(SimTime(0), gi, 50).unwrap();
    }
    for k in 0..400u32 {
        let origin = (k * 7919) % groups;
        let dest = (k * 104_729 + 13) % groups;
        let at = SimTime(k as u64 * 4_000_000);
        core.add_trip(at, &trip(k, origin, &[dest, (dest + 5) % groups], 5.0))
            .unwrap();
    }
    let mut delivered = 0;
    for f in 0..frames {
        core.step(SimDuration::from_secs_f64(frame_s), &mut AcceptAll);
        let out = core.output();
        delivered += out
            .events
            .iter()
            .filter(|e| matches!(e.event, Event::Delivered { .. }))
            .count() as u64;
        remove_ended(&mut core);
        if let Err(e) = core.check_invariants() {
            panic!("frame {f}: {e}");
        }
    }
    (core, delivered)
}

#[test]
fn trips_are_delivered_and_invariants_hold() {
    let (core, delivered) = run(1.0, 1, 1800, 8.0, false);
    let s = core.output().stats;
    println!("delivered {delivered} stats {s:?}");
    assert!(delivered > 300, "only {delivered} delivered");
}

/// CONTRACT 17.1 (`StepParams::exit_room_ahead`): the room beyond counts where the vehicles
/// ahead stop at full braking. No vehicle is ever left standing in a box with its exit
/// blocked (the step's `box_blocked_ticks`), and the invariants hold, on 2 threads.
#[test]
fn room_found_leaves_no_vehicle_standing_in_a_box() {
    let (core, delivered) = run(2.0, 2, 1800, 8.0, true);
    let s = core.output().stats;
    println!("delivered {delivered} stats {s:?}");
    assert!(delivered > 300, "only {delivered} delivered");
    assert_eq!(
        s.box_blocked_ticks, 0,
        "vehicle-ticks standing in a box, exit blocked"
    );
}

/// CONTRACT 17.3 at a yield, form (a) (`StepParams::yield_lift_s`), with 17.1, on the grid
/// with uncontrolled junctions (a left yields to the other direction): the invariants hold,
/// trips are delivered and no vehicle stands in a box with its exit blocked, on 2 threads.
#[test]
fn yield_lift_keeps_the_invariants() {
    let (core, delivered) = run_with(2.0, 2, 1800, 8.0, false, &|p| {
        p.exit_room_ahead = true;
        p.yield_lift_s = 120.0;
    });
    let s = core.output().stats;
    println!("delivered {delivered} stats {s:?}");
    assert!(delivered > 300, "only {delivered} delivered");
    assert_eq!(
        s.box_blocked_ticks, 0,
        "vehicle-ticks standing in a box, exit blocked"
    );
}

/// CONTRACT 17.3 at a signal, form (a) (`StepParams::left_release`), with 17.1 and the lift
/// at a yield, on the grid with its signals: the invariants hold, trips are delivered, no
/// front crosses its line on red (a released left's all-red entry is counted apart) and no
/// vehicle stands in a box behind a standing exit, on 2 threads.
#[test]
fn left_release_keeps_the_invariants() {
    let (core, delivered) = run_with(2.0, 2, 1800, 8.0, false, &|p| {
        p.exit_room_ahead = true;
        p.yield_lift_s = 300.0;
        p.left_release = true;
    });
    let s = core.output().stats;
    println!("delivered {delivered} stats {s:?}");
    assert!(delivered > 300, "only {delivered} delivered");
    assert_eq!(s.red_crossings, 0, "fronts over the line on red");
    assert_eq!(
        s.box_blocked_standing_ticks, 0,
        "vehicle-ticks standing in a box, what is ahead standing"
    );
}

/// CONTRACT 25.2 (a) (`StepParams::left_green_end`), with the release, on the grid with its
/// signals: the invariants hold, trips are delivered, no front crosses its line on red, no
/// vehicle stands in a box behind a standing exit, the rule acts, and every frame's state is
/// the same on 1 and 2 threads.
#[test]
fn left_green_end_keeps_the_invariants() {
    let set = |p: &mut traffic_core::StepParams| {
        p.exit_room_ahead = true;
        p.yield_lift_s = 300.0;
        p.left_release = true;
        p.left_green_end = true;
        p.left_green_end_s = 20.0;
    };
    let hashes = |threads: usize| {
        let mut g = grid(4, 4, 140.0, 2, &[(1, 1), (2, 2)], false);
        add_lots(&mut g.net, 2);
        let mut core = Core::new(
            Config {
                tick_s: 2.0,
                threads,
                max_vehicles: 2048,
                ..Config::default()
            },
            Rules::standin(),
        );
        set(&mut core.p);
        core.rebuild(&g.net);
        let groups = g.net.seat_groups.len() as u32;
        for gi in 0..groups {
            core.set_free_seats(SimTime(0), gi, 400).unwrap();
        }
        for k in 0..1500u32 {
            let origin = (k * 7919) % groups;
            let dest = (k * 104_729 + 13) % groups;
            core.add_trip(
                SimTime(k as u64 * 1_000_000),
                &trip(k, origin, &[dest, (dest + 5) % groups], 5.0),
            )
            .unwrap();
        }
        let mut h = Vec::with_capacity(1800);
        for f in 0..1800 {
            core.step(SimDuration::from_secs_f64(8.0), &mut AcceptAll);
            remove_ended(&mut core);
            if let Err(e) = core.check_invariants() {
                panic!("frame {f}: {e}");
            }
            h.push(core.state_hash());
        }
        (h, core)
    };
    let (h1, core) = hashes(1);
    let (h2, _) = hashes(2);
    assert_eq!(h1, h2, "the state differs on 1 and 2 threads");
    let s = core.output().stats;
    println!("stats {s:?} left_end {:?}", core.left_end_stats);
    assert_eq!(s.red_crossings, 0, "fronts over the line on red");
    assert_eq!(
        s.box_blocked_standing_ticks, 0,
        "vehicle-ticks standing in a box, what is ahead standing"
    );
    assert!(core.left_end_stats[0] > 0, "the rule never acted");
}

/// F1 (CONTRACT 24.2): the speed audit measures only. Switched on, every tick's state hash is
/// the one without it, on 1 and 2 threads; and it counts.
#[test]
fn speed_audit_changes_nothing() {
    let run_audit = |threads: usize, on: bool| {
        let mut g = grid(4, 4, 140.0, 2, &[(1, 1), (2, 2)], false);
        add_lots(&mut g.net, 2);
        let mut core = Core::new(
            Config {
                tick_s: 1.0,
                threads,
                max_vehicles: 2048,
                ..Config::default()
            },
            Rules::standin(),
        );
        core.rebuild(&g.net);
        if on {
            core.enable_speed_audit();
        }
        let groups = g.net.seat_groups.len() as u32;
        for gi in 0..groups {
            core.set_free_seats(SimTime(0), gi, 50).unwrap();
        }
        for k in 0..400u32 {
            let origin = (k * 7919) % groups;
            let dest = (k * 104_729 + 13) % groups;
            core.add_trip(
                SimTime(k as u64 * 4_000_000),
                &trip(k, origin, &[dest, (dest + 5) % groups], 5.0),
            )
            .unwrap();
        }
        let mut hashes = Vec::with_capacity(600);
        for _ in 0..600 {
            core.step(SimDuration::from_secs_f64(8.0), &mut AcceptAll);
            remove_ended(&mut core);
            hashes.push(core.state_hash());
        }
        (hashes, core.audit.clone())
    };
    let (off, _) = run_audit(1, false);
    for threads in [1, 2] {
        let (on, a) = run_audit(threads, true);
        assert_eq!(off, on, "the audit changed the state on {threads} threads");
        assert!(a.ticks_seen > 10_000 && a.free_n[0] + a.free_n[1] > 1_000);
        println!("{}", a.report());
    }
}

/// E10 step 1 and L1 point 1: the class counters and the lane counters change nothing: the
/// state after every step is the same with them on as off, on 1 and on 2 threads; and every
/// class is seen.
#[test]
fn class_counters_change_nothing() {
    let run = |threads: usize, on: bool| {
        let mut g = grid(4, 4, 140.0, 2, &[(1, 1), (2, 2)], false);
        add_lots(&mut g.net, 2);
        let mut core = Core::new(
            Config {
                tick_s: 1.0,
                threads,
                max_vehicles: 2048,
                ..Config::default()
            },
            Rules::standin(),
        );
        core.rebuild(&g.net);
        if on {
            core.enable_classes();
            core.enable_lanes();
        }
        let groups = g.net.seat_groups.len() as u32;
        for gi in 0..groups {
            core.set_free_seats(SimTime(0), gi, 50).unwrap();
        }
        for k in 0..400u32 {
            let origin = (k * 7919) % groups;
            let dest = (k * 104_729 + 13) % groups;
            core.add_trip(
                SimTime(k as u64 * 4_000_000),
                &trip(k, origin, &[dest, (dest + 5) % groups], 5.0),
            )
            .unwrap();
        }
        let mut hashes = Vec::with_capacity(600);
        for _ in 0..600 {
            core.step(SimDuration::from_secs_f64(8.0), &mut AcceptAll);
            remove_ended(&mut core);
            hashes.push(core.state_hash());
        }
        core.classes.finish();
        let lanes = if on {
            core.lanes_finish();
            core.lanes_report("smoke")
        } else {
            String::new()
        };
        (hashes, core.classes.clone(), lanes)
    };
    let (off, _, _) = run(1, false);
    for threads in [1, 2] {
        let (on, c, lanes) = run(threads, true);
        println!("{lanes}");
        assert!(lanes.contains("27.4"), "{lanes}");
        assert_eq!(
            off, on,
            "the counters changed the state on {threads} threads"
        );
        // Every class is seen (I7: with 27.3 on, this grid has 9 vehicle-ticks free at the
        // top speed, under the 10 this asked before).
        assert!(c.ticks_n.iter().all(|&n| n > 0), "{:?}", c.ticks_n);
        // Every vehicle-tick of a not asleep, and of d, has one reason.
        use traffic_core::classes::{OTHER, STANDING};
        assert_eq!(
            c.why_n[0].iter().sum::<u64>(),
            c.ticks_n[STANDING as usize] - c.slept
        );
        assert_eq!(c.why_n[0][0], 0, "a reason missing in class a");
        assert_eq!(c.why_n[1].iter().sum::<u64>(), c.ticks_n[OTHER as usize]);
        assert_eq!(c.why_n[1][0], 0, "a reason missing in class d");
        println!("{}", c.report("smoke"));
    }
}

/// L1 (CONTRACT 27.1): with the exit lanes named, the run is the same on 1 and 2 threads; the
/// named exit lanes of one approach and exit road are distinct wherever the road has at least
/// as many lanes as turn into it; and the movement chosen lands in the named lane when the
/// network gives it.
#[test]
fn named_exit_lanes_pair_and_are_deterministic() {
    let run = |threads: usize| {
        let mut g = grid(4, 4, 140.0, 3, &[(1, 1), (2, 2)], false);
        add_lots(&mut g.net, 2);
        let mut cfg = Config {
            tick_s: 1.0,
            threads,
            max_vehicles: 2048,
            ..Config::default()
        };
        cfg.net.lane_use.pair_exits = true;
        let mut core = Core::new(cfg, Rules::standin());
        core.rebuild(&g.net);
        let groups = g.net.seat_groups.len() as u32;
        for gi in 0..groups {
            core.set_free_seats(SimTime(0), gi, 50).unwrap();
        }
        for k in 0..400u32 {
            let origin = (k * 7919) % groups;
            let dest = (k * 104_729 + 13) % groups;
            core.add_trip(
                SimTime(k as u64 * 4_000_000),
                &trip(k, origin, &[dest, (dest + 5) % groups], 5.0),
            )
            .unwrap();
        }
        let mut hashes = Vec::with_capacity(400);
        for _ in 0..400 {
            core.step(SimDuration::from_secs_f64(8.0), &mut AcceptAll);
            remove_ended(&mut core);
            hashes.push(core.state_hash());
        }
        (hashes, core)
    };
    let (one, core) = run(1);
    let (two, _) = run(2);
    assert_eq!(one, two, "1 and 2 threads differ with the exit lanes named");
    let net = &core.net;
    assert_eq!(net.mov_named_exit.len(), net.movements.len());
    let mut checked = 0;
    for node in 0..net.node_lanes.len() as u32 {
        // exit node -> the named exit lane of each turning lane
        let mut seen: Vec<(u32, Vec<u8>)> = Vec::new();
        for k in 0..net.node_lanes[node as usize] {
            let lane = net.lane_of(node, k);
            let mut done: Vec<u32> = Vec::new();
            for &m in net.movements_of_lane(lane) {
                let mv = &net.movements[m as usize];
                let to = net.lanes[mv.to_lane as usize].node;
                if done.contains(&to) {
                    continue;
                }
                done.push(to);
                let named = net.mov_named_exit[m as usize];
                match seen.iter_mut().find(|s| s.0 == to) {
                    Some(s) => s.1.push(named),
                    None => seen.push((to, vec![named])),
                }
                checked += 1;
            }
        }
        for (to, named) in seen {
            if named.len() <= net.node_lanes[to as usize] as usize {
                let mut d = named.clone();
                d.sort_unstable();
                d.dedup();
                assert_eq!(d.len(), named.len(), "node {node} into {to}: {named:?}");
            }
        }
    }
    assert!(checked > 0);
}

/// S8 row (c), CONTRACT 16.6 (`StepParams::right_turn_on_red`, on by default): kerb-lane right
/// turns stopped at red enter safely when conflicts/gaps/room are clear, count in
/// `right_turns_on_red` with zero `red_crossings`, stay 0 when disabled or under `box_hold`,
/// and are deterministic across 1 and 2 threads.
#[test]
fn rtor_keeps_invariants_and_counts() {
    assert!(traffic_core::StepParams::default().right_turn_on_red);
    let (c1, d1) = run_with(2.0, 1, 1800, 8.0, false, &|_| {});
    let (c2, d2) = run_with(2.0, 2, 1800, 8.0, false, &|_| {});
    assert_eq!(d1, d2);
    assert_eq!(c1.state_hash(), c2.state_hash(), "1 vs 2 threads differ");
    let s = c2.output().stats;
    assert!(d2 > 300, "only {d2} delivered");
    assert!(
        s.right_turns_on_red > 0,
        "expected right turns on red > 0, got 0"
    );
    assert_eq!(s.red_crossings, 0, "fronts over the line on red");
    assert_eq!(
        s.box_blocked_standing_ticks, 0,
        "vehicle-ticks standing in a box behind standing exit"
    );
    // Turning the switch off disables RTOR cleanly.
    let (c_off, _) = run_with(2.0, 1, 600, 8.0, false, &|p| {
        p.right_turn_on_red = false;
    });
    assert_eq!(c_off.output().stats.right_turns_on_red, 0);
    // Box hold prevents any RTOR entry.
    let mut g = grid(4, 4, 140.0, 2, &[(1, 1), (2, 2)], false);
    add_lots(&mut g.net, 2);
    let mut core = Core::new(
        Config {
            tick_s: 2.0,
            threads: 1,
            max_vehicles: 2048,
            ..Config::default()
        },
        Rules::standin(),
    );
    core.rebuild(&g.net);
    for (ji, j) in g.net.junctions.iter().enumerate() {
        if j.signal.is_some() {
            core.set_box_hold(ji as u32, true).unwrap();
        }
    }
    let groups = g.net.seat_groups.len() as u32;
    for gi in 0..groups {
        core.set_free_seats(SimTime(0), gi, 50).unwrap();
    }
    for k in 0..200u32 {
        let origin = (k * 7919) % groups;
        let dest = (k * 104_729 + 13) % groups;
        core.add_trip(
            SimTime(k as u64 * 4_000_000),
            &trip(k, origin, &[dest, (dest + 5) % groups], 5.0),
        )
        .unwrap();
    }
    for _ in 0..200 {
        core.step(SimDuration::from_secs_f64(8.0), &mut AcceptAll);
        remove_ended(&mut core);
    }
    assert_eq!(
        core.output().stats.right_turns_on_red,
        0,
        "RTOR must not enter under box_hold"
    );
}
