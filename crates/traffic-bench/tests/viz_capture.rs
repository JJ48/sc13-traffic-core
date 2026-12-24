//! V1: the replay capture (`m3_lots --viz`) measures only. A grid city with lots runs with
//! and without the capture and its writer, on 1 and 2 threads: the state hash after every
//! call is equal. The file read back has, at every frame, the vehicles the step shows.

#[path = "../examples/viz/capture.rs"]
mod capture;
#[path = "../../traffic-core/tests/common/mod.rs"]
mod common;

use common::*;
use traffic_bench::viz;
use traffic_contract::*;
use traffic_core::rules::Rules;
use traffic_core::{Config, Core};

const FRAMES: usize = 600;

/// The run's state hashes, and with the capture on, the file and the step's own count of
/// vehicles on the network (and of the standing ones by the capture's codes) per frame.
/// Per frame: the vehicles on the network, the standing ones and the code-0 ones with a
/// `waits_for`, by the step and the capture.
type Counts = (usize, usize, usize);

fn run(threads: usize, on: bool) -> (Vec<u64>, Vec<u8>, Vec<Counts>) {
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
    let gb = g
        .net
        .seat_groups
        .iter()
        .map(|s| (s.id.0, s.building.0))
        .collect();
    let mut cap = on.then(|| capture::Capture::new(&core, gb, None));
    let header = viz::VizHeader {
        dataset_version: "grid".into(),
        day: "test".into(),
        seed: 1,
        tick_s: 1.0,
        sim_frame_s: 8.0,
        frame_stride: 1,
        start_time_s: 8.0,
        chunk_target_s: 600.0,
        gzip: true,
        signal_junctions: cap
            .as_ref()
            .map_or(Vec::new(), |c| c.signal_junctions.clone()),
        crossings: Vec::new(),
        notes: String::new(),
    };
    let mut w =
        on.then(|| viz::VizWriter::new(Vec::new(), header.json().as_bytes(), true, 600.0).unwrap());
    let mut hashes = Vec::with_capacity(FRAMES);
    let mut counts = Vec::new();
    for _ in 0..FRAMES {
        core.step(SimDuration::from_secs_f64(8.0), &mut AcceptAll);
        if let (Some(cap), Some(w)) = (&mut cap, &mut w) {
            let out = core.output();
            cap.observe(&core, &out);
            // A reader of the core as the bench's walker is: the vehicle ahead on its lane,
            // or its join spot (both by shared reference).
            let f = cap.frame(&core, &out, &mut |c, out, i| {
                let standing = c.veh[i].v < c.p.standing_speed;
                let items = c.lists.lane(c.veh[i].lane);
                let pos = c.lists.list_pos[i] as usize;
                if pos > 0 && items.get(pos) == Some(&(i as u32)) {
                    let a = items[pos - 1] as usize;
                    let w = viz::waits::of(viz::waits::VEHICLE, out.vehicles[a].trip.0);
                    return (if standing { 5 } else { 0 }, w);
                }
                if !standing {
                    return (0, 0);
                }
                match c.debug_join_spot(i) {
                    Some((_, _, Err(_))) => (6, 0),
                    _ => (9, 0),
                }
            });
            w.frame(&f).unwrap();
            let on_net = out
                .vehicles
                .iter()
                .filter(|v| {
                    matches!(
                        v.state,
                        VehicleState::OnRoad | VehicleState::InBox | VehicleState::InLot
                    )
                })
                .count();
            counts.push((on_net, cap.last_counts.1, cap.last_counts.3));
        }
        remove_ended(&mut core);
        hashes.push(core.state_hash());
    }
    let bytes = w.map_or(Vec::new(), |w| w.finish().unwrap());
    (hashes, bytes, counts)
}

#[test]
fn viz_capture_changes_nothing() {
    let (off, _, _) = run(1, false);
    for threads in [1, 2] {
        let (on, bytes, counts) = run(threads, true);
        assert_eq!(
            off, on,
            "the capture changed the state on {threads} threads"
        );
        let file = viz::read_bytes(&bytes).unwrap();
        assert_eq!(file.frames.len(), FRAMES);
        let (mut most, mut creeping) = (0, 0);
        for (f, &(n, standing, creep)) in file.frames.iter().zip(&counts) {
            assert_eq!(f.vehicles.len(), n, "vehicles at {}", f.time_s);
            let s = f
                .vehicles
                .values()
                .filter(|v| viz::STATES[v.state as usize].2)
                .count();
            assert_eq!(s, standing, "standing at {}", f.time_s);
            let c0 = f
                .vehicles
                .values()
                .filter(|v| v.state == 0 && v.waits_for != 0)
                .count();
            assert_eq!(c0, creep, "code 0 with a waits_for at {}", f.time_s);
            creeping += c0;
            most = most.max(n);
        }
        assert!(most > 50, "too few vehicles to test anything: {most}");
        assert!(
            creeping > 0,
            "no creeping vehicle with a leader: the case is not tested"
        );
        println!(
            "threads {threads}: {} frames, {} bytes, at most {most} vehicles",
            file.frames.len(),
            bytes.len()
        );
    }
}
