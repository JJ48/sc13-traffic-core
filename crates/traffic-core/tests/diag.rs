mod common;
use common::*;
use traffic_contract::*;
use traffic_core::{rules::Rules, Config, Core};

#[test]
#[ignore]
fn diag() {
    let g = grid(4, 4, 140.0, 2, &[(1, 1), (2, 2)], true);
    let mut core = Core::new(
        Config {
            tick_s: 1.0,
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
    let mut created = std::collections::HashMap::new();
    for k in 0..400u32 {
        let origin = (k * 7919) % groups;
        let dest = (k * 104_729 + 13) % groups;
        let at = SimTime(k as u64 * 4_000_000);
        created.insert(k, at.as_secs_f64());
        core.add_trip(at, &trip(k, origin, &[dest, (dest + 5) % groups], 5.0))
            .unwrap();
    }
    let mut durs = vec![];
    let mut last_r = 0;
    for f in 0..1800 {
        core.step(SimDuration::from_secs_f64(8.0), &mut AcceptAll);
        remove_ended(&mut core);
        let out = core.output();
        for e in out.events {
            if let Event::Delivered { trip, .. } = e.event {
                durs.push(out.now.as_secs_f64() - created[&trip.0]);
            }
        }
        if f % 100 == 0 || out.stats.reroutes - last_r > 50 {
            let st = out.stats;
            let mut speeds = 0.0;
            let mut n = 0;
            for &i in &core.lists.order {
                let v = &core.veh[i as usize];
                if v.phase == traffic_core::state::Phase::Driving {
                    speeds += v.v;
                    n += 1;
                }
            }
            println!(
                "t={} on={} wait={} rr={} stand5={} maxstand={} hard={} meanv={:.2} times={:?}",
                out.now.as_secs_f64(),
                st.vehicles_on_network,
                st.waiting_at_origin,
                st.reroutes,
                st.standing_over_5min,
                st.max_standing_s,
                st.hard_brakes,
                speeds / n.max(1) as f32,
                core.times.total_ns
            );
            last_r = st.reroutes;
        }
    }
    durs.sort_by(|a, b| a.partial_cmp(b).unwrap());
    println!(
        "n={} p50={} p90={} max={}",
        durs.len(),
        durs[durs.len() / 2],
        durs[durs.len() * 9 / 10],
        durs.last().unwrap()
    );
}
