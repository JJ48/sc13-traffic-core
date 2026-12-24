//! The traffic measures and the pocket trace, tested on the null step.
//!
//! What would prove them wrong: counts that disagree with the step's own counters or the
//! host's, crossings on red from a step that only crosses on green, durations shorter than
//! the null step's fixed trip time, or an empty corridor trace.

use traffic_bench::driver::{run, RunOpts};
use traffic_bench::frames::Schedule;
use traffic_bench::measures::{Measures, PocketTrace};
use traffic_bench::network::dir;
use traffic_bench::null_step::{NullParams, NullStep};
use traffic_bench::scenario::{build, ScenarioParams};

#[test]
fn measures_agree_with_the_step_and_the_host() {
    let b = build(&ScenarioParams {
        vehicles: 800,
        end_s: 1800.0,
        ..ScenarioParams::small(21)
    });
    let p = b.city.pocket.as_ref().unwrap();
    let mut m = Measures::new(b.scenario.script.trips.len());
    let mut pt = PocketTrace::new(
        p.upstream_segment,
        p.pocket_segment,
        dir(p.dir),
        p.signal_junction,
    );
    let params = NullParams::default();
    let mut step = NullStep::new(params.clone());
    let r = run(
        &mut step,
        &b.scenario,
        &RunOpts::new(Schedule::FastestAt { fps: 30.0 }),
        &mut [&mut m, &mut pt],
    );

    assert_eq!(m.delivered, r.stats.delivered);
    assert_eq!(m.cancelled_total(), r.stats.cancelled);
    assert_eq!(
        m.refused, r.refused,
        "refusals seen in events = refusals the host gave"
    );
    assert_eq!(r.checks.total(), 0, "{:?}", r.checks);
    let (created, road) = m.durations(&b.scenario.script.created_at);
    assert_eq!(created.len() as u64, m.delivered);
    assert!(
        road[0] >= params.trip_time_s - 8.0,
        "shortest on-road duration {}",
        road[0]
    );
    let busiest = m.busiest_signals(5);
    assert!(busiest[0].1 > 0, "no crossings counted: {busiest:?}");
    assert!(
        busiest.iter().all(|b| b.5 == 0),
        "the null step never crosses on red: {busiest:?}"
    );
    assert!(busiest[0].2 > 0 && busiest[0].3 > 0.0, "{busiest:?}");
    assert!(m.peak_on_network > 100);
    assert!(!pt.rows.is_empty() && pt.rows.iter().any(|r| !r.vehicles.is_empty()));
    println!(
        "delivered {} cancelled {:?} refused {} peak {} standing>5min {} busiest {:?} pocket blocked-green {:.0}s full {:.0}s",
        m.delivered, m.cancelled, m.refused, m.peak_on_network, m.standing_over_limit, &busiest[..2], pt.blocked_green_s, pt.pocket_full_s
    );
}
