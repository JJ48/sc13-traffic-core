//! The frame-independence instrument, tested on the null step.
//!
//! What would prove the instrument wrong: the null step (tick-based) showing a difference
//! between frame schedules, or the frame-dependent null step showing none.

use traffic_bench::driver::{compare_runs, RunOpts};
use traffic_bench::frames::{Schedule, MAX_HITCH_S};
use traffic_bench::hash::VehicleDiff;
use traffic_bench::null_step::{Fault, NullParams, NullStep};
use traffic_bench::scenario::{build, ScenarioParams};
use traffic_contract as tc;

fn maker(fault: Fault) -> impl FnMut() -> Box<dyn tc::TrafficStep> {
    move || {
        Box::new(NullStep::new(NullParams {
            fault,
            ..NullParams::default()
        })) as Box<dyn tc::TrafficStep>
    }
}

/// The reference: a frame of 0.25 s shows every 1 s tick.
fn reference() -> RunOpts {
    RunOpts::new(Schedule::Fixed(0.25))
}

fn schedules() -> Vec<Schedule> {
    let mut v = Schedule::STANDARD.to_vec();
    v.push(Schedule::Hitchy {
        base: 240.0 / 144.0,
        p: 0.05,
        max: MAX_HITCH_S,
    });
    v.push(Schedule::Jitter {
        lo: 0.3,
        hi: MAX_HITCH_S,
    });
    v
}

#[test]
fn null_step_is_frame_independent() {
    let b = build(&ScenarioParams {
        signal_requests: false,
        ..ScenarioParams::small(3)
    });
    for s in schedules() {
        let c = compare_runs(
            &b.scenario,
            &mut maker(Fault::None),
            &reference(),
            &mut maker(Fault::None),
            &RunOpts::new(s),
        );
        println!("{:<40} {}", s.name(), c.describe());
        assert!(c.is_same(), "{}: {}", s.name(), c.describe());
        assert!(c.diff.common > 50, "too few common ticks: {:?}", c.diff);
    }
}

#[test]
fn frame_dependent_variant_is_caught() {
    let b = build(&ScenarioParams {
        signal_requests: false,
        ..ScenarioParams::small(3)
    });
    let mut caught = 0;
    for s in schedules() {
        let c = compare_runs(
            &b.scenario,
            &mut maker(Fault::FrameDependent),
            &reference(),
            &mut maker(Fault::FrameDependent),
            &RunOpts::new(s),
        );
        println!("{:<40} {}", s.name(), c.describe());
        if !c.is_same() {
            caught += 1;
            let t = c.diff.first_diff.expect("a difference names its tick");
            assert!(t > 0);
            let named_vehicle = matches!(
                c.vehicle,
                Some(VehicleDiff::Differs { .. }) | Some(VehicleDiff::OnlyIn { .. })
            );
            assert!(named_vehicle || c.event.is_some(), "{}", c.describe());
        }
    }
    // Every schedule with frames longer than the tick must differ (the slow setting's 1.3 s
    // frames too: hand-overs land on frame ends, not on ticks).
    assert_eq!(caught, schedules().len());
}

#[test]
fn null_step_is_deterministic() {
    let b = build(&ScenarioParams::small(5));
    let o = RunOpts::new(Schedule::Hitchy {
        base: 8.0,
        p: 0.1,
        max: MAX_HITCH_S,
    });
    let c = compare_runs(
        &b.scenario,
        &mut maker(Fault::None),
        &o,
        &mut maker(Fault::None),
        &o,
    );
    assert!(c.is_same(), "{}", c.describe());
    assert_eq!(c.frames.0, c.frames.1);
}
