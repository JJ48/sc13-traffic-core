//! The allocation gate, tested on the null step.
//!
//! What would prove the gate wrong: any allocation counted in the null step's calls after
//! warm-up (it reserves everything at rebuild), or none counted in the variant that
//! allocates in every call.

use traffic_bench::alloc::CountingAlloc;
use traffic_bench::driver::{run, RunOpts};
use traffic_bench::frames::{Schedule, MAX_HITCH_S};
use traffic_bench::host::CALL_KINDS;
use traffic_bench::null_step::{Fault, NullParams, NullStep};
use traffic_bench::scenario::{build, ScenarioParams};

#[global_allocator]
static A: CountingAlloc = CountingAlloc;

fn main() {
    let b = build(&ScenarioParams {
        vehicles: 2000,
        target_segments: 700,
        end_s: 2400.0,
        edit_at_s: Some(1500.0),
        ..ScenarioParams::small(11)
    });
    let opts = RunOpts {
        warmup_s: 300.0,
        gate_allocs: true,
        ..RunOpts::new(Schedule::Hitchy {
            base: 8.0,
            p: 0.05,
            max: MAX_HITCH_S,
        })
    };
    let mut failed = false;
    for (fault, want_allocs) in [(Fault::None, false), (Fault::AllocEveryFrame, true)] {
        let mut step = NullStep::new(NullParams {
            fault,
            ..NullParams::default()
        });
        let r = run(&mut step, &b.scenario, &opts, &mut []);
        let per: Vec<String> = CALL_KINDS
            .iter()
            .zip(r.gate.per_call)
            .map(|(k, n)| format!("{k}={n}"))
            .collect();
        println!(
            "{fault:?}: {} frames, {} calls, delivered {}, allocations after warm-up: {} ({}), {} bytes",
            r.frames,
            r.calls,
            r.stats.delivered,
            r.gate.total(),
            per.join(" "),
            r.gate.bytes
        );
        // The road edit's rebuild may allocate (the contract allows it); every other call may not.
        let steady = r.gate.total() - r.gate.per_call[5];
        if (steady > 0) != want_allocs {
            println!("FAIL: {fault:?} expected allocations: {want_allocs}");
            failed = true;
        }
        if r.stats.delivered < 100 {
            println!("FAIL: the run did too little ({:?})", r.stats);
            failed = true;
        }
    }
    if failed {
        std::process::exit(1);
    }
    println!("alloc_gate: ok");
}
