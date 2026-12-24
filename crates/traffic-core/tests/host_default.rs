//! CONTRACT 23.36: one constructor for hosts (`Core::host_default`) and the record of what the step runs
//! (`EmbeddedStep::step_record`): the mock host's build and a host's are the same by
//! construction, and a host that builds any other way sees another digest, and where.
mod common;
#[path = "../../traffic-bench/examples/e1/host.rs"]
mod host;

use common::*;
use host::*;
use traffic_contract::embedded::{EmbeddedStep, StepRecord};
use traffic_contract::*;
use traffic_core::rules::following::{Idm, IdmParams};
use traffic_core::rules::{Rules, SignalKind};
use traffic_core::{Config, Core, StepParams};

/// Counts the allocations of the thread that switched it on.
struct Counting;
thread_local! {
    static COUNT_HERE: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    static COUNTED: std::cell::Cell<u64> = const { std::cell::Cell::new(0) };
}
fn counted_here() -> bool {
    COUNT_HERE.try_with(|c| c.get()).unwrap_or(false)
}
unsafe impl std::alloc::GlobalAlloc for Counting {
    unsafe fn alloc(&self, l: std::alloc::Layout) -> *mut u8 {
        if counted_here() {
            let _ = COUNTED.try_with(|c| c.set(c.get() + 1));
        }
        std::alloc::System.alloc(l)
    }
    unsafe fn dealloc(&self, p: *mut u8, l: std::alloc::Layout) {
        std::alloc::System.dealloc(p, l)
    }
    unsafe fn realloc(&self, p: *mut u8, l: std::alloc::Layout, n: usize) -> *mut u8 {
        if counted_here() {
            let _ = COUNTED.try_with(|c| c.set(c.get() + 1));
        }
        std::alloc::System.realloc(p, l, n)
    }
}
#[global_allocator]
static ALLOC: Counting = Counting;

/// The digest of what `Core::host_default` builds. It changes only when a rule, a parameter
/// or the host's defaults change: then the mock host's reference day is measured again and
/// this number is written anew (the host's log shows the same).
const HOST_DIGEST: u64 = 0x554e_a823_9ff3_a518;

fn city() -> (Network, EmbHost) {
    let mut g = grid(5, 4, 150.0, 2, &[(1, 1), (3, 2)], false);
    add_lots(&mut g.net, 2);
    let groups = g.net.seat_groups.len() as u32;
    let day = HostDay {
        trips: vec![trip(0, 0, &[1 % groups], 5.0)],
        created_s: vec![0.0],
        initial_free: vec![3; groups as usize],
        seat_events: Vec::new(),
    };
    let host = EmbHost::new(&g.net, day);
    (g.net, host)
}

/// Every signalled junction.
fn signalled(net: &Network) -> Vec<u32> {
    (0..net.junctions.len() as u32)
        .filter(|&j| net.junctions[j as usize].signal.is_some())
        .collect()
}

/// What may differ from the mock host's build.
#[derive(Clone, Copy)]
struct Build {
    kind: SignalKind,
    jam_m: f32,
    s_queue: f32,
    tick_s: f64,
    own_routes: u8,
    hold: bool,
}

const MOCK: Build = Build {
    kind: SignalKind::Actuated,
    jam_m: 3.0,
    s_queue: 3.0,
    tick_s: 2.0,
    own_routes: 12,
    hold: true,
};

/// The step built by hand, as the mock host (`e15_host`) built it before the constructor.
fn by_hand(b: Build, threads: usize, seed: u64) -> Core {
    let p = StepParams {
        s_queue: b.s_queue,
        ..Default::default()
    };
    let mut cfg = Config {
        tick_s: b.tick_s,
        threads,
        max_vehicles: 4096,
        seed,
        ..Default::default()
    };
    cfg.net.lot_min_lane_m = if p.join_chain { 0.0 } else { 15.0 };
    let mut rules = Rules::lane3(b.kind);
    rules.following = Box::new(Idm {
        params: IdmParams {
            jam_spacing_m: b.jam_m,
            ..Default::default()
        },
    });
    let mut c = Core::with_params(cfg, p, rules);
    c.set_own_routes(b.own_routes);
    c.set_hold_arrivals(b.hold);
    c
}

fn record(mut c: Core, net: &Network, host: &EmbHost) -> StepRecord {
    c.set_own_signals(&signalled(net));
    c.build_embedded(net, &host.lane_lengths());
    c.step_record().expect("the step gives its record")
}

#[test]
fn host_default_is_the_mock_hosts_build_and_says_so() {
    let (net, host) = city();
    let a = record(Core::host_default(4, 4096, 1), &net, &host);
    let b = record(by_hand(MOCK, 4, 1), &net, &host);
    assert_eq!(a, b, "\n{a}\n{b}");
    assert_eq!(a.signals, "Actuated");
    assert_eq!(
        (a.min_green_s, a.max_green_s, a.yellow_s, a.all_red_s),
        (32.0, 180.0, 30.0, 10.0),
        "{a}"
    );
    assert_eq!(a.gap_queue, 1);
    assert_eq!((a.tick_s, a.s_queue_m, a.lot_min_lane_m), (2.0, 3.0, 0.0));
    assert_eq!(a.own_signals, signalled(&net).len() as u32);
    assert_eq!((a.own_routes, a.hold_arrivals), (12, true));
    println!("{a}");
    assert_eq!(a.digest, HOST_DIGEST, "{a}");
}

#[test]
fn any_other_build_shows_another_digest_and_which_part() {
    let (net, host) = city();
    let base = record(by_hand(MOCK, 4, 1), &net, &host);
    // (the change, which of rules / params / config differs)
    let cases: [(Build, [bool; 3]); 6] = [
        (
            Build {
                kind: SignalKind::Pressure,
                ..MOCK
            },
            [true, false, false],
        ),
        (
            Build { jam_m: 2.0, ..MOCK },
            // The law sets where a vehicle stands for a line (`stand_clear_m`, 22.6).
            [true, true, false],
        ),
        (
            Build {
                s_queue: 2.0,
                ..MOCK
            },
            [false, true, false],
        ),
        (
            Build {
                tick_s: 1.0,
                ..MOCK
            },
            [false, false, true],
        ),
        (
            Build {
                own_routes: 0,
                ..MOCK
            },
            [false, false, false],
        ),
        (
            Build {
                hold: false,
                ..MOCK
            },
            [false, false, false],
        ),
    ];
    for (k, (b, parts)) in cases.into_iter().enumerate() {
        let r = record(by_hand(b, 4, 1), &net, &host);
        assert_ne!(r.digest, base.digest, "case {k}: {r}");
        assert_eq!(
            [
                r.rules_digest != base.rules_digest,
                r.params_digest != base.params_digest,
                r.config_digest != base.config_digest,
            ],
            parts,
            "case {k}: {r}"
        );
    }
    // A parameter set after the build shows too.
    let mut c = Core::host_default(4, 4096, 1);
    c.set_own_signals(&signalled(&net));
    c.build_embedded(&net, &host.lane_lengths());
    c.p.own_jam_free_next = !c.p.own_jam_free_next;
    let r = c.step_record().unwrap();
    assert_ne!(r.params_digest, base.params_digest, "{r}");
}

#[test]
fn the_digest_is_the_hosts_choices_free_and_the_record_does_not_allocate() {
    let (net, host) = city();
    let a = record(Core::host_default(1, 4096, 1), &net, &host);
    let b = record(Core::host_default(4, 40_000, 7), &net, &host);
    assert_eq!(
        (a.digest, a.rules_digest, a.params_digest, a.config_digest),
        (b.digest, b.rules_digest, b.params_digest, b.config_digest)
    );
    assert_eq!((b.threads, b.max_vehicles, b.seed), (4, 40_000, 7));
    let mut c = Core::host_default(1, 4096, 1);
    c.set_own_signals(&signalled(&net));
    c.build_embedded(&net, &host.lane_lengths());
    let _ = c.step_record();
    COUNTED.with(|n| n.set(0));
    COUNT_HERE.with(|h| h.set(true));
    let r = c.step_record();
    COUNT_HERE.with(|h| h.set(false));
    assert_eq!(COUNTED.with(|n| n.get()), 0, "the record allocates");
    assert_eq!(r.map(|r| r.digest), Some(a.digest));
}

/// The line the host's log holds for the constructor's build with `threads 1`,
/// `max_vehicles 16384`, `seed 1` and 107 junctions its own (the host's city), character for
/// character. The grid here owns 2; the count is set to the
/// city's, which is not in the digest.
const HOST_LINE: &str = "traffic-core 0.1.0: signals Actuated (min green 32 s, max green 180 s, \
     yellow 30 s, all-red 10 s, gap 10 s, gap_queue 1); tick 2 s; s_queue 3 m; lot_min_lane 0 m; \
     own signals 107, own routes 12, hold arrivals true; threads 1, max vehicles 16384, seed 1; \
     digest 554ea8239ff3a518 (rules 1854ddca840a21ca, params e960dd7ff24abfaf, config \
     7cef45cda33f7f2b)";

#[test]
fn the_hosts_log_line_is_pinned() {
    let (net, host) = city();
    let mut r = record(Core::host_default(1, 16_384, 1), &net, &host);
    r.own_signals = 107;
    assert_eq!(r.to_string(), HOST_LINE);
}
