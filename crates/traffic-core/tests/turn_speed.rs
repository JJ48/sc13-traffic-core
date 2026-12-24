//! With the flow pack running the curves (box
//! lanes, lot curves below `NetParams::lot_speed_m_s`, crossings) are capped by
//! `FLOW_TURN_LATERAL_ACCEL` (1.5 m/s²) instead of `NetParams::lateral_accel` (0.15). Embedded:
//! only `flow_pack` 1; `flow_pack` 2 and the auto 0 keep every lane's cap bit for bit, and the
//! step record's config and rules digests never move. Stand-alone: `Core::flow_on` (auto is
//! on).
mod common;

use common::*;
use traffic_contract::embedded::{EmbeddedStep, LaneLengths};
use traffic_contract::{Network, TrafficStep};
use traffic_core::net::{Net, NetParams};
use traffic_core::rules::{Rules, SignalKind};
use traffic_core::{Config, Core};

fn core(flow_pack: u8) -> Core {
    let cfg = Config {
        tick_s: 1.0,
        threads: 1,
        max_vehicles: 1024,
        ..Config::default()
    };
    let mut c = Core::new(cfg, Rules::lane3(SignalKind::default()));
    c.p.flow_pack = flow_pack;
    c
}

fn city() -> Network {
    let mut g = grid(3, 3, 150.0, 2, &[(1, 1)], true);
    add_lots(&mut g.net, 1);
    g.net
}

/// Every lane's cap, bit for bit.
fn caps(c: &Core) -> Vec<u32> {
    c.net.lanes.iter().map(|l| l.v_cap.to_bits()).collect()
}

/// `on` against the 0.15 build `base`: box curves x sqrt(10) above the 0.5 floor, lot curves
/// raised up to the lot speed, road lanes unchanged. Returns (box turns, lot curves raised,
/// mean box cap off, on).
fn check_raised(base: &Net, on: &Core) -> (usize, usize, f64, f64) {
    let lot_speed = NetParams::default().lot_speed_m_s;
    assert_eq!(on.net.lanes.len(), base.lanes.len());
    let (mut turns, mut lots, mut lo, mut hi) = (0usize, 0usize, 0.0f64, 0.0f64);
    for (k, (a, b)) in base.lanes.iter().zip(on.net.lanes.iter()).enumerate() {
        assert_eq!(a.length.to_bits(), b.length.to_bits(), "lane {k} length");
        assert_eq!(
            (a.pt_off, a.pt_len),
            (b.pt_off, b.pt_len),
            "lane {k} points"
        );
        if a.is_box() && a.v_cap.is_finite() {
            if a.v_cap > 0.5 {
                assert!(
                    (b.v_cap / a.v_cap - 10f32.sqrt()).abs() < 1e-3,
                    "box lane {k}: {} -> {}",
                    a.v_cap,
                    b.v_cap
                );
            }
            assert!(b.v_cap >= a.v_cap);
            turns += 1;
            lo += f64::from(a.v_cap);
            hi += f64::from(b.v_cap);
        } else if a.is_lot() {
            assert!(b.v_cap >= a.v_cap && b.v_cap <= lot_speed, "lot lane {k}");
            if b.v_cap > a.v_cap {
                lots += 1;
            }
        } else if !a.is_box() {
            assert_eq!(a.v_cap.to_bits(), b.v_cap.to_bits(), "road lane {k}");
        }
    }
    (
        turns,
        lots,
        lo / turns.max(1) as f64,
        hi / turns.max(1) as f64,
    )
}

#[test]
fn stand_alone_flow_pack_raises_curve_caps_and_off_keeps_every_bit() {
    let net = city();
    let built = |fp: u8| {
        let mut c = core(fp);
        c.rebuild(&net);
        c
    };
    let (auto, off, on) = (built(0), built(2), built(1));
    let base = Net::build(&net, &NetParams::default());
    let base_caps: Vec<u32> = base.lanes.iter().map(|l| l.v_cap.to_bits()).collect();
    assert_eq!(
        caps(&off),
        base_caps,
        "off: the network the core always built"
    );
    assert_eq!(
        caps(&auto),
        caps(&on),
        "stand-alone auto runs the flow pack"
    );
    let (turns, lots, lo, hi) = check_raised(&base, &on);
    eprintln!(
        "turn speed: {turns} box turn curves, mean cap {lo:.3} -> {hi:.3} m/s; {lots} lot curves raised"
    );
    assert!(turns > 0 && hi > 2.5 * lo);
}

#[test]
fn embedded_build_needs_flow_pack_1_and_keeps_the_config_digest() {
    let net = city();
    let embedded = |fp: u8| {
        let mut c = core(fp);
        c.build_embedded(&net, &LaneLengths::default());
        c
    };
    let (auto, off, on) = (embedded(0), embedded(2), embedded(1));
    assert!(!auto.flow_on() && !off.flow_on() && on.flow_on());
    // (The embedded build's network is not the stand-alone one; `off` against the build before
    // this rule is the host's pinned hash gate.)
    assert_eq!(
        caps(&auto),
        caps(&off),
        "embedded auto is off: bit-identical"
    );
    let (turns, lots, lo, hi) = check_raised(&off.net, &on);
    eprintln!(
        "turn speed, embedded: {turns} box turn curves, mean cap {lo:.3} -> {hi:.3} m/s; {lots} lot curves raised"
    );
    assert!(turns > 0 && hi > 2.5 * lo);
    let (ro, rn, ra) = (
        off.step_record().expect("off"),
        on.step_record().expect("on"),
        auto.step_record().expect("auto"),
    );
    // Only the parameters digest (which carries `flow_pack`) moves.
    assert_eq!(ro.config_digest, rn.config_digest);
    assert_eq!(ro.config_digest, ra.config_digest);
    assert_eq!(ro.rules_digest, rn.rules_digest);
    assert_eq!(traffic_core::turn_lateral_accel(&on.p, &on.cfg.net), 1.5);
    assert_eq!(traffic_core::turn_lateral_accel(&off.p, &off.cfg.net), 0.15);
    assert_eq!(
        traffic_core::turn_lateral_accel(&auto.p, &auto.cfg.net),
        0.15
    );

    // A core whose flow pack is turned on only after its first build keeps the build's caps
    // until the next build, which then gives the raised ones.
    let mut late = core(2);
    late.build_embedded(&net, &LaneLengths::default());
    late.p.flow_pack = 1;
    assert_eq!(caps(&late), caps(&off));
    late.build_embedded(&net, &LaneLengths::default());
    assert_eq!(caps(&late), caps(&on));
    // `NetParams::lateral_accel` already above 1.5: never lowered.
    let mut hot = core(1);
    hot.cfg.net.lateral_accel = 3.0;
    hot.build_embedded(&net, &LaneLengths::default());
    let mut hot_off = core(2);
    hot_off.cfg.net.lateral_accel = 3.0;
    hot_off.build_embedded(&net, &LaneLengths::default());
    assert_eq!(caps(&hot), caps(&hot_off));
}
