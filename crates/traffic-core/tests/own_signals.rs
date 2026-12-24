//! E18 (CONTRACT 23.31): the step's own signals in the embedded mode, on the grid city driven
//! by the bench's mock host (`traffic-bench/examples/e1/host.rs`).
mod common;
#[path = "../../traffic-bench/examples/e1/host.rs"]
mod host;

use common::*;
use host::*;
use traffic_contract::embedded::{EmbeddedStep, Handback, SignalCallError};
use traffic_contract::vectors::{handback_digest, signals_digest};
use traffic_contract::*;
use traffic_core::rules::{Rules, SignalKind};
use traffic_core::{Config, Core};

const FRAME_S: f64 = 8.0;
const TICK_US: u64 = 1_000_000;

fn city() -> (Network, HostDay) {
    let mut g = grid(5, 4, 150.0, 2, &[(1, 1), (3, 2)], false);
    add_lots(&mut g.net, 2);
    let groups = g.net.seat_groups.len() as u32;
    let trips: Vec<TripSpec> = (0..1200u32)
        .map(|k| {
            trip(
                k,
                (k * 7919) % groups,
                &[(k * 104_729 + 13) % groups, (k * 31) % groups],
                5.0,
            )
        })
        .collect();
    let created_s = (0..trips.len()).map(|k| k as f64 * 2.0).collect();
    let seat_events = (0..40u32)
        .map(|k| (k as f64 * 60.0, (k * 7) % groups, k % 4))
        .collect();
    let day = HostDay {
        trips,
        created_s,
        initial_free: vec![3; groups as usize],
        seat_events,
    };
    (g.net, day)
}

/// The step with the junctions `own` its own (23.31 (a)), the full mode's default rules.
fn core_own(net: &Network, host: &EmbHost, threads: usize, own: &[u32]) -> Core {
    let cfg = Config {
        tick_s: 1.0,
        threads,
        max_vehicles: 4096,
        ..Config::default()
    };
    let mut c = Core::new(cfg, Rules::lane3(SignalKind::default()));
    c.set_own_signals(own);
    c.build_embedded(net, &host.lane_lengths());
    c
}

/// Every junction of the network (those without a signal are passed over).
fn all_junctions(net: &Network) -> Vec<u32> {
    (0..net.junctions.len() as u32).collect()
}

/// The signalled junctions, as the step lists them when they are all its own.
fn signalled(net: &Network, host: &EmbHost) -> Vec<u32> {
    let a = core_own(net, host, 1, &all_junctions(net));
    let mut sv = Vec::new();
    a.own_signals(&mut sv);
    sv.iter().map(|s| s.junction).collect()
}

/// One frame of the mock host; `red`: every light the host gives is red.
fn frame(
    a: &mut Core,
    host: &mut EmbHost,
    f: u64,
    hb_prev: &mut Vec<Handback>,
    fin: &mut FrameIn,
    oa: &mut FrameOut,
    red: bool,
) {
    host.frame_input(f as f64 * FRAME_S, FRAME_S, hb_prev, fin);
    if red {
        for l in &mut fin.lights {
            l.light = Light::Red;
        }
    }
    run_frame(a, fin, Drive::Ticks, TICK_US, host, oa, &mut |_| {});
    host.on_reports(&oa.reports);
    std::mem::swap(hb_prev, &mut oa.hb);
    if let Err(e) = a.check_invariants() {
        panic!("frame {f}: {e}");
    }
}

/// CONTRACT 23.31 (a), (c): with every junction its own, the step's controller runs and what
/// the host gives for them is ignored (the host gives every light red here); the hand-back
/// lists each signalled junction once, in junction order, with a green's time left on green
/// and no number on yellow or red. Would prove it wrong: a junction missing or listed twice,
/// a group never green in 300 frames, a timer that is a number off green or not one on
/// green, a negative time left, or a failed check.
#[test]
fn own_signals_run_their_controller_and_ignore_the_hosts_lights() {
    let (net, day) = city();
    let mut host = EmbHost::new(&net, day);
    let sig = signalled(&net, &host);
    assert_eq!(sig.len(), 2, "the grid's two signals");
    let mut a = core_own(&net, &host, 2, &all_junctions(&net));
    let (mut fin, mut oa) = (FrameIn::default(), FrameOut::default());
    let mut hb = Vec::new();
    let mut sv = Vec::new();
    let mut green_seen = [[false; 2]; 2];
    for f in 0..300 {
        frame(&mut a, &mut host, f, &mut hb, &mut fin, &mut oa, true);
        sv.clear();
        a.own_signals(&mut sv);
        let js: Vec<u32> = sv.iter().map(|s| s.junction).collect();
        assert_eq!(js, sig, "frame {f}: the junctions handed back");
        for (k, s) in sv.iter().enumerate() {
            for g in 0..2 {
                let gs = s.groups[g];
                if gs.light == Light::Green {
                    green_seen[k][g] = true;
                    assert!(
                        gs.timer_s.is_finite() && gs.timer_s >= 0.0,
                        "frame {f}: junction {} group {g}: green with timer {}",
                        s.junction,
                        gs.timer_s
                    );
                } else {
                    assert!(
                        gs.timer_s.is_nan(),
                        "frame {f}: junction {} group {g}: {:?} with timer {}",
                        s.junction,
                        gs.light,
                        gs.timer_s
                    );
                }
            }
        }
    }
    assert_eq!(
        green_seen, [[true; 2]; 2],
        "every group green at some frame"
    );
}

/// CONTRACT 23.31 (d): the full mode's calls on a junction of its own, refused under a name
/// for a junction that is the host's. With the first signalled junction its own and the
/// second the host's: a call on the second is `HostsLights`, on a junction without a signal
/// or out of range `NotASignal`, on group 2 `NoSuchGroup`; a request is shown until the
/// controller sees it; "end this green now" ends a green within a frame; the box hold keeps
/// both groups red while set, and greens come back once released. Would prove it wrong: any
/// other answer, a request seen before a tick, a green that outlives its end, a green under
/// the hold, or no green within 20 frames of the release.
#[test]
fn own_signal_calls_and_their_refusals() {
    let (net, day) = city();
    let mut host = EmbHost::new(&net, day);
    let sig = signalled(&net, &host);
    let (j, other) = (sig[0], sig[1]);
    let mut a = core_own(&net, &host, 2, &[j]);
    let plain = (0..net.junctions.len() as u32)
        .find(|x| !sig.contains(x))
        .expect("a junction without a signal");
    assert_eq!(
        a.own_signal_request(other, 0, RequestFlags(RequestFlags::DEMAND)),
        Err(SignalCallError::HostsLights)
    );
    assert_eq!(
        a.own_signal_end_now(other, 1),
        Err(SignalCallError::HostsLights)
    );
    assert_eq!(
        a.own_box_hold(other, true),
        Err(SignalCallError::HostsLights)
    );
    assert_eq!(
        a.own_signal_end_now(plain, 0),
        Err(SignalCallError::NotASignal)
    );
    assert_eq!(
        a.own_signal_end_now(u32::MAX, 0),
        Err(SignalCallError::NotASignal)
    );
    assert_eq!(
        a.own_signal_end_now(j, 2),
        Err(SignalCallError::NoSuchGroup)
    );

    let (mut fin, mut oa) = (FrameIn::default(), FrameOut::default());
    let mut hb = Vec::new();
    let mut sv = Vec::new();
    let mut f = 0u64;
    let view = |a: &Core, sv: &mut Vec<SignalView>| {
        sv.clear();
        a.own_signals(sv);
        assert_eq!(sv.len(), 1, "only the junction of its own");
        sv[0]
    };
    for _ in 0..10 {
        frame(&mut a, &mut host, f, &mut hb, &mut fin, &mut oa, false);
        f += 1;
    }
    // A request is shown until a tick has seen it.
    a.own_signal_request(j, 1, RequestFlags(RequestFlags::PED_CALL))
        .unwrap();
    assert!(view(&a, &mut sv).requests[1].has(RequestFlags::PED_CALL));
    frame(&mut a, &mut host, f, &mut hb, &mut fin, &mut oa, false);
    f += 1;
    assert!(!view(&a, &mut sv).requests[1].has(RequestFlags::PED_CALL));
    // End a green now.
    let mut ended = false;
    for _ in 0..60 {
        let s = view(&a, &mut sv);
        if let Some(g) = (0..2).find(|&g| s.groups[g].light == Light::Green) {
            a.own_signal_end_now(j, g as u8).unwrap();
            frame(&mut a, &mut host, f, &mut hb, &mut fin, &mut oa, false);
            f += 1;
            assert_ne!(
                view(&a, &mut sv).groups[g].light,
                Light::Green,
                "frame {f}: the green outlived its end"
            );
            ended = true;
            break;
        }
        frame(&mut a, &mut host, f, &mut hb, &mut fin, &mut oa, false);
        f += 1;
    }
    assert!(ended, "no green to end in 60 frames");
    // The box hold.
    a.own_box_hold(j, true).unwrap();
    for k in 0..12 {
        frame(&mut a, &mut host, f, &mut hb, &mut fin, &mut oa, false);
        f += 1;
        let s = view(&a, &mut sv);
        assert!(s.box_hold);
        if k >= 2 {
            assert!(
                s.groups.iter().all(|g| g.light == Light::Red),
                "frame {f}: a light under the hold: {:?}",
                s.groups
            );
        }
    }
    a.own_box_hold(j, false).unwrap();
    let mut back = false;
    for _ in 0..20 {
        frame(&mut a, &mut host, f, &mut hb, &mut fin, &mut oa, false);
        f += 1;
        if view(&a, &mut sv)
            .groups
            .iter()
            .any(|g| g.light == Light::Green)
        {
            back = true;
            break;
        }
    }
    assert!(back, "no green within 20 frames of the release");
}

/// CONTRACT 23.31 (d), 6.2: a request given between two frames is kept through the next
/// `begin_frame` (the host's frame start clears only what the host's own signals were given).
/// Would prove it wrong: the request gone after `begin_frame`.
#[test]
fn a_request_between_frames_is_kept_through_begin_frame() {
    let (net, day) = city();
    let mut host = EmbHost::new(&net, day);
    let sig = signalled(&net, &host);
    let mut a = core_own(&net, &host, 1, &sig);
    let mut fin = FrameIn::default();
    let hb: Vec<Handback> = Vec::new();
    host.frame_input(0.0, FRAME_S, &hb, &mut fin);
    a.begin_frame(&fin.lights, &fin.routes);
    a.advance(SimDuration((FRAME_S * 1e6) as u64));
    a.own_signal_request(sig[1], 0, RequestFlags(RequestFlags::PREEMPT))
        .unwrap();
    host.frame_input(FRAME_S, FRAME_S, &hb, &mut fin);
    a.begin_frame(&fin.lights, &fin.routes);
    let mut sv = Vec::new();
    a.own_signals(&mut sv);
    assert!(sv[1].requests[0].has(RequestFlags::PREEMPT), "{:?}", sv[1]);
}

/// CONTRACT 23.31 (a): a junction that becomes the step's own at a build starts as the full
/// mode's does (the controller's reset: group 0 green, the whole maximum green left), and one
/// that is the host's again shows nothing. Would prove it wrong: another start, or a hand-back
/// for a junction given back to the host.
#[test]
fn a_junction_made_its_own_at_a_rebuild_starts_fresh() {
    let (net, day) = city();
    let mut host = EmbHost::new(&net, day);
    let sig = signalled(&net, &host);
    let mut a = core_own(&net, &host, 2, &[]);
    let (mut fin, mut oa) = (FrameIn::default(), FrameOut::default());
    let mut hb = Vec::new();
    for f in 0..30 {
        frame(&mut a, &mut host, f, &mut hb, &mut fin, &mut oa, false);
    }
    let mut sv = Vec::new();
    a.own_signals(&mut sv);
    assert!(sv.is_empty());
    a.set_own_signals(&sig);
    a.build_embedded(&net, &host.lane_lengths());
    a.own_signals(&mut sv);
    assert_eq!(sv.len(), 2);
    for s in &sv {
        assert_eq!(s.groups[0].light, Light::Green, "{s:?}");
        assert_eq!(s.groups[1].light, Light::Red, "{s:?}");
        assert!(s.groups[0].timer_s > 0.0 && s.groups[1].timer_s.is_nan());
    }
    let first = sv[0].groups[0].timer_s;
    a.set_own_signals(&[sig[1]]);
    a.build_embedded(&net, &host.lane_lengths());
    sv.clear();
    a.own_signals(&mut sv);
    assert_eq!(sv.len(), 1);
    assert_eq!(sv[0].junction, sig[1]);
    // Kept its own: carried, not started again.
    assert_eq!(sv[0].groups[0].timer_s.to_bits(), first.to_bits());
}

/// The grid city with no trips: no vehicle ever reaches a light.
fn empty_city() -> (Network, HostDay) {
    let (net, mut day) = city();
    day.trips.clear();
    day.created_s.clear();
    day.seat_events.clear();
    (net, day)
}

/// The colours of the one junction of its own, at the frame's end.
fn lights_of(a: &Core, sv: &mut Vec<SignalView>) -> [Light; 2] {
    sv.clear();
    a.own_signals(sv);
    assert_eq!(sv.len(), 1, "only the junction of its own is handed back");
    [sv[0].groups[0].light, sv[0].groups[1].light]
}

/// CONTRACT 23.31 (d), 6.3, 16.3; the host's answer (2026-12-08): the host passes a
/// pedestrian's call through the request call, from the first build. In a city with both kinds
/// (the first signalled junction the step's own, the second the host's) and no traffic at all,
/// the junction of its own rests in group 0's green past its maximum green; a pedestrian's
/// call on group 0 is accepted and group 0 is red at a frame's end within 16.3's bound (the
/// maximum green plus twice the yellow and all-red, counted from the call; one frame added,
/// as the host reads the frame's end). Would prove it wrong: the call refused, group 0 not
/// green throughout the rest, or group 0 not red within the bound.
#[test]
fn a_pedestrians_call_turns_a_resting_green_red_within_the_bound() {
    let (net, day) = empty_city();
    let mut host = EmbHost::new(&net, day);
    let sig = signalled(&net, &host);
    let j = sig[0];
    let mut a = core_own(&net, &host, 2, &[j]);
    let t = traffic_core::rules::actuated::ActuatedParams::default().timing;
    let bound_s = t.max_green_s + 2.0 * (t.yellow_s + t.all_red_s);
    let (mut fin, mut oa) = (FrameIn::default(), FrameOut::default());
    let mut hb = Vec::new();
    let mut sv = Vec::new();
    let mut f = 0u64;
    // Rest: longer than the maximum green, group 0 green throughout.
    while (f as f64) * FRAME_S < 2.0 * t.max_green_s as f64 {
        frame(&mut a, &mut host, f, &mut hb, &mut fin, &mut oa, false);
        f += 1;
        assert_eq!(
            lights_of(&a, &mut sv),
            [Light::Green, Light::Red],
            "frame {f}: not resting in group 0's green"
        );
    }
    // The call, between two frames, as the host gives it.
    a.own_signal_request(j, 0, RequestFlags(RequestFlags::PED_CALL))
        .expect("a pedestrian's call accepted");
    let mut waited_s = 0.0;
    loop {
        frame(&mut a, &mut host, f, &mut hb, &mut fin, &mut oa, false);
        f += 1;
        waited_s += FRAME_S as f32;
        if lights_of(&a, &mut sv)[0] == Light::Red {
            break;
        }
        assert!(
            waited_s <= bound_s + FRAME_S as f32,
            "group 0 not red {waited_s} s after the call (bound {bound_s} s)"
        );
    }
    println!("group 0 red at the end of the frame {waited_s} s after the call; bound {bound_s} s");
    assert!(waited_s <= bound_s + FRAME_S as f32);
}

/// CONTRACT 6.3, 23.31 (d); the host's answer (2026-12-08): pre-emption is accepted, not
/// refused, and works as in the full mode. A junction of its own resting in group 0's green
/// with no traffic; a pre-emption on group 1 ends group 0's green at once (no minimum green,
/// the yellow and all-red kept), and group 1 is green within the yellow plus the all-red
/// plus one frame. Would prove it wrong: the call refused, group 0 green at the end of the
/// frame of the call, or group 1 not green in time.
#[test]
fn a_pre_emption_is_accepted_and_ends_the_other_green() {
    let (net, day) = empty_city();
    let mut host = EmbHost::new(&net, day);
    let sig = signalled(&net, &host);
    let j = sig[1];
    let mut a = core_own(&net, &host, 1, &[j]);
    let t = traffic_core::rules::actuated::ActuatedParams::default().timing;
    let (mut fin, mut oa) = (FrameIn::default(), FrameOut::default());
    let mut hb = Vec::new();
    let mut sv = Vec::new();
    let mut f = 0u64;
    for _ in 0..10 {
        frame(&mut a, &mut host, f, &mut hb, &mut fin, &mut oa, false);
        f += 1;
    }
    assert_eq!(lights_of(&a, &mut sv), [Light::Green, Light::Red]);
    a.own_signal_request(j, 1, RequestFlags(RequestFlags::PREEMPT))
        .expect("a pre-emption accepted");
    frame(&mut a, &mut host, f, &mut hb, &mut fin, &mut oa, false);
    f += 1;
    assert_ne!(
        lights_of(&a, &mut sv)[0],
        Light::Green,
        "group 0 kept its green"
    );
    let mut waited_s = FRAME_S as f32;
    while lights_of(&a, &mut sv)[1] != Light::Green {
        assert!(
            waited_s <= t.yellow_s + t.all_red_s + FRAME_S as f32,
            "group 1 not green {waited_s} s after the pre-emption"
        );
        frame(&mut a, &mut host, f, &mut hb, &mut fin, &mut oa, false);
        f += 1;
        waited_s += FRAME_S as f32;
    }
}

/// CONTRACT 23.31 (f): the same bits on one and four threads with the step's own signals: the
/// hand-back's and the signals' digests every frame. Would prove it wrong: any frame that
/// differs.
#[test]
fn own_signals_one_and_four_threads_agree() {
    let digests = |threads: usize| {
        let (net, day) = city();
        let mut host = EmbHost::new(&net, day);
        let mut a = core_own(&net, &host, threads, &all_junctions(&net));
        let (mut fin, mut oa) = (FrameIn::default(), FrameOut::default());
        let mut hb = Vec::new();
        let mut sv = Vec::new();
        let mut d = Vec::new();
        for f in 0..200 {
            frame(&mut a, &mut host, f, &mut hb, &mut fin, &mut oa, false);
            sv.clear();
            a.own_signals(&mut sv);
            d.push((handback_digest(&hb), signals_digest(&sv)));
        }
        d
    };
    let (one, four) = (digests(1), digests(4));
    for (f, (x, y)) in one.iter().zip(&four).enumerate() {
        assert_eq!(x, y, "frame {f}");
    }
}

/// The host's adapter passes the rules it builds with (the host's message, 2026-12-08): a
/// junction of the step's own runs the controller of those rules, whichever it is. Under each
/// kind, in a city with both kinds of junctions (the first signalled junction its own, the
/// second the host's) and with every junction its own, 300 frames with traffic: every check
/// holds, both groups of every own junction are green at some frame's end, no front crosses
/// on red at an own junction, and a pedestrian's call and a pre-emption are accepted. Would
/// prove it wrong: a failed check or panic, a group never green, a red crossing at an own
/// junction, or a call refused.
#[test]
fn own_signals_run_under_every_signal_kind() {
    for kind in [
        SignalKind::Actuated,
        SignalKind::Pressure,
        SignalKind::Recorded,
    ] {
        for all in [false, true] {
            let (net, day) = city();
            let mut host = EmbHost::new(&net, day);
            let sig = signalled(&net, &host);
            let own: Vec<u32> = if all { sig.clone() } else { vec![sig[0]] };
            let cfg = Config {
                tick_s: 1.0,
                threads: 2,
                max_vehicles: 4096,
                ..Config::default()
            };
            let mut a = Core::new(cfg, Rules::lane3(kind));
            a.set_own_signals(&own);
            a.build_embedded(&net, &host.lane_lengths());
            a.hard_tally_on = true;
            let (mut fin, mut oa) = (FrameIn::default(), FrameOut::default());
            let mut hb = Vec::new();
            let mut sv = Vec::new();
            let mut green = vec![[false; 2]; own.len()];
            for f in 0..300 {
                if f == 150 {
                    a.own_signal_request(own[0], 0, RequestFlags(RequestFlags::PED_CALL))
                        .expect("a pedestrian's call accepted");
                    a.own_signal_request(own[0], 1, RequestFlags(RequestFlags::PREEMPT))
                        .expect("a pre-emption accepted");
                }
                frame(&mut a, &mut host, f, &mut hb, &mut fin, &mut oa, false);
                sv.clear();
                a.own_signals(&mut sv);
                assert_eq!(sv.len(), own.len(), "{kind:?}");
                for (k, s) in sv.iter().enumerate() {
                    for g in 0..2 {
                        green[k][g] |= s.groups[g].light == Light::Green;
                    }
                }
            }
            assert!(
                green.iter().all(|x| x[0] && x[1]),
                "{kind:?}, all {all}: a group never green: {green:?}"
            );
            // Every crossing on red is sampled (junction in field 11); none at an own one.
            // At the host's junction the mock's cycle (a 4 s yellow, read every 8 s frame)
            // gives some, as it does with no junction the step's own.
            let red = a.output().stats.red_crossings;
            assert_eq!(
                a.red_samples.len() as u64,
                red,
                "{kind:?}: every one sampled"
            );
            let at_own: Vec<u32> = a
                .red_samples
                .iter()
                .map(|s| s[11] as u32)
                .filter(|j| own.contains(j))
                .collect();
            assert!(
                at_own.is_empty(),
                "{kind:?}, all {all}: red crossings at own junctions {at_own:?}"
            );
            assert!(a.emb_stats().reached > 0, "{kind:?}: nothing delivered");
        }
    }
}

/// The colours of the step's own junction `j` at the frame's end, as handed back.
fn lights_at(a: &Core, j: u32, sv: &mut Vec<SignalView>) -> [Light; 2] {
    sv.clear();
    a.own_signals(sv);
    let v = sv.iter().find(|v| v.junction == j).expect("handed back");
    [v.groups[0].light, v.groups[1].light]
}

/// CONTRACT 22.8, 16.3 (E18's junction 237 on the bench): a pedestrian's call counts for the
/// pair coupling as a cross demand does. Two signals of the step's own joined by a lane too
/// short to stand in (as S10's lock), no traffic at all. The first rests in its through
/// green, its partner in its other green; a call on the first's through group is accepted,
/// asks the partner's through group as a cross demand would, and the first's through group
/// is red at a frame's end within 16.3's bound (one frame added, as the host reads the
/// frame's end). Would prove it wrong: the pair not coupled, the call refused, or the
/// through group still green past the bound (before the rule: held for the partner, whose
/// other green rested with nothing to end it, for as long as the run).
#[test]
fn a_pedestrians_call_under_the_pair_coupling_is_served_within_the_bound() {
    let xs = [0.0, 150.0, 181.7, 331.7];
    let ys = [0.0, 150.0, 300.0];
    let mut net = grid_at(&xs, &ys, 2, &[(1, 1), (2, 1)], false).net;
    add_lots(&mut net, 2);
    let groups = net.seat_groups.len();
    let day = HostDay {
        trips: Vec::new(),
        created_s: Vec::new(),
        initial_free: vec![3; groups],
        seat_events: Vec::new(),
    };
    let mut host = EmbHost::new(&net, day);
    let sig = signalled(&net, &host);
    assert_eq!(sig.len(), 2);
    let mut a = core_own(&net, &host, 2, &sig);
    let (j1, j2) = (sig[0], sig[1]);
    let (s1, s2) = (
        a.net.junctions[j1 as usize].signal as usize,
        a.net.junctions[j2 as usize].signal as usize,
    );
    assert!(a.p.signal_coupling);
    assert_eq!(a.sig_partner[s1] as usize, s2, "the pair is coupled");
    assert_eq!(a.sig_partner[s2] as usize, s1);
    let (th1, th2) = (a.sig_through[s1] as usize, a.sig_through[s2] as usize);
    let t = traffic_core::rules::actuated::ActuatedParams::default().timing;
    let bound_s = t.max_green_s + 2.0 * (t.yellow_s + t.all_red_s);
    let (mut fin, mut oa) = (FrameIn::default(), FrameOut::default());
    let mut hb = Vec::new();
    let mut f = 0u64;
    let mut step = |a: &mut Core| {
        frame(a, &mut host, f, &mut hb, &mut fin, &mut oa, false);
        f += 1;
    };
    let green = |a: &Core, j: u32, g: usize| lights_at(a, j, &mut Vec::new())[g] == Light::Green;
    // Runs frames until `cond` holds at a frame's end, within the bound plus a frame.
    let mut until = |a: &mut Core, cond: &dyn Fn(&Core) -> bool| -> f32 {
        let mut waited_s = 0.0f32;
        loop {
            step(a);
            waited_s += FRAME_S as f32;
            if cond(a) {
                return waited_s;
            }
            assert!(
                waited_s <= bound_s + FRAME_S as f32,
                "not done {waited_s} s on (bound {bound_s} s)"
            );
        }
    };
    // The first into its through green, its partner into its other green.
    if !green(&a, j1, th1) {
        a.own_signal_request(j1, (1 - th1) as u8, RequestFlags(RequestFlags::PED_CALL))
            .unwrap();
        until(&mut a, &|a| green(a, j1, th1));
    }
    if !green(&a, j2, 1 - th2) {
        a.own_signal_request(j2, th2 as u8, RequestFlags(RequestFlags::PED_CALL))
            .unwrap();
        until(&mut a, &|a| green(a, j2, 1 - th2));
    }
    // Rest past the maximum green: nothing moves.
    let mut rested = 0.0f32;
    let resting = |a: &Core| green(a, j1, th1) && green(a, j2, 1 - th2);
    while rested < 2.0 * t.max_green_s {
        until(&mut a, &|_| true);
        rested += FRAME_S as f32;
        assert!(resting(&a), "not resting {rested} s on");
    }
    // The call on the first's through group, between two frames, as the host gives it.
    a.own_signal_request(j1, th1 as u8, RequestFlags(RequestFlags::PED_CALL))
        .expect("a pedestrian's call accepted");
    let waited_s = until(&mut a, &|a| !green(a, j1, th1));
    let mut sv = Vec::new();
    assert_eq!(lights_at(&a, j1, &mut sv)[th1], Light::Yellow);
    // Then red after the yellow, as everywhere.
    let red_s = waited_s
        + until(&mut a, &|a| {
            lights_at(a, j1, &mut Vec::new())[th1] == Light::Red
        });
    println!(
        "through green ended {waited_s} s, red at a frame's end {red_s} s after the call; bound {bound_s} s"
    );
    assert!(red_s <= bound_s + FRAME_S as f32);
}
