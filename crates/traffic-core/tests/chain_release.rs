//! Chained signal left release across a short link (CONTRACT 17.3 / S5 + 20.1 + 25.2 (a)):
//! reproduces the `366 -> 418 (7.77 m) -> j329 (signal)` geometry on a synthetic grid.
mod common;

use common::*;
use traffic_contract::embedded::{
    ApproachLight, Clock, EmbeddedStep, LaneLengths, Route, VehicleImport, VehicleKey,
};
use traffic_contract::*;
use traffic_core::net::{Net, NetParams, TurnKind};
use traffic_core::rules::{Rules, SignalKind};
use traffic_core::{Config, Core, StepParams};

fn veh_type() -> VehicleType {
    // Length 8.5 m (city car scale) cannot stand clear on the 7.77 m short link.
    // On `grid_at` (setback 12 m -> 24 m box), a = 0.30 m/s^2 gives reach ~23 s over the
    // 33.77 m chain, matching `366 -> 418 -> j329`'s ~25-30 s reach inside the 40 s clearance.
    VehicleType {
        id: VehicleTypeId(1),
        length_m: 8.5,
        front_m: 4.5,
        acceleration_m_s2: 0.30,
        braking_m_s2: 0.50,
        top_speed_m_s: 6.0,
    }
}

fn lane_place(net: &Net, lane: u32, s: f32) -> Place {
    let node = net.lanes[lane as usize].node;
    Place::Road {
        segment: net.node_segment[node as usize],
        direction: if node.is_multiple_of(2) {
            Direction::AToB
        } else {
            Direction::BToA
        },
        lane: net.lanes[lane as usize].lane_no,
        offset_m: s,
    }
}

fn route_of(segs: &[u32]) -> Route {
    let mut r = Route::default();
    for (k, &s) in segs.iter().enumerate() {
        r.next[k] = s;
    }
    r.len = segs.len() as u8;
    r
}

fn import_veh(
    slot: u32,
    trip_id: u32,
    place: Place,
    speed_m_s: f32,
    route: Route,
) -> VehicleImport {
    VehicleImport {
        key: VehicleKey { slot, stamp: 1 },
        trip: TripId(trip_id),
        vehicle: veh_type(),
        place,
        speed_m_s,
        route,
        entering: false,
    }
}

/// Builds a 4x3 grid where the horizontal link between `(1, 1)` (Yield) and `(2, 1)` (Signal)
/// has a `7.77 m` drivable lane (exact `seg 418` length), too short for `veh_type()` to stand
/// clear (`5.8 + 2.5 = 8.3 > 7.77`). Returns `(net_spec, net, j_up, j_sig, m_up, m_left, m_opp)`.
fn short_link_to_signal() -> (Network, Net, u32, u32, u32, u32, u32) {
    // Segment length = dx - 2*12.0; 31.77 - 24.0 = 7.77 m.
    let mut g = grid_at(
        &[0.0, 120.0, 151.77, 271.77],
        &[0.0, 120.0, 240.0],
        1,
        &[(2, 1)],
        false,
    );
    let j_up = (4 + 1) as u32; // (1, 1)
    let j_sig = (4 + 2) as u32; // (2, 1)
    for app in &mut g.net.junctions[j_up as usize].approaches {
        app.control = Control::Yield;
    }
    let n = Net::build(&g.net, &NetParams::default());

    // Find: straight `m_up` at `j_up` into the 7.77 m link -> `m_left` (Left) at `j_sig` ->
    // conflicting opposing straight `m_opp` at `j_sig` on the same signal group.
    for m_up in 0..n.movements.len() as u32 {
        let mu = n.movements[m_up as usize];
        if mu.junction != j_up || mu.kind != TurnKind::Straight {
            continue;
        }
        let short_lane = mu.to_lane;
        if n.lanes[short_lane as usize].junction != j_sig {
            continue;
        }
        let sg = n.node_group[n.lanes[short_lane as usize].node as usize];
        for m_left in 0..n.movements.len() as u32 {
            let ml = n.movements[m_left as usize];
            if ml.from_lane != short_lane || ml.kind != TurnKind::Left {
                continue;
            }
            for &m_opp in n.conflicts_of(m_left) {
                let mo = n.movements[m_opp as usize];
                let on = n.lanes[mo.from_lane as usize].node as usize;
                if mo.kind == TurnKind::Straight
                    && mo.from_lane != short_lane
                    && n.node_group[on] == sg
                {
                    return (g.net, n, j_up, j_sig, m_up, m_left, m_opp);
                }
            }
        }
    }
    panic!("short link into signal left + opposing straight not found");
}

fn sig_lights(
    net: &Network,
    n: &Net,
    j_sig: u32,
    g_main: u8,
    light: Light,
    timer_s: f32,
) -> Vec<ApproachLight> {
    let j = &net.junctions[j_sig as usize];
    let mut out = Vec::new();
    for (ai, app) in j.approaches.iter().enumerate() {
        let dir = match app.end {
            SegmentEnd::B => Direction::AToB,
            SegmentEnd::A => Direction::BToA,
        };
        let node = app.segment.0 as usize * 2 + dir.index();
        let is_main = n.node_group[node] == g_main;
        let (l, t) = if is_main {
            (light, timer_s)
        } else {
            // Cross group timer: time until cross green.
            let cross_t = match light {
                Light::Green => timer_s + 40.0,
                Light::Yellow => timer_s + 10.0,
                Light::Red => timer_s,
            };
            (Light::Red, cross_t)
        };
        out.push(ApproachLight {
            junction: j_sig,
            approach: ai as u32,
            light: l,
            timer_s: t,
        });
    }
    out
}

fn run_release_case(left_release: bool) -> (bool, [u64; 12]) {
    let (net_spec, n, _j_up, j_sig, m_up, m_left, m_opp) = short_link_to_signal();
    let mu = n.movements[m_up as usize];
    let ml = n.movements[m_left as usize];
    let mo = n.movements[m_opp as usize];
    let g_main = n.node_group[n.lanes[ml.from_lane as usize].node as usize];
    let up_seg = n.node_segment[n.lanes[mu.from_lane as usize].node as usize];
    let short_seg = n.node_segment[n.lanes[mu.to_lane as usize].node as usize];
    let left_seg = n.node_segment[n.lanes[ml.to_lane as usize].node as usize];
    let up_len = n.lanes[mu.from_lane as usize].length;
    let vt = veh_type();

    let p = StepParams {
        left_release,
        left_green_end: false,
        ..StepParams::default()
    };
    let mut core = Core::with_params(
        Config {
            tick_s: 2.0,
            threads: 1,
            max_vehicles: 32,
            ..Config::default()
        },
        p,
        Rules::lane3(SignalKind::Actuated),
    );
    core.build_embedded(&net_spec, &LaneLengths::default());

    // Chained head standing at the upstream Yield line (2.0 m before stop line),
    // opposing straight already inside `j_sig`'s box holding the conflict during green.
    let rec = vec![
        import_veh(
            1,
            101,
            lane_place(&n, mu.from_lane, up_len - 0.55 - vt.front_m),
            0.0,
            route_of(&[short_seg, left_seg]),
        ),
        import_veh(
            2,
            102,
            Place::Box {
                junction: j_sig,
                turn: mo.turn,
                offset_m: 1.0,
            },
            2.0,
            route_of(&[up_seg]),
        ),
    ];
    core.take_over(Clock::default(), &rec);
    let mut hb = Vec::new();

    // 1. Four 2 s frames of Green: opposing straight is inside `j_sig` holding conflict;
    //    chained head stands at `j_up` (`v = 0`) and marks `STOOD_GREEN | STOOD_AT_LINE`.
    for f in 0..4 {
        let l = sig_lights(
            &net_spec,
            &n,
            j_sig,
            g_main,
            Light::Green,
            10.0 - 2.0 * f as f32,
        );
        core.begin_frame(&l, &[]);
        core.advance(SimDuration::from_secs_f64(2.0));
        hb.clear();
        core.handback(&mut hb);
    }

    // 2. 30 s Yellow (15 frames of 2 s) + 10 s All-Red (5 frames of 2 s):
    //    opposing straight clears the box; chained head should be released and cross `j_sig`'s
    //    line before the cross green starts.
    let mut entered_left_or_box = false;
    for f in 0..15 {
        let rem = 30.0 - 2.0 * f as f32;
        let l = sig_lights(&net_spec, &n, j_sig, g_main, Light::Yellow, rem);
        core.begin_frame(&l, &[]);
        core.advance(SimDuration::from_secs_f64(2.0));
        hb.clear();
        core.handback(&mut hb);
        if hb.iter().any(|h| {
            h.trip == TripId(101)
                && matches!(
                    h.place,
                    Place::Box { junction, .. } if junction == j_sig
                )
        }) {
            entered_left_or_box = true;
        }
        if hb.iter().any(|h| {
            h.trip == TripId(101)
                && matches!(h.place, Place::Road { segment, .. } if segment == left_seg)
        }) {
            entered_left_or_box = true;
        }
    }
    for f in 0..5 {
        let rem = 10.0 - 2.0 * f as f32;
        let l = sig_lights(&net_spec, &n, j_sig, g_main, Light::Red, rem);
        core.begin_frame(&l, &[]);
        core.advance(SimDuration::from_secs_f64(2.0));
        hb.clear();
        core.handback(&mut hb);
        if hb.iter().any(|h| {
            h.trip == TripId(101)
                && (matches!(h.place, Place::Box { junction, .. } if junction == j_sig)
                    || matches!(h.place, Place::Road { segment, .. } if segment == left_seg))
        }) {
            entered_left_or_box = true;
        }
    }
    (entered_left_or_box, core.release_tally)
}

#[test]
fn chained_left_released_on_yellow_and_all_red_without_red_fault() {
    let (went_off, tally_off) = run_release_case(false);
    assert!(
        !went_off,
        "with left_release off, chained head must not cross on yellow/all-red"
    );
    assert_eq!(tally_off[8..12].iter().sum::<u64>(), 0);

    let (went_on, tally) = run_release_case(true);
    assert!(
        went_on,
        "with left_release on, chained head across 7.77 m short link must be released and enter j_sig"
    );
    assert_eq!(
        tally[8..12].iter().sum::<u64>(),
        0,
        "chained released left must cause zero non-released red crossings (tally={tally:?})"
    );
    assert_eq!(
        tally[2] + tally[6],
        0,
        "chained released head must never cross after the all-red (tally={tally:?})"
    );
    assert_eq!(
        tally[0] + tally[1],
        1,
        "chained released head should be tallied once on yellow or all-red (tally={tally:?})"
    );
}

#[test]
fn chained_left_protected_by_left_green_end() {
    let (net_spec, n, _j_up, j_sig, m_up, m_left, m_opp) = short_link_to_signal();
    let mu = n.movements[m_up as usize];
    let ml = n.movements[m_left as usize];
    let mo = n.movements[m_opp as usize];
    let g_main = n.node_group[n.lanes[ml.from_lane as usize].node as usize];
    let up_seg = n.node_segment[n.lanes[mu.from_lane as usize].node as usize];
    let short_seg = n.node_segment[n.lanes[mu.to_lane as usize].node as usize];
    let left_seg = n.node_segment[n.lanes[ml.to_lane as usize].node as usize];
    let opp_seg = n.node_segment[n.lanes[mo.to_lane as usize].node as usize];
    let up_len = n.lanes[mu.from_lane as usize].length;
    let opp_len = n.lanes[mo.from_lane as usize].length;
    let vt = veh_type();

    let p = StepParams {
        left_release: true,
        left_green_end: true,
        left_green_end_s: 20.0,
        ..StepParams::default()
    };
    let mut core = Core::with_params(
        Config {
            tick_s: 2.0,
            threads: 1,
            max_vehicles: 32,
            ..Config::default()
        },
        p,
        Rules::lane3(SignalKind::Actuated),
    );
    core.build_embedded(&net_spec, &LaneLengths::default());

    let rec = vec![
        import_veh(
            1,
            201,
            lane_place(&n, mu.from_lane, up_len - 0.55 - vt.front_m),
            0.0,
            route_of(&[short_seg, left_seg]),
        ),
        // First opposing straight inside `j_sig`'s box so chained head stands during green
        // and sets `STOOD_GREEN`; second opposing straight approaching behind it.
        import_veh(
            2,
            202,
            Place::Box {
                junction: j_sig,
                turn: mo.turn,
                offset_m: 1.0,
            },
            1.5,
            route_of(&[up_seg]),
        ),
        import_veh(
            3,
            203,
            lane_place(&n, mo.from_lane, opp_len - 25.0 - vt.front_m),
            2.0,
            route_of(&[opp_seg, up_seg]),
        ),
    ];
    core.take_over(Clock::default(), &rec);
    let mut hb = Vec::new();
    // 2 frames at 24..22 s green left: chained head stands while `trip 202` holds `m_opp` and sets STOOD_GREEN.
    for f in 0..2 {
        let l1 = sig_lights(
            &net_spec,
            &n,
            j_sig,
            g_main,
            Light::Green,
            24.0 - 2.0 * f as f32,
        );
        core.begin_frame(&l1, &[]);
        core.advance(SimDuration::from_secs_f64(2.0));
        hb.clear();
        core.handback(&mut hb);
    }
    // Drop below left_green_end_s (18 s left): chained head must be protected (`left_end_stats[0] > 0`).
    for f in 0..8 {
        let l = sig_lights(
            &net_spec,
            &n,
            j_sig,
            g_main,
            Light::Green,
            18.0 - 2.0 * f as f32,
        );
        core.begin_frame(&l, &[]);
        core.advance(SimDuration::from_secs_f64(2.0));
        hb.clear();
        core.handback(&mut hb);
    }
    assert!(
        core.left_end_stats[0] > 0,
        "25.2 (a) left_green_end must protect a chained left head across a short link (stats={:?})",
        core.left_end_stats
    );
    assert_eq!(core.release_tally[8..12].iter().sum::<u64>(), 0);
}

/// A 4x3 grid with a signal at `(2, 1)`: a left out of a long approach lane there.
/// Returns `(net_spec, net, j_sig, m_left)`.
fn long_left_at_signal() -> (Network, Net, u32, u32) {
    let g = grid_at(
        &[0.0, 120.0, 240.0, 360.0],
        &[0.0, 120.0, 240.0],
        1,
        &[(2, 1)],
        false,
    );
    let j_sig = (4 + 2) as u32;
    let n = Net::build(&g.net, &NetParams::default());
    for m in 0..n.movements.len() as u32 {
        let mv = n.movements[m as usize];
        if mv.junction == j_sig
            && mv.kind == TurnKind::Left
            && n.lanes[mv.from_lane as usize].length > 60.0
        {
            return (g.net, n, j_sig, m);
        }
    }
    panic!("no left out of a long lane at the signal");
}

/// CONTRACT 25.2 (a): only the protected head is released. The mock host's one entry on red
/// under 23.37 (a') (seed 1, 10 % of entries refused, trip 5826 at junction 153): the host
/// put the head back at its line in the last 20 s of green; the follower, which held a grant,
/// gave it back behind the put (19.11, E7) and asked again in the same tick; the head was
/// protected and granted, and the follower, granted after it in that tick for the same
/// movement, was marked released 12.46 m from the line. It kept the right through the yellow
/// and the all-red, at rest at first, and crept in on the cross green.
#[test]
fn a_follower_granted_in_its_heads_tick_is_not_released() {
    let (net_spec, n, j_sig, m_left) = long_left_at_signal();
    let ml = n.movements[m_left as usize];
    let lane = ml.from_lane;
    let len = n.lanes[lane as usize].length;
    let g_main = n.node_group[n.lanes[lane as usize].node as usize];
    let left_seg = n.node_segment[n.lanes[ml.to_lane as usize].node as usize];
    let vt = veh_type();
    let p = StepParams {
        left_green_end: true,
        left_green_end_s: 20.0,
        ..StepParams::default()
    };
    let stop_zone = p.stop_zone_m;
    let mut core = Core::with_params(
        Config {
            tick_s: 2.0,
            threads: 1,
            max_vehicles: 32,
            ..Config::default()
        },
        p,
        Rules::lane3(SignalKind::Actuated),
    );
    core.build_embedded(&net_spec, &LaneLengths::default());
    // The follower: approaching, 25 m before the line, alone on the lane.
    core.take_over(
        Clock::default(),
        &[import_veh(
            2,
            302,
            lane_place(&n, lane, len - 25.0 - vt.front_m),
            2.0,
            route_of(&[left_seg]),
        )],
    );
    let follower = |core: &Core| {
        core.veh
            .iter()
            .position(|v| v.trip.trip.0 == 302)
            .expect("the follower")
    };
    let mut hb = Vec::new();
    let mut frame = |core: &mut Core, light: Light, t: f32| {
        core.begin_frame(&sig_lights(&net_spec, &n, j_sig, g_main, light, t), &[]);
        core.advance(SimDuration::from_secs_f64(2.0));
        hb.clear();
        core.handback(&mut hb);
    };
    frame(&mut core, Light::Green, 30.0);
    let f = follower(&core);
    assert!(
        core.veh[f].ncommit > 0,
        "the follower is granted as the head"
    );
    // The host puts the head at its line at rest (the writer's 0.05 m) with 18 s of green left.
    core.put(&import_veh(
        1,
        301,
        lane_place(&n, lane, len - 0.05 - vt.front_m),
        0.0,
        route_of(&[left_seg]),
    ))
    .expect("the head is put");
    frame(&mut core, Light::Green, 18.0);
    assert!(
        core.left_end_stats[0] > 0,
        "the head is protected (stats {:?})",
        core.left_end_stats
    );
    let h = core
        .veh
        .iter()
        .position(|v| v.trip.trip.0 == 301)
        .expect("the head");
    assert!(core.veh[h].ncommit > 0, "the protected head is granted");
    assert_ne!(core.veh[h].flags & traffic_core::state::flag::RELEASED, 0);
    let f = follower(&core);
    let v = core.veh[f];
    assert!(
        v.ncommit > 0 && n.lanes[v.lane as usize].length - v.s > stop_zone,
        "the follower is granted again in the head's tick, behind the stop zone ({:?})",
        (v.ncommit, v.lane, v.s)
    );
    assert_eq!(
        v.flags & traffic_core::state::flag::RELEASED,
        0,
        "a follower granted in its protected head's tick is not released (stats {:?})",
        core.left_end_stats
    );
    assert_eq!(core.left_end_stats[2], 1, "one protected head granted");
}

/// The lights of `j_sig`: `main` (with its timer) on the group of `g_main`, `cross` (with its
/// timer) on the other.
fn lights_two(
    net: &Network,
    n: &Net,
    j_sig: u32,
    g_main: u8,
    main: (Light, f32),
    cross: (Light, f32),
) -> Vec<ApproachLight> {
    let j = &net.junctions[j_sig as usize];
    let mut out = Vec::new();
    for (ai, app) in j.approaches.iter().enumerate() {
        let dir = match app.end {
            SegmentEnd::B => Direction::AToB,
            SegmentEnd::A => Direction::BToA,
        };
        let node = app.segment.0 as usize * 2 + dir.index();
        let (light, timer_s) = if n.node_group[node] == g_main {
            main
        } else {
            cross
        };
        out.push(ApproachLight {
            junction: j_sig,
            approach: ai as u32,
            light,
            timer_s,
        });
    }
    out
}

/// CONTRACT 16.9 (a): a released head keeps its right through the all-red only while it will
/// be over its line before the all-red ends. Trip 19007's case (the mock host, 10 %, seed 2,
/// junction 204): a left head at rest 4.40 m before its line, released at its green's end,
/// stood through the yellow, crept in the all-red, could still stop at the all-red's last tick
/// and entered as the cross group turned green. Here the host holds a vehicle standing in the
/// left's box ahead of it (host-moved) through the yellow and the all-red, and takes it off
/// as the cross group turns green.
#[test]
fn a_released_head_that_will_not_be_over_by_the_all_reds_end_gives_its_right_back() {
    let (net_spec, n, j_sig, m_left) = long_left_at_signal();
    let ml = n.movements[m_left as usize];
    let lane = ml.from_lane;
    let len = n.lanes[lane as usize].length;
    let g_main = n.node_group[n.lanes[lane as usize].node as usize];
    let left_seg = n.node_segment[n.lanes[ml.to_lane as usize].node as usize];
    // An opposing straight of the same group, conflicting with the left.
    let m_opp = n
        .conflicts_of(m_left)
        .iter()
        .copied()
        .find(|&c| {
            let mc = n.movements[c as usize];
            mc.kind == TurnKind::Straight
                && n.node_group[n.lanes[mc.from_lane as usize].node as usize] == g_main
        })
        .expect("an opposing straight");
    let mo = n.movements[m_opp as usize];
    let opp_seg = n.node_segment[n.lanes[mo.to_lane as usize].node as usize];
    let vt = veh_type();
    let p = StepParams {
        left_release: true,
        left_green_end: false,
        ..StepParams::default()
    };
    let mut core = Core::with_params(
        Config {
            tick_s: 2.0,
            threads: 1,
            max_vehicles: 32,
            ..Config::default()
        },
        p,
        Rules::lane3(SignalKind::Actuated),
    );
    core.build_embedded(&net_spec, &LaneLengths::default());
    core.take_over(
        Clock::default(),
        &[
            // The head: at rest at its line (it stands there through the green).
            import_veh(
                1,
                401,
                lane_place(&n, lane, len - 0.5 - vt.front_m),
                0.0,
                route_of(&[left_seg]),
            ),
            // The opposing straight standing in its box: the left is refused on green.
            import_veh(
                2,
                402,
                Place::Box {
                    junction: j_sig,
                    turn: mo.turn,
                    offset_m: 9.0,
                },
                0.0,
                route_of(&[opp_seg]),
            ),
            // A vehicle standing in the left's box, its rear 0.5 m past the line: the head
            // cannot be over its line while it stands there.
            import_veh(
                3,
                403,
                Place::Box {
                    junction: j_sig,
                    turn: ml.turn,
                    offset_m: 0.5 + vt.length_m - vt.front_m,
                },
                0.0,
                route_of(&[left_seg]),
            ),
        ],
    );
    assert!(core.set_host_moved(TripId(402)) && core.set_host_moved(TripId(403)));
    let head = |core: &Core| {
        let i = core
            .veh
            .iter()
            .position(|v| v.trip.trip.0 == 401)
            .expect("the head");
        core.veh[i]
    };
    let mut hb = Vec::new();
    let mut frame = |core: &mut Core, main: (Light, f32), cross: (Light, f32)| {
        core.begin_frame(&lights_two(&net_spec, &n, j_sig, g_main, main, cross), &[]);
        core.advance(SimDuration::from_secs_f64(2.0));
        hb.clear();
        core.handback(&mut hb);
    };
    // Green: refused for the held conflict, it stands at its line on green.
    for k in 0..4 {
        let t = 30.0 - 2.0 * k as f32;
        frame(&mut core, (Light::Green, t), (Light::Red, t + 40.0));
    }
    assert_eq!(head(&core).ncommit, 0, "refused on green");
    // Yellow (16 s, then an all-red of 10 s): the opposing straight leaves; the head is
    // released, and stands behind the vehicle in its box.
    core.take_off(TripId(402));
    let mut released = false;
    for k in 0..8 {
        let t = 16.0 - 2.0 * k as f32;
        frame(&mut core, (Light::Yellow, t), (Light::Red, t + 10.0));
        released |= head(&core).flags & traffic_core::state::flag::RELEASED != 0;
    }
    assert!(released, "the head is released at its green's end");
    // The all-red.
    for k in 0..5 {
        let t = 10.0 - 2.0 * k as f32;
        frame(&mut core, (Light::Red, 300.0), (Light::Red, t));
    }
    let h = head(&core);
    let line = n.lanes[h.lane as usize].length - h.s;
    assert!(
        h.lane == lane && line > 0.0,
        "still before its line at the all-red's end ({line:.2} m)"
    );
    assert_eq!(
        h.ncommit, 0,
        "a released head that will not be over its line before the all-red ends gives its right \
         back while it can stop ({line:.2} m before the line, {:.2} m/s)",
        h.v
    );
    // The cross group's green: the vehicle in the box is taken off; the head stays.
    core.take_off(TripId(403));
    for k in 0..6 {
        let t = 40.0 - 2.0 * k as f32;
        frame(&mut core, (Light::Red, t + 40.0), (Light::Green, t));
    }
    assert_eq!(
        core.output().stats.red_crossings,
        0,
        "no entry on red by a vehicle that could have stopped"
    );
}

/// CONTRACT 23.27 (g), 23.28 and 25.2 (a): a vehicle whose front is past its line holds its
/// right; 25.2 (a)'s closing of the movements crossing a protected left takes back only rights
/// that can still stop. The mock host's front past the line without a right (day a, seed 1,
/// the recorded cycle, trip 30008 at junction 267): a straight given standing with its front
/// 4.50 m past its line, granted, held standing by the vehicle ahead in its box, gave its right
/// back on green 16 s before its end because an opposing left was protected and "a standing
/// one always can stop".
#[test]
fn a_front_past_the_line_keeps_its_right_when_a_left_is_protected() {
    let g = grid_at(
        &[0.0, 120.0, 240.0, 360.0],
        &[0.0, 120.0, 240.0],
        1,
        &[(2, 1)],
        false,
    );
    let net_spec = g.net;
    let j_sig = (4 + 2) as u32;
    let n = Net::build(&net_spec, &NetParams::default());
    // A straight out of a long lane, and an opposing left of the same group crossing it.
    let (m_str, m_left) = (0..n.movements.len() as u32)
        .filter(|&m| {
            let mv = n.movements[m as usize];
            mv.junction == j_sig
                && mv.kind == TurnKind::Straight
                && n.lanes[mv.from_lane as usize].length > 60.0
        })
        .find_map(|m| {
            let mv = n.movements[m as usize];
            let g = n.node_group[n.lanes[mv.from_lane as usize].node as usize];
            n.conflicts_of(m)
                .iter()
                .copied()
                .find(|&c| {
                    let mc = n.movements[c as usize];
                    mc.kind == TurnKind::Left
                        && mc.from_lane != mv.from_lane
                        && n.lanes[mc.from_lane as usize].length > 60.0
                        && n.node_group[n.lanes[mc.from_lane as usize].node as usize] == g
                })
                .map(|c| (m, c))
        })
        .expect("a straight crossed by an opposing left of its group");
    let ms = n.movements[m_str as usize];
    let ml = n.movements[m_left as usize];
    let g_main = n.node_group[n.lanes[ms.from_lane as usize].node as usize];
    let seg_of = |lane: u32| n.node_segment[n.lanes[lane as usize].node as usize];
    let vt = veh_type();
    let p = StepParams {
        left_green_end: true,
        left_green_end_s: 20.0,
        ..StepParams::default()
    };
    let mut core = Core::with_params(
        Config {
            tick_s: 2.0,
            threads: 1,
            max_vehicles: 32,
            ..Config::default()
        },
        p,
        Rules::lane3(SignalKind::Actuated),
    );
    core.build_embedded(&net_spec, &LaneLengths::default());
    let len_s = n.lanes[ms.from_lane as usize].length;
    let len_l = n.lanes[ml.from_lane as usize].length;
    core.take_over(
        Clock::default(),
        &[
            // The straight: standing, its front 4.50 m past its line.
            import_veh(
                1,
                501,
                lane_place(&n, ms.from_lane, len_s + 4.50 - vt.front_m),
                0.0,
                route_of(&[seg_of(ms.to_lane)]),
            ),
            // The vehicle ahead of it in its box (the host moves it): its rear 4 m past the line,
            // within the straight's front (the host's overlap): the straight cannot cross.
            import_veh(
                2,
                502,
                Place::Box {
                    junction: j_sig,
                    turn: ms.turn,
                    offset_m: 4.0 + vt.length_m - vt.front_m,
                },
                0.0,
                route_of(&[seg_of(ms.to_lane)]),
            ),
            // The opposing left's head, standing at its line.
            import_veh(
                3,
                503,
                lane_place(&n, ml.from_lane, len_l - 0.5 - vt.front_m),
                0.0,
                route_of(&[seg_of(ml.to_lane)]),
            ),
        ],
    );
    assert!(core.set_host_moved(TripId(502)));
    let straight = |core: &Core| {
        let i = core
            .veh
            .iter()
            .position(|v| v.trip.trip.0 == 501)
            .expect("the straight");
        core.veh[i]
    };
    let mut hb = Vec::new();
    let mut held = 0;
    for k in 0..8 {
        let t = 30.0 - 2.0 * k as f32;
        core.begin_frame(
            &sig_lights(&net_spec, &n, j_sig, g_main, Light::Green, t),
            &[],
        );
        core.advance(SimDuration::from_secs_f64(2.0));
        hb.clear();
        core.handback(&mut hb);
        let v = straight(&core);
        if v.ncommit > 0 {
            held += 1;
        } else if held > 0 {
            panic!(
                "its front past its line ({:.2} m), it gave its right back on green {t} s before \
                 its end (left protections {:?})",
                v.s - n.lanes[v.lane as usize].length,
                core.left_end_stats
            );
        }
    }
    assert!(held > 0, "the straight is granted");
    assert!(
        core.left_end_stats[0] > 0,
        "the opposing left is protected (stats {:?})",
        core.left_end_stats
    );
}

/// CONTRACT 23.27 (g), 23.28 on the yellow: the mock host's last front past the line without
/// a right (day a, own lights, seed 1, trip 30753 at frame 13556): imported standing with its
/// front 4.93 m past its line, granted on green and blocked from crossing by the vehicle in
/// its box, it gave its right back when the yellow came: the yellow test (16.7 (a)) keeps a
/// grant only for a moving vehicle, and a standing one was taken to be able to stop.
#[test]
fn a_front_past_the_line_keeps_its_right_through_the_yellow() {
    let g = grid_at(
        &[0.0, 120.0, 240.0, 360.0],
        &[0.0, 120.0, 240.0],
        1,
        &[(2, 1)],
        false,
    );
    let net_spec = g.net;
    let j_sig = (4 + 2) as u32;
    let n = Net::build(&net_spec, &NetParams::default());
    let m_str = (0..n.movements.len() as u32)
        .find(|&m| {
            let mv = n.movements[m as usize];
            mv.junction == j_sig
                && mv.kind == TurnKind::Straight
                && n.lanes[mv.from_lane as usize].length > 60.0
        })
        .expect("a straight out of a long lane");
    let ms = n.movements[m_str as usize];
    let g_main = n.node_group[n.lanes[ms.from_lane as usize].node as usize];
    let seg_of = |lane: u32| n.node_segment[n.lanes[lane as usize].node as usize];
    let vt = veh_type();
    let mut core = Core::with_params(
        Config {
            tick_s: 2.0,
            threads: 1,
            max_vehicles: 32,
            ..Config::default()
        },
        StepParams::default(),
        Rules::lane3(SignalKind::Actuated),
    );
    core.build_embedded(&net_spec, &LaneLengths::default());
    let len_s = n.lanes[ms.from_lane as usize].length;
    core.take_over(
        Clock::default(),
        &[
            // The straight: standing, its front 4.50 m past its line.
            import_veh(
                1,
                501,
                lane_place(&n, ms.from_lane, len_s + 4.50 - vt.front_m),
                0.0,
                route_of(&[seg_of(ms.to_lane)]),
            ),
            // The vehicle ahead of it in its box (the host moves it), its rear within the
            // straight's excess: the straight cannot cross.
            import_veh(
                2,
                502,
                Place::Box {
                    junction: j_sig,
                    turn: ms.turn,
                    offset_m: 4.0 + vt.length_m - vt.front_m,
                },
                0.0,
                route_of(&[seg_of(ms.to_lane)]),
            ),
        ],
    );
    assert!(core.set_host_moved(TripId(502)));
    let mut hb = Vec::new();
    let mut held = 0;
    // Two frames of green, then the yellow, the all-red and the red.
    let frames = [
        (Light::Green, 4.0),
        (Light::Green, 2.0),
        (Light::Yellow, 4.0),
        (Light::Yellow, 2.0),
        (Light::Red, 2.0),
        (Light::Red, 30.0),
    ];
    for (k, &(light, t)) in frames.iter().enumerate() {
        core.begin_frame(&sig_lights(&net_spec, &n, j_sig, g_main, light, t), &[]);
        core.advance(SimDuration::from_secs_f64(2.0));
        hb.clear();
        core.handback(&mut hb);
        let v = core
            .veh
            .iter()
            .find(|v| v.trip.trip.0 == 501)
            .expect("the straight");
        if v.ncommit > 0 {
            held += 1;
        } else if held > 0 {
            panic!(
                "its front past its line ({:.2} m), it gave its right back in frame {k} ({light:?})",
                v.s - n.lanes[v.lane as usize].length,
            );
        }
    }
    assert!(held > 0, "the straight is granted on green");
}
