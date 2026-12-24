//! What one entry the host does not take costs the step (a trace, 2026-12-08).
//!
//! The step grants a head its crossing and moves it into the box; the host does not take the
//! entry and gives the vehicle back at its frame-start place by `relocate`, every frame from
//! then on (E14: the host's place is the truth; 23.33: it comes back without a right). The
//! trace, per frame, beside a control run that is the same in everything but the host taking
//! every entry: where the refused vehicle is at the frame's end, its request, the requests
//! at the junction refused because a conflicting movement is held, the vehicles that entered
//! the junction's boxes, and the vehicles standing behind it in its lane.
//!
//! Run with `--nocapture` (and `REFUSED_FRAMES=100`) to read the trace.
mod common;
#[path = "../../traffic-bench/examples/e1/host.rs"]
mod host;

use common::*;
use host::*;
use traffic_contract::embedded::{
    EmbeddedStep, Handback, RefusedBy, Relocated, Route, TripRequest,
};
use traffic_contract::*;
use traffic_core::rules::{Rules, SignalKind};
use traffic_core::{Config, Core};

const FRAME_S: f64 = 8.0;
const TICK_US: u64 = 1_000_000;

fn city() -> (Network, HostDay) {
    let mut g = grid(5, 4, 150.0, 2, &[(1, 1), (3, 2)], false);
    add_lots(&mut g.net, 2);
    let groups = g.net.seat_groups.len() as u32;
    let trips: Vec<TripSpec> = (0..3000u32)
        .map(|k| {
            trip(
                k,
                (k * 7919) % groups,
                &[(k * 104_729 + 13) % groups, (k * 31) % groups],
                5.0,
            )
        })
        .collect();
    let n = trips.len();
    let day = HostDay {
        trips,
        created_s: (0..n).map(|k| k as f64 * 1.0).collect(),
        initial_free: vec![10; groups as usize],
        seat_events: Vec::new(),
    };
    (g.net, day)
}

/// The step with every signalled junction its own (23.31), the full mode's default rules.
fn core(net: &Network, host: &EmbHost) -> Core {
    let mut c = Core::new(
        Config {
            tick_s: 1.0,
            threads: 1,
            max_vehicles: 4096,
            ..Config::default()
        },
        Rules::lane3(SignalKind::default()),
    );
    let own: Vec<u32> = (0..net.junctions.len() as u32)
        .filter(|&j| net.junctions[j as usize].signal.is_some())
        .collect();
    c.set_own_signals(&own);
    if host.own_routes {
        c.set_own_routes(12);
    }
    c.build_embedded(net, &host.lane_lengths());
    c
}

fn find(hb: &[Handback], trip: TripId) -> Option<&Handback> {
    hb.binary_search_by_key(&trip.0, |h| h.trip.0)
        .ok()
        .map(|k| &hb[k])
}

fn box_junction(p: Place) -> Option<u32> {
    match p {
        Place::Box { junction, .. } => Some(junction),
        _ => None,
    }
}

fn road(p: Place) -> Option<(u32, Direction, u8, f32)> {
    match p {
        Place::Road {
            segment,
            direction,
            lane,
            offset_m,
        } => Some((segment, direction, lane, offset_m)),
        _ => None,
    }
}

/// One frame's numbers at the junction.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Row {
    /// The refused vehicle at the frame's end: in a box of the junction (the step moved it in
    /// again), and its request then.
    in_box: bool,
    request: Option<TripRequest>,
    released: bool,
    /// Requests at the junction refused because a conflicting movement is held, by vehicle,
    /// at the frame's last tick.
    refused_conflict: u32,
    /// Vehicles in the junction's boxes at the frame's end that were not at its start.
    entered: u32,
    /// Vehicles in the refused vehicle's lane behind it, and of them standing.
    behind: u32,
    /// The junction's two groups at the frame's end (a junction of the step's own).
    lights: Option<[Light; 2]>,
    /// Crossings on red in the whole city in the frame (the step's own count).
    red: u64,
}

fn row(c: &Core, start: &[Handback], hb: &[Handback], j: u32, x: TripId) -> Row {
    let mut r = Row::default();
    let me = find(hb, x);
    let mut sv = Vec::new();
    c.own_signals(&mut sv);
    r.lights = sv
        .iter()
        .find(|s| s.junction == j)
        .map(|s| [s.groups[0].light, s.groups[1].light]);
    r.in_box = me.is_some_and(|h| box_junction(h.place) == Some(j));
    if let Some(w) = c.why(x) {
        r.request = Some(w.request);
        r.released = w.released;
    }
    let lane = find(start, x).and_then(|h| road(h.place));
    for h in hb {
        if let Some(w) = c.why(h.trip) {
            if let TripRequest::Refused {
                junction,
                by: RefusedBy::ConflictHeld,
            } = w.request
            {
                r.refused_conflict += u32::from(junction == j);
            }
        }
        if h.trip != x
            && box_junction(h.place) == Some(j)
            && find(start, h.trip).is_none_or(|s| box_junction(s.place) != Some(j))
        {
            r.entered += 1;
        }
        if let (Some((sg, d, l, o)), Some((sg2, d2, l2, o2))) = (lane, road(h.place)) {
            if h.trip != x && (sg, d, l) == (sg2, d2, l2) && o2 < o {
                r.behind += 1;
            }
        }
    }
    r
}

/// What the refusing run found, besides the rows.
#[derive(Clone, Copy, Debug, Default)]
struct Checks {
    relocated: u64,
    /// Of them, given back after the step had it in the junction's box (23.37 (a)'s case).
    from_box: u64,
    /// Of those, `relocate` rebuilt it (23.37 (a): the same vehicle, its history stands).
    from_box_rebuilt: u64,
    /// `relocate` answered `Kept` (the same vehicle, its history kept).
    kept: u64,
    /// After such a `relocate`: it still held a right to cross or a grant (23.37 (a): none).
    right_kept: u64,
    /// `set_route` with the host's route after `relocate` refused (23.37: taken, the vehicle
    /// being on a lane).
    route_refused: u64,
    /// Frames it ended in the box though its group showed red at the frame's start and end.
    in_box_on_red: u64,
    /// With own routes: new stops given (and taken) while the step had it in the box.
    planned_in_box: u64,
    /// A route to another exit given before and after `relocate` (tried, taken).
    alt_before: (u64, u64),
    alt_after: (u64, u64),
    /// The most entries `why` said were given back (23.37 (c)).
    given_back: u16,
    /// Its approach's signal group.
    group: Option<u8>,
}

struct Trace {
    j: u32,
    x: TripId,
    rows: Vec<(Row, Row)>,
    ck: Checks,
}

fn lane_len(host: &EmbHost, sg: u32, d: Direction, l: u8) -> f32 {
    host.lane_lengths()
        .roads
        .iter()
        .find(|r| (r.segment, r.direction, r.lane) == (sg, d, l))
        .map(|r| r.length_m)
        .expect("the lane's length")
}

/// The two groups of junction `j` (one of the step's own) now.
fn lights_at(c: &Core, j: u32) -> Option<[Light; 2]> {
    let mut sv = Vec::new();
    c.own_signals(&mut sv);
    sv.iter()
        .find(|s| s.junction == j)
        .map(|s| [s.groups[0].light, s.groups[1].light])
}

/// Runs the city twice in step (the refusing run and the control, the same until the first
/// refusal) until a vehicle goes from a lane into a box of a junction with (`signal`) or
/// without a signal in one frame; from then on the refusing run gives it back at its
/// frame-start place after every frame, the control run does not. Returns the junction, the
/// trip and the rows (refusing, control) per frame.
fn trace(signal: bool, frames: usize, give: Option<(f32, f32)>, own: bool) -> Trace {
    let (net, day) = city();
    let (_, day_c) = city();
    let mut host = EmbHost::new(&net, day);
    let mut host_c = EmbHost::new(&net, day_c);
    host.own_routes = own;
    host_c.own_routes = own;
    let (mut fin, mut out) = (FrameIn::default(), FrameOut::default());
    let mut a = core(&net, &host);
    let mut c = core(&net, &host_c);
    let (mut hb, mut hb_c): (Vec<Handback>, Vec<Handback>) = (Vec::new(), Vec::new());
    let mut f = 0u64;
    let mut picked: Option<(u32, TripId, Handback)> = None;
    let mut rows = Vec::with_capacity(frames);
    let mut ck = Checks::default();
    while rows.len() < frames {
        assert!(f < 4000, "no entry found");
        if let Some((j, x, back)) = picked {
            // The host does not take the entry. `give` None: it gives the vehicle back where its
            // frame began (the record it holds); Some(v): as the live host does, on its lane with
            // its front 1 m before the line, at speed v. Every frame.
            if find(&hb, x).is_some() {
                let mut rec = host.import_of(&back);
                let mut given = back;
                if let (Some((v, ahead)), Some((sg, d, l, _))) = (give, road(back.place)) {
                    let len = lane_len(&host, sg, d, l);
                    let p = Place::Road {
                        segment: sg,
                        direction: d,
                        lane: l,
                        offset_m: len + ahead - rec.vehicle.front_m,
                    };
                    rec.place = p;
                    rec.speed_m_s = v;
                    given.place = p;
                    given.speed_m_s = v;
                }
                let step_had = find(&hb, x).map(|h| (h.place, h.speed_m_s));
                // With the step's own routes: the host's stop moved 1 m, given every frame (the
                // record carries it), and given by `set_route` while the step has the vehicle in
                // the box: a new stop is planned at once, from the box, so its route then starts at
                // the box's exit, and the same stop later plans nothing again.
                if own {
                    if let Some(st) = rec.route.stop.as_mut() {
                        st.offset_m = (st.offset_m - 1.0).max(0.0);
                    }
                    if step_had.is_some_and(|(p, _)| box_junction(p) == Some(j)) {
                        ck.planned_in_box += u64::from(a.set_route(x, &rec.route));
                    }
                }
                // 23.37: a route naming another exit than the box the step had it in (the host's
                // case): refused before `relocate` (23.16: a box vehicle's exit is fixed), taken
                // after it (the vehicle is on its lane).
                let alt = step_had
                    .filter(|_| !host.own_routes)
                    .filter(|(p, _)| box_junction(*p) == Some(j))
                    .and_then(|_| road(back.place))
                    .and_then(|(sg, d, l, _)| {
                        net.junctions[j as usize].turns.iter().find(|t| {
                            (t.from_segment.0, t.from_direction, t.from_lane) == (sg, d, l)
                                && rec.route.next_segments().first() != Some(&t.to_segment.0)
                        })
                    })
                    .map(|t| {
                        let mut r = Route::default();
                        r.next[0] = t.to_segment.0;
                        r.len = 1;
                        r
                    });
                if let Some(r) = alt {
                    ck.alt_before.0 += 1;
                    ck.alt_before.1 += u64::from(a.set_route(x, &r));
                }
                let res = a.relocate(&rec).expect("relocated");
                ck.relocated += 1;
                ck.kept += u64::from(res == Relocated::Kept);
                let from_box = step_had.is_some_and(|(p, _)| box_junction(p) == Some(j));
                ck.from_box += u64::from(from_box);
                ck.from_box_rebuilt += u64::from(from_box && res != Relocated::Kept);
                if let Some(w) = a.why(x).filter(|_| from_box) {
                    ck.right_kept += u64::from(w.released || w.grants > 0);
                    ck.given_back = ck.given_back.max(w.entries_given_back);
                }
                if let Some(r) = alt {
                    ck.alt_after.0 += 1;
                    ck.alt_after.1 += u64::from(a.set_route(x, &r));
                }
                ck.route_refused += u64::from(!a.set_route(x, &rec.route));
                if rows.len() < 3 || std::env::var("REFUSED_SHOW").is_ok() {
                    println!(
                        "  frame {}: the step had it {:?}; given back {:?} at {} m/s: {:?}; then {:?}",
                        rows.len() + 1,
                        step_had,
                        given.place,
                        given.speed_m_s,
                        res,
                        a.why(x)
                            .map(|w| (w.request, w.released, w.grants, w.stood_s))
                    );
                }
                if let Ok(k) = hb.binary_search_by_key(&x.0, |h| h.trip.0) {
                    hb[k] = given;
                }

                picked = Some((j, x, given));
                ck.group = road(given.place).and_then(|(sg, _, _, _)| {
                    net.junctions[j as usize]
                        .approaches
                        .iter()
                        .find(|ap| ap.segment.0 == sg)
                        .and_then(|ap| ap.signal_group)
                });
            }
        }
        let lights0 = picked.and_then(|(j, _, _)| lights_at(&a, j));
        let (start, start_c) = (hb.clone(), hb_c.clone());
        let (red0, red0_c) = (
            a.output().stats.red_crossings,
            c.output().stats.red_crossings,
        );
        host.frame_input(f as f64 * FRAME_S, FRAME_S, &hb, &mut fin);
        run_frame(
            &mut a,
            &fin,
            Drive::Ticks,
            TICK_US,
            &mut host,
            &mut out,
            &mut |_| {},
        );
        host.on_reports(&out.reports);
        hb.clone_from(&out.hb);
        host_c.frame_input(f as f64 * FRAME_S, FRAME_S, &hb_c, &mut fin);
        run_frame(
            &mut c,
            &fin,
            Drive::Ticks,
            TICK_US,
            &mut host_c,
            &mut out,
            &mut |_| {},
        );
        host_c.on_reports(&out.reports);
        hb_c.clone_from(&out.hb);
        f += 1;
        match picked {
            None => {
                assert!(hb == hb_c, "the control is the same run until the refusal");
                if f < 150 {
                    continue;
                }
                picked = hb.iter().find_map(|h| {
                    let j = box_junction(h.place)?;
                    let s = find(&start, h.trip)?;
                    road(s.place)?;
                    // A head that stood at its line at the frame's start (the host's case).
                    if s.speed_m_s >= 0.5 {
                        return None;
                    }
                    (net.junctions[j as usize].signal.is_some() == signal)
                        .then_some((j, h.trip, *s))
                });
            }
            Some((j, x, _)) => {
                // 23.37 (a): a vehicle without a right does not enter on a red it saw all frame.
                if let (Some(g), Some(l0), Some(l1)) = (ck.group, lights0, lights_at(&a, j)) {
                    let g = usize::from(g.min(1));
                    if l0[g] == Light::Red
                        && l1[g] == Light::Red
                        && find(&hb, x).is_some_and(|h| box_junction(h.place) == Some(j))
                    {
                        ck.in_box_on_red += 1;
                    }
                }
                let mut ra = row(&a, &start, &hb, j, x);
                let mut rc = row(&c, &start_c, &hb_c, j, x);
                ra.red = a.output().stats.red_crossings - red0;
                rc.red = c.output().stats.red_crossings - red0_c;
                rows.push((ra, rc));
            }
        }
    }
    let (j, x, _) = picked.unwrap();
    Trace { j, x, rows, ck }
}

fn report(signal: bool) {
    let frames: usize = std::env::var("REFUSED_FRAMES")
        .ok()
        .and_then(|x| x.parse().ok())
        .unwrap_or(100);
    let Trace { j, x, rows, .. } = trace(signal, frames, None, false);
    println!(
        "\n{} junction {j}, trip {}: frame | refused run: it in the box, its request, released; at the junction: heads refused by a held conflict, others entered; behind it; reds in the city | control: the same",
        if signal { "signalled" } else { "unsignalled" },
        x.0
    );
    let (mut sa, mut sc) = ([0u64; 5], [0u64; 5]);
    for (k, (a, c)) in rows.iter().enumerate() {
        if k < 12 || k + 1 == rows.len() || k % 10 == 9 {
            println!(
                "{:4} | {} {:?} {}; {:?} {} {}; {}; {} | {}; {:?} {} {}; {}; {}",
                k + 1,
                a.in_box,
                a.request,
                a.released,
                a.lights,
                a.refused_conflict,
                a.entered,
                a.behind,
                a.red,
                c.in_box,
                c.lights,
                c.refused_conflict,
                c.entered,
                c.behind,
                c.red
            );
        }
        for (s, r) in [(&mut sa, a), (&mut sc, c)] {
            s[0] += u64::from(r.in_box);
            s[1] += u64::from(r.refused_conflict);
            s[2] += u64::from(r.entered);
            s[3] += u64::from(r.behind);
            s[4] += r.red;
        }
    }
    println!(
        "sums over {frames} frames: frames it is in the box, head-frames refused by a held conflict, others' entries, vehicle-frames behind it, reds: refused {sa:?}, control {sc:?}"
    );
}

#[test]
fn an_entry_the_host_does_not_take_signalled() {
    report(true);
}

#[test]
fn an_entry_the_host_does_not_take_unsignalled() {
    report(false);
}

/// CONTRACT 23.37 (a) to (d): the host gives a head back on its lane at its line after every
/// frame, at rest (`v` 0) or moving, with its front 1 m before the line or 0.05 m before it
/// (the writer's margin). Each time the step had it in the box, it is the same vehicle and
/// then holds no right and no grant; it takes the host's route (`set_route` after
/// `relocate`); it never ends a frame in the box on a red it saw all frame; and `why` counts
/// the entries given back. Printed too, not asserted: the front 0.5 m past the line, standing
/// (23.27 (g); 23.37 speaks of a front before the line). Each with the host's routes and with
/// the step's own (23.32), whose route is rebased on the box's exit at the frame's start.
fn given_back_at_its_line(signal: bool, v: f32) {
    let mut fails = Vec::new();
    for (own, ahead) in [false, true]
        .into_iter()
        .flat_map(|o| [-1.0f32, -0.05, 0.5].map(|a| (o, a)))
    {
        let t = trace(signal, 100, Some((v, ahead)), own);
        let ck = t.ck;
        let sum = |k: usize| -> (u64, u64) {
            t.rows.iter().fold((0, 0), |s, (a, c)| {
                let f = |r: &Row| match k {
                    0 => u64::from(r.in_box),
                    1 => u64::from(r.refused_conflict),
                    _ => u64::from(r.entered),
                };
                (s.0 + f(a), s.1 + f(c))
            })
        };
        println!(
            "{} junction {}{}, trip {}, given back at {v} m/s, front {ahead} m from the line: {ck:?}\n  over 100 frames (refusing run, control): frames it ends in the box {:?}, head-frames refused by a held conflict {:?}, others' entries {:?}",
            if signal { "signalled" } else { "unsignalled" },
            t.j,
            if own { " (own routes)" } else { "" },
            t.x.0,
            sum(0),
            sum(1),
            sum(2)
        );
        if std::env::var("REFUSED_ROWS").is_ok() {
            for (k, (a, _)) in t.rows.iter().enumerate() {
                println!(
                    "  row {}: {:?}",
                    k + 1,
                    (a.in_box, a.request, a.released, a.lights)
                );
            }
        }
        if ahead > 0.0 {
            continue;
        }
        let mut fail = |ok: bool, what: &str| {
            if !ok {
                fails.push(format!("own routes {own}, front {ahead} m: {what}"));
            }
        };
        fail(ck.relocated == 100, "not relocated every frame");
        fail(ck.from_box > 0, "the case did not occur");
        fail(!own || ck.planned_in_box > 0, "no plan was made in the box");
        fail(
            ck.from_box_rebuilt == 0,
            "given back from the box, it was rebuilt",
        );
        fail(
            ck.right_kept == 0,
            "a vehicle given back from the box held a right",
        );
        fail(ck.route_refused == 0, "the host's route was refused");
        fail(
            ck.alt_after.1 == ck.alt_after.0 && (!signal || own || ck.alt_after.0 > 0),
            "a route to another exit was not taken after relocate (or none tried at the signal)",
        );
        fail(
            ck.alt_before.1 == 0,
            "a route to another exit was taken while the step had it in the box (23.16)",
        );
        fail(ck.in_box_on_red == 0, "it entered on a red");
        fail(
            u64::from(ck.given_back) >= ck.from_box.min(2),
            "why does not count the entries given back",
        );
    }
    assert!(fails.is_empty(), "{fails:#?}");
}

#[test]
fn given_back_at_rest_at_its_line_holds_no_right_signalled() {
    given_back_at_its_line(true, 0.0);
}

#[test]
fn given_back_at_rest_at_its_line_holds_no_right_unsignalled() {
    given_back_at_its_line(false, 0.0);
}

#[test]
fn given_back_moving_at_its_line_holds_no_right_signalled() {
    given_back_at_its_line(true, 2.0);
}

#[test]
fn given_back_moving_at_its_line_holds_no_right_unsignalled() {
    given_back_at_its_line(false, 2.0);
}
