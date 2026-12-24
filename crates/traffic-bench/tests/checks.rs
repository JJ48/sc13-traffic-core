//! The overlap and list checks, tested on the null step and on hand-made outputs.
//!
//! What would prove the checker wrong: overlaps reported on the null step (which keeps
//! behind its leader), none on the variant that ignores its leader, or a hand-made overlap
//! in a box or a lot that it misses.

use traffic_bench::checks::{Checker, Kind};
use traffic_bench::driver::{run, Frame, Observer, RunOpts};
use traffic_bench::frames::Schedule;
use traffic_bench::null_step::{Fault, NullParams, NullStep};
use traffic_bench::scenario::{build, ScenarioParams};
use traffic_bench::tcgeom;
use traffic_contract as tc;

fn run_null(fault: Fault) -> Checker {
    let b = build(&ScenarioParams {
        vehicles: 600,
        ..ScenarioParams::small(7)
    });
    let mut step = NullStep::new(NullParams {
        fault,
        ..NullParams::default()
    });
    let mut checker = Checker::default();
    let r = run(
        &mut step,
        &b.scenario,
        &RunOpts::new(Schedule::FastestAt { fps: 30.0 }),
        &mut [&mut checker],
    );
    assert!(r.stats.delivered > 100, "{:?}", r.stats);
    checker
}

#[test]
fn null_step_has_no_overlaps() {
    let c = run_null(Fault::None);
    assert_eq!(
        c.total(),
        0,
        "{:?} {:?}",
        c.counts,
        &c.examples[..c.examples.len().min(5)]
    );
}

#[test]
fn ignoring_the_leader_is_caught() {
    let c = run_null(Fault::IgnoreLeader);
    assert!(c.counts[Kind::LaneOverlap as usize] > 0, "{:?}", c.counts);
    println!(
        "lane overlaps found: {} (first: {:?})",
        c.counts[Kind::LaneOverlap as usize],
        c.examples.first()
    );
}

/// A network with a junction that has two crossing straight turns; returns the junction,
/// the two turn indices and the offsets (metres along each) where they cross.
fn crossing(n: &tc::Network) -> (usize, usize, usize, f32, f32) {
    for (ji, j) in n.junctions.iter().enumerate() {
        for (a, ta) in j.turns.iter().enumerate() {
            for (b, tb) in j.turns.iter().enumerate().skip(a + 1) {
                let (la, lb) = (
                    tcgeom::CurveTable::new(&ta.curve),
                    tcgeom::CurveTable::new(&tb.curve),
                );
                for i in 1..20 {
                    for k in 1..20 {
                        let (ma, mb) =
                            (la.length() * i as f32 / 20.0, lb.length() * k as f32 / 20.0);
                        let pa = tcgeom::bez(&ta.curve, la.param_at(ma));
                        let pb = tcgeom::bez(&tb.curve, lb.param_at(mb));
                        if (pa[0] - pb[0]).hypot(pa[1] - pb[1]) < 0.5 && ma > 6.0 && mb > 6.0 {
                            return (ji, a, b, ma, mb);
                        }
                    }
                }
            }
        }
    }
    panic!("no crossing turns");
}

struct Fake {
    vehicles: Vec<tc::VehicleView>,
    seg_offsets: Vec<u32>,
    seg_entries: Vec<tc::ListEntry>,
    box_offsets: Vec<u32>,
    box_entries: Vec<tc::ListEntry>,
    lot_offsets: Vec<u32>,
    lot_entries: Vec<tc::ListEntry>,
}

impl Fake {
    fn output(&self) -> tc::StepOutput<'_> {
        tc::StepOutput {
            now: tc::SimTime(0),
            vehicles: &self.vehicles,
            segment_lists: tc::OrderedLists {
                offsets: &self.seg_offsets,
                entries: &self.seg_entries,
            },
            box_lists: tc::OrderedLists {
                offsets: &self.box_offsets,
                entries: &self.box_entries,
            },
            lot_lists: tc::OrderedLists {
                offsets: &self.lot_offsets,
                entries: &self.lot_entries,
            },
            building_queues: tc::OrderedLists {
                offsets: &[],
                entries: &[],
            },
            census: tc::Census {
                vehicles: 2,
                waiting: 0,
                types: &[],
                by_type: tc::OrderedLists {
                    offsets: &[0],
                    entries: &[],
                },
            },
            signals: &[],
            events: &[],
            book: &[],
            stats: tc::StepStats::default(),
            phase_ns: &[],
        }
    }
}

/// Vehicles at `places` (trip i in slot i), standing still when `speed` is 0. Lists hold
/// one vehicle per list at most, which is all these tests need.
fn fake(n: &tc::Network, places: &[tc::Place], speed: f32) -> Fake {
    let vehicles = places
        .iter()
        .enumerate()
        .map(|(i, &place)| tc::VehicleView {
            trip: tc::TripId(i as u32),
            state: match place {
                tc::Place::Lot { .. } => tc::VehicleState::InLot,
                tc::Place::Road { .. } => tc::VehicleState::OnRoad,
                _ => tc::VehicleState::InBox,
            },
            place,
            speed_m_s: speed,
            ..Default::default()
        })
        .collect();
    let mut seg_offsets = vec![0u32; n.segments.len() * 2 + 1];
    let mut box_offsets = vec![0u32; n.junctions.len() + 1];
    let curves: usize = n.lots.iter().map(|l| l.curves.len()).sum();
    let mut lot_offsets = vec![0u32; 2 * curves + 1];
    let (mut seg_entries, mut box_entries, mut lot_entries) = (Vec::new(), Vec::new(), Vec::new());
    for (i, p) in places.iter().enumerate() {
        let e = tc::ListEntry {
            slot: tc::VehicleSlot(i as u32),
            alive: true,
        };
        let (entries, offsets, k) = match *p {
            tc::Place::Box { junction, .. } => {
                (&mut box_entries, &mut box_offsets, junction as usize)
            }
            tc::Place::Lot {
                lot,
                curve,
                leaving,
                ..
            } => (
                &mut lot_entries,
                &mut lot_offsets,
                tc::lot_list_index(&n.lots, lot, curve, leaving),
            ),
            tc::Place::Road {
                segment, direction, ..
            } => (
                &mut seg_entries,
                &mut seg_offsets,
                segment as usize * 2 + direction.index(),
            ),
            tc::Place::Nowhere | tc::Place::Crossing { .. } => continue,
        };
        entries.push(e);
        for o in &mut offsets[k + 1..] {
            *o += 1;
        }
    }
    Fake {
        vehicles,
        seg_offsets,
        seg_entries,
        box_offsets,
        box_entries,
        lot_offsets,
        lot_entries,
    }
}

fn check(n: &tc::Network, script: &traffic_bench::trips::Script, fk: &Fake) -> Checker {
    let mut c = Checker::default();
    c.rebuilt(n);
    let f = Frame {
        index: 0,
        delta_s: 8.0,
        now: tc::SimTime(0),
        network: n,
        script,
        step_us: 0.0,
        after_warmup: true,
    };
    c.frame(&f, &fk.output());
    c
}

#[test]
fn hand_made_box_and_lot_overlaps_are_caught() {
    let b = build(&ScenarioParams::small(7));
    let n = &b.scenario.network;
    let script = &b.scenario.script;
    let (j, ta, tb, ma, mb) = crossing(n);
    let j = j as u32;
    // Two vehicles at the crossing point of two turns: an overlap.
    let at_cross = fake(
        n,
        &[
            tc::Place::Box {
                junction: j,
                turn: ta as u32,
                offset_m: ma + 1.0,
            },
            tc::Place::Box {
                junction: j,
                turn: tb as u32,
                offset_m: mb + 1.0,
            },
        ],
        1.0,
    );
    let c = check(n, script, &at_cross);
    assert!(c.counts[Kind::BoxOverlap as usize] == 1, "{:?}", c.counts);
    // The same two turns, one vehicle not yet at the crossing: no overlap.
    let apart = fake(
        n,
        &[
            tc::Place::Box {
                junction: j,
                turn: ta as u32,
                offset_m: ma + 1.0,
            },
            tc::Place::Box {
                junction: j,
                turn: tb as u32,
                offset_m: 0.5,
            },
        ],
        1.0,
    );
    let c = check(n, script, &apart);
    assert_eq!(c.counts[Kind::BoxOverlap as usize], 0, "{:?}", c.examples);
    // Two vehicles on the same turn, 1 m apart: an overlap along the curve.
    let same = fake(
        n,
        &[
            tc::Place::Box {
                junction: j,
                turn: ta as u32,
                offset_m: ma + 1.0,
            },
            tc::Place::Box {
                junction: j,
                turn: ta as u32,
                offset_m: ma,
            },
        ],
        1.0,
    );
    let c = check(n, script, &same);
    assert_eq!(c.counts[Kind::BoxOverlap as usize], 1);
    // Same in a lot.
    let lot = n
        .lots
        .iter()
        .position(|l| l.curves[0].length_m > 8.0)
        .unwrap() as u32;
    let lots = fake(
        n,
        &[
            tc::Place::Lot {
                lot,
                curve: 0,
                leaving: true,
                offset_m: 8.0,
            },
            tc::Place::Lot {
                lot,
                curve: 0,
                leaving: true,
                offset_m: 6.0,
            },
        ],
        1.0,
    );
    let c = check(n, script, &lots);
    assert_eq!(c.counts[Kind::LotOverlap as usize], 1, "{:?}", c.counts);
}

#[test]
fn standing_in_a_box_without_exit_room_is_caught() {
    let b = build(&ScenarioParams::small(7));
    let n = &b.scenario.network;
    let (j, ta, _, ma, _) = crossing(n);
    // Standing in the box with an empty exit lane: fine.
    let ok = fake(
        n,
        &[
            tc::Place::Box {
                junction: j as u32,
                turn: ta as u32,
                offset_m: ma,
            },
            tc::Place::Box {
                junction: j as u32,
                turn: ta as u32,
                offset_m: ma - 20.0,
            },
        ],
        0.0,
    );
    let c = check(n, &b.scenario.script, &ok);
    assert_eq!(c.counts[Kind::StuckInBox as usize], 0, "{:?}", c.examples);
    // A vehicle (trip 0, 5.78 m or longer) standing at the very start of the exit lane:
    // no room, so the vehicle in the box cannot leave.
    let turn = &n.junctions[j].turns[ta];
    let seg = n
        .segments
        .iter()
        .position(|s| s.id == turn.to_segment)
        .unwrap() as u32;
    let blocked = fake(
        n,
        &[
            tc::Place::Box {
                junction: j as u32,
                turn: ta as u32,
                offset_m: ma,
            },
            tc::Place::Road {
                segment: seg,
                direction: turn.to_direction,
                lane: turn.to_lane,
                offset_m: 3.0,
            },
        ],
        0.0,
    );
    let c = check(n, &b.scenario.script, &blocked);
    assert_eq!(c.counts[Kind::StuckInBox as usize], 1, "{:?}", c.examples);
}

/// `CONTRACT.md` 11.9. What would prove the rule wrong: two vehicles a metre apart along
/// the shared path of two turns from one lane flagged as overlapping (the centre-line test
/// alone flags them: 1 m < 1.8 m), or a body pushed a metre into its leader there, or two
/// vehicles side by side on the shared path, not flagged.
#[test]
fn diverging_turns_share_a_path_until_apart() {
    let b = build(&ScenarioParams::small(7));
    let n = &b.scenario.network;
    let script = &b.scenario.script;
    const L: f32 = 2.0;
    let mut probe = Checker::default();
    probe.rebuilt(n);
    // Two turns from one lane whose shared path is over 5.5 m (the synthetic city's are
    // 2 to 7 m) and which part well before their ends.
    let mut found = None;
    'search: for (ji, j) in n.junctions.iter().enumerate() {
        for a in 0..j.turns.len() {
            for b in a + 1..j.turns.len() {
                if let Some((da, db)) = probe.divergence(ji as u32, a as u32, b as u32) {
                    if da.min(db) > 5.5
                        && j.turns[a].length_m > da + 6.0
                        && j.turns[b].length_m > db + 6.0
                    {
                        found = Some((ji as u32, a as u32, b as u32, da, db));
                        break 'search;
                    }
                }
            }
        }
    }
    let (j, ta, tb, da, db) = found.expect("two turns from one lane that part");
    println!("junction {j}, turns {ta} and {tb} part at {da:.2} m and {db:.2} m");
    let pair = |oa: f32, ob: f32| {
        let mut fk = fake(
            n,
            &[
                tc::Place::Box {
                    junction: j,
                    turn: ta,
                    offset_m: oa,
                },
                tc::Place::Box {
                    junction: j,
                    turn: tb,
                    offset_m: ob,
                },
            ],
            1.0,
        );
        for v in &mut fk.vehicles {
            v.length_m = L;
        }
        let c = check(n, script, &fk);
        (
            c.counts[Kind::BoxOverlap as usize],
            c.examples.first().map(|e| e.amount),
        )
    };
    let lead = da.min(db) - 0.3;
    // Bumper to bumper on the shared path, 1 m apart: fine (the old rule flagged it).
    assert_eq!(pair(lead, lead - L - 1.0).0, 0);
    // The follower a metre into its leader: an overlap of 1 m.
    let (k, amount) = pair(lead, lead - L + 1.0);
    assert_eq!(k, 1);
    assert!((amount.unwrap() - 1.0).abs() < 0.02, "{amount:?}");
    // Side by side on the shared path: an overlap.
    assert_eq!(pair(lead, lead).0, 1);
    // Side by side, both wholly past where the curves part: fine.
    assert_eq!(pair(da + 5.0, db + 5.0).0, 0);
    // One past the parting point, the other's front 1 m behind its rear along the path.
    assert_eq!(pair(da + 2.0, da + 2.0 - L - 1.0).0, 0);
}
