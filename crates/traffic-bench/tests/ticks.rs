//! The per-tick instruments: crossings on red and braking beyond a type's limit.
//!
//! What would prove them wrong: a crossing on red counted on the null step (it turns only
//! on green, under the light of the previous tick boundary), none on the null step that
//! ignores the lights; a hand-made speed drop over the type's braking not counted, one under
//! it counted, or a cause other than the one planted.

use traffic_bench::driver::{run, Observer, RunOpts, TickCtx};
use traffic_bench::frames::Schedule;
use traffic_bench::null_step::{Fault, NullParams, NullStep};
use traffic_bench::scenario::{build, ScenarioParams};
use traffic_bench::tcgeom;
use traffic_bench::ticks::{Cause, HardBrakes, RedCrossings, CAUSES};
use traffic_contract as tc;

fn run_null(fault: Fault, schedule: Schedule) -> (RedCrossings, HardBrakes, tc::StepStats) {
    let b = build(&ScenarioParams {
        vehicles: 600,
        ..ScenarioParams::small(7)
    });
    let mut step = NullStep::new(NullParams {
        fault,
        ..NullParams::default()
    });
    let mut red = RedCrossings::default();
    let mut brakes = HardBrakes::default();
    let r = run(
        &mut step,
        &b.scenario,
        &RunOpts::new(schedule),
        &mut [&mut red, &mut brakes],
    );
    assert!(r.stats.delivered > 100, "{:?}", r.stats);
    (red, brakes, r.stats)
}

#[test]
fn null_step_crosses_on_green_only() {
    for schedule in [Schedule::FastestAt { fps: 30.0 }, Schedule::Fixed(0.5)] {
        let (red, _, stats) = run_null(Fault::None, schedule);
        println!(
            "{schedule:?}: {} ticks seen of {}, {} crossings: {} green, {} yellow, {} red",
            red.ticks, stats.ticks, red.crossings, red.on_green, red.on_yellow, red.on_red
        );
        assert_eq!(red.ticks, stats.ticks, "every tick seen once");
        assert!(red.on_green > 100);
        assert_eq!(red.on_red, 0, "{:?}", red.examples.first());
        assert_eq!(red.on_yellow, 0);
    }
}

#[test]
fn running_red_is_caught_at_the_tick() {
    let (red, _, _) = run_null(Fault::RunRed, Schedule::FastestAt { fps: 30.0 });
    println!(
        "{} crossings: {} green, {} yellow, {} red ({} could not have stopped, {} as the \
         light turned green); first: {:?}",
        red.crossings,
        red.on_green,
        red.on_yellow,
        red.on_red,
        red.on_red_committed,
        red.on_red_turning_green,
        red.examples.first()
    );
    assert!(red.on_red > 50);
    let e = red.examples[0];
    assert_eq!(e.before.0, tc::Light::Red);
}

#[test]
fn null_step_brakes_are_attributed() {
    // The null step has no braking law: it stops dead behind its leader and at the line.
    let (_, brakes, _) = run_null(Fault::None, Schedule::FastestAt { fps: 30.0 });
    let named: Vec<_> = CAUSES.iter().zip(brakes.counts).collect();
    println!("{} hard brakes: {named:?}", brakes.total());
    assert!(brakes.counts[Cause::Leader as usize] > 0);
    assert!(brakes.counts[Cause::Light as usize] > 0);
    assert_eq!(brakes.counts[Cause::Other as usize], 0);
}

/// A signalled approach of the test city: (signal junction index, group, segment index,
/// direction, lane length of lane 0).
fn approach(n: &tc::Network) -> (u32, u8, u32, tc::Direction, f32) {
    for (ji, j) in n.junctions.iter().enumerate() {
        if j.signal.is_none() {
            continue;
        }
        for a in &j.approaches {
            let Some(g) = a.signal_group else { continue };
            let si = n.segments.iter().position(|s| s.id == a.segment).unwrap();
            let d = match a.end {
                tc::SegmentEnd::B => tc::Direction::AToB,
                tc::SegmentEnd::A => tc::Direction::BToA,
            };
            let len = tcgeom::lane_length(&n.segments[si], d, 0);
            if len > 60.0 {
                return (ji as u32, g, si as u32, d, len);
            }
        }
    }
    panic!("no signalled approach");
}

struct Fake {
    vehicles: Vec<tc::VehicleView>,
    seg_offsets: Vec<u32>,
    seg_entries: Vec<tc::ListEntry>,
    box_offsets: Vec<u32>,
    lot_offsets: Vec<u32>,
    signals: Vec<tc::SignalView>,
    ticks: u64,
}

impl Fake {
    /// Vehicles on one road, lane 0, front first: (offset, speed, seat).
    fn new(n: &tc::Network, seg: u32, d: tc::Direction, vs: &[(f32, f32, Option<u32>)]) -> Self {
        let road = seg as usize * 2 + d.index();
        let mut seg_offsets = vec![0u32; n.segments.len() * 2 + 1];
        for o in &mut seg_offsets[road + 1..] {
            *o = vs.len() as u32;
        }
        Fake {
            vehicles: vs
                .iter()
                .enumerate()
                .map(|(i, &(offset_m, speed_m_s, seat))| tc::VehicleView {
                    trip: tc::TripId(i as u32),
                    state: tc::VehicleState::OnRoad,
                    place: tc::Place::Road {
                        segment: seg,
                        direction: d,
                        lane: 0,
                        offset_m,
                    },
                    speed_m_s,
                    seat: seat.map(tc::SeatGroupId),
                    length_m: 4.0,
                    ..Default::default()
                })
                .collect(),
            seg_offsets,
            seg_entries: (0..vs.len())
                .map(|i| tc::ListEntry {
                    slot: tc::VehicleSlot(i as u32),
                    alive: true,
                })
                .collect(),
            box_offsets: vec![0; n.junctions.len() + 1],
            lot_offsets: vec![0; n.lots.len() + 1],
            signals: Vec::new(),
            ticks: 0,
        }
    }

    fn light(mut self, junction: u32, group: u8, light: tc::Light) -> Self {
        let mut groups = [tc::GroupState {
            light: tc::Light::Red,
            timer_s: 10.0,
        }; 2];
        groups[group as usize].light = light;
        self.signals = vec![tc::SignalView {
            junction,
            groups,
            requests: [tc::RequestFlags(0); 2],
            box_hold: false,
        }];
        self
    }

    fn at(mut self, tick: u64) -> Self {
        self.ticks = tick;
        self
    }

    fn output(&self) -> tc::StepOutput<'_> {
        tc::StepOutput {
            now: tc::SimTime(self.ticks * 1_000_000),
            vehicles: &self.vehicles,
            segment_lists: tc::OrderedLists {
                offsets: &self.seg_offsets,
                entries: &self.seg_entries,
            },
            box_lists: tc::OrderedLists {
                offsets: &self.box_offsets,
                entries: &[],
            },
            lot_lists: tc::OrderedLists {
                offsets: &self.lot_offsets,
                entries: &[],
            },
            building_queues: tc::OrderedLists {
                offsets: &[],
                entries: &[],
            },
            census: tc::Census {
                vehicles: self.vehicles.len() as u32,
                waiting: 0,
                types: &[],
                by_type: tc::OrderedLists {
                    offsets: &[0],
                    entries: &[],
                },
            },
            signals: &self.signals,
            events: &[],
            book: &[],
            stats: tc::StepStats {
                ticks: self.ticks,
                ..Default::default()
            },
            phase_ns: &[],
        }
    }
}

#[test]
fn hand_made_hard_brakes_get_their_cause() {
    let b = build(&ScenarioParams::small(7));
    let n = &b.scenario.network;
    let script = &b.scenario.script;
    let (j, g, seg, d, len) = approach(n);
    let braking = script.trips[1].vehicle.braking_m_s2;
    // Trip 1 brakes from `v0` to `v1` in one 1 s tick; trip 0 is 3 m ahead of it (or far
    // ahead, or gone); the light is `light`.
    let case = |lead_gap: Option<f32>,
                front: f32,
                (v0, v1): (f32, f32),
                light: tc::Light,
                seat: (Option<u32>, Option<u32>),
                removed: &[tc::TripId],
                after_edit: bool|
     -> [u64; 6] {
        let mut hb = HardBrakes::default();
        hb.rebuilt(n);
        let lead = |gap: f32| (front + gap + 4.0, 0.0, None);
        let first = match lead_gap {
            Some(gap) => Fake::new(n, seg, d, &[lead(gap), (front, v0, seat.0)]),
            None => Fake::new(n, seg, d, &[lead(200.0), (front, v0, seat.0)]),
        };
        let second = match lead_gap {
            Some(gap) if removed.is_empty() => {
                Fake::new(n, seg, d, &[lead(gap), (front, v1, seat.1)])
            }
            _ => {
                // Trip 0 gone: trip 1 alone (keeps its trip id in slot 1).
                let mut f = Fake::new(n, seg, d, &[lead(200.0), (front, v1, seat.1)]);
                if lead_gap.is_none() || !removed.is_empty() {
                    f.vehicles[0].state = tc::VehicleState::Free;
                    f.seg_entries[0].alive = false;
                }
                f
            }
        };
        let (first, second) = (
            first.light(j, g, tc::Light::Green).at(10),
            second.light(j, g, light).at(11),
        );
        for (k, f) in [first, second].iter().enumerate() {
            let ctx = TickCtx {
                frame: k as u64,
                network: n,
                script,
                tick_s: 1.0,
                first_in_frame: true,
                after_edit: after_edit && k == 1,
                removed: if k == 1 { removed } else { &[] },
            };
            hb.tick(&ctx, &f.output());
        }
        hb.counts
    };
    let near_line = len - 8.0;
    let mid = len * 0.3;
    let hard = (2.0, 2.0 - 5.0 * braking);
    let soft = (2.0, 2.0 - 0.5 * braking);
    let one = |c: Cause| {
        let mut x = [0u64; 6];
        x[c as usize] = 1;
        x
    };
    let none = |s: &[tc::TripId]| case(None, mid, soft, tc::Light::Green, (None, None), s, false);
    // Within the limit: nothing.
    assert_eq!(none(&[]), [0; 6]);
    // A standing leader 3 m ahead.
    assert_eq!(
        case(
            Some(3.0),
            mid,
            hard,
            tc::Light::Green,
            (None, None),
            &[],
            false
        ),
        one(Cause::Leader)
    );
    // Alone, 8 m before a red.
    assert_eq!(
        case(
            None,
            near_line,
            hard,
            tc::Light::Red,
            (None, None),
            &[],
            false
        ),
        one(Cause::Light)
    );
    // Alone, 8 m before a green line (no grant, no room).
    assert_eq!(
        case(
            None,
            near_line,
            hard,
            tc::Light::Green,
            (None, None),
            &[],
            false
        ),
        one(Cause::Junction)
    );
    // Its seat taken back.
    assert_eq!(
        case(
            None,
            mid,
            hard,
            tc::Light::Green,
            (Some(3), None),
            &[],
            false
        ),
        one(Cause::Removal)
    );
    // Its leader removed by the host before this call.
    assert_eq!(
        case(
            Some(3.0),
            mid,
            hard,
            tc::Light::Green,
            (None, None),
            &[tc::TripId(0)],
            false
        ),
        one(Cause::Removal)
    );
    // The first tick after an edit.
    assert_eq!(
        case(
            Some(3.0),
            mid,
            hard,
            tc::Light::Green,
            (None, None),
            &[],
            true
        ),
        one(Cause::Edit)
    );
    // Alone in the middle of a road under a green: no cause found.
    assert_eq!(
        case(None, mid, hard, tc::Light::Green, (None, None), &[], false),
        one(Cause::Other)
    );
}
