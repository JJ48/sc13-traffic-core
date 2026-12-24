//! The plain actuated signal controller (CONTRACT.md section 6, 8.1).
//!
//! A green rests while nothing waits on the other group. Once something waits (a vehicle's
//! demand, a standing queue, a pre-emption, a pedestrian's call to turn this group red),
//! the green ends after its minimum when its approaches have been empty for `gap_s`
//! (gap-out), and at the latest at `max_green_s`. The safety rules (yellow, all-red, box
//! hold, end now, pre-emption, reset) are the shared core's (`signal_core`).

use super::signal_core::{self, EndGreen, SignalTiming};
use super::{SignalController, SignalInputs, SignalState};

/// The parameter table: the shared timing only (see [`SignalTiming`] for each value).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ActuatedParams {
    pub timing: SignalTiming,
}

/// CONTRACT 25.1: the default signal rule's maximum green, s. Measured on the four recorded
/// days (K12, docs/k12_runs.md): 180 s beat 90 s on every day, and 450 s was no better.
pub const MAX_GREEN_S: f32 = 180.0;

impl Default for ActuatedParams {
    /// The shared timing table with the maximum green of 25.1.
    fn default() -> Self {
        Self {
            timing: SignalTiming {
                max_green_s: MAX_GREEN_S,
                ..SignalTiming::default()
            },
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Actuated {
    pub params: ActuatedParams,
}

/// The rule: end on capacity-aware dischargeable max-pressure (when populated), work-conservation
/// spillback gate, gap-out, or at the maximum green (starvation / cull-guard ceiling).
pub fn actuated_end(t: &SignalTiming, s: &SignalState, i: &SignalInputs, g: usize) -> bool {
    if s.in_phase_s >= t.max_green_s {
        return true;
    }
    if !i.pressure_valid {
        return s.since_presence_s[g] >= t.gap_s;
    }
    let h = 1 - g;
    let pg = i.pressure[g];
    let ph = i.pressure[h];
    // Work-conservation spillback gate: never waste green on a standing queue that is
    // 100% downstream-blocked (pg == 0 while queue[g] > 0) when waiting group can discharge.
    if i.queue[g] > 0 && pg <= 0.0 && ph > 0.0 {
        return true;
    }
    // Normal gap-out when green group has no presence (note `gap_queue` already excludes
    // spillback-blocked queues whose pressure == 0).
    if s.since_presence_s[g] >= t.gap_s {
        return true;
    }
    // Convex capacity-aware dischargeable max-pressure with yellow-cost-aware hysteresis:
    // switching costs 30 s of yellow, so only preempt an actively discharging green after
    // sufficient discharge when waiting dischargeable pressure strongly dominates.
    let min_disch = (2.0 * t.yellow_s).max(t.min_green_s);
    if ph > 0.0 && i.queue[h] > 0 && s.in_phase_s >= min_disch {
        let wait_s = s.aux[signal_core::AUX_WAIT_S];
        let esc = 1.0 + 0.5 * ((wait_s - 90.0).max(0.0) / 90.0);
        const MARGIN: f32 = 4.0;
        if ph * esc >= pg * 1.75 + MARGIN {
            return true;
        }
    }
    false
}

struct Rule;
impl EndGreen for Rule {
    fn end_green(&self, t: &SignalTiming, s: &SignalState, i: &SignalInputs, g: usize) -> bool {
        actuated_end(t, s, i, g)
    }
}

impl SignalController for Actuated {
    fn name(&self) -> &'static str {
        "Actuated"
    }

    fn reset(&self, state: &mut SignalState) {
        signal_core::reset(&self.params.timing, state);
    }
    fn update(&self, state: &mut SignalState, input: &SignalInputs) {
        signal_core::update(&self.params.timing, state, input, &Rule);
    }
    fn timing(&self) -> Option<SignalTiming> {
        Some(self.params.timing)
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::rules::signal_core::testkit::{Checker, Gen};
    use crate::rules::SignalPhase;
    use traffic_contract::{Light, RequestFlags};

    pub(crate) fn gens() -> Vec<Gen> {
        let mut v = Vec::new();
        for (k, dt) in [0.5f32, 1.0, 2.0].into_iter().enumerate() {
            for seed in 0..8u64 {
                v.push(Gen {
                    seed: seed * 977 + k as u64,
                    dt,
                    p_demand: [50, 300, 900][seed as usize % 3],
                    p_ped: [0, 5, 50][seed as usize % 3],
                    p_preempt: if seed % 4 == 0 { 3 } else { 0 },
                    p_end_now: if seed % 2 == 0 { 4 } else { 0 },
                    p_hold_toggle: if seed % 3 == 0 { 6 } else { 0 },
                });
            }
        }
        v
    }

    /// Would prove the controller wrong: any of two greens at once, a green followed by
    /// the other group's green without a full yellow and all-red, a yellow shorter than
    /// `yellow_s`, a green straight to red, or a green while the box hold is set (all
    /// checked on what readers see after every update), over 24 random runs of 20,000
    /// ticks with every kind of request, "end now" and box hold.
    pub(crate) fn safety(c: &dyn SignalController, t: &SignalTiming) {
        for gen in gens() {
            let mut s = SignalState::default();
            c.reset(&mut s);
            let mut chk = Checker::default();
            chk.check(t, s.lights, 0.0, false).unwrap();
            let mut hold = false;
            for tick in 0..20_000u64 {
                let i = gen.inputs(tick, &mut hold);
                c.update(&mut s, &i);
                if let Err(e) = chk.check(t, s.lights, gen.dt, hold) {
                    panic!("seed {} dt {} tick {tick}: {e}", gen.seed, gen.dt);
                }
            }
        }
    }

    /// Would prove it wrong: a pedestrian's call on a group (asking it to turn red, so
    /// the pedestrian may cross) not served within the bound
    /// `max_green + yellow + 2 ticks` (CONTRACT 16.3: up to 450 s plus the yellow), with no
    /// pre-emption and no box hold.
    pub(crate) fn ped_bound(c: &dyn SignalController, t: &SignalTiming) -> f32 {
        let mut worst = 0.0f32;
        for mut gen in gens() {
            gen.p_preempt = 0;
            gen.p_hold_toggle = 0;
            gen.p_end_now = 0;
            gen.p_ped = 0;
            let bound = t.max_green_s + t.yellow_s + 2.0 * gen.dt;
            let mut s = SignalState::default();
            c.reset(&mut s);
            let mut hold = false;
            // One call at a time, on a group chosen by the tick.
            let mut call: Option<(usize, f32)> = None;
            for tick in 0..20_000u64 {
                let mut i = gen.inputs(tick, &mut hold);
                if call.is_none() && tick % 97 == 0 {
                    let g = (tick / 97 % 2) as usize;
                    i.requests[g] = RequestFlags(i.requests[g].0 | RequestFlags::PED_CALL);
                    call = Some((g, 0.0));
                }
                c.update(&mut s, &i);
                if let Some((g, waited)) = call {
                    if s.lights[g] == Light::Red {
                        worst = worst.max(waited);
                        call = None;
                    } else {
                        let w = waited + gen.dt;
                        assert!(
                            w <= bound,
                            "seed {} dt {}: call on {g} waits {w} s > {bound} s",
                            gen.seed,
                            gen.dt
                        );
                        call = Some((g, w));
                    }
                }
            }
        }
        worst
    }

    /// Would prove it wrong: a box hold that the controller does not respect (a green
    /// published while it is set, or a green not ended at the first update under it).
    pub(crate) fn box_hold(c: &dyn SignalController) {
        let mut s = SignalState::default();
        c.reset(&mut s);
        let mut i = SignalInputs {
            dt_s: 1.0,
            box_hold: true,
            ..Default::default()
        };
        i.requests[0] = RequestFlags(RequestFlags::PREEMPT);
        i.end_now[1] = true;
        c.update(&mut s, &i);
        assert_eq!(s.phase, SignalPhase::Yellow0, "a green outlived the hold");
        i.requests = Default::default();
        i.end_now = [false; 2];
        for _ in 0..1000 {
            i.queue = [9, 9];
            i.requests = [RequestFlags(RequestFlags::DEMAND | RequestFlags::PREEMPT); 2];
            c.update(&mut s, &i);
            assert!(!s.lights.contains(&Light::Green), "green under the hold");
        }
        assert!(matches!(s.phase, SignalPhase::AllRed { .. }));
        // Released: a green follows within one all-red.
        i.box_hold = false;
        c.update(&mut s, &i);
        assert!(s.lights.contains(&Light::Green));
    }

    /// Would prove it wrong: two runs with the same inputs that differ in any bit, or a
    /// run split over 4 threads that differs from the run on one.
    pub(crate) fn determinism(c: &(dyn SignalController + Sync), seed: u64) {
        const J: usize = 64;
        let run = |threads: usize| -> Vec<SignalState> {
            let mut states = vec![SignalState::default(); J];
            for s in &mut states {
                c.reset(s);
            }
            let chunk = J.div_ceil(threads);
            std::thread::scope(|sc| {
                for (ci, part) in states.chunks_mut(chunk).enumerate() {
                    sc.spawn(move || {
                        for (k, s) in part.iter_mut().enumerate() {
                            let j = (ci * chunk + k) as u64;
                            let gen = Gen {
                                seed: seed ^ (j * 7919),
                                dt: 2.0,
                                p_demand: 200,
                                p_ped: 20,
                                p_preempt: 2,
                                p_end_now: 2,
                                p_hold_toggle: 3,
                            };
                            let mut hold = false;
                            for tick in 0..5_000 {
                                c.update(s, &gen.inputs(tick, &mut hold));
                            }
                        }
                    });
                }
            });
            states
        };
        let a = run(1);
        let b = run(1);
        let c4 = run(4);
        for j in 0..J {
            assert_eq!(
                format!("{:?}", a[j]),
                format!("{:?}", b[j]),
                "rerun, junction {j}"
            );
            assert_eq!(
                format!("{:?}", a[j]),
                format!("{:?}", c4[j]),
                "threads, junction {j}"
            );
        }
    }

    /// Would prove it wrong: "end now" on the green group not ending it at that update,
    /// on the red group not ending the other's green, or cutting a yellow short.
    pub(crate) fn end_now(c: &dyn SignalController, t: &SignalTiming) {
        let mut s = SignalState::default();
        c.reset(&mut s);
        let mut i = SignalInputs {
            dt_s: 2.0,
            ..Default::default()
        };
        i.end_now[0] = true;
        c.update(&mut s, &i);
        assert_eq!(s.phase, SignalPhase::Yellow0, "green0 not ended");
        // End now during yellow: the yellow keeps its full length.
        i.end_now = [true, true];
        let mut ticks = 1;
        while s.phase == SignalPhase::Yellow0 {
            c.update(&mut s, &i);
            ticks += 1;
        }
        assert!(ticks as f32 * 2.0 > t.yellow_s);
        i.end_now = [false; 2];
        while s.phase != SignalPhase::Green1 {
            c.update(&mut s, &i);
        }
        // End now on the red group 0: group 1's green ends.
        i.end_now[0] = true;
        c.update(&mut s, &i);
        assert_eq!(s.phase, SignalPhase::Yellow1);
    }

    /// Would prove it wrong: after a reset anything but group 0 green with a full timer,
    /// group 1 red, no requests.
    pub(crate) fn reset(c: &dyn SignalController, t: &SignalTiming) {
        let mut s = SignalState::default();
        c.reset(&mut s);
        let mut hold = false;
        let gen = gens()[5];
        for tick in 0..777 {
            c.update(&mut s, &gen.inputs(tick, &mut hold));
        }
        c.reset(&mut s);
        assert_eq!(s.lights, [Light::Green, Light::Red]);
        assert_eq!(s.timers[0], t.max_green_s);
        assert_eq!(s.latched, [RequestFlags(0); 2]);
        assert_eq!(s.aux, [0.0; 4]);
    }

    /// Would prove it wrong: any heap allocation in `update` or `reset`.
    pub(crate) fn no_allocation(c: &dyn SignalController) {
        let mut s = SignalState::default();
        let gen = gens()[4];
        let mut hold = false;
        let inputs: Vec<SignalInputs> = (0..5000).map(|t| gen.inputs(t, &mut hold)).collect();
        let before = crate::rules::test_alloc::allocations();
        c.reset(&mut s);
        for i in &inputs {
            c.update(&mut s, i);
        }
        c.reset(&mut s);
        assert_eq!(crate::rules::test_alloc::allocations(), before);
    }

    #[test]
    fn actuated_no_allocation() {
        no_allocation(&Actuated::default());
    }

    /// The actuated rule itself: rests without demand; gap-out after the minimum; never
    /// beyond the maximum while the other group waits.
    #[test]
    fn actuated_rests_gaps_out_and_caps() {
        let c = Actuated::default();
        let t = c.params.timing;
        let mut s = SignalState::default();
        c.reset(&mut s);
        let mut i = SignalInputs {
            dt_s: 1.0,
            presence: [true, false],
            ..Default::default()
        };
        for _ in 0..1000 {
            c.update(&mut s, &i);
        }
        assert_eq!(s.phase, SignalPhase::Green0, "no demand: rests");
        // Demand on 1 while 0 keeps detecting traffic: ends at the max green at the latest.
        c.reset(&mut s);
        i.queue = [0, 3];
        let mut n = 0;
        while s.phase == SignalPhase::Green0 {
            c.update(&mut s, &i);
            n += 1;
        }
        assert_eq!(n as f32, t.max_green_s);
        // Demand on 1 and no presence on 0: ends at the min green.
        c.reset(&mut s);
        i.presence = [false, false];
        let mut n = 0;
        while s.phase == SignalPhase::Green0 {
            c.update(&mut s, &i);
            n += 1;
        }
        assert_eq!(n as f32, t.min_green_s);
    }

    #[test]
    fn actuated_safety() {
        let c = Actuated::default();
        safety(&c, &c.params.timing);
    }
    #[test]
    fn actuated_ped_bound() {
        let c = Actuated::default();
        let worst = ped_bound(&c, &c.params.timing);
        eprintln!("actuated: worst pedestrian wait {worst} s");
    }
    #[test]
    fn actuated_box_hold() {
        box_hold(&Actuated::default());
    }
    #[test]
    fn actuated_determinism() {
        determinism(&Actuated::default(), 42);
    }
    #[test]
    fn actuated_end_now() {
        let c = Actuated::default();
        end_now(&c, &c.params.timing);
    }
    #[test]
    fn actuated_reset() {
        let c = Actuated::default();
        reset(&c, &c.params.timing);
    }

    /// v1.0: the green ended for one waiter. Gone when the yellow ends, or in the all-red after
    /// it, the same group turns green again; still there (or without the flow pack's inputs) the
    /// other one does.
    #[test]
    fn a_green_that_ended_for_nobody_comes_back() {
        let c = Actuated::default();
        let t = c.params.timing;
        // (seconds after the green's end the waiter leaves at, flow pack, box empty)
        let next = |leaves_s: f32, flow: bool, box_empty: bool| {
            let mut s = SignalState::default();
            c.reset(&mut s);
            let mut i = SignalInputs {
                dt_s: 1.0,
                queue: [0, 1],
                pressure: [0.0, 1.0],
                pressure_valid: flow,
                box_empty,
                ..Default::default()
            };
            while s.phase == SignalPhase::Green0 {
                c.update(&mut s, &i);
            }
            let mut after = 0.0;
            let mut red = false;
            while !matches!(s.phase, SignalPhase::Green0 | SignalPhase::Green1) {
                i.queue[1] = u16::from(after < leaves_s);
                c.update(&mut s, &i);
                red |= matches!(s.phase, SignalPhase::AllRed { .. });
                after += 1.0;
            }
            (s.phase, red)
        };
        use SignalPhase::{Green0, Green1};
        assert_eq!(next(5.0, true, true), (Green0, false));
        assert_eq!(next(5.0, true, false), (Green0, false));
        assert_eq!(next(t.yellow_s + 3.0, true, false), (Green0, true));
        assert_eq!(next(1e9, true, true), (Green1, false));
        assert_eq!(next(1e9, true, false), (Green1, true));
        assert_eq!(next(5.0, false, false), (Green1, true));
    }
}
