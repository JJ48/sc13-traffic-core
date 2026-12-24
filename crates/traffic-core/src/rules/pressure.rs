//! The pressure-based signal controller (CONTRACT.md 8.3): a group's claim is the queue
//! it would release minus the queue it would feed. After its minimum green, the green
//! ends when the waiting group's claim exceeds its own by `margin_veh`, when its own
//! approaches are empty (gap-out, as the actuated controller), or at `max_green_s`.
//! The safety rules are the shared core's (`signal_core`), identical to the actuated one.

use traffic_contract::RequestFlags;

use super::signal_core::{self, EndGreen, SignalTiming};
use super::{SignalController, SignalInputs, SignalState};

/// The parameter table.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PressureParams {
    pub timing: SignalTiming,
    /// The waiting group's claim must exceed the green group's by this many vehicles.
    /// Each switch costs yellow + all-red = 40 s of no discharge, in which a moving queue
    /// releases about 4 cars (one per 7 to 10 s, see `SignalTiming::gap_s`): switching for
    /// a smaller difference loses more than it gains.
    pub margin_veh: f32,
    /// A latched vehicle demand with no queue counted (a vehicle approaching on red, not
    /// yet standing) counts as this many vehicles.
    pub demand_veh: f32,
}

impl Default for PressureParams {
    fn default() -> Self {
        Self {
            timing: SignalTiming::default(),
            margin_veh: 4.0,
            demand_veh: 1.0,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Pressure {
    pub params: PressureParams,
}

/// A group's claim: the queue it would release minus the queue it would feed.
pub fn claim(p: &PressureParams, s: &SignalState, i: &SignalInputs, g: usize) -> f32 {
    let mut q = i.queue[g] as f32;
    if q == 0.0 && s.latched[g].has(RequestFlags::DEMAND) {
        q = p.demand_veh;
    }
    q - i.feed[g] as f32
}

/// The rule: end when the other group's claim wins by the margin, on gap-out, or at the max.
pub fn pressure_end(p: &PressureParams, s: &SignalState, i: &SignalInputs, g: usize) -> bool {
    let t = &p.timing;
    s.in_phase_s >= t.max_green_s
        || s.since_presence_s[g] >= t.gap_s
        || claim(p, s, i, 1 - g) >= claim(p, s, i, g) + p.margin_veh
}

impl EndGreen for PressureParams {
    fn end_green(&self, _t: &SignalTiming, s: &SignalState, i: &SignalInputs, g: usize) -> bool {
        pressure_end(self, s, i, g)
    }
}

impl SignalController for Pressure {
    fn name(&self) -> &'static str {
        "Pressure"
    }

    fn reset(&self, state: &mut SignalState) {
        signal_core::reset(&self.params.timing, state);
    }
    fn update(&self, state: &mut SignalState, input: &SignalInputs) {
        signal_core::update(&self.params.timing, state, input, &self.params);
    }
    fn timing(&self) -> Option<SignalTiming> {
        Some(self.params.timing)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rules::actuated::tests as common;
    use crate::rules::SignalPhase;

    #[test]
    fn pressure_switches_on_claim() {
        let c = Pressure::default();
        let t = c.params.timing;
        let mut s = SignalState::default();
        c.reset(&mut s);
        // Group 0 keeps traffic coming and has 2 queued; group 1 has 7 queued: claim 7 >= 2 + 4.
        let i = SignalInputs {
            dt_s: 1.0,
            presence: [true, true],
            queue: [2, 7],
            ..Default::default()
        };
        let mut n = 0;
        while s.phase == SignalPhase::Green0 {
            c.update(&mut s, &i);
            n += 1;
        }
        assert_eq!(n as f32, t.min_green_s);
        // Group 1 would feed a full downstream: its claim is 7 - 6 = 1, it does not win.
        c.reset(&mut s);
        let i = SignalInputs { feed: [0, 6], ..i };
        let mut n = 0;
        while s.phase == SignalPhase::Green0 {
            c.update(&mut s, &i);
            n += 1;
        }
        assert_eq!(n as f32, t.max_green_s);
    }

    #[test]
    fn pressure_no_allocation() {
        common::no_allocation(&Pressure::default());
    }
    #[test]
    fn pressure_safety() {
        let c = Pressure::default();
        common::safety(&c, &c.params.timing);
    }
    #[test]
    fn pressure_ped_bound() {
        let c = Pressure::default();
        let worst = common::ped_bound(&c, &c.params.timing);
        eprintln!("pressure: worst pedestrian wait {worst} s");
    }
    #[test]
    fn pressure_box_hold() {
        common::box_hold(&Pressure::default());
    }
    #[test]
    fn pressure_determinism() {
        common::determinism(&Pressure::default(), 7);
    }
    #[test]
    fn pressure_end_now() {
        let c = Pressure::default();
        common::end_now(&c, &c.params.timing);
    }
    #[test]
    fn pressure_reset() {
        let c = Pressure::default();
        common::reset(&c, &c.params.timing);
    }
}
