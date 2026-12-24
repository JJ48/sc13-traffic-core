//! The recorded cycle (CONTRACT 25.2): each junction runs the fixed cycle the dataset records
//! for it (`signal_groups`: `green_s` and `yellow_s` per group), with no all-red, as the host
//! does. In the embedded mode the lights are the host's; this controller lets the standalone
//! step run under the same timing.
//!
//! Group 0 is green first after a reset. The two groups alternate: green, yellow, then the
//! other group's green. A timed change carries the part of the tick past the change, so the
//! cycle does not drift with the tick. A box hold (6.3) or a client's "end now" (6.4) ends a
//! green early; while the hold is set, a yellow ends in an all-red that lasts until the hold
//! is gone. Requests are not needed: a fixed cycle serves every group in turn.

use super::*;

/// The recorded cycle's numbers where a junction's record has none.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RecordedParams {
    /// Green, s, for a group without a recorded `green_s` (the record's most common, 450).
    pub default_green_s: f32,
    /// Yellow, s, for a group without a recorded `yellow_s` (the record's only value, 30).
    pub default_yellow_s: f32,
    /// All-red between a yellow and the other green, s. The host has none.
    pub all_red_s: f32,
}

impl Default for RecordedParams {
    fn default() -> Self {
        Self {
            default_green_s: 450.0,
            default_yellow_s: 30.0,
            all_red_s: 0.0,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Recorded {
    pub params: RecordedParams,
}

impl Recorded {
    /// The junction's green and yellow per group, s.
    fn timing(&self, i: &SignalInputs) -> ([f32; 2], [f32; 2]) {
        let p = &self.params;
        (
            i.recorded_green_s
                .map(|g| g.unwrap_or(p.default_green_s).max(1.0)),
            i.recorded_yellow_s
                .map(|y| y.unwrap_or(p.default_yellow_s).max(0.0)),
        )
    }

    /// Sets `lights` and `timers` (6.2: seconds left in each group's light).
    fn publish(&self, s: &mut SignalState, green: [f32; 2], yellow: [f32; 2]) {
        let ar = self.params.all_red_s;
        let left = |d: f32| (d - s.in_phase_s).max(0.0);
        let (lights, timers) = match s.phase {
            SignalPhase::Green0 => {
                let t = left(green[0]);
                ([Light::Green, Light::Red], [t, t + yellow[0] + ar])
            }
            SignalPhase::Green1 => {
                let t = left(green[1]);
                ([Light::Red, Light::Green], [t + yellow[1] + ar, t])
            }
            SignalPhase::Yellow0 => {
                let t = left(yellow[0]);
                ([Light::Yellow, Light::Red], [t, t + ar])
            }
            SignalPhase::Yellow1 => {
                let t = left(yellow[1]);
                ([Light::Red, Light::Yellow], [t + ar, t])
            }
            SignalPhase::AllRed { next } => {
                let t = left(ar);
                let n = next as usize;
                let mut timers = [0.0; 2];
                timers[n] = t;
                timers[1 - n] = t + green[n] + yellow[n];
                ([Light::Red, Light::Red], timers)
            }
        };
        s.lights = lights;
        s.timers = timers;
    }
}

impl SignalController for Recorded {
    fn name(&self) -> &'static str {
        "Recorded"
    }

    fn reset(&self, s: &mut SignalState) {
        *s = SignalState {
            phase: SignalPhase::Green0,
            ..Default::default()
        };
        // The junction's own timing arrives with the first update; until then the defaults.
        let p = &self.params;
        self.publish(s, [p.default_green_s; 2], [p.default_yellow_s; 2]);
    }

    fn update(&self, s: &mut SignalState, i: &SignalInputs) {
        let (green, yellow) = self.timing(i);
        let ar = self.params.all_red_s;
        s.in_phase_s += i.dt_s;
        // (next phase, seconds carried into it)
        let next = match s.phase {
            SignalPhase::Green0 | SignalPhase::Green1 => {
                let g = (s.phase == SignalPhase::Green1) as usize;
                let yel = if g == 0 {
                    SignalPhase::Yellow0
                } else {
                    SignalPhase::Yellow1
                };
                if i.box_hold || i.end_now[g] {
                    Some((yel, 0.0))
                } else if s.in_phase_s >= green[g] {
                    Some((yel, s.in_phase_s - green[g]))
                } else {
                    None
                }
            }
            SignalPhase::Yellow0 | SignalPhase::Yellow1 => {
                let g = (s.phase == SignalPhase::Yellow1) as usize;
                (s.in_phase_s >= yellow[g]).then(|| {
                    let over = s.in_phase_s - yellow[g];
                    if i.box_hold || ar > 0.0 {
                        (SignalPhase::AllRed { next: 1 - g as u8 }, over)
                    } else if g == 0 {
                        (SignalPhase::Green1, over)
                    } else {
                        (SignalPhase::Green0, over)
                    }
                })
            }
            SignalPhase::AllRed { next } => (!i.box_hold && s.in_phase_s >= ar).then(|| {
                let p = if next == 0 {
                    SignalPhase::Green0
                } else {
                    SignalPhase::Green1
                };
                // A timed all-red carries its overshoot; one that a hold kept does not.
                let over = s.in_phase_s - ar;
                (p, if over < i.dt_s { over } else { 0.0 })
            }),
        };
        if let Some((n, over)) = next {
            s.phase = n;
            s.in_phase_s = over;
        }
        self.publish(s, green, yellow);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn inputs(green: [f32; 2], yellow: [f32; 2]) -> SignalInputs {
        SignalInputs {
            dt_s: 2.0,
            recorded_green_s: green.map(Some),
            recorded_yellow_s: yellow.map(Some),
            ..Default::default()
        }
    }

    /// The cycle is the record's: group 0 green 450 s, yellow 30 s, then group 1 green
    /// 630 s, yellow 30 s, and again; never both green, no all-red.
    #[test]
    fn runs_the_recorded_cycle() {
        let c = Recorded::default();
        let mut s = SignalState::default();
        c.reset(&mut s);
        let i = inputs([450.0, 630.0], [30.0, 30.0]);
        let mut seen = Vec::new();
        // Two cycles of 1,140 s at a 2 s tick, but the last tick (which starts a third).
        for _ in 0..(450 + 30 + 630 + 30 - 1) {
            c.update(&mut s, &i);
            assert!(!(s.lights[0] == Light::Green && s.lights[1] == Light::Green));
            assert!(!matches!(s.phase, SignalPhase::AllRed { .. }));
            if seen.last() != Some(&s.lights) {
                seen.push(s.lights);
            }
        }
        use Light::*;
        assert_eq!(
            seen,
            vec![
                [Green, Red],
                [Yellow, Red],
                [Red, Green],
                [Red, Yellow],
                [Green, Red],
                [Yellow, Red],
                [Red, Green],
                [Red, Yellow],
            ]
        );
    }

    /// The tick does not make the cycle drift: after whole cycles at a 3 s tick (which does not
    /// divide 450 or 30), group 0 turns green again within one tick of each cycle's start.
    #[test]
    fn the_cycle_does_not_drift() {
        let c = Recorded::default();
        let mut s = SignalState::default();
        c.reset(&mut s);
        let mut i = inputs([451.0, 451.0], [31.0, 31.0]);
        i.dt_s = 3.0;
        let cycle = 2.0 * (451.0 + 31.0);
        let mut t = 0.0;
        let mut starts = Vec::new();
        let mut was = s.lights[0];
        for _ in 0..3000 {
            c.update(&mut s, &i);
            t += 3.0;
            if was != Light::Green && s.lights[0] == Light::Green {
                starts.push(t - s.in_phase_s);
            }
            was = s.lights[0];
        }
        assert!(starts.len() >= 9);
        for (k, &st) in starts.iter().enumerate() {
            let want = cycle * (k + 1) as f32;
            assert!((st - want).abs() < 1e-2, "start {k}: {st} against {want}");
        }
    }

    /// A box hold ends the green and keeps both red until it is gone (6.3).
    #[test]
    fn the_box_hold_is_kept() {
        let c = Recorded::default();
        let mut s = SignalState::default();
        c.reset(&mut s);
        let mut i = inputs([450.0, 450.0], [30.0, 30.0]);
        i.box_hold = true;
        for _ in 0..100 {
            c.update(&mut s, &i);
            assert!(s.lights.iter().all(|&l| l != Light::Green));
        }
        i.box_hold = false;
        c.update(&mut s, &i);
        assert_eq!(s.lights, [Light::Red, Light::Green]);
    }

    /// Where the record has nothing, the defaults (450 s, 30 s) are used.
    #[test]
    fn defaults_where_the_record_has_none() {
        let c = Recorded::default();
        let mut s = SignalState::default();
        c.reset(&mut s);
        let i = SignalInputs {
            dt_s: 2.0,
            ..Default::default()
        };
        let mut n = 0;
        while s.lights[0] == Light::Green {
            c.update(&mut s, &i);
            n += 1;
        }
        assert_eq!(n, 225);
    }
}
