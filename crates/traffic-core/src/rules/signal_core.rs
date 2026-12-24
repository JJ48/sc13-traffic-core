//! The safety core shared by the signal controllers (CONTRACT.md section 6): the phase
//! machine green -> yellow -> all-red -> green, the requests, the box hold, "end now",
//! the reset, and the lights and timers readers see. A controller only answers one
//! question: "should the green of group `g` end now?" ([`EndGreen`]); everything that keeps
//! the junction safe is here, so the two controllers cannot differ in safety.
//!
//! Safety, by construction:
//! - at most one group is green: only `Green0`/`Green1` light a green, for one group;
//! - a yellow lies between two greens: a green phase is left only for its own yellow, a
//!   yellow lasts `yellow_s` (nothing shortens it, not even "end now"), and only all-red
//!   leads to a green;
//! - one phase change per update, so every phase is published for at least one update;
//! - while the box hold is set no group is green or turns green (a green is ended at
//!   once, all-red is held); the hold is an input the controller cannot write.

use traffic_contract::{Light, RequestFlags};

use super::{SignalInputs, SignalPhase, SignalState};

/// The timing table shared by both controllers. Simulated seconds (CONTRACT.md 2.5).
///
/// Derived from the vehicle table (`data/vehicles/vehicle_types.csv`), with a reference
/// car of the common types: acceleration a = 0.069 m/s², braking b = 0.125 m/s², top speed
/// 5 m/s (fastest type 6.45 m/s at b = 0.121), length 6.3 m. A standing queue is spaced
/// s = 8.3 m (length plus the following law's 2 m jam spacing). A follower starts about one
/// tick (L = 2 s at the slower tick) after its leader. The k-th car of a queue (k = 0 at
/// the line) crosses the stop line at t_k = k L + sqrt(2 k s / a).
/// All values are multiples of 2 s, so a 1 s or 2 s tick hits them exactly.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SignalTiming {
    /// The shortest green: the 4th car of a queue crosses the line (t_3 = 6 + 26.9 s).
    pub min_green_s: f32,
    /// The longest green while the other group waits: a queue of 15 cars, the length of a
    /// median approach (126 m / 8.3 m), crosses the line (t_14 = 28 + 58.0 s); rounded up.
    pub max_green_s: f32,
    /// A car at top speed that is just too close to stop (stopping distance v²/2b) reaches
    /// the line in v/2b: 26.7 s for the fastest type; plus one 2 s tick to react. Also
    /// longer than any frame (8 to 12 s), so every reader sees each yellow.
    pub yellow_s: f32,
    /// Clears a box: the longest common turning curve (90th percentile 40 m) plus the
    /// longest vehicle (12 m) at 5 m/s.
    pub all_red_s: f32,
    /// Gap-out: the green ends early (once the other group waits) when no vehicle has
    /// been detected on its approaches for this long. A discharging queue sends a car over
    /// the line every t_(k+1) - t_k = 2 + 5.4 to 7.5 s for k = 1 to 4; 10 s keeps a moving
    /// queue's green and ends an empty one.
    pub gap_s: f32,
    /// After a pre-emption is seen for the green group, its green is kept this long: an
    /// emergency vehicle detected at the stopping distance (125 m) at 5 m/s crosses the
    /// line in 25 s; plus a tick, rounded.
    pub preempt_hold_s: f32,
    /// A pre-emption never keeps a green longer than this in total (two max greens), so
    /// a stuck pre-emption flag cannot starve the other group for ever.
    pub preempt_max_s: f32,
}

impl Default for SignalTiming {
    fn default() -> Self {
        Self {
            min_green_s: 32.0,
            max_green_s: 90.0,
            yellow_s: 30.0,
            all_red_s: 10.0,
            gap_s: 10.0,
            preempt_hold_s: 30.0,
            preempt_max_s: 180.0,
        }
    }
}

/// The one decision a controller makes: should group `g`'s green end now? Called only
/// when `g` is green, its minimum green is over, nothing forces an end (box hold,
/// pre-emption, "end now") and the other group has a request (see [`other_waits`]).
pub trait EndGreen {
    fn end_green(&self, t: &SignalTiming, s: &SignalState, i: &SignalInputs, g: usize) -> bool;
}

/// `aux` slots the core uses (the controllers may use 2 and 3): per group, seconds of
/// pre-emption hold left (0, the default, is none). Slot 2 tracks waiting seconds of the red group.
const AUX_PREEMPT_LEFT: [usize; 2] = [0, 1];
pub const AUX_WAIT_S: usize = 2;

fn green_of(p: SignalPhase) -> Option<usize> {
    match p {
        SignalPhase::Green0 => Some(0),
        SignalPhase::Green1 => Some(1),
        _ => None,
    }
}

fn green(g: usize) -> SignalPhase {
    if g == 0 {
        SignalPhase::Green0
    } else {
        SignalPhase::Green1
    }
}

fn yellow(g: usize) -> SignalPhase {
    if g == 0 {
        SignalPhase::Yellow0
    } else {
        SignalPhase::Yellow1
    }
}

/// True if group `h` (red) has something waiting for it: a vehicle's demand, a
/// pre-emption, a standing queue, or a pedestrian's call to turn the other group red.
pub fn other_waits(s: &SignalState, i: &SignalInputs, h: usize) -> bool {
    let g = 1 - h;
    s.latched[h].has(RequestFlags::DEMAND | RequestFlags::PREEMPT)
        || s.latched[g].has(RequestFlags::PED_CALL)
        || i.queue[h] > 0
}

/// v1.0 (flow pack): the green group `h` was to have goes back to the other: what waited for it
/// when that one's green ended has left since (a right turn on red), nothing else came.
fn back_to(s: &SignalState, i: &SignalInputs, h: usize) -> bool {
    i.pressure_valid && !other_waits(s, i, h)
}

/// Section 6.5: one group green with a full timer, the other red, no requests.
pub fn reset(t: &SignalTiming, s: &mut SignalState) {
    *s = SignalState {
        phase: SignalPhase::Green0,
        ..Default::default()
    };
    publish(t, s);
}

/// One update (once per tick, after the vehicles).
pub fn update(t: &SignalTiming, s: &mut SignalState, i: &SignalInputs, rule: &impl EndGreen) {
    let dt = i.dt_s.max(0.0);
    // Latch what arrived; the step clears the input flags after this update.
    for g in 0..2 {
        s.latched[g] = RequestFlags(s.latched[g].0 | i.requests[g].0);
        s.since_presence_s[g] = if i.presence[g] {
            0.0
        } else {
            s.since_presence_s[g] + dt
        };
        let left = &mut s.aux[AUX_PREEMPT_LEFT[g]];
        *left = if i.requests[g].has(RequestFlags::PREEMPT) {
            t.preempt_hold_s
        } else {
            (*left - dt).max(0.0)
        };
    }
    s.in_phase_s += dt;

    let next = match s.phase {
        SignalPhase::Green0 | SignalPhase::Green1 => {
            let g = green_of(s.phase).unwrap_or(0);
            let h = 1 - g;
            if other_waits(s, i, h) {
                s.aux[AUX_WAIT_S] += dt;
            } else {
                s.aux[AUX_WAIT_S] = 0.0;
            }
            let pre_g = s.aux[AUX_PREEMPT_LEFT[g]] > 0.0 && s.in_phase_s < t.preempt_max_s;
            let pre_h = s.latched[h].has(RequestFlags::PREEMPT);
            let end = if i.box_hold {
                true
            } else if pre_g {
                false
            } else if pre_h || i.end_now[g] || i.end_now[h] {
                true
            } else if s.in_phase_s < t.min_green_s || !other_waits(s, i, h) {
                false
            } else {
                rule.end_green(t, s, i, g)
            };
            end.then_some(yellow(g))
        }
        SignalPhase::Yellow0 | SignalPhase::Yellow1 => {
            let g = if s.phase == SignalPhase::Yellow0 {
                0
            } else {
                1
            };
            if s.in_phase_s >= t.yellow_s {
                if back_to(s, i, 1 - g) && !i.box_hold {
                    Some(green(g))
                } else if i.box_empty && !i.box_hold {
                    // Dynamic box-empty all_red = 0 s: zero vehicles/grants inside the box.
                    let p0 = s.latched[0].has(RequestFlags::PREEMPT);
                    let p1 = s.latched[1].has(RequestFlags::PREEMPT);
                    let n = match (p0, p1) {
                        (true, false) => 0,
                        (false, true) => 1,
                        _ => 1 - g,
                    };
                    Some(green(n))
                } else {
                    Some(SignalPhase::AllRed { next: 1 - g as u8 })
                }
            } else {
                None
            }
        }
        SignalPhase::AllRed { next } => {
            if i.box_hold || (!i.box_empty && s.in_phase_s < t.all_red_s) {
                None
            } else {
                // A pre-emption of exactly one group decides; else the planned next group.
                let p0 = s.latched[0].has(RequestFlags::PREEMPT);
                let p1 = s.latched[1].has(RequestFlags::PREEMPT);
                let next = (next as usize).min(1);
                let n = match (p0, p1) {
                    (true, false) => 0,
                    (false, true) => 1,
                    _ if back_to(s, i, next) => 1 - next,
                    _ => next,
                };
                Some(green(n))
            }
        }
    };
    if let Some(n) = next {
        s.phase = n;
        s.in_phase_s = 0.0;
        s.aux[AUX_WAIT_S] = 0.0;
    }
    // Serve what the new state serves: a green group's demand and pre-emption, a red
    // group's pedestrian call (pedestrians cross on red).
    for g in 0..2 {
        let mut f = s.latched[g].0;
        if green_of(s.phase) == Some(g) {
            f &= !(RequestFlags::DEMAND | RequestFlags::PREEMPT);
        }
        if light_of(s.phase, g) == Light::Red {
            f &= !RequestFlags::PED_CALL;
        }
        s.latched[g] = RequestFlags(f);
    }
    publish(t, s);
}

fn light_of(p: SignalPhase, g: usize) -> Light {
    match p {
        SignalPhase::Green0 if g == 0 => Light::Green,
        SignalPhase::Green1 if g == 1 => Light::Green,
        SignalPhase::Yellow0 if g == 0 => Light::Yellow,
        SignalPhase::Yellow1 if g == 1 => Light::Yellow,
        _ => Light::Red,
    }
}

/// Sets `lights` and `timers`. A green's timer is the latest it can end once the other
/// group waits (`max_green_s - in_phase_s`, 0 when resting beyond it); a yellow's and an
/// all-red's are exact; a red group's is the latest its green can start.
pub fn publish(t: &SignalTiming, s: &mut SignalState) {
    let left = |d: f32| (d - s.in_phase_s).max(0.0);
    s.lights = [light_of(s.phase, 0), light_of(s.phase, 1)];
    s.timers = match s.phase {
        SignalPhase::Green0 | SignalPhase::Green1 => {
            let g = green_of(s.phase).unwrap_or(0);
            let l = left(t.max_green_s);
            let mut tm = [l + t.yellow_s + t.all_red_s; 2];
            tm[g] = l;
            tm
        }
        SignalPhase::Yellow0 | SignalPhase::Yellow1 => {
            let g = if s.phase == SignalPhase::Yellow0 {
                0
            } else {
                1
            };
            let l = left(t.yellow_s);
            let mut tm = [l + t.all_red_s; 2];
            tm[g] = l;
            tm
        }
        SignalPhase::AllRed { next } => {
            let l = left(t.all_red_s);
            let mut tm = [l + t.max_green_s + t.yellow_s + t.all_red_s; 2];
            tm[(next as usize).min(1)] = l;
            tm
        }
    };
}

#[cfg(test)]
pub(crate) mod testkit {
    //! A deterministic input generator and a published-state checker for controller tests.

    use super::*;

    /// splitmix64: deterministic, no state outside the value.
    pub fn mix(mut x: u64) -> u64 {
        x = x.wrapping_add(0x9E37_79B9_7F4A_7C15);
        x = (x ^ (x >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        x = (x ^ (x >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        x ^ (x >> 31)
    }

    /// Random inputs: `p_*` are chances per tick in 1/1000.
    #[derive(Clone, Copy)]
    pub struct Gen {
        pub seed: u64,
        pub dt: f32,
        pub p_demand: u64,
        pub p_ped: u64,
        pub p_preempt: u64,
        pub p_end_now: u64,
        pub p_hold_toggle: u64,
    }

    impl Gen {
        pub fn inputs(&self, tick: u64, hold: &mut bool) -> SignalInputs {
            let r = |k: u64| mix(self.seed ^ mix(tick.wrapping_mul(16) + k)) % 1000;
            let mut i = SignalInputs {
                dt_s: self.dt,
                ..Default::default()
            };
            for g in 0..2u64 {
                let gi = g as usize;
                let mut f = 0;
                if r(g * 8) < self.p_demand {
                    f |= RequestFlags::DEMAND;
                }
                if r(g * 8 + 1) < self.p_ped {
                    f |= RequestFlags::PED_CALL;
                }
                if r(g * 8 + 2) < self.p_preempt {
                    f |= RequestFlags::PREEMPT;
                }
                i.requests[gi] = RequestFlags(f);
                i.end_now[gi] = r(g * 8 + 3) < self.p_end_now;
                i.presence[gi] = r(g * 8 + 4) < 500;
                i.queue[gi] = (r(g * 8 + 5) % 12) as u16;
                i.feed[gi] = (r(g * 8 + 6) % 12) as u16;
            }
            if r(7) < self.p_hold_toggle {
                *hold = !*hold;
            }
            i.box_hold = *hold;
            i
        }
    }

    /// Checks the published sequence. Returns an error text at the first violation.
    #[derive(Default)]
    pub struct Checker {
        prev: Option<[Light; 2]>,
        /// Updates the current yellow has been published, per group.
        yellow_run: [u32; 2],
        /// The last group that was green and whether a full yellow and all-red followed.
        last_green: Option<usize>,
        cleared: bool,
        red_both_s: f32,
        yellow_s_seen: [f32; 2],
    }

    impl Checker {
        pub fn check(
            &mut self,
            t: &SignalTiming,
            lights: [Light; 2],
            dt: f32,
            hold: bool,
        ) -> Result<(), String> {
            if lights[0] == Light::Green && lights[1] == Light::Green {
                return Err("two greens".into());
            }
            if hold && lights.contains(&Light::Green) {
                return Err("green while the box hold is set".into());
            }
            for g in 0..2 {
                if lights[g] == Light::Yellow {
                    self.yellow_run[g] += 1;
                    self.yellow_s_seen[g] += dt;
                } else {
                    self.yellow_run[g] = 0;
                }
            }
            if let Some(prev) = self.prev {
                for g in 0..2 {
                    // Green may only be followed by green or yellow of the same group.
                    if prev[g] == Light::Green && lights[g] == Light::Red {
                        return Err(format!("group {g}: green straight to red"));
                    }
                    // A yellow ends only after its full duration.
                    if prev[g] == Light::Yellow
                        && lights[g] != Light::Yellow
                        && self.yellow_s_seen[g] + 1e-3 < t.yellow_s
                    {
                        return Err(format!(
                            "group {g}: yellow cut short ({} s)",
                            self.yellow_s_seen[g]
                        ));
                    }
                    if lights[g] != Light::Yellow {
                        self.yellow_s_seen[g] = 0.0;
                    }
                }
            }
            for (g, l) in lights.iter().enumerate() {
                if *l == Light::Green {
                    if let Some(lg) = self.last_green {
                        if lg != g && !self.cleared {
                            return Err(format!(
                                "group {g} green straight after group {lg}'s green"
                            ));
                        }
                    }
                    self.last_green = Some(g);
                    self.cleared = false;
                    self.red_both_s = 0.0;
                }
            }
            if lights == [Light::Red, Light::Red] {
                self.red_both_s += dt;
                // All-red after a yellow of the last green group, for the full all-red.
                if self.red_both_s + 1e-3 >= t.all_red_s {
                    self.cleared = true;
                }
            }
            self.prev = Some(lights);
            Ok(())
        }
    }
}
