//! The standard following law: the intelligent driver model (a time headway, a jam
//! spacing, a comfortable braking). The step bounds its result by the vehicle's own
//! acceleration and braking and by the safety cap (`crate::follow::safe_speed`).

use super::{FollowInput, FollowingLaw};

/// Parameters, simulated seconds (CONTRACT.md 2.5: vehicles accelerate at 0.04 to 0.07
/// m/s² and brake at 0.09 to 0.13 m/s²; a car at 5 m/s needs about 100 m to stop).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct IdmParams {
    /// Time headway, seconds. At 5 m/s, 3 s keeps 15 m plus the jam spacing.
    pub headway_s: f32,
    /// Jam spacing, metres (bumper to bumper, standing).
    pub jam_spacing_m: f32,
    /// Comfortable braking as a share of the type's braking.
    pub comfort_share: f32,
    /// The free-road exponent.
    pub delta: f32,
}

impl Default for IdmParams {
    fn default() -> Self {
        Self {
            headway_s: 3.0,
            jam_spacing_m: 2.0,
            comfort_share: 0.6,
            delta: 4.0,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Idm {
    pub params: IdmParams,
}

/// CONTRACT 24.1 (`StepParams::free_accel`): the host's own change of speed with nothing
/// ahead: below the target `v_des` it gains exactly `a·τ` up to the target; above it, it falls
/// by `b·τ` at most down to the target.
pub fn free_speed(v: f32, v_des: f32, a: f32, b: f32, tau: f32) -> f32 {
    if v < v_des {
        (v + a * tau).min(v_des)
    } else {
        (v - b * tau).max(v_des)
    }
}

impl Idm {
    /// The model's acceleration, unbounded.
    pub fn acceleration(&self, i: &FollowInput) -> f32 {
        let v0 = i.v_desired.max(0.01);
        let free = 1.0 - crate::math::powf((i.v / v0).max(0.0), self.params.delta);
        self.with_free(i, free)
    }

    /// The acceleration with the free-road term `free` (1 for the obstacle alone).
    fn with_free(&self, i: &FollowInput, free: f32) -> f32 {
        let p = &self.params;
        let a = i.accel.max(1e-6);
        let b = (i.braking * p.comfort_share).max(1e-6);
        if !i.gap.is_finite() {
            return a * free;
        }
        let dv = i.v - i.v_lead;
        let s_star =
            p.jam_spacing_m + (i.v * p.headway_s + i.v * dv / (2.0 * (a * b).sqrt())).max(0.0);
        let gap = i.gap.max(0.01);
        a * (free - (s_star / gap) * (s_star / gap))
    }

    /// S12 (CONTRACT 23.23): bound the speed by what can still stop at `jam_spacing_m` within
    /// the vehicle's own braking even if the leader brakes at its own limit. Without this cap
    /// the IDM's low-acceleration dynamics (2.5) overshoot `jam_spacing_m` by about 0.55 m
    /// before reaching rest.
    fn cap_stop(&self, i: &FollowInput, v: f32) -> f32 {
        if v <= 0.0 || !i.gap.is_finite() {
            return v;
        }
        let b = i.braking.max(1e-4);
        let g = i.gap + i.v_lead * i.v_lead / (2.0 * i.lead_braking.max(1e-4))
            - self.params.jam_spacing_m;
        if g <= 0.0 {
            return 0.0;
        }
        // Fast path: if `v` already fits inside the stopping room, no square root is needed.
        if 0.5 * (i.v + v) * i.tick_s + v * v / (2.0 * b) <= g {
            return v;
        }
        v.min(crate::follow::safe_speed(
            i.gap,
            i.v_lead,
            i.lead_braking,
            i.v,
            b,
            i.tick_s,
            self.params.jam_spacing_m,
        ))
    }
}

impl FollowingLaw for Idm {
    fn next_speed(&self, i: &FollowInput) -> f32 {
        let v = (i.v + self.acceleration(i) * i.tick_s).max(0.0);
        self.cap_stop(i, v)
    }

    /// The interaction term alone: `a·(1 − (s*/gap)²)`, capped to stop at `jam_spacing_m`.
    fn obstacle_speed(&self, i: &FollowInput) -> f32 {
        let v = (i.v + self.with_free(i, 1.0) * i.tick_s).max(0.0);
        self.cap_stop(i, v)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn input(v: f32, gap: f32, v_lead: f32) -> FollowInput {
        FollowInput {
            tick_s: 1.0,
            v,
            v_desired: 5.0,
            accel: 0.07,
            braking: 0.12,
            gap,
            v_lead,
            lead_braking: 0.12,
        }
    }

    #[test]
    fn free_road_accelerates_and_tops_out() {
        let law = Idm::default();
        assert!(law.next_speed(&input(0.0, f32::INFINITY, 0.0)) > 0.0);
        let near_top = law.next_speed(&input(5.0, f32::INFINITY, 0.0));
        assert!(near_top <= 5.0 + 1e-4);
    }

    /// 24.1: with nothing ahead the obstacle term is the full acceleration; the free speed
    /// gains exactly `a·τ` up to the target and falls by `b·τ` at most above it.
    #[test]
    fn the_free_gain_is_the_types() {
        let law = Idm::default();
        let far = input(3.0, f32::INFINITY, 0.0);
        assert_eq!(law.obstacle_speed(&far), 3.0 + 0.07);
        assert!(law.next_speed(&far) < 3.0 + 0.07 * 0.9);
        assert_eq!(free_speed(3.0, 5.0, 0.07, 0.12, 1.0), 3.07);
        assert_eq!(free_speed(4.98, 5.0, 0.07, 0.12, 1.0), 5.0);
        assert_eq!(free_speed(6.0, 5.0, 0.07, 0.12, 1.0), 6.0 - 0.12);
        // A close obstacle still brakes, and harder than with nothing ahead.
        assert!(law.obstacle_speed(&input(4.0, 40.0, 0.0)) < 4.0);
    }

    #[test]
    fn brakes_for_a_standing_obstacle() {
        let law = Idm::default();
        assert!(law.next_speed(&input(4.0, 40.0, 0.0)) < 4.0);
    }

    /// S12 (CONTRACT 23.23): a vehicle approaching a standing obstacle from speed comes to rest
    /// at `jam_spacing_m` (not inside it) without braking harder than its type's braking, across
    /// the vehicles' parameter range and ticks 0.5, 1.0 and 2.0 s, in both `next_speed` and
    /// `obstacle_speed`, and in a mixed 10-vehicle platoon.
    /// Would prove it wrong: any final gap outside `jam_spacing_m ± 1e-3`, any tick braking
    /// harder than `b_max`, or any vehicle still moving at >= 1e-3 m/s after 400 ticks.
    #[test]
    fn stops_at_jam_spacing_without_overshoot_or_hard_brake() {
        assert_eq!(Idm::default().params.jam_spacing_m, 2.0);
        for s0 in [2.0f32, 3.0] {
            let law = Idm {
                params: IdmParams {
                    jam_spacing_m: s0,
                    ..Default::default()
                },
            };
            for tau in [0.5f32, 1.0, 2.0] {
                for &(a, b, v_des) in &[
                    (0.04f32, 0.09f32, 2.0f32),
                    (0.04, 0.13, 5.0),
                    (0.07, 0.09, 5.0),
                    (0.07, 0.13, 2.0),
                    (0.055, 0.11, 3.5),
                ] {
                    for free_accel in [false, true] {
                        let mut v = v_des;
                        let mut gap = 150.0f32;
                        for _ in 0..400 {
                            let inp = FollowInput {
                                tick_s: tau,
                                v,
                                v_desired: v_des,
                                accel: a,
                                braking: b,
                                gap,
                                v_lead: 0.0,
                                lead_braking: b,
                            };
                            let v_law = if free_accel {
                                law.obstacle_speed(&inp)
                                    .min(free_speed(v, v_des, a, b, tau))
                            } else {
                                law.next_speed(&inp)
                            };
                            let v_lo = (v - b * tau).max(0.0);
                            let v_hi = v + a * tau;
                            let v2 = v_law.clamp(v_lo, v_hi);
                            let v_safe = crate::follow::safe_speed(gap, 0.0, 1.0, v, b, tau, 1.0);
                            assert!(
                                v2 <= v_safe + 1e-4 && v_safe >= v_lo - 1e-4,
                                "hard brake at s0={s0} tau={tau} a={a} b={b} gap={gap} v={v}"
                            );
                            gap -= crate::follow::travel(v, v2, b, tau);
                            v = v2;
                        }
                        assert!(
                            v < 1e-3,
                            "still moving v={v} at s0={s0} tau={tau} a={a} b={b}"
                        );
                        assert!(
                            (gap - s0).abs() < 1e-3,
                            "stopped at gap={gap}, want {s0} (tau={tau} a={a} b={b} free_accel={free_accel})"
                        );
                    }
                }
            }
        }
        // Mixed 10-vehicle platoon braking to a stop line (at the host's 3.0 m gap).
        let s0 = 3.0f32;
        let law = Idm {
            params: IdmParams {
                jam_spacing_m: s0,
                ..Default::default()
            },
        };
        let types = [
            (0.07f32, 0.13f32, 5.0f32, 5.0f32),
            (0.04, 0.09, 4.5, 9.0),
            (0.06, 0.11, 5.0, 6.0),
            (0.05, 0.10, 4.8, 7.0),
            (0.07, 0.12, 5.0, 5.5),
            (0.04, 0.09, 4.2, 8.5),
            (0.065, 0.125, 5.0, 5.0),
            (0.055, 0.11, 5.0, 6.0),
            (0.045, 0.095, 4.6, 8.0),
            (0.07, 0.13, 5.0, 4.8),
        ];
        let tau = 2.0f32;
        let line = 500.0f32;
        let mut s: Vec<f32> = (0..10).map(|i| 350.0 - i as f32 * 25.0).collect();
        let mut v: Vec<f32> = types.iter().map(|t| t.2).collect();
        for _ in 0..400 {
            let mut ns = vec![0.0f32; 10];
            let mut nv = vec![0.0f32; 10];
            for i in 0..10 {
                let (a, b, vd, _) = types[i];
                let (gap, vl, bl) = if i == 0 {
                    (line - s[i], 0.0, b)
                } else {
                    (s[i - 1] - types[i - 1].3 - s[i], v[i - 1], types[i - 1].1)
                };
                let inp = FollowInput {
                    tick_s: tau,
                    v: v[i],
                    v_desired: vd,
                    accel: a,
                    braking: b,
                    gap,
                    v_lead: vl,
                    lead_braking: bl,
                };
                let v_law = law
                    .obstacle_speed(&inp)
                    .min(free_speed(v[i], vd, a, b, tau));
                let v_lo = (v[i] - b * tau).max(0.0);
                let v2 = v_law.clamp(v_lo, v[i] + a * tau);
                let v_safe = crate::follow::safe_speed(
                    gap,
                    vl,
                    bl,
                    v[i],
                    b,
                    tau,
                    if i > 0 { 1.0 } else { 0.0 },
                );
                assert!(v_safe >= v_lo - 1e-4, "platoon hard brake veh {i}");
                let v2 = v2.min(v_safe);
                ns[i] = s[i] + crate::follow::travel(v[i], v2, b, tau);
                nv[i] = v2;
            }
            s = ns;
            v = nv;
        }
        for i in 0..10 {
            assert!(v[i] < 1e-3, "platoon veh {i} still moving v={}", v[i]);
            let gap = if i == 0 {
                line - s[i]
            } else {
                s[i - 1] - types[i - 1].3 - s[i]
            };
            assert!(
                (gap - s0).abs() < 1e-3,
                "platoon veh {i} stopped at gap={gap}, want {s0}"
            );
        }
    }
}
