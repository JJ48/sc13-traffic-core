//! CONTRACT 22.14 (K17, 0.58, 0.59): the left across the road into a lot. Its numbers in one
//! table ([`CrossParams`]); the gap test's times and the far side's price as small functions.
//! The step owns the crossing's state (who stands at the point, who is on the curve); this
//! module only answers.

use crate::math;

/// The crossing's numbers.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CrossParams {
    /// 17.3's bound of a yield: a vehicle that has stood this long at the point drives on and
    /// plans again from the lot's own side, seconds.
    pub bound_s: f32,
    /// A vehicle of a crossed lane may reach the crossed zone no sooner than this after the
    /// crosser's rear has left it (the crosser's own start counted from rest), seconds.
    pub headway_s: f32,
    /// The crosser's start: this share of its type's acceleration (the following law's start
    /// is slower than the vehicle can; as `StepParams::release_start_accel_share`).
    pub start_accel_share: f32,
    /// The price's smoothing: a new sample's weight.
    pub sample_weight: f32,
    /// The price relaxes toward the free time with this time constant, seconds.
    pub relax_s: f32,
    /// Upstream of a crossed zone the gap test looks this far for approaching vehicles at
    /// most, metres.
    pub look_m: f32,
    /// K18: a turn back beyond the stop that nobody has made yet costs at least this,
    /// seconds (CONTRACT 19.10: never its free time of a few seconds).
    pub turn_unsampled_s: f32,
}

impl Default for CrossParams {
    fn default() -> Self {
        Self {
            bound_s: 300.0,
            headway_s: 1.0,
            start_accel_share: 0.6,
            sample_weight: 0.3,
            relax_s: 1800.0,
            look_m: 400.0,
            turn_unsampled_s: 60.0,
        }
    }
}

/// Seconds until a vehicle starting from rest has driven `d` metres at acceleration `a`, its
/// speed capped at `v_cap`, after one tick `tau` to react.
pub fn from_rest_s(d: f32, a: f32, v_cap: f32, tau: f32) -> f32 {
    let a = a.max(1e-4);
    let d = d.max(0.0);
    let v_cap = v_cap.max(0.1);
    let d_acc = v_cap * v_cap / (2.0 * a);
    tau + if d <= d_acc {
        (2.0 * d / a).sqrt()
    } else {
        v_cap / a + (d - d_acc) / v_cap
    }
}

/// The earliest second a vehicle `d` metres before a point, at speed `v`, reaches it,
/// accelerating at `a` up to `v_top` (it cannot be sooner).
pub fn earliest_s(d: f32, v: f32, a: f32, v_top: f32) -> f32 {
    let d = d.max(0.0);
    let a = a.max(1e-4);
    let v_top = v_top.max(v).max(0.1);
    let d_acc = (v_top * v_top - v * v) / (2.0 * a);
    if d <= d_acc {
        (-v + (v * v + 2.0 * a * d).sqrt()) / a
    } else {
        (v_top - v) / a + (d - d_acc) / v_top
    }
}

/// Seconds until a crosser at `s` on its crossing lane (front, metres) at speed `v` has left
/// the zone ending at `cross_out` on the crossing: its rear past it, or its hand-over to the
/// lot lane at `hand_over` (metres), whichever comes first; at its start's share of its
/// acceleration `accel`, up to the curve's `v_cap`. Never, while it stands at the hand-over
/// unable to go on.
#[allow(clippy::too_many_arguments)]
pub fn crosser_left_s(
    p: &CrossParams,
    s: f32,
    v: f32,
    len: f32,
    accel: f32,
    v_cap: f32,
    cross_out: f32,
    hand_over: f32,
) -> f32 {
    let rem = (cross_out + len).min(hand_over) - s;
    if rem <= 0.0 {
        return f32::INFINITY;
    }
    earliest_s(rem, v, p.start_accel_share * accel, v_cap.max(v))
}

/// The gap test for one approaching vehicle: it reaches the zone (`arrive_s`) no sooner than
/// `headway_s` after the crosser's rear has left it (`clear_s`).
pub fn arrives_after(p: &CrossParams, arrive_s: f32, clear_s: f32) -> bool {
    arrive_s >= clear_s + p.headway_s
}

/// The far side's price now: the free time plus the measured excess, relaxed toward the free
/// time over the seconds since the last sample.
pub fn price_s(p: &CrossParams, free_s: f32, measured_s: f32, since_s: f32) -> f32 {
    if !measured_s.is_finite() {
        return free_s;
    }
    let excess = (measured_s - free_s).max(0.0);
    free_s + excess * math::expf(-since_s.max(0.0) / p.relax_s.max(1.0))
}

/// The measured time after a new sample (the first sample is taken as it is).
pub fn sample_s(p: &CrossParams, measured_s: f32, sample: f32) -> f32 {
    if measured_s.is_finite() {
        measured_s + p.sample_weight * (sample - measured_s)
    } else {
        sample
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn from_rest_and_earliest_agree_from_rest() {
        let t = from_rest_s(8.0, 2.0, 100.0, 0.0);
        let e = earliest_s(8.0, 0.0, 2.0, 100.0);
        assert!((t - e).abs() < 1e-4, "{t} {e}");
        // Capped: 2 s to reach 4 m/s over 4 m, then 1 s for the next 4 m.
        assert!((from_rest_s(8.0, 2.0, 4.0, 0.0) - 3.0).abs() < 1e-4);
    }

    #[test]
    fn the_price_relaxes_toward_the_free_time() {
        let p = CrossParams::default();
        assert_eq!(price_s(&p, 5.0, f32::INFINITY, 0.0), 5.0);
        assert!((price_s(&p, 5.0, 65.0, 0.0) - 65.0).abs() < 1e-3);
        let half = price_s(&p, 5.0, 65.0, p.relax_s * core::f32::consts::LN_2);
        assert!((half - 35.0).abs() < 1e-2, "{half}");
    }
}
