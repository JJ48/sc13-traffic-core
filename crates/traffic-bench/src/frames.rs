//! The frame driver's schedules of simulated deltas.
//!
//! At the fastest speed setting a frame at 30 frames per second is about 8 simulated
//! seconds (`CONTRACT.md` 2.5), so the delta per frame is 240 s divided by the frame rate:
//! 12, 8, 4, 2.67 and 1.67 s at 20, 30, 60, 90 and 144 frames per second. A slow setting
//! gives about 1.3 s. Hitches give up to 12 s.

use crate::rng::Rng;

/// Simulated seconds per real second at the fastest setting (8 s per frame at 30 fps).
pub const FASTEST_SIM_PER_REAL: f64 = 240.0;
/// The largest delta seen after a hitch (`CONTRACT.md` 2.5 and 9.2).
pub const MAX_HITCH_S: f64 = 12.0;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Schedule {
    /// A constant delta per frame.
    Fixed(f64),
    /// The fastest setting at a frame rate.
    FastestAt { fps: f64 },
    /// The slow setting: about 1.3 s per frame.
    Slow,
    /// A base delta, with a hitch of up to `max` seconds on a fraction `p` of frames.
    Hitchy { base: f64, p: f64, max: f64 },
    /// A delta drawn uniformly in [lo, hi] each frame (a frame rate that wanders).
    Jitter { lo: f64, hi: f64 },
}

impl Schedule {
    /// The six named settings of the task: 20, 30, 60, 90, 144 fps at the fastest setting,
    /// and the slow setting.
    pub const STANDARD: [Schedule; 6] = [
        Schedule::FastestAt { fps: 20.0 },
        Schedule::FastestAt { fps: 30.0 },
        Schedule::FastestAt { fps: 60.0 },
        Schedule::FastestAt { fps: 90.0 },
        Schedule::FastestAt { fps: 144.0 },
        Schedule::Slow,
    ];

    pub fn name(&self) -> String {
        match *self {
            Schedule::Fixed(d) => format!("fixed {d:.2} s"),
            Schedule::FastestAt { fps } => format!(
                "fastest @{fps:.0} fps ({:.2} s)",
                FASTEST_SIM_PER_REAL / fps
            ),
            Schedule::Slow => "slow (1.30 s)".to_string(),
            Schedule::Hitchy { base, p, max } => {
                format!("{base:.2} s, hitches {:.0}% up to {max:.0} s", p * 100.0)
            }
            Schedule::Jitter { lo, hi } => format!("jitter {lo:.2}..{hi:.2} s"),
        }
    }
}

/// Produces the delta of each frame. Deterministic for a seed.
#[derive(Clone, Debug)]
pub struct FrameClock {
    schedule: Schedule,
    rng: Rng,
    /// Simulated time handed out so far, kept as an exact sum in nanoseconds so that two
    /// schedules can be stopped at the same simulated instant.
    elapsed_ns: u64,
}

impl FrameClock {
    pub fn new(schedule: Schedule, seed: u64) -> Self {
        FrameClock {
            schedule,
            rng: Rng::new(seed).fork(0xF4A3E),
            elapsed_ns: 0,
        }
    }

    pub fn elapsed_s(&self) -> f64 {
        self.elapsed_ns as f64 * 1e-9
    }

    /// The next frame's delta in seconds. Deltas are rounded to whole nanoseconds so that
    /// their sum is exact.
    pub fn next_delta(&mut self) -> f64 {
        let d = match self.schedule {
            Schedule::Fixed(d) => d,
            Schedule::FastestAt { fps } => FASTEST_SIM_PER_REAL / fps,
            Schedule::Slow => 1.3,
            Schedule::Hitchy { base, p, max } => {
                if self.rng.chance(p) {
                    self.rng.range_f64(base, max)
                } else {
                    base
                }
            }
            Schedule::Jitter { lo, hi } => self.rng.range_f64(lo, hi),
        };
        let ns = (d * 1e9).round() as u64;
        self.elapsed_ns += ns;
        ns as f64 * 1e-9
    }

    /// The next delta, cut so that the clock does not pass `until_s`. Returns `None` once
    /// `until_s` has been reached. Lets runs with different schedules end at the same
    /// simulated instant.
    pub fn next_delta_until(&mut self, until_s: f64) -> Option<f64> {
        let until_ns = (until_s * 1e9).round() as u64;
        if self.elapsed_ns >= until_ns {
            return None;
        }
        let before = self.elapsed_ns;
        self.next_delta();
        if self.elapsed_ns > until_ns {
            self.elapsed_ns = until_ns;
        }
        Some((self.elapsed_ns - before) as f64 * 1e-9)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fastest_deltas() {
        let want = [12.0, 8.0, 4.0, 2.6667, 1.6667];
        for (s, w) in Schedule::STANDARD.iter().zip(want) {
            let d = FrameClock::new(*s, 0).next_delta();
            assert!((d - w).abs() < 1e-3, "{} gave {d}", s.name());
        }
        assert!((FrameClock::new(Schedule::Slow, 0).next_delta() - 1.3).abs() < 1e-9);
    }

    #[test]
    fn hitches_are_bounded_and_seeded() {
        let s = Schedule::Hitchy {
            base: 1.6667,
            p: 0.1,
            max: MAX_HITCH_S,
        };
        let mut a = FrameClock::new(s, 5);
        let mut b = FrameClock::new(s, 5);
        let mut hitches = 0;
        for _ in 0..1000 {
            let d = a.next_delta();
            assert_eq!(d, b.next_delta());
            assert!(d <= MAX_HITCH_S + 1e-9);
            hitches += (d > 1.7) as u32;
        }
        assert!(hitches > 50 && hitches < 150, "{hitches}");
    }

    #[test]
    fn until_stops_exactly() {
        let mut c = FrameClock::new(Schedule::FastestAt { fps: 144.0 }, 0);
        let mut sum = 0.0;
        while let Some(d) = c.next_delta_until(100.0) {
            sum += d;
        }
        assert!((sum - 100.0).abs() < 1e-6);
        assert!((c.elapsed_s() - 100.0).abs() < 1e-12);
    }
}
