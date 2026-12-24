//! Percentiles and per-frame timers. Performance is reported as p50, p95 and p99 (nearest
//! rank), never as a mean alone.

use std::time::Instant;

/// Nearest-rank percentile of an already sorted slice; `q` in [0, 100].
pub fn percentile_sorted<T: Copy>(sorted: &[T], q: f64) -> Option<T> {
    if sorted.is_empty() {
        return None;
    }
    let n = sorted.len();
    let rank = ((q / 100.0) * n as f64).ceil() as usize;
    Some(sorted[rank.clamp(1, n) - 1])
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Pcts {
    pub n: usize,
    pub p50: f64,
    pub p95: f64,
    pub p99: f64,
    pub max: f64,
}

/// p50, p95, p99 and max of a sample set (sorted in place).
pub fn pcts(samples: &mut [f64]) -> Pcts {
    samples.sort_by(|a, b| a.total_cmp(b));
    let p = |q| percentile_sorted(samples, q).unwrap_or(0.0);
    Pcts {
        n: samples.len(),
        p50: p(50.0),
        p95: p(95.0),
        p99: p(99.0),
        max: samples.last().copied().unwrap_or(0.0),
    }
}

/// Phases of one frame that a step may report. The null step and the core can time any
/// subset; unused phases stay at zero.
pub const MAX_PHASES: usize = 8;

/// Records the wall time of each frame, and optionally a breakdown by phase, into buffers
/// reserved before the run, so that recording does not allocate.
pub struct FrameTimer {
    frame_us: Vec<f64>,
    phase_us: [Vec<f64>; MAX_PHASES],
    phase_names: [&'static str; MAX_PHASES],
    phase_count: usize,
    started: Option<Instant>,
    phase_started: Option<(usize, Instant)>,
    current_phase: [f64; MAX_PHASES],
}

impl FrameTimer {
    pub fn with_capacity(frames: usize) -> Self {
        FrameTimer {
            frame_us: Vec::with_capacity(frames),
            phase_us: std::array::from_fn(|_| Vec::with_capacity(frames)),
            phase_names: [""; MAX_PHASES],
            phase_count: 0,
            started: None,
            phase_started: None,
            current_phase: [0.0; MAX_PHASES],
        }
    }

    /// Declare the phase names, in order. Up to [`MAX_PHASES`].
    pub fn set_phases(&mut self, names: &[&'static str]) {
        assert!(names.len() <= MAX_PHASES);
        self.phase_count = names.len();
        self.phase_names[..names.len()].copy_from_slice(names);
    }

    pub fn begin_frame(&mut self) {
        self.current_phase = [0.0; MAX_PHASES];
        self.started = Some(Instant::now());
    }

    /// Hook for a phase breakdown: call around a phase, inside a frame.
    pub fn begin_phase(&mut self, phase: usize) {
        self.phase_started = Some((phase, Instant::now()));
    }

    pub fn end_phase(&mut self) {
        if let Some((p, t)) = self.phase_started.take() {
            self.current_phase[p] += t.elapsed().as_secs_f64() * 1e6;
        }
    }

    /// Add a phase time measured elsewhere (for example by the step itself), in µs.
    pub fn add_phase_us(&mut self, phase: usize, us: f64) {
        self.current_phase[phase] += us;
    }

    pub fn end_frame(&mut self) {
        if let Some(t) = self.started.take() {
            // Pushing never reallocates while within the reserved capacity; beyond it the
            // sample is dropped rather than growing the buffer during a measured run.
            if self.frame_us.len() < self.frame_us.capacity() {
                self.frame_us.push(t.elapsed().as_secs_f64() * 1e6);
                for p in 0..self.phase_count {
                    self.phase_us[p].push(self.current_phase[p]);
                }
            }
        }
    }

    pub fn frames(&self) -> usize {
        self.frame_us.len()
    }

    /// The frame-time percentiles, in µs.
    pub fn frame_pcts(&self) -> Pcts {
        pcts(&mut self.frame_us.clone())
    }

    /// Per declared phase: name and percentiles, in µs.
    pub fn phase_pcts(&self) -> Vec<(&'static str, Pcts)> {
        (0..self.phase_count)
            .map(|p| (self.phase_names[p], pcts(&mut self.phase_us[p].clone())))
            .collect()
    }

    pub fn clear(&mut self) {
        self.frame_us.clear();
        for v in &mut self.phase_us {
            v.clear();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nearest_rank() {
        let v: Vec<f64> = (1..=100).map(|x| x as f64).collect();
        assert_eq!(percentile_sorted(&v, 50.0), Some(50.0));
        assert_eq!(percentile_sorted(&v, 95.0), Some(95.0));
        assert_eq!(percentile_sorted(&v, 99.0), Some(99.0));
        assert_eq!(percentile_sorted(&v, 100.0), Some(100.0));
        assert_eq!(percentile_sorted(&v, 0.0), Some(1.0));
        let one = [7.0];
        assert_eq!(percentile_sorted(&one, 99.0), Some(7.0));
        let empty: [f64; 0] = [];
        assert_eq!(percentile_sorted(&empty, 50.0), None);
    }

    #[test]
    fn timer_records_frames_and_phases() {
        let mut t = FrameTimer::with_capacity(4);
        t.set_phases(&["a", "b"]);
        for _ in 0..6 {
            t.begin_frame();
            t.begin_phase(0);
            t.end_phase();
            t.add_phase_us(1, 5.0);
            t.end_frame();
        }
        assert_eq!(
            t.frames(),
            4,
            "samples beyond the reserved capacity are dropped"
        );
        let ph = t.phase_pcts();
        assert_eq!(ph[1].0, "b");
        assert_eq!(ph[1].1.p50, 5.0);
    }
}
