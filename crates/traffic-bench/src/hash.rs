//! Hashes of visible state, and the comparison of two runs.
//!
//! A run records one 64-bit digest of the whole visible state per tick boundary
//! ([`TickTrace`]). Two traces are compared tick by tick; at the first tick that differs the
//! bench asks both runs for a per-vehicle digest ([`VehicleDigests`]) and names the first
//! vehicle that differs.

/// A streaming hasher over 64-bit words. Floats are hashed by their bits, so two states are
/// equal only when bit-identical (which is what `CONTRACT.md` 8.1 asks of a tick boundary).
#[derive(Clone, Copy, Debug)]
pub struct StateHasher {
    h: u64,
    n: u64,
}

impl Default for StateHasher {
    fn default() -> Self {
        Self::new()
    }
}

impl StateHasher {
    pub fn new() -> Self {
        StateHasher {
            h: 0x243F_6A88_85A3_08D3,
            n: 0,
        }
    }

    #[inline]
    pub fn u64(&mut self, x: u64) {
        self.n += 1;
        self.h =
            crate::rng::mix64(self.h ^ x.wrapping_mul(0x9E37_79B9_7F4A_7C15)).wrapping_add(self.n);
    }

    #[inline]
    pub fn u32(&mut self, x: u32) {
        self.u64(x as u64)
    }

    #[inline]
    pub fn i32(&mut self, x: i32) {
        self.u64(x as u32 as u64)
    }

    #[inline]
    pub fn f32(&mut self, x: f32) {
        self.u64(x.to_bits() as u64)
    }

    #[inline]
    pub fn f64(&mut self, x: f64) {
        self.u64(x.to_bits())
    }

    #[inline]
    pub fn bool(&mut self, x: bool) {
        self.u64(x as u64)
    }

    pub fn finish(&self) -> u64 {
        crate::rng::mix64(self.h ^ self.n)
    }
}

/// The parts of a state digest, so that a difference can be named.
pub const PARTS: usize = 5;
pub const PART_NAMES: [&str; PARTS] = ["vehicles", "lists", "signals", "book", "events"];

/// One digest per tick boundary of a run.
#[derive(Clone, Debug, Default)]
pub struct TickTrace {
    /// (tick index, digest), in tick order.
    pub ticks: Vec<(u64, u64)>,
    /// The digest's parts, parallel to `ticks` (empty when only totals were recorded).
    pub parts: Vec<[u64; PARTS]>,
}

impl TickTrace {
    pub fn with_capacity(n: usize) -> Self {
        TickTrace {
            ticks: Vec::with_capacity(n),
            parts: Vec::with_capacity(n),
        }
    }

    pub fn push(&mut self, tick: u64, digest: u64) {
        self.ticks.push((tick, digest));
    }

    pub fn push_parts(&mut self, tick: u64, parts: [u64; PARTS]) {
        let mut h = StateHasher::new();
        for p in parts {
            h.u64(p);
        }
        self.ticks.push((tick, h.finish()));
        self.parts.push(parts);
    }

    /// The parts at a tick, if recorded.
    pub fn parts_at(&self, tick: u64) -> Option<[u64; PARTS]> {
        let i = self.ticks.binary_search_by_key(&tick, |t| t.0).ok()?;
        self.parts.get(i).copied()
    }

    pub fn len(&self) -> usize {
        self.ticks.len()
    }

    pub fn is_empty(&self) -> bool {
        self.ticks.is_empty()
    }

    /// A digest of the whole trace.
    pub fn digest(&self) -> u64 {
        let mut h = StateHasher::new();
        for &(t, d) in &self.ticks {
            h.u64(t);
            h.u64(d);
        }
        h.finish()
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TraceDiff {
    /// Both traces have the same ticks and the same digests.
    Same { ticks: usize },
    /// The first tick whose digest differs.
    DiffersAt { tick: u64 },
    /// The traces cover different ticks: the first index where the tick numbers differ, or
    /// where one trace ends while the other goes on.
    Misaligned {
        index: usize,
        a: Option<u64>,
        b: Option<u64>,
    },
}

impl TraceDiff {
    pub fn is_same(&self) -> bool {
        matches!(self, TraceDiff::Same { .. })
    }
}

pub fn compare_traces(a: &TickTrace, b: &TickTrace) -> TraceDiff {
    let n = a.ticks.len().max(b.ticks.len());
    for i in 0..n {
        match (a.ticks.get(i), b.ticks.get(i)) {
            (Some(&(ta, da)), Some(&(tb, db))) => {
                if ta != tb {
                    return TraceDiff::Misaligned {
                        index: i,
                        a: Some(ta),
                        b: Some(tb),
                    };
                }
                if da != db {
                    return TraceDiff::DiffersAt { tick: ta };
                }
            }
            (x, y) => {
                return TraceDiff::Misaligned {
                    index: i,
                    a: x.map(|t| t.0),
                    b: y.map(|t| t.0),
                }
            }
        }
    }
    TraceDiff::Same { ticks: n }
}

/// The result of comparing two runs observed at different tick boundaries (different
/// frame schedules): only ticks both runs observed are compared.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CommonDiff {
    /// Ticks both runs observed.
    pub common: usize,
    /// The first common tick whose digest differs.
    pub first_diff: Option<u64>,
    /// The last tick each run observed.
    pub last: (Option<u64>, Option<u64>),
}

impl CommonDiff {
    pub fn is_same(&self) -> bool {
        self.first_diff.is_none() && self.common > 0 && self.last.0 == self.last.1
    }
}

pub fn compare_common(a: &TickTrace, b: &TickTrace) -> CommonDiff {
    let (mut i, mut j, mut common) = (0, 0, 0);
    let mut first_diff = None;
    while i < a.ticks.len() && j < b.ticks.len() {
        let ((ta, da), (tb, db)) = (a.ticks[i], b.ticks[j]);
        if ta < tb {
            i += 1;
        } else if tb < ta {
            j += 1;
        } else {
            common += 1;
            if da != db && first_diff.is_none() {
                first_diff = Some(ta);
            }
            i += 1;
            j += 1;
        }
    }
    CommonDiff {
        common,
        first_diff,
        last: (a.ticks.last().map(|t| t.0), b.ticks.last().map(|t| t.0)),
    }
}

/// The names of the parts that differ between two traces at a tick.
pub fn differing_parts(a: &TickTrace, b: &TickTrace, tick: u64) -> Vec<&'static str> {
    match (a.parts_at(tick), b.parts_at(tick)) {
        (Some(pa), Some(pb)) => (0..PARTS)
            .filter(|&k| pa[k] != pb[k])
            .map(|k| PART_NAMES[k])
            .collect(),
        _ => Vec::new(),
    }
}

/// Per-vehicle digests at one tick: (vehicle id, digest), sorted by id.
#[derive(Clone, Debug, Default)]
pub struct VehicleDigests(pub Vec<(u32, u64)>);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VehicleDiff {
    Same,
    /// The first vehicle id (in id order) whose digest differs.
    Differs {
        vehicle: u32,
    },
    /// A vehicle present in one run only.
    OnlyIn {
        vehicle: u32,
        run: char,
    },
}

pub fn compare_vehicles(a: &VehicleDigests, b: &VehicleDigests) -> VehicleDiff {
    let (mut i, mut j) = (0, 0);
    let (va, vb) = (&a.0, &b.0);
    while i < va.len() || j < vb.len() {
        match (va.get(i), vb.get(j)) {
            (Some(&(ia, da)), Some(&(ib, db))) => {
                if ia == ib {
                    if da != db {
                        return VehicleDiff::Differs { vehicle: ia };
                    }
                    i += 1;
                    j += 1;
                } else if ia < ib {
                    return VehicleDiff::OnlyIn {
                        vehicle: ia,
                        run: 'a',
                    };
                } else {
                    return VehicleDiff::OnlyIn {
                        vehicle: ib,
                        run: 'b',
                    };
                }
            }
            (Some(&(ia, _)), None) => {
                return VehicleDiff::OnlyIn {
                    vehicle: ia,
                    run: 'a',
                }
            }
            (None, Some(&(ib, _))) => {
                return VehicleDiff::OnlyIn {
                    vehicle: ib,
                    run: 'b',
                }
            }
            (None, None) => unreachable!(),
        }
    }
    VehicleDiff::Same
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hasher_sees_order_and_bits() {
        let mut a = StateHasher::new();
        a.u32(1);
        a.u32(2);
        let mut b = StateHasher::new();
        b.u32(2);
        b.u32(1);
        assert_ne!(a.finish(), b.finish());
        let mut c = StateHasher::new();
        c.f32(0.0);
        let mut d = StateHasher::new();
        d.f32(-0.0);
        assert_ne!(c.finish(), d.finish(), "bit-identical means -0.0 != 0.0");
    }

    #[test]
    fn traces() {
        let mut a = TickTrace::default();
        let mut b = TickTrace::default();
        for t in 0..10 {
            a.push(t, t * 3);
            b.push(t, if t == 6 { 0 } else { t * 3 });
        }
        assert_eq!(compare_traces(&a, &b), TraceDiff::DiffersAt { tick: 6 });
        assert!(compare_traces(&a, &a).is_same());
        b.ticks.truncate(4);
        assert_eq!(
            compare_traces(&a, &b),
            TraceDiff::Misaligned {
                index: 4,
                a: Some(4),
                b: None
            }
        );
    }

    #[test]
    fn vehicles() {
        let a = VehicleDigests(vec![(1, 10), (2, 20), (5, 50)]);
        let b = VehicleDigests(vec![(1, 10), (2, 21), (5, 50)]);
        assert_eq!(
            compare_vehicles(&a, &b),
            VehicleDiff::Differs { vehicle: 2 }
        );
        let c = VehicleDigests(vec![(1, 10), (5, 50)]);
        assert_eq!(
            compare_vehicles(&a, &c),
            VehicleDiff::OnlyIn {
                vehicle: 2,
                run: 'a'
            }
        );
        assert_eq!(compare_vehicles(&a, &a), VehicleDiff::Same);
    }
}
