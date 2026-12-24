//! The float functions whose last bits a platform's math library chooses (CONTRACT 18.23).
//!
//! The core calls them only through this module, which compiles one pure-Rust
//! implementation (the `libm` crate, pinned) into the core. So the 64-bit and the 32-bit
//! build, on any C library, give the same bits. `clippy.toml` forbids the platform's
//! versions (`f32::atan2` and its kin) everywhere in the crate.

/// The angle of the vector `(x, y)`, in radians in `[-pi, pi]`.
#[inline]
pub(crate) fn atan2(y: f32, x: f32) -> f32 {
    libm::atan2f(y, x)
}

/// `e` to the power `x` (libm: the same bits on every platform).
#[inline]
pub(crate) fn expf(x: f32) -> f32 {
    libm::expf(x)
}

/// `(sin a, cos a)`.
#[inline]
pub(crate) fn sin_cos(a: f32) -> (f32, f32) {
    libm::sincosf(a)
}

/// `x` to the power `y`. A whole exponent from 1 to 8 (the following law's `delta` is 4) is
/// computed by squaring, with the four operations only: within 1.9 ulp of the exact value for
/// `x^4`, against 0.8 for `libm::powf`, and ten times faster (2.3 against 24.3 ns a call; both
/// measured by the ignored tests below).
/// Any other exponent goes to `libm::powf`.
#[inline]
pub(crate) fn powf(x: f32, y: f32) -> f32 {
    if (1.0..=8.0).contains(&y) && y == (y as u32) as f32 {
        let mut n = y as u32;
        let (mut base, mut acc) = (x, 1.0f32);
        loop {
            if n & 1 == 1 {
                acc *= base;
            }
            n >>= 1;
            if n == 0 {
                return acc;
            }
            base *= base;
        }
    }
    libm::powf(x, y)
}

/// One unit in the last place of `x`: the step from `|x|` to the next larger `f32` (exact, by
/// its bits; no library call). CONTRACT 23.35 (b): a move shorter than this cannot be told
/// from none.
#[inline]
pub(crate) fn ulp(x: f32) -> f32 {
    let a = x.abs();
    if a.is_finite() {
        f32::from_bits(a.to_bits() + 1) - a
    } else {
        f32::INFINITY
    }
}

#[cfg(test)]
#[allow(clippy::disallowed_methods)]
mod tests {
    /// How far a value is from `r` (the f64 result rounded to f32), in units in the last
    /// place of `r`.
    fn ulps(v: f32, r: f64) -> f64 {
        let rf = r as f32;
        let ulp = (f32::from_bits(rf.abs().to_bits() + 1) - rf.abs()) as f64;
        ((v as f64) - r).abs() / ulp
    }

    /// Measures (does not assert): over a grid of the inputs the core gives each function,
    /// how often this module and the platform's library differ, and each one's largest
    /// error against the f64 function. `cargo test --release -p traffic-core math -- --ignored
    /// --nocapture`.
    #[test]
    #[ignore]
    fn compare_with_the_platform() {
        let mut rng = 0x9e37_79b9_7f4a_7c15u64;
        let mut next = || {
            rng ^= rng << 13;
            rng ^= rng >> 7;
            rng ^= rng << 17;
            (rng >> 40) as f32 / (1u64 << 24) as f32
        };
        type Case<'a> = (&'a str, f32, f32, f32, f64);
        let report = |name: &str, cases: &mut dyn FnMut() -> Case<'static>| {
            let (mut diff, mut ours, mut theirs) = (0u32, 0f64, 0f64);
            let n = 1_000_000;
            for _ in 0..n {
                let (_, _, a, b, r) = cases();
                diff += (a.to_bits() != b.to_bits()) as u32;
                ours = ours.max(ulps(a, r));
                theirs = theirs.max(ulps(b, r));
            }
            println!(
                "{name}: differ in {diff} of {n}; largest error, ulp: crate::math {ours:.3}, platform {theirs:.3}"
            );
        };
        report("powf(x in [0, 1.2], 4)", &mut || {
            let x = next() * 1.2;
            (
                "",
                x,
                super::powf(x, 4.0),
                x.powf(4.0),
                (x as f64).powf(4.0),
            )
        });
        report("powf(x in [0, 1.2], 4), libm::powf", &mut || {
            let x = next() * 1.2;
            ("", x, libm::powf(x, 4.0), x.powf(4.0), (x as f64).powf(4.0))
        });
        report("powf(x in [0, 1.2], 2.5)", &mut || {
            let x = next() * 1.2;
            (
                "",
                x,
                super::powf(x, 2.5),
                x.powf(2.5),
                (x as f64).powf(2.5),
            )
        });
        report("atan2(y, x), y and x in [-200, 200]", &mut || {
            let (y, x) = (next() * 400.0 - 200.0, next() * 400.0 - 200.0);
            (
                "",
                y,
                super::atan2(y, x),
                y.atan2(x),
                (y as f64).atan2(x as f64),
            )
        });
        report("sin(a), a in [-pi, pi]", &mut || {
            let a = (next() * 2.0 - 1.0) * std::f32::consts::PI;
            ("", a, super::sin_cos(a).0, a.sin(), (a as f64).sin())
        });
        report("cos(a), a in [-pi, pi]", &mut || {
            let a = (next() * 2.0 - 1.0) * std::f32::consts::PI;
            ("", a, super::sin_cos(a).1, a.cos(), (a as f64).cos())
        });
    }

    /// Measures (does not assert) the cost of one call, ns, p50 / p95 / p99 over batches of
    /// 100,000 calls on the following law's inputs.
    #[test]
    #[ignore]
    fn cost_against_the_platform() {
        use std::hint::black_box;
        use std::time::Instant;
        let xs: Vec<f32> = (0..100_000).map(|i| (i as f32 / 100_000.0) * 1.2).collect();
        let time = |f: &dyn Fn(f32) -> f32| {
            let mut ns: Vec<f64> = (0..200)
                .map(|_| {
                    let t = Instant::now();
                    let mut acc = 0.0;
                    for &x in &xs {
                        acc += f(black_box(x));
                    }
                    black_box(acc);
                    t.elapsed().as_nanos() as f64 / xs.len() as f64
                })
                .collect();
            ns.sort_by(|a, b| a.partial_cmp(b).unwrap());
            (ns[100], ns[190], ns[198])
        };
        let ours = time(&|x| super::powf(x, 4.0));
        let theirs = time(&|x| x.powf(4.0));
        let libm = time(&|x| libm::powf(x, 4.0));
        println!("powf, ns a call, libm::powf {libm:.1?}");
        println!("powf, ns a call, p50 / p95 / p99: crate::math {ours:.1?}, platform {theirs:.1?}");
        let ours = time(&|x| super::atan2(x, 1.0 - x));
        let theirs = time(&|x| x.atan2(1.0 - x));
        println!(
            "atan2, ns a call, p50 / p95 / p99: crate::math {ours:.1?}, platform {theirs:.1?}"
        );
    }
}
