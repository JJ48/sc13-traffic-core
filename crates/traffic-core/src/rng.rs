//! Random numbers hashed from seed, vehicle and tick (CONTRACT.md 8.1): no generator state,
//! so a number does not depend on the order or the thread that asks for it.

#[inline]
fn mix(mut z: u64) -> u64 {
    z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    z ^ (z >> 31)
}

/// A 64-bit hash of `(seed, vehicle, tick, purpose)`.
#[inline]
pub fn hash(seed: u64, vehicle: u64, tick: u64, purpose: u64) -> u64 {
    let mut h = mix(seed ^ 0x9e37_79b9_7f4a_7c15);
    h = mix(h ^ vehicle.wrapping_mul(0x9e37_79b9_7f4a_7c15));
    h = mix(h ^ tick.wrapping_mul(0xc2b2_ae3d_27d4_eb4f));
    mix(h ^ purpose.wrapping_mul(0x1656_67b1_9e37_79f9))
}

/// A number in `[0, 1)` from the hash.
#[inline]
pub fn unit(seed: u64, vehicle: u64, tick: u64, purpose: u64) -> f32 {
    (hash(seed, vehicle, tick, purpose) >> 40) as f32 / (1u64 << 24) as f32
}

/// Purposes (so two uses of one vehicle and tick draw different numbers).
pub mod purpose {
    pub const SPEED_FACTOR: u64 = 1;
    /// The trip's own numbers of the turn choice (fixed for the trip).
    pub const TURN: u64 = 2;
}

#[cfg(test)]
mod tests {
    #[test]
    fn unit_in_range_and_stable() {
        for i in 0..1000 {
            let u = super::unit(7, i, 3, 1);
            assert!((0.0..1.0).contains(&u));
            assert_eq!(u, super::unit(7, i, 3, 1));
        }
        assert_ne!(super::hash(7, 1, 3, 1), super::hash(7, 1, 3, 2));
    }
}
