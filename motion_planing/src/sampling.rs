//! Reproducible, dependency-free sampling. This is not a cryptographic RNG.

use crate::geometry::{Bounds2, Point2};

/// SplitMix64 with explicit wrapping arithmetic. Every u64 seed, including zero,
/// is valid. No wall clock, platform RNG, global state, or implicit reseeding.
#[derive(Clone, Debug)]
pub struct Sampler {
    state: u64,
}

impl Sampler {
    pub fn new(seed: u64) -> Self {
        Self { state: seed }
    }

    pub fn next_u64(&mut self) -> u64 {
        self.state = self.state.wrapping_add(0x9e3779b97f4a7c15);
        let mut value = self.state;
        value = (value ^ (value >> 30)).wrapping_mul(0xbf58476d1ce4e5b9);
        value = (value ^ (value >> 27)).wrapping_mul(0x94d049bb133111eb);
        value ^ (value >> 31)
    }

    /// Exactly 53 random bits scaled to [0, 1); never returns 1.
    pub fn unit(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / 9_007_199_254_740_992.0
    }

    /// One bounded attempt, always two RNG draws. Does not reject obstacles or
    /// loop until a free state appears; the caller decides how to handle a sample.
    pub fn sample(&mut self, bounds: Bounds2) -> Point2 {
        let min = bounds.min();
        let max = bounds.max();
        let x = (max.x() - min.x()).mul_add(self.unit(), min.x());
        let z = (max.z() - min.z()).mul_add(self.unit(), min.z());
        // Finite diagonal validation makes the spans finite; unit() is in [0, 1).
        Point2::new(x, z).expect("validated bounds and unit samples produce finite points")
    }
}
