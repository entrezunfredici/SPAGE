//! Tirages reproductibles : une suite indépendante par paquet de lumière, donc un
//! résultat qui ne dépend pas du nombre de fils.

use std::f64::consts::TAU;

use engine_core::DVec3;

/// Générateur SplitMix64.
pub(crate) struct Random(u64);

fn mix(mut z: u64) -> u64 {
    z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    z ^ (z >> 31)
}

impl Random {
    pub(crate) fn new(seed: u64, stream: u64) -> Self {
        Self(mix(mix(seed).wrapping_add(stream)))
    }

    /// Nombre uniforme dans `]0, 1[`.
    pub(crate) fn uniform(&mut self) -> f64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        ((mix(self.0) >> 11) as f64 + 0.5) * 2f64.powi(-53)
    }

    /// Direction uniforme sur la sphère.
    pub(crate) fn direction(&mut self) -> DVec3 {
        let z = 2.0 * self.uniform() - 1.0;
        let (sin, cos) = (TAU * self.uniform()).sin_cos();
        let r = (1.0 - z * z).sqrt();
        DVec3::new(r * cos, r * sin, z)
    }

    /// Direction selon la loi de Lambert (densité `cos θ / π`) autour de `normal`.
    pub(crate) fn lambert(&mut self, normal: DVec3) -> DVec3 {
        (normal + self.direction())
            .try_normalize()
            .unwrap_or(normal)
    }
}
