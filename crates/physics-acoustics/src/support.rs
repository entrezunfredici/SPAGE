//! Étouffement des vibrations d'un corps par ce qui le touche.

use engine_core::DVec3;

use crate::{Elastic, Modes};

/// Contact qui dure entre un corps et son voisin.
#[derive(Debug, Clone, Copy)]
pub struct Support {
    /// Point de contact, dans le repère du corps.
    pub point: DVec3,
    /// Direction de la force, unitaire.
    pub normal: DVec3,
    /// Force d'appui, en N.
    pub load: f64,
    /// Rayon réduit du contact, en m.
    pub radius: f64,
    /// Matière du voisin.
    pub other: Elastic,
    /// Facteur de perte du contact lui-même : frottement et aspérités écrasées.
    pub loss: f64,
}

/// `β(ν)` pour `ν` de 0 à 0,5 par pas de 0,1 : un massif infini poussé en un point
/// absorbe la puissance `½ |F|² ω² β / (ρ c_t³)`. Intégrale de Lamb, refaite par un test.
const RADIATED: [f64; 6] = [0.2140, 0.1856, 0.1599, 0.1372, 0.1182, 0.1044];

impl Elastic {
    /// Mobilité (vitesse par unité de force, en m/s/N) d'un massif infini, à cette
    /// pulsation : la part qui emporte de l'énergie.
    pub fn mobility(&self, pulsation: f64) -> f64 {
        let place = 10.0 * self.poisson_ratio().clamp(0.0, 0.499);
        let rank = place as usize;
        let part = place - rank as f64;
        let radiated = RADIATED[rank] * (1.0 - part) + RADIATED[rank + 1] * part;
        pulsation * pulsation * radiated / (self.density() * self.shear_speed().powi(3))
    }
}

impl Modes {
    /// Le même corps, posé : chaque appui, un ressort de Hertz sur un massif infini,
    /// lui prend de l'énergie. Ses fréquences sont supposées inchangées.
    pub fn resting_on(&self, supports: &[Support]) -> Self {
        let mut out = self.clone();
        for support in supports {
            if !(support.load > 0.0 && support.radius > 0.0) {
                continue;
            }
            let modulus =
                1.0 / (1.0 / self.material().plane_modulus() + 1.0 / support.other.plane_modulus());
            // Raideur dF/dδ du contact de Hertz sous cette charge.
            let stiffness = (6.0 * modulus * modulus * support.radius * support.load).cbrt();
            let shapes = self.displacements(support.point);
            for (mode, shape) in out.modes.iter_mut().zip(shapes) {
                let w = mode.pulsation;
                let mobility = support.other.mobility(w);
                // Souplesse qui dissipe : le massif, puis le contact ; en série avec le
                // ressort. `force` : carré de la force pour un déplacement unité.
                let lossy = mobility / w + support.loss / stiffness;
                let force = 1.0 / (stiffness.powi(-2) + lossy * lossy);
                let lost = 0.5 * force * lossy * w * shape.dot(support.normal).powi(2);
                // Énergie ½ ω² pour une amplitude 1.
                mode.decay = (mode.decay + lost / (w * w)).min(0.5 * w);
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use super::RADIATED;

    /// `β`, et la part de l'onde de surface, par l'intégrale de Lamb (`p = k / k_t`).
    fn lamb(poisson: f64) -> (f64, f64) {
        let g2 = (1.0 - 2.0 * poisson) / (2.0 * (1.0 - poisson));
        // Pour p < g : tout est réel ; pour g < p < 1, `√(p² − g²)` seul l'est.
        let slow = |p: f64| {
            let (a, b) = ((g2 - p * p).max(0.0).sqrt(), (1.0 - p * p).sqrt());
            p * a / ((2.0 * p * p - 1.0).powi(2) + 4.0 * p * p * a * b)
        };
        let fast = |p: f64| {
            let (a, b) = ((p * p - g2).max(0.0).sqrt(), (1.0 - p * p).sqrt());
            let (re, im) = ((2.0 * p * p - 1.0).powi(2), 4.0 * p * p * a * b);
            p * a * im / (re * re + im * im)
        };
        // Points resserrés aux bouts, où la racine a une pente infinie.
        let sum = |f: &dyn Fn(f64) -> f64, a: f64, b: f64| -> f64 {
            let n = 4000;
            (0..n)
                .map(|i| {
                    let t = PI * (f64::from(i) + 0.5) / f64::from(n);
                    f(0.5 * (a + b) - 0.5 * (b - a) * t.cos()) * t.sin()
                })
                .sum::<f64>()
                * 0.5
                * (b - a)
                * PI
                / f64::from(n)
        };
        let g = g2.sqrt();
        let inside = sum(&slow, 0.0, g) + sum(&fast, g, 1.0);
        let rayleigh = |p: f64| {
            (2.0 * p * p - 1.0).powi(2) - 4.0 * p * p * (p * p - g2).sqrt() * (p * p - 1.0).sqrt()
        };
        let (mut low, mut high) = (1.0 + 1e-9, 2.0);
        for _ in 0..80 {
            let middle = 0.5 * (low + high);
            if rayleigh(low) * rayleigh(middle) <= 0.0 {
                high = middle;
            } else {
                low = middle;
            }
        }
        let slope = (rayleigh(low + 1e-6) - rayleigh(low - 1e-6)) / 2e-6;
        let surface = PI * low * (low * low - g2).sqrt() / slope.abs();
        let total = inside + surface;
        (total / (2.0 * PI), surface / total)
    }

    #[test]
    fn the_table_is_the_integral_of_lamb() {
        for (i, expected) in RADIATED.into_iter().enumerate() {
            let poisson = (0.1 * i as f64).min(0.4999);
            let (found, _) = lamb(poisson);
            assert!((found - expected).abs() < 2e-4, "{poisson} : {found}");
        }
        // Une charge verticale donne deux tiers de son énergie à l'onde de surface.
        let (_, surface) = lamb(0.25);
        assert!((surface - 0.67).abs() < 0.01, "{surface}");
    }
}
