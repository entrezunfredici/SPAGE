//! Problème à deux corps, solution exacte. `mu = G (m₁ + m₂)` en m³/s².

use std::f64::consts::TAU;

/// Vitesse relative d'une orbite circulaire à la distance `r`.
pub fn circular_speed(mu: f64, r: f64) -> f64 {
    (mu / r).sqrt()
}

/// Vitesse relative à partir de laquelle les corps ne reviennent pas.
pub fn escape_speed(mu: f64, r: f64) -> f64 {
    (2.0 * mu / r).sqrt()
}

/// Période d'une ellipse de demi-grand axe `a` (troisième loi de Kepler).
pub fn period(mu: f64, a: f64) -> f64 {
    TAU * (a * a * a / mu).sqrt()
}

/// Ellipse de Kepler, parcourue depuis le point le plus proche.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Orbit {
    /// Paramètre gravitationnel total, m³/s².
    pub mu: f64,
    /// Demi-grand axe, m.
    pub semi_major: f64,
    /// Excentricité, dans `[0, 1[`.
    pub eccentricity: f64,
}

impl Orbit {
    /// Position et vitesse relatives à l'instant `t`, dans le plan de l'orbite,
    /// l'axe `x` vers le point le plus proche. L'anomalie excentrique `E` vient
    /// de l'équation de Kepler `E − e sin E = 2π t / T`, résolue par Newton.
    pub fn at(&self, t: f64) -> ([f64; 2], [f64; 2]) {
        let (a, e) = (self.semi_major, self.eccentricity);
        let rate = TAU / period(self.mu, a);
        let mean = (rate * t).rem_euclid(TAU);
        // Départ à π pour les ellipses très allongées : Newton y converge toujours.
        let mut anomaly = if e < 0.8 { mean } else { std::f64::consts::PI };
        for _ in 0..50 {
            let step = (anomaly - e * anomaly.sin() - mean) / (1.0 - e * anomaly.cos());
            anomaly -= step;
            if step.abs() < 1e-14 {
                break;
            }
        }
        let (sin, cos) = anomaly.sin_cos();
        let flat = (1.0 - e * e).sqrt();
        let turn = rate / (1.0 - e * cos);
        (
            [a * (cos - e), a * flat * sin],
            [-a * sin * turn, a * flat * cos * turn],
        )
    }
}
