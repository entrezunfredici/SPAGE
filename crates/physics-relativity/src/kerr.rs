//! Trou noir en rotation (métrique de Kerr), dans son plan équatorial.
//!
//! Toutes les longueurs sont en `GM/c²`, et `spin` est `a = J c/(G M²)`, dans
//! `[0, 1[`. « Direct » désigne ce qui tourne dans le sens du trou.
//! Rayons remarquables : Abramowicz et Fragile, arXiv:1104.5499, éq. (30), (32)
//! et (33). Fréquence orbitale : S. Teukolsky, arXiv:1410.2130, éq. (9.1).

use std::f64::consts::PI;

/// Rayon de l'horizon `1 + √(1 − a²)`.
pub fn horizon(spin: f64) -> f64 {
    1.0 + (1.0 - spin * spin).sqrt()
}

/// Bord de l'ergosphère dans le plan équatorial : 2, quelle que soit la rotation.
/// Entre lui et l'horizon, rien ne peut rester immobile.
pub const ERGOSPHERE: f64 = 2.0;

/// Rayon de l'orbite circulaire de la lumière (éq. (30)).
pub fn photon_orbit(spin: f64, direct: bool) -> f64 {
    let a = if direct { -spin } else { spin };
    2.0 * (1.0 + (2.0 / 3.0 * a.acos()).cos())
}

/// Plus petite orbite circulaire stable (éq. (32)).
pub fn innermost_stable(spin: f64, direct: bool) -> f64 {
    let z1 = 1.0 + (1.0 - spin * spin).cbrt() * ((1.0 + spin).cbrt() + (1.0 - spin).cbrt());
    let z2 = (3.0 * spin * spin + z1 * z1).sqrt();
    let root = ((3.0 - z1) * (3.0 + z1 + 2.0 * z2)).sqrt();
    if direct {
        3.0 + z2 - root
    } else {
        3.0 + z2 + root
    }
}

/// Vitesse angulaire d'une orbite circulaire au rayon `r`, vue de loin, en
/// `c³/(GM)`, négative à contresens (éq. (9.1)).
pub fn orbital_rate(spin: f64, r: f64, direct: bool) -> f64 {
    let kepler = r * r.sqrt();
    if direct {
        1.0 / (kepler + spin)
    } else {
        -1.0 / (kepler - spin)
    }
}

/// Entraînement de l'espace : vitesse angulaire d'un corps sans moment cinétique
/// au rayon `r`, `2 a r / ((r² + a²)² − a² Δ)`.
pub fn dragging(spin: f64, r: f64) -> f64 {
    let a2 = spin * spin;
    let delta = r * r - 2.0 * r + a2;
    2.0 * spin * r / ((r * r + a2).powi(2) - a2 * delta)
}

/// Rayon de lumière dans le plan équatorial, d'énergie 1 et de moment cinétique
/// `b` (son paramètre d'impact, positif dans le sens de rotation).
///
/// De la métrique de Kerr avec `E` et `L` conservés :
/// `ṙ² = 1 + (a² − b²)/r² + 2 (b − a)²/r³` et
/// `φ̇ = ((1 − 2/r) b + 2a/r) / Δ`. On intègre `r̈`, qui reste régulier au point
/// le plus proche.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Ray {
    /// Rayon.
    pub r: f64,
    /// `dr/dλ`.
    pub speed: f64,
    /// Angle, rad.
    pub angle: f64,
    spin: f64,
    impact: f64,
}

impl Ray {
    /// Rayon venant de la distance `from`, à l'angle que lui donne une droite de
    /// paramètre d'impact `impact`.
    pub fn new(spin: f64, impact: f64, from: f64) -> Self {
        let mut ray = Self {
            r: from,
            speed: 0.0,
            angle: (impact / from).asin(),
            spin,
            impact,
        };
        ray.speed = -ray.radial(from).max(0.0).sqrt();
        ray
    }

    fn radial(&self, r: f64) -> f64 {
        let (a, b) = (self.spin, self.impact);
        1.0 + (a * a - b * b) / (r * r) + 2.0 * (b - a).powi(2) / (r * r * r)
    }

    fn rates(&self, r: f64, speed: f64) -> [f64; 3] {
        let (a, b) = (self.spin, self.impact);
        let pull = -(a * a - b * b) / r.powi(3) - 3.0 * (b - a).powi(2) / r.powi(4);
        let delta = r * r - 2.0 * r + a * a;
        [speed, pull, ((1.0 - 2.0 / r) * b + 2.0 * a / r) / delta]
    }

    /// Avance de `h` en paramètre affine (Runge-Kutta d'ordre 4).
    pub fn advance(&mut self, h: f64) {
        let (r, v) = (self.r, self.speed);
        let k1 = self.rates(r, v);
        let k2 = self.rates(r + 0.5 * h * k1[0], v + 0.5 * h * k1[1]);
        let k3 = self.rates(r + 0.5 * h * k2[0], v + 0.5 * h * k2[1]);
        let k4 = self.rates(r + h * k3[0], v + h * k3[1]);
        let mean = |i: usize| h / 6.0 * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
        self.r += mean(0);
        self.speed += mean(1);
        self.angle += mean(2);
    }

    /// Suit le rayon jusqu'à ce qu'il s'éloigne au-delà de `far` (`Some` avec son
    /// point le plus proche) ou tombe dans le trou (`None`).
    pub fn closest(mut self, far: f64) -> Option<f64> {
        let edge = horizon(self.spin) * 1.01;
        let mut least = self.r;
        for _ in 0..2_000_000 {
            // Pas proportionnel à la distance à l'horizon.
            self.advance(0.002 * (self.r - edge + 0.05));
            least = least.min(self.r);
            if self.r <= edge || self.angle.abs() > 16.0 * PI {
                return None;
            }
            if self.r > far && self.speed > 0.0 {
                return Some(least);
            }
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: f64, b: f64, tolerance: f64) {
        assert!((a - b).abs() <= tolerance, "{a} {b}");
    }

    #[test]
    fn the_special_radii_match_the_known_limits() {
        for direct in [true, false] {
            close(innermost_stable(0.0, direct), 6.0, 1e-12);
            close(photon_orbit(0.0, direct), 3.0, 1e-12);
        }
        close(horizon(0.0), 2.0, 1e-15);
        // Rotation presque maximale : 1 en direct, 9 et 4 à contresens.
        let fast = 1.0 - 1e-12;
        close(innermost_stable(fast, true), 1.0, 1e-3);
        close(innermost_stable(fast, false), 9.0, 1e-9);
        close(photon_orbit(fast, true), 1.0, 1e-5);
        close(photon_orbit(fast, false), 4.0, 1e-9);
        close(orbital_rate(0.0, 9.0, true), 1.0 / 27.0, 1e-15);
        assert!(dragging(0.9, 2.0) > 0.0 && dragging(0.0, 2.0) == 0.0);
    }

    /// Le rayon de capture trouvé en lançant de la lumière frôle l'orbite des
    /// photons que donne la formule, dans les deux sens.
    #[test]
    fn light_just_escaping_grazes_the_photon_orbit() {
        for spin in [0.0, 0.5, 0.9] {
            for side in [1.0, -1.0] {
                let (mut lost, mut passes): (f64, f64) = (0.5, 12.0);
                for _ in 0..40 {
                    let b = 0.5 * (lost + passes);
                    match Ray::new(spin, side * b, 500.0).closest(500.0) {
                        Some(_) => passes = b,
                        None => lost = b,
                    }
                }
                let least = Ray::new(spin, side * passes, 500.0)
                    .closest(500.0)
                    .expect("passe");
                close(least, photon_orbit(spin, side > 0.0), 0.02);
                if spin == 0.0 {
                    close(passes, 27f64.sqrt(), 0.01);
                }
            }
        }
    }
}
