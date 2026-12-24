//! Rayonnement du corps noir et spectres d'émission.

use std::f64::consts::PI;

use crate::random::Random;

// Valeurs exactes par définition du SI (2019).
const PLANCK: f64 = 6.626_070_15e-34;
const BOLTZMANN: f64 = 1.380_649e-23;
const LIGHT_SPEED: f64 = 299_792_458.0;

/// Luminance spectrale du corps noir (loi de Planck), en W/(m²·sr·m), à la
/// longueur d'onde `wavelength` (m) et à la température `temperature` (K). Nulle à
/// `0 K`.
pub fn blackbody_radiance(wavelength: f64, temperature: f64) -> f64 {
    if temperature <= 0.0 {
        return 0.0;
    }
    let x = PLANCK * LIGHT_SPEED / (wavelength * BOLTZMANN * temperature);
    2.0 * PLANCK * LIGHT_SPEED * LIGHT_SPEED / (wavelength.powi(5) * x.exp_m1())
}

/// Puissance émise par m² de corps noir (loi de Stefan-Boltzmann), en W/m².
pub fn blackbody_exitance(temperature: f64) -> f64 {
    let sigma =
        2.0 * PI.powi(5) * BOLTZMANN.powi(4) / (15.0 * PLANCK.powi(3) * LIGHT_SPEED * LIGHT_SPEED);
    sigma * temperature.powi(4)
}

/// Répartition de la puissance d'une source selon la longueur d'onde.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Spectrum {
    /// Une seule longueur d'onde dans le vide (m).
    Monochromatic(f64),
    /// Corps noir à cette température (K).
    Blackbody(f64),
}

impl Spectrum {
    pub(crate) fn is_valid(&self) -> bool {
        let (Self::Monochromatic(x) | Self::Blackbody(x)) = *self;
        x.is_finite() && x > 0.0
    }

    /// Longueur d'onde (m) tirée en proportion de la puissance.
    pub(crate) fn sample(&self, random: &mut Random) -> f64 {
        match *self {
            Self::Monochromatic(wavelength) => wavelength,
            Self::Blackbody(temperature) => {
                // Avec x = h c / (λ k T), la puissance suit x³ / (eˣ − 1) =
                // Σⱼ x³ e^(−j x), dont le terme j pèse 6 / j⁴ : on tire j, puis x
                // selon une loi gamma d'ordre 4.
                let target = random.uniform() * PI.powi(4) / 90.0;
                let (mut j, mut sum) = (1.0, 1.0);
                while sum < target && j < 1000.0 {
                    j += 1.0;
                    sum += f64::powi(j, -4);
                }
                let product: f64 = (0..4).map(|_| random.uniform()).product();
                let x = -product.ln() / j;
                PLANCK * LIGHT_SPEED / (x * BOLTZMANN * temperature)
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_constants_give_the_published_laws() {
        // CODATA : σ = 5,670374419e-8 W/m²/K⁴ ; Wien : λ T = 2,897771955e-3 m·K.
        assert!((blackbody_exitance(1.0) / 5.670374419e-8 - 1.0).abs() < 1e-9);
        let peak = 2.897771955e-3 / 5800.0;
        let at = |l| blackbody_radiance(l, 5800.0);
        assert!(at(peak) > at(peak * 1.001) && at(peak) > at(peak * 0.999));
        assert_eq!(blackbody_radiance(5e-7, 0.0), 0.0);
    }

    #[test]
    fn sampled_wavelengths_follow_planck_law() {
        // Part de puissance sous λ, par intégration directe de la loi de Planck.
        let temperature = 5772.0;
        let fraction = |limit: f64| {
            let steps = 20_000;
            let width = limit / steps as f64;
            (0..steps)
                .map(|i| blackbody_radiance((i as f64 + 0.5) * width, temperature))
                .sum::<f64>()
                * width
                * PI
                / blackbody_exitance(temperature)
        };
        let count = 200_000;
        let drawn: Vec<f64> = (0..count)
            .map(|i| Spectrum::Blackbody(temperature).sample(&mut Random::new(1, i)))
            .collect();
        for limit in [400e-9, 700e-9, 2e-6] {
            let expected = fraction(limit);
            let measured = drawn.iter().filter(|&&l| l < limit).count() as f64 / count as f64;
            let sigma = (expected * (1.0 - expected) / count as f64).sqrt();
            println!("part sous {limit:.1e} m : {measured:.4} (Planck {expected:.4})");
            assert!((measured - expected).abs() < 5.0 * sigma);
        }
    }
}
