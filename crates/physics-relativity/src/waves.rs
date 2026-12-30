//! Ondes gravitationnelles de deux corps en orbite, à l'ordre le plus bas (formule
//! du quadripôle). Les masses sont données par `G m` (m³/s²).
//!
//! Sources : C. M. Will, arXiv:1403.7377, éq. (86) ; LIGO et Virgo, « The basic
//! physics of the binary black hole merger GW150914 », *Ann. Phys.* 529 (2017),
//! éq. (4), (6), (7) et (8).

use std::f64::consts::PI;

use crate::C;

/// Masse « chirp » `(m₁ m₂)^(3/5) / (m₁ + m₂)^(1/5)`, en `G m` (éq. (6)).
pub fn chirp(gm1: f64, gm2: f64) -> f64 {
    (gm1 * gm2).powf(0.6) / (gm1 + gm2).powf(0.2)
}

/// Variation de la période orbitale, sans dimension (s/s), d'une orbite de période
/// `period` (s) et d'excentricité `e`, moyennée sur un tour (Will, éq. (86)).
pub fn period_rate(chirp: f64, period: f64, e: f64) -> f64 {
    let e2 = e * e;
    let shape = (1.0 + e2 * (73.0 / 24.0 + e2 * 37.0 / 96.0)) / (1.0 - e2).powf(3.5);
    let time = chirp / C.powi(3);
    -192.0 * PI / 5.0 * (2.0 * PI * time / period).powf(5.0 / 3.0) * shape
}

/// Temps restant avant la rencontre (s) quand l'onde d'une orbite circulaire a la
/// fréquence `frequency` (Hz) (éq. (8)).
pub fn time_left(chirp: f64, frequency: f64) -> f64 {
    let time = chirp / C.powi(3);
    5.0 / ((8.0 * PI * frequency).powf(8.0 / 3.0) * time.powf(5.0 / 3.0))
}

/// Fréquence de l'onde (Hz) quand il reste `left` secondes : inverse de
/// [`time_left`].
pub fn frequency(chirp: f64, left: f64) -> f64 {
    let time = chirp / C.powi(3);
    (5.0 / left).powf(3.0 / 8.0) / (8.0 * PI * time.powf(5.0 / 8.0))
}

/// Phase de l'onde (rad) quand il reste `left` secondes, intégrale de `2π f`,
/// comptée négativement jusqu'à zéro à la rencontre.
pub fn phase(chirp: f64, left: f64) -> f64 {
    -2.0 * (left * C.powi(3) / (5.0 * chirp)).powf(5.0 / 8.0)
}

/// Écart entre les deux corps (m) quand l'onde a la fréquence `frequency` : la
/// troisième loi de Kepler, l'orbite tournant deux fois moins vite que l'onde.
pub fn separation(gm_total: f64, frequency: f64) -> f64 {
    let turn = PI * frequency;
    (gm_total / (turn * turn)).cbrt()
}

/// Amplitude de la déformation (sans dimension) vue de face, à la distance
/// `distance` (m), d'après la formule du quadripôle (éq. (4)) pour une orbite
/// circulaire : `4 G μ (ω r)² / (c⁴ d)`.
pub fn strain(gm1: f64, gm2: f64, frequency: f64, distance: f64) -> f64 {
    let reduced = gm1 * gm2 / (gm1 + gm2);
    let speed = PI * frequency * separation(gm1 + gm2, frequency);
    4.0 * reduced * speed * speed / (C.powi(4) * distance)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// `GM` du Soleil (JPL DE440).
    const SUN: f64 = 1.327_124_400_412_794e20;

    /// Pulsar de Hulse et Taylor : masses, période et excentricité de Will, table 7,
    /// et la prédiction qu'il en donne.
    #[test]
    fn the_hulse_taylor_orbit_shrinks_as_predicted() {
        let chirp = chirp(1.4398 * SUN, 1.3886 * SUN);
        let rate = period_rate(chirp, 0.322_997_448_911 * 86_400.0, 0.617_133_4);
        assert!((rate / -2.402_531e-12 - 1.0).abs() < 2e-4, "{rate:e}");
    }

    /// GW150914 : masse chirp de 30 masses solaires, environ 0,2 s de signal
    /// au-dessus de 35 Hz.
    #[test]
    fn gw150914_merges_two_tenths_of_a_second_after_35_hertz() {
        let gm = 30.0 * SUN;
        let left = time_left(gm, 35.0);
        assert!((0.15..0.2).contains(&left), "{left}");
        assert!((frequency(gm, left) / 35.0 - 1.0).abs() < 1e-12);
        // Deux corps égaux de cette masse chirp : environ 35 masses solaires chacun.
        let one = 30.0 * 2f64.powf(0.2) * SUN;
        assert!((chirp(one, one) / gm - 1.0).abs() < 1e-12);
        // À 410 Mpc et 150 Hz, l'ordre de grandeur mesuré : 1e-21.
        let h = strain(one, one, 150.0, 410.0 * 3.085_677_581e22);
        assert!((5e-22..3e-21).contains(&h), "{h:e}");
    }

    #[test]
    fn the_phase_and_the_frequency_agree() {
        let gm = 30.0 * SUN;
        let (left, step) = (0.1, 1e-6);
        let slope = (phase(gm, left - step) - phase(gm, left + step)) / (2.0 * step);
        assert!((slope / (2.0 * PI * frequency(gm, left)) - 1.0).abs() < 1e-8);
        // La fréquence monte comme Will l'écrit : df/dt = −f Ṗ/P.
        let f = frequency(gm, left);
        let rising = (frequency(gm, left - step) - frequency(gm, left + step)) / (2.0 * step);
        let expected = -f * f / 2.0 * period_rate(gm, 2.0 / f, 0.0);
        assert!(
            (rising / expected - 1.0).abs() < 1e-8,
            "{rising} {expected}"
        );
    }
}
