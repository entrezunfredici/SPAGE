//! Formules du *NRL Plasma Formulary* (J. D. Huba, Naval Research Laboratory),
//! converties en SI.

use crate::{CHARGE, ELECTRON_MASS, EPSILON_0};

/// Longueur de Debye des électrons, m : `√(ε₀ T / (n e))`, `T` en eV.
pub fn debye_length(density: f64, temperature: f64) -> f64 {
    (EPSILON_0 * temperature / (density * CHARGE)).sqrt()
}

/// Fréquence de plasma des électrons, Hz.
pub fn plasma_frequency(density: f64) -> f64 {
    (density * CHARGE * CHARGE / (EPSILON_0 * ELECTRON_MASS)).sqrt() / std::f64::consts::TAU
}

/// Électrons dans une boule de Debye : très grand pour un vrai plasma.
pub fn particles_in_debye_sphere(density: f64, temperature: f64) -> f64 {
    4.0 / 3.0 * std::f64::consts::PI * density * debye_length(density, temperature).powi(3)
}

/// Pulsation de giration d'une charge `charge` (C) de masse `mass` dans `field` T, rad/s.
pub fn gyrofrequency(charge: f64, mass: f64, field: f64) -> f64 {
    (charge * field / mass).abs()
}

/// Rayon de giration à la vitesse thermique `√(T/m)`, `T` en eV, m.
pub fn gyroradius(mass: f64, temperature: f64, field: f64) -> f64 {
    (temperature * CHARGE / mass).sqrt() / gyrofrequency(CHARGE, mass, field)
}

/// Logarithme coulombien électron-ion (NRL, cas (b), ions de charge `charge`),
/// borné à 2 : au-dessous la théorie ne vaut plus.
pub fn coulomb_logarithm(density: f64, temperature: f64, charge: f64) -> f64 {
    let n = density * 1e-6;
    let value = if temperature < 10.0 * charge * charge {
        23.0 - (n.sqrt() * charge * temperature.powf(-1.5)).ln()
    } else {
        24.0 - (n.sqrt() / temperature).ln()
    };
    value.max(2.0)
}

/// Résistivité de Spitzer en travers du champ, Ω·m : `1,03e-4 Z lnΛ T^-3/2`.
pub fn spitzer_resistivity(density: f64, temperature: f64, charge: f64) -> f64 {
    1.03e-4 * charge * coulomb_logarithm(density, temperature, charge) * temperature.powf(-1.5)
}

/// Rayonnement de freinage, W/m³ : `1,69e-38 nₑ √Tₑ Σ Z² n_Z`.
pub fn bremsstrahlung(electrons: f64, temperature: f64, sum_z2_ions: f64) -> f64 {
    1.69e-38 * electrons * temperature.sqrt() * sum_z2_ions
}

/// Tension de claquage de l'air entre deux plaques, V, pour `pressure` Pa et `gap` m
/// (loi de Paschen, coefficients de Townsend de Raizer, `γ = 0,01`, **rappelés de
/// mémoire**). `None` sous le minimum de la courbe où la formule n'a pas de solution.
pub fn paschen_air(pressure: f64, gap: f64) -> Option<f64> {
    const A: f64 = 15.0;
    const B: f64 = 365.0;
    const GAMMA: f64 = 0.01;
    // En Torr·cm.
    let pd = pressure / 133.322 * gap * 100.0;
    let denominator = (A * pd / (1.0_f64 + 1.0 / GAMMA).ln()).ln();
    (denominator > 0.0).then(|| B * pd / denominator)
}
