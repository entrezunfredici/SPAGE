//! Plasmas en équilibre ou en bilan global : longueurs et fréquences, ionisation de
//! Saha, claquage de Paschen, fusion thermonucléaire, tokamak à zéro dimension et
//! plasma à une dimension simulé particule par particule.
//! Unités SI ; les températures des formules de plasma sont en **électronvolts**.
//! Fiche : `.agents/knowledge/physics/plasma/plasmas-and-fusion.md`.

mod fusion;
mod parameters;
mod particles;
mod saha;
mod tokamak;

pub use fusion::Reaction;
pub use parameters::{
    bremsstrahlung, coulomb_logarithm, debye_length, gyrofrequency, gyroradius,
    particles_in_debye_sphere, paschen_air, plasma_frequency, spitzer_resistivity,
};
pub use particles::Beams;
pub use saha::{Element, Ionization, ionization};
pub use tokamak::{Disruption, Tokamak, TokamakState};

/// Charge élémentaire, C (exacte).
pub const CHARGE: f64 = 1.602_176_634e-19;
/// Masse de l'électron, kg.
pub const ELECTRON_MASS: f64 = 9.109_383_7e-31;
/// Masse du proton, kg.
pub const PROTON_MASS: f64 = 1.672_621_9e-27;
/// Permittivité du vide, F/m.
pub const EPSILON_0: f64 = 8.854_187_8e-12;
/// Kelvins par électronvolt.
pub const KELVIN_PER_EV: f64 = 11_604.518;

#[cfg(test)]
mod tests;
