//! Radioactivité : désintégration des noyaux et de leurs descendants, chaleur
//! dégagée, et photons (gamma et X) à travers des écrans. Unités SI, énergies en keV.
//! Fiche : `.agents/knowledge/physics/nuclear/radioactivity.md`.
//!
//! Les noyaux se désintègrent en moyenne : pas de hasard de comptage, ni de
//! fission, ni de neutrons.

mod buildup;
mod chain;
mod coefficients;
mod data;
mod sample;
mod shield;
mod transport;

pub use sample::Sample;
pub use shield::{
    Layer, Matter, air_kerma_rate, alpha_range_in_air, beta_range_in_air, direct_kerma_rate,
    scatter_factor,
};
pub use transport::buildup;

/// Joules par keV (valeur exacte du SI).
pub const KEV: f64 = 1.602_176_634e-16;
/// Unité de masse atomique, kg (CODATA 2022).
pub const DALTON: f64 = 1.660_539_068_92e-27;

/// Un noyau de la table.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Nuclide {
    /// Symbole et nombre de masse, `"U-238"`.
    pub name: &'static str,
    /// Nombre de protons.
    pub z: u32,
    /// Nombre de nucléons.
    pub a: u32,
    /// Masse atomique en unités de masse atomique.
    pub atomic_mass: f64,
    /// Demi-vie en s ; infinie si le noyau est stable.
    pub half_life: f64,
    /// Descendants : rang dans la table, et part des désintégrations.
    pub daughters: &'static [(usize, f64)],
    /// Énergie moyenne par désintégration, keV : alpha (recul compris).
    pub alpha: f64,
    /// Électrons bêta, sans les neutrinos.
    pub beta: f64,
    /// Électrons de conversion et Auger.
    pub electron: f64,
    /// Photons gamma et X.
    pub photon: f64,
    /// Plus grande énergie des bêta émis à 1 % au moins.
    pub beta_endpoint: f64,
    /// Raies `(keV, photons par désintégration)`, au-dessus de 10 keV.
    pub lines: &'static [(f64, f64)],
}

impl Nuclide {
    /// Constante de désintégration `λ = ln 2 / T`, en s⁻¹.
    pub fn decay_constant(&self) -> f64 {
        std::f64::consts::LN_2 / self.half_life
    }

    /// Le noyau de ce nom.
    pub fn named(name: &str) -> Option<&'static Nuclide> {
        data::NUCLIDES.iter().find(|nuclide| nuclide.name == name)
    }

    /// Toute la table, chaque noyau avant ses descendants.
    pub fn all() -> &'static [Nuclide] {
        data::NUCLIDES
    }
}

#[cfg(test)]
mod tests;
