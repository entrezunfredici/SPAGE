//! Réactions chimiques : bilan des atomes, énergie, équilibre et vitesse entre gaz ;
//! oxydoréduction dans l'eau, piles et métaux alcalins. Voir
//! `.agents/knowledge/physics/chemistry/`.
#![forbid(unsafe_code)]

mod alkali;
mod cell;
mod change;
mod compound;
mod corrosion;
mod dissolution;
mod equilibrium;
mod error;
mod kinetics;
mod metal_fire;
mod mixture;
mod oxidation;
mod reaction;
mod redox;
mod runaway;
mod solution;
mod species;

pub use alkali::{AlkaliMetal, MetalInWater};
pub use cell::{Cell, Circuit, Half, Pole, phosphate_fade};
pub use change::Change;
pub use compound::{Compound, Phase};
pub use corrosion::{Atmosphere, Bath, Corroding};
pub use dissolution::Dissolving;
pub use error::ChemistryError;
pub use kinetics::{Arrhenius, Reactor};
pub use metal_fire::{MetalFire, Sprayed};
pub use mixture::{Held, Mixture};
pub use reaction::Reaction;
pub use redox::{Couple, Redox};
pub use runaway::{Cathode, HotCell};
pub use solution::Solution;
pub use species::{Element, Species};

/// Constante des gaz parfaits, en J/(mol·K) (CODATA 2018).
pub const GAS_CONSTANT: f64 = 8.314_462_618;

/// Constante de Faraday : charge d'une mole d'électrons, en C/mol (CODATA 2018).
pub const FARADAY: f64 = 96_485.332_12;

/// Température des tables, en K.
pub(crate) const TABLES: f64 = 298.15;

/// Pression de référence des entropies, en Pa.
pub(crate) const STANDARD_PRESSURE: f64 = 101_325.0;
