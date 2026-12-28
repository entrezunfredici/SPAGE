//! Réactions chimiques entre gaz : bilan des atomes, énergie, équilibre et vitesse. Voir
//! `.agents/knowledge/physics/chemistry/reactions.md`.
#![forbid(unsafe_code)]

mod equilibrium;
mod error;
mod kinetics;
mod mixture;
mod reaction;
mod species;

pub use error::ChemistryError;
pub use kinetics::{Arrhenius, Reactor};
pub use mixture::{Held, Mixture};
pub use reaction::Reaction;
pub use species::{Element, Species};

/// Constante des gaz parfaits, en J/(mol·K) (CODATA 2018).
pub const GAS_CONSTANT: f64 = 8.314_462_618;

/// Pression de référence des entropies, en Pa.
pub(crate) const STANDARD_PRESSURE: f64 = 101_325.0;
