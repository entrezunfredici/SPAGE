//! États de la matière selon la pression et la température, et énergie des changements
//! d'état. Voir `.agents/knowledge/physics/thermodynamics/states-of-matter.md`.
#![forbid(unsafe_code)]

mod curves;
mod error;
mod melting;
mod skin;
mod substance;
mod vaporization;

pub use error::ThermalError;
pub use melting::Melting;
pub use skin::{Skin, Surroundings};
pub use substance::{Equilibrium, State, Substance};
pub use vaporization::Vaporization;
