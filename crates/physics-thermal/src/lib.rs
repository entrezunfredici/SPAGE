//! États de la matière selon la pression et la température, et énergie des changements
//! d'état ; transformations d'un gaz, machines entre deux thermostats, premier et second
//! principes. Voir `.agents/knowledge/physics/thermodynamics/`.
#![forbid(unsafe_code)]

mod contact;
mod curves;
mod cycle;
mod enclosed;
mod error;
mod gas;
mod machine;
mod melting;
mod skin;
mod steam;
mod substance;
mod vaporization;

pub use contact::{Contact, SteamCycle};
pub use cycle::Cycle;
pub use enclosed::{EnclosedGas, HeatedWall, Outside};
pub use error::ThermalError;
pub use gas::{Change, GasState, IdealGas, Path, Transformation};
pub use machine::{Balance, Thermostats, Violation};
pub use melting::Melting;
pub use skin::{Skin, Surroundings};
pub use steam::SteamVessel;
pub use substance::{Equilibrium, State, Substance};
pub use vaporization::Vaporization;
