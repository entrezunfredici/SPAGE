//! Électricité des pièces de métal : résistance d'un conducteur et d'un contact, batterie, et
//! courants d'un réseau. Voir `.agents/knowledge/physics/electromagnetism/circuits.md`.
//!
//! Unités SI, températures en kelvins, en `f64`.

mod battery;
mod conductor;
mod error;
mod network;

pub use battery::Battery;
pub use conductor::{Conductor, constriction, contact_voltage};
pub use error::ElectricError;
pub use network::{Branch, Flow, solve};
