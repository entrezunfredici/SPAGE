//! Électricité et magnétisme des pièces : résistance d'un volume et d'un contact, batterie,
//! courants d'un réseau, aimants, fer aimanté et force sur un courant. Voir
//! `.agents/knowledge/physics/electromagnetism/`.
//!
//! Unités SI, températures en kelvins, en `f64`.

mod battery;
mod block;
mod body;
mod coil;
mod conductor;
mod error;
mod magnet;
mod network;
mod semiconductor;

pub use battery::Battery;
pub use block::{Block, Port};
pub use body::{Shock, body_resistance, shock};
pub use coil::{
    Bit, Inertia, bits, consistent, entering, field_of, inductances, linkage, solve_slowly, swept,
    vector_potential,
};
pub use conductor::{Conductor, constriction, contact_voltage, heat_conductance};
pub use error::ElectricError;
pub use magnet::{Couplings, MU_0, Magnetism, Response, Slab, current_field, magnetize, pull};
pub use network::{Branch, Flow, solve};
pub use semiconductor::{
    BASE_REFERENCE, Channel, Diode, GAIN, HEAVY, Junction, Semiconductor, Transistor, gain,
    injected, solve_junctions,
};
