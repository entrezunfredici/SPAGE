//! Neutrons en **flux** (pas un par un) : diffusion à deux groupes d'énergie sur une
//! grille, facteur de multiplication, puis cinétique ponctuelle à six groupes de
//! neutrons retardés. Unités SI.
//! Fiche : `.agents/knowledge/physics/nuclear/neutronics.md`.
//!
//! C'est un modèle de réacteur et d'accident de criticité, pas un code de sûreté.

mod diffusion;
mod kinetics;
mod media;

pub use diffusion::{Cell, Core, Flux};
pub use kinetics::{DecayHeat, FISSION_ENERGY, Fuel, Kinetics, Xenon};
pub use media::{Group, Medium, Nucleus};
#[cfg(test)]
mod tests;
