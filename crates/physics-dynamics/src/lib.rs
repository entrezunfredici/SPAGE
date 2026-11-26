//! Translation d'une particule ponctuelle sous gravité uniforme, à pas fixe.
//!
//! Unités SI, repère cartésien direct, `+z` vers le haut. Le modèle ne comprend
//! ni traînée, ni contact, ni rotation.

mod error;
mod integrator;
mod particle;
mod simulation;

pub use error::SimulationError;
pub use glam::DVec3;
pub use integrator::semi_implicit_euler;
pub use particle::Particle;
pub use simulation::Simulation;
