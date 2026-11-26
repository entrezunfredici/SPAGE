//! Moteur central : grandeurs communes, particule, contrat de force, intégrateur
//! et temps à pas fixe.
//!
//! Unités SI, repère cartésien direct, `+z` vers le haut. Les lois physiques sont
//! apportées par les domaines, qui implémentent [`ForceModel`].

mod error;
mod force;
mod integrator;
mod particle;
pub mod quantities;
mod simulation;

pub use error::SimulationError;
pub use force::ForceModel;
pub use glam::DVec3;
pub use integrator::semi_implicit_euler;
pub use particle::Particle;
pub use simulation::Simulation;
