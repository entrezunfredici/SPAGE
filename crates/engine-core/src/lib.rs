//! Moteur central : grandeurs communes, particule, contrat de force, intégrateur
//! et temps à pas fixe.
//!
//! Unités SI, repère cartésien direct, `+z` vers le haut. Les lois physiques sont
//! apportées par les domaines, qui implémentent [`ForceModel`].

mod balance;
mod compute;
mod contact;
mod error;
mod force;
mod frame;
mod geometry;
mod integrator;
mod joint;
mod manifold;
mod mass;
mod memo;
mod particle;
pub mod quantities;
mod rotation;
mod shape;
mod simulation;
mod sleep;
mod solver;
mod world;

pub use balance::EnergyBalance;
pub use compute::Compute;

/// Accélération de la pesanteur terrestre en m/s², arrondie à `9,81` : valeur
/// de convention des scènes et des tests du dépôt (la valeur normalisée est
/// `9,806 65`). Une seule définition, pour qu'un changement de convention se
/// fasse en un endroit.
pub const EARTH_GRAVITY: f64 = 9.81;
pub use contact::{Collider, ContactImpulse, ContactReport};
pub use error::SimulationError;
pub use force::{BodyState, ForceModel, Medium};
pub use frame::ReferenceFrame;
pub use geometry::shape_gap;
pub use glam::{DMat3, DQuat, DVec2, DVec3, EulerRot};
pub use integrator::Integrator;
pub use mass::{MassProperties, convex_triangles};
pub use particle::Particle;
pub use rotation::Rotation;
pub use shape::{
    Capsule, Compound, ConvexHull, Cuboid, Cylinder, Oriented, Part, Plane, Primitive, Shape,
    Sphere,
};
pub use simulation::{Checkpoint, Simulation, Snapshot};
pub use world::BodyId;

#[doc(hidden)]
#[allow(missing_docs)]
pub mod tmp_prof {
    use std::sync::atomic::{AtomicU64, Ordering::Relaxed};
    pub static T: [AtomicU64; 16] = [const { AtomicU64::new(0) }; 16];
    pub fn time<R>(k: usize, f: impl FnOnce() -> R) -> R {
        let t = std::time::Instant::now();
        let r = f();
        T[k].fetch_add(t.elapsed().as_micros() as u64, Relaxed);
        r
    }
    pub fn add(k: usize, n: u64) {
        T[k].fetch_add(n, Relaxed);
    }
    pub fn take() -> [u64; 16] {
        std::array::from_fn(|k| T[k].swap(0, Relaxed))
    }
}
