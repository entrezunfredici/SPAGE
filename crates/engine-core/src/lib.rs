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

pub use compute::Compute;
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
pub use simulation::Simulation;
pub use world::BodyId;
