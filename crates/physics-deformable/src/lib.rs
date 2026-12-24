//! Solides déformables : éléments finis en tétraèdres linéaires, élasticité
//! corotationnelle. Voir `.agents/knowledge/physics/mechanics/deformable-solids.md`.
//!
//! Toutes les grandeurs sont en unités SI (m, kg, s, Pa, N, J), en `f64`.

mod contact;
mod curve;
mod direct;
mod element;
mod error;
mod friction;
mod material;
mod mesh;
mod quadratic;
mod rigid;
mod solve;
mod thermal;

pub use contact::{Obstacle, StepReport};
pub use curve::Curve;
pub use error::DeformableError;
pub use glam::{DMat3, DVec3};
pub use material::{Material, Thermal};
pub use mesh::TetMesh;
pub use rigid::{Piece, RigidBody};
pub use solve::{Scheme, Solid, State};
