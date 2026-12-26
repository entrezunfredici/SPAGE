//! Lois de la dynamique de translation : gravité uniforme, ressort linéaire,
//! traînées, poussée d'Archimède, flottaison et masse ajoutée.
//!
//! Chaque loi implémente [`engine_core::ForceModel`]. Les grandeurs propres à ce
//! domaine sont déclarées ici.

mod added_mass;
mod buoyancy;
mod drag;
mod gravity;
mod shape_drag;
mod shapes;
mod sphere_drag;
mod spring;

pub use added_mass::SphereAddedMass;
pub use buoyancy::{Buoyancy, FloatingSphere, SurfaceHeight, Volume};
pub use drag::{QuadraticDrag, QuadraticDragCoefficient};
pub use gravity::UniformGravity;
pub use shape_drag::{Piece, ShapeDrag, drag_force, reynolds_number};
pub use sphere_drag::{Density, DynamicViscosity, Fluid, MAX_REYNOLDS, SphereDrag};
pub use spring::{LinearSpring, Stiffness};
