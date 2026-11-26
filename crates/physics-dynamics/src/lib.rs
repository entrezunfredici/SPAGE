//! Lois de la dynamique de translation : gravité uniforme et ressort linéaire.
//!
//! Chaque loi implémente [`engine_core::ForceModel`]. Les grandeurs propres à ce
//! domaine sont déclarées ici.

mod gravity;
mod spring;

pub use gravity::UniformGravity;
pub use spring::{LinearSpring, Stiffness};
