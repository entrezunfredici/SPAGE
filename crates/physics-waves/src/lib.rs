//! Ondes linéaires scalaires en 1, 2 ou 3 dimensions. Voir
//! `.agents/knowledge/physics/waves/linear-waves.md`.
//!
//! Une seule équation, `a (∂²u/∂t² + γ ∂u/∂t) = ∇·(b ∇u) + s`, sert au son, à
//! une composante du champ électromagnétique, à une corde ou aux vagues longues :
//! seul le [`Medium`] (`a`, `b`) change.
//!
//! Toutes les grandeurs sont en unités SI, en `f64`.

mod domain;
mod error;
mod field;
mod medium;

pub use domain::{Domain, Edge, Grid};
pub use error::WaveError;
pub use field::{Source, WaveField};
pub use medium::{LIGHT_SPEED, Medium};
