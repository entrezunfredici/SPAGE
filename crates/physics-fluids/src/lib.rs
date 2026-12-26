//! Écoulement d'un fluide incompressible, sur grille décalée.
//!
//! - [`Flow`] : fluide visqueux qui remplit toute la boîte
//!   (`.agents/knowledge/physics/fluid-dynamics/incompressible-flow.md`) ;
//! - [`FreeSurfaceFlow`] : liquide à surface libre, visqueux ou non, où peuvent flotter des corps rigides
//!   ([`Body`])
//!   (`.agents/knowledge/physics/fluid-dynamics/free-surface.md`).
//!
//! Toutes les grandeurs sont en unités SI, en `f64`.

mod body;
mod conjugate;
mod curvature;
mod error;
mod flow;
mod grid;
mod interface;
mod poisson;
mod surface;
mod viscous;

pub use body::Body;
pub use error::FluidError;
pub use flow::{Flow, Fluid};
pub use grid::{Boundary, Grid};
pub use surface::FreeSurfaceFlow;
