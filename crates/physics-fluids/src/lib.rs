//! Écoulement d'un fluide incompressible, sur grille décalée.
//!
//! - [`Flow`] : fluide visqueux qui remplit toute la boîte
//!   (`.agents/knowledge/physics/fluid-dynamics/incompressible-flow.md`), et sa
//!   température s'il en a une ([`Heat`] ; `natural-convection.md`, même dossier) ;
//! - [`FreeSurfaceFlow`] : liquide à surface libre, visqueux ou non, où peuvent flotter des corps rigides
//!   ([`Body`]), et qui fond, durcit ou bout s'il porte sa chaleur ([`LiquidHeat`] ;
//!   `.agents/knowledge/physics/thermodynamics/melting-liquid.md`)
//!   (`.agents/knowledge/physics/fluid-dynamics/free-surface.md`).
//!
//! Toutes les grandeurs sont en unités SI, en `f64`.

mod body;
mod boil;
mod conjugate;
mod curvature;
mod error;
mod flow;
mod gas;
mod grid;
mod heat;
mod interface;
mod melt;
mod obstacle;
mod poisson;
mod precondition;
mod quench;
mod subgrid;
mod surface;
mod viscous;
mod weighted;

pub use body::Body;
pub use error::FluidError;
pub use flow::{Flow, Fluid};
pub use grid::{Boundary, Grid};
pub use heat::{Heat, ThermalWall};
pub use melt::LiquidHeat;
pub use quench::Quench;
pub use surface::FreeSurfaceFlow;
