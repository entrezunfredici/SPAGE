//! Écoulement d'un fluide incompressible, sur grille décalée.
//!
//! - [`Flow`] : fluide visqueux qui remplit toute la boîte
//!   (`.agents/knowledge/physics/fluid-dynamics/incompressible-flow.md`), et sa
//!   température s'il en a une ([`Heat`] ; `natural-convection.md`, même dossier) ;
//! - [`FreeSurfaceFlow`] : liquide à surface libre, visqueux ou non, où peuvent flotter des corps rigides
//!   ([`Body`]), et qui fond, durcit ou bout s'il porte sa chaleur ([`LiquidHeat`] ;
//!   `.agents/knowledge/physics/thermodynamics/melting-liquid.md`)
//!   (`.agents/knowledge/physics/fluid-dynamics/free-surface.md`) ;
//! - feu dans l'air ([`Combustion`] ; `.agents/knowledge/physics/chemistry/fire.md`) ;
//! - second liquide plus léger sur le premier ([`FreeSurfaceFlow::with_light_liquid`] ;
//!   `two-liquids.md`) ;
//! - [`Shallow`] : nappe d'eau peu profonde sur un sol à relief (`shallow-water.md`) ;
//! - [`Blast`] : gaz compressible, ondes de choc et explosions (`blast-waves.md`).
//!
//! Toutes les grandeurs sont en unités SI, en `f64`.

mod blast;
mod body;
mod boil;
mod burn;
mod conjugate;
mod curvature;
mod error;
mod flow;
mod gas;
mod grid;
mod heat;
mod interface;
mod layers;
mod melt;
mod obstacle;
mod panels;
mod poisson;
mod precondition;
mod quench;
mod shallow;
mod subgrid;
mod surface;
mod viscous;
mod weighted;

pub use blast::{Blast, Edge};
pub use body::Body;
pub use burn::Combustion;
pub use error::FluidError;
pub use flow::{Flow, Fluid};
pub use grid::{Boundary, Grid};
pub use heat::{Heat, ThermalWall};
pub use melt::LiquidHeat;
pub use panels::Panels;
pub use quench::Quench;
pub use shallow::Shallow;
pub use surface::FreeSurfaceFlow;
