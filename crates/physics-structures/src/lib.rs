//! Structures construites : matériaux, fixations, efforts et rupture.
//! Voir `.agents/knowledge/physics/mechanics/structures.md`.

mod analysis;
mod fixing;
mod fracture;
mod material;
mod world;

pub use analysis::{Effort, Link, Load, solve, utilization};
pub use fixing::{Fixing, Strength};
pub use fracture::Detail;
pub use material::{Family, MATERIALS, Material};
pub use world::{Broken, Fracture, Fragment, PartId, Placed, Report, Structures, Support, Touch};
