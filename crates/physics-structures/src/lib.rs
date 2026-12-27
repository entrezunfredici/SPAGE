//! Structures construites : matériaux, fixations, efforts et rupture.
//! Voir `.agents/knowledge/physics/mechanics/structures.md`.

mod analysis;
mod bearing;
mod carve;
mod elasticity;
mod fixing;
mod fracture;
mod material;
mod world;

pub use analysis::{Effort, Link, Load, solve, utilization};
pub use carve::{in_one_piece, subtract};
pub use elasticity::Elasticity;
pub use fixing::{Fixing, Strength};
pub use fracture::Detail;
pub use material::{Family, MATERIALS, Material};
pub use world::{
    Broken, Carved, Fracture, Fragment, PartId, Placed, Report, Structures, Support, Touch,
};
