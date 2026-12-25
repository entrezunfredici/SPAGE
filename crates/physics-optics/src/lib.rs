//! Lumière à l'échelle des objets : optique géométrique. Voir
//! `.agents/knowledge/physics/waves/geometrical-optics.md`.
//!
//! Un rayon va tout droit dans un milieu, puis se réfléchit, se réfracte ou est
//! absorbé. Le même parcours aléatoire sert dans les deux sens : des sources vers
//! les corps ([`Scene::illuminate`], puissances absorbées) et d'un observateur vers
//! les sources ([`Scene::radiance`], luminance reçue).
//!
//! Unités SI (longueurs d'onde dans le vide en mètres), en `f64`.

mod catalog;
mod error;
mod facets;
mod fresnel;
mod geometry;
mod radiation;
mod random;
mod scene;
mod source;
mod spectral;

pub use error::OpticsError;
pub use facets::Finish;
pub use fresnel::{normal_extinction, reflectance};
pub use geometry::{Solid, Volume};
pub use radiation::{Spectrum, blackbody_exitance, blackbody_radiance};
pub use scene::{Crossing, Outcome, Report, Scene, Sky, Sun, Surface};
pub use source::{Emitter, Source};
pub use spectral::Spectral;
