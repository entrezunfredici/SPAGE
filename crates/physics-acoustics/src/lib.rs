//! Son des solides qui se choquent ou se brisent. Voir
//! `.agents/knowledge/physics/waves/impact-sound.md`.
//!
//! Un choc fait vibrer un corps selon ses modes propres ([`Modes`]), calculés d'après
//! sa forme et sa matière. Ces vibrations, et l'arrêt brusque du corps, rayonnent dans
//! l'air ([`Modes::strike`], [`Modes::snap`]). [`Sound::add_to`] donne la pression reçue
//! à une distance.
//!
//! Unités SI, en `f64`. Pas d'audio ici : seulement des pressions en pascals.

mod barrier;
mod eigen;
mod error;
mod modes;
mod room;
mod sound;
mod support;

pub use error::AcousticsError;
pub use modes::{Elastic, Mode, Modes};
pub use room::{Echo, Passage, Room, Routes};
pub use sound::{AIR_DENSITY, SOUND_SPEED, Sound, contact_time, radiation_efficiency};
pub use support::Support;
