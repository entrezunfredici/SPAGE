//! L'atelier : modéliser des pièces, les garder dans une bibliothèque et les assembler en
//! objets de l'inventaire, sans que le temps passe.

mod design;
mod screen;

pub use screen::{Atelier, Exit};

/// Dossier de la bibliothèque de pièces, à côté de ceux des sauvegardes et des objets.
pub const PIECES: &str = "pieces";
