//! Erreurs de la crate.

use std::fmt;

/// Entrée refusée ; rien n'est modifié.
#[derive(Debug, Clone, PartialEq)]
pub enum WaveError {
    /// Un paramètre du milieu est hors de son domaine.
    InvalidMedium(&'static str),
    /// La grille est invalide.
    InvalidGrid(&'static str),
    /// Une donnée de calcul est invalide.
    InvalidInput(&'static str),
    /// Le pas dépasse la limite de stabilité `limit` (s).
    UnstableTimeStep {
        /// Pas demandé, en s.
        time_step: f64,
        /// Plus grand pas stable, en s.
        limit: f64,
    },
}

impl fmt::Display for WaveError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidMedium(why) => write!(f, "milieu invalide : {why}"),
            Self::InvalidGrid(why) => write!(f, "grille invalide : {why}"),
            Self::InvalidInput(why) => write!(f, "donnée invalide : {why}"),
            Self::UnstableTimeStep { time_step, limit } => write!(
                f,
                "pas de {time_step} s instable : au plus {limit} s sur cette grille"
            ),
        }
    }
}

impl std::error::Error for WaveError {}
