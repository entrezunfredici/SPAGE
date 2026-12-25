//! Erreurs de la crate.

use std::fmt;

/// Entrée refusée ou pas impossible ; l'état n'est pas modifié.
#[derive(Debug, Clone, PartialEq)]
pub enum FluidError {
    /// La grille ou ses bords sont invalides.
    InvalidGrid(&'static str),
    /// Une donnée de calcul est invalide.
    InvalidInput(&'static str),
    /// Le pas dépasse la limite de stabilité `limit` (s).
    UnstableTimeStep {
        /// Pas demandé, en s.
        time_step: f64,
        /// Plus grand pas accepté pour l'état courant, en s.
        limit: f64,
    },
    /// Le pas a produit des valeurs infinies ou indéfinies.
    Diverged,
}

impl fmt::Display for FluidError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidGrid(why) => write!(f, "grille invalide : {why}"),
            Self::InvalidInput(why) => write!(f, "donnée invalide : {why}"),
            Self::UnstableTimeStep { time_step, limit } => write!(
                f,
                "pas de {time_step} s instable : au plus {limit} s pour cet écoulement"
            ),
            Self::Diverged => write!(f, "le pas a produit des valeurs non finies"),
        }
    }
}

impl std::error::Error for FluidError {}
