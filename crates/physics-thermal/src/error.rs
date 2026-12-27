use std::{error::Error, fmt};

/// Entrée refusée.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ThermalError {
    /// Ce qui était attendu.
    InvalidInput(&'static str),
    /// Pression ou température hors du domaine des données de la substance.
    OutOfRange,
}

impl fmt::Display for ThermalError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidInput(expected) => write!(f, "entrée invalide, attendu : {expected}"),
            Self::OutOfRange => write!(f, "hors du domaine des données de la substance"),
        }
    }
}

impl Error for ThermalError {}
