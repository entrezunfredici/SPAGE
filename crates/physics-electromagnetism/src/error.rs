use std::{error::Error, fmt};

/// Calcul refusé.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ElectricError {
    /// Ce qui était attendu.
    InvalidInput(&'static str),
}

impl fmt::Display for ElectricError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidInput(expected) => write!(f, "entrée invalide, attendu : {expected}"),
        }
    }
}

impl Error for ElectricError {}
