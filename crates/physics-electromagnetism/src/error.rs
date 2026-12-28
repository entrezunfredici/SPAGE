use std::{error::Error, fmt};

/// Calcul refusé.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ElectricError {
    /// Ce qui était attendu.
    InvalidInput(&'static str),
    /// Résistances trop inégales pour que les courants soient fiables.
    Singular,
}

impl fmt::Display for ElectricError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidInput(expected) => write!(f, "entrée invalide, attendu : {expected}"),
            Self::Singular => write!(f, "réseau impossible à résoudre"),
        }
    }
}

impl Error for ElectricError {}
