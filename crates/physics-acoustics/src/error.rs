use std::{error::Error, fmt};

/// Donnée refusée par le calcul du son.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AcousticsError {
    /// Une propriété du matériau est hors de son domaine.
    InvalidMaterial(&'static str),
    /// Le maillage n'enferme pas de volume, ou ses modes ne sont pas calculables.
    InvalidShape(&'static str),
}

impl fmt::Display for AcousticsError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidMaterial(why) => write!(f, "matériau invalide : {why}"),
            Self::InvalidShape(why) => write!(f, "forme invalide : {why}"),
        }
    }
}

impl Error for AcousticsError {}
