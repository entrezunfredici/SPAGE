use std::{error::Error, fmt};

/// Calcul refusé.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ChemistryError {
    /// Ce qui était attendu.
    InvalidInput(&'static str),
    /// La réaction crée ou détruit des atomes.
    Unbalanced,
    /// Le calcul n'a pas convergé, ou sort du domaine des données.
    NotFound,
}

impl fmt::Display for ChemistryError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidInput(expected) => write!(f, "entrée invalide, attendu : {expected}"),
            Self::Unbalanced => write!(f, "réaction qui ne conserve pas les atomes"),
            Self::NotFound => write!(f, "état introuvable dans le domaine des données"),
        }
    }
}

impl Error for ChemistryError {}
