//! Erreurs de la crate.

use std::fmt;

/// Entrée refusée ; rien n'est modifié.
#[derive(Debug, Clone, PartialEq)]
pub enum OpticsError {
    /// Une propriété optique est hors de son domaine.
    InvalidProperty(&'static str),
    /// La forme n'a pas de surface calculable, ou sa pose est invalide.
    InvalidBody(&'static str),
    /// Une source ou une donnée de calcul est invalide.
    InvalidInput(&'static str),
}

impl fmt::Display for OpticsError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidProperty(why) => write!(f, "propriété optique invalide : {why}"),
            Self::InvalidBody(why) => write!(f, "corps invalide : {why}"),
            Self::InvalidInput(why) => write!(f, "donnée invalide : {why}"),
        }
    }
}

impl std::error::Error for OpticsError {}
