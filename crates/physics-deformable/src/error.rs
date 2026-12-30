//! Erreurs de la crate.

use std::fmt;

/// Entrée invalide ou calcul qui échoue.
#[derive(Debug, Clone, PartialEq)]
pub enum DeformableError {
    /// Un paramètre de matériau est hors de son domaine.
    InvalidMaterial(&'static str),
    /// Le maillage est invalide (indice, élément dégénéré, valeur non finie).
    InvalidMesh(&'static str),
    /// Une donnée de calcul est invalide (longueur, valeur non finie).
    InvalidInput(&'static str),
    /// Un élément de l'équilibre trouvé est retourné ou plat (déterminant du gradient de
    /// déformation `≤ 0`), ou sa déformation n'est pas finie. Un pas de temps, lui, accepte
    /// un élément retourné : ses forces le redressent (voir [`crate::Solid::inverted`]).
    InvertedElement(usize),
    /// Le solveur n'a pas atteint la précision demandée.
    NotConverged(&'static str),
}

impl fmt::Display for DeformableError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidMaterial(why) => write!(f, "matériau invalide : {why}"),
            Self::InvalidMesh(why) => write!(f, "maillage invalide : {why}"),
            Self::InvalidInput(why) => write!(f, "donnée invalide : {why}"),
            Self::InvertedElement(index) => write!(f, "élément {index} inversé ou écrasé"),
            Self::NotConverged(what) => write!(f, "{what} : précision non atteinte"),
        }
    }
}

impl std::error::Error for DeformableError {}
