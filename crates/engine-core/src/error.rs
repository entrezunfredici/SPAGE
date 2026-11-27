use std::fmt;

/// Entrée refusée ou pas de simulation impossible.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SimulationError {
    /// La masse (kg) doit être finie et strictement positive.
    InvalidMass(f64),
    /// Le pas de temps (s) doit être fini et strictement positif.
    InvalidTimeStep(f64),
    /// Paramètre de modèle hors de son domaine : nom et valeur.
    InvalidParameter(&'static str, f64),
    /// La grandeur nommée contient une valeur infinie ou `NaN`.
    NonFiniteInput(&'static str),
    /// Le pas visant l'indice donné produirait une valeur non finie.
    NonFiniteStep(u64),
    /// Le compteur de pas ne peut plus avancer.
    StepCountOverflow,
    /// Un modèle sort de son domaine de validité au pas visant l'indice donné.
    OutOfValidity(u64, &'static str),
}

impl fmt::Display for SimulationError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidMass(mass) => {
                write!(f, "masse invalide : {mass} kg (attendu : finie et > 0)")
            }
            Self::InvalidTimeStep(dt) => {
                write!(f, "pas de temps invalide : {dt} s (attendu : fini et > 0)")
            }
            Self::InvalidParameter(name, value) => {
                write!(f, "paramètre invalide : {name} = {value}")
            }
            Self::NonFiniteInput(name) => write!(f, "valeur non finie : {name}"),
            Self::NonFiniteStep(step) => {
                write!(f, "le pas {step} produirait une valeur non finie")
            }
            Self::StepCountOverflow => write!(f, "compteur de pas saturé"),
            Self::OutOfValidity(step, limit) => {
                write!(f, "pas {step} hors du domaine de validité : {limit}")
            }
        }
    }
}

impl std::error::Error for SimulationError {}
