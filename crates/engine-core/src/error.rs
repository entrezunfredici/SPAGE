use std::fmt;

use crate::BodyId;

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
    /// Le pas visant l'indice donné produirait une valeur non finie pour ce corps.
    NonFiniteStep(u64, BodyId),
    /// Le compteur de pas ne peut plus avancer.
    StepCountOverflow,
    /// Au pas visant l'indice donné, un modèle de ce corps sort de son domaine.
    OutOfValidity(u64, BodyId, &'static str),
    /// Association impossible de modèles, de forme ou de corps.
    IncompatibleModel(&'static str),
    /// Point de sauvegarde antérieur à un changement de configuration.
    StaleCheckpoint,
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
            Self::NonFiniteStep(step, body) => {
                let body = body.index();
                write!(f, "pas {step}, corps {body} : valeur non finie")
            }
            Self::StepCountOverflow => write!(f, "compteur de pas saturé"),
            Self::OutOfValidity(step, body, limit) => {
                let body = body.index();
                write!(
                    f,
                    "pas {step}, corps {body} hors du domaine de validité : {limit}"
                )
            }
            Self::IncompatibleModel(reason) => write!(f, "association impossible : {reason}"),
            Self::StaleCheckpoint => {
                write!(
                    f,
                    "point de sauvegarde antérieur à un changement de configuration"
                )
            }
        }
    }
}

impl std::error::Error for SimulationError {}
