use std::fmt::Debug;

use crate::Particle;
use crate::quantities::{Energy, Force, Mass, Time};

/// Contrat d'une loi de force apportée par un domaine.
///
/// Les modèles actifs s'additionnent : aucun n'en remplace un autre.
pub trait ForceModel: Debug {
    /// Force exercée sur la particule à l'instant donné.
    fn force(&self, particle: &Particle, time: Time) -> Force;

    /// Inertie que le modèle ajoute à celle de la particule, sans ajouter de
    /// poids (fluide entraîné, par exemple). Nulle par défaut.
    fn added_mass(&self, _particle: &Particle) -> Mass {
        Mass(0.0)
    }

    /// Indique si le modèle s'applique à cet état ; sinon, nomme la limite
    /// franchie. Par défaut, un modèle ne déclare pas de limite.
    fn check_validity(&self, _particle: &Particle) -> Result<(), &'static str> {
        Ok(())
    }

    /// Énergie potentielle associée. `None` pour un modèle qui n'en définit pas.
    fn potential_energy(&self, _particle: &Particle) -> Option<Energy> {
        None
    }
}
