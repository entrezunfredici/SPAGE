use std::fmt::Debug;

use crate::Particle;
use crate::quantities::{Energy, Force, Time};

/// Contrat d'une loi de force apportée par un domaine.
///
/// Les modèles actifs s'additionnent : aucun n'en remplace un autre.
pub trait ForceModel: Debug {
    /// Force exercée sur la particule à l'instant donné.
    fn force(&self, particle: &Particle, time: Time) -> Force;

    /// Énergie potentielle associée. `None` pour un modèle qui n'en définit pas.
    fn potential_energy(&self, _particle: &Particle) -> Option<Energy> {
        None
    }
}
