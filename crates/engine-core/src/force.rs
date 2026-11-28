use std::fmt::Debug;

use glam::{DQuat, DVec3};

use crate::quantities::{Energy, Force, Mass, Time};
use crate::{Particle, Shape};

/// Milieu que suppose un modèle. Deux milieux différents ne se cumulent pas.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Medium {
    /// Corps entièrement immergé.
    FullyImmersed,
    /// Corps près d'une surface libre.
    FreeSurface,
}

/// Ce qu'une loi peut connaître d'un corps : son état et sa forme.
#[derive(Debug, Clone, Copy)]
pub struct BodyState<'a> {
    /// État de translation.
    pub particle: Particle,
    /// Forme, d'où les lois tirent leurs dimensions. `None` pour un point.
    pub shape: Option<&'a dyn Shape>,
    /// Orientation ; identité pour un corps qui ne tourne pas.
    pub orientation: DQuat,
    /// Vitesse angulaire en rad/s, dans le repère du monde.
    pub angular_velocity: DVec3,
}

impl<'a> BodyState<'a> {
    /// Corps sans forme.
    pub fn point(particle: Particle) -> Self {
        Self {
            particle,
            shape: None,
            orientation: DQuat::IDENTITY,
            angular_velocity: DVec3::ZERO,
        }
    }

    /// Corps ayant cette forme.
    pub fn shaped(particle: Particle, shape: &'a dyn Shape) -> Self {
        Self {
            shape: Some(shape),
            ..Self::point(particle)
        }
    }
}

/// Contrat d'une loi de force apportée par un domaine.
///
/// Les modèles actifs s'additionnent : aucun n'en remplace un autre. Un modèle
/// doit pouvoir changer de fil avec la simulation qui le porte.
pub trait ForceModel: Debug + Send {
    /// Force exercée sur le corps à l'instant donné. N'est appelée qu'après
    /// [`ForceModel::check_shape`] et [`ForceModel::check_validity`].
    fn force(&self, body: &BodyState<'_>, time: Time) -> Force;

    /// Couple autour du centre de masse en N·m, dans le repère du monde. Nul
    /// par défaut : une force appliquée au centre ne fait pas tourner.
    fn torque(&self, _body: &BodyState<'_>, _time: Time) -> DVec3 {
        DVec3::ZERO
    }

    /// Milieu supposé par le modèle, s'il en suppose un.
    fn medium(&self) -> Option<Medium> {
        None
    }

    /// Refuse une forme dont le modèle ne peut pas tirer ses dimensions. `None`
    /// désigne un corps sans forme, accepté par défaut.
    fn check_shape(&self, _shape: Option<&dyn Shape>) -> Result<(), &'static str> {
        Ok(())
    }

    /// Inertie que le modèle ajoute à celle de la particule, sans ajouter de
    /// poids (fluide entraîné, par exemple). Nulle par défaut.
    fn added_mass(&self, _body: &BodyState<'_>) -> Mass {
        Mass(0.0)
    }

    /// Indique si le modèle s'applique à cet état ; sinon, nomme la limite
    /// franchie. Par défaut, un modèle ne déclare pas de limite.
    fn check_validity(&self, _body: &BodyState<'_>) -> Result<(), &'static str> {
        Ok(())
    }

    /// Énergie potentielle associée. `None` pour un modèle qui n'en définit pas.
    fn potential_energy(&self, _body: &BodyState<'_>) -> Option<Energy> {
        None
    }
}
