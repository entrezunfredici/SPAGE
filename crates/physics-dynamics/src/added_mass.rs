//! Masse ajoutée d'une sphère entièrement immergée.
//! Voir `.agents/knowledge/physics/mechanics/buoyancy.md`.

use engine_core::quantities::{Force, Mass, Time};
use engine_core::{BodyState, DVec3, ForceModel, Medium, Shape, SimulationError};

use crate::{Density, shapes};

/// Fluide entraîné par une sphère qui accélère : `m_a = ½ ρ V`.
///
/// N'exerce aucune force : le noyau ajoute `m_a` à l'inertie.
#[derive(Debug, Clone, Copy)]
pub struct SphereAddedMass {
    density: Density,
}

impl SphereAddedMass {
    /// `density` est celle du fluide.
    pub fn new(density: Density) -> Result<Self, SimulationError> {
        if !(density.0.is_finite() && density.0 > 0.0) {
            return Err(SimulationError::InvalidParameter(
                "masse volumique du fluide",
                density.0,
            ));
        }
        Ok(Self { density })
    }
}

impl ForceModel for SphereAddedMass {
    fn force(&self, _body: &BodyState<'_>, _time: Time) -> Force {
        Force(DVec3::ZERO)
    }

    fn added_mass(&self, body: &BodyState<'_>) -> Mass {
        Mass(0.5 * self.density.0 * shapes::volume(body))
    }

    fn medium(&self) -> Option<Medium> {
        Some(Medium::FullyImmersed)
    }

    fn check_shape(&self, shape: Option<&dyn Shape>) -> Result<(), &'static str> {
        shapes::require_sphere(shape)
    }
}
