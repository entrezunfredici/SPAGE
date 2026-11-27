//! Masse ajoutée d'une sphère entièrement immergée.
//! Voir `.agents/knowledge/physics/mechanics/buoyancy.md`.

use std::f64::consts::PI;

use engine_core::quantities::{Force, Mass, Time};
use engine_core::{DVec3, ForceModel, Particle, SimulationError};

use crate::{Density, Diameter};

/// Fluide entraîné par une sphère qui accélère : `m_a = ½ ρ V`.
///
/// N'exerce aucune force : le noyau ajoute `m_a` à l'inertie.
#[derive(Debug, Clone, Copy)]
pub struct SphereAddedMass {
    added: Mass,
}

impl SphereAddedMass {
    /// `density` est celle du fluide.
    pub fn new(density: Density, diameter: Diameter) -> Result<Self, SimulationError> {
        for (name, value) in [
            ("masse volumique du fluide", density.0),
            ("diamètre", diameter.0),
        ] {
            if !(value.is_finite() && value > 0.0) {
                return Err(SimulationError::InvalidParameter(name, value));
            }
        }
        let volume = PI / 6.0 * diameter.0.powi(3);
        Ok(Self {
            added: Mass(0.5 * density.0 * volume),
        })
    }
}

impl ForceModel for SphereAddedMass {
    fn force(&self, _particle: &Particle, _time: Time) -> Force {
        Force(DVec3::ZERO)
    }

    fn added_mass(&self, _particle: &Particle) -> Mass {
        self.added
    }
}
