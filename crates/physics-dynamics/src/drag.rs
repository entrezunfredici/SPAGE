//! Traînée quadratique dans un fluide au repos.
//! Voir `.agents/knowledge/physics/mechanics/drag.md`.

use std::ops::Mul;

use engine_core::quantities::{Force, Time, Velocity};
use engine_core::{BodyState, ForceModel, SimulationError};

/// Coefficient de traînée quadratique `c` en kg/m.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct QuadraticDragCoefficient(pub f64);

/// `F = -c |v| v`.
impl Mul<Velocity> for QuadraticDragCoefficient {
    type Output = Force;
    fn mul(self, velocity: Velocity) -> Force {
        Force(velocity.0 * (-self.0 * velocity.0.length()))
    }
}

/// Traînée proportionnelle au carré de la vitesse, opposée au mouvement.
#[derive(Debug, Clone, Copy)]
pub struct QuadraticDrag {
    coefficient: QuadraticDragCoefficient,
}

impl QuadraticDrag {
    /// Le coefficient doit être fini et strictement positif.
    pub fn new(coefficient: QuadraticDragCoefficient) -> Result<Self, SimulationError> {
        let value = coefficient.0;
        if !(value.is_finite() && value > 0.0) {
            return Err(SimulationError::InvalidParameter(
                "coefficient de traînée quadratique",
                value,
            ));
        }
        Ok(Self { coefficient })
    }
}

// La traînée dissipe de l'énergie : pas d'énergie potentielle.
impl ForceModel for QuadraticDrag {
    fn force(&self, body: &BodyState<'_>, _time: Time) -> Force {
        self.coefficient * body.particle.velocity()
    }
}
