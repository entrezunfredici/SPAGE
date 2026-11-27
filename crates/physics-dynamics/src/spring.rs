use std::ops::Mul;

use engine_core::quantities::{Displacement, Energy, Force, Position, Time};
use engine_core::{BodyState, ForceModel, SimulationError};

/// Raideur d'un ressort en N/m.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Stiffness(pub f64);

/// Loi de Hooke : la force s'oppose à l'écart.
impl Mul<Displacement> for Stiffness {
    type Output = Force;
    fn mul(self, displacement: Displacement) -> Force {
        Force(displacement.0 * -self.0)
    }
}

/// Ressort linéaire isotrope, sans masse ni longueur à vide, fixé à un point :
/// `F = -k (r - ancrage)`.
#[derive(Debug, Clone, Copy)]
pub struct LinearSpring {
    anchor: Position,
    stiffness: Stiffness,
}

impl LinearSpring {
    /// La raideur doit être finie et strictement positive.
    pub fn new(anchor: Position, stiffness: Stiffness) -> Result<Self, SimulationError> {
        if !anchor.0.is_finite() {
            return Err(SimulationError::NonFiniteInput("ancrage"));
        }
        if !(stiffness.0.is_finite() && stiffness.0 > 0.0) {
            return Err(SimulationError::InvalidParameter("raideur", stiffness.0));
        }
        Ok(Self { anchor, stiffness })
    }
}

impl ForceModel for LinearSpring {
    fn force(&self, body: &BodyState<'_>, _time: Time) -> Force {
        self.stiffness * (body.particle.position() - self.anchor)
    }

    /// `½ k |r - ancrage|²`.
    fn potential_energy(&self, body: &BodyState<'_>) -> Option<Energy> {
        let extension = body.particle.position() - self.anchor;
        Some(Energy(
            0.5 * self.stiffness.0 * extension.0.length_squared(),
        ))
    }
}
