use engine_core::quantities::{Acceleration, Energy, Force, Position, Time};
use engine_core::{ForceModel, Particle, SimulationError};

/// Champ de gravité uniforme : `F = m g`.
#[derive(Debug, Clone, Copy)]
pub struct UniformGravity {
    field: Acceleration,
}

impl UniformGravity {
    /// `field` en m/s², par exemple `(0, 0, -9.81)`.
    pub fn new(field: Acceleration) -> Result<Self, SimulationError> {
        if !field.0.is_finite() {
            return Err(SimulationError::NonFiniteInput("gravité"));
        }
        Ok(Self { field })
    }
}

impl ForceModel for UniformGravity {
    fn force(&self, particle: &Particle, _time: Time) -> Force {
        particle.mass() * self.field
    }

    /// `-m g · r`, nulle à l'origine du repère.
    fn potential_energy(&self, particle: &Particle) -> Option<Energy> {
        let Position(r) = particle.position();
        Some(Energy(-particle.mass().0 * self.field.0.dot(r)))
    }
}
