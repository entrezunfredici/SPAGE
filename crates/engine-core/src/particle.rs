use crate::SimulationError;
use crate::quantities::{Energy, Mass, Position, Velocity};

/// Particule ponctuelle de masse constante.
///
/// Invariant : la masse est finie et strictement positive, la position et la
/// vitesse sont finies.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Particle {
    position: Position,
    velocity: Velocity,
    mass: Mass,
}

impl Particle {
    /// Crée une particule après validation.
    pub fn new(
        position: Position,
        velocity: Velocity,
        mass: Mass,
    ) -> Result<Self, SimulationError> {
        if !(mass.0.is_finite() && mass.0 > 0.0) {
            return Err(SimulationError::InvalidMass(mass.0));
        }
        if !position.0.is_finite() {
            return Err(SimulationError::NonFiniteInput("position"));
        }
        if !velocity.0.is_finite() {
            return Err(SimulationError::NonFiniteInput("vitesse"));
        }
        Ok(Self {
            position,
            velocity,
            mass,
        })
    }

    /// Reconstruit une particule à partir de valeurs déjà validées par
    /// [`Particle::new`] puis conservées sans modification.
    pub(crate) fn from_validated(position: Position, velocity: Velocity, mass: Mass) -> Self {
        Self {
            position,
            velocity,
            mass,
        }
    }

    /// Position courante.
    pub fn position(&self) -> Position {
        self.position
    }

    /// Vitesse courante.
    pub fn velocity(&self) -> Velocity {
        self.velocity
    }

    /// Masse.
    pub fn mass(&self) -> Mass {
        self.mass
    }

    /// Énergie cinétique newtonienne `½ m v²`.
    pub fn kinetic_energy(&self) -> Energy {
        Energy(0.5 * self.mass.0 * self.velocity.0.length_squared())
    }
}
