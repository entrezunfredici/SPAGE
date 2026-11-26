use glam::DVec3;

use crate::SimulationError;

/// Particule ponctuelle de masse constante.
///
/// Invariant : la masse est finie et strictement positive, la position et la
/// vitesse sont finies.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Particle {
    position: DVec3,
    velocity: DVec3,
    mass: f64,
}

impl Particle {
    /// Crée une particule : position en m, vitesse en m/s, masse en kg.
    pub fn new(position: DVec3, velocity: DVec3, mass: f64) -> Result<Self, SimulationError> {
        if !(mass.is_finite() && mass > 0.0) {
            return Err(SimulationError::InvalidMass(mass));
        }
        if !position.is_finite() {
            return Err(SimulationError::NonFiniteInput("position"));
        }
        if !velocity.is_finite() {
            return Err(SimulationError::NonFiniteInput("vitesse"));
        }
        Ok(Self {
            position,
            velocity,
            mass,
        })
    }

    /// Position en mètres.
    pub fn position(&self) -> DVec3 {
        self.position
    }

    /// Vitesse en m/s.
    pub fn velocity(&self) -> DVec3 {
        self.velocity
    }

    /// Masse en kilogrammes.
    pub fn mass(&self) -> f64 {
        self.mass
    }
}
