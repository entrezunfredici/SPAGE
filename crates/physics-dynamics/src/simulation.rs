use glam::DVec3;

use crate::{Particle, SimulationError, semi_implicit_euler};

/// Noyau de la V0.1 : possède l'état courant, compte les pas et les valide.
#[derive(Debug, Clone)]
pub struct Simulation {
    particle: Particle,
    gravity: DVec3,
    time_step: f64,
    step: u64,
}

impl Simulation {
    /// Démarre à `t = 0 s`. `gravity` est le champ uniforme en m/s², par exemple
    /// `(0, 0, -9.81)`, et `time_step` le pas fixe en secondes.
    pub fn new(
        particle: Particle,
        gravity: DVec3,
        time_step: f64,
    ) -> Result<Self, SimulationError> {
        if !(time_step.is_finite() && time_step > 0.0) {
            return Err(SimulationError::InvalidTimeStep(time_step));
        }
        if !gravity.is_finite() {
            return Err(SimulationError::NonFiniteInput("gravité"));
        }
        Ok(Self {
            particle,
            gravity,
            time_step,
            step: 0,
        })
    }

    /// Avance d'un pas. En cas d'erreur, l'état et le compteur sont inchangés.
    pub fn advance(&mut self) -> Result<(), SimulationError> {
        let step = self
            .step
            .checked_add(1)
            .ok_or(SimulationError::StepCountOverflow)?;

        let mass = self.particle.mass();
        let force = self.gravity * mass;
        let (position, velocity) = semi_implicit_euler(
            self.particle.position(),
            self.particle.velocity(),
            force / mass,
            self.time_step,
        );

        if !(step as f64 * self.time_step).is_finite() {
            return Err(SimulationError::NonFiniteStep(step));
        }
        self.particle = Particle::new(position, velocity, mass)
            .map_err(|_| SimulationError::NonFiniteStep(step))?;
        self.step = step;
        Ok(())
    }

    /// Particule dans l'état courant.
    pub fn particle(&self) -> &Particle {
        &self.particle
    }

    /// Indice de l'état courant.
    pub fn step(&self) -> u64 {
        self.step
    }

    /// Temps simulé `n × h` en secondes, sans accumulation d'additions.
    pub fn time(&self) -> f64 {
        self.step as f64 * self.time_step
    }
}
