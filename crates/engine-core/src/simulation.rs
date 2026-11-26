use crate::quantities::{Energy, Force, Time};
use crate::{ForceModel, Particle, SimulationError, semi_implicit_euler};

/// Possède l'état courant, compte les pas et les valide.
#[derive(Debug)]
pub struct Simulation {
    particle: Particle,
    forces: Vec<Box<dyn ForceModel>>,
    time_step: Time,
    step: u64,
}

impl Simulation {
    /// Démarre à `t = 0 s` avec un pas fixe et les modèles de force actifs.
    /// Une liste vide donne un mouvement libre.
    pub fn new(
        particle: Particle,
        forces: Vec<Box<dyn ForceModel>>,
        time_step: Time,
    ) -> Result<Self, SimulationError> {
        if !(time_step.0.is_finite() && time_step.0 > 0.0) {
            return Err(SimulationError::InvalidTimeStep(time_step.0));
        }
        Ok(Self {
            particle,
            forces,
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

        let time = self.time();
        let total: Force = self
            .forces
            .iter()
            .map(|model| model.force(&self.particle, time))
            .sum();
        let mass = self.particle.mass();
        let (position, velocity) = semi_implicit_euler(
            self.particle.position(),
            self.particle.velocity(),
            total / mass,
            self.time_step,
        );

        if !(step as f64 * self.time_step.0).is_finite() {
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

    /// Temps simulé `n × h`, sans accumulation d'additions.
    pub fn time(&self) -> Time {
        Time(self.step as f64 * self.time_step.0)
    }

    /// Énergie cinétique plus les énergies potentielles que les modèles actifs
    /// définissent. Ce n'est un bilan complet que si tous en définissent une.
    pub fn mechanical_energy(&self) -> Energy {
        self.forces
            .iter()
            .filter_map(|model| model.potential_energy(&self.particle))
            .fold(self.particle.kinetic_energy(), |total, energy| {
                total + energy
            })
    }
}
