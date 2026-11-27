use crate::quantities::{Acceleration, Energy, Force, Mass, Time};
use crate::{ForceModel, Integrator, Particle, SimulationError};

/// Possède l'état courant, compte les pas et les valide.
#[derive(Debug)]
pub struct Simulation {
    particle: Particle,
    forces: Vec<Box<dyn ForceModel>>,
    time_step: Time,
    integrator: Integrator,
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
            integrator: Integrator::default(),
            step: 0,
        })
    }

    /// Choisit la méthode d'intégration (Euler semi-implicite par défaut).
    pub fn with_integrator(mut self, integrator: Integrator) -> Self {
        self.integrator = integrator;
        self
    }

    /// Avance d'un pas. En cas d'erreur, l'état et le compteur sont inchangés.
    pub fn advance(&mut self) -> Result<(), SimulationError> {
        let step = self
            .step
            .checked_add(1)
            .ok_or(SimulationError::StepCountOverflow)?;
        if !(step as f64 * self.time_step.0).is_finite() {
            return Err(SimulationError::NonFiniteStep(step));
        }

        let mass = self.particle.mass();
        let (position, velocity) = self.integrator.step(
            self.particle.position(),
            self.particle.velocity(),
            self.time(),
            self.time_step,
            |position, velocity, time| {
                let state = Particle::new(position, velocity, mass)
                    .map_err(|_| SimulationError::NonFiniteStep(step))?;
                self.acceleration(&state, time, step)
            },
        )?;

        self.particle = Particle::new(position, velocity, mass)
            .map_err(|_| SimulationError::NonFiniteStep(step))?;
        self.step = step;
        Ok(())
    }

    /// `ΣF / (m + Σ m_a)` pour un état, après contrôle des domaines de validité.
    fn acceleration(
        &self,
        state: &Particle,
        time: Time,
        step: u64,
    ) -> Result<Acceleration, SimulationError> {
        // Aucune force n'est évaluée hors du domaine de son modèle.
        for model in &self.forces {
            model
                .check_validity(state)
                .map_err(|limit| SimulationError::OutOfValidity(step, limit))?;
        }
        let total: Force = self
            .forces
            .iter()
            .map(|model| model.force(state, time))
            .sum();
        Ok(total / self.inertia_of(state))
    }

    fn inertia_of(&self, state: &Particle) -> Mass {
        self.forces
            .iter()
            .map(|model| model.added_mass(state))
            .fold(state.mass(), |total, added| total + added)
    }

    /// Masse de la particule augmentée des masses ajoutées par les modèles.
    pub fn inertia(&self) -> Mass {
        self.inertia_of(&self.particle)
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

    /// Énergie cinétique (masses ajoutées comprises) plus les énergies
    /// potentielles que les modèles actifs définissent. Ce n'est un bilan complet que si tous en définissent une.
    pub fn mechanical_energy(&self) -> Energy {
        let speed_squared = self.particle.velocity().0.length_squared();
        let kinetic = Energy(0.5 * self.inertia().0 * speed_squared);
        self.forces
            .iter()
            .filter_map(|model| model.potential_energy(&self.particle))
            .fold(kinetic, |total, energy| total + energy)
    }
}
