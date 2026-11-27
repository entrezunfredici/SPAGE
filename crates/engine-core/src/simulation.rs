use crate::quantities::{Acceleration, Energy, Force, Mass, Time};
use crate::world::World;
use crate::{BodyId, ForceModel, Integrator, Particle, SimulationError};

type Models = Vec<Box<dyn ForceModel>>;

/// Possède les corps, compte les pas et les valide.
///
/// Chaque corps subit les champs communs, puis ses propres modèles. Les corps
/// n'interagissent pas encore entre eux.
#[derive(Debug)]
pub struct Simulation {
    world: World,
    first: BodyId,
    /// Modèles propres à chaque corps, dans l'ordre des identifiants.
    loads: Vec<Models>,
    /// Lois qui agissent sur tous les corps.
    fields: Models,
    time_step: Time,
    integrator: Integrator,
    step: u64,
}

impl Simulation {
    /// Démarre à `t = 0 s` avec un pas fixe, un premier corps et ses modèles de
    /// force. Une liste vide donne un mouvement libre.
    pub fn new(
        particle: Particle,
        forces: Vec<Box<dyn ForceModel>>,
        time_step: Time,
    ) -> Result<Self, SimulationError> {
        if !(time_step.0.is_finite() && time_step.0 > 0.0) {
            return Err(SimulationError::InvalidTimeStep(time_step.0));
        }
        let mut world = World::new();
        let first = world.spawn(particle);
        Ok(Self {
            world,
            first,
            loads: vec![forces],
            fields: Vec::new(),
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

    /// Ajoute un corps entre deux pas, avec ses modèles propres.
    pub fn add_body(&mut self, particle: Particle, forces: Vec<Box<dyn ForceModel>>) -> BodyId {
        let id = self.world.spawn(particle);
        self.loads.push(forces);
        id
    }

    /// Ajoute une loi qui agit sur tous les corps, présents et futurs.
    pub fn add_field(&mut self, field: Box<dyn ForceModel>) {
        self.fields.push(field);
    }

    /// Avance tous les corps d'un pas.
    ///
    /// Le pas est tout ou rien : si un seul corps échoue, aucun n'est modifié et
    /// le compteur ne change pas.
    pub fn advance(&mut self) -> Result<(), SimulationError> {
        let step = self
            .step
            .checked_add(1)
            .ok_or(SimulationError::StepCountOverflow)?;
        if !(step as f64 * self.time_step.0).is_finite() {
            return Err(SimulationError::NonFiniteStep(step));
        }

        // Calculer tous les nouveaux états avant d'en écrire un seul.
        let next = self
            .world
            .ids()
            .map(|id| Ok((id, self.next_state(id, step)?)))
            .collect::<Result<Vec<_>, SimulationError>>()?;
        for (id, particle) in next {
            self.world.set_particle(id, particle);
        }
        self.step = step;
        Ok(())
    }

    fn next_state(&self, id: BodyId, step: u64) -> Result<Particle, SimulationError> {
        let current = self.state(id);
        let mass = current.mass();
        let (position, velocity) = self.integrator.step(
            current.position(),
            current.velocity(),
            self.time(),
            self.time_step,
            |position, velocity, time| {
                let state = Particle::new(position, velocity, mass)
                    .map_err(|_| SimulationError::NonFiniteStep(step))?;
                self.acceleration(id, &state, time, step)
            },
        )?;
        Particle::new(position, velocity, mass).map_err(|_| SimulationError::NonFiniteStep(step))
    }

    /// Champs communs puis modèles propres au corps.
    fn models(&self, id: BodyId) -> impl Iterator<Item = &dyn ForceModel> {
        self.fields
            .iter()
            .chain(&self.loads[id.index()])
            .map(Box::as_ref)
    }

    /// `ΣF / (m + Σ m_a)` pour un état, après contrôle des domaines de validité.
    fn acceleration(
        &self,
        id: BodyId,
        state: &Particle,
        time: Time,
        step: u64,
    ) -> Result<Acceleration, SimulationError> {
        // Aucune force n'est évaluée hors du domaine de son modèle.
        for model in self.models(id) {
            model
                .check_validity(state)
                .map_err(|limit| SimulationError::OutOfValidity(step, limit))?;
        }
        let total: Force = self.models(id).map(|model| model.force(state, time)).sum();
        Ok(total / self.inertia_of(id, state))
    }

    fn inertia_of(&self, id: BodyId, state: &Particle) -> Mass {
        self.models(id)
            .map(|model| model.added_mass(state))
            .fold(state.mass(), |total, added| total + added)
    }

    fn energy_of(&self, id: BodyId) -> Energy {
        let state = self.state(id);
        let speed_squared = state.velocity().0.length_squared();
        let kinetic = Energy(0.5 * self.inertia_of(id, &state).0 * speed_squared);
        self.models(id)
            .filter_map(|model| model.potential_energy(&state))
            .fold(kinetic, |total, energy| total + energy)
    }

    /// État d'un identifiant issu de ce monde.
    fn state(&self, id: BodyId) -> Particle {
        self.world
            .particle(id)
            .expect("identifiant délivré par ce monde")
    }

    /// Identifiants des corps, dans l'ordre de création.
    pub fn bodies(&self) -> impl Iterator<Item = BodyId> + use<> {
        self.world.ids()
    }

    /// État courant d'un corps, ou `None` si l'identifiant est inconnu.
    pub fn body(&self, id: BodyId) -> Option<Particle> {
        self.world.particle(id)
    }

    /// Premier corps créé : celui passé à [`Simulation::new`].
    pub fn particle(&self) -> Particle {
        self.state(self.first)
    }

    /// Masse du premier corps augmentée des masses ajoutées par ses modèles.
    pub fn inertia(&self) -> Mass {
        self.inertia_of(self.first, &self.particle())
    }

    /// Indice de l'état courant.
    pub fn step(&self) -> u64 {
        self.step
    }

    /// Temps simulé `n × h`, sans accumulation d'additions.
    pub fn time(&self) -> Time {
        Time(self.step as f64 * self.time_step.0)
    }

    /// Somme, sur tous les corps, de l'énergie cinétique (masses ajoutées
    /// comprises) et des énergies potentielles que les modèles définissent. Ce
    /// n'est un bilan complet que si tous en définissent une.
    pub fn mechanical_energy(&self) -> Energy {
        let mut ids = self.world.ids();
        let first = ids.next().map_or(Energy(0.0), |id| self.energy_of(id));
        ids.fold(first, |total, id| total + self.energy_of(id))
    }
}
