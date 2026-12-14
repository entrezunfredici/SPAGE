//! Couplage d'un solide déformable avec les corps rigides d'une [`Simulation`].
//!
//! Le solide ([`physics_deformable::Solid`]) ne connaît pas la simulation, et la
//! simulation ne connaît pas le solide : cette crate les relie, dans un seul sens
//! de dépendance. À chaque pas, [`Coupling::advance`] :
//!
//! 1. lit la pose et les vitesses des corps inscrits dans la simulation ;
//! 2. avance le solide avec ces corps comme surfaces mobiles
//!    ([`physics_deformable::Solid::step_with_bodies`]) : le point fixe sur leurs
//!    vitesses donne l'impulsion que le solide leur transmet ;
//! 3. donne cette impulsion aux corps de la simulation ;
//! 4. avance la simulation, qui applique ses propres lois et contacts.
//!
//! **La simulation doit utiliser `Integrator::SemiImplicitEuler`** (sinon `advance` refuse) (`v₁ = v₀ + h a`,
//! `r₁ = r₀ + h v₁`), qui avance le corps comme le solide l'a supposé (`r₁ = r₀ + h v₁`).
//! Avec Verlet vitesse (défaut), la position avance de `v₀ h + ½ a h²` : un corps
//! au repos sur le solide est soulevé de `½ g h²` par pas (mesuré : compression
//! de `3,6e-4 m` au lieu de `4,95e-4 m`).
//!
//! La charge extérieure donnée à l'inscription d'un corps (son poids, par
//! exemple) doit être celle que la simulation lui applique : le solide s'en sert
//! pour que le corps pèse sur lui pendant le pas. Elle doit compter le poids que
//! le corps porte (autres corps posés dessus) : le solide ne voit pas ces corps, et
//! un pas de retard sur ce poids double la compression (mesuré).

use engine_core::{BodyId, DVec3, Integrator, Simulation, SimulationError};
use physics_deformable::{DeformableError, Obstacle, Piece, RigidBody, Scheme, Solid, State};

/// Erreur d'un pas couplé.
#[derive(Debug, Clone, PartialEq)]
pub enum CouplingError {
    /// Erreur du solide déformable.
    Solid(DeformableError),
    /// Erreur de la simulation.
    Simulation(SimulationError),
    /// Corps inconnu de la simulation.
    Body(&'static str),
    /// La simulation n'utilise pas `Integrator::SemiImplicitEuler`.
    Integrator,
}

impl From<DeformableError> for CouplingError {
    fn from(error: DeformableError) -> Self {
        Self::Solid(error)
    }
}

impl From<SimulationError> for CouplingError {
    fn from(error: SimulationError) -> Self {
        Self::Simulation(error)
    }
}

#[derive(Debug, Clone, Copy)]
struct Coupled {
    id: BodyId,
    load: DVec3,
}

/// Un solide déformable et ses liens avec une simulation.
#[derive(Debug)]
pub struct Coupling {
    /// Solide.
    pub solid: Solid,
    /// État du solide (positions, vitesses).
    pub state: State,
    /// Charges extérieures sur chaque sommet (N), par exemple son poids.
    pub loads: Vec<DVec3>,
    /// Sommets bloqués et axes bloqués.
    pub fixed: Vec<(usize, [bool; 3])>,
    /// Obstacles fixes du monde, vus par le solide.
    pub obstacles: Vec<Obstacle>,
    /// Frottement de Coulomb entre le solide et les corps ou obstacles.
    pub friction: f64,
    /// Schéma d'intégration du solide.
    pub scheme: Scheme,
    /// Compter le poids porté : voir [`Self::carry_weight`].
    carry: bool,
    time_step: f64,
    bodies: Vec<Coupled>,
}

impl Coupling {
    /// Solide au repos de `state`, sans charge, avançant au pas `time_step` (s) :
    /// celui de la simulation.
    pub fn new(solid: Solid, state: State, time_step: f64) -> Self {
        let loads = vec![DVec3::ZERO; state.positions.len()];
        Self {
            solid,
            state,
            loads,
            fixed: Vec::new(),
            obstacles: Vec::new(),
            friction: 0.0,
            scheme: Scheme::BackwardEuler,
            carry: false,
            time_step,
            bodies: Vec::new(),
        }
    }

    /// Inscrit un corps de la simulation et la force extérieure constante que la
    /// simulation lui applique (N). Le solide voit la **forme du corps dans la
    /// simulation** (boules, capsules, cylindres et pavés, seuls ou assemblés) : elle est lue à chaque pas,
    /// et un corps d'une autre forme est refusé par `couple`.
    pub fn attach(&mut self, id: BodyId, load: DVec3) {
        self.bodies.push(Coupled { id, load });
    }

    /// Compte automatiquement le poids que porte chaque corps inscrit. À chaque pas,
    /// la charge donnée au solide ajoute à `load` les appuis (hors choc) que la
    /// simulation a mesurés au pas précédent entre ce corps et les **autres corps
    /// mobiles** : un corps posé dessus le charge de son poids, un corps qui le porte
    /// lui retire d'autant (le poids passe par ce dernier). Les corps fixes sont
    /// ignorés : le sol de la simulation est remplacé par le solide. `load` ne doit
    /// alors compter que le poids du corps lui-même.
    ///
    /// Limites : l'appui est celui du pas précédent (un retard d'un pas lors d'un
    /// changement brusque) ; un corps endormi (`Simulation::use_sleeping`) peut ne plus
    /// rapporter ses appuis, auquel cas le poids porté n'est plus compté.
    pub fn carry_weight(&mut self, enabled: bool) {
        self.carry = enabled;
    }

    /// Oublie tous les corps inscrits : pour un appelant dont les corps changent
    /// d'un pas à l'autre (pièces cassées ou ajoutées), qui les réinscrit.
    pub fn clear_bodies(&mut self) {
        self.bodies.clear();
    }

    /// Avance le solide puis la simulation d'un pas. Une erreur du solide laisse
    /// la simulation et le solide inchangés.
    pub fn advance(&mut self, simulation: &mut Simulation) -> Result<(), CouplingError> {
        self.couple(simulation)?;
        simulation.advance()?;
        Ok(())
    }

    /// Avance le solide d'un pas et donne leurs impulsions aux corps, **sans**
    /// avancer la simulation : pour un appelant qui l'avance lui-même (par
    /// exemple `Structures::step`, qui avance puis évalue les efforts). À appeler
    /// une fois par pas, juste avant d'avancer la simulation.
    pub fn couple(&mut self, simulation: &mut Simulation) -> Result<(), CouplingError> {
        if simulation.integrator() != Integrator::SemiImplicitEuler {
            return Err(CouplingError::Integrator);
        }
        let mut rigid = Vec::with_capacity(self.bodies.len());
        let mut loads = Vec::with_capacity(self.bodies.len());
        for coupled in &self.bodies {
            let mut load = coupled.load;
            if self.carry {
                for contact in simulation.contact_impulses() {
                    if contact.body == coupled.id
                        && !contact.impact
                        && simulation.body(contact.other.0).is_some()
                    {
                        load += contact.impulse / self.time_step;
                    }
                }
            }
            loads.push(load);
            let particle = simulation
                .body(coupled.id)
                .ok_or(CouplingError::Body("corps inconnu de la simulation"))?;
            let shape = simulation.shape(coupled.id);
            let pieces: Option<Vec<Piece>> = shape.as_ref().and_then(|shape| {
                shape.primitives().map(|list| {
                    list.into_iter()
                        .map(|(shape, offset, rotation)| Piece {
                            shape,
                            offset,
                            rotation,
                        })
                        .collect()
                })
            });
            let (Some(pieces), Some(properties)) = (
                pieces,
                shape.as_ref().and_then(|shape| shape.mass_properties()),
            ) else {
                return Err(CouplingError::Body(
                    "forme du corps : boules, capsules, cylindres et pavés seulement",
                ));
            };
            // Même tenseur d'inertie que la simulation (celui du cœur), même corps.
            let mut body = RigidBody::assembly(
                pieces,
                properties.inertia,
                particle.mass().0,
                particle.position().0,
            )?;
            body.velocity = particle.velocity().0;
            body.load = load;
            if let Some(spin) = simulation.rotation(coupled.id) {
                body.orientation = spin.orientation;
                body.angular_velocity = spin.angular_velocity;
            }
            rigid.push(body);
        }
        let before = rigid.clone();
        let mut state = self.state.clone();
        self.solid.step_with_bodies(
            &mut state,
            &self.loads,
            &self.fixed,
            self.time_step,
            self.scheme,
            &self.obstacles,
            &mut rigid,
            self.friction,
        )?;
        // Tout est calculé : on applique, puis la simulation avance.
        for (((coupled, load), old), new) in self.bodies.iter().zip(&loads).zip(&before).zip(&rigid)
        {
            let impulse = old.mass * (new.velocity - old.velocity) - *load * self.time_step;
            simulation.apply_impulse(coupled.id, impulse)?;
            // L'orientation du corps ne change pas pendant ce pas : seule sa vitesse
            // angulaire.
            if let Some(spin) = simulation.rotation(coupled.id) {
                // Le moment cinétique de la simulation reçoit ce que le solide a donné
                // (`ΔL = I' ω' − I ω`) ; sa vitesse angulaire en découle à l'orientation
                // qu'elle a (celle du début du pas).
                let change = new.spin_momentum() - old.spin_momentum();
                let angular_velocity =
                    old.inverse_inertia_at(old.orientation) * (old.spin_momentum() + change);
                simulation.set_rotation(coupled.id, spin.orientation, angular_velocity)?;
            }
        }
        self.state = state;
        Ok(())
    }
}
