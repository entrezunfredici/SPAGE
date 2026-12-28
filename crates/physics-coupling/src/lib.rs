//! Couplage d'un solide déformable avec les corps rigides d'une [`Simulation`], et
//! d'un liquide avec eux ([`Floating`]).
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
//! Quand un impact oblige le solide à subdiviser son pas, la simulation n'en fait
//! toujours qu'un : la pose de départ du corps est décalée pour que les deux
//! l'amènent au même endroit.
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

mod cavity;
mod floating;

pub use cavity::{Cavity, Enclosure, Face, SEAL, Slit, Trace, Wall};
pub use floating::{Floating, Medium};

use engine_core::quantities::Position;
use engine_core::{BodyId, Checkpoint, DQuat, DVec3, Integrator, Simulation, SimulationError};
use physics_deformable::{DeformableError, Obstacle, Piece, RigidBody, Scheme, Solid, State};
use physics_fluids::FluidError;

/// Erreur d'un pas couplé.
#[derive(Debug, Clone, PartialEq)]
pub enum CouplingError {
    /// Erreur du solide déformable.
    Solid(DeformableError),
    /// Erreur du liquide.
    Fluid(FluidError),
    /// Erreur de la simulation.
    Simulation(SimulationError),
    /// Corps inconnu de la simulation.
    Body(&'static str),
    /// La simulation n'utilise pas `Integrator::SemiImplicitEuler`.
    Integrator,
    /// Le pas du couplage n'est pas celui de la simulation (s) : les impulsions
    /// échangées supposent un seul pas commun.
    TimeStep {
        /// Pas donné à [`Coupling::new`].
        coupling: f64,
        /// Pas de la simulation.
        simulation: f64,
    },
}

impl From<DeformableError> for CouplingError {
    fn from(error: DeformableError) -> Self {
        Self::Solid(error)
    }
}

impl From<FluidError> for CouplingError {
    fn from(error: FluidError) -> Self {
        Self::Fluid(error)
    }
}

impl From<SimulationError> for CouplingError {
    fn from(error: SimulationError) -> Self {
        Self::Simulation(error)
    }
}

/// Température du solide, avancée avec lui : voir [`Coupling::enable_thermal`].
#[derive(Debug, Clone)]
struct ThermalField {
    temperatures: Vec<f64>,
    reference: f64,
    imposed: Vec<(usize, f64)>,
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
    /// Appuis calculés avant le pas plutôt que lus au pas précédent.
    predict: bool,
    /// Sous-pas du dernier pas : voir [`Self::substeps`].
    substeps: usize,
    /// Chaleur : voir [`Self::enable_thermal`].
    thermal: Option<ThermalField>,
    /// Pas mécaniques du dernier pas thermomécanique : voir [`Self::thermal_iterations`].
    thermal_iterations: usize,
    time_step: f64,
    bodies: Vec<Coupled>,
    /// État du solide et de la simulation avant le dernier couplage : voir
    /// [`Self::undo`].
    before: Option<(State, Checkpoint, Option<Vec<f64>>)>,
}

impl Coupling {
    /// Solide au repos de `state`, sans charge, avançant au pas `time_step` (s) :
    /// celui de la simulation, exactement (sinon `couple` refuse le pas).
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
            predict: false,
            substeps: 1,
            thermal: None,
            thermal_iterations: 1,
            time_step,
            bodies: Vec::new(),
            before: None,
        }
    }

    /// Sous-pas que le solide a faits pour le dernier pas : `1` en temps normal, plus
    /// quand un impact brutal a obligé à le subdiviser (jusqu'à 16).
    pub fn substeps(&self) -> usize {
        self.substeps
    }

    /// Active la chaleur : `temperatures` (K, une par sommet du solide) avancent avec lui
    /// par [`Solid::coupled_step_with_bodies`] (pas adiabatique d'Armero et Simo : effet
    /// thermoélastique, dissipation de l'amortissement, **chaleur du frottement** avec les
    /// corps et les obstacles, puis conduction avec les températures `imposed`). Le solide
    /// doit avoir des propriétés thermiques. Sans appel, le solide reste isotherme à
    /// la température où il est.
    pub fn enable_thermal(
        &mut self,
        temperatures: Vec<f64>,
        reference: f64,
        imposed: Vec<(usize, f64)>,
    ) -> Result<(), CouplingError> {
        if temperatures.len() != self.state.positions.len() {
            return Err(CouplingError::Solid(DeformableError::InvalidInput(
                "températures : une par sommet du solide",
            )));
        }
        self.solid.set_temperatures(&temperatures, reference)?;
        self.thermal = Some(ThermalField {
            temperatures,
            reference,
            imposed,
        });
        Ok(())
    }

    /// Températures du solide (K), si [`Self::enable_thermal`] a été appelé.
    pub fn temperatures(&self) -> Option<&[f64]> {
        self.thermal.as_ref().map(|t| t.temperatures.as_slice())
    }

    /// Pas mécaniques que le dernier pas thermomécanique a faits (itérations du couplage
    /// adiabatique) : `1` sans couplage thermique ni chaleur.
    pub fn thermal_iterations(&self) -> usize {
        self.thermal_iterations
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

    /// Rend [`Self::carry_weight`] **sans retard d'un pas** : les appuis des corps libres
    /// qui reposent sur un corps inscrit sont calculés avant le pas
    /// ([`Simulation::preview_support`]), en tenant les corps inscrits immobiles comme
    /// le fait le solide, au lieu d'être lus au pas précédent. Le premier pas compte
    /// donc déjà le poids porté. Coûte une résolution de contacts de plus par pas.
    /// Active aussi `carry_weight`. Les appuis entre **deux corps inscrits** restent
    /// ceux du pas précédent (ils sont tous deux tenus par le solide : l'aperçu ne
    /// les voit pas).
    pub fn carry_weight_predicted(&mut self, enabled: bool) {
        self.carry |= enabled;
        self.predict = enabled;
    }

    /// Oublie tous les corps inscrits : pour un appelant dont les corps changent
    /// d'un pas à l'autre (pièces cassées ou ajoutées), qui les réinscrit.
    pub fn clear_bodies(&mut self) {
        self.bodies.clear();
    }

    /// Avance le solide puis la simulation d'un pas. Tout ou rien : une erreur de
    /// l'un ou de l'autre laisse le solide et la simulation inchangés.
    pub fn advance(&mut self, simulation: &mut Simulation) -> Result<(), CouplingError> {
        self.couple(simulation)?;
        if let Err(error) = simulation.advance() {
            self.undo(simulation);
            return Err(error.into());
        }
        Ok(())
    }

    /// Annule le dernier [`Self::couple`] : le solide et toute la simulation (corps,
    /// sommeil, mémoire des contacts) reprennent, au bit près, leur état d'avant.
    /// Pour un appelant qui avance lui-même la simulation, quand ce pas échoue.
    /// Retourne `false`, sans rien changer, s'il n'y a rien à annuler ou si la
    /// configuration de la simulation a changé depuis
    /// ([`Simulation::restore_checkpoint`]).
    pub fn undo(&mut self, simulation: &mut Simulation) -> bool {
        let Some((state, checkpoint, temperatures)) = self.before.take() else {
            return false;
        };
        if simulation.restore_checkpoint(&checkpoint).is_err() {
            return false;
        }
        self.state = state;
        if let (Some(field), Some(old)) = (self.thermal.as_mut(), temperatures) {
            field.temperatures = old;
            // Des températures déjà acceptées une fois : remises telles quelles.
            let _ = self
                .solid
                .set_temperatures(&field.temperatures, field.reference);
        }
        true
    }

    /// Avance le solide d'un pas et donne leurs impulsions aux corps, **sans**
    /// avancer la simulation : pour un appelant qui l'avance lui-même (par
    /// exemple `Structures::step`, qui avance puis évalue les efforts). À appeler
    /// une fois par pas, juste avant d'avancer la simulation ; si elle échoue,
    /// appeler [`Self::undo`].
    pub fn couple(&mut self, simulation: &mut Simulation) -> Result<(), CouplingError> {
        // Le couplage d'avant n'est plus annulable, même si celui-ci échoue.
        self.before = None;
        if simulation.integrator() != Integrator::SemiImplicitEuler {
            return Err(CouplingError::Integrator);
        }
        // Égalité exacte : les deux pas sont des constantes données par l'appelant.
        if simulation.time_step().0 != self.time_step {
            return Err(CouplingError::TimeStep {
                coupling: self.time_step,
                simulation: simulation.time_step().0,
            });
        }
        let mut rigid = Vec::with_capacity(self.bodies.len());
        let ids: Vec<BodyId> = self.bodies.iter().map(|coupled| coupled.id).collect();
        let preview = if self.carry && self.predict {
            simulation.preview_support(&ids)?
        } else {
            Vec::new()
        };
        let mut loads = Vec::with_capacity(self.bodies.len());
        for coupled in &self.bodies {
            let mut load = coupled.load;
            if self.carry {
                for contact in simulation.contact_impulses() {
                    // Appui du pas précédent : toujours pour un autre corps inscrit ;
                    // pour les autres corps, seulement sans aperçu.
                    let other_coupled = ids.contains(&contact.other.0);
                    if contact.body == coupled.id
                        && !contact.impact
                        && simulation.body(contact.other.0).is_some()
                        && (other_coupled || !self.predict)
                    {
                        load += contact.impulse / self.time_step;
                    }
                }
                // Poids porté d'après l'aperçu du pas : l'impulsion que reçoit le corps
                // libre `body` de `coupled` se retourne en charge sur ce dernier.
                for contact in &preview {
                    if contact.other.0 == coupled.id
                        && !contact.impact
                        && !ids.contains(&contact.body)
                        && simulation.body(contact.body).is_some()
                    {
                        load -= contact.impulse / self.time_step;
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
        let mut temperatures = self.thermal.as_ref().map(|t| t.temperatures.clone());
        let report = match (&self.thermal, temperatures.as_mut()) {
            (Some(field), Some(t)) => {
                let (iterations, report) = self.solid.coupled_step_with_bodies(
                    &mut state,
                    t,
                    field.reference,
                    &self.loads,
                    &self.fixed,
                    &field.imposed,
                    self.time_step,
                    self.scheme,
                    &self.obstacles,
                    &mut rigid,
                    self.friction,
                )?;
                self.thermal_iterations = iterations;
                report
            }
            _ => {
                self.thermal_iterations = 1;
                self.solid.step_with_bodies_report(
                    &mut state,
                    &self.loads,
                    &self.fixed,
                    self.time_step,
                    self.scheme,
                    &self.obstacles,
                    &mut rigid,
                    self.friction,
                )?
            }
        };
        self.substeps = report.substeps;
        // Tout est calculé : on applique, puis la simulation avance.
        let checkpoint = simulation.checkpoint();
        let given = self.give(simulation, &loads, &before, &rigid);
        let previous = std::mem::replace(&mut self.state, state);
        let previous_temperatures = match (self.thermal.as_mut(), temperatures) {
            (Some(field), Some(t)) => Some(std::mem::replace(&mut field.temperatures, t)),
            _ => None,
        };
        self.before = Some((previous, checkpoint, previous_temperatures));
        if given.is_err() {
            self.undo(simulation);
        }
        given
    }

    /// Donne aux corps de la simulation ce que le solide leur a fait, de l'état
    /// `before` à l'état `after`.
    fn give(
        &self,
        simulation: &mut Simulation,
        loads: &[DVec3],
        before: &[RigidBody],
        after: &[RigidBody],
    ) -> Result<(), CouplingError> {
        let h = self.time_step;
        for (((coupled, load), old), new) in self.bodies.iter().zip(loads).zip(before).zip(after) {
            let impulse = old.mass * (new.velocity - old.velocity) - *load * h;
            simulation.apply_impulse(coupled.id, impulse)?;
            // La simulation fait un seul pas à la vitesse finale. Si le solide en a
            // fait plusieurs, il a conduit le corps ailleurs : on décale le départ
            // pour que l'arrivée soit la sienne.
            let mut start = old.orientation;
            if self.substeps > 1 {
                let at = new.center - new.velocity * h;
                simulation.set_position(coupled.id, Position(at))?;
                let turn = DQuat::from_scaled_axis(new.angular_velocity * h);
                start = (turn.inverse() * new.orientation).normalize();
            }
            // Sinon l'orientation ne change pas ici : seule la vitesse angulaire.
            if simulation.rotation(coupled.id).is_some() {
                // Le moment cinétique de la simulation reçoit ce que le solide a donné
                // (`ΔL = I' ω' − I ω`) ; sa vitesse angulaire en découle à l'orientation
                // qu'elle a (celle du début du pas).
                let change = new.spin_momentum() - old.spin_momentum();
                let angular_velocity =
                    old.inverse_inertia_at(start) * (old.spin_momentum() + change);
                simulation.set_rotation(coupled.id, start, angular_velocity)?;
            }
        }
        Ok(())
    }
}
