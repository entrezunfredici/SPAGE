//! Corps d'une simulation plongés dans un liquide ou dans l'air.

use engine_core::{
    BodyId, Checkpoint, DMat3, DQuat, DVec3, Simulation, SimulationError, quantities::Position,
};
use physics_fluids::{Body, Flow, FluidError, FreeSurfaceFlow};

use crate::CouplingError;

/// Fluide où des corps peuvent être plongés : liquide à surface libre, ou fluide qui
/// remplit sa boîte. Chaque méthode est celle de même nom du fluide.
pub trait Medium: Clone {
    /// Avance d'une durée, en s.
    fn advance(&mut self, duration: f64) -> Result<usize, FluidError>;
    /// Les corps, dans l'ordre d'ajout.
    fn bodies(&self) -> &[Body];
    /// Les corps, pour changer leur mouvement.
    fn bodies_mut(&mut self) -> &mut [Body];
    /// Plonge un corps.
    fn add_body(&mut self, body: Body) -> Result<(), FluidError>;
    /// Retire un corps.
    fn remove_body(&mut self, rank: usize) -> Body;
    /// Recale un corps d'un écart négligeable.
    fn nudge_body(&mut self, rank: usize, motion: [DVec3; 3], orientation: DQuat);
    /// Charge un corps d'une force (N) et d'un moment (N·m).
    fn load_body(&mut self, rank: usize, load: DVec3, torque: DVec3);
    /// Pesanteur, en m/s².
    fn gravity(&self) -> DVec3;
}

impl Medium for FreeSurfaceFlow {
    fn advance(&mut self, duration: f64) -> Result<usize, FluidError> {
        self.advance(duration)
    }
    fn bodies(&self) -> &[Body] {
        self.bodies()
    }
    fn bodies_mut(&mut self) -> &mut [Body] {
        self.bodies_mut()
    }
    fn add_body(&mut self, body: Body) -> Result<(), FluidError> {
        self.add_body(body);
        Ok(())
    }
    fn remove_body(&mut self, rank: usize) -> Body {
        self.remove_body(rank)
    }
    fn nudge_body(&mut self, rank: usize, motion: [DVec3; 3], orientation: DQuat) {
        self.nudge_body(rank, motion, orientation);
    }
    fn load_body(&mut self, rank: usize, load: DVec3, torque: DVec3) {
        self.load_body(rank, load, torque);
    }
    fn gravity(&self) -> DVec3 {
        self.gravity()
    }
}

impl Medium for Flow {
    fn advance(&mut self, duration: f64) -> Result<usize, FluidError> {
        self.advance(duration)
    }
    fn bodies(&self) -> &[Body] {
        self.bodies()
    }
    fn bodies_mut(&mut self) -> &mut [Body] {
        self.bodies_mut()
    }
    fn add_body(&mut self, body: Body) -> Result<(), FluidError> {
        self.add_body(body).map(|_| ())
    }
    fn remove_body(&mut self, rank: usize) -> Body {
        self.remove_body(rank)
    }
    fn nudge_body(&mut self, rank: usize, motion: [DVec3; 3], orientation: DQuat) {
        let body = &mut self.bodies_mut()[rank];
        [body.position, body.velocity, body.angular_velocity] = motion;
        body.orientation = orientation;
    }
    fn load_body(&mut self, rank: usize, load: DVec3, torque: DVec3) {
        let body = &mut self.bodies_mut()[rank];
        (body.load, body.torque) = (load, torque);
    }
    fn gravity(&self) -> DVec3 {
        self.acceleration()
    }
}

/// Un fluide ([`Medium`]) et les corps d'une [`Simulation`] qui y sont plongés. Il est
/// appelé « liquide » ci-dessous.
///
/// À chaque pas, le liquide avance autour des corps, en les laissant répondre à
/// leur poids et à sa pression ; la simulation reçoit l'impulsion qu'il leur a
/// donnée, puis applique ses propres lois et contacts. Ce qu'elle ajoute (appui au
/// fond, choc, ressort) est redonné au liquide et le pas refait, jusqu'à ce que les
/// deux trouvent la même vitesse.
///
/// - La simulation doit appliquer aux corps la **même pesanteur** que le liquide,
///   et ni poussée d'Archimède, ni masse ajoutée, ni traînée : le liquide s'en
///   charge ([`FreeSurfaceFlow::with_drag`] ; calculé dans un [`Flow`]).
/// - Le liquide ne voit que les parois de sa grille et les corps plongés.
#[derive(Debug)]
pub struct Floating<F = FreeSurfaceFlow> {
    flow: F,
    /// Coin bas de la grille dans la simulation.
    origin: DVec3,
    bodies: Vec<BodyId>,
    /// Impulsion et moment d'impulsion que la simulation a ajoutés à chaque corps
    /// au dernier pas : première estimation du suivant.
    extra: Vec<[DVec3; 2]>,
    passes: usize,
    most_passes: usize,
    /// Pas de la simulation par pas du liquide.
    stride: usize,
    /// Ce qui reste à donner du pas du liquide en cours.
    held: Option<Held>,
}

/// Pas du liquide que la simulation n'a pas fini de suivre.
#[derive(Debug, Clone)]
struct Held {
    /// Part de chaque pas de la simulation.
    pushes: Vec<[DVec3; 2]>,
    /// Pas de la simulation restants.
    left: usize,
}

/// Pas du liquide, que la simulation n'a pas encore confirmé.
struct Pending<F> {
    flow: F,
    extra: Vec<[DVec3; 2]>,
    /// Impulsion du liquide et changement de vitesse angulaire de chaque corps, par pas
    /// de la simulation.
    pushes: Vec<[DVec3; 2]>,
    passes: usize,
}

impl Floating<FreeSurfaceFlow> {
    /// Masse (kg) que garde dans le liquide un corps plongé : un corps qui fond en perd, et
    /// c'est à l'appelant de réduire celui de la simulation.
    pub fn mass(&self, id: BodyId) -> Option<f64> {
        let rank = self.bodies.iter().position(|b| *b == id)?;
        Some(self.flow.bodies()[rank].mass())
    }

    /// Corps presque fondus, trop petits pour la grille : à verser avec [`Self::absorb`].
    pub fn molten(&self) -> Vec<BodyId> {
        let ranks = self.flow.molten_bodies();
        ranks.into_iter().map(|rank| self.bodies[rank]).collect()
    }

    /// Verse un corps dans le liquide ([`FreeSurfaceFlow::absorb_body`]) ; faux s'il n'y
    /// était pas. L'appelant le retire de la simulation.
    pub fn absorb(&mut self, id: BodyId) -> bool {
        self.release(id, |flow, rank| {
            flow.absorb_body(rank);
        })
    }
}

impl<F: Medium> Floating<F> {
    /// Relie `flow`, encore sans corps, à une simulation de même repère.
    pub fn new(flow: F) -> Result<Self, CouplingError> {
        if !flow.bodies().is_empty() {
            return Err(CouplingError::Body("liquide contenant déjà des corps"));
        }
        Ok(Self {
            flow,
            origin: DVec3::ZERO,
            bodies: Vec::new(),
            extra: Vec::new(),
            passes: 0,
            most_passes: 12,
            stride: 1,
            held: None,
        })
    }

    /// Place le coin bas de la grille au point `origin` de la simulation (m). À
    /// appeler avant [`Self::attach`].
    pub fn at(mut self, origin: DVec3) -> Self {
        self.origin = origin;
        self
    }

    /// Limite les calculs du liquide par pas (12 par défaut, au moins 1), pour un
    /// affichage en direct : le désaccord restant est corrigé au pas suivant.
    pub fn with_most_passes(mut self, passes: usize) -> Self {
        self.most_passes = passes.max(1);
        self
    }

    /// N'avance le liquide qu'un pas de la simulation sur `steps` (1 par défaut), pour
    /// un affichage en direct : il est alors en avance de `steps − 1` pas au plus, et
    /// son action est répartie également sur eux.
    pub fn with_stride(mut self, steps: usize) -> Self {
        self.stride = steps.max(1);
        self
    }

    /// Plonge un corps de la simulation : boules, capsules, cylindres, pavés et
    /// leurs assemblages. Un corps sans rotation dans la simulation n'en reçoit pas.
    pub fn attach(&mut self, simulation: &Simulation, id: BodyId) -> Result<(), CouplingError> {
        self.attach_as(simulation, id, Ok)
    }

    /// Comme [`Self::attach`], en laissant `prepare` compléter le corps vu par le fluide :
    /// sa température ([`Body::with_heat`]), par exemple.
    pub fn attach_as(
        &mut self,
        simulation: &Simulation,
        id: BodyId,
        prepare: impl FnOnce(Body) -> Result<Body, FluidError>,
    ) -> Result<(), CouplingError> {
        let (Some(particle), Some(shape)) = (simulation.body(id), simulation.shape(id)) else {
            return Err(CouplingError::Body("corps inconnu ou sans forme"));
        };
        if self.bodies.contains(&id) {
            return Err(CouplingError::Body("corps déjà plongé"));
        }
        let start = Motion::of(simulation, id, self.origin)?;
        let mut body = Body::new(&*shape, particle.mass().0, start.position)?;
        if simulation.rotation(id).is_none() {
            body = body.without_spin();
        }
        start.give_to(&mut body);
        self.flow.add_body(prepare(body)?)?;
        self.bodies.push(id);
        self.extra.push([DVec3::ZERO; 2]);
        if let Some(held) = &mut self.held {
            held.pushes.push([DVec3::ZERO; 2]);
        }
        Ok(())
    }

    /// Sort un corps du liquide, même s'il n'est plus dans la simulation ; faux
    /// s'il n'y était pas.
    pub fn detach(&mut self, id: BodyId) -> bool {
        self.release(id, |flow, rank| {
            flow.remove_body(rank);
        })
    }

    fn release(&mut self, id: BodyId, take: impl FnOnce(&mut F, usize)) -> bool {
        let Some(rank) = self.bodies.iter().position(|b| *b == id) else {
            return false;
        };
        take(&mut self.flow, rank);
        self.bodies.remove(rank);
        self.extra.remove(rank);
        if let Some(held) = &mut self.held {
            held.pushes.remove(rank);
        }
        true
    }

    /// Les corps plongés.
    pub fn bodies(&self) -> &[BodyId] {
        &self.bodies
    }

    /// Le liquide, dans le repère de sa grille.
    pub fn flow(&self) -> &F {
        &self.flow
    }

    /// Le fluide, pour changer ce qui le chauffe ou le souffle. Ses corps restent ceux de
    /// la simulation.
    pub fn flow_mut(&mut self) -> &mut F {
        &mut self.flow
    }

    /// Coin bas de la grille dans la simulation (m).
    pub fn origin(&self) -> DVec3 {
        self.origin
    }

    /// Nombre de fois que le liquide a calculé son dernier pas ; 1 sans contact.
    pub fn passes(&self) -> usize {
        self.passes
    }

    /// Avance le liquide et la simulation d'un pas de celle-ci. En cas d'erreur,
    /// les deux restent inchangés.
    pub fn advance(&mut self, simulation: &mut Simulation) -> Result<(), CouplingError> {
        self.advance_by(simulation, |simulation| {
            simulation.advance().map_err(CouplingError::from)
        })
    }

    /// Comme [`Self::advance`], quand `step` avance la simulation d'un pas à la
    /// place de [`Simulation::advance`] et y ajoute ses propres effets (ruptures).
    /// `step` n'est appelé qu'une fois ; s'il échoue, il laisse la simulation à son
    /// pas de départ, et le liquide ne bouge pas.
    pub fn advance_by<T, E: From<CouplingError>>(
        &mut self,
        simulation: &mut Simulation,
        step: impl FnOnce(&mut Simulation) -> Result<T, E>,
    ) -> Result<T, E> {
        let checkpoint = simulation.checkpoint();
        let starts = self.motions(simulation)?;
        let (held, pending) = match self.held.clone() {
            Some(held) => (held, None),
            None => {
                let pending = self.agree(simulation, &checkpoint)?;
                let held = Held {
                    pushes: pending.pushes.clone(),
                    left: self.stride,
                };
                (held, Some(pending))
            }
        };
        let result = self
            .push(simulation, &held.pushes)
            .map_err(|error| E::from(error.into()))
            .and_then(|()| step(simulation));
        if result.is_err() {
            // Refusé si `step` a changé des corps avant d'échouer : rien à défaire.
            let _ = simulation.restore_checkpoint(&checkpoint);
            return result;
        }
        if let Some(pending) = pending {
            self.flow = pending.flow;
            self.extra = pending.extra;
            self.passes = pending.passes;
        }
        let left = held.left - 1;
        self.held = (left > 0).then_some(Held { left, ..held });
        self.settle(simulation, &starts, left == 0)?;
        result
    }
    /// Écart de vitesse admis entre le liquide et la simulation (m/s) : une
    /// petite part de ce que la pesanteur donne en un pas.
    fn tolerance(&self, step: f64) -> f64 {
        (1e-3 * self.flow.gravity().length() * step).max(ROUNDING)
    }

    fn motions(&self, simulation: &Simulation) -> Result<Vec<Motion>, CouplingError> {
        (self.bodies.iter())
            .map(|id| Motion::of(simulation, *id, self.origin))
            .collect()
    }

    /// Cherche le pas du liquide qui s'accorde avec ce que la simulation fait des
    /// corps. Laisse la simulation à son point de départ.
    fn agree(
        &self,
        simulation: &mut Simulation,
        checkpoint: &Checkpoint,
    ) -> Result<Pending<F>, CouplingError> {
        let duration = self.stride as f64 * simulation.time_step().0;
        let tolerance = self.tolerance(duration);
        let starts = self.motions(simulation)?;
        let mut start_flow = self.flow.clone();
        // Réaccorder un liquide qui suit déjà ses corps l'amortirait pour rien.
        let follows = |(start, body): (&Motion, &Body)| {
            let now = Motion::in_flow(body);
            start.has_velocity_of(&now, ROUNDING) && start.has_pose_of(&now)
        };
        if !starts.iter().zip(start_flow.bodies()).all(follows) {
            for (body, start) in start_flow.bodies_mut().iter_mut().zip(&starts) {
                start.give_to(body);
            }
        }
        let inverse_inertia: Vec<_> = start_flow
            .bodies()
            .iter()
            .map(Body::inverse_inertia)
            .collect();
        // Un corps qui fond est un peu plus lourd dans la simulation, jusqu'à ce que
        // l'appelant l'y réduise : le même effort lui donne la même vitesse.
        let ratios: Vec<f64> = (self.bodies.iter().zip(start_flow.bodies()))
            .map(|(id, body)| {
                simulation
                    .body(*id)
                    .map_or(1.0, |p| p.mass().0 / body.mass())
            })
            .collect();
        let mut extra = self.extra.clone();
        let mut relaxation = 1.0;
        let mut last: Option<Vec<[DVec3; 2]>> = None;
        for pass in 1.. {
            let mut flow = start_flow.clone();
            for (rank, [push, turn]) in extra.iter().enumerate() {
                flow.load_body(rank, *push / duration, *turn / duration);
            }
            flow.advance(duration)?;
            let share = 1.0 / self.stride as f64;
            let pushes: Vec<_> = flow
                .bodies()
                .iter()
                .zip(&inverse_inertia)
                .zip(&ratios)
                .map(|((body, inverse), ratio)| {
                    let [push, turn] = body.received();
                    [push * share * *ratio, *inverse * turn * share]
                })
                .collect();
            let ends = (0..self.stride)
                .try_for_each(|k| {
                    let starts = self.motions(simulation)?;
                    self.push(simulation, &pushes)?;
                    simulation.advance()?;
                    if k + 1 < self.stride {
                        self.center(simulation, &starts)?;
                    }
                    Ok::<_, CouplingError>(())
                })
                .and_then(|()| self.motions(simulation));
            simulation.restore_checkpoint(checkpoint)?;
            // Ce que la simulation a ajouté de plus que l'estimation.
            let mut gap: f64 = 0.0;
            let missing: Vec<[DVec3; 2]> = ends?
                .iter()
                .zip(flow.bodies())
                .zip(&inverse_inertia)
                .map(|((end, body), inverse)| {
                    let slide = end.velocity - body.velocity;
                    let turn = end.angular_velocity - body.angular_velocity;
                    gap = gap.max(slide.length()).max(turn.length() * body.radius());
                    let inertia = if *inverse == DMat3::ZERO {
                        DMat3::ZERO
                    } else {
                        inverse.inverse()
                    };
                    [slide * body.mass(), inertia * turn]
                })
                .collect();
            if gap <= tolerance || pass == self.most_passes {
                return Ok(Pending {
                    flow,
                    extra,
                    pushes,
                    passes: pass,
                });
            }
            // Aitken : la masse d'eau entraînée ralentit la convergence simple.
            if let Some(last) = &last {
                let (mut along, mut size) = (0.0, 0.0);
                for ((new, old), body) in missing.iter().zip(last).zip(flow.bodies()) {
                    // En énergie, pour mêler translation et rotation.
                    let weight = [1.0, 1.0 / (body.radius() * body.radius())];
                    for k in 0..2 {
                        let change = new[k] - old[k];
                        along += weight[k] * old[k].dot(change) / body.mass();
                        size += weight[k] * change.length_squared() / body.mass();
                    }
                }
                if size > 0.0 {
                    relaxation = (-relaxation * along / size).clamp(0.1, 20.0);
                }
            }
            for (extra, missing) in extra.iter_mut().zip(&missing) {
                for k in 0..2 {
                    extra[k] += missing[k] * relaxation;
                }
            }
            last = Some(missing);
        }
        unreachable!("la dernière passe rend son résultat")
    }

    /// Donne aux corps de la simulation l'impulsion reçue du liquide.
    fn push(
        &self,
        simulation: &mut Simulation,
        pushes: &[[DVec3; 2]],
    ) -> Result<(), SimulationError> {
        for (id, [push, turn]) in self.bodies.iter().zip(pushes) {
            simulation.apply_impulse(*id, *push)?;
            if let Some(rotation) = simulation.rotation(*id) {
                let spin = rotation.angular_velocity + *turn;
                simulation.set_rotation(*id, rotation.orientation, spin)?;
            }
        }
        Ok(())
    }

    /// Replace les corps qui ne touchent rien, partis de `starts` : donnée d'un coup au
    /// début du pas, l'impulsion du liquide les a déplacés deux fois trop.
    fn center(&self, simulation: &mut Simulation, starts: &[Motion]) -> Result<(), CouplingError> {
        let step = simulation.time_step().0;
        for (id, start) in self.bodies.iter().zip(starts) {
            // Un corps cassé pendant le pas n'est plus là : à `detach`.
            let Ok(mut end) = Motion::of(simulation, *id, self.origin) else {
                continue;
            };
            if simulation.contact_impulses().iter().any(|c| c.body == *id) {
                continue;
            }
            // Vitesse moyenne du pas.
            let turn = 0.5 * step * (start.angular_velocity + end.angular_velocity);
            end.position = start.position + 0.5 * step * (start.velocity + end.velocity);
            end.orientation = DQuat::from_scaled_axis(turn) * start.orientation;
            self.place(simulation, *id, &end)?;
        }
        Ok(())
    }

    fn place(
        &self,
        simulation: &mut Simulation,
        id: BodyId,
        at: &Motion,
    ) -> Result<(), CouplingError> {
        simulation.set_position(id, Position(at.position + self.origin))?;
        if simulation.rotation(id).is_some() {
            simulation.set_rotation(id, at.orientation, at.angular_velocity)?;
        }
        Ok(())
    }

    /// Recale les corps après un pas de la simulation parti de `starts` ; des deux
    /// côtés si c'est le `last` que le liquide a prévu.
    fn settle(
        &mut self,
        simulation: &mut Simulation,
        starts: &[Motion],
        last: bool,
    ) -> Result<(), CouplingError> {
        self.center(simulation, starts)?;
        if !last {
            return Ok(());
        }
        let tolerance = self.tolerance(self.stride as f64 * simulation.time_step().0);
        for (rank, id) in self.bodies.iter().enumerate() {
            let Ok(mut end) = Motion::of(simulation, *id, self.origin) else {
                continue;
            };
            let in_flow = Motion::in_flow(&self.flow.bodies()[rank]);
            if !end.has_velocity_of(&in_flow, tolerance) {
                continue;
            }
            if !simulation.contact_impulses().iter().any(|c| c.body == *id) {
                (end.position, end.orientation) = (in_flow.position, in_flow.orientation);
                self.place(simulation, *id, &end)?;
            }
            self.flow.nudge_body(
                rank,
                [end.position, end.velocity, end.angular_velocity],
                end.orientation,
            );
        }
        Ok(())
    }
}

/// Position et vitesse d'un corps, dans le repère de la grille.
#[derive(Debug, Clone)]
struct Motion {
    position: DVec3,
    orientation: DQuat,
    velocity: DVec3,
    angular_velocity: DVec3,
}

/// Écart dû aux seuls arrondis (m, m/s, rad ou rad/s).
const ROUNDING: f64 = 1e-9;

impl Motion {
    fn of(simulation: &Simulation, id: BodyId, origin: DVec3) -> Result<Self, CouplingError> {
        let particle = simulation
            .body(id)
            .ok_or(CouplingError::Body("corps inconnu de la simulation"))?;
        let rotation = simulation.rotation(id);
        Ok(Self {
            position: particle.position().0 - origin,
            orientation: rotation.map_or(DQuat::IDENTITY, |r| r.orientation),
            velocity: particle.velocity().0,
            angular_velocity: rotation.map_or(DVec3::ZERO, |r| r.angular_velocity),
        })
    }

    fn in_flow(body: &Body) -> Self {
        Self {
            position: body.position,
            orientation: body.orientation,
            velocity: body.velocity,
            angular_velocity: body.angular_velocity,
        }
    }

    fn give_to(&self, body: &mut Body) {
        body.position = self.position;
        body.orientation = self.orientation;
        body.velocity = self.velocity;
        body.angular_velocity = self.angular_velocity;
    }

    /// `most` : écart admis, en m/s et rad/s.
    fn has_velocity_of(&self, other: &Self, most: f64) -> bool {
        (self.velocity - other.velocity).length() <= most
            && (self.angular_velocity - other.angular_velocity).length() <= most
    }

    fn has_pose_of(&self, other: &Self) -> bool {
        (self.position - other.position).length() < ROUNDING
            && self.orientation.dot(other.orientation).abs() > 1.0 - 1e-13
    }
}
