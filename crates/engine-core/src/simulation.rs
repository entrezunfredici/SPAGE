use std::sync::Arc;

use glam::{DMat3, DQuat, DVec3};

use crate::balance::{self, Motion};
use crate::contact::{self, Cache, ContactImpulse, Effort, Log};
use crate::memo::Gaps;
use crate::quantities::{Acceleration, Energy, Force, Mass, Position, Time, Velocity};
use crate::rotation::{Spin, world_inverse};
use crate::sleep::{Awake, Mover, Placed, Sleeping};
use crate::solver::Solid;
use crate::world::World;
use crate::{
    BodyId, BodyState, Collider, ContactReport, ForceModel, Integrator, Medium, Particle,
    ReferenceFrame, Rotation, Shape, SimulationError,
};

type Models = Vec<Box<dyn ForceModel>>;

/// État proposé pour un corps à la fin d'un pas.
struct Next {
    id: BodyId,
    particle: Particle,
    spin: Option<Spin>,
}

/// Possède les corps, compte les pas et les valide.
///
/// Chaque corps mobile subit les champs communs, puis ses propres modèles. Les
/// corps qui ont un collisionneur se heurtent et s'appuient les uns sur les autres.
#[derive(Debug)]
pub struct Simulation {
    world: World,
    /// Modèles propres à chaque corps, dans l'ordre des identifiants.
    loads: Vec<Models>,
    /// Lois qui agissent sur tous les corps mobiles.
    fields: Models,
    time_step: Time,
    integrator: Integrator,
    frame: ReferenceFrame,
    step: u64,
    effort: Effort,
    /// Impulsions de contact reprises au pas suivant.
    cache: Cache,
    /// Écarts entre pièces déjà calculés.
    gaps: Gaps,
    report: ContactReport,
    /// Impulsions de contact du dernier pas.
    impulses: Vec<ContactImpulse>,
    /// Corps endormis ; `None` tant que le sommeil n'est pas demandé.
    sleep: Option<Sleeping>,
}

/// Corps endormi pris comme obstacle fixe pendant un pas.
type Obstacle = (BodyId, DVec3, DQuat, Collider);

/// Corps éveillés qui heurtent, avec le déplacement proposé.
fn movers(world: &World, next: &[Next]) -> Vec<Mover> {
    next.iter()
        .filter_map(|body| {
            let current = world.particle(body.id)?;
            Some(Mover {
                body: Placed {
                    id: body.id,
                    collider: world.collider(body.id)?,
                    position: current.position().0,
                    orientation: world
                        .spin(body.id)
                        .map_or(DQuat::IDENTITY, |s| s.orientation),
                },
                end: body.particle.position().0,
            })
        })
        .collect()
}

/// Refuse une association de modèles et de forme impossible.
fn check_models<'a>(
    models: impl Iterator<Item = &'a Box<dyn ForceModel>> + Clone,
    shape: Option<&dyn Shape>,
) -> Result<(), SimulationError> {
    // Une forme absente n'est refusée qu'au premier pas : elle peut suivre.
    if shape.is_some() {
        for model in models.clone() {
            model
                .check_shape(shape)
                .map_err(SimulationError::IncompatibleModel)?;
        }
    }
    let mut media = models.filter_map(|model| model.medium());
    if let Some(first) = media.next()
        && media.any(|other: Medium| other != first)
    {
        return Err(SimulationError::IncompatibleModel(
            "immersion totale et surface libre sur un même corps",
        ));
    }
    Ok(())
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
        check_models(forces.iter(), None)?;
        let mut world = World::new();
        world.spawn(particle);
        Ok(Self {
            world,
            loads: vec![forces],
            fields: Vec::new(),
            time_step,
            integrator: Integrator::default(),
            frame: ReferenceFrame::default(),
            step: 0,
            effort: Effort::default(),
            cache: Cache::default(),
            gaps: Gaps::default(),
            report: ContactReport::default(),
            impulses: Vec::new(),
            sleep: None,
        })
    }

    /// Choisit la méthode d'intégration (Verlet vitesse par défaut).
    pub fn with_integrator(mut self, integrator: Integrator) -> Self {
        self.integrator = integrator;
        self
    }

    /// Exprime la simulation dans un repère accéléré ou en rotation (inertiel
    /// par défaut). Positions, vitesses, orientations et vitesses angulaires
    /// sont relatives à ce repère, et chaque corps mobile subit les forces
    /// fictives. L'énergie mécanique est celle vue du repère : elle ne se
    /// conserve pas en général.
    ///
    /// Les modèles à masse ajoutée ou à milieu déclaré sont alors refusés au
    /// pas suivant : leur forme dans un tel repère n'est pas établie.
    pub fn set_reference_frame(&mut self, frame: ReferenceFrame) {
        self.frame = frame;
        self.wake_all();
    }

    /// Laisse les groupes de corps immobiles **s'endormir** : ils ne sont plus
    /// calculés jusqu'à ce que quelque chose les atteigne ou leur retire un
    /// appui. Désactivé par défaut : c'est une approximation, qui suppose des
    /// champs constants dans le temps. Les corps portant leurs propres modèles
    /// et les repères non inertiels n'endorment rien.
    pub fn use_sleeping(&mut self) {
        self.sleep.get_or_insert_with(Sleeping::default);
    }

    /// Annule [`Simulation::use_sleeping`] : les corps endormis se réveillent et
    /// plus aucun ne s'endort.
    pub fn stop_sleeping(&mut self) {
        self.wake_all();
        self.sleep = None;
    }

    /// Vrai si le corps dort.
    pub fn is_asleep(&self, id: BodyId) -> bool {
        self.sleep.as_ref().is_some_and(|s| s.is_asleep(id))
    }

    /// Nombre de corps endormis.
    pub fn sleeping_bodies(&self) -> usize {
        self.sleep.as_ref().map_or(0, Sleeping::count)
    }

    /// Donne une impulsion (N·s) au centre d'un corps mobile entre deux pas, et
    /// le réveille.
    pub fn apply_impulse(&mut self, id: BodyId, impulse: DVec3) -> Result<(), SimulationError> {
        let Some(particle) = self.world.particle(id) else {
            return Err(SimulationError::IncompatibleModel("corps mobile inconnu"));
        };
        let velocity = particle.velocity().0 + impulse / particle.mass().0;
        let pushed = Particle::new(particle.position(), Velocity(velocity), particle.mass())?;
        self.wake(id);
        self.world.set_particle(id, pushed);
        Ok(())
    }

    fn wake(&mut self, id: BodyId) {
        if let Some(sleep) = &mut self.sleep {
            sleep.wake(id, &mut self.cache);
        }
    }

    fn wake_all(&mut self) {
        if let Some(sleep) = &mut self.sleep {
            sleep.wake_all(&mut self.cache);
        }
    }

    /// Contacts **interactifs** : au plus `iterations` pour les appuis, et des
    /// recouvrements de quelques micromètres tolérés. Environ dix fois plus
    /// rapide sur une pile, qui s'enfonce et glisse alors davantage. Par défaut
    /// (4000 itérations), la précision passe avant la vitesse.
    pub fn use_interactive_contacts(&mut self, iterations: usize) {
        self.set_contact_effort(iterations, 20, 1e-5);
    }

    /// Règle l'effort consacré aux contacts, aussi entre deux pas :
    /// `iterations` au plus pour les appuis, `separations` tours au plus pour
    /// écarter les recouvrements, et `slop`, le recouvrement toléré relatif à
    /// la taille des pièces. Par défaut : `4000`, `200` et `1e-9`.
    pub fn set_contact_effort(&mut self, iterations: usize, separations: usize, slop: f64) {
        self.effort = Effort {
            iterations: iterations.max(1),
            separations,
            slop: slop.max(0.0),
        };
    }

    /// Ajoute un corps mobile entre deux pas, avec ses modèles propres.
    pub fn add_body(
        &mut self,
        particle: Particle,
        forces: Vec<Box<dyn ForceModel>>,
    ) -> Result<BodyId, SimulationError> {
        check_models(self.fields.iter().chain(&forces), None)?;
        let id = self.world.spawn(particle);
        self.loads.push(forces);
        Ok(id)
    }

    /// Ajoute un corps fixe, sol ou mur : il heurte mais ne bouge jamais.
    pub fn add_static(
        &mut self,
        position: Position,
        collider: Collider,
    ) -> Result<BodyId, SimulationError> {
        if !position.0.is_finite() {
            return Err(SimulationError::NonFiniteInput("position"));
        }
        let id = self.world.spawn_static(position, collider);
        self.loads.push(Vec::new());
        Ok(id)
    }

    /// Donne une forme à un corps mobile, sans le faire heurter les autres. Les
    /// lois y lisent leurs dimensions, et le corps peut tourner si la forme a
    /// des propriétés de masse. Un rebond déjà donné est conservé.
    pub fn set_shape(&mut self, id: BodyId, shape: Arc<dyn Shape>) -> Result<(), SimulationError> {
        let contact = self.world.contact(id);
        self.give_shape(id, shape, contact)
    }

    /// Donne une forme, un rebond et un frottement à un corps mobile, qui heurte
    /// alors les autres.
    pub fn set_collider(&mut self, id: BodyId, collider: Collider) -> Result<(), SimulationError> {
        let (shape, restitution, friction) = collider.into_parts();
        self.give_shape(id, shape, Some((restitution, friction)))
    }

    /// Fixe l'orientation et la vitesse angulaire (rad/s, repère du monde) d'un
    /// corps dont la forme a des propriétés de masse.
    pub fn set_rotation(
        &mut self,
        id: BodyId,
        orientation: DQuat,
        angular_velocity: DVec3,
    ) -> Result<(), SimulationError> {
        let Some(mut spin) = self.world.spin(id) else {
            return Err(SimulationError::IncompatibleModel(
                "ce corps ne peut pas tourner",
            ));
        };
        if !(orientation.is_finite() && orientation.length_squared() > 0.0) {
            return Err(SimulationError::NonFiniteInput("orientation"));
        }
        if !angular_velocity.is_finite() {
            return Err(SimulationError::NonFiniteInput("vitesse angulaire"));
        }
        self.wake(id);
        spin.orientation = orientation.normalize();
        let inertia = world_inverse(spin.orientation, spin.inverse_inertia).inverse();
        spin.momentum = inertia * angular_velocity;
        self.world.set_spin(id, Some(spin));
        Ok(())
    }

    /// Rotation d'un corps mobile, ou `None` s'il ne tourne pas.
    pub fn rotation(&self, id: BodyId) -> Option<Rotation> {
        self.world.spin(id).map(|spin| spin.public())
    }

    fn give_shape(
        &mut self,
        id: BodyId,
        shape: Arc<dyn Shape>,
        contact: Option<(f64, f64)>,
    ) -> Result<(), SimulationError> {
        if self.world.particle(id).is_none() {
            return Err(SimulationError::IncompatibleModel("corps mobile inconnu"));
        }
        if contact::unbounded(shape.as_ref()) {
            return Err(SimulationError::IncompatibleModel(
                "un plan ne peut être qu'un corps fixe",
            ));
        }
        check_models(
            self.fields.iter().chain(&self.loads[id.index()]),
            Some(shape.as_ref()),
        )?;
        // La forme d'un corps qui heurte doit rester utilisable pour le contact.
        if let Some((restitution, _)) = contact {
            Collider::new(shape.clone(), restitution)?;
        }
        // Inertie = masse × inertie par unité de masse de la forme.
        let mass = self.state(id).mass().0;
        let spin = shape.mass_properties().map(|properties| {
            let previous = self.world.spin(id);
            Spin {
                orientation: previous.map_or(DQuat::IDENTITY, |s| s.orientation),
                momentum: DVec3::ZERO,
                inverse_inertia: (properties.inertia * mass).inverse(),
            }
        });
        let spin = spin.filter(|s| s.inverse_inertia.is_finite());
        self.wake(id);
        self.world.set_shape(id, shape, contact);
        self.world.set_spin(id, spin);
        Ok(())
    }

    /// Ajoute une loi qui agit sur tous les corps mobiles, présents et futurs.
    pub fn add_field(&mut self, field: Box<dyn ForceModel>) -> Result<(), SimulationError> {
        for id in self.world.dynamic_ids() {
            let shape = self.world.shape(id);
            let own = &self.loads[id.index()];
            check_models(
                self.fields.iter().chain(own).chain(std::iter::once(&field)),
                shape.as_deref(),
            )?;
        }
        self.fields.push(field);
        self.wake_all();
        Ok(())
    }

    /// Retire un corps, mobile ou fixe, entre deux pas. Retourne `false` s'il
    /// est inconnu. La conservation de la masse est à la charge de l'appelant.
    pub fn remove_body(&mut self, id: BodyId) -> bool {
        if let Some(sleep) = &mut self.sleep {
            sleep.remove(id, &mut self.cache);
        }
        let removed = self.world.despawn(id);
        if removed {
            self.loads[id.index()].clear();
        }
        removed
    }

    /// Avance tous les corps d'un pas, puis résout les contacts.
    ///
    /// Le pas est tout ou rien : si un seul corps échoue, aucun n'est modifié et
    /// le compteur ne change pas.
    pub fn advance(&mut self) -> Result<(), SimulationError> {
        let step = self
            .step
            .checked_add(1)
            .ok_or(SimulationError::StepCountOverflow)?;
        if !(step as f64 * self.time_step.0).is_finite() {
            return Err(SimulationError::StepCountOverflow);
        }

        let mut gaps = std::mem::take(&mut self.gaps);
        let done = self.advance_with(step, &mut gaps);
        self.gaps = gaps;
        done
    }

    fn advance_with(&mut self, step: u64, gaps: &mut Gaps) -> Result<(), SimulationError> {
        // Calculer tous les nouveaux états avant d'en écrire un seul.
        let mut next = self
            .world
            .dynamic_ids()
            .into_iter()
            .filter(|&id| !self.is_asleep(id))
            .map(|id| self.next_state(id, step))
            .collect::<Result<Vec<_>, SimulationError>>()?;
        // Avec le sommeil, la mémoire des écarts sert avant la résolution.
        if self.sleep.is_some() {
            gaps.next_step(self.step_colliders());
        }
        // Réveiller ce qui va être atteint, avant de résoudre.
        let mut obstacles = Vec::new();
        let mut woken = Vec::new();
        if let Some(sleep) = &mut self.sleep
            && sleep.count() > 0
        {
            let movers = movers(&self.world, &next);
            woken = sleep.disturb(&movers, &mut self.cache, gaps);
        }
        if !woken.is_empty() {
            for id in woken {
                next.push(self.next_state(id, step)?);
            }
            next.sort_by_key(|body| body.id);
        }
        if let Some(sleep) = &self.sleep
            && sleep.count() > 0
        {
            obstacles = sleep.obstacles(&movers(&self.world, &next));
        }

        let mut report = self.report;
        let mut log = Log::default();
        let cache =
            self.resolve_contacts(&mut next, &obstacles, step, gaps, &mut report, &mut log)?;
        for body in &next {
            self.world.set_particle(body.id, body.particle);
            if body.spin.is_some() {
                self.world.set_spin(body.id, body.spin);
            }
        }
        self.cache = cache;
        self.report = report;
        self.step = step;

        let mut impulses = log.impulses;
        let kept: Vec<ContactImpulse> = self
            .sleep
            .iter()
            .flat_map(|sleep| sleep.impulses())
            .collect();
        self.settle(&next, &impulses, gaps)?;
        impulses.extend(kept);
        self.impulses = impulses;
        Ok(())
    }

    /// Formes des corps éveillés et fixes, retenues par la mémoire des écarts.
    fn step_colliders(&self) -> Vec<Collider> {
        self.world
            .dynamic_ids()
            .into_iter()
            .filter_map(|id| self.world.collider(id))
            .chain(self.world.static_bodies().into_iter().map(|s| s.2))
            .collect()
    }

    /// Endort les groupes devenus immobiles et annule leur vitesse résiduelle.
    fn settle(
        &mut self,
        next: &[Next],
        impulses: &[ContactImpulse],
        gaps: &mut Gaps,
    ) -> Result<(), SimulationError> {
        if self.sleep.is_none() {
            return Ok(());
        }
        let may_sleep = self.frame.is_inertial();
        let awake: Vec<Awake> = next
            .iter()
            .filter_map(|body| {
                Some(Awake {
                    body: Placed {
                        id: body.id,
                        collider: self.world.collider(body.id)?,
                        position: body.particle.position().0,
                        orientation: body.spin.map_or(DQuat::IDENTITY, |s| s.orientation),
                    },
                    velocity: body.particle.velocity().0,
                    angular: body.spin.map_or(DVec3::ZERO, |s| s.angular_velocity()),
                    may_sleep: may_sleep && self.loads[body.id.index()].is_empty(),
                })
            })
            .collect();
        let fixed: Vec<Placed> = self
            .world
            .static_bodies()
            .into_iter()
            .map(|(id, position, collider)| Placed {
                id,
                collider,
                position: position.0,
                orientation: DQuat::IDENTITY,
            })
            .collect();
        let h = self.time_step.0;
        let Some(sleep) = &mut self.sleep else {
            return Ok(());
        };
        for id in sleep.settle(&awake, &fixed, impulses, h, &mut self.cache, gaps) {
            let particle = self.state(id);
            let still = Particle::new(particle.position(), Velocity(DVec3::ZERO), particle.mass())?;
            self.world.set_particle(id, still);
            if let Some(mut spin) = self.world.spin(id) {
                spin.momentum = DVec3::ZERO;
                self.world.set_spin(id, Some(spin));
            }
        }
        Ok(())
    }

    /// Applique les contacts aux états proposés, puis fait tourner les corps.
    fn resolve_contacts(
        &self,
        next: &mut [Next],
        obstacles: &[Obstacle],
        step: u64,
        gaps: &mut Gaps,
        report: &mut ContactReport,
        log: &mut Log,
    ) -> Result<Cache, SimulationError> {
        let h = self.time_step.0;
        let mut solids = Vec::new();
        let mut owners = Vec::new();
        for (index, body) in next.iter().enumerate() {
            let Some(collider) = self.world.collider(body.id) else {
                continue;
            };
            let current = self.state(body.id);
            let spin = self.world.spin(body.id);
            let inverse_inertia = spin.map_or(DMat3::ZERO, |s| {
                world_inverse(s.orientation, s.inverse_inertia)
            });
            solids.push(Solid {
                id: body.id.index(),
                start: current.position().0,
                end: body.particle.position().0,
                previous: current.velocity().0,
                velocity: body.particle.velocity().0,
                orientation: spin.map_or(DQuat::IDENTITY, |s| s.orientation),
                previous_angular: spin.map_or(DVec3::ZERO, |s| inverse_inertia * s.momentum),
                angular: body
                    .spin
                    .map_or(DVec3::ZERO, |s| inverse_inertia * s.momentum),
                // La masse ajoutée résiste aussi aux chocs.
                inverse_mass: 1.0 / self.inertia_with_shape(body.id, body.particle).0,
                inverse_inertia,
                collider,
            });
            owners.push(index);
        }

        // Façon de faire tourner un corps pendant ce pas.
        let time = self.time();
        let frame = (!self.frame.is_inertial()).then(|| {
            let ends = (
                self.frame.angular_velocity(time),
                self.frame.angular_velocity(Time(time.0 + h)),
            );
            (ends, self.frame.axes_change(time, h))
        });
        let turn = |spin: &mut Spin| match frame {
            Some((ends, change)) => spin.turn_in_frame(h, ends, change),
            None => spin.turn(h),
        };

        // Vol libre de chaque corps mobile, référence du bilan d'énergie.
        let rotation_energy =
            |spin: Option<Spin>| spin.map_or(0.0, |s| 0.5 * s.angular_velocity().dot(s.momentum));
        let mut motions: Vec<Motion> = solids
            .iter()
            .zip(&owners)
            .map(|(solid, &index)| Motion {
                mass: 1.0 / solid.inverse_mass,
                force: (solid.velocity - solid.previous) / (solid.inverse_mass * h),
                // Vol exact sous force constante, quel que soit l'intégrateur :
                // sinon son erreur serait imputée au contact.
                free_position: solid.start + (solid.previous + solid.velocity) * (0.5 * h),
                free_velocity: solid.velocity,
                // Mesurée à l'orientation de départ, conservée en vol libre.
                // Dans un repère en rotation, l'énergie relative change aussi
                // sans contact : il faut alors faire tourner le corps.
                free_rotation: rotation_energy(next[index].spin.map(|mut s| {
                    s.orientation = solid.orientation;
                    if frame.is_some() {
                        turn(&mut s);
                    }
                    s
                })),
                position: solid.end,
                velocity: solid.velocity,
                rotation: 0.0,
            })
            .collect();
        let mut cache = Cache::default();
        if !solids.is_empty() {
            for (id, position, collider) in self.world.static_bodies() {
                solids.push(Solid {
                    id: id.index(),
                    start: position.0,
                    end: position.0,
                    previous: DVec3::ZERO,
                    velocity: DVec3::ZERO,
                    orientation: DQuat::IDENTITY,
                    previous_angular: DVec3::ZERO,
                    angular: DVec3::ZERO,
                    inverse_mass: 0.0,
                    inverse_inertia: DMat3::ZERO,
                    collider,
                });
            }
        }

        if self.sleep.is_none() {
            gaps.next_step(solids.iter().map(|s| s.collider.clone()).collect());
        }

        // Les dormeurs proches : un décor fixe, à leur orientation.
        if !solids.is_empty() {
            for (id, position, orientation, collider) in obstacles {
                solids.push(Solid {
                    id: id.index(),
                    start: *position,
                    end: *position,
                    previous: DVec3::ZERO,
                    velocity: DVec3::ZERO,
                    orientation: *orientation,
                    previous_angular: DVec3::ZERO,
                    angular: DVec3::ZERO,
                    inverse_mass: 0.0,
                    inverse_inertia: DMat3::ZERO,
                    collider: collider.clone(),
                });
            }
        }

        // Moment cinétique avant les contacts, pour ne reporter que leur effet.
        let before: Vec<DVec3> = solids.iter().map(|s| s.angular).collect();
        if !solids.is_empty() {
            cache = contact::solve(
                &mut solids,
                h,
                self.effort.iterations,
                &self.cache,
                gaps,
                report,
                log,
            );
        }
        for ((solid, &index), angular) in solids.iter().zip(&owners).zip(&before) {
            if let Some(spin) = &mut next[index].spin
                && solid.angular != *angular
            {
                spin.momentum += solid.inverse_inertia.inverse() * (solid.angular - *angular);
            }
        }

        for body in next.iter_mut() {
            if let Some(spin) = &mut body.spin {
                turn(spin);
            }
        }

        if !solids.is_empty() {
            for (solid, &index) in solids.iter_mut().zip(&owners) {
                if let Some(spin) = next[index].spin {
                    solid.orientation = spin.orientation;
                }
            }
            if !contact::separate(&mut solids, self.effort, gaps) {
                report.unconverged_steps += 1;
            }
        }

        // Un contact est passif : retirer l'énergie qu'il aurait créée.
        for ((motion, solid), &index) in motions.iter_mut().zip(&solids).zip(&owners) {
            motion.position = solid.end;
            motion.velocity = solid.velocity;
            motion.rotation = rotation_energy(next[index].spin);
        }
        let spins = balance::dissipate(&mut motions, &log.links);

        for ((solid, index), (motion, factor)) in solids
            .into_iter()
            .zip(owners)
            .zip(motions.into_iter().zip(spins))
        {
            let body = &mut next[index];
            if let Some(spin) = &mut body.spin {
                spin.momentum *= factor;
            }
            if let Some(spin) = body.spin
                && !(spin.orientation.is_finite() && spin.momentum.is_finite())
            {
                return Err(SimulationError::NonFiniteStep(step, body.id));
            }
            body.particle = Particle::new(
                Position(solid.end),
                Velocity(motion.velocity),
                body.particle.mass(),
            )
            .map_err(|_| SimulationError::NonFiniteStep(step, body.id))?;
        }
        Ok(cache)
    }

    fn next_state(&self, id: BodyId, step: u64) -> Result<Next, SimulationError> {
        let current = self.state(id);
        let mass = current.mass();
        let failed = |_| SimulationError::NonFiniteStep(step, id);
        let shape = self.world.shape(id);
        let spin = self.world.spin(id);
        // La rotation est figée pendant l'évaluation des forces.
        let turning = spin.map(|s| s.public()).unwrap_or(Rotation {
            orientation: DQuat::IDENTITY,
            angular_velocity: DVec3::ZERO,
        });
        let (position, velocity) = self.integrator.step(
            current.position(),
            current.velocity(),
            self.time(),
            self.time_step,
            |position, velocity, time| {
                let state = BodyState {
                    particle: Particle::new(position, velocity, mass).map_err(failed)?,
                    shape: shape.as_deref(),
                    orientation: turning.orientation,
                    angular_velocity: turning.angular_velocity,
                };
                self.acceleration(id, &state, time, step)
            },
        )?;
        let particle = Particle::new(position, velocity, mass).map_err(failed)?;

        // Moment cinétique : dL/dt = couple, évalué au début du pas.
        let spin = spin.map(|mut spin| {
            let state = BodyState {
                particle: current,
                shape: shape.as_deref(),
                orientation: turning.orientation,
                angular_velocity: turning.angular_velocity,
            };
            let torque: DVec3 = self
                .models(id)
                .map(|model| model.torque(&state, self.time()))
                .sum();
            spin.momentum += torque * self.time_step.0;
            spin
        });
        Ok(Next { id, particle, spin })
    }

    /// Champs communs puis modèles propres au corps.
    fn models(&self, id: BodyId) -> impl Iterator<Item = &dyn ForceModel> {
        self.fields
            .iter()
            .chain(&self.loads[id.index()])
            .map(Box::as_ref)
    }

    /// `ΣF / (m + Σ m_a)` pour un état, après contrôle de la forme et des
    /// domaines de validité.
    fn acceleration(
        &self,
        id: BodyId,
        state: &BodyState<'_>,
        time: Time,
        step: u64,
    ) -> Result<Acceleration, SimulationError> {
        // Aucune force n'est évaluée hors du domaine de son modèle.
        for model in self.models(id) {
            model
                .check_shape(state.shape)
                .map_err(SimulationError::IncompatibleModel)?;
            model
                .check_validity(state)
                .map_err(|limit| SimulationError::OutOfValidity(step, id, limit))?;
        }
        let total: Force = self.models(id).map(|model| model.force(state, time)).sum();
        let acceleration = total / self.inertia_of(id, state);
        if self.frame.is_inertial() {
            return Ok(acceleration);
        }
        let fluid =
            |model: &dyn ForceModel| model.medium().is_some() || model.added_mass(state).0 != 0.0;
        if self.models(id).any(fluid) {
            return Err(SimulationError::IncompatibleModel(
                "modèle de fluide dans un référentiel non inertiel",
            ));
        }
        let particle = state.particle;
        Ok(acceleration
            + self
                .frame
                .fictitious_acceleration(particle.position(), particle.velocity(), time))
    }

    fn inertia_of(&self, id: BodyId, state: &BodyState<'_>) -> Mass {
        self.models(id)
            .filter(|model| model.check_shape(state.shape).is_ok())
            .map(|model| model.added_mass(state))
            .fold(state.particle.mass(), |total, added| total + added)
    }

    /// Masse du corps augmentée des masses ajoutées, dans cet état.
    fn inertia_with_shape(&self, id: BodyId, particle: Particle) -> Mass {
        let shape = self.world.shape(id);
        let state = BodyState {
            shape: shape.as_deref(),
            ..BodyState::point(particle)
        };
        self.inertia_of(id, &state)
    }

    fn energy_of(&self, id: BodyId) -> Energy {
        let particle = self.state(id);
        let shape = self.world.shape(id);
        let spin = self.world.spin(id);
        let mut state = BodyState {
            shape: shape.as_deref(),
            ..BodyState::point(particle)
        };
        let mut rotating = 0.0;
        if let Some(spin) = spin {
            let rotation = spin.public();
            state.orientation = rotation.orientation;
            state.angular_velocity = rotation.angular_velocity;
            // ½ ω · L.
            rotating = 0.5 * rotation.angular_velocity.dot(spin.momentum);
        }
        let speed_squared = particle.velocity().0.length_squared();
        let kinetic = Energy(0.5 * self.inertia_of(id, &state).0 * speed_squared + rotating);
        self.models(id)
            .filter(|model| model.check_shape(state.shape).is_ok())
            .filter_map(|model| model.potential_energy(&state))
            .fold(kinetic, |total, energy| total + energy)
    }

    /// État d'un corps mobile présent.
    fn state(&self, id: BodyId) -> Particle {
        self.world
            .particle(id)
            .expect("corps mobile délivré par ce monde")
    }

    fn first(&self) -> BodyId {
        self.world.dynamic_ids()[0]
    }

    /// Identifiants des corps mobiles, dans l'ordre de création.
    pub fn bodies(&self) -> impl Iterator<Item = BodyId> + use<> {
        self.world.dynamic_ids().into_iter()
    }

    /// État courant d'un corps mobile, ou `None` s'il est fixe, retiré ou inconnu.
    pub fn body(&self, id: BodyId) -> Option<Particle> {
        self.world.particle(id)
    }

    /// Premier corps mobile : celui passé à [`Simulation::new`] tant qu'il existe.
    ///
    /// # Panics
    ///
    /// S'il n'y a plus aucun corps mobile.
    pub fn particle(&self) -> Particle {
        self.state(self.first())
    }

    /// Masse du premier corps augmentée des masses ajoutées par ses modèles.
    pub fn inertia(&self) -> Mass {
        self.inertia_with_shape(self.first(), self.particle())
    }

    /// Impulsions reçues par les pièces pendant le dernier pas : de quoi
    /// calculer les efforts dans une structure.
    pub fn contact_impulses(&self) -> &[ContactImpulse] {
        &self.impulses
    }

    /// Ce que les contacts n'ont pas pu résoudre exactement jusqu'ici.
    pub fn contact_report(&self) -> ContactReport {
        self.report
    }

    /// Indice de l'état courant.
    pub fn step(&self) -> u64 {
        self.step
    }

    /// Temps simulé `n × h`, sans accumulation d'additions.
    pub fn time(&self) -> Time {
        Time(self.step as f64 * self.time_step.0)
    }

    /// Somme, sur les corps mobiles, de l'énergie cinétique de translation
    /// (masses ajoutées comprises) et de rotation et des énergies potentielles que les modèles définissent. Ce
    /// n'est un bilan complet que si tous en définissent une.
    pub fn mechanical_energy(&self) -> Energy {
        let mut ids = self.bodies();
        let first = ids.next().map_or(Energy(0.0), |id| self.energy_of(id));
        ids.fold(first, |total, id| total + self.energy_of(id))
    }
}
