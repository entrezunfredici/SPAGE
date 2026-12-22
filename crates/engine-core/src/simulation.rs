use std::sync::Arc;

use glam::{DMat3, DQuat, DVec3};

use crate::Compute;
use crate::balance::{self, Motion};
use crate::contact::{self, Cache, ContactImpulse, Effort, Log};
use crate::joint::{self, Pin, Rigid, Target};

/// Alternances de séparation des contacts et de fermeture des rotules.
const PIN_ROUNDS: usize = 6;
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
    /// Rotules entre corps, ou entre un corps et le monde.
    pins: Vec<Pinned>,
    hinges: Vec<Hinge>,
}

/// Ce à quoi une rotule attache un corps.
#[derive(Debug, Clone, Copy)]
enum PinTarget {
    World(DVec3),
    Body(BodyId, DVec3),
}

/// Rotule : le point `local` du corps `body` reste confondu avec la cible.
#[derive(Debug, Clone, Copy)]
struct Pinned {
    body: BodyId,
    local: DVec3,
    target: PinTarget,
}

/// Charnière avec le monde, et ce qui la pilote : butées et moteur.
#[derive(Debug, Clone, Copy)]
struct Hinge {
    body: BodyId,
    point: DVec3,
    axis: DVec3,
    /// Orientation du corps quand l'angle de la charnière est nul.
    zero: DQuat,
    /// Butées `(bas, haut)` en radians.
    limits: Option<(f64, f64)>,
    /// Vitesse angulaire visée (rad/s) et couple maximal (N·m).
    motor: Option<(f64, f64)>,
}

/// Position, orientation et vitesses de quelques corps à un instant
/// ([`Simulation::snapshot`]).
#[derive(Debug, Clone)]
pub struct Snapshot(Vec<(BodyId, Particle, Option<Spin>)>);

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
            pins: Vec::new(),
            hinges: Vec::new(),
        })
    }

    /// Politique de calcul parallèle (tous les cœurs par défaut). Les résultats ne
    /// dépendent pas du nombre de fils.
    pub fn set_compute(&mut self, compute: Compute) {
        self.gaps.set_compute(compute);
    }

    /// Méthode d'intégration en cours.
    pub fn integrator(&self) -> Integrator {
        self.integrator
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

    /// Attache à un point fixe du monde le point du corps qui s'y trouve
    /// maintenant : une **rotule**, qui laisse le corps tourner librement autour
    /// de ce point (pendule). Le point peut être hors de la forme : le corps est
    /// alors prolongé rigidement jusqu'à lui.
    ///
    /// Le corps doit avoir une forme de contact. Un corps attaché ne s'endort pas.
    /// Voir la [fiche](../../../.agents/knowledge/physics/mechanics/joints.md).
    pub fn pin_to_world(&mut self, body: BodyId, point: DVec3) -> Result<(), SimulationError> {
        let local = self.local_point(body, point)?;
        self.pins.push(Pinned {
            body,
            local,
            target: PinTarget::World(point),
        });
        self.wake(body);
        Ok(())
    }

    /// Attache l'un à l'autre les points des deux corps qui se trouvent
    /// maintenant en `point` : une rotule entre `a` et `b`.
    pub fn pin_bodies(
        &mut self,
        a: BodyId,
        b: BodyId,
        point: DVec3,
    ) -> Result<(), SimulationError> {
        if a == b {
            return Err(SimulationError::IncompatibleModel(
                "une rotule relie deux corps différents",
            ));
        }
        let (local_a, local_b) = (self.local_point(a, point)?, self.local_point(b, point)?);
        self.pins.push(Pinned {
            body: a,
            local: local_a,
            target: PinTarget::Body(b, local_b),
        });
        self.wake(a);
        self.wake(b);
        Ok(())
    }

    /// Charnière entre le corps et le monde : le corps ne peut que tourner autour
    /// de la droite passant par `point` et dirigée par `axis`. Ce sont deux
    /// rotules, à `point` et à un mètre de là le long de l'axe.
    pub fn hinge_to_world(
        &mut self,
        body: BodyId,
        point: DVec3,
        axis: DVec3,
    ) -> Result<(), SimulationError> {
        let axis = Self::hinge_axis(axis)?;
        self.pin_to_world(body, point)?;
        if let Err(error) = self.pin_to_world(body, point + axis) {
            self.pins.pop();
            return Err(error);
        }
        let zero = self
            .world
            .spin(body)
            .map_or(DQuat::IDENTITY, |s| s.orientation);
        self.hinges.push(Hinge {
            body,
            point,
            axis,
            zero,
            limits: None,
            motor: None,
        });
        Ok(())
    }

    /// Butées de la charnière avec le monde du corps : angle (rad) entre `lower`
    /// et `upper`, compté depuis l'orientation qu'avait le corps à la pose de la
    /// charnière, positif autour de l'axe. Les bornes sont dans `(-π, π)`. Une
    /// butée est inélastique.
    pub fn set_hinge_limits(
        &mut self,
        body: BodyId,
        lower: f64,
        upper: f64,
    ) -> Result<(), SimulationError> {
        let pi = std::f64::consts::PI;
        let valid = lower.is_finite() && upper.is_finite() && -pi < lower && lower <= upper;
        if !(valid && upper < pi) {
            return Err(SimulationError::IncompatibleModel(
                "butées : -π < bas ≤ haut < π",
            ));
        }
        self.hinge_mut(body)?.limits = Some((lower, upper));
        self.wake(body);
        Ok(())
    }

    /// Moteur de la charnière avec le monde du corps : vise la vitesse angulaire
    /// `speed` (rad/s autour de l'axe) sans dépasser le couple `max_torque` (N·m).
    pub fn set_hinge_motor(
        &mut self,
        body: BodyId,
        speed: f64,
        max_torque: f64,
    ) -> Result<(), SimulationError> {
        if !(speed.is_finite() && max_torque.is_finite() && max_torque >= 0.0) {
            return Err(SimulationError::IncompatibleModel(
                "moteur : vitesse finie, couple maximal fini et positif",
            ));
        }
        self.hinge_mut(body)?.motor = Some((speed, max_torque));
        self.wake(body);
        Ok(())
    }

    fn hinge_mut(&mut self, body: BodyId) -> Result<&mut Hinge, SimulationError> {
        self.hinges
            .iter_mut()
            .find(|hinge| hinge.body == body)
            .ok_or(SimulationError::IncompatibleModel(
                "ce corps n'a pas de charnière avec le monde",
            ))
    }

    /// Charnière entre deux corps, d'axe `axis` passant par `point`.
    pub fn hinge_bodies(
        &mut self,
        a: BodyId,
        b: BodyId,
        point: DVec3,
        axis: DVec3,
    ) -> Result<(), SimulationError> {
        let axis = Self::hinge_axis(axis)?;
        self.pin_bodies(a, b, point)?;
        if let Err(error) = self.pin_bodies(a, b, point + axis) {
            self.pins.pop();
            return Err(error);
        }
        Ok(())
    }

    /// Axe de charnière normalisé ; refuse un axe nul ou non fini.
    fn hinge_axis(axis: DVec3) -> Result<DVec3, SimulationError> {
        if !axis.is_finite() || axis.length() == 0.0 {
            return Err(SimulationError::IncompatibleModel(
                "l'axe d'une charnière doit être fini et non nul",
            ));
        }
        Ok(axis.normalize())
    }

    /// Nombre de rotules.
    pub fn pin_count(&self) -> usize {
        self.pins.len()
    }

    /// Point d'un corps mobile, dans son repère, qui est en `point` dans le monde.
    fn local_point(&self, body: BodyId, point: DVec3) -> Result<DVec3, SimulationError> {
        if !point.is_finite() {
            return Err(SimulationError::NonFiniteInput("point de la rotule"));
        }
        let Some(particle) = self.world.particle(body) else {
            return Err(SimulationError::IncompatibleModel("corps mobile inconnu"));
        };
        if self.world.collider(body).is_none() {
            return Err(SimulationError::IncompatibleModel(
                "une rotule demande une forme de contact",
            ));
        }
        if !self.frame.is_inertial() {
            return Err(SimulationError::IncompatibleModel(
                "rotule dans un référentiel non inertiel",
            ));
        }
        let orientation = self
            .world
            .spin(body)
            .map_or(DQuat::IDENTITY, |s| s.orientation);
        Ok(orientation.inverse() * (point - particle.position().0))
    }

    /// Vrai si une rotule tient ce corps.
    fn is_pinned(&self, id: BodyId) -> bool {
        self.pins.iter().any(|pin| {
            pin.body == id || matches!(pin.target, PinTarget::Body(other, _) if other == id)
        })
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

    /// Déplace un corps mobile entre deux pas, sans changer sa vitesse, et le
    /// réveille. Un recouvrement créé ainsi est écarté au pas suivant.
    pub fn set_position(&mut self, id: BodyId, position: Position) -> Result<(), SimulationError> {
        let Some(particle) = self.world.particle(id) else {
            return Err(SimulationError::IncompatibleModel("corps mobile inconnu"));
        };
        let moved = Particle::new(position, particle.velocity(), particle.mass())?;
        self.wake(id);
        self.world.set_particle(id, moved);
        Ok(())
    }

    /// Mouvement de ces corps mobiles, pour l'annuler avec
    /// [`Simulation::restore`]. Un corps inconnu est ignoré.
    pub fn snapshot(&self, bodies: impl IntoIterator<Item = BodyId>) -> Snapshot {
        Snapshot(
            bodies
                .into_iter()
                .filter_map(|id| Some((id, self.world.particle(id)?, self.world.spin(id))))
                .collect(),
        )
    }

    /// Redonne aux corps, au bit près, la position, l'orientation et les vitesses
    /// de l'instantané. Un corps retiré depuis est ignoré. Un corps réveillé
    /// entre-temps le reste : il se rendormira.
    pub fn restore(&mut self, snapshot: &Snapshot) {
        for &(id, particle, spin) in &snapshot.0 {
            if self.world.particle(id).is_some() {
                self.world.set_particle(id, particle);
                self.world.set_spin(id, spin);
            }
        }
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
    /// (4000 itérations), la précision passe avant la vitesse. 60 tours pour
    /// les recouvrements : à 20, un tas de 125 cubes en gardait `0,5 mm`.
    pub fn use_interactive_contacts(&mut self, iterations: usize) {
        self.set_contact_effort(iterations, 60, 1e-5);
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

    /// Forme d'un corps (mobile ou fixe), si elle en a une.
    pub fn shape(&self, id: BodyId) -> Option<Arc<dyn Shape>> {
        self.world.shape(id)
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
            self.hinges.retain(|hinge| hinge.body != id);
            self.pins.retain(|pin| {
                pin.body != id && !matches!(pin.target, PinTarget::Body(other, _) if other == id)
            });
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

    /// Impulsions de contact du **prochain** pas si les corps `held` restaient
    /// exactement où ils sont, comme s'ils étaient fixes (soutenus par autre chose
    /// que cette simulation, par exemple un solide déformable). Les autres corps
    /// avancent normalement et s'appuient sur eux ou les uns sur les autres.
    ///
    /// Rien n'est modifié : ni les corps, ni le compteur de pas, ni la mémoire des
    /// contacts, ni les corps endormis. La résolution est celle de [`Self::advance`]
    /// (mêmes impulsions pour un décor fixe), sans réveiller les endormis. Donne ce
    /// que `advance` mesurerait pour un corps tenu, avant que le tenant ne les ait
    /// connues : de quoi compter le poids qu'il porte sans retard d'un pas.
    pub fn preview_support(&self, held: &[BodyId]) -> Result<Vec<ContactImpulse>, SimulationError> {
        let step = self
            .step
            .checked_add(1)
            .ok_or(SimulationError::StepCountOverflow)?;
        let mut next = self
            .world
            .dynamic_ids()
            .into_iter()
            .filter(|&id| !self.is_asleep(id) && !held.contains(&id))
            .map(|id| self.next_state(id, step))
            .collect::<Result<Vec<_>, SimulationError>>()?;
        // Mémoire des écarts neuve : l'aperçu n'abîme pas celle du vrai pas.
        let mut gaps = Gaps::default();
        gaps.set_compute(self.gaps.compute().clone());
        if self.sleep.is_some() {
            gaps.next_step(self.step_colliders());
        }
        let mut obstacles: Vec<Obstacle> = held
            .iter()
            .filter_map(|&id| {
                let position = self.world.particle(id)?.position().0;
                let orientation = self
                    .world
                    .spin(id)
                    .map_or(DQuat::IDENTITY, |spin| spin.orientation);
                Some((id, position, orientation, self.world.collider(id)?))
            })
            .collect();
        if let Some(sleep) = &self.sleep
            && sleep.count() > 0
        {
            obstacles.extend(sleep.obstacles(&movers(&self.world, &next)));
        }
        let mut report = self.report;
        let mut log = Log::default();
        self.resolve_contacts(
            &mut next,
            &obstacles,
            step,
            &mut gaps,
            &mut report,
            &mut log,
        )?;
        let mut impulses = log.impulses;
        if let Some(sleep) = &self.sleep {
            impulses.extend(sleep.impulses_copy());
        }
        Ok(impulses)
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
            .as_mut()
            .map_or_else(Vec::new, |sleep| sleep.impulses().to_vec());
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
                    may_sleep: may_sleep
                        && self.loads[body.id.index()].is_empty()
                        && !self.is_pinned(body.id),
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
                turned: None,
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
                    turned: None,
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
                    turned: None,
                });
            }
        }

        // Moment cinétique avant les contacts, pour ne reporter que leur effet.
        let before: Vec<DVec3> = solids.iter().map(|s| s.angular).collect();
        // Direction des forces extérieures du pas, pour la séparation.
        let pulls: Vec<DVec3> = solids
            .iter()
            .map(|s| (s.velocity - s.previous).normalize_or_zero())
            .collect();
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

        // Un corps dont un choc a changé la rotation pendant le pas garde
        // l'orientation suivie par le balayage, morceau par morceau : la tourner
        // sur tout le pas à sa vitesse finale la ferait trop tourner.
        let mut paths = vec![None; next.len()];
        for (solid, &index) in solids.iter().zip(&owners) {
            paths[index] = solid.turned;
        }
        for (body, path) in next.iter_mut().zip(paths) {
            if let Some(spin) = &mut body.spin {
                match path {
                    Some(orientation) if frame.is_none() => spin.orientation = orientation,
                    _ => turn(spin),
                }
            }
        }

        if !solids.is_empty() {
            for (solid, &index) in solids.iter_mut().zip(&owners) {
                if let Some(spin) = next[index].spin {
                    solid.orientation = spin.orientation;
                }
            }
            self.drive_hinges(&mut solids, next, &owners);
            // Rotules et contacts se défont l'une l'autre : on les alterne, en
            // finissant par les rotules (qui sont exactes).
            self.close_pins(&mut solids, next, &owners);
            let rounds = if self.pins.is_empty() { 1 } else { PIN_ROUNDS };
            for round in 0..rounds {
                if !contact::separate(&mut solids, &pulls, self.effort, gaps) && round + 1 == rounds
                {
                    report.unconverged_steps += 1;
                }
                if !self.pins.is_empty() {
                    self.close_pins(&mut solids, next, &owners);
                }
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

    /// Referme les rotules sur les états de fin de pas : positions et
    /// orientations d'abord, puis vitesses. Les contacts ont déjà agi ; une
    /// rotule qui s'oppose à un contact n'est pas résolue avec lui (voir la fiche).
    /// Moteur puis butées des charnières : changements de la rotation **autour
    /// du pivot**, donc compatibles avec les rotules qui suivent.
    fn drive_hinges(&self, solids: &mut [Solid], next: &mut [Next], owners: &[usize]) {
        let h = self.time_step.0;
        for hinge in &self.hinges {
            if hinge.limits.is_none() && hinge.motor.is_none() {
                continue;
            }
            let Some(rank) = owners
                .iter()
                .position(|&index| next[index].id == hinge.body)
            else {
                continue;
            };
            let solid = &mut solids[rank];
            let Some(spin) = &mut next[owners[rank]].spin else {
                continue;
            };
            let axis = hinge.axis;
            let inertia = world_inverse(spin.orientation, spin.inverse_inertia).inverse();
            let mass = 1.0 / solid.inverse_mass;
            // Inertie autour de l'axe passant par le pivot.
            let arm = solid.end - hinge.point;
            let about = axis.dot(inertia * axis) + mass * axis.cross(arm).length_squared();
            let rate = |spin: &Spin| {
                (world_inverse(spin.orientation, spin.inverse_inertia) * spin.momentum).dot(axis)
            };
            // Ajoute `change` à la vitesse angulaire autour de l'axe.
            let kick = |solid: &mut Solid, spin: &mut Spin, change: f64, arm: DVec3| {
                let inertia = world_inverse(spin.orientation, spin.inverse_inertia).inverse();
                spin.momentum += inertia * (axis * change);
                solid.velocity += (axis * change).cross(arm);
            };
            if let Some((target, torque)) = hinge.motor {
                let most = torque * h / about;
                let change = (target - rate(spin)).clamp(-most, most);
                kick(solid, spin, change, arm);
            }
            if let Some((lower, upper)) = hinge.limits {
                let twist = spin.orientation * hinge.zero.inverse();
                let raw = 2.0 * twist.xyz().dot(axis).atan2(twist.w);
                let pi = std::f64::consts::PI;
                let angle = (raw + pi).rem_euclid(2.0 * pi) - pi;
                let over = if angle > upper {
                    angle - upper
                } else if angle < lower {
                    angle - lower
                } else {
                    0.0
                };
                if over != 0.0 {
                    let turn = DQuat::from_axis_angle(axis, -over);
                    spin.orientation = (turn * spin.orientation).normalize();
                    solid.orientation = spin.orientation;
                    solid.end = hinge.point + turn * (solid.end - hinge.point);
                    let arm = solid.end - hinge.point;
                    let speed = rate(spin);
                    if speed * over > 0.0 {
                        kick(solid, spin, -speed, arm);
                    }
                }
            }
        }
    }

    fn close_pins(&self, solids: &mut [Solid], next: &mut [Next], owners: &[usize]) {
        if self.pins.is_empty() {
            return;
        }
        // Rang, parmi les corps de la résolution, de chaque corps mobile.
        let rank = |id: BodyId| owners.iter().position(|&index| next[index].id == id);
        let mut bodies: Vec<Rigid> = Vec::with_capacity(owners.len());
        for (solid, &index) in solids.iter().zip(owners) {
            let spin = next[index].spin;
            bodies.push(Rigid {
                position: solid.end,
                velocity: solid.velocity,
                orientation: spin.map_or(DQuat::IDENTITY, |s| s.orientation),
                // L'état enregistré est celui du début du pas.
                start_orientation: self
                    .world
                    .spin(next[index].id)
                    .map_or(DQuat::IDENTITY, |s| s.orientation),
                momentum: spin.map_or(DVec3::ZERO, |s| s.momentum),
                inverse_mass: solid.inverse_mass,
                inverse_inertia: spin.map_or(DMat3::ZERO, |s| s.inverse_inertia),
            });
        }
        let pins: Vec<Pin> = self
            .pins
            .iter()
            .filter_map(|pin| {
                let to = match pin.target {
                    PinTarget::World(point) => Target::World(point),
                    PinTarget::Body(other, local) => Target::Body(rank(other)?, local),
                };
                Some(Pin {
                    a: rank(pin.body)?,
                    local_a: pin.local,
                    to,
                })
            })
            .collect();
        joint::project(&mut bodies, &pins, self.time_step.0);
        for ((solid, &index), body) in solids.iter_mut().zip(owners).zip(&bodies) {
            solid.end = body.position;
            solid.velocity = body.velocity;
            if let Some(spin) = &mut next[index].spin {
                spin.orientation = body.orientation;
                spin.momentum = body.momentum;
                solid.orientation = body.orientation;
            }
        }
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
