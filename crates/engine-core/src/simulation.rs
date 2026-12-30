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
use crate::sleep::{Awake, Mover, Placed, SPEED, Sleeping, Touches, Woken};
use crate::solver::Solid;
use crate::world::World;
use crate::{
    BodyId, BodyState, Collider, ContactReport, EnergyBalance, ForceModel, Integrator, Medium,
    Particle, ReferenceFrame, Rotation, Shape, SimulationError,
};

mod debris;
mod lift;
mod passive;

use debris::Debris;
use lift::{Lifted, Outcome};

type Models = Vec<Box<dyn ForceModel>>;

/// État proposé pour un corps à la fin d'un pas.
#[derive(Clone, Copy)]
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
    /// Contacts rapides : nombre de corps mobiles éveillés à partir duquel ils servent,
    /// et rapport de masses au plus entre deux corps qui se touchent.
    fast: Option<(usize, f64)>,
    /// Impulsions de contact reprises au pas suivant.
    cache: Cache,
    /// Écarts entre pièces déjà calculés.
    gaps: Gaps,
    report: ContactReport,
    /// Impulsions de contact du dernier pas.
    impulses: Vec<ContactImpulse>,
    /// Corps endormis ; `None` tant que le sommeil n'est pas demandé.
    sleep: Option<Sleeping>,
    /// Corps au contact léger ([`Simulation::set_light_touch`]).
    touches: Touches,
    /// Corps qui subissent la scène sans agir sur elle ([`Simulation::set_debris`]).
    debris: Debris,
    /// Rotules entre corps, ou entre un corps et le monde.
    pins: Vec<Pinned>,
    hinges: Vec<Hinge>,
    /// Change à chaque modification de ce qu'un [`Checkpoint`] ne garde pas
    /// (corps, formes, lois, articulations, repère, sommeil).
    revision: u64,
    /// Bilan d'énergie demandé ([`Simulation::track_energy`]).
    track_energy: bool,
    /// Bilan d'énergie du dernier pas, et cumulé depuis le départ.
    energy_step: EnergyBalance,
    energy_total: EnergyBalance,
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

/// État dynamique complet d'une simulation ([`Simulation::checkpoint`]) : tous
/// les corps mobiles, le compteur de pas, la mémoire des contacts, les corps
/// endormis, les impulsions et le rapport des contacts. Restaurer puis avancer
/// redonne, au bit près, ce qu'aurait donné le pas depuis l'instant sauvegardé.
#[derive(Debug, Clone)]
pub struct Checkpoint {
    revision: u64,
    step: u64,
    bodies: Vec<(BodyId, Particle, Option<Spin>)>,
    cache: Cache,
    report: ContactReport,
    impulses: Vec<ContactImpulse>,
    sleep: Option<Sleeping>,
    debris: Debris,
    energy: (EnergyBalance, EnergyBalance),
}

/// Corps endormi pris comme obstacle fixe pendant un pas.
type Obstacle = (BodyId, DVec3, DQuat, Collider);

/// Corps éveillés qui heurtent, avec le déplacement proposé.
fn movers(world: &World, next: &[Next], touches: &Touches) -> Vec<Mover> {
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
                touch: touches.get(&body.id).copied(),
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

/// Erreur d'énergie des appuis (instant du contact dans le pas) retirée aux vitesses,
/// en part de l'énergie du groupe. Au-delà, elle est laissée : c'est un corps presque
/// immobile, que ce retrait figerait au début d'un basculement.
const SUPPORT_GAIN: f64 = 1e-2;

/// Écartement des contacts rapides : la tolérance est relative à la taille des
/// pièces. Le ressort des contacts résorbe le reste aux pas suivants.
const FAST_SEPARATION: Effort = Effort {
    iterations: 0,
    separations: 8,
    slop: 5e-4,
    economical: true,
    elastic: 0,
    turning: false,
    rough: false,
};

/// Recouvrement, relatif à la taille des pièces, au-delà duquel un pas rapide écarte
/// les corps, puis est refait avec le calcul exact si cela n'a pas suffi. Écarter à
/// chaque pas mangeait 6 % du poids d'une pile de 8 blocs.
const FAST_DEPTH: f64 = 2e-3;
/// Même limite avant de refaire le pas, dans un tas de gravats : quelques miettes un
/// peu trop enfoncées y faisaient refaire presque tous les pas.
const RUBBLE_DEPTH: f64 = 1e-2;

/// Écart au vol libre au-delà duquel un groupe de corps a touché autre chose que ses
/// propres membres (m). Un pas de chute libre à 120 Hz fait `3,4e-4 m`.
const FLIGHT: f64 = 1e-6;

/// Un corps écarté d'un recouvrement contre les forces a gagné de l'énergie
/// potentielle : `W = −F · Δx`. Elle est prise sur sa vitesse le long du
/// déplacement, comme s'il avait parcouru `Δx` sous ces forces :
/// `v_d² → v_d² − 2 W / m`, sans changer de sens. Le glissement et la rotation ne
/// changent pas. Retourne ce que cette vitesse n'a pas pu payer (J), à la charge du
/// groupe ([`lift::charge`]) ; négatif pour un corps descendu.
fn pay_for_lift(solid: &mut Solid, force: DVec3, from: DVec3) -> f64 {
    let shift = solid.end - from;
    let work = -force.dot(shift);
    let Some(along) = shift.try_normalize().filter(|_| work > 0.0) else {
        return work;
    };
    let speed = solid.velocity.dot(along);
    let left = (speed * speed - 2.0 * work * solid.inverse_mass)
        .max(0.0)
        .sqrt();
    solid.velocity += along * (left.copysign(speed) - speed);
    work - 0.5 * (speed * speed - left * left) / solid.inverse_mass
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
            fast: None,
            cache: Cache::default(),
            gaps: Gaps::default(),
            report: ContactReport::default(),
            impulses: Vec::new(),
            sleep: None,
            touches: Touches::new(),
            debris: Debris::default(),
            pins: Vec::new(),
            hinges: Vec::new(),
            revision: 0,
            track_energy: false,
            energy_step: EnergyBalance::default(),
            energy_total: EnergyBalance::default(),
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
        self.reconfigure();
        self.frame = frame;
        self.wake_all();
    }

    /// Laisse les groupes de corps immobiles **s'endormir** : ils ne sont plus
    /// calculés jusqu'à ce que quelque chose les atteigne ou leur retire un
    /// appui. Désactivé par défaut : c'est une approximation, qui suppose des
    /// champs constants dans le temps. Les corps portant leurs propres modèles
    /// et les repères non inertiels n'endorment rien.
    pub fn use_sleeping(&mut self) {
        self.reconfigure();
        self.sleep.get_or_insert_with(Sleeping::default);
    }

    /// Comme [`Simulation::use_sleeping`], et une partie d'un tas peut dormir
    /// seule : les corps immobiles, en équilibre, dont tous les appuis dorment ou
    /// sont fixes. Ce qui reste éveillé les touche sans les réveiller ; ils se
    /// réveillent quand la charge des corps éveillés sur eux change de plus de
    /// 5 % de leur poids, ou par un choc.
    pub fn use_partial_sleeping(&mut self) {
        self.use_sleeping();
        if let Some(sleep) = &mut self.sleep {
            sleep.partial = true;
        }
    }

    /// Déclare que le contact de ce corps est **léger** : il pousse d'au plus `force` N.
    /// Un corps au repos au moins cent fois plus lourd (`force` sous 1 % de son poids)
    /// s'endort et dort alors sans s'occuper de lui, et l'arrête comme un décor fixe. Il
    /// se réveille si la poussée dépasse quand même cette part, ou si un choc pouvait lui
    /// donner plus de 1 cm/s. Pour un personnage, ou une boule, qui ne s'endort jamais.
    /// Sans effet sans [`Simulation::use_sleeping`]. `None` annule.
    pub fn set_light_touch(
        &mut self,
        id: BodyId,
        force: Option<f64>,
    ) -> Result<(), SimulationError> {
        if force.is_some_and(|force| !(force.is_finite() && force >= 0.0)) {
            return Err(SimulationError::NonFiniteInput("force"));
        }
        if self.world.particle(id).is_none() {
            return Err(SimulationError::IncompatibleModel("corps mobile inconnu"));
        }
        self.reconfigure();
        match force {
            Some(force) => self.touches.insert(id, force),
            None => self.touches.remove(&id),
        };
        Ok(())
    }

    /// Annule [`Simulation::use_sleeping`] : les corps endormis se réveillent et
    /// plus aucun ne s'endort.
    pub fn stop_sleeping(&mut self) {
        self.reconfigure();
        self.wake_all();
        self.sleep = None;
    }

    /// Vrai si le corps dort.
    pub fn is_asleep(&self, id: BodyId) -> bool {
        self.debris.is_still(id) || self.sleep.as_ref().is_some_and(|s| s.is_asleep(id))
    }

    /// Nombre de corps endormis.
    pub fn sleeping_bodies(&self) -> usize {
        self.debris.still() + self.sleep.as_ref().map_or(0, Sleeping::count)
    }

    /// Fait d'un corps mobile un **débris** : il heurte les autres corps et s'y
    /// pose, mais eux ne le sentent pas, et deux débris se traversent. Beaucoup
    /// moins cher quand de nombreux petits morceaux tombent ensemble ; à réserver
    /// à des corps légers devant ceux qu'ils touchent. Définitif : redevenu
    /// ordinaire, un débris pourrait se trouver dans un autre. Refusé pour un corps
    /// articulé ou sans forme. Ses contacts ne figurent pas dans
    /// [`Self::contact_impulses`], ni son énergie dans [`Self::energy_balance`].
    pub fn set_debris(&mut self, id: BodyId) -> Result<(), SimulationError> {
        if self.world.particle(id).is_none()
            || self.world.collider(id).is_none()
            || self.is_pinned(id)
        {
            return Err(SimulationError::IncompatibleModel(
                "un débris est un corps mobile, avec une forme et sans articulation",
            ));
        }
        self.revision = self.revision.wrapping_add(1);
        self.wake(id);
        self.debris.insert(id);
        Ok(())
    }

    /// Vrai si le corps est un débris ([`Self::set_debris`]).
    pub fn is_debris(&self, id: BodyId) -> bool {
        self.debris.contains(id)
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
        self.reconfigure();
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
        self.reconfigure();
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
        self.reconfigure();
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
        self.reconfigure();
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

    /// Sauvegarde l'état dynamique complet, pour revenir en arrière avec
    /// [`Simulation::restore_checkpoint`]. Copie tous les corps mobiles : plus
    /// coûteux qu'un [`Snapshot`] de quelques corps.
    pub fn checkpoint(&self) -> Checkpoint {
        Checkpoint {
            revision: self.revision,
            step: self.step,
            bodies: self
                .world
                .dynamic_ids()
                .into_iter()
                .filter_map(|id| Some((id, self.world.particle(id)?, self.world.spin(id))))
                .collect(),
            cache: self.cache.clone(),
            report: self.report,
            impulses: self.impulses.clone(),
            sleep: self.sleep.clone(),
            debris: self.debris.clone(),
            energy: (self.energy_step, self.energy_total),
        }
    }

    /// Revient exactement à l'état du point de sauvegarde : corps, compteur de pas,
    /// sommeil, mémoire et rapport des contacts. Seuls des pas et des changements
    /// d'état (impulsion, position, rotation) peuvent l'avoir suivi : après un
    /// changement de configuration (corps ajouté ou retiré, forme, loi,
    /// articulation, repère, sommeil activé ou arrêté), il est refusé et rien ne
    /// change. L'effort des contacts et le calcul parallèle ne sont pas restaurés.
    pub fn restore_checkpoint(&mut self, checkpoint: &Checkpoint) -> Result<(), SimulationError> {
        if checkpoint.revision != self.revision {
            return Err(SimulationError::StaleCheckpoint);
        }
        for &(id, particle, spin) in &checkpoint.bodies {
            self.world.set_particle(id, particle);
            self.world.set_spin(id, spin);
        }
        self.step = checkpoint.step;
        self.cache = checkpoint.cache.clone();
        self.report = checkpoint.report;
        self.impulses = checkpoint.impulses.clone();
        self.sleep = checkpoint.sleep.clone();
        self.debris = checkpoint.debris.clone();
        (self.energy_step, self.energy_total) = checkpoint.energy;
        Ok(())
    }

    /// Note un changement de configuration : les points de sauvegarde antérieurs
    /// ne sont plus restaurables.
    fn reconfigure(&mut self) {
        self.debris.wake_all();
        self.revision = self.revision.wrapping_add(1);
    }

    fn wake(&mut self, id: BodyId) {
        self.debris.wake(id);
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
            economical: self.effort.economical,
            elastic: self.effort.elastic,
            turning: false,
            rough: false,
        };
    }

    /// Séparation **économe**, une approximation d'Optimix
    /// ([ADR 0024](../../../.agents/design/adr/0024-simulmax-and-optimix-as-settings.md)) :
    /// quand l'écartement des recouvrements ne réduit plus assez le pire
    /// recouvrement, il passe tout de suite à son repli (propagation des chocs)
    /// au lieu d'épuiser ses tours. Moins de calcul quand des débris
    /// s'entassent ; les positions changent un peu, les recouvrements restent
    /// dans la même tolérance. Désactivée par défaut.
    pub fn use_economical_separation(&mut self) {
        self.effort.economical = true;
    }

    /// Annule [`Simulation::use_economical_separation`].
    pub fn stop_economical_separation(&mut self) {
        self.effort.economical = false;
    }

    /// Passages au plus consacrés à un groupe de chocs élastiques en fin de pas,
    /// une approximation d'Optimix
    /// ([ADR 0024](../../../.agents/design/adr/0024-simulmax-and-optimix-as-settings.md)).
    /// `4000` par défaut ; jamais moins que l'effort demandé pour les appuis. Un
    /// groupe arrêté avant la fin ne gagne pas d'énergie, mais ses rebonds sont
    /// moins précis.
    pub fn set_elastic_effort(&mut self, iterations: usize) {
        self.effort.elastic = iterations;
    }

    /// Annule [`Simulation::set_elastic_effort`].
    pub fn stop_elastic_effort(&mut self) {
        self.effort.elastic = Effort::default().elastic;
    }

    /// Contacts **rapides** pour les tas, une approximation d'Optimix
    /// ([ADR 0024](../../../.agents/design/adr/0024-simulmax-and-optimix-as-settings.md)) :
    /// dès que `from` corps mobiles sont éveillés, les contacts du pas sont cherchés
    /// une fois, puis résolus en 16 sous-pas d'une passe. Un pas ne crée jamais
    /// d'énergie. Les efforts et les positions sont moins précis, et des
    /// recouvrements de l'ordre du dixième de millimètre restent.
    ///
    /// Le calcul ordinaire sert sous ce nombre de corps, pour un pas qui laisserait un
    /// recouvrement profond, et quand deux corps mobiles qui se touchent ont des masses
    /// dans un rapport de plus de `ratio`. Jusqu'à 30, un empilement se pose comme avec
    /// lui ; au-delà de 60, il finit par s'écrouler. `f64::INFINITY` l'accepte, ainsi
    /// que des efforts faux au repos : seulement pour un tas de gravats. Sans effet dans un repère en rotation ou avec des rotules ou des
    /// charnières. Désactivés par défaut.
    pub fn use_fast_contacts(&mut self, from: usize, ratio: f64) {
        self.fast = Some((from, ratio));
    }

    /// Annule [`Simulation::use_fast_contacts`].
    pub fn stop_fast_contacts(&mut self) {
        self.fast = None;
    }

    /// Ajoute un corps mobile entre deux pas, avec ses modèles propres.
    pub fn add_body(
        &mut self,
        particle: Particle,
        forces: Vec<Box<dyn ForceModel>>,
    ) -> Result<BodyId, SimulationError> {
        check_models(self.fields.iter().chain(&forces), None)?;
        self.reconfigure();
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
        self.reconfigure();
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

    /// Change la masse (kg) et la forme d'un corps mobile, qui garde sa place et ses
    /// vitesses : il fond, par exemple. La conservation de la masse est à la charge de
    /// l'appelant.
    pub fn reshape(
        &mut self,
        id: BodyId,
        mass: Mass,
        collider: Collider,
    ) -> Result<(), SimulationError> {
        let Some(before) = self.world.particle(id) else {
            return Err(SimulationError::IncompatibleModel("corps mobile inconnu"));
        };
        let spin = self.rotation(id);
        let changed = Particle::new(before.position(), before.velocity(), mass)?;
        self.world.set_particle(id, changed);
        if let Err(error) = self.set_collider(id, collider) {
            self.world.set_particle(id, before);
            return Err(error);
        }
        if let Some(spin) = spin.filter(|_| self.world.spin(id).is_some()) {
            self.set_rotation(id, spin.orientation, spin.angular_velocity)?;
        }
        Ok(())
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
        self.reconfigure();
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
        self.reconfigure();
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
        self.debris.remove(id);
        self.touches.remove(&id);
        let removed = self.world.despawn(id);
        if removed {
            self.reconfigure();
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
    /// Le pas est tout ou rien : si un seul corps échoue, aucun n'est modifié, le
    /// compteur ne change pas, et ce que le pas avait réveillé se rendort avec sa
    /// mémoire des contacts.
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
            .filter(|&id| !self.is_asleep(id) && !self.is_debris(id) && !held.contains(&id))
            .map(|id| self.next_state(id, step))
            .collect::<Result<Vec<_>, SimulationError>>()?;
        // Mémoire des écarts neuve : l'aperçu n'abîme pas celle du vrai pas.
        let mut gaps = Gaps::default();
        gaps.set_compute(self.gaps.compute().clone());
        if self.sleep.is_some() {
            gaps.next_step(self.step_colliders());
        }
        // Ce que le vrai pas réveillerait avance aussi, sauf les corps tenus ; leur
        // départ à chaud est celui que le réveil rendrait.
        let mut woken = Vec::new();
        let mut warm = None;
        if let Some(sleep) = &self.sleep
            && sleep.count() > 0
        {
            woken = sleep.reached(&movers(&self.world, &next, &self.touches), &mut gaps);
            if !woken.is_empty() {
                for id in sleep.members(&woken) {
                    if !held.contains(&id) {
                        next.push(self.next_state(id, step)?);
                    }
                }
                next.sort_by_key(|body| body.id);
                warm = Some(sleep.warm_cache(&woken, &self.cache));
            }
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
            // Un corps tenu y est déjà, même s'il dort ; un réveillé avance.
            let awake = sleep.members(&woken);
            let sleepers = sleep.obstacles(&movers(&self.world, &next, &self.touches));
            obstacles.extend(
                sleepers
                    .into_iter()
                    .filter(|(id, ..)| !held.contains(id) && !awake.contains(id)),
            );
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
            warm.as_ref().unwrap_or(&self.cache),
        )?;
        let mut impulses = log.impulses;
        if let Some(sleep) = &self.sleep {
            impulses.extend(sleep.impulses_copy(&woken));
        }
        Ok(impulses)
    }

    fn advance_with(&mut self, step: u64, gaps: &mut Gaps) -> Result<(), SimulationError> {
        // Calculer tous les nouveaux états avant d'en écrire un seul.
        let next = self
            .world
            .dynamic_ids()
            .into_iter()
            .filter(|&id| !self.is_asleep(id) && !self.is_debris(id))
            .map(|id| self.next_state(id, step))
            .collect::<Result<Vec<_>, SimulationError>>()?;
        // Avec le sommeil, la mémoire des écarts sert avant la résolution.
        if self.sleep.is_some() {
            gaps.next_step(self.step_colliders());
        }
        // Réveiller ce qui va être atteint, avant de résoudre ; le rendormir si
        // le pas échoue.
        let mut woken = Woken::default();
        if let Some(sleep) = &mut self.sleep
            && sleep.count() > 0
        {
            let movers = movers(&self.world, &next, &self.touches);
            woken = sleep.disturb(&movers, &mut self.cache, gaps);
        }
        let (next, cache, report, log) = match self.resolve_step(next, &woken, step, gaps) {
            Ok(resolved) => resolved,
            Err(error) => {
                if let Some(sleep) = &mut self.sleep {
                    sleep.undo(woken, &mut self.cache);
                }
                return Err(error);
            }
        };
        let debris = match self.resolve_debris(&next, step, gaps.compute()) {
            Ok(debris) => debris,
            Err(error) => {
                if let Some(sleep) = &mut self.sleep {
                    sleep.undo(woken, &mut self.cache);
                }
                return Err(error);
            }
        };
        // Énergie des corps éveillés avant le pas : les dormeurs ne changent pas.
        let track = self.track_energy;
        let before: f64 = if track {
            next.iter().map(|body| self.energy_of(body.id).0).sum()
        } else {
            0.0
        };
        let mut energy = log.energy;
        for body in &next {
            self.world.set_particle(body.id, body.particle);
            if body.spin.is_some() {
                self.world.set_spin(body.id, body.spin);
            }
        }
        self.cache = cache;
        self.commit_debris(debris);
        self.report = report;
        self.step = step;

        let mut impulses = log.impulses;
        let kept: Vec<ContactImpulse> = self
            .sleep
            .as_mut()
            .map_or_else(Vec::new, |sleep| sleep.impulses().to_vec());
        energy.sleep = self.settle(&next, &impulses, gaps)?;
        impulses.extend(kept);
        self.impulses = impulses;
        if track {
            let after: f64 = next.iter().map(|body| self.energy_of(body.id).0).sum();
            energy.total = after - before;
            energy.residual = energy.total
                - (energy.contacts
                    + energy.actuators
                    + energy.constraints
                    + energy.correction
                    + energy.sleep);
            self.energy_step = energy;
            self.energy_total += energy;
        }
        Ok(())
    }

    /// Résout un pas sans rien écrire : états proposés `next`, plus les corps
    /// réveillés `woken`, contre les dormeurs proches.
    fn resolve_step(
        &self,
        mut next: Vec<Next>,
        woken: &Woken,
        step: u64,
        gaps: &mut Gaps,
    ) -> Result<(Vec<Next>, Cache, ContactReport, Log), SimulationError> {
        let mut any = false;
        for id in woken.ids() {
            next.push(self.next_state(id, step)?);
            any = true;
        }
        if any {
            next.sort_by_key(|body| body.id);
        }
        let mut obstacles = Vec::new();
        if let Some(sleep) = &self.sleep
            && sleep.count() > 0
        {
            obstacles = sleep.obstacles(&movers(&self.world, &next, &self.touches));
        }
        let mut report = self.report;
        let mut log = Log::default();
        let cache = self.resolve_contacts(
            &mut next,
            &obstacles,
            step,
            gaps,
            &mut report,
            &mut log,
            &self.cache,
        )?;
        Ok((next, cache, report, log))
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
    ) -> Result<f64, SimulationError> {
        if self.sleep.is_none() {
            return Ok(0.0);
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
                    force: if body.particle.velocity().0.length() <= SPEED {
                        self.pull(body)
                    } else {
                        DVec3::ZERO
                    },
                    mass: body.particle.mass().0,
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
            return Ok(0.0);
        };
        let mut change = 0.0;
        let track = self.track_energy;
        // Réveillés immobiles : rien d'autre à changer.
        sleep.check_loads(impulses, &mut self.cache);
        sleep.check_touches(impulses, &self.touches, h, &mut self.cache);
        let (rule, cache) = ((&self.touches, h), &mut self.cache);
        for id in sleep.settle(&awake, &fixed, impulses, rule, cache, gaps) {
            if track {
                change -= self.energy_of(id).0;
            }
            let particle = self.state(id);
            let still = Particle::new(particle.position(), Velocity(DVec3::ZERO), particle.mass())?;
            self.world.set_particle(id, still);
            if let Some(mut spin) = self.world.spin(id) {
                spin.momentum = DVec3::ZERO;
                self.world.set_spin(id, Some(spin));
            }
            if track {
                change += self.energy_of(id).0;
            }
        }
        Ok(change)
    }

    /// Applique les contacts aux états proposés, puis fait tourner les corps. Un pas
    /// rapide qui laisse un recouvrement profond est refait avec le calcul exact.
    #[allow(clippy::too_many_arguments)]
    fn resolve_contacts(
        &self,
        next: &mut [Next],
        obstacles: &[Obstacle],
        step: u64,
        gaps: &mut Gaps,
        report: &mut ContactReport,
        log: &mut Log,
        warm: &Cache,
    ) -> Result<Cache, SimulationError> {
        let colliding = || next.iter().filter(|b| self.world.collider(b.id).is_some());
        if let Some((from, ratio)) = self.fast
            && colliding().count() >= from
            && self.frame.is_inertial()
            && self.pins.is_empty()
            && self.hinges.is_empty()
        {
            let mut tried = next.to_vec();
            let done = self.resolve_with(
                Some(ratio),
                &mut tried,
                obstacles,
                step,
                gaps,
                report,
                log,
                warm,
            )?;
            if let Some(cache) = done {
                next.copy_from_slice(&tried);
                return Ok(cache);
            }
            *log = Log::default();
        }
        let done = self.resolve_with(None, next, obstacles, step, gaps, report, log, warm)?;
        Ok(done.unwrap_or_default())
    }

    /// [`Self::resolve_contacts`] d'une seule façon, rapide avec ce rapport de masses au
    /// plus. `None` : le calcul rapide ne convient pas à ce pas.
    #[allow(clippy::too_many_arguments)]
    fn resolve_with(
        &self,
        fast: Option<f64>,
        next: &mut [Next],
        obstacles: &[Obstacle],
        step: u64,
        gaps: &mut Gaps,
        report: &mut ContactReport,
        log: &mut Log,
        warm: &Cache,
    ) -> Result<Option<Cache>, SimulationError> {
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
                actuator: 0.0,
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

        // Écart total au vol libre des corps de la résolution, après chaque étape :
        // le bilan d'énergie par cause.
        let track = self.track_energy;
        let stage = |motions: &[Motion], solids: &[Solid], next: &[Next]| -> f64 {
            if !track {
                return 0.0;
            }
            motions
                .iter()
                .zip(solids)
                .zip(&owners)
                .map(|((motion, solid), &index)| {
                    let rotation = rotation_energy(next[index].spin);
                    balance::excess(motion, solid.end, solid.velocity, rotation)
                })
                .sum()
        };
        // L'état proposé par l'intégrateur s'écarte déjà du vol libre exact quand
        // les forces dépendent de la vitesse ou de la position : cet écart n'est pas
        // dû aux contacts.
        let proposed = stage(&motions, &solids, next);
        // Moment cinétique avant les contacts, pour ne reporter que leur effet.
        let before: Vec<DVec3> = solids.iter().map(|s| s.angular).collect();
        // Travail des moteurs de charnière, par corps : il n'est pas créé par les
        // contacts et le bilan ne doit pas le retirer.
        let mut work = vec![0.0; owners.len()];
        // Direction des forces extérieures du pas, pour la séparation.
        let pulls: Vec<DVec3> = solids
            .iter()
            .map(|s| (s.velocity - s.previous).normalize_or_zero())
            .collect();
        if !solids.is_empty() {
            cache = match fast {
                None => contact::solve(&mut solids, h, self.effort, warm, gaps, report, log),
                Some(ratio) => {
                    match contact::solve_fast(&mut solids, (h, ratio), warm, gaps, log) {
                        Some(cache) => cache,
                        None => return Ok(None),
                    }
                }
            };
        }
        for ((solid, &index), angular) in solids.iter().zip(&owners).zip(&before) {
            if let Some(spin) = &mut next[index].spin
                && solid.angular != *angular
            {
                spin.momentum += solid.inverse_inertia.inverse() * (solid.angular - *angular);
            }
        }
        let after_contacts = stage(&motions, &solids, next);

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

        let after_turn = stage(&motions, &solids, next);
        if let Some(ratio) = fast {
            // Un tas de gravats se passe d'efforts justes, pas une pile.
            let fair = ratio.is_finite();
            let fits = self.finish_fast(
                &mut solids,
                next,
                &owners,
                &mut motions,
                &pulls,
                gaps,
                log,
                fair,
            );
            if !fits {
                return Ok(None);
            }
        } else if !solids.is_empty() {
            for (solid, &index) in solids.iter_mut().zip(&owners) {
                if let Some(spin) = next[index].spin {
                    solid.orientation = spin.orientation;
                }
            }
            work = self.drive_hinges(&mut solids, next, &owners);
            // Un morceau écrasé ne pivote pas en soulevant ce qui l'écrase. Son
            // moment cinétique ne change pas : le pas suivant résoudra ses appuis.
            let starts: Vec<Option<DQuat>> = solids
                .iter()
                .enumerate()
                .map(|(rank, _)| {
                    let id = next[*owners.get(rank)?].id;
                    let spin = self.world.spin(id).filter(|_| !self.is_pinned(id))?;
                    Some(spin.orientation)
                })
                .collect();
            for rank in contact::untwist(&mut solids, &starts, gaps) {
                if let Some(spin) = &mut next[owners[rank]].spin {
                    spin.orientation = solids[rank].orientation;
                }
            }
            // Rotules et contacts se défont l'une l'autre : on les alterne, en
            // finissant par les rotules (qui sont exactes).
            self.close_pins(&mut solids, next, &owners);
            let rounds = if self.pins.is_empty() { 1 } else { PIN_ROUNDS };
            let effort = Effort {
                turning: self.pins.is_empty() && self.hinges.is_empty() && frame.is_none(),
                ..self.effort
            };
            // Corps remis à leur pose de départ, faute de pouvoir payer ce que leur
            // séparation soulève : un décor fixe pour les autres.
            let mut undone = vec![false; motions.len()];
            let resolved: Vec<DVec3> = solids.iter().map(|s| s.end).collect();
            let mut first = true;
            loop {
                let mut pushed = Vec::new();
                let mut bills = vec![0.0; motions.len()];
                let masses: Vec<f64> = solids.iter().map(|s| s.inverse_mass).collect();
                for (solid, _) in solids.iter_mut().zip(&undone).filter(|(_, u)| **u) {
                    solid.inverse_mass = 0.0;
                }
                for round in 0..rounds {
                    let from: Vec<DVec3> = solids.iter().map(|s| s.end).collect();
                    let clear = contact::separate(&mut solids, &pulls, effort, gaps, &mut pushed);
                    if !clear && first && round + 1 == rounds {
                        report.unconverged_steps += 1;
                    }
                    // Un groupe en vol paie ensemble ([`lift::charge`]) : chacun payant sur sa
                    // vitesse, chute comprise, le groupe changerait d'élan. Un groupe qui a
                    // touché un appui pendant le pas n'est pas en vol.
                    let mut floating = vec![false; motions.len()];
                    if self.pins.is_empty() && frame.is_none() {
                        let links: Vec<_> = pushed.iter().chain(&log.touching).copied().collect();
                        for (members, anchored) in
                            balance::groups(motions.len(), &links, |i| undone[i])
                        {
                            members.iter().for_each(|&i| floating[i] = !anchored);
                        }
                    }
                    for (i, motion) in motions.iter().enumerate().filter(|(i, _)| !undone[*i]) {
                        bills[i] += if floating[i] {
                            -motion.force.dot(solids[i].end - from[i])
                        } else {
                            pay_for_lift(&mut solids[i], motion.force, from[i])
                        };
                    }
                    if !self.pins.is_empty() {
                        self.close_pins(&mut solids, next, &owners);
                    }
                }
                for (solid, mass) in solids.iter_mut().zip(masses) {
                    solid.inverse_mass = mass;
                }
                for (solid, &index) in solids.iter().zip(&owners) {
                    if let Some(spin) = &mut next[index].spin {
                        spin.orientation = solid.orientation;
                    }
                }
                first = false;
                let lifted: Vec<Lifted> = motions
                    .iter()
                    .zip(&solids)
                    .zip(&owners)
                    .zip(bills.into_iter().zip(&work))
                    .map(|(((motion, solid), &index), (bill, work))| {
                        let rotation = rotation_energy(next[index].spin);
                        Lifted {
                            mass: motion.mass,
                            force: motion.force,
                            velocity: solid.velocity,
                            rotation,
                            bill,
                            gain: balance::excess(motion, solid.end, solid.velocity, rotation)
                                - work,
                        }
                    })
                    .collect();
                let kept = |i: usize| frame.is_some() || self.is_pinned(next[owners[i]].id);
                let mut again = false;
                for (members, outcome) in lift::charge(&lifted, &pushed, |i| undone[i], kept, h) {
                    match outcome {
                        Outcome::Slowed { drift, factor } => {
                            for i in members {
                                let velocity = &mut solids[i].velocity;
                                *velocity = drift + (*velocity - drift) * factor;
                                if let Some(spin) = &mut next[owners[i]].spin {
                                    spin.momentum *= factor;
                                }
                            }
                        }
                        Outcome::Undone { anchored } => {
                            // Un groupe en vol garde le vol libre de son centre de
                            // masse. S'il s'en écarte, d'autres corps le portent : y
                            // revenir l'enfoncerait dans son appui.
                            let mean = |value: &dyn Fn(usize) -> DVec3| -> DVec3 {
                                let mass: f64 = members.iter().map(|&i| motions[i].mass).sum();
                                let sum = members.iter().map(|&i| value(i) * motions[i].mass);
                                sum.sum::<DVec3>() / mass
                            };
                            let strayed = mean(&|i| resolved[i] - motions[i].free_position);
                            let (shift, drift) = if anchored || strayed.length() > FLIGHT {
                                (DVec3::ZERO, DVec3::ZERO)
                            } else {
                                (
                                    mean(&|i| motions[i].free_position - solids[i].start),
                                    mean(&|i| motions[i].free_velocity),
                                )
                            };
                            for i in members {
                                let id = next[owners[i]].id;
                                solids[i].end = solids[i].start + shift;
                                solids[i].velocity = drift;
                                if let Some(spin) = &mut next[owners[i]].spin {
                                    let start = self.world.spin(id).unwrap_or(*spin);
                                    spin.orientation = start.orientation;
                                    spin.momentum = DVec3::ZERO;
                                    solids[i].orientation = start.orientation;
                                }
                                undone[i] = true;
                                again = true;
                            }
                        }
                    }
                }
                if !again {
                    break;
                }
            }
        }

        // Un contact est passif : retirer l'énergie qu'il aurait créée.
        for (((motion, solid), &index), &work) in
            motions.iter_mut().zip(&solids).zip(&owners).zip(&work)
        {
            motion.actuator = work;
            motion.position = solid.end;
            motion.velocity = solid.velocity;
            motion.rotation = rotation_energy(next[index].spin);
        }
        let after_constraints = stage(&motions, &solids, next);
        let actuators: f64 = work.iter().sum();
        let mut spins = balance::dissipate(&mut motions, &log.links, f64::INFINITY);
        for (motion, factor) in motions.iter_mut().zip(&spins) {
            motion.rotation *= factor * factor;
        }
        let trims = balance::dissipate(&mut motions, &log.touching, SUPPORT_GAIN);
        for (spin, trim) in spins.iter_mut().zip(trims) {
            *spin *= trim;
        }
        let mut after_correction = 0.0;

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
            if track {
                after_correction += balance::excess(
                    &motion,
                    solid.end,
                    motion.velocity,
                    rotation_energy(body.spin),
                );
            }
            body.particle = Particle::new(
                Position(solid.end),
                Velocity(motion.velocity),
                body.particle.mass(),
            )
            .map_err(|_| SimulationError::NonFiniteStep(step, body.id))?;
        }
        log.energy = EnergyBalance {
            contacts: after_contacts - proposed,
            actuators,
            constraints: after_constraints - after_turn - actuators,
            correction: after_correction - after_constraints,
            ..EnergyBalance::default()
        };
        Ok(Some(cache))
    }

    /// Fin d'un pas de contacts rapides : écarte les recouvrements restants, puis
    /// fait payer ce travail ([`passive::settle`]). Faux s'il reste un recouvrement
    /// trop profond ou, si `fair`, des efforts faux dans un groupe presque immobile.
    #[allow(clippy::too_many_arguments)]
    fn finish_fast(
        &self,
        solids: &mut [Solid],
        next: &mut [Next],
        owners: &[usize],
        motions: &mut [Motion],
        pulls: &[DVec3],
        gaps: &mut Gaps,
        log: &mut Log,
        fair: bool,
    ) -> bool {
        for (solid, &index) in solids.iter_mut().zip(owners) {
            if let Some(spin) = next[index].spin {
                solid.orientation = spin.orientation;
            }
        }
        let from: Vec<DVec3> = solids.iter().map(|s| s.end).collect();
        // Les liens du bilan ordinaire n'ont plus d'usage : celui-ci est complet.
        let mut links = std::mem::take(&mut log.touching);
        // Un tas de gravats se passe aussi d'un écartement poussé.
        let effort = Effort {
            rough: !fair,
            ..FAST_SEPARATION
        };
        let mut clear = !contact::deep(solids, FAST_DEPTH, gaps)
            || contact::separate(solids, pulls, effort, gaps, &mut links);
        for ((motion, solid), &index) in motions.iter_mut().zip(&*solids).zip(owners) {
            motion.position = solid.end;
            motion.velocity = solid.velocity;
            motion.rotation = next[index]
                .spin
                .map_or(0.0, |s| 0.5 * s.angular_velocity().dot(s.momentum));
        }
        let shifts: Vec<DVec3> = solids.iter().zip(from).map(|(s, f)| s.end - f).collect();
        let starts: Vec<DVec3> = solids.iter().map(|s| s.start).collect();
        for payment in passive::settle(motions, &starts, &shifts, &links, self.time_step.0) {
            if payment.unfair && fair {
                return false;
            }
            clear &= payment.shift == 1.0 && payment.back.is_none();
            for i in payment.members {
                let (solid, body) = (&mut solids[i], &mut next[owners[i]]);
                solid.end = match payment.back {
                    Some(shift) => solid.start + shift,
                    None => solid.end - shifts[i] * (1.0 - payment.shift),
                };
                solid.velocity = payment.drift + (solid.velocity - payment.drift) * payment.speed;
                if let Some(spin) = &mut body.spin {
                    spin.momentum *= payment.speed;
                    if payment.back.is_some() {
                        let start = self.world.spin(body.id).unwrap_or(*spin);
                        spin.orientation = start.orientation;
                        solid.orientation = start.orientation;
                    }
                }
            }
        }
        let most = if fair { FAST_DEPTH } else { RUBBLE_DEPTH };
        clear || !contact::deep(solids, most, gaps)
    }

    /// Referme les rotules sur les états de fin de pas : positions et
    /// orientations d'abord, puis vitesses. Les contacts ont déjà agi ; une
    /// rotule qui s'oppose à un contact n'est pas résolue avec lui (voir la fiche).
    /// Moteur puis butées des charnières : changements de la rotation **autour
    /// du pivot**, donc compatibles avec les rotules qui suivent. Retourne, par
    /// rang dans `owners`, l'énergie cinétique que les moteurs ont donnée (J).
    fn drive_hinges(&self, solids: &mut [Solid], next: &mut [Next], owners: &[usize]) -> Vec<f64> {
        let h = self.time_step.0;
        let mut work = vec![0.0; owners.len()];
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
            // Énergie cinétique du corps, translation et rotation.
            let energy = |solid: &Solid, spin: &Spin| {
                let angular = world_inverse(spin.orientation, spin.inverse_inertia) * spin.momentum;
                0.5 * (mass * solid.velocity.length_squared() + angular.dot(spin.momentum))
            };
            if let Some((target, torque)) = hinge.motor {
                let most = torque * h / about;
                let change = (target - rate(spin)).clamp(-most, most);
                let before = energy(solid, spin);
                kick(solid, spin, change, arm);
                work[rank] += energy(solid, spin) - before;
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
        work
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

    /// Force des champs et des modèles sur un corps dans l'état donné, en N.
    fn pull(&self, body: &Next) -> DVec3 {
        let shape = self.world.shape(body.id);
        let state = BodyState {
            particle: body.particle,
            shape: shape.as_deref(),
            orientation: body.spin.map_or(DQuat::IDENTITY, |s| s.orientation),
            angular_velocity: body.spin.map_or(DVec3::ZERO, |s| s.angular_velocity()),
        };
        self.models(body.id)
            .map(|model| model.force(&state, self.time()).0)
            .sum()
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

    /// Tient le bilan d'énergie par cause à chaque pas ([`EnergyBalance`]), à partir
    /// du pas suivant. Désactivé par défaut : c'est un diagnostic, qui évalue deux
    /// fois l'énergie de chaque corps éveillé par pas. Ne change pas le calcul.
    pub fn track_energy(&mut self) {
        self.track_energy = true;
    }

    /// Bilan d'énergie du dernier pas, par cause ([`EnergyBalance`]) ; nul tant que
    /// [`Self::track_energy`] n'est pas demandé.
    pub fn step_energy_balance(&self) -> EnergyBalance {
        self.energy_step
    }

    /// Bilan d'énergie cumulé depuis [`Self::track_energy`], par cause. Les changements faits
    /// entre deux pas (impulsion, déplacement, corps ajouté) n'y entrent pas.
    pub fn energy_balance(&self) -> EnergyBalance {
        self.energy_total
    }

    /// Pas de temps fixe `h`.
    pub fn time_step(&self) -> Time {
        self.time_step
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
