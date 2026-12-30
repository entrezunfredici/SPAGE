//! Pièces construites, regroupées en corps rigides qui se fusionnent à la pose et
//! se séparent à la rupture.

use std::cell::RefCell;
use std::collections::{BTreeMap, BTreeSet};
use std::sync::{Arc, OnceLock};

use engine_core::quantities::{Mass, Position, Velocity};
use engine_core::{
    BodyId, Collider, Compound, ConvexHull, DMat3, DQuat, DVec3, Oriented, Part, Particle, Shape,
    Simulation, SimulationError, shape_gap,
};

use crate::analysis::{Factors, solve_kept};
use crate::bearing::{Bearing, clamped, outward, pushed};
use crate::carve::{Section, Side, footprint, seam, sides, subtract};
use crate::fracture::{
    Cut, Detail, Motion, STRESSED, Spread, carried, cut_at, cuts, energy_threshold, ratios,
    section, shatter,
};
use crate::{Effort, Fixing, Link, Load, Material, utilization};

/// Identifiant d'une pièce, jamais réutilisé.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct PartId(u64);

impl PartId {
    /// Numéro de la pièce, pour l'écrire dans un fichier.
    pub fn index(self) -> u64 {
        self.0
    }

    /// La pièce de ce numéro, relu d'un fichier.
    pub fn from_index(index: u64) -> Self {
        Self(index)
    }
}

/// Ce sur quoi une pièce peut s'appuyer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Support {
    /// Le sol horizontal `z = 0`.
    Ground,
    /// Une autre pièce.
    Part(PartId),
}

/// Contact entre une forme qu'on veut poser et un appui existant.
#[derive(Debug, Clone, Copy)]
pub struct Touch {
    /// Appui touché.
    pub support: Support,
    center: DVec3,
    /// Deux directions de la section, puis la normale de la forme vers l'appui.
    axes: [DVec3; 3],
    half: [f64; 2],
}

impl Touch {
    /// Centre de la section de contact.
    pub fn center(&self) -> DVec3 {
        self.center
    }

    /// Deux directions de la section, puis la normale de la forme vers l'appui.
    pub fn axes(&self) -> [DVec3; 3] {
        self.axes
    }

    /// Demi-largeurs de la section selon les deux premières directions, en m.
    pub fn half(&self) -> [f64; 2] {
        self.half
    }

    /// Aire de la section de contact en m².
    pub fn area(&self) -> f64 {
        4.0 * self.half[0] * self.half[1]
    }
}

/// Pièce à créer.
#[derive(Debug, Clone)]
pub struct Placed {
    /// Forme convexe.
    pub shape: Arc<dyn Shape>,
    /// Centre de masse dans le monde.
    pub position: DVec3,
    /// Orientation.
    pub orientation: DQuat,
    /// Vitesse initiale.
    pub velocity: DVec3,
    /// Matière.
    pub material: &'static Material,
    /// Masse en kg.
    pub mass: f64,
    /// Sommets du polyèdre, relatifs au centre, pour pouvoir le fendre ; vide
    /// pour une pièce qui ne se fend pas.
    pub vertices: Vec<DVec3>,
}

/// Liaison qui vient de céder.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Broken {
    /// Pièce d'un côté.
    pub part: PartId,
    /// Appui de l'autre côté.
    pub support: Support,
    /// Fixation employée.
    pub fixing: Fixing,
    /// Taux de travail atteint (au-delà de 1).
    pub utilization: f64,
}

/// Morceau issu d'une pièce fendue.
#[derive(Debug, Clone)]
pub struct Fragment {
    /// Nouvelle pièce.
    pub id: PartId,
    /// Sommets relatifs à son centre.
    pub vertices: Vec<DVec3>,
    /// Volume en m³.
    pub volume: f64,
}

/// Pièce qui vient de se fendre.
#[derive(Debug, Clone)]
pub struct Fracture {
    /// Pièce disparue.
    pub part: PartId,
    /// Les morceaux : deux, ou davantage si la matière éclate.
    pub fragments: Vec<Fragment>,
    /// Matière.
    pub material: &'static Material,
    /// Taux de travail atteint dans la section (au-delà de 1).
    pub utilization: f64,
}

/// Résultat d'un perçage.
#[derive(Debug, Clone)]
pub enum Carved {
    /// L'outil ne touche pas la pièce.
    Nothing,
    /// La pièce aurait trop de morceaux ([`Structures::MOST_PIECES`]) : rien n'a
    /// changé.
    TooMany,
    /// Morceaux entamés, chacun avec ce qui le remplace.
    Done(Vec<(PartId, Vec<Fragment>)>),
}

/// Ce qui a cédé pendant un pas.
#[derive(Debug, Clone, Default)]
pub struct Report {
    /// Fixations rompues.
    pub broken: Vec<Broken>,
    /// Pièces fendues.
    pub fractures: Vec<Fracture>,
}

impl Report {
    /// Vrai si rien n'a cédé.
    pub fn is_empty(&self) -> bool {
        self.broken.is_empty() && self.fractures.is_empty()
    }
}

/// Face d'une pièce et objet qui la touche : chaque paire est un appui distinct.
type Face = (u8, usize, usize);

/// Contacts d'une face d'une pièce, dans son repère.
#[derive(Debug, Clone, Copy)]
struct Patch {
    force: DVec3,
    /// Moment autour du centre de la pièce.
    moment: DVec3,
    low: DVec3,
    high: DVec3,
    /// L'autre côté n'est pas une pièce construite : le sol.
    foundation: bool,
    /// Corps qui touche, et rang de sa pièce.
    against: Option<(BodyId, usize)>,
}

impl Patch {
    const EMPTY: Self = Self {
        force: DVec3::ZERO,
        moment: DVec3::ZERO,
        low: DVec3::INFINITY,
        high: DVec3::NEG_INFINITY,
        foundation: false,
        against: None,
    };

    fn add(&mut self, point: DVec3, force: DVec3) {
        self.force += force;
        self.moment += point.cross(force);
        self.low = self.low.min(point);
        self.high = self.high.max(point);
    }

    fn spread(&self) -> Spread {
        let point = 0.5 * (self.low + self.high);
        Spread {
            force: self.force,
            couple: self.moment - point.cross(self.force),
            point,
            low: self.low,
            high: self.high,
            foundation: self.foundation,
        }
    }
}

#[derive(Debug, Clone)]
struct Piece {
    shape: Arc<dyn Shape>,
    material: &'static Material,
    mass: f64,
    /// Masse de l'objet posé dont la pièce est un morceau.
    origin: f64,
    /// Placement dans le repère du corps.
    offset: DVec3,
    rotation: DQuat,
    /// `None` seulement pendant la pose.
    body: Option<BodyId>,
    /// Appuis lissés, par face.
    resting: BTreeMap<Face, Patch>,
    /// Appuis du dernier pas, sans lissage : ils confirment une casse.
    current: BTreeMap<Face, Patch>,
    /// Chocs du dernier pas, par face.
    impacts: BTreeMap<Face, Patch>,
    /// Plans ordinaires, préparés à la création.
    cuts: Vec<Cut>,
    /// Plans fins, préparés la première fois que la pièce est sollicitée.
    fine: OnceLock<Vec<Cut>>,
    /// Sommets relatifs au centre, d'où viennent les plans.
    vertices: Vec<DVec3>,
    /// Taux de travail de la section la plus sollicitée, et sa coupe.
    section: Option<(usize, f64)>,
}

impl Piece {
    fn new(
        shape: Arc<dyn Shape>,
        material: &'static Material,
        mass: f64,
        vertices: Vec<DVec3>,
    ) -> Self {
        Self {
            shape,
            material,
            mass,
            origin: mass,
            offset: DVec3::ZERO,
            rotation: DQuat::IDENTITY,
            // Donné par le regroupement.
            body: None,
            resting: BTreeMap::new(),
            current: BTreeMap::new(),
            impacts: BTreeMap::new(),
            cuts: cuts(&vertices, Detail::STANDARD, &material.cleavage()),
            fine: OnceLock::new(),
            vertices,
            section: None,
        }
    }

    /// Plan de ce rang : les ordinaires, puis les fins.
    fn cut(&self, rank: usize) -> Option<&Cut> {
        self.cuts.get(rank).or_else(|| {
            self.fine
                .get()
                .and_then(|fine| fine.get(rank - self.cuts.len()))
        })
    }

    /// Contacts appliqués à la pièce : les appuis lissés ou ceux du dernier pas
    /// (`now`), et les chocs.
    fn patches(&self, now: bool) -> impl Iterator<Item = &Patch> {
        let resting = if now { &self.current } else { &self.resting };
        resting.values().chain(self.impacts.values())
    }
}

/// Efforts d'un ensemble : ses liaisons actives et son mouvement.
struct Analysis {
    joints: Vec<usize>,
    /// Les mêmes, placées dans le monde.
    links: Vec<Link>,
    efforts: Vec<Effort>,
    /// Par pièce, rangs (dans `links`) des liaisons qui la touchent, croissants.
    around: Vec<Vec<usize>>,
    /// Centre, accélération, accélération et vitesse angulaires ; `None` ancré.
    motion: Option<(DVec3, DVec3, DVec3, DVec3)>,
}

#[derive(Debug, Clone, Copy)]
struct Joint {
    part: PartId,
    support: Support,
    fixing: Fixing,
    /// Section, dans le repère de la pièce.
    center: DVec3,
    axes: [DVec3; 3],
    half: [f64; 2],
    utilization: f64,
}

impl Joint {
    /// Liaison dont la section est donnée dans le monde.
    fn new(
        part: PartId,
        support: Support,
        fixing: Fixing,
        section: &Section,
        state: &State,
    ) -> Self {
        let back = state.orientation.inverse();
        Self {
            part,
            support,
            fixing,
            center: back * (section.center - state.position),
            axes: section.axes.map(|axis| back * axis),
            half: section.half,
            utilization: 0.0,
        }
    }
}

#[derive(Debug)]
struct Assembly {
    /// Pièces, dans l'ordre des pièces du corps.
    parts: Vec<PartId>,
    anchored: bool,
    /// Position d'un corps ancré, qui n'a pas d'état dans la simulation.
    origin: DVec3,
    /// Factorisations des efforts, reprises tant que rien n'a bougé.
    factors: RefCell<Factors>,
}

/// État mondial d'une pièce.
#[derive(Debug, Clone, Copy)]
struct State {
    position: DVec3,
    orientation: DQuat,
    velocity: DVec3,
    angular: DVec3,
}

/// Les pièces construites et leurs liaisons, posées sur une [`Simulation`].
#[derive(Debug)]
pub struct Structures {
    pieces: BTreeMap<PartId, Piece>,
    joints: Vec<Joint>,
    assemblies: BTreeMap<BodyId, Assembly>,
    next: u64,
    gravity: DVec3,
    restitution: f64,
    friction: f64,
    detail: Detail,
    fragments: Option<u32>,
    /// Pressions du prochain pas : pièce, point et force.
    pressed: Vec<(PartId, DVec3, DVec3)>,
}

/// Distance sous laquelle deux surfaces sont en contact à la pose, en m.
const TOUCHING: f64 = 3e-3;
/// Durée supposée d'un choc : la force vaut l'impulsion divisée par ce temps.
const IMPACT_TIME: f64 = 0.01;
/// Part du pas courant dans la force d'appui lissée.
const SMOOTHING: f64 = 0.25;

/// Inertie d'une pièce autour de son centre, dans le monde.
fn inertia(piece: &Piece, orientation: DQuat) -> DMat3 {
    let turn = DMat3::from_quat(orientation);
    let unit = piece
        .shape
        .mass_properties()
        .map_or(DMat3::ZERO, |solid| solid.inertia);
    turn * unit * turn.transpose() * piece.mass
}

/// `m (r² I - r rᵀ)`.
fn parallel(mass: f64, arm: DVec3) -> DMat3 {
    let outer = DMat3::from_cols(arm * arm.x, arm * arm.y, arm * arm.z);
    (DMat3::IDENTITY * arm.length_squared() - outer) * mass
}

/// Sommets d'une pièce dans le monde.
fn placed(vertices: &[DVec3], state: &State) -> Vec<DVec3> {
    vertices
        .iter()
        .map(|&v| state.position + state.orientation * v)
        .collect()
}

/// Étendue des sommets d'une face dans la base `(u, v)`.
fn extent(points: &[DVec3], u: DVec3, v: DVec3) -> ([f64; 2], [f64; 2]) {
    let mut low = [f64::INFINITY; 2];
    let mut high = [f64::NEG_INFINITY; 2];
    for point in points {
        for (i, axis) in [u, v].into_iter().enumerate() {
            low[i] = low[i].min(point.dot(axis));
            high[i] = high[i].max(point.dot(axis));
        }
    }
    (low, high)
}

/// Vrai si un plan en travers de la ligne de leurs centres sépare déjà deux formes de plus de
/// `gap` : bien plus rapide que leur écart exact, et faux dans le doute.
fn apart(a: (&dyn Shape, DVec3, DQuat), b: (&dyn Shape, DVec3, DQuat), gap: f64) -> bool {
    let between = b.1 - a.1;
    let Some(way) = between.try_normalize() else {
        return false;
    };
    // Du centre au point le plus loin dans cette direction.
    let reach = |(shape, _, turn): (&dyn Shape, DVec3, DQuat), way: DVec3| {
        let local = turn.inverse() * way;
        Some(shape.support(local)?.dot(local) + shape.rounding())
    };
    match (reach(a, way), reach(b, -way)) {
        (Some(one), Some(other)) => between.length() > one + other + gap,
        _ => false,
    }
}

/// Sommets de la face tournée vers `towards`, dans le monde.
fn face(shape: &dyn Shape, position: DVec3, orientation: DQuat, towards: DVec3) -> Vec<DVec3> {
    shape
        .feature(orientation.inverse() * towards)
        .into_iter()
        .map(|p| position + orientation * p + towards * shape.rounding())
        .collect()
}

impl Structures {
    /// `gravity` est le champ appliqué aux corps de la simulation ; `restitution`
    /// et `friction` valent pour tous les corps construits.
    pub fn new(gravity: DVec3, restitution: f64, friction: f64) -> Self {
        Self {
            pieces: BTreeMap::new(),
            joints: Vec::new(),
            assemblies: BTreeMap::new(),
            next: 0,
            gravity,
            restitution,
            friction,
            detail: Detail::STANDARD,
            fragments: None,
            pressed: Vec::new(),
        }
    }

    /// Règle la finesse de la casse, aussi en cours de simulation. Les pièces
    /// gardent leurs plans ordinaires ; une finesse plus grande en ajoute à
    /// celles qui sont sollicitées.
    pub fn set_detail(&mut self, detail: Detail) {
        if detail == self.detail {
            return;
        }
        self.detail = detail;
        for piece in self.pieces.values_mut() {
            piece.fine = OnceLock::new();
            piece.section = None;
        }
    }

    /// Casse moins fine (désactivée par défaut) : une coupe qui donnerait un morceau
    /// plus léger que l'objet posé divisé par `most` est ignorée, donc un objet donne
    /// au plus `most` morceaux. Approximation, voir la fiche des structures. Une
    /// matière qui éclate garde son nombre d'éclats. `None` : aucune limite.
    pub fn set_fragments(&mut self, most: Option<u32>) {
        self.fragments = most;
    }

    /// Nombre de pièces qui ont reçu des plans fins.
    pub fn refined(&self) -> usize {
        self.pieces
            .values()
            .filter(|piece| piece.fine.get().is_some())
            .count()
    }

    fn state(&self, simulation: &Simulation, id: PartId) -> Option<State> {
        let piece = self.pieces.get(&id)?;
        let id_body = piece.body?;
        let assembly = self.assemblies.get(&id_body)?;
        let (center, turn, velocity, angular) = match simulation.body(id_body) {
            Some(body) => {
                let rotation = simulation.rotation(id_body);
                (
                    body.position().0,
                    rotation.map_or(DQuat::IDENTITY, |r| r.orientation),
                    body.velocity().0,
                    rotation.map_or(DVec3::ZERO, |r| r.angular_velocity),
                )
            }
            None => (assembly.origin, DQuat::IDENTITY, DVec3::ZERO, DVec3::ZERO),
        };
        let arm = turn * piece.offset;
        Some(State {
            position: center + arm,
            orientation: (turn * piece.rotation).normalize(),
            velocity: velocity + angular.cross(arm),
            angular,
        })
    }

    /// Position et orientation d'une pièce.
    pub fn pose(&self, simulation: &Simulation, id: PartId) -> Option<(DVec3, DQuat)> {
        self.state(simulation, id)
            .map(|state| (state.position, state.orientation))
    }

    /// Corps de la simulation qui porte la pièce (avec le reste de son ensemble).
    pub fn body(&self, id: PartId) -> Option<BodyId> {
        self.pieces.get(&id)?.body
    }

    /// Pièce de ce rang dans ce corps, comme les contacts la désignent.
    pub fn part_at(&self, body: BodyId, rank: usize) -> Option<PartId> {
        self.assemblies.get(&body)?.parts.get(rank).copied()
    }

    /// Vrai si la pièce dort avec son ensemble.
    pub fn asleep(&self, simulation: &Simulation, id: PartId) -> bool {
        self.pieces
            .get(&id)
            .and_then(|piece| piece.body)
            .is_some_and(|body| simulation.is_asleep(body))
    }

    /// Toutes les pièces.
    pub fn parts(&self) -> impl Iterator<Item = PartId> + '_ {
        self.pieces.keys().copied()
    }

    /// Matière d'une pièce.
    pub fn material(&self, id: PartId) -> Option<&'static Material> {
        self.pieces.get(&id).map(|piece| piece.material)
    }

    /// Vrai si la pièce est tenue au sol par un ancrage.
    pub fn anchored(&self, id: PartId) -> bool {
        self.pieces
            .get(&id)
            .and_then(|piece| self.assemblies.get(&piece.body?))
            .is_some_and(|assembly| assembly.anchored)
    }

    /// Pièces qui bougent avec celle-ci, elle comprise.
    pub fn group(&self, id: PartId) -> Vec<PartId> {
        self.pieces
            .get(&id)
            .and_then(|piece| self.assemblies.get(&piece.body?))
            .map_or_else(Vec::new, |assembly| assembly.parts.clone())
    }

    /// Chaque fixation : la pièce, son appui et le moyen.
    pub fn fixings(&self) -> impl Iterator<Item = (PartId, Support, Fixing)> + '_ {
        (self.joints.iter()).map(|joint| (joint.part, joint.support, joint.fixing))
    }

    /// Nombre de liaisons.
    pub fn joints(&self) -> usize {
        self.joints
            .iter()
            .filter(|joint| joint.fixing != Fixing::Resting)
            .count()
    }

    /// Plus grand taux de travail des liaisons d'une pièce, entre 0 et 1 et au
    /// delà quand elle va céder. `None` sans liaison.
    pub fn stress(&self, id: PartId) -> Option<f64> {
        self.joints
            .iter()
            .filter(|joint| joint.part == id || joint.support == Support::Part(id))
            .filter(|joint| joint.fixing != Fixing::Resting)
            .map(|joint| joint.utilization)
            .reduce(f64::max)
    }

    /// [`Structures::stress`] de toutes les pièces liées, en un seul parcours
    /// des liaisons.
    pub fn stresses(&self) -> BTreeMap<PartId, f64> {
        let mut found: BTreeMap<PartId, f64> = BTreeMap::new();
        for joint in self.joints.iter().filter(|j| j.fixing != Fixing::Resting) {
            let other = match joint.support {
                Support::Part(other) => Some(other),
                Support::Ground => None,
            };
            for id in std::iter::once(joint.part).chain(other) {
                let value = found.entry(id).or_insert(joint.utilization);
                *value = value.max(joint.utilization);
            }
        }
        found
    }

    /// Taux de la section la plus proche de céder **dans** la pièce : contrainte
    /// rapportée à la résistance, ou au niveau plus élevé qu'exige l'énergie
    /// d'une fissure dans une petite pièce.
    pub fn section_stress(&self, id: PartId) -> Option<f64> {
        self.pieces.get(&id)?.section.map(|(_, value)| value)
    }

    /// Appuis que toucherait une forme placée ainsi.
    pub fn touching(
        &self,
        simulation: &Simulation,
        shape: &dyn Shape,
        position: DVec3,
        orientation: DQuat,
    ) -> Vec<Touch> {
        let mut found = Vec::new();
        let mut consider = |support, normal: DVec3, other: Option<(&Piece, State)>| {
            // `normal` va de la forme vers l'appui.
            let local = match &other {
                Some((_, state)) => state.orientation * DVec3::X,
                None => DVec3::X,
            };
            let u = local
                .reject_from(normal)
                .try_normalize()
                .unwrap_or_else(|| normal.any_orthonormal_vector());
            let v = normal.cross(u);
            let mine = face(shape, position, orientation, normal);
            if mine.is_empty() {
                return;
            }
            let (mut low, mut high) = extent(&mine, u, v);
            let height = mine.iter().map(|p| p.dot(normal)).sum::<f64>() / mine.len() as f64;
            if let Some((piece, state)) = other {
                let theirs = face(
                    piece.shape.as_ref(),
                    state.position,
                    state.orientation,
                    -normal,
                );
                let (other_low, other_high) = extent(&theirs, u, v);
                for i in 0..2 {
                    low[i] = low[i].max(other_low[i]);
                    high[i] = high[i].min(other_high[i]);
                }
                // Une face contre une face doit se recouvrir ; arête contre
                // arête ne donne pas de section à fixer.
                if mine.len() == 2 && theirs.len() == 2 {
                    return;
                }
                let faces = mine.len() >= 3 && theirs.len() >= 3;
                let least = if faces { 5e-3 } else { -1e-6 };
                if (0..2).any(|i| high[i] - low[i] < least) {
                    return;
                }
            }
            let half = [0, 1].map(|i| (0.5 * (high[i] - low[i])).max(5e-3));
            let middle = [0, 1].map(|i| 0.5 * (high[i] + low[i]));
            found.push(Touch {
                support,
                center: u * middle[0] + v * middle[1] + normal * height,
                axes: [u, v, normal],
                half,
            });
        };

        let lowest = face(shape, position, orientation, -DVec3::Z)
            .iter()
            .map(|p| p.z)
            .fold(f64::INFINITY, f64::min);
        if lowest <= TOUCHING {
            consider(Support::Ground, -DVec3::Z, None);
        }
        for (&id, piece) in &self.pieces {
            let Some(state) = self.state(simulation, id) else {
                continue;
            };
            let mine = (shape, position, orientation);
            let theirs = (piece.shape.as_ref(), state.position, state.orientation);
            if apart(mine, theirs, TOUCHING) {
                continue;
            }
            let Some((distance, from_other)) = shape_gap(mine, theirs) else {
                continue;
            };
            if distance <= TOUCHING {
                consider(Support::Part(id), -from_other, Some((piece, state)));
            }
        }
        found
    }

    /// Fixations possibles pour une pièce de cette matière contre ces appuis.
    pub fn choices(&self, material: &Material, touches: &[Touch]) -> Vec<Fixing> {
        Fixing::ALL
            .into_iter()
            .filter(|fixing| {
                *fixing == Fixing::Resting
                    || touches
                        .iter()
                        .any(|touch| fixing.joins(material, self.support_material(touch.support)))
            })
            .collect()
    }

    fn support_material(&self, support: Support) -> Option<&'static Material> {
        match support {
            Support::Ground => None,
            Support::Part(id) => self.material(id),
        }
    }

    /// Pose une pièce et la fixe à chacun des appuis qui acceptent la fixation.
    pub fn add(
        &mut self,
        simulation: &mut Simulation,
        placed: Placed,
        touches: &[Touch],
        fixing: Fixing,
    ) -> Result<PartId, SimulationError> {
        let contacts: Vec<_> = touches.iter().map(|&touch| (touch, fixing)).collect();
        self.add_each(simulation, placed, &contacts)
    }

    /// Pose une pièce faite de plusieurs morceaux convexes d'une même matière,
    /// soudés par elle ([`Fixing::Whole`]) là où ils se touchent face contre
    /// face. Chaque contact donne le rang du morceau concerné.
    pub fn add_whole(
        &mut self,
        simulation: &mut Simulation,
        parts: Vec<Placed>,
        contacts: &[(usize, Touch, Fixing)],
    ) -> Result<Vec<PartId>, SimulationError> {
        let mut ids = Vec::new();
        for (rank, part) in parts.into_iter().enumerate() {
            let own: Vec<_> = contacts
                .iter()
                .filter(|contact| contact.0 == rank)
                .map(|&(_, touch, fixing)| (touch, fixing))
                .collect();
            ids.push(self.add_each(simulation, part, &own)?);
        }
        if ids.len() > 1 {
            let states = self.gather(simulation, &ids);
            for (rank, &id) in ids.iter().enumerate() {
                self.sew(&[id], &ids[..rank], &states);
            }
            self.regroup(simulation, states)?;
        }
        Ok(ids)
    }

    /// États de ces pièces et de toutes celles qui bougent avec elles.
    fn gather(&self, simulation: &Simulation, ids: &[PartId]) -> BTreeMap<PartId, State> {
        ids.iter()
            .flat_map(|&id| self.group(id))
            .filter_map(|id| Some((id, self.state(simulation, id)?)))
            .collect()
    }

    /// Défait les corps de ces pièces et les refait d'après leurs liaisons.
    fn regroup(
        &mut self,
        simulation: &mut Simulation,
        states: BTreeMap<PartId, State>,
    ) -> Result<(), SimulationError> {
        let bodies: BTreeSet<BodyId> = states
            .keys()
            .filter_map(|id| self.pieces.get(id)?.body)
            .collect();
        for body in bodies {
            simulation.remove_body(body);
            self.assemblies.remove(&body);
        }
        self.rebuild(simulation, states)
    }

    /// Les morceaux de la même pièce que celui-ci, lui compris : ceux que la
    /// matière relie encore. Dans l'ordre des identifiants.
    pub fn whole(&self, id: PartId) -> Vec<PartId> {
        let mut found = vec![id];
        let mut index = 0;
        while index < found.len() {
            let current = found[index];
            for joint in self.joints.iter().filter(|j| j.fixing == Fixing::Whole) {
                let Support::Part(other) = joint.support else {
                    continue;
                };
                let next = match (joint.part == current, other == current) {
                    (true, _) => other,
                    (_, true) => joint.part,
                    _ => continue,
                };
                if !found.contains(&next) {
                    found.push(next);
                }
            }
            index += 1;
        }
        found.sort_unstable();
        found
    }

    /// Morceaux au plus d'une pièce percée : le calcul des efforts croît comme
    /// le cube de leur nombre.
    pub const MOST_PIECES: usize = 64;

    /// Faux pour une pièce sans sommets (une sphère), qu'on ne sait pas percer.
    pub fn carvable(&self, id: PartId) -> bool {
        self.pieces
            .get(&id)
            .is_some_and(|piece| !piece.vertices.is_empty())
    }

    /// Enlève d'une pièce (tous ses morceaux) la matière contenue dans des
    /// polyèdres convexes, donnés par leurs sommets dans le monde. Ce qui n'est
    /// plus relié se sépare ; chaque fixation est partagée entre les morceaux qui
    /// la touchent encore.
    pub fn carve(
        &mut self,
        simulation: &mut Simulation,
        id: PartId,
        tools: &[Vec<DVec3>],
    ) -> Result<Carved, SimulationError> {
        let whole = self.whole(id);
        let mut states = self.gather(simulation, &[id]);
        let mut cut: Vec<(PartId, Vec<Vec<DVec3>>)> = Vec::new();
        for &part in &whole {
            let (Some(piece), Some(state)) = (self.pieces.get(&part), states.get(&part)) else {
                continue;
            };
            let mut solids = vec![placed(&piece.vertices, state)];
            let mut touched = false;
            for tool in tools {
                solids = solids
                    .into_iter()
                    .flat_map(|solid| match subtract(&solid, tool) {
                        Some(left) => {
                            touched = true;
                            left
                        }
                        None => vec![solid],
                    })
                    .collect();
            }
            if touched {
                cut.push((part, solids));
            }
        }
        if cut.is_empty() {
            return Ok(Carved::Nothing);
        }
        let added: usize = cut.iter().map(|(_, solids)| solids.len()).sum();
        if whole.len() - cut.len() + added > Self::MOST_PIECES {
            return Ok(Carved::TooMany);
        }

        // Les corps d'abord : les pièces entamées vont disparaître.
        let bodies: BTreeSet<BodyId> = states
            .keys()
            .filter_map(|id| self.pieces.get(id)?.body)
            .collect();
        let mut done = Vec::new();
        for (part, solids) in cut {
            let (Some(state), Some(piece)) = (states.remove(&part), self.pieces.remove(&part))
            else {
                continue;
            };
            let back = state.orientation.inverse();
            let mut fragments = Vec::new();
            for solid in solids {
                let local: Vec<DVec3> =
                    solid.iter().map(|&p| back * (p - state.position)).collect();
                let hull = ConvexHull::new(local.clone())?;
                let Some(volume) = hull.volume() else {
                    continue;
                };
                let (shift, new) = (hull.center_offset(), PartId(self.next));
                self.next += 1;
                let vertices: Vec<DVec3> = local.iter().map(|&p| p - shift).collect();
                let arm = state.orientation * shift;
                states.insert(
                    new,
                    State {
                        position: state.position + arm,
                        velocity: state.velocity + state.angular.cross(arm),
                        ..state
                    },
                );
                let mass = volume * piece.material.density;
                self.pieces.insert(
                    new,
                    Piece::new(Arc::new(hull), piece.material, mass, vertices.clone()),
                );
                fragments.push(Fragment {
                    id: new,
                    vertices,
                    volume,
                });
            }
            let ids: Vec<PartId> = fragments.iter().map(|f| f.id).collect();
            let neighbours = self.unseam(part);
            self.sew(&ids, &neighbours, &states);
            for (rank, &new) in ids.iter().enumerate() {
                self.sew(&[new], &ids[..rank], &states);
            }
            self.share_joints(part, &state, &ids, &states);
            done.push((part, fragments));
        }
        for body in bodies {
            simulation.remove_body(body);
            self.assemblies.remove(&body);
        }
        self.rebuild(simulation, states)?;
        Ok(Carved::Done(done))
    }

    /// Partage les fixations d'une pièce disparue entre ses morceaux.
    fn share_joints(
        &mut self,
        id: PartId,
        old: &State,
        ids: &[PartId],
        states: &BTreeMap<PartId, State>,
    ) {
        let concerned = |joint: &Joint| joint.part == id || joint.support == Support::Part(id);
        let (shared, kept): (Vec<Joint>, _) = self.joints.iter().partition(|j| concerned(j));
        self.joints = kept;
        for joint in shared {
            let mine = joint.part == id;
            // La section est dans le repère de `joint.part`.
            let Some(frame) = (if mine {
                Some(old)
            } else {
                states.get(&joint.part)
            }) else {
                continue;
            };
            let section = Section {
                center: frame.position + frame.orientation * joint.center,
                axes: joint.axes.map(|axis| frame.orientation * axis),
                half: joint.half,
            };
            for &new in ids {
                let state = &states[&new];
                let solid = placed(&self.pieces[&new].vertices, state);
                let Some(part) = footprint(&solid, &section, mine) else {
                    continue;
                };
                self.joints.push(if mine {
                    Joint::new(new, joint.support, joint.fixing, &part, state)
                } else {
                    Joint::new(joint.part, Support::Part(new), joint.fixing, &part, frame)
                });
            }
        }
    }

    /// Comme [`Self::add`], avec une fixation propre à chaque contact. Une
    /// fixation que l'appui n'accepte pas laisse la pièce simplement posée.
    pub fn add_each(
        &mut self,
        simulation: &mut Simulation,
        placed: Placed,
        contacts: &[(Touch, Fixing)],
    ) -> Result<PartId, SimulationError> {
        if !(placed.mass.is_finite() && placed.mass > 0.0) {
            return Err(SimulationError::InvalidMass(placed.mass));
        }
        let id = PartId(self.next);
        let back = placed.orientation.inverse();
        // Au sol, un contact non ancré reste noté : c'est un appui qui pousse sans
        // retenir, nécessaire quand l'ensemble est tenu ailleurs.
        let joints: Vec<Joint> = contacts
            .iter()
            .filter_map(|&(touch, fixing)| {
                let other = self.support_material(touch.support);
                let holds = fixing != Fixing::Resting && fixing.joins(placed.material, other);
                let fixing = match (touch.support, holds) {
                    (_, true) => fixing,
                    (Support::Ground, false) => Fixing::Resting,
                    (Support::Part(_), false) => return None,
                };
                Some(Joint {
                    part: id,
                    support: touch.support,
                    fixing,
                    center: back * (touch.center - placed.position),
                    axes: touch.axes.map(|axis| back * axis),
                    half: touch.half,
                    utilization: 0.0,
                })
            })
            .collect();

        // États des pièces qui vont être regroupées avec la nouvelle.
        let mut states = BTreeMap::new();
        let mut gather = BTreeSet::new();
        for joint in &joints {
            if let Support::Part(other) = joint.support {
                gather.extend(self.group(other));
            }
        }
        for &other in &gather {
            if let Some(state) = self.state(simulation, other) {
                states.insert(other, state);
            }
        }
        states.insert(
            id,
            State {
                position: placed.position,
                orientation: placed.orientation.normalize(),
                velocity: placed.velocity,
                angular: DVec3::ZERO,
            },
        );
        self.next += 1;
        let bodies: BTreeSet<BodyId> = gather.iter().filter_map(|p| self.pieces[p].body).collect();
        self.pieces.insert(
            id,
            Piece::new(placed.shape, placed.material, placed.mass, placed.vertices),
        );
        self.joints.extend(joints);
        for body in bodies {
            simulation.remove_body(body);
            self.assemblies.remove(&body);
        }
        self.rebuild(simulation, states)?;
        Ok(id)
    }

    /// Réduit une pièce à `factor` fois sa taille, à masse volumique égale, sans changer son
    /// mouvement : elle fond. Faux, sans effet, si elle est reliée à d'autres ou si sa forme
    /// n'est pas simple (boule, capsule, cylindre, pavé).
    pub fn shrink(
        &mut self,
        simulation: &mut Simulation,
        id: PartId,
        factor: f64,
    ) -> Result<bool, SimulationError> {
        let (Some(piece), false) = (self.pieces.get(&id), self.anchored(id)) else {
            return Ok(false);
        };
        let (Some(body), Some(primitives)) = (piece.body, piece.shape.primitives()) else {
            return Ok(false);
        };
        let [(primitive, _, turn)] = primitives[..] else {
            return Ok(false);
        };
        if self.group(id).len() > 1 {
            return Ok(false);
        }
        let mut shape = primitive.scaled(factor).shape()?;
        if turn != DQuat::IDENTITY {
            shape = Arc::new(Oriented::new(shape, turn)?);
        }
        let mass = piece.mass * factor.powi(3);
        let part = Part {
            offset: DVec3::ZERO,
            shape: Self::oriented(piece, shape.clone(), piece.rotation)?,
        };
        let compound = Arc::new(Compound::with_masses(vec![part], &[mass])?);
        let collider = Collider::new(compound, self.restitution)?.with_friction(self.friction)?;
        simulation.reshape(body, Mass(mass), collider)?;
        self.joints
            .retain(|joint| joint.part != id && joint.support != Support::Part(id));
        let vertices = piece.vertices.iter().map(|v| *v * factor).collect();
        let (offset, rotation) = (piece.offset, piece.rotation);
        let mut smaller = Piece::new(shape, piece.material, mass, vertices);
        (smaller.body, smaller.offset, smaller.rotation) = (Some(body), offset, rotation);
        self.pieces.insert(id, smaller);
        if let Some(assembly) = self.assemblies.get_mut(&body) {
            assembly.factors = RefCell::default();
        }
        Ok(true)
    }

    /// Retire une pièce : ce qu'elle tenait se sépare.
    pub fn remove(
        &mut self,
        simulation: &mut Simulation,
        id: PartId,
    ) -> Result<bool, SimulationError> {
        let Some(piece) = self.pieces.get(&id) else {
            return Ok(false);
        };
        let body = piece.body;
        let mut states = BTreeMap::new();
        for other in self.group(id) {
            if other != id
                && let Some(state) = self.state(simulation, other)
            {
                states.insert(other, state);
            }
        }
        self.joints
            .retain(|joint| joint.part != id && joint.support != Support::Part(id));
        self.pieces.remove(&id);
        if let Some(body) = body {
            simulation.remove_body(body);
            self.assemblies.remove(&body);
        }
        self.rebuild(simulation, states)?;
        Ok(true)
    }

    /// Crée un corps par ensemble de pièces reliées, avec leur mouvement.
    fn rebuild(
        &mut self,
        simulation: &mut Simulation,
        states: BTreeMap<PartId, State>,
    ) -> Result<(), SimulationError> {
        let mut left: BTreeSet<PartId> = states.keys().copied().collect();
        while let Some(&first) = left.iter().next() {
            // Pièces reliées à la première, de proche en proche.
            let mut group = vec![first];
            left.remove(&first);
            let mut index = 0;
            while index < group.len() {
                let current = group[index];
                for joint in &self.joints {
                    let Support::Part(other) = joint.support else {
                        continue;
                    };
                    let next = if joint.part == current {
                        other
                    } else if other == current {
                        joint.part
                    } else {
                        continue;
                    };
                    if left.remove(&next) {
                        group.push(next);
                    }
                }
                index += 1;
            }
            group.sort_unstable();
            self.create(simulation, &group, &states)?;
        }
        Ok(())
    }

    fn create(
        &mut self,
        simulation: &mut Simulation,
        group: &[PartId],
        states: &BTreeMap<PartId, State>,
    ) -> Result<(), SimulationError> {
        let masses: Vec<f64> = group.iter().map(|id| self.pieces[id].mass).collect();
        let total: f64 = masses.iter().sum();
        let mean = |value: fn(&State) -> DVec3| -> DVec3 {
            group
                .iter()
                .zip(&masses)
                .map(|(id, m)| value(&states[id]) * (m / total))
                .sum()
        };
        let center = mean(|s| s.position);
        let velocity = mean(|s| s.velocity);
        let anchored = self.joints.iter().any(|joint| {
            joint.fixing == Fixing::Anchor && group.binary_search(&joint.part).is_ok()
        });

        // Vitesse angulaire qui conserve le moment cinétique de l'ensemble.
        let (mut momentum, mut tensor) = (DVec3::ZERO, DMat3::ZERO);
        let mut parts = Vec::new();
        for (id, &mass) in group.iter().zip(&masses) {
            let state = states[id];
            let piece = &self.pieces[id];
            let own = inertia(piece, state.orientation);
            let arm = state.position - center;
            momentum += own * state.angular + arm.cross(state.velocity - velocity) * mass;
            tensor += own + parallel(mass, arm);
            parts.push(Part {
                offset: arm,
                shape: Self::oriented(piece, piece.shape.clone(), state.orientation)?,
            });
        }
        let compound = Compound::with_masses(parts, &masses)?;
        let collider =
            Collider::new(Arc::new(compound), self.restitution)?.with_friction(self.friction)?;
        let body = if anchored {
            simulation.add_static(Position(center), collider)?
        } else {
            let particle = Particle::new(Position(center), Velocity(velocity), Mass(total))?;
            let body = simulation.add_body(particle, Vec::new())?;
            simulation.set_collider(body, collider)?;
            let angular = tensor.inverse() * momentum;
            if angular.is_finite() && simulation.rotation(body).is_some() {
                simulation.set_rotation(body, DQuat::IDENTITY, angular)?;
            }
            body
        };
        for id in group {
            let state = states[id];
            let piece = self.pieces.get_mut(id).expect("pièce présente");
            piece.body = Some(body);
            piece.offset = state.position - center;
            piece.rotation = state.orientation;
        }
        self.assemblies.insert(
            body,
            Assembly {
                parts: group.to_vec(),
                anchored,
                origin: center,
                factors: RefCell::default(),
            },
        );
        Ok(())
    }

    /// Forme d'une pièce tournée dans son corps, avec le frottement de sa matière.
    fn oriented(
        piece: &Piece,
        shape: Arc<dyn Shape>,
        rotation: DQuat,
    ) -> Result<Arc<dyn Shape>, SimulationError> {
        let shape = Oriented::new(shape, rotation)?;
        Ok(Arc::new(match piece.material.friction() {
            Some(friction) => shape.with_friction(friction)?,
            None => shape,
        }))
    }

    /// Pousse une pièce au point `point` avec la force `force` (N), dans le monde, pendant le
    /// prochain pas : la pression d'un souffle. Une pièce libre est mise en mouvement ; une
    /// pièce ancrée charge ses liaisons, et part si elles cèdent.
    pub fn press(&mut self, id: PartId, point: DVec3, force: DVec3) {
        self.pressed.push((id, point, force));
    }

    /// Donne à leurs corps l'impulsion des pressions, pendant `time`.
    fn push(
        &self,
        simulation: &mut Simulation,
        pressed: &[(PartId, DVec3, DVec3)],
        time: f64,
    ) -> Result<(), SimulationError> {
        let mut pushes: BTreeMap<BodyId, Vec<(DVec3, DVec3)>> = BTreeMap::new();
        for &(id, point, force) in pressed {
            if let Some(body) = self.body(id)
                && !self.anchored(id)
            {
                pushes.entry(body).or_default().push((point, force * time));
            }
        }
        for (body, pushes) in pushes {
            let Some(particle) = simulation.body(body) else {
                continue;
            };
            let center = particle.position().0;
            let total: DVec3 = pushes.iter().map(|(_, push)| *push).sum();
            let turn: DVec3 = (pushes.iter())
                .map(|(point, push)| (*point - center).cross(*push))
                .sum();
            simulation.apply_impulse(body, total)?;
            let solid = simulation.shape(body).and_then(|s| s.mass_properties());
            if let (Some(rotation), Some(solid)) = (simulation.rotation(body), solid) {
                let axes = DMat3::from_quat(rotation.orientation);
                let inertia = axes * solid.inertia * axes.transpose() * particle.mass().0;
                let spin = rotation.angular_velocity + inertia.inverse() * turn;
                simulation.set_rotation(body, rotation.orientation, spin)?;
            }
        }
        Ok(())
    }

    /// Avance la simulation d'un pas, calcule les efforts, rompt les liaisons
    /// et fend les pièces dépassées.
    pub fn step(&mut self, simulation: &mut Simulation) -> Result<Report, SimulationError> {
        let time = simulation.time_step().0;
        if !self.pressed.is_empty() {
            self.push(simulation, &self.pressed, time)?;
        }
        simulation.advance()?;
        self.evaluate(simulation);
        let mut pressed = std::mem::take(&mut self.pressed);
        pressed.retain(|(id, ..)| self.pieces.contains_key(id) && self.anchored(*id));

        let broken: Vec<Broken> = self
            .joints
            .iter()
            .filter(|joint| joint.utilization > 1.0)
            .map(|joint| Broken {
                part: joint.part,
                support: joint.support,
                fixing: joint.fixing,
                utilization: joint.utilization,
            })
            .collect();
        let cracked: Vec<(PartId, usize, f64)> = self
            .pieces
            .iter()
            .filter_map(|(&id, piece)| {
                let (cut, value) = piece.section?;
                (value > 1.0).then_some((id, cut, value))
            })
            .collect();
        let mut report = Report {
            broken,
            fractures: Vec::new(),
        };
        if report.broken.is_empty() && cracked.is_empty() {
            return Ok(report);
        }

        // États des ensembles touchés, avant de défaire leurs corps.
        let mut states = BTreeMap::new();
        let mut bodies = BTreeSet::new();
        let touched = report
            .broken
            .iter()
            .map(|b| b.part)
            .chain(cracked.iter().map(|c| c.0));
        for part in touched {
            if let Some(body) = self.pieces[&part].body
                && bodies.insert(body)
            {
                for id in self.group(part) {
                    if let Some(state) = self.state(simulation, id) {
                        states.insert(id, state);
                    }
                }
            }
        }
        let strikes = self.strikes(simulation, &bodies);
        self.joints.retain(|joint| joint.utilization <= 1.0);
        for body in bodies {
            simulation.remove_body(body);
            self.assemblies.remove(&body);
        }
        for (id, cut, value) in cracked {
            if let Some(fracture) = self.split(id, cut, value, &mut states)? {
                report.fractures.push(fracture);
            }
        }
        self.rebuild(simulation, states)?;
        self.share_strikes(simulation, strikes)?;
        // Une pièce que la pression vient d'arracher part avec l'impulsion reçue.
        self.push(simulation, &pressed, time)?;
        Ok(report)
    }

    /// Chocs reçus pendant ce pas par des pièces d'ensembles **ancrés** parmi
    /// `bodies` : (pièce, corps qui frappe, impulsion reçue par la pièce).
    fn strikes(
        &self,
        simulation: &Simulation,
        bodies: &BTreeSet<BodyId>,
    ) -> Vec<(PartId, BodyId, DVec3)> {
        simulation
            .contact_impulses()
            .iter()
            .filter(|contact| contact.impact && bodies.contains(&contact.body))
            .filter_map(|contact| {
                let assembly = self.assemblies.get(&contact.body)?;
                let part = *assembly.parts.get(contact.part)?;
                assembly
                    .anchored
                    .then_some((part, contact.other.0, contact.impulse))
            })
            .collect()
    }

    /// Un ensemble ancré se comporte comme le sol pendant un choc : le corps qui
    /// frappe a rebondi sur une masse infinie. Si les liaisons cèdent à ce pas,
    /// les pièces libérées reçoivent ce que le sol leur a pris : le choc est
    /// refait entre le corps qui frappe, de masse `m`, et le groupe libéré, de
    /// masse `M` : l'impulsion devient `J / (1 + m / M)` (même vitesse relative
    /// et même restitution). Le corps qui frappe reçoit la différence, donc la
    /// quantité de mouvement de l'ensemble est conservée.
    fn share_strikes(
        &mut self,
        simulation: &mut Simulation,
        strikes: Vec<(PartId, BodyId, DVec3)>,
    ) -> Result<(), SimulationError> {
        let mut totals: BTreeMap<(BodyId, BodyId), DVec3> = BTreeMap::new();
        for (part, striker, impulse) in strikes {
            let Some(body) = self.pieces.get(&part).and_then(|piece| piece.body) else {
                continue;
            };
            *totals.entry((body, striker)).or_insert(DVec3::ZERO) += impulse;
        }
        for ((body, striker), impulse) in totals {
            let Some(assembly) = self.assemblies.get(&body).filter(|a| !a.anchored) else {
                continue;
            };
            let group_mass: f64 = assembly.parts.iter().map(|id| self.pieces[id].mass).sum();
            let Some(hitter) = simulation.body(striker) else {
                continue;
            };
            let shared = impulse / (1.0 + hitter.mass().0 / group_mass);
            simulation.apply_impulse(body, shared)?;
            simulation.apply_impulse(striker, impulse - shared)?;
        }
        Ok(())
    }

    /// Remplace une pièce par ses deux morceaux ; les liaisons suivent le morceau
    /// qui contient leur centre. Une matière qui éclate donne plus de morceaux,
    /// d'une autre matière, et perd ses liaisons.
    fn split(
        &mut self,
        id: PartId,
        cut: usize,
        value: f64,
        states: &mut BTreeMap<PartId, State>,
    ) -> Result<Option<Fracture>, SimulationError> {
        let (Some(state), Some(piece)) = (states.remove(&id), self.pieces.remove(&id)) else {
            return Ok(None);
        };
        let Some(cut) = piece.cut(cut) else {
            return Ok(None);
        };
        let shards = piece.material.shards();
        let sides = match shards {
            Some(_) => shatter(&cut.sides),
            None => cut.sides.to_vec(),
        };
        let material = shards.unwrap_or(piece.material);
        let ids: Vec<PartId> = (self.next..).take(sides.len()).map(PartId).collect();
        self.next += ids.len() as u64;
        let mut fragments = Vec::new();
        for (side, &new) in sides.iter().zip(&ids) {
            let shape = Arc::new(ConvexHull::new(side.vertices.clone())?);
            let volume = shape.volume().unwrap_or(0.0);
            let arm = state.orientation * side.center;
            states.insert(
                new,
                State {
                    position: state.position + arm,
                    velocity: state.velocity + state.angular.cross(arm),
                    ..state
                },
            );
            fragments.push(Fragment {
                id: new,
                vertices: side.vertices.clone(),
                volume,
            });
            let mass = piece.mass * side.share;
            let mut part = Piece::new(shape, material, mass, side.vertices.clone());
            part.origin = piece.origin;
            self.pieces.insert(new, part);
        }

        if shards.is_some() {
            self.joints
                .retain(|joint| joint.part != id && joint.support != Support::Part(id));
        }
        // Une matière continue suit les deux morceaux, pas seulement celui qui
        // contient le milieu de la section.
        let neighbours = self.unseam(id);
        self.sew(&ids, &neighbours, states);
        for joint in &mut self.joints {
            if joint.part == id {
                let index = usize::from(joint.center.dot(cut.normal) > cut.at);
                joint.part = ids[index];
                joint.center -= cut.sides[index].center;
            } else if joint.support == Support::Part(id) {
                // La section est exprimée dans le repère de l'autre pièce.
                let Some(other) = states.get(&joint.part) else {
                    continue;
                };
                let world = other.position + other.orientation * joint.center;
                let local = state.orientation.inverse() * (world - state.position);
                joint.support = Support::Part(ids[usize::from(local.dot(cut.normal) > cut.at)]);
            }
        }
        Ok(Some(Fracture {
            part: id,
            fragments,
            material: piece.material,
            utilization: value,
        }))
    }

    /// Ôte les liaisons de matière d'une pièce ; retourne ses voisines.
    fn unseam(&mut self, id: PartId) -> Vec<PartId> {
        let mut neighbours = Vec::new();
        self.joints.retain(|joint| {
            let Support::Part(other) = joint.support else {
                return true;
            };
            let far = match (joint.part == id, other == id) {
                (true, _) => other,
                (_, true) => joint.part,
                _ => return true,
            };
            if joint.fixing == Fixing::Whole {
                neighbours.push(far);
            }
            joint.fixing != Fixing::Whole
        });
        neighbours
    }

    /// Faces d'une pièce, dans le monde.
    fn faces(&self, id: PartId, states: &BTreeMap<PartId, State>) -> Vec<Side> {
        let (Some(piece), Some(state)) = (self.pieces.get(&id), states.get(&id)) else {
            return Vec::new();
        };
        sides(&placed(&piece.vertices, state))
    }

    /// Lie par leur matière chacun de ces morceaux à chacun de ces voisins, là où
    /// ils se touchent face contre face.
    fn sew(&mut self, new: &[PartId], others: &[PartId], states: &BTreeMap<PartId, State>) {
        if others.is_empty() {
            return;
        }
        let far: Vec<_> = others
            .iter()
            .map(|&id| (id, self.faces(id, states)))
            .collect();
        for &id in new {
            let Some(state) = states.get(&id) else {
                continue;
            };
            let mine = self.faces(id, states);
            for (other, theirs) in &far {
                let whole = |id| self.pieces.get(id).map(|piece| piece.material.name);
                if *other != id
                    && whole(&id) == whole(other)
                    && let Some(section) = seam(&mine, theirs)
                {
                    let support = Support::Part(*other);
                    let joint = Joint::new(id, support, Fixing::Whole, &section, state);
                    self.joints.push(joint);
                }
            }
        }
    }

    /// Contacts du pas, rangés par pièce et par face, dans le repère de la pièce.
    fn gather_contacts(&mut self, simulation: &Simulation) {
        let h = simulation.time().0 / simulation.step().max(1) as f64;
        let mut resting: BTreeMap<(PartId, Face), Patch> = BTreeMap::new();
        let mut impacts: BTreeMap<(PartId, Face), Patch> = BTreeMap::new();
        for contact in simulation.contact_impulses() {
            // Une pièce endormie garde ses appuis : rien à ranger.
            if simulation.is_asleep(contact.body) {
                continue;
            }
            let Some(&id) = self
                .assemblies
                .get(&contact.body)
                .and_then(|a| a.parts.get(contact.part))
            else {
                continue;
            };
            let Some(state) = self.state(simulation, id) else {
                continue;
            };
            let back = state.orientation.inverse();
            let point = back * (contact.point - state.position);
            let (table, time) = if contact.impact {
                (&mut impacts, IMPACT_TIME.max(h))
            } else {
                (&mut resting, h)
            };
            // Face poussée : celle que désigne la direction de la force. Un coin
            // touche trois faces, sa seule position ne suffit pas.
            let push = back * contact.impulse;
            let axis = (0..3)
                .max_by(|&a, &b| push[a].abs().total_cmp(&push[b].abs()))
                .unwrap_or(2);
            let side = (2 * axis + usize::from(push[axis] < 0.0)) as u8;
            let face: Face = (side, contact.other.0.index(), contact.other.1);
            let patch = table.entry((id, face)).or_insert(Patch::EMPTY);
            // Un corps mobile non construit (un joueur) n'est pas un sol rigide.
            patch.foundation = !self.assemblies.contains_key(&contact.other.0)
                && simulation.body(contact.other.0).is_none();
            patch.against = Some(contact.other);
            patch.add(point, back * contact.impulse / time);
        }
        for &(id, point, force) in &self.pressed {
            let Some(state) = self
                .pieces
                .get(&id)
                .and_then(|_| self.state(simulation, id))
            else {
                continue;
            };
            let back = state.orientation.inverse();
            let push = back * force;
            let axis = (0..3)
                .max_by(|&a, &b| push[a].abs().total_cmp(&push[b].abs()))
                .unwrap_or(2);
            let side = (2 * axis + usize::from(push[axis] < 0.0)) as u8;
            // Le gaz n'est pas un corps : un rang qu'aucun n'a.
            (impacts.entry((id, (side, usize::MAX, 0))))
                .or_insert(Patch::EMPTY)
                .add(back * (point - state.position), push);
        }
        for (&id, piece) in &mut self.pieces {
            if piece.body.is_some_and(|body| simulation.is_asleep(body)) {
                piece.impacts.clear();
                continue;
            }
            for patch in piece.resting.values_mut() {
                patch.force *= 1.0 - SMOOTHING;
                patch.moment *= 1.0 - SMOOTHING;
            }
            let all = (id, (0, 0, 0))..=(id, (u8::MAX, usize::MAX, usize::MAX));
            piece.current = resting
                .range(all.clone())
                .map(|(&(_, face), &patch)| (face, patch))
                .collect();
            for (&(_, face), new) in resting.range(all.clone()) {
                let patch = piece.resting.entry(face).or_insert(Patch::EMPTY);
                patch.force += new.force * SMOOTHING;
                patch.moment += new.moment * SMOOTHING;
                (patch.low, patch.high) = (new.low, new.high);
                patch.foundation = new.foundation;
                patch.against = new.against;
            }
            // Un appui disparu s'efface.
            piece.resting.retain(|_, patch| patch.force.length() > 1e-6);
            piece.impacts = impacts
                .range(all)
                .map(|(&(_, face), &patch)| (face, patch))
                .collect();
        }
    }

    /// Efforts des liaisons et des sections dans l'état courant.
    fn evaluate(&mut self, simulation: &Simulation) {
        self.gather_contacts(simulation);
        let mut results = BTreeMap::new();
        let mut sections: BTreeMap<PartId, (usize, f64)> = BTreeMap::new();
        // Pièces endormies : mêmes charges, mêmes efforts qu'à l'endormissement.
        let mut asleep: BTreeSet<PartId> = BTreeSet::new();
        for (&body, assembly) in &self.assemblies {
            if simulation.is_asleep(body) {
                asleep.extend(&assembly.parts);
                continue;
            }
            // Les appuis au sol d'un corps libre sont déjà des contacts du moteur.
            let joints: Vec<usize> = (0..self.joints.len())
                .filter(|&j| {
                    let joint = &self.joints[j];
                    assembly.parts.binary_search(&joint.part).is_ok()
                        && (assembly.anchored || joint.fixing != Fixing::Resting)
                })
                .collect();
            // Sans contact ni liaison (chute libre), rien n'est sollicité.
            let idle = joints.is_empty()
                && assembly.parts.iter().all(|id| {
                    let piece = &self.pieces[id];
                    piece.resting.is_empty() && piece.impacts.is_empty()
                });
            if idle {
                continue;
            }
            let states: Vec<State> = assembly
                .parts
                .iter()
                .filter_map(|&id| self.state(simulation, id))
                .collect();
            if states.len() != assembly.parts.len() {
                continue;
            }
            let analysis = self.analyse(assembly, &states, joints, false);
            for (&j, effort) in analysis.joints.iter().zip(&analysis.efforts) {
                let joint = &self.joints[j];
                if joint.fixing == Fixing::Resting {
                    continue;
                }
                let strength = joint.fixing.strength(
                    self.pieces[&joint.part].material,
                    self.support_material(joint.support),
                );
                let value = utilization(effort, joint.half, &strength);
                results.insert(j, value / self.toughness(joint));
            }

            // Sections intérieures de chaque pièce. Le lissage retient un moment
            // des efforts disparus : une coupe n'est dépassée que si les
            // contacts du pas la dépassent aussi.
            let mut confirmation: Option<Analysis> = None;
            for (index, &id) in assembly.parts.iter().enumerate() {
                let piece = &self.pieces[&id];
                let fine = self.detail != Detail::STANDARD;
                if piece.cuts.is_empty() && !fine {
                    continue;
                }
                let mut values = self.cut_ratios(assembly, &states, &analysis, index, false);
                if values.iter().any(|&value| value > 1.0) {
                    let now = confirmation.get_or_insert_with(|| {
                        let joints = analysis.joints.clone();
                        self.analyse(assembly, &states, joints, true)
                    });
                    let confirmed = self.cut_ratios(assembly, &states, now, index, true);
                    for (value, other) in values.iter_mut().zip(confirmed) {
                        *value = value.min(other);
                    }
                    // Un morceau soudé au reste d'un objet percé ne porte pas seul.
                    if self.sewn(id) {
                        for (rank, value) in values.iter_mut().enumerate() {
                            let Some(cut) = piece.cut(rank).filter(|_| *value > 1.0) else {
                                continue;
                            };
                            for (analysis, now) in [(&analysis, false), (&*now, true)] {
                                let whole =
                                    self.whole_ratio(assembly, &states, analysis, index, cut, now);
                                *value = value.min(whole);
                            }
                        }
                    } else if values.iter().any(|&value| value > 1.0) {
                        self.relieve(simulation, assembly, &states, &analysis, index, &mut values);
                    }
                }
                let worst = values
                    .into_iter()
                    .enumerate()
                    .max_by(|a, b| a.1.total_cmp(&b.1));
                if let Some(worst) = worst {
                    sections.insert(id, worst);
                }
            }
        }
        for (j, value) in results {
            self.joints[j].utilization = value;
        }
        for (id, piece) in &mut self.pieces {
            if !asleep.contains(id) {
                piece.section = sections.get(id).copied();
            }
        }
    }

    /// Taux à atteindre pour qu'une liaison cède : 1, sauf dans la matière, où la
    /// fissure doit aussi payer sa surface, comme dans une pièce d'un seul bloc.
    fn toughness(&self, joint: &Joint) -> f64 {
        let (Fixing::Whole, Support::Part(other)) = (joint.fixing, joint.support) else {
            return 1.0;
        };
        let material = self.pieces[&joint.part].material;
        let volume = (self.pieces[&joint.part].mass + self.pieces[&other].mass) / material.density;
        energy_threshold(joint.half, volume, material.characteristic_length())
    }

    /// Liaison placée dans le monde, entre des pièces de cet ensemble.
    fn link(&self, assembly: &Assembly, states: &[State], j: usize) -> Option<Link> {
        let joint = &self.joints[j];
        let a = assembly.parts.binary_search(&joint.part).ok()?;
        let b = match joint.support {
            Support::Ground => None,
            Support::Part(other) => Some(assembly.parts.binary_search(&other).ok()?),
        };
        let turn = states[a].orientation;
        Some(Link {
            a,
            b,
            center: states[a].position + turn * joint.center,
            axes: joint.axes.map(|axis| turn * axis),
            half: joint.half,
        })
    }

    /// Charges, mouvement et efforts des liaisons d'un ensemble, sous les appuis
    /// lissés ou ceux du dernier pas (`now`).
    fn analyse(
        &self,
        assembly: &Assembly,
        states: &[State],
        joints: Vec<usize>,
        now: bool,
    ) -> Analysis {
        // Poids et contacts.
        let mut loads: Vec<Load> = assembly
            .parts
            .iter()
            .zip(states)
            .map(|(id, state)| {
                let piece = &self.pieces[id];
                let (mut force, mut moment) = (DVec3::ZERO, DVec3::ZERO);
                for patch in piece.patches(now) {
                    force += patch.force;
                    moment += patch.moment;
                }
                Load {
                    center: state.position,
                    force: self.gravity * piece.mass + state.orientation * force,
                    moment: state.orientation * moment,
                }
            })
            .collect();
        // Mouvement d'ensemble : accélération du centre et angulaire.
        let motion = if assembly.anchored {
            None
        } else {
            self.add_inertia(assembly, states, &mut loads)
        };
        // Un appui simple ne tire pas : on retire ceux qui devraient le faire
        // et on recalcule.
        let (mut joints, mut links): (Vec<usize>, Vec<Link>) = joints
            .into_iter()
            .filter_map(|j| Some((j, self.link(assembly, states, j)?)))
            .unzip();
        // Dans le repère d'un corps libre, ses pièces et ses liaisons ne bougent jamais : la
        // factorisation sert à tous les pas, même s'il tourne.
        let turn = (!assembly.anchored)
            .then(|| states[0].orientation * self.pieces[&assembly.parts[0]].rotation.inverse());
        if let Some(turn) = turn {
            let back = turn.inverse();
            for (load, id) in loads.iter_mut().zip(&assembly.parts) {
                *load = Load {
                    center: self.pieces[id].offset,
                    force: back * load.force,
                    moment: back * load.moment,
                };
            }
        }
        let place = |link: &Link, j: usize| -> Link {
            if turn.is_none() {
                return *link;
            }
            let (joint, piece) = (&self.joints[j], &self.pieces[&assembly.parts[link.a]]);
            Link {
                center: piece.offset + piece.rotation * joint.center,
                axes: joint.axes.map(|axis| piece.rotation * axis),
                ..*link
            }
        };
        let efforts = loop {
            let placed: Vec<Link> = (links.iter().zip(&joints))
                .map(|(link, &j)| place(link, j))
                .collect();
            let mut efforts = solve_kept(&mut assembly.factors.borrow_mut(), &loads, &placed);
            if let Some(turn) = turn {
                for effort in &mut efforts {
                    (effort.force, effort.moment) = (turn * effort.force, turn * effort.moment);
                }
            }
            let before = joints.len();
            (joints, links) = joints
                .iter()
                .zip(&links)
                .zip(&efforts)
                .filter(|&((&j, _), effort)| {
                    self.joints[j].fixing != Fixing::Resting || effort.normal <= 0.0
                })
                .map(|((&j, &link), _)| (j, link))
                .unzip();
            if joints.len() == before {
                break efforts;
            }
        };
        let mut around = vec![Vec::new(); assembly.parts.len()];
        for (rank, link) in links.iter().enumerate() {
            around[link.a].push(rank);
            if let Some(b) = link.b.filter(|&b| b != link.a) {
                around[b].push(rank);
            }
        }
        Analysis {
            joints,
            links,
            efforts,
            around,
            motion,
        }
    }

    /// Taux de travail de chaque coupe d'une pièce de l'ensemble.
    fn cut_ratios(
        &self,
        assembly: &Assembly,
        states: &[State],
        analysis: &Analysis,
        index: usize,
        now: bool,
    ) -> Vec<f64> {
        let piece = &self.pieces[&assembly.parts[index]];
        let (actions, local) = self.actions(assembly, states, analysis, index, now);
        let of = |cuts: &[Cut]| {
            ratios(
                cuts,
                piece.mass,
                &local,
                &actions,
                &piece.material.strength,
                (
                    piece.mass / piece.material.density,
                    piece.material.characteristic_length(),
                ),
            )
        };
        let mut values = of(&piece.cuts);
        // Une pièce trop petite pour les plans ordinaires reçoit les fins
        // d'office ; les autres quand elles sont sollicitées.
        let stressed = piece.cuts.is_empty() || values.iter().any(|&value| value > STRESSED);
        if self.detail != Detail::STANDARD && (stressed || piece.fine.get().is_some()) {
            let fine = piece
                .fine
                .get_or_init(|| cuts(&piece.vertices, self.detail, &piece.material.cleavage()));
            values.extend(of(fine));
        }
        // Ce qui tient encore à d'autres pièces ou au sol décide de l'effondrement :
        // il casse sans limite.
        let loose = assembly.parts.len() == 1 && !self.anchored(assembly.parts[0]);
        if let Some(most) = self.fragments.filter(|_| loose) {
            let lightest = piece.origin / f64::from(most.max(1)) * (1.0 - 1e-9);
            for (rank, value) in values.iter_mut().enumerate() {
                let light = |cut: &Cut| {
                    let mut sides = cut.sides.iter();
                    sides.any(|side| piece.mass * side.share < lightest)
                };
                if piece.cut(rank).is_some_and(light) {
                    *value = 0.0;
                }
            }
        }
        values
    }

    /// Ôte des coupes dépassées d'une pièce serrée entre deux appuis à plat la
    /// flexion qui ne vient que des points d'appui choisis par le solveur.
    fn relieve(
        &self,
        simulation: &Simulation,
        assembly: &Assembly,
        states: &[State],
        analysis: &Analysis,
        index: usize,
        values: &mut [f64],
    ) {
        let piece = &self.pieces[&assembly.parts[index]];
        let bearings = self.bearings(simulation, piece, &states[index]);
        if bearings.is_empty() {
            return;
        }
        let (actions, motion) = self.actions(assembly, states, analysis, index, false);
        let forces: Vec<DVec3> = actions.iter().map(|action| action.force).collect();
        let volume = piece.mass / piece.material.density;
        let length = piece.material.characteristic_length();
        for (rank, value) in values.iter_mut().enumerate() {
            let Some(cut) = piece.cut(rank).filter(|_| *value > 1.0) else {
                continue;
            };
            let Some(clamp) = clamped(cut, &piece.vertices, &bearings, &forces) else {
                continue;
            };
            let effort = clamp.limit(cut, section(cut, piece.mass, &motion, &actions));
            let limited = utilization(&effort, cut.half, &piece.material.strength)
                / energy_threshold(cut.half, volume, length);
            *value = value.min(limited);
        }
    }

    /// Appuis à plat du dernier pas sur les faces d'une pièce.
    fn bearings(&self, simulation: &Simulation, piece: &Piece, state: &State) -> Vec<Bearing> {
        let back = state.orientation.inverse();
        let down = back * self.gravity.normalize_or_zero();
        piece
            .patches(true)
            .filter_map(|patch| {
                let (axis, rising) = pushed(patch.force);
                let out = outward(axis, rising);
                let own = piece.shape.feature(out);
                if patch.foundation {
                    // Un sol n'est rigide et plan que sous la pièce.
                    return (down.dot(out) > 1.0 - 5e-5)
                        .then(|| Bearing::new((axis, rising), &own, None))?;
                }
                let (body, part) = patch.against?;
                let id = *self.assemblies.get(&body)?.parts.get(part)?;
                let there = self.state(simulation, id)?;
                let towards = state.orientation * -out;
                let other: Vec<DVec3> = face(
                    self.pieces[&id].shape.as_ref(),
                    there.position,
                    there.orientation,
                    towards,
                )
                .into_iter()
                .map(|p| back * (p - state.position))
                .collect();
                Bearing::new((axis, rising), &own, Some(&other))
            })
            .collect()
    }

    /// Vrai si la matière continue de l'autre côté d'une face de la pièce.
    fn sewn(&self, id: PartId) -> bool {
        self.joints.iter().any(|joint| {
            joint.fixing == Fixing::Whole
                && (joint.part == id || joint.support == Support::Part(id))
        })
    }

    /// Taux de travail de la section **entière** de l'objet dans le plan d'une
    /// coupe d'un de ses morceaux : celle de ce morceau et de tous ceux que le
    /// plan coupe et que la matière relie dans ce plan. Les morceaux n'existent
    /// que pour le calcul ; la matière, elle, travaille comme une seule poutre.
    fn whole_ratio(
        &self,
        assembly: &Assembly,
        states: &[State],
        analysis: &Analysis,
        index: usize,
        cut: &Cut,
        now: bool,
    ) -> f64 {
        let first = &states[index];
        let normal = first.orientation * cut.normal;
        let [u, v] = cut.basis.map(|axis| first.orientation * axis);
        let at = normal.dot(first.position) + cut.at;
        let seams: Vec<Link> = analysis
            .joints
            .iter()
            .zip(&analysis.links)
            .filter(|&(&j, _)| self.joints[j].fixing == Fixing::Whole)
            .map(|(_, &link)| link)
            .filter(|link| {
                let reach = normal.dot(link.axes[0]).abs() * link.half[0]
                    + normal.dot(link.axes[1]).abs() * link.half[1];
                (normal.dot(link.center) - at).abs() < reach
            })
            .collect();

        let (mut area, mut volume, mut held) = (0.0, 0.0, false);
        let (mut force, mut moment) = (DVec3::ZERO, DVec3::ZERO);
        let (mut first_moment, mut spread) = (DVec3::ZERO, [0.0; 2]);
        let mut reached = vec![index];
        let mut next = 0;
        while let Some(&member) = reached.get(next) {
            next += 1;
            let (state, piece) = (&states[member], &self.pieces[&assembly.parts[member]]);
            let back = state.orientation.inverse();
            let Some(cut) = cut_at(
                &piece.vertices,
                back * normal,
                [back * u, back * v],
                at - normal.dot(state.position),
            ) else {
                continue;
            };
            let (actions, motion) = self.actions(assembly, states, analysis, member, now);
            let effort = section(&cut, piece.mass, &motion, &actions);
            // Sommes autour du centre du premier morceau, puis transport.
            let middle = state.position + state.orientation * cut.middle - first.position;
            let push = state.orientation * effort.force;
            let own = 4.0 * cut.half[0] * cut.half[1];
            force += push;
            moment += state.orientation * effort.moment + middle.cross(push);
            area += own;
            first_moment += middle * own;
            for (k, axis) in [u, v].into_iter().enumerate() {
                spread[k] += own * (cut.half[k].powi(2) / 3.0 + middle.dot(axis).powi(2));
            }
            volume += piece.mass / piece.material.density;
            held |= carried(&cut, &actions);
            for link in &seams {
                let far = match link.b {
                    Some(b) if link.a == member => b,
                    Some(b) if b == member => link.a,
                    _ => continue,
                };
                if !reached.contains(&far) {
                    reached.push(far);
                }
            }
        }
        if area <= 0.0 {
            return f64::INFINITY;
        }
        let center = first_moment / area;
        moment -= center.cross(force);
        // Rectangle de mêmes moments quadratiques ; son aire diffère de la vraie
        // si la section est creuse, d'où le facteur sur les efforts.
        let half: [f64; 2] = std::array::from_fn(|k| {
            let axis = [u, v][k];
            (3.0 * (spread[k] / area - center.dot(axis).powi(2)).max(0.0)).sqrt()
        });
        let scale = 4.0 * half[0] * half[1] / area;
        let hold = if held { 0.0 } else { scale };
        let tension = force.dot(normal);
        let effort = Effort {
            normal: tension * scale,
            shear: hold * (force - normal * tension).length(),
            bending: [hold * moment.dot(u), hold * moment.dot(v)],
            torsion: hold * moment.dot(normal),
            force,
            moment,
        };
        let material = self.pieces[&assembly.parts[index]].material;
        let side = 0.5 * area.sqrt();
        utilization(&effort, half, &material.strength)
            / energy_threshold([side; 2], volume, material.characteristic_length())
    }

    /// Ce qui agit sur une pièce (contacts et liaisons) et son mouvement, dans
    /// son repère.
    fn actions(
        &self,
        assembly: &Assembly,
        states: &[State],
        analysis: &Analysis,
        index: usize,
        now: bool,
    ) -> (Vec<Spread>, Motion) {
        let (id, state) = (assembly.parts[index], &states[index]);
        let piece = &self.pieces[&id];
        let back = state.orientation.inverse();
        let mut actions: Vec<Spread> = piece.patches(now).map(Patch::spread).collect();
        for &rank in &analysis.around[index] {
            let (found, effort) = (&analysis.links[rank], &analysis.efforts[rank]);
            let sign = if found.a == index { 1.0 } else { -1.0 };
            let point = back * (found.center - state.position);
            // Étendue de la section fixée, selon les axes de la pièce.
            let reach = (back * found.axes[0]).abs() * found.half[0]
                + (back * found.axes[1]).abs() * found.half[1];
            actions.push(Spread {
                force: back * effort.force * sign,
                couple: back * effort.moment * sign,
                point,
                low: point - reach,
                high: point + reach,
                foundation: false,
            });
        }
        let (linear, angular, spin) = analysis.motion.map_or(
            (DVec3::ZERO, DVec3::ZERO, DVec3::ZERO),
            |(center, linear, angular, spin)| {
                let arm = state.position - center;
                let here = linear + angular.cross(arm) + spin.cross(spin.cross(arm));
                (here, angular, spin)
            },
        );
        let local = Motion {
            field: back * (self.gravity - linear),
            angular: back * angular,
            spin: back * spin,
        };
        (actions, local)
    }

    /// Corps libre : retire à chaque pièce sa masse fois son accélération, celle
    /// que les charges donnent à l'ensemble (principe de d'Alembert).
    ///
    /// Retourne le centre, son accélération, l'accélération angulaire et la
    /// vitesse angulaire.
    fn add_inertia(
        &self,
        assembly: &Assembly,
        states: &[State],
        loads: &mut [Load],
    ) -> Option<(DVec3, DVec3, DVec3, DVec3)> {
        let masses: Vec<f64> = assembly
            .parts
            .iter()
            .map(|id| self.pieces[id].mass)
            .collect();
        let total: f64 = masses.iter().sum();
        let center: DVec3 = states
            .iter()
            .zip(&masses)
            .map(|(s, m)| s.position * (m / total))
            .sum();
        let mut tensor = DMat3::ZERO;
        let (mut force, mut moment) = (DVec3::ZERO, DVec3::ZERO);
        for ((id, state), load) in assembly.parts.iter().zip(states).zip(loads.iter()) {
            let piece = &self.pieces[id];
            let arm = state.position - center;
            tensor += inertia(piece, state.orientation) + parallel(piece.mass, arm);
            force += load.force;
            moment += load.moment + arm.cross(load.force);
        }
        let spin = states.first().map_or(DVec3::ZERO, |s| s.angular);
        let linear = force / total;
        let angular = tensor.inverse() * (moment - spin.cross(tensor * spin));
        if !angular.is_finite() {
            return None;
        }
        for ((id, state), load) in assembly.parts.iter().zip(states).zip(loads.iter_mut()) {
            let piece = &self.pieces[id];
            let arm = state.position - center;
            let acceleration = linear + angular.cross(arm) + spin.cross(spin.cross(arm));
            let own = inertia(piece, state.orientation);
            load.force -= acceleration * piece.mass;
            load.moment -= own * angular + spin.cross(own * spin);
        }
        Some((center, linear, angular, spin))
    }
}

#[cfg(test)]
mod tests {
    use engine_core::quantities::{Acceleration, Mass, Position, Time, Velocity};
    use engine_core::{Collider, Cuboid, Particle, Plane};
    use physics_dynamics::UniformGravity;

    use super::*;

    #[test]
    fn a_squeeze_that_has_ended_does_not_break_a_pebble() {
        let gravity = DVec3::new(0.0, 0.0, -engine_core::EARTH_GRAVITY);
        let far = Particle::new(
            Position(DVec3::new(9.0, 0.0, 9.0)),
            Velocity(DVec3::ZERO),
            Mass(1.0),
        )
        .unwrap();
        let mut simulation = Simulation::new(far, Vec::new(), Time(1.0 / 120.0)).unwrap();
        let witness = simulation.bodies().next().unwrap();
        simulation.remove_body(witness);
        simulation
            .add_field(Box::new(
                UniformGravity::new(Acceleration(gravity)).unwrap(),
            ))
            .unwrap();
        let floor = Collider::new(Arc::new(Plane::new(DVec3::Z).unwrap()), 0.0).unwrap();
        simulation.add_static(Position(DVec3::ZERO), floor).unwrap();

        // Gravat de béton de 10 cm posé au sol.
        let mut structures = Structures::new(gravity, 0.0, 0.5);
        let half = 0.05;
        let corners = (0..8)
            .map(|i| {
                let sign = |bit: u8| if i & bit == 0 { -half } else { half };
                DVec3::new(sign(1), sign(2), sign(4))
            })
            .collect();
        let pebble = Placed {
            shape: Arc::new(Cuboid::new(DVec3::splat(half)).unwrap()),
            position: DVec3::new(0.0, 0.0, half),
            orientation: DQuat::IDENTITY,
            velocity: DVec3::ZERO,
            material: Material::named("BETON").unwrap(),
            mass: 2.7,
            vertices: corners,
        };
        let id = structures
            .add(&mut simulation, pebble, &[], Fixing::Resting)
            .unwrap();
        for _ in 0..30 {
            assert!(structures.step(&mut simulation).unwrap().is_empty());
        }

        // Ce que le lissage retient d'un pincement de 100 kN qui vient de
        // cesser : sous le sol, et sur une face que plus rien ne touche.
        let squeeze = DVec3::new(40e3, 0.0, 100e3);
        let piece = structures.pieces.get_mut(&id).unwrap();
        let (&below, _) = piece.resting.iter().next().unwrap();
        for (face, force, at) in [
            (below, squeeze, DVec3::new(-half, 0.0, -half)),
            ((5, 999, 0), -squeeze, DVec3::new(half, 0.0, half)),
        ] {
            let mut patch = Patch::EMPTY;
            patch.add(at, force);
            piece.resting.insert(face, patch);
        }
        let report = structures.step(&mut simulation).unwrap();
        assert!(report.fractures.is_empty(), "{:?}", report.fractures);
    }
}
