//! Contenu du bac à sable : la simulation, les pièces et la construction. Aucun
//! code de rendu ici, pour que la scène se teste sans fenêtre.

mod air;
#[cfg(test)]
mod load;
mod noise;
mod states;
pub mod water;

use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use engine_core::quantities::{Acceleration, Mass, Position, Time, Velocity};
use engine_core::{
    BodyId, Collider, ConvexHull, DMat3, DQuat, DVec3, Oriented, Particle, Plane, Shape,
    Simulation, SimulationError, convex_triangles, shape_gap,
};
use physics_coupling::Coupling;
use physics_deformable::{Material as Rubber, Obstacle, Solid, TetMesh, Thermal};
use physics_dynamics::UniformGravity;
use physics_structures::{
    Carved, Family, Fixing, Fracture, Fragment, Material, PartId, Placed, Structures, Support,
    Touch,
};

use crate::build::{Brush, Form, Mesh, Model, model};
use crate::mesh::{self, Vertex};
use crate::player::{Player, RADIUS};
use crate::ray::Hitbox;
use crate::replay::{Chunk, Pose, STEPS_PER_IMAGE};
use crate::settings::Precision;
use crate::sound::Noise;
use crate::storage::{Fixings, Op, Scenario};
use air::Air;
use states::Samples;
use water::{Hot, Liquid, Tank};

/// Pas fixe de la physique, en secondes.
pub const TIME_STEP: f64 = 1.0 / 120.0;
/// Une pièce plus loin de l'origine est retirée. Laisse la place aux morceaux
/// d'une pièce de 100 m.
const FAR: f64 = 200.0;
/// Portée de la construction, en mètres.
const REACH: f64 = 12.0;

/// Politique de calcul du bac à sable : tous les cœurs sauf deux, laissés au rendu
/// (fil principal, attente du GPU) et au système. Les scènes actuelles sont
/// petites : la plupart des boucles restent sous les seuils de répartition.
pub fn compute() -> engine_core::Compute {
    // Un seul groupe de fils pour toutes les scènes : en créer un par scène
    // multiplierait les fils (une scène par test, par chargement).
    static COMPUTE: std::sync::OnceLock<engine_core::Compute> = std::sync::OnceLock::new();
    COMPUTE
        .get_or_init(|| {
            let cores = std::thread::available_parallelism().map_or(1, usize::from);
            engine_core::Compute::with_threads(cores.saturating_sub(2).max(1))
                .unwrap_or_else(|_| engine_core::Compute::serial())
        })
        .clone()
}

const GRAVITY: DVec3 = DVec3::new(0.0, 0.0, -engine_core::EARTH_GRAVITY);
const RESTITUTION: f64 = 0.2;
const FRICTION: f64 = 0.5;
/// Passages au plus d'un groupe de chocs élastiques en mode éco, au lieu de 4000.
const ELASTIC_ECO: usize = 256;

/// Température ambiante (K) du bloc mou au départ et de la référence de sa dilatation.
const AMBIENT: f64 = 293.15;

/// Ce qu'il faut pour dessiner un corps.
#[derive(Debug, Clone, Copy)]
pub struct Visual {
    pub mesh: Mesh,
    /// Échelle appliquée au maillage unité.
    pub scale: DVec3,
    pub color: [f32; 3],
    /// 1 : opaque.
    pub opacity: f32,
    /// Matière réelle, pour la photo ; aucune si la couleur a un autre sens.
    pub material: Option<&'static Material>,
}

/// Pièce placée, prête à dessiner.
#[derive(Debug, Clone, Copy)]
pub struct Drawn {
    pub position: DVec3,
    pub orientation: DQuat,
    pub visual: Visual,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    Wall,
    Tower,
    Shapes,
    Site,
    /// Bloc déformable (éléments finis) sous des cubes qui tombent.
    Soft,
    /// Bassin d'eau où flottent, plongent et coulent les pièces.
    Water,
    /// Le même bassin, plein de lave qui refroidit et durcit.
    Lava,
    /// Vitrine où une plaque chaude et un ventilateur remuent l'air, et l'air les pièces.
    Air,
    /// Échantillons dont on règle la température et la pression.
    States,
    /// Aluminium liquide où fondent des blocs d'aluminium.
    Melting,
    /// Bassin d'eau qui bout sur un fond chauffant.
    Boiling,
}

impl Kind {
    pub const ALL: [Self; 11] = [
        Self::Wall,
        Self::Tower,
        Self::Shapes,
        Self::Site,
        Self::Soft,
        Self::Water,
        Self::Lava,
        Self::Air,
        Self::States,
        Self::Melting,
        Self::Boiling,
    ];

    pub fn name(self) -> &'static str {
        match self {
            Self::Wall => "mur",
            Self::Tower => "tour",
            Self::Shapes => "formes",
            Self::Site => "chantier",
            Self::Soft => "mou",
            Self::Water => "eau",
            Self::Lava => "lave",
            Self::Air => "air",
            Self::States => "etats",
            Self::Melting => "fonte",
            Self::Boiling => "ebullition",
        }
    }
}

struct Object {
    visual: Visual,
    shape: Arc<dyn Shape>,
    /// Partagée avec les vues, sans copie.
    hitbox: Arc<Hitbox>,
    volume: f64,
    /// En kg.
    mass: f64,
    /// Réglages du joueur ; `None` pour le décor et les boules.
    brush: Option<Brush>,
}

/// Ce que le regard touche.
pub struct Aim {
    distance: f64,
    pub point: DVec3,
    pub normal: DVec3,
    /// Pièce visée ; `None` pour le sol.
    part: Option<PartId>,
}

/// Un objet touché par la pièce à poser, et sa fixation.
struct Contact {
    /// Sections de contact, avec le rang du morceau posé : plusieurs si l'un des
    /// deux objets est creux ou percé.
    touches: Vec<(usize, Touch)>,
    /// L'objet d'appui, par le premier de ses morceaux.
    lead: Support,
    /// Matière de l'appui, ou le sol.
    name: &'static str,
    choices: Vec<Fixing>,
    fixing: Fixing,
}

impl Contact {
    /// Prend cette fixation, ou reste simplement posé si l'appui la refuse.
    fn set(&mut self, fixing: Fixing) {
        self.fixing = if self.choices.contains(&fixing) {
            fixing
        } else {
            Fixing::Resting
        };
    }
}

/// Pose en attente du choix des fixations : la même pour tous les contacts, ou
/// une par contact.
pub struct Pending {
    brush: Brush,
    model: Model,
    position: DVec3,
    contacts: Vec<Contact>,
    /// Fixations possibles avec au moins un appui.
    choices: Vec<Fixing>,
    /// Fixation commune.
    common: Fixing,
    /// Contact réglé seul ; `None` : tous à la fois.
    focus: Option<usize>,
}

/// Contacts affichés au plus à la fois.
const LISTED: usize = 6;

/// Fixation suivante dans la liste, en boucle.
fn turned(choices: &[Fixing], from: Fixing, notches: i32) -> Fixing {
    let rank = choices.iter().position(|&f| f == from).unwrap_or(0) as i32;
    choices[(rank + notches).rem_euclid(choices.len() as i32) as usize]
}

impl Pending {
    pub fn fixing(&self) -> Fixing {
        self.common
    }

    /// Y a-t-il autre chose à faire que simplement poser ?
    pub fn has_choice(&self) -> bool {
        self.choices.len() > 1
    }

    fn set_all(&mut self, fixing: Fixing) {
        self.common = fixing;
        for contact in &mut self.contacts {
            contact.set(fixing);
        }
    }

    /// Propose partout cette fixation si elle est possible.
    pub fn prefer(&mut self, fixing: Fixing) {
        if self.choices.contains(&fixing) {
            self.set_all(fixing);
        }
    }

    /// Change la fixation du contact réglé, ou de tous.
    pub fn turn(&mut self, notches: i32) {
        match self.focus {
            Some(index) => {
                let contact = &mut self.contacts[index];
                contact.fixing = turned(&contact.choices, contact.fixing, notches);
            }
            None => self.set_all(turned(&self.choices, self.common, notches)),
        }
    }

    /// Passe au contact suivant ; après le dernier, à tous.
    pub fn next_contact(&mut self) {
        if self.contacts.len() > 1 {
            let next = self.focus.map_or(0, |index| index + 1);
            self.focus = (next < self.contacts.len()).then_some(next);
        }
    }

    /// Texte du choix en cours.
    pub fn lines(&self) -> Vec<String> {
        let mark = |marked| if marked { ">" } else { " " };
        let (title, choices, chosen) = match self.focus {
            Some(index) => {
                let contact = &self.contacts[index];
                (
                    format!("FIXATION DU CONTACT {} : {}", index + 1, contact.name),
                    &contact.choices,
                    contact.fixing,
                )
            }
            None => ("FIXATION".into(), &self.choices, self.common),
        };
        let mut lines = vec![format!(
            "{title}   (MOLETTE, CLIC DROIT VALIDE, ECHAP ANNULE)"
        )];
        lines.extend(
            choices
                .iter()
                .map(|&f| format!("{} {}", mark(f == chosen), f.name())),
        );
        let count = self.contacts.len();
        if count > 1 {
            lines.push(format!("{count} CONTACTS   (TAB: LES REGLER UN PAR UN)"));
            // La fenêtre de la liste suit le contact réglé.
            let first = self
                .focus
                .map_or(0, |index| (index + 1).saturating_sub(LISTED));
            for (index, contact) in self.contacts.iter().enumerate().skip(first).take(LISTED) {
                lines.push(format!(
                    "{} {} {} : {}",
                    mark(self.focus == Some(index)),
                    index + 1,
                    contact.name,
                    contact.fixing.name()
                ));
            }
            if count > LISTED {
                lines.push(format!("  + {} AUTRES", count - LISTED));
            }
        }
        lines
    }

    /// Plaque de couleur sur la surface du contact réglé seul.
    pub fn highlight(&self) -> Option<Drawn> {
        // La plus grande section représente le contact.
        let touches = self.contacts[self.focus?].touches.iter();
        let (_, touch) = touches.max_by(|a, b| a.1.area().total_cmp(&b.1.area()))?;
        let [u, v, normal] = touch.axes();
        let [a, b] = touch.half();
        // Dépasse un peu, pour se voir entre les deux pièces.
        let margin = 0.015;
        Some(Drawn {
            position: touch.center(),
            orientation: DQuat::from_mat3(&DMat3::from_cols(u, v, normal)),
            visual: Visual {
                mesh: Mesh::Cube,
                scale: DVec3::new(a + margin, b + margin, margin),
                color: [1.0, 0.75, 0.05],
                opacity: 1.0,
                material: None,
            },
        })
    }

    pub fn drawn(&self) -> Drawn {
        Drawn {
            position: self.position,
            orientation: self.brush.orientation(),
            visual: Visual {
                mesh: self.model.mesh,
                scale: self.model.scale,
                color: self.brush.material.color,
                opacity: self.brush.material.opacity(),
                material: Some(self.brush.material),
            },
        }
    }
}

/// Refus d'une demande de construction.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Refusal {
    /// Rien à portée.
    NoTarget,
    Occupied,
    /// Le pinceau est une sphère.
    RoundTool,
    /// La pièce visée est une sphère.
    RoundTarget,
    TooManyPieces,
}

impl Refusal {
    pub fn message(self) -> &'static str {
        match self {
            Self::NoTarget => "RIEN A PORTEE",
            Self::Occupied => "EMPLACEMENT OCCUPE",
            Self::RoundTool => "UNE SPHERE NE PERCE PAS: CHANGER DE FORME",
            Self::RoundTarget => "ON NE PERCE PAS UNE SPHERE",
            Self::TooManyPieces => "TROP DE TROUS DANS CET OBJET",
        }
    }
}

pub struct Scene {
    simulation: Simulation,
    structures: Structures,
    objects: BTreeMap<PartId, Object>,
    /// Dernière rupture, pour l'affichage.
    broken: Option<String>,
    /// Ce qui a tapé ou cassé depuis la dernière remise.
    noises: Vec<Noise>,
    /// Pas écoutés, pour espacer les bruits de glissement.
    heard: u32,
    /// Maillages des morceaux, partagés avec les vues.
    fragments: BTreeMap<u64, Arc<[Vertex]>>,
    next_fragment: u64,
    /// Le joueur, quand il a un corps.
    player: Option<Player>,
    /// Où le joueur veut avoir les yeux.
    target: DVec3,
    /// Le sol.
    ground: BodyId,
    /// Mode éco : voir [`Scene::set_eco`].
    eco: bool,
    /// Précision maximale : aucun contact rapide.
    exact: bool,
    /// Morceaux que la casse a donnés depuis le début de la scène.
    rubble: usize,
    /// Enregistrement en cours, pour la relecture.
    tape: Option<Tape>,
    /// La scène de départ et ce qui y a été fait avant le premier pas.
    kind: Kind,
    journal: Vec<Op>,
    started: bool,
    /// Le solide déformable de la scène `mou`, couplé aux pièces qu'il porte.
    soft: Option<Soft>,
    /// Le bassin des scènes `eau` et `lave`.
    tank: Option<Tank>,
    /// La vitrine de la scène `air`.
    air: Option<Air>,
    samples: Option<Samples>,
}

/// Numéro réservé au maillage du solide déformable, qui change à chaque image.
const SOFT_MESH: u64 = u64::MAX;

/// Solide déformable et sa peau.
struct Soft {
    coupling: Coupling,
    /// Maillage fin (précision maximale, SimulMax) plutôt que grossier (Optimix).
    fine: bool,
    /// Triangles de la surface, sens direct vu de l'extérieur.
    faces: Vec<[usize; 3]>,
    color: [f32; 3],
}

impl Soft {
    /// Bloc de 1 × 1 × 0,3 m posé sur le sol, en mousse (E = 15 kPa).
    ///
    /// Maillage symétrique, qui ne dérive pas de côté sous une charge centrée (le découpage de
    /// Kuhn y dérivait de `2,5e-3` de l'enfoncement). Grossier en Optimix (96 tétraèdres,
    /// 6,8 ms par pas) ; fin en SimulMax (768 tétraèdres, ~100 ms par pas, plus lent que le
    /// temps réel). Mesures : `current-state.md`.
    fn block(fine: bool) -> Self {
        let size = DVec3::new(1.0, 1.0, 0.3);
        let divisions = if fine { (4, 4, 2) } else { (2, 2, 1) };
        let block = TetMesh::symmetric_block(size, divisions).expect("maillage du bloc");
        let rest: Vec<DVec3> = block
            .rest()
            .iter()
            .map(|p| *p - DVec3::new(0.5, 0.5, 0.0))
            .collect();
        let tets = block.tets().to_vec();
        let mesh = TetMesh::new(rest.clone(), tets.clone()).expect("maillage du bloc");
        // Propriétés thermiques d'une mousse de caoutchouc : conductivité 0,1 W/(m K), chaleur
        // massique 1500 J/(kg K), dilatation 1,7e-4 /K. Ordres de grandeur, non sourcés.
        let foam = Rubber::new(1.5e4, 0.35, 300.0)
            .expect("matériau du bloc")
            .with_thermal(Thermal::new(0.1, 1500.0, 1.7e-4).expect("propriétés thermiques"));
        let solid = Solid::new(mesh, foam)
            .with_compute(compute())
            .with_damping(0.0, 2e-3)
            .and_then(|solid| solid.with_tolerance(1e-9, 1e-18))
            .expect("amortissement et précision du bloc");
        let state = solid.rest_state();
        let mut coupling = Coupling::new(solid, state, TIME_STEP);
        coupling.loads = coupling
            .solid
            .masses()
            .iter()
            .map(|m| GRAVITY * *m)
            .collect();
        // Chaleur : l'amortissement et le frottement échauffent le bloc, isolé de l'air.
        let nodes = coupling.state.positions.len();
        coupling
            .enable_thermal(vec![AMBIENT; nodes], AMBIENT, Vec::new())
            .expect("chaleur du bloc");
        coupling.obstacles = vec![Obstacle::plane(DVec3::ZERO, DVec3::Z).expect("sol")];
        coupling.friction = FRICTION;
        coupling.scheme = physics_deformable::Scheme::Trapezoidal;
        // Les pièces empilées sur le bloc pèsent par celles qui le touchent.
        coupling.carry_weight(true);
        // Faces des tétraèdres vues une seule fois : la peau.
        let mut seen: BTreeMap<[usize; 3], (u32, [usize; 3])> = BTreeMap::new();
        for tet in &tets {
            for opposite in 0..4 {
                let mut face: Vec<usize> =
                    (0..4).filter(|&i| i != opposite).map(|i| tet[i]).collect();
                let apart = rest[tet[opposite]];
                let normal = (rest[face[1]] - rest[face[0]]).cross(rest[face[2]] - rest[face[0]]);
                if normal.dot(apart - rest[face[0]]) > 0.0 {
                    face.swap(1, 2);
                }
                let oriented = [face[0], face[1], face[2]];
                let mut key = oriented;
                key.sort_unstable();
                seen.entry(key).or_insert((0, oriented)).0 += 1;
            }
        }
        let faces = seen
            .into_values()
            .filter(|(count, _)| *count == 1)
            .map(|(_, face)| face)
            .collect();
        Self {
            coupling,
            fine,
            faces,
            color: [0.85, 0.45, 0.65],
        }
    }

    /// Triangles de la peau dans leur position actuelle, normales par face.
    fn skin(&self) -> Arc<[Vertex]> {
        let x = &self.coupling.state.positions;
        let mut out = Vec::with_capacity(self.faces.len() * 3);
        for &[a, b, c] in &self.faces {
            let normal = (x[b] - x[a]).cross(x[c] - x[a]).normalize_or_zero();
            for i in [a, b, c] {
                out.push([
                    x[i].x as f32,
                    x[i].y as f32,
                    x[i].z as f32,
                    normal.x as f32,
                    normal.y as f32,
                    normal.z as f32,
                ]);
            }
        }
        out.into()
    }

    /// Boîte alignée sur les axes du solide, élargie de `margin`.
    fn near(&self, point: DVec3, margin: f64) -> bool {
        let x = &self.coupling.state.positions;
        let low = x.iter().fold(DVec3::splat(f64::MAX), |m, p| m.min(*p));
        let high = x.iter().fold(DVec3::splat(f64::MIN), |m, p| m.max(*p));
        point.cmpge(low - margin).all() && point.cmple(high + margin).all()
    }
}

/// Ce qui a été enregistré et pas encore remis.
#[derive(Default)]
struct Tape {
    chunk: Chunk,
    /// Pas faits depuis le début de l'enregistrement.
    steps: u64,
    /// Pièces et maillages dont l'apparence est déjà remise.
    known: BTreeSet<PartId>,
    meshes: BTreeSet<u64>,
}

/// Description d'une pièce à créer.
struct Spawn {
    position: DVec3,
    orientation: DQuat,
    velocity: DVec3,
    mass: f64,
    model: Model,
    color: [f32; 3],
    material: &'static Material,
    brush: Option<Brush>,
}

fn material(name: &str) -> &'static Material {
    Material::named(name).expect("matériau de la table")
}

/// Pièce du décor, en pin plein et immobile. Sa masse suit son volume : à 1 kg
/// pour toutes, un cube de 40 cm (32 kg en pin) écrasé par un bloc de béton
/// faisait un rapport de masses de 700 que les solveurs itératifs tenaient mal.
fn decor(
    position: DVec3,
    form: Form,
    size: DVec3,
    color: [f32; 3],
) -> Result<Spawn, SimulationError> {
    let model = model(form, size, 6)?;
    let material = material("PIN");
    Ok(Spawn {
        position,
        orientation: DQuat::IDENTITY,
        velocity: DVec3::ZERO,
        mass: material.density * model.volume,
        model,
        color,
        material,
        brush: None,
    })
}

fn cube(position: DVec3, side: f64, color: [f32; 3]) -> Result<Spawn, SimulationError> {
    decor(position, Form::Block, DVec3::splat(side), color)
}

const BRICK: [f32; 3] = [0.72, 0.30, 0.18];
const SAND: [f32; 3] = [0.80, 0.66, 0.40];
const BLUE: [f32; 3] = [0.20, 0.45, 0.75];
const GREEN: [f32; 3] = [0.30, 0.62, 0.34];

fn contents(kind: Kind) -> Result<Vec<Spawn>, SimulationError> {
    let mut spawns = Vec::new();
    match kind {
        // Mur de 4 × 3 cubes de 40 cm, rangées droites.
        Kind::Wall => {
            for row in 0..3 {
                for column in 0..4 {
                    let x = (f64::from(column) - 1.5) * 0.42;
                    let z = 0.2 + 0.4 * f64::from(row);
                    let color = if (row + column) % 2 == 0 { BRICK } else { SAND };
                    spawns.push(cube(DVec3::new(x, 0.0, z), 0.4, color)?);
                }
            }
        }
        Kind::Tower => {
            for level in 0..7 {
                let z = 0.2 + 0.4 * f64::from(level);
                let color = if level % 2 == 0 { BRICK } else { BLUE };
                spawns.push(cube(DVec3::new(0.0, 0.0, z), 0.4, color)?);
            }
        }
        Kind::Shapes => {
            for i in 0..12 {
                let position = DVec3::new(
                    (f64::from(i % 4) - 1.5) * 0.6,
                    f64::from(i % 3) * 0.15,
                    0.6 + 0.45 * f64::from(i / 4),
                );
                spawns.push(match i % 3 {
                    0 => cube(position, 0.36, BRICK)?,
                    1 => decor(position, Form::Sphere, DVec3::splat(0.4), BLUE)?,
                    _ => decor(position, Form::Cylinder, DVec3::new(0.36, 0.36, 0.4), GREEN)?,
                });
            }
        }
        // Un seul bloc témoin : le terrain est à construire.
        Kind::States => {}
        Kind::Site => spawns.push(cube(DVec3::new(1.4, 0.0, 0.2), 0.4, SAND)?),
        // Un cube de 60 cm et 30 kg lâché de 15 cm sur le bloc mou (posé au centre, 0,3 m). Le contact ne
        // tient que par les sommets du bloc : le cube doit en couvrir au moins deux rangées,
        // sinon il bascule sur la ligne de sommets qui le porte.
        Kind::Soft => {
            let mut spawn = cube(DVec3::new(0.0, 0.0, 0.75), 0.6, BRICK)?;
            spawn.mass = 30.0;
            spawns.push(spawn);
        }
        // Un ballon de baudruche presque aussi léger que l'air, une balle creuse devant le
        // ventilateur, et un cube de pin que l'air doit contourner.
        Kind::Air => {
            let sphere = |at, size, color, mass| {
                decor(at, Form::Sphere, DVec3::splat(size), color).map(|s| Spawn { mass, ..s })
            };
            spawns.push(sphere(DVec3::new(0.3, 0.1, 0.9), 0.35, BRICK, 0.024)?);
            spawns.push(sphere(DVec3::new(-0.3, 0.0, 0.125), 0.25, BLUE, 0.03)?);
            spawns.push(cube(DVec3::new(0.1, -0.5, 0.15), 0.3, SAND)?);
        }
        // Dans le bassin : du pin qui flotte, et une boule d'acier qui coule, creuse dans l'eau.
        Kind::Water | Kind::Lava => {
            spawns.push(cube(DVec3::new(0.35, -0.3, 0.75), 0.4, BRICK)?);
            spawns.push(decor(
                DVec3::new(0.0, 0.4, 0.8),
                Form::Sphere,
                DVec3::splat(0.4),
                GREEN,
            )?);
            spawns.push(decor(
                DVec3::new(0.85, 0.3, 0.7),
                Form::Block,
                DVec3::new(0.35, 0.7, 0.25),
                SAND,
            )?);
            let mut heavy = decor(
                DVec3::new(0.85, -0.45, 1.1),
                Form::Sphere,
                DVec3::splat(0.3),
                [0.12, 0.12, 0.14],
            )?;
            heavy.mass = if kind == Kind::Water { 30.0 } else { 110.0 };
            heavy.material = material("ACIER");
            spawns.push(heavy);
        }
        // Des blocs d'aluminium, qui coulent puis fondent, et un bloc d'acier, qui reste.
        Kind::Melting => {
            let block = |at, form, size: DVec3, name: &str, volume: f64| {
                decor(at, form, size, [0.75, 0.77, 0.80]).map(|s| Spawn {
                    material: material(name),
                    mass: material(name).density * volume,
                    ..s
                })
            };
            let side = DVec3::splat(0.3);
            for (x, y) in [(-0.7, -0.3), (0.0, 0.35)] {
                let at = DVec3::new(x, y, 0.95);
                spawns.push(block(at, Form::Block, side, "ALUMINIUM", 0.027)?);
            }
            let ball = std::f64::consts::PI / 6.0 * 0.32f64.powi(3);
            let at = DVec3::new(0.1, -0.4, 1.0);
            spawns.push(block(
                at,
                Form::Sphere,
                DVec3::splat(0.32),
                "ALUMINIUM",
                ball,
            )?);
            let at = DVec3::new(0.8, 0.0, 1.0);
            let mut steel = block(at, Form::Block, DVec3::splat(0.25), "ACIER", 0.015_625)?;
            steel.color = [0.12, 0.12, 0.14];
            spawns.push(steel);
        }
        Kind::Boiling => {
            spawns.push(cube(DVec3::new(-0.5, 0.2, 0.85), 0.35, BRICK)?);
            let at = DVec3::new(0.6, -0.2, 0.9);
            spawns.push(decor(at, Form::Sphere, DVec3::splat(0.35), GREEN)?);
            // Voir `QUENCHED`.
            for (y, name, color) in [
                (-0.5, "ACIER", [0.12, 0.12, 0.14]),
                (0.5, "CUIVRE", [0.72, 0.42, 0.26]),
            ] {
                let at = DVec3::new(0.1, y, 0.95);
                let size = DVec3::splat(0.16);
                let mut ball = decor(at, Form::Sphere, size, color)?;
                ball.material = material(name);
                ball.mass = ball.material.density * std::f64::consts::PI / 6.0 * size.x.powi(3);
                spawns.push(ball);
            }
        }
    }
    Ok(spawns)
}

/// Boules chaudes de la scène `ebullition`, à 800 et 160 °C. L'acier rougi s'entoure de
/// vapeur, qui l'isole ; le cuivre, moins chaud, fait bouillir l'eau bien plus fort. Chaleur
/// massique et conductivité : ordres de grandeur.
const QUENCHED: [Hot; 2] = [
    Hot {
        name: "ACIER",
        temperature: 1073.15,
        capacity: 600.0,
        conductivity: 35.0,
    },
    Hot {
        name: "CUIVRE",
        temperature: 433.15,
        capacity: 390.0,
        conductivity: 390.0,
    },
];

/// Boîte alignée sur les axes d'une forme placée.
fn bounds(shape: &dyn Shape, position: DVec3, orientation: DQuat) -> (DVec3, DVec3) {
    let reach = |axis: DVec3| {
        let local = orientation.inverse() * axis;
        shape
            .support(local)
            .map_or(0.0, |p| p.dot(local) + shape.rounding())
    };
    let high = DVec3::new(reach(DVec3::X), reach(DVec3::Y), reach(DVec3::Z));
    let low = DVec3::new(reach(-DVec3::X), reach(-DVec3::Y), reach(-DVec3::Z));
    (position - low, position + high)
}

/// Vert pour une liaison au repos, rouge près de céder ; le taux est étiré par
/// une racine pour rester lisible.
fn stress_color(utilization: f64) -> [f32; 3] {
    let heat = utilization.clamp(0.0, 1.0).sqrt() as f32;
    [heat, 1.0 - heat, 0.15]
}

/// Pièces éveillées à partir desquelles le mode éco allège la casse.
const CROWD: usize = 60;
/// Masse (kg) sous laquelle un morceau peut devenir un débris.
const LIGHT: f64 = 20.0;
/// Corps en mouvement à partir desquels les contacts rapides servent, et morceaux
/// cassés à partir desquels la scène est un tas de gravats.
const HEAP: usize = 25;
/// Rapport de masses au plus pour les contacts rapides hors d'un tas de gravats.
const EVEN: f64 = 30.0;
/// Morceaux qu'un objet peut donner en mode éco, dans une scène chargée.
const FRAGMENTS: u32 = 16;

impl Scene {
    pub fn new(kind: Kind) -> Result<Self, SimulationError> {
        // Le moteur démarre avec un corps : un témoin, aussitôt retiré.
        let witness = Particle::new(
            Position(DVec3::new(0.0, 0.0, 1.0)),
            Velocity(DVec3::ZERO),
            Mass(1.0),
        )?;
        let mut simulation = Simulation::new(witness, Vec::new(), Time(TIME_STEP))?;
        simulation.set_compute(compute());
        if kind == Kind::Soft {
            // Le solide suppose `r₁ = r₀ + h v₁` : voir `physics-coupling`.
            simulation = simulation.with_integrator(engine_core::Integrator::SemiImplicitEuler);
        }
        let id = simulation.bodies().next().expect("le témoin existe");
        simulation.remove_body(id);
        simulation.add_field(Box::new(UniformGravity::new(Acceleration(GRAVITY))?))?;
        let floor =
            Collider::new(Arc::new(Plane::new(DVec3::Z)?), RESTITUTION)?.with_friction(FRICTION)?;
        let ground = simulation.add_static(Position(DVec3::ZERO), floor)?;

        let mut scene = Self {
            simulation,
            structures: Structures::new(GRAVITY, RESTITUTION, FRICTION),
            objects: BTreeMap::new(),
            broken: None,
            noises: Vec::new(),
            heard: 0,
            fragments: BTreeMap::new(),
            next_fragment: 0,
            player: None,
            target: DVec3::ZERO,
            ground,
            eco: false,
            exact: false,
            rubble: 0,
            tape: None,
            kind,
            journal: Vec::new(),
            started: false,
            soft: (kind == Kind::Soft).then(|| Soft::block(false)),
            tank: match kind {
                Kind::Water => Some(Tank::new(Liquid::Water, false)),
                Kind::Lava => Some(Tank::new(Liquid::Lava, false)),
                Kind::Melting => Some(Tank::new(Liquid::Aluminium, false)),
                Kind::Boiling => Some(Tank::new(Liquid::Boiling, false)),
                _ => None,
            },
            air: (kind == Kind::Air).then(|| Air::new(false)),
            samples: (kind == Kind::States).then(Samples::new),
        };
        let walls = match kind {
            Kind::Water | Kind::Lava | Kind::Melting | Kind::Boiling => Tank::walls().to_vec(),
            Kind::Air => Air::walls().to_vec(),
            Kind::States => Samples::jars().to_vec(),
            _ => Vec::new(),
        };
        for (center, half) in walls {
            let glass = Collider::new(water::pane(half)?, RESTITUTION)?.with_friction(FRICTION)?;
            scene.simulation.add_static(Position(center), glass)?;
        }
        scene.set_precision(Precision::default());
        for spawn in contents(kind)? {
            scene.add(spawn, &[])?;
        }
        if kind == Kind::Boiling
            && let Some(tank) = &mut scene.tank
        {
            for (&id, object) in &scene.objects {
                let name = object.visual.material.map_or("", |m| m.name);
                let hot = QUENCHED.iter().find(|hot| hot.name == name);
                if let (Some(hot), Some(body)) = (hot, scene.structures.body(id)) {
                    tank.warm(body, *hot);
                }
            }
        }
        Ok(scene)
    }

    fn note(&mut self, op: Op) {
        if !self.started {
            self.journal.push(op);
        }
    }

    /// L'état de départ, à sauvegarder : la scène et ce qui y a été fait avant
    /// le premier pas.
    pub fn scenario(&self, precision: Precision) -> Scenario {
        Scenario {
            kind: self.kind,
            precision,
            ops: self.journal.clone(),
        }
    }

    /// Refait un scénario sur une scène neuve.
    pub fn from_scenario(scenario: &Scenario) -> Result<Self, SimulationError> {
        let mut scene = Self::new(scenario.kind)?;
        scene.set_precision(scenario.precision);
        for op in &scenario.ops {
            match *op {
                Op::Place {
                    brush,
                    position,
                    ref fixings,
                } => {
                    let mut pending = scene.pending(brush, brush.model()?, position);
                    pending.set_all(fixings.common);
                    for contact in &mut pending.contacts {
                        let support = scene.rank(contact.lead);
                        if let Some(&(_, fixing)) =
                            fixings.others.iter().find(|(other, _)| *other == support)
                        {
                            contact.set(fixing);
                        }
                    }
                    scene.confirm(pending)?;
                }
                Op::Remove(rank) => {
                    if let Some(id) = scene.objects.keys().copied().nth(rank) {
                        scene.remove_part(id)?;
                    }
                }
                Op::Drill {
                    ref brush,
                    rank,
                    position,
                    turn,
                } => {
                    if let Some(id) = scene.objects.keys().copied().nth(rank)
                        && let Some(tool) = brush.tool()
                    {
                        // Un refus a déjà eu lieu à la construction.
                        let _ = scene.bore(id, &tool, position, turn)?;
                    }
                }
                Op::Ball { position, velocity } => scene.ball(position, velocity)?,
            }
        }
        Ok(scene)
    }

    /// Change la température et la pression des échantillons, en crans ; sans effet dans
    /// les autres scènes.
    pub fn adjust(&mut self, warmer: i32, tighter: i32) {
        if let Some(samples) = &mut self.samples {
            samples.adjust(warmer, tighter);
        }
        if let Some(tank) = &mut self.tank {
            tank.heat(tighter);
        }
    }

    /// Change la précision du calcul, aussi en cours de simulation.
    ///
    /// Au niveau maximal, le bloc mou passe au maillage fin ; le changer le remet au repos
    /// (les pièces qu'il portait retombent dessus). L'eau du bassin et l'air font de même.
    pub fn set_precision(&mut self, precision: Precision) {
        let effort = precision.effort();
        let fine = precision.level() == Precision::LEVELS;
        if self.soft.as_ref().is_some_and(|soft| soft.fine != fine) {
            self.soft = Some(Soft::block(fine));
        }
        // L'eau repart de zéro avec l'autre grille.
        if let Some(tank) = self.tank.as_mut().filter(|tank| tank.fine != fine) {
            let (power, hot) = (tank.power_steps(), tank.hot().clone());
            *tank = Tank::new(tank.liquid(), fine);
            for (id, piece) in hot {
                tank.warm(id, piece);
            }
            tank.heat(power - tank.power_steps());
        }
        if self.air.as_ref().is_some_and(|air| air.fine != fine) {
            self.air = Some(Air::new(fine));
        }
        self.structures.set_detail(effort.detail);
        self.exact = fine;
        self.quicken();
        self.simulation
            .set_contact_effort(effort.iterations, effort.separations, effort.slop);
        if effort.sleeping {
            self.simulation.use_sleeping();
        } else {
            self.simulation.stop_sleeping();
        }
    }

    /// Mode éco d'Optimix : séparation économe des recouvrements
    /// ([`Simulation::use_economical_separation`]), chocs groupés bornés à
    /// [`ELASTIC_ECO`] passages et, quand la scène est chargée, casse en
    /// [`FRAGMENTS`] morceaux au plus par objet ([`Structures::set_fragments`]) et petits
    /// morceaux en débris ([`Simulation::set_debris`]). Un débris le reste si le mode est
    /// coupé ensuite.
    pub fn set_eco(&mut self, eco: bool) {
        self.eco = eco;
        if eco {
            self.simulation.use_economical_separation();
            self.simulation.set_elastic_effort(ELASTIC_ECO);
        } else {
            self.simulation.stop_economical_separation();
            self.simulation.stop_elastic_effort();
        }
    }

    fn add(
        &mut self,
        spawn: Spawn,
        contacts: &[(usize, Touch, Fixing)],
    ) -> Result<(), SimulationError> {
        let Model {
            mesh, scale, parts, ..
        } = spawn.model;
        let volume: f64 = parts.iter().map(|part| part.volume).sum();
        let placed = parts
            .iter()
            .map(|part| Placed {
                shape: part.shape.clone(),
                position: spawn.position + spawn.orientation * part.center,
                orientation: spawn.orientation,
                velocity: spawn.velocity,
                material: spawn.material,
                mass: spawn.mass * (part.volume / volume),
                vertices: part.vertices.clone(),
            })
            .collect();
        let ids = self
            .structures
            .add_whole(&mut self.simulation, placed, contacts)?;
        for (id, part) in ids.into_iter().zip(parts) {
            // Un contour sur mesure a son propre maillage, en mètres.
            let (mesh, scale) = match mesh {
                Mesh::Custom(_) => {
                    let triangles = convex_triangles(&part.vertices);
                    (self.keep_mesh(&triangles), DVec3::ONE)
                }
                _ => (mesh, scale),
            };
            self.objects.insert(
                id,
                Object {
                    visual: Visual {
                        mesh,
                        scale,
                        color: spawn.color,
                        opacity: spawn.material.opacity(),
                        material: Some(spawn.material),
                    },
                    shape: part.shape,
                    hitbox: Arc::new(part.hitbox),
                    volume: part.volume,
                    mass: spawn.mass * (part.volume / volume),
                    brush: spawn.brush,
                },
            );
        }
        Ok(())
    }

    fn placed(&self, id: PartId) -> Option<(DVec3, DQuat)> {
        self.structures.pose(&self.simulation, id)
    }

    /// Première pièce ou sol rencontré par le regard, à portée.
    pub fn aim(&self, eye: DVec3, direction: DVec3) -> Option<Aim> {
        let parts = self.objects.iter().filter_map(|(&id, object)| {
            let (position, orientation) = self.placed(id)?;
            Some((id, position, orientation, object.hitbox.as_ref()))
        });
        nearest(eye, direction, parts)
    }

    /// Premier temps de la pose : place la forme du pinceau contre la surface
    /// visée et liste les fixations possibles.
    pub fn prepare(
        &self,
        brush: &Brush,
        eye: DVec3,
        direction: DVec3,
    ) -> Result<Result<Pending, Refusal>, SimulationError> {
        let Some(aim) = self.aim(eye, direction) else {
            return Ok(Err(Refusal::NoTarget));
        };
        let model = brush.model()?;
        let position = brush.center(model.shape.as_ref(), aim.point, aim.normal);
        let orientation = brush.orientation();

        // Refuser un recouvrement, d'après les boîtes englobantes,
        // puis morceau par morceau : on peut poser dans un trou.
        let (low, high) = bounds(model.shape.as_ref(), position, orientation);
        let margin = DVec3::splat(5e-3);
        let inside = |object: &Object, other: DVec3, turn: DQuat| {
            let theirs = (object.shape.as_ref(), other, turn);
            model.parts.iter().any(|part| {
                let at = position + orientation * part.center;
                shape_gap((part.shape.as_ref(), at, orientation), theirs)
                    .is_some_and(|(distance, _)| distance < -2e-3)
            })
        };
        let overlaps = self.objects.iter().any(|(&id, object)| {
            // La surface visée est déjà évitée par la position choisie.
            Some(id) != aim.part
                && self.placed(id).is_some_and(|(other, turn)| {
                    let (min, max) = bounds(object.shape.as_ref(), other, turn);
                    (low + margin).cmplt(max).all()
                        && (min + margin).cmplt(high).all()
                        && inside(object, other, turn)
                })
        });
        let on_player = self
            .player
            .as_ref()
            .is_some_and(|player| player.overlaps(&self.simulation, low, high));
        if overlaps || on_player || low.z < -5e-3 {
            return Ok(Err(Refusal::Occupied));
        }
        Ok(Ok(self.pending(*brush, model, position)))
    }

    /// La pose à cet endroit, simplement posée sur tout ce qu'elle touche.
    fn pending(&self, brush: Brush, model: Model, position: DVec3) -> Pending {
        let turn = brush.orientation();
        let mut contacts: Vec<Contact> = Vec::new();
        let mut all = Vec::new();
        for (rank, part) in model.parts.iter().enumerate() {
            let at = position + turn * part.center;
            let found = self
                .structures
                .touching(&self.simulation, part.shape.as_ref(), at, turn);
            for touch in found {
                all.push(touch);
                // Tous les morceaux d'un même objet font un seul contact.
                let lead = match touch.support {
                    Support::Part(id) => Support::Part(self.structures.whole(id)[0]),
                    ground => ground,
                };
                if let Some(known) = contacts.iter_mut().find(|c| c.lead == lead) {
                    known.touches.push((rank, touch));
                    continue;
                }
                contacts.push(Contact {
                    touches: vec![(rank, touch)],
                    lead,
                    name: match lead {
                        Support::Ground => "SOL",
                        Support::Part(id) => self.structures.material(id).map_or("?", |m| m.name),
                    },
                    choices: self.structures.choices(brush.material, &[touch]),
                    fixing: Fixing::Resting,
                });
            }
        }
        let choices = self.structures.choices(brush.material, &all);
        Pending {
            brush,
            model,
            position,
            contacts,
            choices,
            common: Fixing::Resting,
            focus: None,
        }
    }

    /// Rang d'un appui dans l'ordre de pose ; `None` pour le sol.
    fn rank(&self, support: Support) -> Option<usize> {
        match support {
            Support::Ground => None,
            Support::Part(id) => self.objects.keys().position(|&other| other == id),
        }
    }

    /// Second temps : la pièce existe, fixée comme choisi. Sa masse suit le
    /// volume et la matière ; l'inventaire est illimité.
    pub fn confirm(&mut self, pending: Pending) -> Result<(), SimulationError> {
        let common = pending.common;
        let brush = pending.brush;
        let mass = brush.mass(pending.model.volume);
        // Seuls les contacts réglés à part sont notés un par un.
        let others = pending
            .contacts
            .iter()
            .filter(|contact| {
                contact.fixing != common
                    && (contact.fixing != Fixing::Resting || contact.choices.contains(&common))
            })
            .map(|contact| (self.rank(contact.lead), contact.fixing))
            .collect();
        self.note(Op::Place {
            brush,
            position: pending.position,
            fixings: Fixings { common, others },
        });
        let contacts: Vec<_> = pending
            .contacts
            .iter()
            .flat_map(|contact| {
                let touches = contact.touches.iter();
                touches.map(|&(part, touch)| (part, touch, contact.fixing))
            })
            .collect();
        self.add(
            Spawn {
                position: pending.position,
                orientation: brush.orientation(),
                velocity: DVec3::ZERO,
                mass,
                color: brush.material.color,
                material: brush.material,
                brush: Some(brush),
                model: pending.model,
            },
            &contacts,
        )
    }

    /// Retire la pièce visée ; sa matière revient à l'inventaire.
    pub fn remove(&mut self, eye: DVec3, direction: DVec3) -> Result<bool, SimulationError> {
        let Some(id) = self.aim(eye, direction).and_then(|aim| aim.part) else {
            return Ok(false);
        };
        if let Some(rank) = self.rank(Support::Part(id)) {
            self.note(Op::Remove(rank));
        }
        self.remove_part(id)
    }

    /// Retire un objet entier : tous les morceaux que sa matière relie.
    fn remove_part(&mut self, id: PartId) -> Result<bool, SimulationError> {
        let mut found = false;
        for part in self.structures.whole(id) {
            if let Some(object) = self.objects.remove(&part) {
                self.forget(object.visual.mesh);
            }
            found |= self.structures.remove(&mut self.simulation, part)?;
        }
        Ok(found)
    }

    /// Perce la pièce visée d'un trou de la forme du pinceau.
    pub fn drill(
        &mut self,
        brush: &Brush,
        eye: DVec3,
        direction: DVec3,
    ) -> Result<Result<(), Refusal>, SimulationError> {
        let Some(tool) = brush.tool() else {
            return Ok(Err(Refusal::RoundTool));
        };
        let Some(aim) = self.aim(eye, direction) else {
            return Ok(Err(Refusal::NoTarget));
        };
        let Some(id) = aim.part else {
            return Ok(Err(Refusal::NoTarget));
        };
        let turn = brush.drilling(aim.normal);
        let position = brush.sunk(&tool, turn, aim.point, aim.normal);
        let rank = self.rank(Support::Part(id));
        let done = self.bore(id, &tool, position, turn)?;
        if done.is_ok()
            && let Some(rank) = rank
        {
            self.note(Op::Drill {
                brush: *brush,
                rank,
                position,
                turn,
            });
        }
        Ok(done)
    }

    /// Enlève de l'objet dont fait partie `id` la matière contenue dans l'outil.
    fn bore(
        &mut self,
        id: PartId,
        tool: &[Vec<DVec3>],
        position: DVec3,
        turn: DQuat,
    ) -> Result<Result<(), Refusal>, SimulationError> {
        if !self.structures.carvable(id) {
            return Ok(Err(Refusal::RoundTarget));
        }
        let placed: Vec<Vec<DVec3>> = tool
            .iter()
            .map(|points| points.iter().map(|&p| position + turn * p).collect())
            .collect();
        match self.structures.carve(&mut self.simulation, id, &placed)? {
            Carved::Nothing => Ok(Err(Refusal::NoTarget)),
            Carved::TooMany => Ok(Err(Refusal::TooManyPieces)),
            Carved::Done(parts) => {
                for (part, fragments) in parts {
                    if let Some(whole) = self.objects.remove(&part) {
                        self.replace(whole, fragments)?;
                    }
                }
                Ok(Ok(()))
            }
        }
    }

    /// Réglages de la pièce visée, si elle a été construite.
    pub fn pick(&self, eye: DVec3, direction: DVec3) -> Option<Brush> {
        let id = self.aim(eye, direction)?.part?;
        self.objects.get(&id)?.brush
    }

    /// Lance une boule de 4 kg à 12 m/s depuis le point de vue.
    pub fn throw_ball(&mut self, eye: DVec3, direction: DVec3) -> Result<(), SimulationError> {
        let mut position = eye + direction * 0.6;
        // La boule ne naît pas dans le joueur, même en visant à ses pieds.
        if let Some(player) = &self.player {
            for further in 1..20 {
                if !player.near(&self.simulation, position, RADIUS.min(0.15)) {
                    break;
                }
                position = eye + direction * (0.6 + 0.1 * f64::from(further));
            }
        }
        let position = DVec3::new(position.x, position.y, position.z.max(0.16));
        let velocity = direction * 12.0;
        self.note(Op::Ball { position, velocity });
        self.ball(position, velocity)
    }

    pub fn ball(&mut self, position: DVec3, velocity: DVec3) -> Result<(), SimulationError> {
        let mut spawn = decor(
            position,
            Form::Sphere,
            DVec3::splat(0.3),
            [0.12, 0.12, 0.14],
        )?;
        spawn.velocity = velocity;
        // Un boulet de 20 kg (sphère creuse de 30 cm) : il renverse le mur de
        // cubes de pin de 32 kg, qu'une balle de 4 kg ne pousse que de 6 cm.
        spawn.mass = 20.0;
        spawn.material = material("ACIER");
        self.add(spawn, &[])
    }

    /// Volume actuellement construit dans cette famille, en m³.
    pub fn consumed(&self, family: Family) -> f64 {
        self.objects
            .values()
            .filter(|o| o.brush.is_some_and(|b| b.material.family == family))
            .map(|o| o.volume)
            .sum()
    }

    /// Donne un corps au joueur, ou le retire. Sans corps, la caméra traverse
    /// tout.
    pub fn set_player(&mut self, eye: Option<DVec3>) -> Result<(), SimulationError> {
        if let Some(player) = self.player.take() {
            player.remove(&mut self.simulation);
        }
        if let Some(eye) = eye {
            self.player = Some(Player::new(&mut self.simulation, eye)?);
            self.target = eye;
        }
        Ok(())
    }

    /// Où le joueur veut aller, pour les prochains pas.
    pub fn steer(&mut self, eye: DVec3) {
        self.target = eye;
    }

    /// Avance d'un pas, remplace les pièces fendues par leurs morceaux et
    /// retire les pièces parties trop loin.
    pub fn step(&mut self) -> Result<(), SimulationError> {
        self.started = true;
        if let Some(player) = &self.player {
            player.drive(&mut self.simulation, self.target, GRAVITY, TIME_STEP)?;
        }
        self.couple_soft();
        let motions = self.motions();
        let before = self.simulation.step();
        let coarse = (self.eco && self.crowded()).then_some(FRAGMENTS);
        self.structures.set_fragments(coarse);
        let report = match self.advance() {
            Ok(report) => report,
            Err(error) => {
                // La simulation n'a pas avancé : le solide ne doit pas l'avoir fait.
                if self.simulation.step() == before
                    && let Some(soft) = &mut self.soft
                {
                    soft.coupling.undo(&mut self.simulation);
                }
                return Err(error);
            }
        };
        self.listen(&motions);
        for broke in report.broken {
            let place = match broke.support {
                Support::Ground => " AU SOL",
                Support::Part(_) => "",
            };
            self.broken = Some(format!(
                "RUPTURE: {}{place} ({:.0} %)",
                broke.fixing.name(),
                100.0 * broke.utilization
            ));
        }
        for fracture in report.fractures {
            self.broken = Some(format!(
                "CASSE: {} ({:.0} %)",
                fracture.material.name,
                100.0 * fracture.utilization
            ));
            let pieces: Vec<PartId> = fracture.fragments.iter().map(|f| f.id).collect();
            self.shatter(fracture)?;
            self.lighten(&pieces)?;
            self.crack(&pieces);
        }
        let gone: Vec<PartId> = self
            .objects
            .keys()
            .copied()
            .filter(|&id| self.placed(id).is_some_and(|(p, _)| p.length() > FAR))
            .collect();
        for id in gone {
            if let Some(object) = self.objects.remove(&id) {
                self.forget(object.visual.mesh);
            }
            self.structures.remove(&mut self.simulation, id)?;
        }
        if let Some(tape) = &mut self.tape {
            tape.steps += 1;
            if tape.steps.is_multiple_of(u64::from(STEPS_PER_IMAGE)) {
                self.picture();
            }
        }
        Ok(())
    }

    /// Avance les pièces d'un pas, et l'eau ou l'air avec elles s'il y en a. Si le fluide
    /// échoue, il reste où il est et les pièces avancent sans lui.
    fn advance(&mut self) -> Result<physics_structures::Report, SimulationError> {
        if let Some(samples) = &mut self.samples {
            samples.step(TIME_STEP);
        }
        if self.tank.is_some() || self.air.is_some() {
            // Un assemblage soudé est un seul corps.
            let bodies: BTreeSet<BodyId> = self
                .objects
                .keys()
                .filter(|&&id| !self.structures.anchored(id))
                .filter_map(|&id| self.structures.body(id))
                .collect();
            let bodies = Vec::from_iter(bodies);
            let structures = &mut self.structures;
            let (name, result) = if let Some(tank) = &mut self.tank {
                let objects = &self.objects;
                // Un assemblage garde sa forme : seules les pièces isolées fondent.
                let melts = |body: BodyId| {
                    let mut parts = objects
                        .iter()
                        .filter(|(id, _)| structures.body(**id) == Some(body));
                    let (Some((_, object)), None) = (parts.next(), parts.next()) else {
                        return false;
                    };
                    let simple = object.shape.primitives().is_some_and(|p| p.len() == 1);
                    simple
                        && object
                            .visual
                            .material
                            .is_some_and(|m| m.name == "ALUMINIUM")
                };
                tank.follow(&self.simulation, &bodies, melts);
                let result = tank.step(&mut self.simulation, |s| structures.step(s));
                ("LIQUIDE", result)
            } else if let Some(air) = &mut self.air {
                air.follow(&self.simulation, &bodies);
                let result = air.step(&mut self.simulation, |s| structures.step(s));
                ("AIR", result)
            } else {
                unreachable!("l'un des deux existe")
            };
            match result {
                Ok(report) => {
                    self.melt()?;
                    return Ok(report);
                }
                Err(water::Failure::Simulation(error)) => return Err(error),
                Err(water::Failure::Liquid(error)) => {
                    self.broken = Some(format!("{name}: {error:?}"));
                }
            }
        }
        self.structures.step(&mut self.simulation)
    }

    /// Réduit les pièces qui fondent dans le bassin, et retire celles qui ont fondu.
    fn melt(&mut self) -> Result<(), SimulationError> {
        let Some(tank) = &mut self.tank else {
            return Ok(());
        };
        for (body, left) in tank.melted(&self.simulation) {
            let part =
                (self.objects.keys().copied()).find(|&id| self.structures.body(id) == Some(body));
            let Some(id) = part else { continue };
            if left == 0.0 {
                self.remove_part(id)?;
                continue;
            }
            let factor = left.cbrt();
            if !self.structures.shrink(&mut self.simulation, id, factor)? {
                continue;
            }
            if let Some(object) = self.objects.get_mut(&id)
                && let Some([(primitive, _, turn)]) = object.shape.primitives().as_deref()
            {
                let shape = primitive.scaled(factor).shape()?;
                object.shape = if *turn == DQuat::IDENTITY {
                    shape
                } else {
                    Arc::new(Oriented::new(shape, *turn)?)
                };
                object.hitbox = Arc::new(object.hitbox.scaled(factor));
                object.visual.scale *= factor;
                object.volume *= left;
                object.mass *= left;
            }
        }
        Ok(())
    }

    /// Avance le solide déformable d'un pas et transmet ses poussées aux pièces
    /// qu'il touche, avant que la simulation n'avance. Les pièces sont réinscrites
    /// à chaque pas : une casse ou un ajout change les corps. Seules comptent les
    /// pièces libres, seules ou soudées en assemblage, dont toutes les formes sont
    /// standard (le solide les voit en pavés, boules, capsules et cylindres).
    fn couple_soft(&mut self) {
        let Some(soft) = &mut self.soft else {
            return;
        };
        soft.coupling.clear_bodies();
        let mut seen = BTreeSet::new();
        for &id in self.objects.keys() {
            if self.structures.anchored(id) {
                continue;
            }
            let Some(body) = self.structures.body(id) else {
                continue;
            };
            // Un assemblage soudé est un seul corps : on ne l'inscrit qu'une fois.
            if !seen.insert(body) {
                continue;
            }
            let Some(particle) = self.simulation.body(body) else {
                continue;
            };
            // Seules les formes que le solide sait reconstruire (boule, capsule,
            // cylindre, pavé) : on lit celle du corps, pas celle du dessin.
            let simple = self
                .simulation
                .shape(body)
                .is_some_and(|shape| shape.primitives().is_some());
            if !simple || !soft.near(particle.position().0, 1.0) {
                continue;
            }
            soft.coupling.attach(body, GRAVITY * particle.mass().0);
        }
        if let Err(error) = soft.coupling.couple(&mut self.simulation) {
            self.broken = Some(format!("SOLIDE: {error:?}"));
        }
    }

    /// Enregistre désormais ce qui est calculé, à partir de l'état présent.
    /// Sans effet si l'enregistrement a déjà commencé.
    pub fn record(&mut self) {
        if self.tape.is_none() {
            self.tape = Some(Tape::default());
            self.picture();
        }
    }

    /// Les images calculées depuis la dernière remise.
    pub fn take_chunk(&mut self) -> Chunk {
        self.tape
            .as_mut()
            .map(|tape| std::mem::take(&mut tape.chunk))
            .unwrap_or_default()
    }

    fn picture(&mut self) {
        let Some(tape) = &mut self.tape else {
            return;
        };
        let mut image = Vec::with_capacity(self.objects.len());
        for (&id, object) in &self.objects {
            let Some((position, orientation)) = self.structures.pose(&self.simulation, id) else {
                continue;
            };
            image.push(Pose::new(id, position, orientation));
            if tape.known.insert(id) {
                tape.chunk.looks.push((id, object.visual));
            }
            if let Mesh::Fragment(number) = object.visual.mesh
                && tape.meshes.insert(number)
                && let Some(mesh) = self.fragments.get(&number)
            {
                tape.chunk.meshes.push((number, mesh.clone()));
            }
        }
        tape.chunk.images.push(image);
    }

    /// Remplace l'apparence d'une pièce fendue par celles de ses morceaux.
    fn shatter(&mut self, fracture: Fracture) -> Result<(), SimulationError> {
        let Some(whole) = self.objects.remove(&fracture.part) else {
            return Ok(());
        };
        self.replace(whole, fracture.fragments)
    }

    /// Contacts rapides quand beaucoup de corps bougent, sauf à la précision maximale
    /// ([`Simulation::use_fast_contacts`]). Tant que peu de choses sont cassées, un
    /// empilement de masses trop différentes garde le calcul ordinaire : il finirait par
    /// s'écrouler. Un tas de gravats n'a pas cette stabilité à perdre.
    fn quicken(&mut self) {
        if self.exact {
            self.simulation.stop_fast_contacts();
            return;
        }
        let ratio = if self.rubble < HEAP {
            EVEN
        } else {
            f64::INFINITY
        };
        self.simulation.use_fast_contacts(HEAP, ratio);
    }

    /// Beaucoup de pièces bougent.
    fn crowded(&self) -> bool {
        self.len() - self.simulation.sleeping_bodies().min(self.len()) >= CROWD
    }

    /// En mode éco, allège le calcul quand beaucoup de pièces bougent : les petits morceaux
    /// libres deviennent des débris ([`Simulation::set_debris`]).
    fn lighten(&mut self, pieces: &[PartId]) -> Result<(), SimulationError> {
        if !self.eco || !self.crowded() {
            return Ok(());
        }
        for &id in pieces {
            let light = self.objects.get(&id).is_some_and(|o| o.mass < LIGHT);
            if light
                && !self.structures.anchored(id)
                && let Some(body) = self.structures.body(id)
                && self
                    .simulation
                    .body(body)
                    .is_some_and(|p| p.mass().0 < LIGHT)
            {
                self.simulation.set_debris(body)?;
            }
        }
        Ok(())
    }

    /// Crée l'apparence des morceaux qui remplacent une pièce.
    fn replace(&mut self, whole: Object, fragments: Vec<Fragment>) -> Result<(), SimulationError> {
        self.forget(whole.visual.mesh);
        self.rubble += fragments.len();
        self.quicken();
        for fragment in fragments {
            let triangles = convex_triangles(&fragment.vertices);
            let mesh = self.keep_mesh(&triangles);
            self.objects.insert(
                fragment.id,
                Object {
                    visual: Visual {
                        mesh,
                        scale: DVec3::ONE,
                        color: whole.visual.color,
                        opacity: whole.visual.opacity,
                        material: whole.visual.material,
                    },
                    shape: Arc::new(ConvexHull::new(fragment.vertices)?),
                    hitbox: Arc::new(Hitbox::triangles(&triangles)),
                    volume: fragment.volume,
                    mass: whole.mass * (fragment.volume / whole.volume),
                    // Les éclats peuvent changer de matière.
                    brush: whole.brush.map(|brush| Brush {
                        material: self
                            .structures
                            .material(fragment.id)
                            .unwrap_or(brush.material),
                        ..brush
                    }),
                },
            );
        }
        Ok(())
    }

    /// Garde un maillage propre à une pièce, jusqu'à [`Self::forget`].
    fn keep_mesh(&mut self, triangles: &[[DVec3; 3]]) -> Mesh {
        let number = self.next_fragment;
        self.next_fragment += 1;
        self.fragments
            .insert(number, mesh::polyhedron(triangles).into());
        Mesh::Fragment(number)
    }

    fn forget(&mut self, mesh: Mesh) {
        if let Mesh::Fragment(number) = mesh {
            self.fragments.remove(&number);
        }
    }

    /// Dernière rupture, une seule fois.
    pub fn take_broken(&mut self) -> Option<String> {
        self.broken.take()
    }

    pub fn len(&self) -> usize {
        self.objects.len()
    }

    /// Copie de ce qui se voit, pour l'affichage.
    pub fn view(&self) -> View {
        let stresses = self.structures.stresses();
        let parts = self
            .objects
            .iter()
            .filter_map(|(&id, object)| {
                let (position, orientation) = self.placed(id)?;
                // Le pire des fixations et de la section la plus sollicitée.
                let worst = [
                    stresses.get(&id).copied(),
                    self.structures.section_stress(id),
                ]
                .into_iter()
                .flatten()
                .reduce(f64::max);
                let mut visual = object.visual;
                let heat = (self.tank.as_ref())
                    .and_then(|tank| tank.hot().get(&self.structures.body(id)?));
                if let Some(color) = heat.and_then(|hot| water::glow(hot.temperature)) {
                    (visual.color, visual.material) = (color, None);
                }
                Some(Seen {
                    id,
                    drawn: Drawn {
                        position,
                        orientation,
                        visual,
                    },
                    hitbox: object.hitbox.clone(),
                    stress: worst,
                })
            })
            .collect();
        let mut fragments = self.fragments.clone();
        let soft = self.soft.as_ref().map(|soft| {
            fragments.insert(SOFT_MESH, soft.skin());
            Drawn {
                position: DVec3::ZERO,
                orientation: DQuat::IDENTITY,
                visual: Visual {
                    mesh: Mesh::Fragment(SOFT_MESH),
                    scale: DVec3::ONE,
                    color: soft.color,
                    opacity: 1.0,
                    material: None,
                },
            }
        });
        let mut extras = Vec::from_iter(soft);
        let mut notes = Vec::new();
        if let Some(tank) = &self.tank {
            let (drawn, surface) = tank.drawn();
            fragments.extend(surface);
            extras.extend(drawn);
            notes = tank.lines();
        }
        if let Some(air) = &self.air {
            extras.extend(air.drawn());
        }
        if let Some(samples) = &self.samples {
            extras.extend(samples.drawn());
            notes = samples.lines();
        }
        View {
            parts,
            extras,
            fragments,
            consumed: Family::ALL
                .into_iter()
                .map(|family| (family, self.consumed(family)))
                .collect(),
            count: self.len(),
            asleep: self
                .objects
                .keys()
                .filter(|&&id| self.structures.asleep(&self.simulation, id))
                .count(),
            player: self.player.as_ref().and_then(|player| {
                Some((
                    player.eye(&self.simulation)?,
                    player.touching(&self.simulation, self.ground),
                ))
            }),
            warming: self.soft.as_ref().and_then(|soft| {
                let hottest = soft
                    .coupling
                    .temperatures()?
                    .iter()
                    .copied()
                    .fold(f64::MIN, f64::max);
                Some(hottest - AMBIENT)
            }),
            notes,
        }
    }
}

/// Premier obstacle rencontré par le regard, à portée : le sol ou une pièce.
fn nearest<'a>(
    eye: DVec3,
    direction: DVec3,
    parts: impl Iterator<Item = (PartId, DVec3, DQuat, &'a Hitbox)>,
) -> Option<Aim> {
    let mut best: Option<Aim> = None;
    let mut offer = |distance: f64, normal: DVec3, part: Option<PartId>| {
        if distance <= REACH && best.as_ref().is_none_or(|b| distance < b.distance) {
            best = Some(Aim {
                distance,
                point: eye + direction * distance,
                normal,
                part,
            });
        }
    };
    if direction.z < 0.0 && eye.z > 0.0 {
        offer(-eye.z / direction.z, DVec3::Z, None);
    }
    for (id, position, orientation, hitbox) in parts {
        // Le rayon est ramené dans le repère de la pièce.
        let back = orientation.inverse();
        if let Some((distance, normal)) = hitbox.hit(back * (eye - position), back * direction) {
            offer(distance, orientation * normal, Some(id));
        }
    }
    best
}

/// Pièce telle que l'affichage la voit.
struct Seen {
    id: PartId,
    drawn: Drawn,
    hitbox: Arc<Hitbox>,
    /// Taux de travail le plus élevé, si la pièce en a un.
    stress: Option<f64>,
}

/// Ce qui se voit de la scène à un instant. L'affichage la lit pendant que la
/// scène elle-même avance sur son fil.
pub struct View {
    parts: Vec<Seen>,
    /// Le solide déformable, l'eau et son bassin ; maillages dans `fragments`.
    extras: Vec<Drawn>,
    fragments: BTreeMap<u64, Arc<[Vertex]>>,
    consumed: Vec<(Family, f64)>,
    count: usize,
    asleep: usize,
    /// Yeux du corps du joueur, et s'il touche quelque chose.
    player: Option<(DVec3, bool)>,
    /// Échauffement maximal du bloc mou (K) au-dessus de l'ambiante.
    warming: Option<f64>,
    /// Lignes propres à la scène, pour l'affichage.
    notes: Vec<String>,
}

impl View {
    /// Lignes propres à la scène, pour l'affichage.
    pub fn notes(&self) -> &[String] {
        &self.notes
    }

    /// Échauffement maximal du solide déformable (K), s'il y en a un.
    pub fn warming(&self) -> Option<f64> {
        self.warming
    }

    /// Maillages des morceaux présents.
    pub fn fragments(&self) -> &BTreeMap<u64, Arc<[Vertex]>> {
        &self.fragments
    }

    pub fn consumed(&self, family: Family) -> f64 {
        self.consumed
            .iter()
            .find(|(f, _)| *f == family)
            .map_or(0.0, |&(_, volume)| volume)
    }

    pub fn len(&self) -> usize {
        self.count
    }

    /// Pièces endormies.
    pub fn asleep(&self) -> usize {
        self.asleep
    }

    /// Yeux du corps du joueur, et s'il touche quelque chose.
    pub fn player(&self) -> Option<(DVec3, bool)> {
        self.player
    }

    /// La forme du pinceau, là où elle serait posée.
    pub fn preview(&self, brush: &Brush, eye: DVec3, direction: DVec3) -> Option<Drawn> {
        let aim = self.aim(eye, direction)?;
        let model = brush.model().ok()?;
        Some(Drawn {
            position: brush.center(model.shape.as_ref(), aim.point, aim.normal),
            orientation: brush.orientation(),
            visual: Visual {
                mesh: model.mesh,
                scale: model.scale,
                color: brush.material.color,
                opacity: 1.0,
                material: Some(brush.material),
            },
        })
    }

    /// Le trou que ferait le pinceau dans la pièce visée, un peu sorti de la
    /// matière pour se voir.
    pub fn drill_preview(&self, brush: &Brush, eye: DVec3, direction: DVec3) -> Option<Drawn> {
        let aim = self.aim(eye, direction).filter(|aim| aim.part.is_some())?;
        let (model, tool) = (brush.model().ok()?, brush.tool()?);
        let turn = brush.drilling(aim.normal);
        Some(Drawn {
            position: brush.sunk(&tool, turn, aim.point, aim.normal) + aim.normal * 0.01,
            orientation: turn,
            visual: Visual {
                mesh: model.mesh,
                scale: model.scale,
                color: [0.9, 0.1, 0.05],
                opacity: 1.0,
                material: None,
            },
        })
    }

    fn aim(&self, eye: DVec3, direction: DVec3) -> Option<Aim> {
        let parts = self.parts.iter().map(|p| {
            (
                p.id,
                p.drawn.position,
                p.drawn.orientation,
                p.hitbox.as_ref(),
            )
        });
        nearest(eye, direction, parts)
    }

    /// Position et orientation calculées de chaque pièce.
    pub fn poses(&self) -> impl Iterator<Item = (PartId, DVec3, DQuat)> {
        self.parts
            .iter()
            .map(|part| (part.id, part.drawn.position, part.drawn.orientation))
    }

    /// Les pièces ; avec `stress`, les pièces liées sont colorées par leurs efforts.
    pub fn drawn(&self, stress: bool) -> impl Iterator<Item = Drawn> {
        self.drawn_at(stress, |_, position, orientation| (position, orientation))
    }

    /// Comme [`Self::drawn`], chaque pièce étant montrée où `place` le décide.
    pub fn drawn_at(
        &self,
        stress: bool,
        place: impl Fn(PartId, DVec3, DQuat) -> (DVec3, DQuat),
    ) -> impl Iterator<Item = Drawn> {
        self.parts
            .iter()
            .map(move |part| {
                let mut drawn = part.drawn;
                (drawn.position, drawn.orientation) =
                    place(part.id, drawn.position, drawn.orientation);
                if stress && let Some(value) = part.stress {
                    drawn.visual.color = stress_color(value);
                    drawn.visual.opacity = 1.0;
                    drawn.visual.material = None;
                }
                drawn
            })
            .chain(self.extras.iter().copied())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::build::Mode;
    use crate::outline::Outline;

    fn run(scene: &mut Scene, steps: u32) {
        for _ in 0..steps {
            scene.step().unwrap();
        }
    }

    #[test]
    fn the_air_rises_carries_the_balloon_and_pushes_the_ball() {
        let mut scene = Scene::new(Kind::Air).unwrap();
        let ids: Vec<PartId> = scene.objects.keys().copied().collect();
        let at = |scene: &Scene, k: usize| scene.placed(ids[k]).unwrap().0;
        let start = [0, 1, 2].map(|k| at(&scene, k));
        run(&mut scene, 480);
        assert_eq!(scene.take_broken(), None);
        let [balloon, ball, cube] = [0, 1, 2].map(|k| at(&scene, k) - start[k]);
        let air = scene.air.as_ref().unwrap();
        let hottest = (air.flow().temperature().unwrap().iter()).fold(0.0, |m: f64, t| m.max(*t));
        println!(
            "ballon {balloon:.2}, balle {ball:.2}, cube {cube:.4}, air à {hottest:.0} K, grain à {:.2} m",
            air.highest_grain()
        );
        assert_eq!(air.flow().bodies().len(), 3);
        assert!(balloon.z > 0.3 && ball.x > 0.1 && cube.length() < 0.01);
        assert!(air.highest_grain() > 0.8 && hottest > 300.0);
    }

    #[test]
    #[ignore = "mesure de performance, à lancer en --release"]
    fn probe_air_cost() {
        for fine in [false, true] {
            let mut scene = Scene::new(Kind::Air).unwrap();
            scene.air = Some(Air::new(fine));
            let start = std::time::Instant::now();
            run(&mut scene, 360);
            println!("fin {fine} : 3 s en {:.2} s", start.elapsed().as_secs_f64());
        }
    }

    #[test]
    fn things_float_or_sink_in_the_tank() {
        let mut scene = Scene::new(Kind::Water).unwrap();
        let volume = scene.tank.as_ref().unwrap().volume();
        // 4 s : la vague est passée, les pièces de pin flottent encore.
        run(&mut scene, 480);
        assert_eq!(scene.take_broken(), None);
        let tank = scene.tank.as_ref().unwrap();
        assert_eq!(tank.count(), 4);
        assert!((tank.volume() / volume - 1.0).abs() < 1e-2);
        for (id, object) in &scene.objects {
            let (position, _) = scene.placed(*id).unwrap();
            assert!(
                position.x.abs() < 1.2 && position.y.abs() < 0.8,
                "{position}"
            );
            if object.mass / object.volume > 998.2 {
                assert!((position.z - 0.15).abs() < 0.02, "coule : {position}");
            } else {
                assert!(position.z > 0.4, "flotte : {position}");
            }
        }
        // Une pièce retirée sort aussi du liquide.
        let id = *scene.objects.keys().next().unwrap();
        scene.remove_part(id).unwrap();
        run(&mut scene, 1);
        assert_eq!(scene.tank.as_ref().unwrap().count(), 3);
    }

    #[test]
    fn lava_carries_wood_and_calms_down_sooner_than_water() {
        let fastest = |kind| {
            let mut scene = Scene::new(kind).unwrap();
            run(&mut scene, 300);
            assert_eq!(scene.take_broken(), None);
            let highest = scene
                .objects
                .keys()
                .map(|&id| scene.placed(id).unwrap().0.z);
            assert!(highest.fold(0.0, f64::max) > 0.45, "le bois flotte");
            scene.tank.as_ref().unwrap().fastest()
        };
        let (water, lava) = (fastest(Kind::Water), fastest(Kind::Lava));
        println!("vitesse après 2,5 s : eau {water}, lave {lava} m/s");
        assert!(lava < 0.5 * water);
    }

    /// Profondeur où une boule d'acier est descendue sous la surface de la lave de `age`
    /// secondes, 2 s après y avoir été posée, et part de lave figée.
    fn sinking(age: usize) -> [f64; 2] {
        let mut scene = Scene::new(Kind::Lava).unwrap();
        let volume = scene.tank.as_ref().unwrap().volume();
        let mut before = 0.0;
        for _ in 0..age {
            run(&mut scene, 120);
            let [low, high, solid] = scene.tank.as_ref().unwrap().cooling().unwrap();
            // Le bilan de chaleur se corrige près des corps : 1,5 K de trop, observé.
            assert!(solid >= before && low > 292.0 && high < 1413.15 + 3.0);
            before = solid;
        }
        let at = DVec3::new(-0.7, 0.3, 0.8);
        let mut ball = decor(at, Form::Sphere, DVec3::splat(0.25), SAND).unwrap();
        ball.mass = 64.0;
        scene.add(ball, &[]).unwrap();
        let id = *scene.objects.keys().next_back().unwrap();
        run(&mut scene, 240);
        assert_eq!(scene.take_broken(), None);
        let drift = scene.tank.as_ref().unwrap().volume() / volume - 1.0;
        let z = scene.placed(id).unwrap().0.z;
        println!("lave de {age} s : figée à {before:.3}, boule à {z:.3} m, volume {drift:e}");
        assert!(drift.abs() < 1e-3);
        [z, before]
    }

    #[test]
    #[ignore = "long : 25 s de lave"]
    fn hardened_lava_slows_a_ball_of_steel() {
        let ([fresh, _], [old, solid]) = (sinking(3), sinking(18));
        assert!(solid > 0.2 && old > fresh + 0.1, "{fresh}, {old}, {solid}");
    }

    #[test]
    fn aluminium_blocks_melt_and_feed_the_pool() {
        let mut scene = Scene::new(Kind::Melting).unwrap();
        let liquid = |scene: &Scene| {
            let tank = scene.tank.as_ref().unwrap();
            tank.volume() * 2377.0
        };
        let solid = |scene: &Scene| scene.objects.values().map(|o| o.mass).sum::<f64>();
        let (pool, blocks) = (liquid(&scene), solid(&scene));
        assert_eq!(scene.objects.len(), 4);
        let steel = 7800.0 * 0.015_625;
        // Fonte presque entière : la matière passe des pièces au bain.
        for _ in 0..60 {
            run(&mut scene, 60);
            assert_eq!(scene.take_broken(), None);
            if scene.objects.len() == 1 {
                break;
            }
        }
        let (gained, lost) = (liquid(&scene) - pool, blocks - solid(&scene));
        let time = scene.simulation.time().0;
        println!("{time:.1} s : {lost:.1} kg fondus, {gained:.1} kg dans le bain");
        assert!(lost > 0.3 * (blocks - steel), "{lost}");
        // Une forme n'est refaite que tous les 2 %.
        assert!((gained - lost).abs() < 0.03 * blocks, "{gained}, {lost}");
        let body = |id: &PartId| {
            let body = scene.structures.body(*id).unwrap();
            scene.simulation.body(body).unwrap().mass().0
        };
        for (id, object) in &scene.objects {
            assert!((body(id) / object.mass - 1.0).abs() < 1e-9);
        }
    }

    #[test]
    fn the_heated_pool_boils_and_the_arrows_set_its_power() {
        let mut scene = Scene::new(Kind::Boiling).unwrap();
        run(&mut scene, 600);
        assert_eq!(scene.take_broken(), None);
        let notes = scene.view().notes;
        println!("{notes:?}");
        assert!(notes[1].contains("100 KW"), "{notes:?}");
        assert!(scene.tank.as_ref().unwrap().steam() > 0.0);
        // Trempe : l'acier rougi, isolé par sa vapeur, perd moins que le cuivre.
        let hot = scene.tank.as_ref().unwrap().hot().values();
        let lost = hot
            .zip(QUENCHED)
            .map(|(now, start)| start.temperature - now.temperature);
        let [red, dark] = <[f64; 2]>::try_from(Vec::from_iter(lost)).unwrap();
        println!("perdu : {red:.1} K et {dark:.1} K");
        assert!(red > 0.5 && dark > 1.5 * red);
        for _ in 0..30 {
            scene.adjust(0, 1);
        }
        assert!(scene.view().notes[1].contains("200 KW"));
        scene.set_precision(Precision::new(Precision::LEVELS));
        assert!(scene.view().notes[1].contains("200 KW"));
    }

    #[test]
    fn the_soft_block_is_meshed_finely_only_at_maximal_precision() {
        let tets = |scene: &Scene| {
            scene
                .soft
                .as_ref()
                .unwrap()
                .coupling
                .solid
                .mesh()
                .tets()
                .len()
        };
        let mut scene = Scene::new(Kind::Soft).unwrap();
        assert_eq!(tets(&scene), 96);
        scene.set_precision(Precision::new(Precision::LEVELS));
        assert_eq!(tets(&scene), 768);
        scene.set_precision(Precision::new(Precision::LEVELS));
        assert_eq!(tets(&scene), 768);
        scene.set_precision(Precision::default());
        assert_eq!(tets(&scene), 96);
    }

    #[test]
    #[ignore = "long : à lancer avec --release"]
    fn a_cube_dropped_on_the_soft_block_presses_it_and_comes_to_rest() {
        let mut scene = Scene::new(Kind::Soft).unwrap();
        let start = std::time::Instant::now();
        run(&mut scene, 480);
        eprintln!("{:?} par pas", start.elapsed() / 480);
        assert_eq!(scene.broken, None);
        let cubes: Vec<DVec3> = scene
            .view()
            .drawn(false)
            .filter(|b| b.visual.mesh == Mesh::Cube)
            .map(|b| b.position)
            .collect();
        // 30 kg sur 0,6 × 0,6 m de mousse de 15 kPa : `σ L / E = 0,016 m`.
        let cube = cubes[0];
        assert!((0.57..0.6).contains(&cube.z), "{cube}");
        assert!(cube.x.abs() <= 0.05 && cube.y.abs() <= 0.05, "{cube}");
        let soft = scene.soft.as_ref().unwrap();
        let pressed = soft
            .coupling
            .state
            .positions
            .iter()
            .zip(soft.coupling.solid.mesh().rest())
            .filter(|(_, rest)| rest.z > 0.29 && rest.x.abs() < 0.1 && rest.y.abs() < 0.1)
            .map(|(p, _)| p.z)
            .fold(f64::MAX, f64::min);
        assert!((0.275..0.29).contains(&pressed), "{pressed}");
        // L'amortissement du bloc et le frottement du cube l'échauffent, très peu.
        let warming = scene.view().warming().unwrap();
        eprintln!("ECHAUFFEMENT {warming:.3e} K");
        assert!((0.0..0.1).contains(&warming), "{warming} K");
    }

    #[test]
    fn every_scene_runs_and_nothing_goes_underground() {
        for kind in [Kind::Wall, Kind::Tower, Kind::Shapes, Kind::Site] {
            let mut scene = Scene::new(kind).unwrap();
            run(&mut scene, 120);
            for body in scene.view().drawn(false) {
                assert!(body.position.z > 0.1, "{} : {}", kind.name(), body.position);
            }
        }
    }

    #[test]
    fn a_thrown_ball_knocks_the_wall_down() {
        let mut scene = Scene::new(Kind::Wall).unwrap();
        let count = scene.len();
        let eye = DVec3::new(0.0, -3.0, 0.8);
        scene.throw_ball(eye, DVec3::Y).unwrap();
        assert_eq!(scene.len(), count + 1);
        run(&mut scene, 180);
        let moved = scene
            .view()
            .drawn(false)
            .filter(|body| body.visual.mesh == Mesh::Cube && body.position.y > 0.1)
            .count();
        assert!(moved >= 2, "{moved} cubes déplacés");
    }

    /// Regard plongeant sur le point `target`.
    fn look_at(target: DVec3) -> (DVec3, DVec3) {
        let eye = target + DVec3::new(0.0, -2.0, 2.0);
        (eye, (target - eye).normalize())
    }

    fn place(scene: &mut Scene, brush: &Brush, target: DVec3, fixing: Fixing) {
        let (eye, direction) = look_at(target);
        let mut pending = scene
            .prepare(brush, eye, direction)
            .unwrap()
            .unwrap_or_else(|refusal| panic!("{refusal:?}"));
        pending.prefer(fixing);
        assert_eq!(pending.fixing(), fixing, "{:?}", pending.choices);
        scene.confirm(pending).unwrap();
    }

    #[test]
    fn building_uses_matter_and_removing_gives_it_back() {
        let mut scene = Scene::new(Kind::Site).unwrap();
        let brush = Brush::default();
        let count = scene.len();
        place(
            &mut scene,
            &brush,
            DVec3::new(-1.0, 0.0, 0.0),
            Fixing::Resting,
        );
        assert_eq!(scene.len(), count + 1);
        assert!((scene.consumed(Family::Wood) - 0.064).abs() <= 1e-12);
        // Viser le dessus du bloc empile et propose la colle.
        place(
            &mut scene,
            &brush,
            DVec3::new(-1.0, 0.0, 0.401),
            Fixing::Glue,
        );
        run(&mut scene, 120);
        assert!((scene.consumed(Family::Wood) - 0.128).abs() <= 1e-12);

        let (eye, direction) = look_at(DVec3::new(-1.0, 0.0, 0.8));
        assert!(scene.pick(eye, direction).is_some());
        assert!(scene.remove(eye, direction).unwrap());
        assert!((scene.consumed(Family::Wood) - 0.064).abs() <= 1e-12);
    }

    #[test]
    fn nothing_slides_on_wide_thin_plates() {
        // Les coins du dessous d'une plaque ne comptent pas dans sa face du dessus.
        for (wide, thick) in [(1.0, 0.005), (2.0, 0.02), (20.0, 0.2), (100.0, 0.2)] {
            let mut scene = Scene::new(Kind::Site).unwrap();
            let x = -0.5 * wide - 2.0;
            let sizes = [DVec3::new(wide, wide, thick), DVec3::splat(0.4)];
            for (size, z) in sizes.into_iter().zip([0.0, thick + 1e-3]) {
                let brush = Brush {
                    size,
                    snap: false,
                    ..Brush::default()
                };
                let at = DVec3::new(x, 0.0, z);
                place(&mut scene, &brush, at, Fixing::Resting);
            }
            let top = *scene.objects.keys().next_back().unwrap();
            let start = scene.placed(top).unwrap().0;
            run(&mut scene, 240);
            let moved = scene.placed(top).unwrap().0 - start;
            assert!(moved.length() <= 3e-3, "{wide} x {thick} : {moved}");
        }
    }

    #[test]
    fn each_contact_can_have_its_own_fixing() {
        // Dalle de béton sur un plot de béton et un plot de pin.
        let mut scene = Scene::new(Kind::Site).unwrap();
        let named = |name, size| Brush {
            material: Material::named(name).unwrap(),
            size,
            snap: false,
            ..Brush::default()
        };
        let post = DVec3::splat(0.4);
        for (name, x) in [("BETON", -3.0), ("PIN", -2.2)] {
            let at = DVec3::new(x, 0.0, 0.0);
            place(&mut scene, &named(name, post), at, Fixing::Resting);
        }
        let slab = named("BETON", DVec3::new(2.0, 0.4, 0.1));
        let (eye, direction) = look_at(DVec3::new(-3.0, 0.0, 0.401));
        let prepare = |scene: &Scene| {
            let pending = scene.prepare(&slab, eye, direction).unwrap();
            pending.unwrap_or_else(|refusal| panic!("{refusal:?}"))
        };
        let fixings = |pending: &Pending| {
            let each = pending.contacts.iter().map(|c| (c.name, c.fixing));
            each.collect::<Vec<_>>()
        };
        let mut pending = prepare(&scene);
        assert!(pending.highlight().is_none());

        // Le ciment ne prend pas sur le bois, et cela se voit.
        pending.prefer(Fixing::Cement);
        assert_eq!(
            fixings(&pending),
            [("BETON", Fixing::Cement), ("PIN", Fixing::Resting)]
        );
        // Second contact seul : posé ou collé.
        pending.next_contact();
        pending.next_contact();
        assert!(pending.highlight().is_some());
        pending.turn(1);
        assert_eq!(
            fixings(&pending),
            [("BETON", Fixing::Cement), ("PIN", Fixing::Glue)]
        );
        // Après le dernier contact, la molette les règle de nouveau tous.
        pending.next_contact();
        assert!(pending.highlight().is_none());

        let before = scene.structures.joints();
        scene.confirm(pending).unwrap();
        assert_eq!(scene.structures.joints(), before + 2);

        // Le scénario relu refait les deux mêmes liaisons.
        let scenario = scene.scenario(Precision::default());
        let text = scenario.text();
        assert!(text.contains("SCELLEMENT AU CIMENT;"), "{text}");
        let copy = Scene::from_scenario(&Scenario::parse(&text).unwrap()).unwrap();
        assert_eq!(copy.structures.joints(), before + 2);
        assert_eq!(copy.scenario(Precision::default()).text(), text);

        // Sans réglage à part : une seule liaison, et l'ancien format.
        let slab_id = *scene.objects.keys().next_back().unwrap();
        scene.remove_part(slab_id).unwrap();
        let mut pending = prepare(&scene);
        pending.prefer(Fixing::Cement);
        scene.confirm(pending).unwrap();
        assert_eq!(scene.structures.joints(), before + 1);
        let text = scene.scenario(Precision::default()).text();
        assert!(text.contains("SCELLEMENT AU CIMENT\t"), "{text}");
    }

    #[test]
    fn a_huge_glued_roof_breaks_and_a_small_welded_one_holds() {
        // Poteau d'acier de 20 cm ancré, plafond posé près de son bord : il
        // déborde de 9 cm. 3,2 t de granite exigent 2,4 MPa d'une colle de 0,7.
        for (name, fixing, size, holds) in [
            ("ACIER", Fixing::Weld, DVec3::new(0.4, 0.4, 0.1), true),
            ("GRANITE", Fixing::Glue, DVec3::new(2.0, 2.0, 0.3), false),
        ] {
            let mut scene = Scene::new(Kind::Site).unwrap();
            let mut post = Brush::default();
            post.adjust(Mode::Family, 2);
            post.size = DVec3::new(0.2, 0.2, 1.0);
            place(
                &mut scene,
                &post,
                DVec3::new(-2.0, 0.0, 0.0),
                Fixing::Anchor,
            );
            run(&mut scene, 30);

            let roof = Brush {
                material: Material::named(name).unwrap(),
                size,
                snap: false,
                ..Brush::default()
            };
            place(&mut scene, &roof, DVec3::new(-1.91, 0.0, 1.001), fixing);
            run(&mut scene, 60);
            let broke = scene.take_broken();
            assert_eq!(broke.is_none(), holds, "{name} : {broke:?}");
            // Le relevé en un seul parcours vaut celui pièce par pièce.
            let all = scene.structures.stresses();
            assert!(!holds || !all.is_empty());
            for &id in scene.objects.keys() {
                assert_eq!(all.get(&id).copied(), scene.structures.stress(id));
            }
        }
    }

    #[test]
    fn a_dropped_stone_beam_shatters_into_drawable_pieces() {
        let mut scene = Scene::new(Kind::Site).unwrap();
        // Dalle de calcaire posée à cheval sur une cale, puis un boulet dessus.
        let mut stone = Brush {
            material: Material::named("CALCAIRE").unwrap(),
            size: DVec3::new(0.2, 0.4, 0.3),
            snap: false,
            ..Brush::default()
        };
        place(
            &mut scene,
            &stone,
            DVec3::new(-2.0, 0.0, 0.0),
            Fixing::Anchor,
        );
        stone.size = DVec3::new(2.0, 0.4, 0.1);
        place(
            &mut scene,
            &stone,
            DVec3::new(-2.0, 0.0, 0.301),
            Fixing::Resting,
        );
        run(&mut scene, 60);
        let heavy = Brush {
            size: DVec3::splat(0.4),
            material: Material::named("ACIER").unwrap(),
            snap: false,
            ..Brush::default()
        };
        place(
            &mut scene,
            &heavy,
            DVec3::new(-2.8, 0.0, 0.402),
            Fixing::Resting,
        );
        let before = scene.len();
        run(&mut scene, 120);
        assert!(scene.len() > before, "rien ne s'est fendu");
        assert!(scene.take_broken().unwrap().starts_with("CASSE: CALCAIRE"));
        let view = scene.view();
        assert!(!view.fragments().is_empty());
        for body in view.drawn(true) {
            if let Mesh::Fragment(number) = body.visual.mesh {
                assert!(view.fragments().contains_key(&number));
            }
        }
    }

    #[test]
    fn nothing_breaks_by_itself_in_any_scene() {
        for kind in [Kind::Wall, Kind::Tower, Kind::Shapes, Kind::Site] {
            let mut scene = Scene::new(kind).unwrap();
            run(&mut scene, 600);
            assert_eq!(scene.take_broken(), None, "{}", kind.name());
        }
        // Colonne de huit blocs de pierre de taille, posés.
        let mut scene = Scene::new(Kind::Site).unwrap();
        let block = Brush {
            material: Material::named("CALCAIRE").unwrap(),
            snap: false,
            ..Brush::default()
        };
        for level in 0..8 {
            let top = DVec3::new(-2.0, 0.0, 0.401 * f64::from(level));
            place(&mut scene, &block, top, Fixing::Resting);
            run(&mut scene, 60);
        }
        run(&mut scene, 600);
        assert_eq!(scene.take_broken(), None);
    }

    #[test]
    fn simply_posed_parts_out_of_balance_fall_to_the_ground() {
        // Régression : le bilan d'énergie figeait des corps en plein basculement.
        let mut scene = Scene::new(Kind::Site).unwrap();
        let pillar = Brush {
            size: DVec3::new(0.4, 0.4, 1.6),
            ..Brush::default()
        };
        place(
            &mut scene,
            &pillar,
            DVec3::new(-2.0, 0.0, 0.0),
            Fixing::Anchor,
        );
        run(&mut scene, 30);
        // Au ras du bord du dessus, puis contre une face verticale.
        let brush = Brush::default();
        place(
            &mut scene,
            &brush,
            DVec3::new(-1.81, 0.0, 1.601),
            Fixing::Resting,
        );
        let top = scene.objects.keys().copied().max().unwrap();
        // La grille pose le centre pile sur l'arête : il faut quelques secondes
        // pour que le basculement démarre.
        run(&mut scene, 720);
        let end = scene.placed(top).unwrap().0;
        assert!(
            end.z < 0.5,
            "resté en l'air : {end} {:?}",
            scene.take_broken()
        );

        let eye = DVec3::new(-2.0, -2.5, 1.2);
        let face = DVec3::new(-2.0, -0.2, 0.9);
        let mut pending = scene
            .prepare(&brush, eye, (face - eye).normalize())
            .unwrap()
            .unwrap_or_else(|refusal| panic!("{refusal:?}"));
        pending.prefer(Fixing::Resting);
        scene.confirm(pending).unwrap();
        let side = scene.objects.keys().copied().max().unwrap();
        run(&mut scene, 240);
        assert!(
            scene.placed(side).unwrap().0.z < 0.5,
            "resté contre la face"
        );
    }

    #[test]
    fn a_sleeping_slab_keeps_its_stress_and_can_still_break() {
        let mut scene = Scene::new(Kind::Site).unwrap();
        let mut stone = Brush {
            material: Material::named("CALCAIRE").unwrap(),
            size: DVec3::new(0.2, 0.4, 0.3),
            snap: false,
            ..Brush::default()
        };
        let wedge = DVec3::new(-2.0, 0.0, 0.0);
        place(&mut scene, &stone, wedge, Fixing::Anchor);
        stone.size = DVec3::new(2.0, 0.4, 0.1);
        let top = DVec3::new(-2.0, 0.0, 0.301);
        place(&mut scene, &stone, top, Fixing::Resting);
        let slab = scene.objects.keys().copied().max().unwrap();
        run(&mut scene, 480);
        // La dalle, penchée sur un bout, dort ; son effort reste connu.
        assert!(scene.view().asleep() > 0, "rien ne dort");
        assert!(scene.structures.asleep(&scene.simulation, slab));
        let stress = scene.structures.section_stress(slab);
        assert!(stress.is_some_and(|value| value > 0.0), "{stress:?}");
        run(&mut scene, 120);
        assert_eq!(scene.structures.section_stress(slab), stress);
        assert_eq!(scene.take_broken(), None);
        // Un bloc d'acier posé dessus la réveille et la fend.
        let heavy = Brush {
            size: DVec3::splat(0.4),
            material: Material::named("ACIER").unwrap(),
            snap: false,
            ..Brush::default()
        };
        let target = DVec3::new(-2.8, 0.0, 0.402);
        let (eye, direction) = look_at(target);
        let pending = scene.prepare(&heavy, eye, direction).unwrap();
        scene.confirm(pending.unwrap()).unwrap();
        // La dalle fendue, la cale peut céder ensuite : chaque rupture est lue
        // au pas où elle a lieu.
        let mut cracked = false;
        for _ in 0..240 {
            scene.step().unwrap();
            cracked |= scene.take_broken().is_some_and(|b| b.starts_with("CASSE"));
        }
        assert!(cracked);
    }

    /// Le joueur marche vers `+x` contre le bloc témoin ; distance parcourue par
    /// ce bloc et position finale des yeux.
    fn walk_into(material: &str) -> (f64, DVec3) {
        let mut scene = Scene::new(Kind::Site).unwrap();
        let brush = Brush {
            material: Material::named(material).unwrap(),
            snap: false,
            ..Brush::default()
        };
        place(
            &mut scene,
            &brush,
            DVec3::new(-2.0, 0.0, 0.0),
            Fixing::Resting,
        );
        let block = scene.objects.keys().copied().max().unwrap();
        run(&mut scene, 240);
        assert!(scene.structures.asleep(&scene.simulation, block));
        let start = scene.placed(block).unwrap().0;
        let eye = DVec3::new(start.x - 1.0, start.y, 1.45);
        scene.set_player(Some(eye)).unwrap();
        for step in 0..240 {
            // 1 m/s : la cible avance, le corps suit.
            scene.steer(eye + DVec3::X * (f64::from(step) / 120.0));
            scene.step().unwrap();
        }
        let moved = scene.placed(block).unwrap().0.x - start.x;
        (moved, scene.view().player().unwrap().0)
    }

    #[test]
    fn the_player_pushes_wood_but_not_a_block_of_steel() {
        // 32 kg de pin : frottement 160 N, sous les 600 N du joueur.
        let (moved, eye) = walk_into("PIN");
        assert!(moved > 0.5, "bois : {moved}");
        assert!((eye.z - 1.45).abs() < 0.05, "{eye}");
        // 499 kg d'acier : frottement 2,4 kN.
        let (moved, _) = walk_into("ACIER");
        assert!(moved.abs() < 0.02, "acier : {moved}");
    }

    #[test]
    fn a_placement_inside_the_player_is_refused() {
        let mut scene = Scene::new(Kind::Site).unwrap();
        scene.set_player(Some(DVec3::new(-2.0, 0.0, 1.45))).unwrap();
        let eye = DVec3::new(-2.0, -2.0, 2.0);
        let target = DVec3::new(-2.0, 0.0, 0.0);
        let found = scene.prepare(&Brush::default(), eye, (target - eye).normalize());
        assert_eq!(found.unwrap().err(), Some(Refusal::Occupied));
    }

    /// Mesure, pas un test : coût par pas quand des dalles se fendent.
    /// Une dalle au contour dessiné, en porte-à-faux sur un plot, se pose à plat
    /// puis se brise comme les autres : la matière est conservée.
    #[test]
    fn a_drawn_slab_is_placed_and_breaks_without_losing_matter() {
        let mut scene = Scene::new(Kind::Site).unwrap();
        let x = -7.0;
        let peg = Brush {
            material: Material::named("ACIER").unwrap(),
            snap: false,
            ..Brush::default()
        };
        let slab = Brush {
            form: Form::Custom,
            outline: Outline::new(&[(0, 0), (12, 0), (20, 6), (14, 12), (2, 10)]).unwrap(),
            material: Material::named("BETON").unwrap(),
            size: DVec3::new(8.0, 5.0, 0.15),
            ..peg
        };
        place(&mut scene, &peg, DVec3::new(x, 0.0, 0.0), Fixing::Anchor);
        place(
            &mut scene,
            &slab,
            DVec3::new(x, 0.0, 0.401),
            Fixing::Resting,
        );
        let before = scene.len();
        let volume = |scene: &Scene| scene.objects.values().map(|o| o.volume).sum::<f64>();
        let whole = volume(&scene);
        assert!(
            scene
                .objects
                .values()
                .any(|o| matches!(o.visual.mesh, Mesh::Fragment(_)))
        );
        for _ in 0..360 {
            scene.step().unwrap();
        }
        assert!(scene.len() > before, "{} objets", scene.len());
        assert!((volume(&scene) - whole).abs() <= 1e-9 * whole);
        // Chaque maillage gardé est celui d'une pièce présente.
        let drawn = scene.objects.values().filter_map(|o| match o.visual.mesh {
            Mesh::Fragment(number) => Some(number),
            _ => None,
        });
        let drawn: std::collections::BTreeSet<u64> = drawn.collect();
        assert!(drawn.iter().eq(scene.fragments.keys()));
        assert_eq!(scene.view().asleep(), scene.len());
    }

    /// Un L debout dans un mur percé : posé, fixé, percé, retiré d'un seul geste,
    /// et le scénario refait tout au bit près.
    #[test]
    fn hollow_and_pierced_objects_behave_as_one_and_are_saved() {
        let mut scene = Scene::new(Kind::Site).unwrap();
        let start = scene.len();
        let wall = Brush {
            material: Material::named("BETON").unwrap(),
            size: DVec3::new(2.0, 0.2, 2.0),
            snap: false,
            ..Brush::default()
        };
        place(
            &mut scene,
            &wall,
            DVec3::new(-3.0, 0.0, 0.0),
            Fixing::Anchor,
        );
        // Un trou rond traversant à mi-hauteur.
        let eye = DVec3::new(-3.0, -3.0, 1.0);
        let round = Brush {
            form: Form::Cylinder,
            size: DVec3::new(0.5, 0.5, 0.5),
            ..wall
        };
        assert_eq!(scene.drill(&round, eye, DVec3::Y).unwrap(), Ok(()));
        // On voit à travers.
        assert!(
            scene
                .aim(eye, DVec3::Y)
                .is_none_or(|aim| aim.part.is_none())
        );
        let volume = scene.consumed(Family::Stone);
        let hole = 8.0 * 0.25 * 0.25 * (std::f64::consts::PI / 8.0).tan() * 0.2;
        assert!((volume - (0.8 - hole)).abs() <= 1e-9, "{volume}");
        // Une tige du même diamètre, à un millimètre près, passe dedans.
        let rod = Brush {
            form: Form::Cylinder,
            size: DVec3::new(0.48, 0.48, 0.1),
            angles: DVec3::new(std::f64::consts::FRAC_PI_2, 0.0, 0.0),
            ..wall
        };
        let model = rod.model().unwrap();
        let at = DVec3::new(-3.0, 0.0, 1.0);
        let touches = scene.pending(rod, model, at).contacts;
        assert!(touches.len() <= 1, "le mur percé est un seul contact");

        // Un L posé à plat devant le mur, puis percé.
        let l = [(0, 0), (6, 0), (6, 2), (2, 2), (2, 8), (0, 8)];
        let corner = Brush {
            form: Form::Custom,
            outline: Outline::new(&l).unwrap(),
            size: DVec3::new(0.6, 0.8, 0.1),
            material: Material::named("PIN").unwrap(),
            ..wall
        };
        place(
            &mut scene,
            &corner,
            DVec3::new(-5.5, 0.0, 0.0),
            Fixing::Resting,
        );
        let id = *scene.objects.keys().last().unwrap();
        assert_eq!(scene.structures.whole(id).len(), 2);
        let square = Brush {
            size: DVec3::splat(0.05),
            ..wall
        };
        let above = scene.placed(id).unwrap().0 + DVec3::Z;
        assert_eq!(scene.drill(&square, above, -DVec3::Z).unwrap(), Ok(()));
        let ball = Brush {
            form: Form::Sphere,
            ..wall
        };
        let refused = scene.drill(&ball, above, -DVec3::Z).unwrap();
        assert_eq!(refused, Err(Refusal::RoundTool));

        let saved = scene.scenario(Precision::default());
        let read = Scenario::parse(&saved.text()).unwrap();
        assert_eq!(read.text(), saved.text());
        let mut copy = Scene::from_scenario(&read).unwrap();
        run(&mut scene, 240);
        run(&mut copy, 240);
        let poses = |scene: &Scene| -> Vec<_> {
            let ids = scene.objects.keys();
            ids.map(|&id| (id, scene.placed(id).unwrap())).collect()
        };
        assert_eq!(poses(&copy), poses(&scene));
        // Rien n'a cédé et tout dort, sauf le mur, qui est fixe.
        assert!(scene.take_broken().is_none());
        let fixed = scene.objects.keys();
        let fixed = fixed.filter(|&&id| scene.structures.anchored(id)).count();
        assert_eq!(scene.view().asleep() + fixed, scene.len());

        // Un clic retire l'objet entier.
        let eye = DVec3::new(-3.9, -3.0, 0.3);
        assert!(scene.remove(eye, DVec3::Y).unwrap());
        assert_eq!(scene.consumed(Family::Stone), 0.0);
        let id = *scene.objects.keys().last().unwrap();
        let above = scene.placed(id).unwrap().0 + DVec3::Z;
        assert!(scene.remove(above, -DVec3::Z).unwrap());
        assert_eq!(scene.len(), start);
    }

    /// Les morceaux d'une très grande pièce s'endorment une fois tombés : avant,
    /// un recouvrement toléré était repris à chaque pas comme un choc et les
    /// tenait éveillés pour toujours.
    #[test]
    fn the_pieces_of_a_broken_long_beam_fall_asleep() {
        let mut scene = Scene::new(Kind::Site).unwrap();
        let x = -52.0;
        let brush = |size, name| Brush {
            material: Material::named(name).unwrap(),
            size,
            snap: false,
            ..Brush::default()
        };
        place(
            &mut scene,
            &brush(DVec3::splat(0.4), "ACIER"),
            DVec3::new(x, 0.0, 0.0),
            Fixing::Anchor,
        );
        place(
            &mut scene,
            &brush(DVec3::new(100.0, 0.4, 0.4), "BETON"),
            DVec3::new(x, 0.0, 0.401),
            Fixing::Resting,
        );
        let before = scene.len();
        for _ in 0..360 {
            scene.step().unwrap();
        }
        assert!(scene.len() > before + 5, "{} objets", scene.len());
        assert_eq!(scene.view().asleep(), scene.len());
    }

    /// `cargo test --release -p sandbox breaking_cost -- --ignored --nocapture`
    #[test]
    #[ignore = "mesure de performance"]
    fn breaking_cost() {
        let mut scene = Scene::new(Kind::Site).unwrap();
        let rows = [-0.8, 0.0, 0.8];
        let stone = |size| Brush {
            material: Material::named("CALCAIRE").unwrap(),
            size,
            snap: false,
            ..Brush::default()
        };
        // Trois dalles à cheval sur des cales, puis un bloc d'acier sur chacune.
        for y in rows {
            let wedge = stone(DVec3::new(0.2, 0.4, 0.3));
            place(&mut scene, &wedge, DVec3::new(-2.0, y, 0.0), Fixing::Anchor);
            let slab = stone(DVec3::new(2.0, 0.4, 0.1));
            let top = DVec3::new(-2.0, y, 0.301);
            place(&mut scene, &slab, top, Fixing::Resting);
        }
        run(&mut scene, 60);
        let heavy = Brush {
            size: DVec3::splat(0.4),
            material: Material::named("ACIER").unwrap(),
            snap: false,
            ..Brush::default()
        };
        for y in rows {
            let target = DVec3::new(-2.8, y, 0.402);
            place(&mut scene, &heavy, target, Fixing::Resting);
        }
        let mut times: Vec<f64> = (0..480)
            .map(|_| {
                let start = std::time::Instant::now();
                scene.step().unwrap();
                1e3 * start.elapsed().as_secs_f64()
            })
            .collect();
        // Empreinte de l'état final : deux versions au résultat identique au bit
        // près affichent la même.
        let mut hash = std::hash::DefaultHasher::new();
        for body in scene.view().drawn(false) {
            let (p, q) = (body.position, body.orientation);
            for value in [p.x, p.y, p.z, q.x, q.y, q.z, q.w] {
                std::hash::Hash::hash(&value.to_bits(), &mut hash);
            }
        }
        println!("empreinte {:016x}", std::hash::Hasher::finish(&hash));
        // Débris au repos : 4 s plus tard, puis le coût d'un pas.
        run(&mut scene, 480);
        let start = std::time::Instant::now();
        run(&mut scene, 240);
        println!(
            "ensuite : {} endormies sur {}, {:.2} ms par pas",
            scene.view().asleep(),
            scene.len(),
            1e3 * start.elapsed().as_secs_f64() / 240.0
        );
        let total: f64 = times.iter().sum();
        let budget = 1e3 * TIME_STEP;
        let late = times.iter().filter(|&&t| t > budget).count();
        times.sort_by(f64::total_cmp);
        println!(
            "{} pièces ; médiane {:.1} ms, p95 {:.1} ms, max {:.0} ms, total {:.0} ms, {late} pas sur 480 au-delà de {budget:.1} ms",
            scene.len(),
            times[240],
            times[456],
            times[479],
            total
        );
    }

    /// Mesure, pas un test : un bloc de béton de 80 cm lâché de 5 m sur une
    /// pyramide de béton, au cran 4. Il se fend en une trentaine de morceaux.
    /// `cargo test --release -p sandbox spike_cost -- --ignored --nocapture`
    #[test]
    #[ignore = "mesure de performance"]
    fn spike_cost() {
        for eco in [false, true] {
            println!("mode éco : {eco}");
            spike(eco);
        }
    }

    fn spike(eco: bool) {
        let mut scene = Scene::new(Kind::Site).unwrap();
        scene.set_precision(Precision::new(4));
        scene.set_eco(eco);
        let concrete = Material::named("BETON").unwrap();
        let spike = Brush {
            form: Form::Pyramid,
            sides: 4,
            size: DVec3::new(0.4, 0.4, 0.6),
            material: concrete,
            snap: false,
            ..Brush::default()
        };
        place(
            &mut scene,
            &spike,
            DVec3::new(-2.0, 0.0, 0.0),
            Fixing::Resting,
        );
        run(&mut scene, 60);
        let model = model(Form::Block, DVec3::splat(0.8), 6).unwrap();
        let block = Spawn {
            position: DVec3::new(-2.0, 0.0, 5.0),
            orientation: DQuat::IDENTITY,
            velocity: DVec3::ZERO,
            mass: concrete.density * model.volume,
            model,
            color: [0.62, 0.62, 0.60],
            material: concrete,
            brush: None,
        };
        scene.add(block, &[]).unwrap();
        let mut times: Vec<f64> = (0..480)
            .map(|_| {
                let start = std::time::Instant::now();
                scene.step().unwrap();
                1e3 * start.elapsed().as_secs_f64()
            })
            .collect();
        let mut hash = std::hash::DefaultHasher::new();
        for body in scene.view().drawn(false) {
            let (p, q) = (body.position, body.orientation);
            for value in [p.x, p.y, p.z, q.x, q.y, q.z, q.w] {
                std::hash::Hash::hash(&value.to_bits(), &mut hash);
            }
        }
        println!("empreinte {:016x}", std::hash::Hasher::finish(&hash));
        let total: f64 = times.iter().sum();
        let budget = 1e3 * TIME_STEP;
        let late = times.iter().filter(|&&t| t > budget).count();
        times.sort_by(f64::total_cmp);
        println!(
            "{} pièces ; médiane {:.2} ms, p95 {:.1} ms, max {:.0} ms, total {:.0} ms, {late} pas sur 480 au-delà de {budget:.1} ms",
            scene.len(),
            times[240],
            times[456],
            times[479],
            total
        );
    }

    /// Seul le mode éco allège, et seulement les petites pièces d'une scène chargée.
    #[test]
    fn only_the_eco_mode_turns_light_pieces_into_debris() {
        let debris = |eco: bool, count: usize| {
            let mut scene = Scene::new(Kind::Site).unwrap();
            scene.set_eco(eco);
            let before = scene.len();
            for i in 0..count {
                let at = DVec3::new(i as f64 * 0.5 - 20.0, 8.0, 2.0);
                let mut spawn = cube(at, 0.3, BRICK).unwrap();
                spawn.mass = if i % 2 == 0 { 5.0 } else { 50.0 };
                scene.add(spawn, &[]).unwrap();
            }
            let pieces: Vec<PartId> = scene.objects.keys().copied().skip(before).collect();
            scene.lighten(&pieces).unwrap();
            let light = |id: &&PartId| {
                let body = scene.structures.body(**id).unwrap();
                scene.simulation.is_debris(body)
            };
            let light: Vec<f64> = pieces
                .iter()
                .filter(light)
                .map(|id| scene.objects[id].mass)
                .collect();
            assert!(light.iter().all(|&mass| mass < LIGHT));
            light.len()
        };
        assert_eq!(debris(false, 80), 0);
        assert_eq!(debris(true, 20), 0);
        assert_eq!(debris(true, 80), 40);
    }

    #[test]
    fn a_tower_stands_at_every_precision() {
        for level in 1..=Precision::LEVELS {
            let mut scene = Scene::new(Kind::Tower).unwrap();
            scene.set_precision(Precision::new(level));
            run(&mut scene, 600);
            assert_eq!(scene.take_broken(), None, "niveau {level}");
            let mut heights: Vec<f64> = scene.view().drawn(false).map(|b| b.position.z).collect();
            heights.sort_by(f64::total_cmp);
            // Sept cubes de 40 cm : le plus haut reste à 2,6 m.
            let top = heights[heights.len() - 1];
            assert!((top - 2.6).abs() < 0.05, "niveau {level} : {top}");
        }
    }

    #[test]
    fn precision_can_change_while_parts_sleep() {
        let mut scene = Scene::new(Kind::Site).unwrap();
        run(&mut scene, 240);
        assert!(scene.view().asleep() > 0, "rien ne dort");
        scene.set_precision(Precision::new(Precision::LEVELS));
        assert_eq!(scene.view().asleep(), 0);
        run(&mut scene, 240);
        assert_eq!(scene.view().asleep(), 0);
        scene.set_precision(Precision::default());
        run(&mut scene, 240);
        assert!(scene.view().asleep() > 0);
    }

    /// Poutre de calcaire en porte-à-faux sur une cale, chargée au bout par de
    /// l'acier : la scène de casse des mesures.
    fn loaded_beam(precision: Precision) -> Scene {
        let mut scene = Scene::new(Kind::Site).unwrap();
        scene.set_precision(precision);
        let mut stone = Brush {
            material: Material::named("CALCAIRE").unwrap(),
            size: DVec3::new(0.2, 0.4, 0.3),
            snap: false,
            ..Brush::default()
        };
        place(
            &mut scene,
            &stone,
            DVec3::new(-2.0, 0.0, 0.0),
            Fixing::Anchor,
        );
        stone.size = DVec3::new(2.0, 0.4, 0.1);
        place(
            &mut scene,
            &stone,
            DVec3::new(-2.0, 0.0, 0.301),
            Fixing::Resting,
        );
        run(&mut scene, 60);
        let heavy = Brush {
            size: DVec3::splat(0.4),
            material: Material::named("ACIER").unwrap(),
            snap: false,
            ..Brush::default()
        };
        place(
            &mut scene,
            &heavy,
            DVec3::new(-2.8, 0.0, 0.402),
            Fixing::Resting,
        );
        scene
    }

    #[test]
    fn fine_breaking_refines_only_stressed_parts() {
        let fine = Precision::new(Precision::LEVELS);
        // Rien de sollicité : aucun plan fin.
        let mut quiet = Scene::new(Kind::Wall).unwrap();
        quiet.set_precision(fine);
        run(&mut quiet, 120);
        assert_eq!(quiet.take_broken(), None);
        assert_eq!(quiet.structures.refined(), 0);

        // L'affinage suit la contrainte : il se regarde pendant la mise en
        // charge, jusqu'à la première casse. Ensuite, les morceaux tombés au sol
        // ne sont plus sollicités et peuvent tous revenir au plan ordinaire.
        let mut scene = loaded_beam(fine);
        let (mut cracked, mut refined) = (false, 0);
        for _ in 0..120 {
            scene.step().unwrap();
            if !cracked {
                refined = refined.max(scene.structures.refined());
                assert!(scene.structures.refined() < scene.len());
            }
            cracked |= scene.take_broken().is_some_and(|b| b.starts_with("CASSE"));
        }
        assert!(cracked);
        assert!(refined > 0);
        // Les morceaux restent des solides d'au moins un cube de 2 cm.
        for object in scene.objects.values() {
            assert!(object.volume >= 8e-6 - 1e-12, "{}", object.volume);
        }
        for body in scene.view().drawn(false) {
            assert!(body.position.is_finite() && body.position.z > -0.01);
        }
        // Revenir à la casse ordinaire retire les plans fins.
        scene.set_precision(Precision::default());
        assert_eq!(scene.structures.refined(), 0);
        run(&mut scene, 60);
    }

    /// Mesure, pas un test : casse ordinaire contre casse précise.
    /// `cargo test --release -p sandbox fracture_cost -- --ignored --nocapture`
    #[test]
    #[ignore = "mesure de performance"]
    fn fracture_cost() {
        for level in [3, 4, 5] {
            let mut scene = loaded_beam(Precision::new(level));
            let start = std::time::Instant::now();
            let mut worst = 0.0_f64;
            for _ in 0..480 {
                let step = std::time::Instant::now();
                scene.step().unwrap();
                worst = worst.max(step.elapsed().as_secs_f64());
            }
            println!(
                "niveau {level} : {} pieces, {} affinees, total {:.0} ms, pire pas {:.0} ms",
                scene.len(),
                scene.structures.refined(),
                1e3 * start.elapsed().as_secs_f64(),
                1e3 * worst
            );
        }
    }

    /// Mesure, pas un test : coût et recouvrements selon la précision.
    /// `cargo test --release -p sandbox precision_cost -- --ignored --nocapture`
    #[test]
    #[ignore = "mesure de performance"]
    fn precision_cost() {
        for kind in [Kind::Tower, Kind::Shapes] {
            for level in 1..=Precision::LEVELS {
                let mut scene = Scene::new(kind).unwrap();
                scene.set_precision(Precision::new(level));
                let start = std::time::Instant::now();
                run(&mut scene, 480);
                let millis = 1e3 * start.elapsed().as_secs_f64() / 480.0;
                let lowest = scene
                    .view()
                    .drawn(false)
                    .map(|b| b.position.z)
                    .fold(f64::INFINITY, f64::min);
                let highest = scene
                    .view()
                    .drawn(false)
                    .map(|b| b.position.z)
                    .fold(0.0, f64::max);
                println!(
                    "{} niveau {level} : {millis:.2} ms par pas, hauteurs {lowest:.4} a {highest:.4} m",
                    kind.name()
                );
            }
        }
    }

    #[test]
    fn impossible_placements_are_refused() {
        let scene = Scene::new(Kind::Site).unwrap();
        let brush = Brush::default();
        // Vers le ciel : rien à portée.
        let sky = scene.prepare(&brush, DVec3::new(0.0, 0.0, 1.0), DVec3::Z);
        assert_eq!(sky.unwrap().err(), Some(Refusal::NoTarget));
        // Au sol, tout contre le bloc témoin.
        let (eye, direction) = look_at(DVec3::new(1.05, 0.0, 0.0));
        let near = scene.prepare(&brush, eye, direction).unwrap();
        assert_eq!(near.err(), Some(Refusal::Occupied));
    }

    #[test]
    fn every_form_can_be_placed_and_settles() {
        let mut scene = Scene::new(Kind::Site).unwrap();
        let mut brush = Brush::default();
        for i in 0..5 {
            let target = DVec3::new(f64::from(i) - 3.0, 1.0, 0.0);
            place(&mut scene, &brush, target, Fixing::Resting);
            brush.adjust(Mode::Form, 1);
        }
        run(&mut scene, 240);
        for body in scene.view().drawn(true) {
            assert!(body.position.z > 0.08, "{body:?}");
        }
    }

    #[test]
    fn the_number_of_parts_is_not_limited() {
        let mut scene = Scene::new(Kind::Tower).unwrap();
        let before = scene.len();
        for i in 0..300 {
            let eye = DVec3::new(f64::from(i), 5.0, 3.0);
            scene.throw_ball(eye, DVec3::X).unwrap();
        }
        assert_eq!(scene.len(), before + 300);
        let brush = Brush::default();
        place(
            &mut scene,
            &brush,
            DVec3::new(-2.0, 0.0, 0.0),
            Fixing::Resting,
        );
        assert_eq!(scene.view().drawn(false).count(), before + 301);
    }
}
