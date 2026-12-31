//! Contenu du bac à sable : la simulation, les pièces et la construction. Aucun
//! code de rendu ici, pour que la scène se teste sans fenêtre.

mod air;
mod alkali;
mod assemble;
mod attack;
mod beaker;
mod burst;
mod chamber;
mod chip;
mod circuit;
mod drive;
mod fire;
pub mod flood;
mod gravitation;
#[cfg(test)]
mod load;
mod machine;
mod magnet;
mod magnetism;
mod molecule;
mod noise;
mod nuclear;
mod pile;
mod plasma;
mod radiation;
mod relativity;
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
use crate::creations::{self, Created, Poured};
use crate::mesh::{self, Vertex};
use crate::objects;
use crate::player::{Player, RADIUS};
use crate::ray::Hitbox;
use crate::replay::{Chunk, Pose, STEPS_PER_IMAGE};
use crate::settings::Precision;
use crate::sound::Noise;
use crate::spectacle::Event;
use crate::storage::{Fixings, Op, Scenario};
use air::Air;
use alkali::Bath;
use assemble::Make;
pub use assemble::{MockUp, NOTCH, mock_up};
use attack::{Attack, Climate, Effect, Exposed};
use beaker::Beaker;
use burst::{Burst, Extent, Target};
use fire::{Fires, Near, Pool};
use flood::Flood;
use gravitation::Gravitation;
use machine::Machine;
use magnet::Neighbour;
pub use molecule::MoleculeEdit;
use molecule::Molecules;
use nuclear::{Criticality, Reactor};
use pile::Pile;
use plasma::{FusionBench, Instability, PlasmaBench};
use radiation::Radiation;
use relativity::Relativity;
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

/// Fond sombre derrière les dessins d'astres : des traits fins se perdent sur le ciel.
fn sky() -> Drawn {
    Drawn {
        position: DVec3::new(0.0, 0.3, 1.5),
        orientation: DQuat::IDENTITY,
        visual: Visual {
            mesh: Mesh::Cube,
            scale: DVec3::new(2.5, 0.02, 1.45),
            color: [0.06, 0.08, 0.16],
            opacity: 1.0,
            material: None,
        },
    }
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
    /// Bac d'essence en feu entre des blocs de bois.
    Fire,
    /// Bassin de pétrole brut, qui s'allume.
    Oil,
    /// Nuage d'essence qui explose entre un mur et une tour.
    Blast,
    /// Gaz qui suit un cycle entre deux thermostats.
    Machine,
    /// Deux métaux et leurs ions, reliés par une lampe ou un générateur.
    Cell,
    /// Lithium ou sodium sur l'eau.
    Alkali,
    /// Des métaux qui se corrodent, des années en quelques secondes.
    Rust,
    /// Des mélanges dans l'eau, et un métal qui brûle.
    Mixture,
    /// Puits étanche dont l'air chauffé soulève un piston.
    Piston,
    /// Le même puits, avec de l'eau au fond.
    Steam,
    /// Machine à vapeur dont toutes les liaisons sont des contacts.
    Engine,
    /// Engrenage, bielle-manivelle, came et levier, de contacts eux aussi.
    Mechanisms,
    /// Une batterie et des barres de métal qui se touchent.
    Circuit,
    /// Aimants, fer, et une barre poussée par son courant.
    Magnets,
    /// Une bobine qu'on coupe, et un aimant dans un tube de cuivre.
    Coil,
    /// Un disque de cuivre que son courant fait tourner devant un aimant.
    Wheel,
    /// Des DEL, une diode bloquée et une cellule au soleil.
    Diode,
    /// Un petit courant qui en commande un gros.
    Transistor,
    /// Une puce qui exécute un programme et commande des DEL.
    Chip,
    /// Des cellules en série, une DEL et un capteur qui la voit.
    Solar,
    /// Des astres qui s'attirent.
    Gravitation,
    /// Trou noir, lumière et vitesses proches de celle de la lumière.
    Relativity,
    /// Une source radioactive, des écrans et des détecteurs.
    Radioactivity,
    /// Un cœur à eau qu'on pilote avec ses barres.
    Reactor,
    /// La première pile de Chicago : uranium naturel et graphite.
    Chicago,
    /// Un plasma simulé particule par particule.
    Instability,
    /// Un tokamak.
    Fusion,
    /// Des atomes qu’on assemble en molécules, vus à leur échelle.
    Molecule,
    /// Des plasmas courants et leurs grandeurs.
    Plasma,
}

impl Kind {
    pub const ALL: [Self; 40] = [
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
        Self::Fire,
        Self::Oil,
        Self::Blast,
        Self::Machine,
        Self::Cell,
        Self::Alkali,
        Self::Rust,
        Self::Mixture,
        Self::Piston,
        Self::Steam,
        Self::Engine,
        Self::Mechanisms,
        Self::Circuit,
        Self::Magnets,
        Self::Coil,
        Self::Wheel,
        Self::Diode,
        Self::Transistor,
        Self::Chip,
        Self::Solar,
        Self::Gravitation,
        Self::Relativity,
        Self::Radioactivity,
        Self::Reactor,
        Self::Chicago,
        Self::Instability,
        Self::Fusion,
        Self::Plasma,
        Self::Molecule,
    ];

    pub fn name(self) -> &'static str {
        match self {
            Self::Piston => "piston",
            Self::Steam => "vapeur",
            Self::Engine => "moteur",
            Self::Mechanisms => "mecanismes",
            Self::Circuit => "circuit",
            Self::Magnets => "aimant",
            Self::Coil => "bobine",
            Self::Wheel => "roue",
            Self::Diode => "diode",
            Self::Transistor => "transistor",
            Self::Chip => "puce",
            Self::Solar => "solaire",
            Self::Gravitation => "gravitation",
            Self::Relativity => "relativite",
            Self::Radioactivity => "radioactivite",
            Self::Reactor => "reacteur",
            Self::Chicago => "chicago",
            Self::Instability => "instabilite",
            Self::Fusion => "fusion",
            Self::Plasma => "plasma",
            Self::Molecule => "molecule",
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
            Self::Fire => "feu",
            Self::Oil => "petrole",
            Self::Blast => "explosion",
            Self::Machine => "machine",
            Self::Cell => "pile",
            Self::Alkali => "sodium",
            Self::Rust => "rouille",
            Self::Mixture => "melange",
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
    /// De quoi la refaire ; `None` aussi pour un éclat.
    make: Option<Make>,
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
    /// Normale de la surface visée.
    normal: DVec3,
    contacts: Vec<Contact>,
    /// Fixations possibles avec au moins un appui.
    choices: Vec<Fixing>,
    /// Fixation commune.
    common: Fixing,
    /// Contact réglé seul ; `None` : tous à la fois.
    focus: Option<usize>,
    /// Trou où l'axe posé s'est centré : la pièce percée, qu'il touche sans s'y fixer, et
    /// la direction où il glisse.
    hole: Option<(Support, DVec3)>,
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
        let free = self.hole.map(|(lead, _)| lead);
        for contact in &mut self.contacts {
            // Un axe fixé à son trou ne tournerait plus.
            if Some(contact.lead) != free {
                contact.set(fixing);
            }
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

    /// Déplacement vu par le joueur (vers la droite, vers le haut ou le fond, en
    /// mètres), le long de la surface visée et des côtés de la pièce.
    fn slide(&self, forward: DVec3, right: f64, up: f64) -> DVec3 {
        if let Some((_, axis)) = self.hole {
            let along = |way: DVec3| {
                let share = axis.dot(way);
                if share.abs() > 0.3 {
                    share.signum()
                } else {
                    0.0
                }
            };
            let across = forward.cross(DVec3::Z).normalize_or_zero();
            let shift = right * along(across) + up * along(forward + DVec3::Z);
            return axis * shift;
        }
        let wall = self.normal.z.abs() < 0.7;
        let wanted = if wall { DVec3::Z } else { forward.with_z(0.0) };
        let turn = self.brush.orientation();
        let sides = [DVec3::X, DVec3::Y, DVec3::Z].map(|axis| {
            let side = (turn * axis).reject_from_normalized(self.normal);
            side * wanted.dot(side).signum()
        });
        // Une arête presque droite sur la surface n'y donne pas de direction.
        let ahead = (sides.into_iter().filter(|side| side.length() > 0.7))
            .map(DVec3::normalize)
            .max_by(|a, b| a.dot(wanted).total_cmp(&b.dot(wanted)))
            .unwrap_or(DVec3::ZERO);
        let across = ahead.cross(self.normal);
        let across = across * across.dot(forward.cross(DVec3::Z)).signum();
        across * right + ahead * up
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
        if self.hole.is_some() {
            lines.push("AXE CENTRE DANS LE TROU, LIBRE D Y TOURNER".into());
            if self.brush.material.friction().is_none() {
                lines.push("POUR MIEUX TOURNER: AXE EN PTFE OU EN BRONZE HUILE".into());
            }
        }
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
    /// Un objet se pose debout.
    Steep,
}

impl Refusal {
    pub fn message(self) -> &'static str {
        match self {
            Self::NoTarget => "RIEN A PORTEE",
            Self::Occupied => "EMPLACEMENT OCCUPE",
            Self::RoundTool => "UNE SPHERE NE PERCE PAS: CHANGER DE FORME",
            Self::RoundTarget => "ON NE PERCE PAS UNE SPHERE",
            Self::TooManyPieces => "TROP DE TROUS DANS CET OBJET",
            Self::Steep => "VISER LE SOL OU LE DESSUS D UNE PIECE",
        }
    }
}

pub struct Scene {
    simulation: Simulation,
    structures: Structures,
    objects: BTreeMap<PartId, Object>,
    /// Dernière rupture, pour l'affichage.
    broken: Option<String>,
    /// Ce qui a explosé, cassé ou commencé à tomber depuis la dernière remise.
    events: Vec<Event>,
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
    /// Les pièces chauffent tant de fois plus vite qu'en vrai.
    haste: f64,
    /// Précision maximale : aucun contact rapide.
    exact: bool,
    /// Un gaz est enfermé quelque part : une machine peut tourner.
    enclosed: bool,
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
    machine: Option<Machine>,
    gravitation: Option<Gravitation>,
    molecules: Option<Molecules>,
    relativity: Option<Relativity>,
    radiation: Radiation,
    criticality: Criticality,
    reactor: Option<Reactor>,
    instability: Option<Instability>,
    fusion: Option<FusionBench>,
    plasma: Option<PlasmaBench>,
    pile: Option<Pile>,
    bath: Option<Bath>,
    beaker: Option<Beaker>,
    /// Ce que l'eau et l'air font aux métaux.
    attack: Attack,
    /// Ce qui brûle ou chauffe, dès qu'il y en a.
    fire: Option<Fires>,
    /// L'eau versée hors des bassins, dès qu'il y en a, et le jet du joueur.
    flood: Option<Flood>,
    hose: Option<(DVec3, DVec3)>,
    /// Ce que verse la lance.
    liquid: Poured,
    /// L'air enfermé dans les constructions.
    chambers: chamber::Chambers,
    /// Le courant dans les métaux, dès qu'une batterie est posée.
    circuit: circuit::Circuit,
    /// Les aimants et ce qu'ils attirent.
    magnetic: magnetism::Magnetic,
    /// Les trous percés, les moteurs et la machine à vapeur.
    drives: drive::Drives,
    /// Les explosions en cours : la dernière souffle encore, les autres se dessinent.
    bursts: Vec<Burst>,
    /// Compte à rebours (s) du nuage de la scène `explosion`.
    fuse: Option<f64>,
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
        Kind::Piston
        | Kind::Steam
        | Kind::Engine
        | Kind::Mechanisms
        | Kind::Coil
        | Kind::Wheel
        | Kind::States
        | Kind::Machine
        | Kind::Gravitation
        | Kind::Relativity
        | Kind::Reactor
        | Kind::Chicago
        | Kind::Instability
        | Kind::Fusion
        | Kind::Plasma
        | Kind::Molecule
        | Kind::Cell
        | Kind::Mixture => {}
        Kind::Radioactivity => spawns = radiation::contents()?,
        // Des boîtes en carton (60 g) autour du bac, pour voir le souffle.
        Kind::Alkali => {
            let mut light = |x: f64, y: f64, z: f64| -> Result<(), SimulationError> {
                let mut spawn = cube(DVec3::new(x, y, z), 0.2, [0.72, 0.56, 0.36])?;
                spawn.mass = 0.06;
                spawns.push(spawn);
                Ok(())
            };
            for level in 0..3 {
                let z = 0.1 + 0.2 * f64::from(level);
                light(-0.3, -1.4, z)?;
                light(0.3, -1.4, z)?;
                light(0.85, -2.0, z)?;
            }
        }
        // Des blocs de quatre métaux, et une tôle de 4 mm posée sur deux cubes de pin.
        Kind::Rust => {
            let piece = |at, size: DVec3, name: &str| {
                let metal = material(name);
                decor(at, Form::Block, size, metal.color).map(|s| Spawn {
                    material: metal,
                    mass: metal.density * size.element_product(),
                    ..s
                })
            };
            for (k, name) in ["ACIER", "FONTE", "ZINC", "ACIER INOX"].iter().enumerate() {
                let at = DVec3::new(0.45 * (k as f64 - 1.5), -1.2, 0.15);
                spawns.push(piece(at, DVec3::splat(0.3), name)?);
            }
            for x in [-0.25, 0.25] {
                spawns.push(cube(DVec3::new(x, -2.0, 0.15), 0.3, SAND)?);
            }
            let sheet = DVec3::new(0.7, 0.3, 0.004);
            spawns.push(piece(DVec3::new(0.0, -2.0, 0.302), sheet, "ACIER")?);
        }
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
        Kind::Water | Kind::Lava | Kind::Oil => {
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
            heavy.mass = if kind == Kind::Lava { 110.0 } else { 30.0 };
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
        // Du bois de plus en plus loin du bac, un petit bûcher et une boule d'acier.
        Kind::Fire => {
            for (x, y, side) in [(0.75, 0.0, 0.3), (-1.0, 0.0, 0.3), (0.0, 1.3, 0.3)] {
                spawns.push(cube(DVec3::new(x, y, 0.5 * side), side, SAND)?);
            }
            for (x, z) in [(-0.2, 0.1), (0.2, 0.1), (0.0, 0.3)] {
                spawns.push(cube(DVec3::new(x, -0.8, z), 0.2, SAND)?);
            }
            let at = DVec3::new(0.65, 0.6, 0.15);
            let mut ball = decor(at, Form::Sphere, DVec3::splat(0.3), [0.12, 0.12, 0.14])?;
            ball.material = material("ACIER");
            ball.mass = 20.0;
            spawns.push(ball);
        }
        // Un mur d'un côté du nuage, une tour de l'autre.
        Kind::Blast => {
            for row in 0..3 {
                for column in 0..5 {
                    let at = DVec3::new(
                        1.2,
                        (f64::from(column) - 2.0) * 0.42,
                        0.2 + 0.4 * f64::from(row),
                    );
                    let color = if (row + column) % 2 == 0 { BRICK } else { SAND };
                    spawns.push(cube(at, 0.4, color)?);
                }
            }
            for level in 0..5 {
                let at = DVec3::new(-1.4, 0.0, 0.15 + 0.3 * f64::from(level));
                spawns.push(cube(at, 0.3, if level % 2 == 0 { BLUE } else { GREEN })?);
            }
        }
        Kind::Circuit => spawns.extend(circuit::pieces()?),
        Kind::Magnets => spawns.extend(magnetism::pieces()?),
        Kind::Diode => spawns.extend(circuit::junction_pieces()?),
        Kind::Transistor => spawns.extend(circuit::transistor_pieces()?),
        Kind::Chip => spawns.extend(circuit::chip_pieces()?),
        Kind::Solar => spawns.extend(circuit::solar_pieces()?),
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

/// Centre du nuage de la scène `explosion`, et temps avant qu'il s'enflamme (s).
const CLOUD: DVec3 = DVec3::new(0.0, 0.0, 0.7);
const FUSE: f64 = 2.0;

/// Rayon (m) du gaz d'une explosion de métal alcalin : une maille et demie, le plus petit que
/// le calcul du souffle suive. Son centre est à cette hauteur au-dessus du métal.
const POCKET: f64 = 1.5 * 0.125;
/// Boîte d'air de ce souffle, aux mailles assez fines pour des pièces d'une dizaine de
/// centimètres : 3 m de côté.
const FINE: Extent = Extent {
    cells: [24, 24, 13],
    side: 0.125,
};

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
/// Les mêmes limites quand un gaz est enfermé. Dans la machine à soupapes, 8 corps bougent et
/// l'arbre pèse 55 fois un poussoir ; au-delà de 60, un empilement s'écroulerait.
const MACHINE: (usize, f64) = (4, 60.0);
/// Morceaux qu'un objet peut donner en mode éco, dans une scène chargée.
const FRAGMENTS: u32 = 16;

impl Scene {
    pub fn new(kind: Kind) -> Result<Self, SimulationError> {
        Self::built(kind, true)
    }

    /// Un sol et rien d'autre : pour montrer ce qui se dessine hors de toute partie.
    pub(crate) fn bare() -> Result<Self, SimulationError> {
        Self::built(Kind::Site, false)
    }

    /// La scène `kind`, avec ou sans les pièces qu'elle contient au départ.
    fn built(kind: Kind, furnished: bool) -> Result<Self, SimulationError> {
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
            events: Vec::new(),
            noises: Vec::new(),
            heard: 0,
            fragments: BTreeMap::new(),
            next_fragment: 0,
            player: None,
            target: DVec3::ZERO,
            ground,
            eco: false,
            haste: fire::HASTE,
            exact: false,
            enclosed: false,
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
                Kind::Oil => Some(Tank::new(Liquid::Oil, false)),
                _ => None,
            },
            air: (kind == Kind::Air).then(|| Air::new(false)),
            samples: (kind == Kind::States).then(Samples::new),
            machine: (kind == Kind::Machine).then(Machine::new),
            gravitation: (kind == Kind::Gravitation).then(Gravitation::new),
            molecules: (kind == Kind::Molecule).then(Molecules::new),
            relativity: (kind == Kind::Relativity).then(Relativity::new),
            radiation: match kind {
                Kind::Radioactivity => Radiation::bench(),
                _ => Radiation::default(),
            },
            criticality: Criticality::default(),
            reactor: match kind {
                Kind::Reactor => Some(Reactor::water()),
                Kind::Chicago => Some(Reactor::graphite()),
                _ => None,
            },
            instability: (kind == Kind::Instability).then(Instability::new),
            fusion: (kind == Kind::Fusion).then(FusionBench::new),
            plasma: (kind == Kind::Plasma).then(PlasmaBench::new),
            pile: (kind == Kind::Cell).then(Pile::new),
            bath: (kind == Kind::Alkali).then(Bath::new),
            beaker: (kind == Kind::Mixture).then(Beaker::new),
            attack: Attack::new((kind == Kind::Rust).then(Climate::new)),
            fire: None,
            flood: None,
            hose: None,
            liquid: Poured::WATER,
            chambers: chamber::Chambers::default(),
            circuit: circuit::Circuit::default(),
            magnetic: magnetism::Magnetic::default(),
            drives: drive::Drives::default(),
            bursts: Vec::new(),
            fuse: (kind == Kind::Blast).then_some(FUSE),
        };
        scene.fire = match kind {
            Kind::Fire => Some(Fires::new(Some(Pool::gasoline()))),
            Kind::Oil => (scene.tank.as_ref())
                .map(|tank| Fires::new(Some(Pool::crude(tank.level(), tank.crude())))),
            _ => None,
        };
        for (center, half) in Self::walls(kind) {
            let glass = Collider::new(water::pane(half)?, RESTITUTION)?.with_friction(FRICTION)?;
            scene.simulation.add_static(Position(center), glass)?;
        }
        scene.set_precision(Precision::default());
        let contents = if furnished {
            contents(kind)?
        } else {
            Vec::new()
        };
        for spawn in contents {
            scene.add(spawn, &[])?;
        }
        // La source d’essai est la première pièce de sa scène.
        if let Some(&source) = scene.objects.keys().next() {
            scene.radiation.hold(source);
        }
        if let Some(water) = match kind {
            Kind::Piston => Some(0.0),
            Kind::Steam => Some(2e-3),
            _ => None,
        } {
            scene.furnish(&objects::piston(water), DVec3::ZERO)?;
        }
        match kind {
            Kind::Engine => drop(scene.furnish(&objects::engine(), DVec3::ZERO)?),
            Kind::Wheel => drop(scene.furnish(&objects::wheel().0, DVec3::ZERO)?),
            Kind::Coil => {
                scene.furnish(&objects::coil().0, DVec3::ZERO)?;
                scene.furnish(&objects::tube().0, DVec3::new(0.6, 0.0, 0.0))?;
            }
            Kind::Mechanisms => {
                for (gadget, x) in [
                    (objects::gears().0, -1.9),
                    (objects::lever().0, -0.5),
                    (objects::cam().0, 0.7),
                ] {
                    scene.furnish(&gadget, DVec3::X * x)?;
                }
            }
            _ => {}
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

    /// Obstacles fixes d'une scène : centres et demi-côtés.
    fn walls(kind: Kind) -> Vec<(DVec3, DVec3)> {
        match kind {
            Kind::Water | Kind::Lava | Kind::Melting | Kind::Boiling | Kind::Oil => {
                Tank::walls().to_vec()
            }
            Kind::Fire => vec![(DVec3::Z * fire::TRAY.z, fire::TRAY)],
            Kind::Air => Air::walls().to_vec(),
            Kind::States => Samples::jars().to_vec(),
            Kind::Machine => Machine::walls().to_vec(),
            Kind::Cell => Pile::walls().to_vec(),
            Kind::Alkali => Bath::walls().to_vec(),
            Kind::Mixture => Beaker::walls().to_vec(),
            _ => Vec::new(),
        }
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
                        let _ = scene.hollow(id, brush, &tool, position, turn)?;
                    }
                }
                Op::Ball { position, velocity } => scene.ball(position, velocity)?,
                Op::Torch(rank, spot) => {
                    if let Some(id) = scene.objects.keys().copied().nth(rank) {
                        scene.heat(id, spot);
                    }
                }
                Op::Burst(center) => scene.burst(center)?,
                Op::Motor(rank) => {
                    if let Some(id) = scene.objects.keys().copied().nth(rank) {
                        scene.drive(id);
                    }
                }
                Op::Fill(point, stock) => scene.chambers.fill(point, stock),
                Op::Engine(floor, shaft) => {
                    let part = |rank| scene.objects.keys().copied().nth(rank);
                    if let (Some(floor), Some(shaft)) = (part(floor), part(shaft)) {
                        scene.install(floor, shaft);
                    }
                }
            }
        }
        Ok(scene)
    }

    /// Édite la molécule de la scène `molecule` ; rend le message à montrer.
    pub fn molecule(&mut self, edit: MoleculeEdit) -> (String, Option<Created>) {
        let Some(molecules) = self.molecules.as_mut() else {
            return (String::new(), None);
        };
        if edit == MoleculeEdit::Create {
            return molecules.create(std::path::Path::new(creations::FOLDER));
        }
        (molecules.edit(edit), None)
    }

    /// Change les réglages de la scène, en crans : température et pression des échantillons,
    /// machine et température de son thermostat chaud, pile et ce qui la relie, métal et
    /// température de l'eau, chaleur du fond d'un bassin.
    pub fn adjust(&mut self, warmer: i32, tighter: i32) {
        if let Some(samples) = &mut self.samples {
            samples.adjust(warmer, tighter);
        }
        if let Some(machine) = &mut self.machine {
            machine.adjust(warmer, tighter);
        }
        if let Some(gravitation) = &mut self.gravitation {
            gravitation.adjust(warmer, tighter);
        }
        if let Some(molecules) = &mut self.molecules {
            molecules.adjust(warmer, tighter);
        }
        if let Some(relativity) = &mut self.relativity {
            relativity.adjust(warmer, tighter);
        }
        if let Some(pile) = &mut self.pile {
            pile.adjust(warmer, tighter);
        }
        if let Some(bath) = &mut self.bath {
            bath.adjust(warmer, tighter);
        }
        if let Some(beaker) = &mut self.beaker {
            beaker.adjust(warmer, tighter);
        }
        if let Some(climate) = &mut self.attack.climate {
            climate.adjust(warmer, tighter);
        }
        if let Some(tank) = &mut self.tank {
            tank.heat(tighter);
        }
        self.radiation.adjust(warmer, tighter);
        if let Some(instability) = &mut self.instability {
            instability.adjust(warmer, tighter);
        }
        if let Some(reactor) = &mut self.reactor {
            reactor.adjust(warmer, tighter);
        }
        if let Some(fusion) = &mut self.fusion {
            fusion.adjust(warmer, tighter);
        }
        if let Some(plasma) = &mut self.plasma {
            plasma.adjust(warmer, tighter);
        }
        self.stoke(tighter);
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

    /// Les pièces chauffent à leur vraie vitesse, ou [`fire::HASTE`] fois plus vite.
    pub fn set_true_heat(&mut self, real: bool) {
        self.haste = if real { 1.0 } else { fire::HASTE };
        if let Some(fire) = &mut self.fire {
            fire.set_haste(self.haste);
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
        let serial = ids.first().map_or(0, |id| id.index());
        if let (Some(&first), Some(brush)) = (ids.first(), spawn.brush) {
            self.keep_bore(first, &brush, (spawn.position, spawn.orientation));
        }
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
                    make: spawn.brush.map(|_| Make {
                        serial,
                        origin: -part.center,
                        turn: DQuat::IDENTITY,
                        holes: Arc::default(),
                        volume,
                    }),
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
        let gaze = (eye, direction);
        if let Some((brush, position, hole)) =
            drive::seat(brush, gaze, (aim.point, aim.distance), &self.sockets())
        {
            let model = brush.model()?;
            if !self.fits(&model, position, brush.orientation(), None) {
                return Ok(Err(Refusal::Occupied));
            }
            let lead = Support::Part(self.structures.whole(hole.part)[0]);
            return Ok(Ok(Pending {
                normal: aim.normal,
                hole: Some((lead, hole.axis)),
                ..self.pending(brush, model, position)
            }));
        }
        let model = brush.model()?;
        let others = self.objects.iter().filter_map(|(&id, object)| {
            let (position, orientation) = self.placed(id)?;
            Some(Neighbour {
                shape: object.shape.as_ref(),
                hitbox: &object.hitbox,
                position,
                orientation,
            })
        });
        let position = magnet::center(brush, &model, aim.point, aim.normal, others);
        let orientation = brush.orientation();

        // La surface visée est déjà évitée par la position choisie.
        if !self.fits(&model, position, orientation, aim.part) {
            return Ok(Err(Refusal::Occupied));
        }
        Ok(Ok(Pending {
            normal: aim.normal,
            ..self.pending(*brush, model, position)
        }))
    }

    /// Glisse la pose en attente le long de sa surface, vers la droite et vers le
    /// haut (ou le fond) pour ce regard, en mètres. Rend aussi `false` si la place
    /// est prise : la pose n'a pas bougé.
    pub fn nudge(&self, pending: Pending, forward: DVec3, right: f64, up: f64) -> (Pending, bool) {
        let position = pending.position + pending.slide(forward, right, up);
        let turn = pending.brush.orientation();
        if !self.fits(&pending.model, position, turn, None) {
            return (pending, false);
        }
        let mut moved = Pending {
            normal: pending.normal,
            hole: pending.hole,
            ..self.pending(pending.brush, pending.model, position)
        };
        moved.prefer(pending.common);
        // Les contacts gardés restent réglés comme ils l'étaient.
        for contact in &mut moved.contacts {
            if let Some(old) = pending.contacts.iter().find(|c| c.lead == contact.lead) {
                contact.set(old.fixing);
            }
        }
        let focus = pending.focus.map(|index| pending.contacts[index].lead);
        moved.focus = focus.and_then(|lead| moved.contacts.iter().position(|c| c.lead == lead));
        (moved, true)
    }

    /// La place est-elle libre ? La pièce `except` n'est pas regardée.
    fn fits(
        &self,
        model: &Model,
        position: DVec3,
        orientation: DQuat,
        except: Option<PartId>,
    ) -> bool {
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
            Some(id) != except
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
        !overlaps && !on_player && low.z >= -5e-3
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
            normal: DVec3::Z,
            contacts,
            choices,
            common: Fixing::Resting,
            focus: None,
            hole: None,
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
        )?;
        if let Some(id) = self.objects.keys().last() {
            self.chambers.watch(*id);
        }
        Ok(())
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
        let done = self.hollow(id, brush, &tool, position, turn)?;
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
        let push = 2.0 * spawn.mass * GRAVITY.length();
        self.add(spawn, &[])?;
        // Une boule ne s'endort jamais : elle ne doit pas tenir éveillé ce qui la porte.
        if let Some(body) = self
            .objects
            .keys()
            .last()
            .and_then(|&id| self.structures.body(id))
        {
            self.simulation.set_light_touch(body, Some(push))?;
        }
        Ok(())
    }

    /// Un coup de chalumeau sur ce qui est visé : chauffe une pièce, et l'allume si elle est
    /// en bois ; allume la nappe de combustible. Rend ce qu'il faut dire au joueur.
    pub fn torch(&mut self, eye: DVec3, direction: DVec3) -> &'static str {
        const POOL: f64 = 0.3;
        let aim = self.aim(eye, direction);
        // La nappe n'est pas une pièce : on la vise à travers les vitres.
        if let Some(height) = self.fire.as_ref().and_then(Fires::pool_height)
            && direction.z < 0.0
        {
            let distance = (height - eye.z) / direction.z;
            let first = aim.as_ref().is_none_or(|aim| distance <= aim.distance);
            if (0.0..REACH).contains(&distance)
                && first
                && let Some(fire) = &mut self.fire
                && fire.spark(eye + direction * distance, POOL)
            {
                return "ALLUME";
            }
        }
        let Some(aim) = aim else {
            return "VISER UNE PIECE OU LE COMBUSTIBLE";
        };
        (self
            .fire
            .get_or_insert_with(|| Fires::new(None).with_haste(self.haste)))
        .burner(
            aim.point,
            // De côté : dans l'axe du regard, la flamme cacherait ce qu'elle chauffe.
            (aim.normal - 0.5 * direction + 0.8 * direction.cross(DVec3::Z)).normalize(),
        );
        let Some(id) = aim.part else {
            return "VISER UNE PIECE OU LE COMBUSTIBLE";
        };
        let spot = Some((aim.point, aim.normal));
        if let Some(rank) = self.rank(Support::Part(id)) {
            self.note(Op::Torch(rank, spot));
        }
        self.chambers.watch(id);
        if self.heat(id, spot) {
            "CHALUMEAU"
        } else {
            "TROP LOIN DU FEU EN COURS: UN SEUL A LA FOIS"
        }
    }

    /// Chauffe une pièce au chalumeau : à l'endroit `spot` si elle est grande, sauf une paroi
    /// d'un volume fermé, qui chauffe d'un bloc pour chauffer ce qu'il contient.
    fn heat(&mut self, id: PartId, spot: Option<(DVec3, DVec3)>) -> bool {
        let Some(near) = self.near(id) else {
            return false;
        };
        let spot = spot.filter(|_| !self.chambers.encloses(id));
        let object = &self.objects[&id];
        self.fire
            .get_or_insert_with(|| Fires::new(None).with_haste(self.haste))
            .torch(&near, spot, || burst::panels(&*object.shape).area())
    }

    /// Ouvre le jet d'eau, des yeux du joueur vers ce qu'il regarde, ou le ferme. L'eau
    /// tombe en chemin : elle part un peu plus haut, pour arriver au point visé.
    pub fn hose(&mut self, from: Option<(DVec3, DVec3)>) {
        // Sous les yeux, pour ne pas boucher la vue.
        self.hose = from.map(|(eye, toward)| {
            let from = eye + 0.5 * toward - 0.25 * DVec3::Z;
            let from = from.with_z(from.z.max(0.05));
            // Le liquide d'un bassin n'est pas une pièce, mais on le vise aussi.
            let liquid = self.tank.as_ref().map(Tank::level).and_then(|level| {
                let distance = (level.z - eye.z) / toward.z;
                let at = eye + distance * toward;
                (distance > 0.0 && at.x.abs() < level.x && at.y.abs() < level.y).then_some(distance)
            });
            let piece = self.aim(eye, toward).map(|aim| aim.distance);
            let aimed = piece.into_iter().chain(liquid).reduce(f64::min);
            let launched = aimed
                .filter(|distance| *distance > 1.0)
                .and_then(|distance| flood::launch(from, eye + distance * toward));
            (from, launched.unwrap_or(toward))
        });
        // Les liquides ne se mélangent pas : en changer assèche la nappe.
        if self.hose.is_some()
            && self
                .flood
                .as_ref()
                .is_some_and(|f| f.liquid() != self.liquid)
        {
            self.flood = None;
        }
        if self.flood.is_none()
            && let Some((eye, toward)) = self.hose
        {
            self.wetten(self.aim(eye, toward).map_or(eye, |aim| aim.point));
        }
    }

    /// Change le liquide de la lance.
    pub fn fill_hose(&mut self, liquid: Poured) {
        self.liquid = liquid;
    }

    /// Prépare le sol à recevoir de l'eau autour de `center`.
    fn wetten(&mut self, center: DVec3) {
        if self.flood.is_none() {
            let walls = Self::walls(self.kind);
            let blocks = walls.iter().map(|(at, half)| (*at - *half, *at + *half));
            self.flood = Flood::new(center, blocks.collect(), self.basin(), compute())
                .ok()
                .map(|flood| flood.of(self.liquid));
        }
    }

    /// Bassin ou vitrine de la scène, parois comprises : coins bas et haut.
    fn basin(&self) -> Option<(DVec3, DVec3)> {
        let walls = Self::walls(self.kind);
        (self.tank.is_some() || self.air.is_some())
            .then(|| {
                (walls.iter())
                    .map(|(at, half)| (*at - *half, *at + *half))
                    .reduce(|a, b| (a.0.min(b.0), a.1.max(b.1)))
            })
            .flatten()
    }

    /// Avance l'eau versée, qui pousse les pièces.
    fn pour(&mut self) {
        let Some(mut flood) = self.flood.take() else {
            return;
        };
        let bodies: Vec<flood::Body> = (self.objects.iter())
            .filter_map(|(&id, object)| {
                let (position, orientation) = self.placed(id)?;
                let body = self.structures.body(id)?;
                let spin =
                    (self.simulation.rotation(body)).map_or(DVec3::ZERO, |r| r.angular_velocity);
                // Un corps ancré n'a pas de vitesse. Le centre d'une pièce soudée n'est pas celui
                // de son assemblage.
                let velocity = (self.simulation.body(body)).map_or(DVec3::ZERO, |center| {
                    center.velocity().0 + spin.cross(position - center.position().0)
                });
                Some(flood::Body {
                    id,
                    position,
                    orientation,
                    velocity,
                    spin,
                    mass: object.mass,
                    hitbox: object.hitbox.clone(),
                })
            })
            .collect();
        let objects = &self.objects;
        let tank = self.tank.as_ref();
        // Seule l'eau entre dans le liquide du bassin.
        let inside =
            (tank.filter(|_| flood.liquid().water)).map(|tank| |x: DVec3| tank.surface_at(x));
        let panels = |id| burst::panels(&*objects[&id].shape);
        let result = flood.step(&bodies, self.hose, panels, inside);
        if let Some(tank) = &mut self.tank {
            for drop in flood.take_caught() {
                match tank.pour(drop.x, drop.v, drop.volume) {
                    Ok(left) => flood.spill(drop, left),
                    Err(error) => self.broken = Some(format!("LIQUIDE: {error:?}")),
                }
            }
        }
        match result {
            Ok(pushes) => {
                for (id, point, force) in pushes {
                    self.structures.press(id, point, force);
                }
                self.flood = Some(flood);
            }
            Err(error) => self.broken = Some(format!("EAU: {error:?}")),
        }
    }

    /// Ce que le feu doit savoir d'une pièce.
    fn near(&self, id: PartId) -> Option<Near> {
        let object = self.objects.get(&id)?;
        let (position, orientation) = self.placed(id)?;
        let (low, high) = bounds(&*object.shape, position, orientation);
        // Une pièce qui flotte trempe : on regarde au quart de sa hauteur.
        let dipped = (0.5 * (low + high)).with_z(low.z + 0.25 * (high - low).z);
        Some(Near {
            id,
            low,
            high,
            position,
            orientation,
            shape: object.shape.clone(),
            hitbox: object.hitbox.clone(),
            material: object.visual.material?,
            mass: object.mass,
            wet: (self.tank.as_ref())
                .and_then(|tank| tank.wet(dipped))
                .map(|t| (t, 1.0))
                .or_else(|| Some((AMBIENT, self.flood.as_ref()?.wet(id, dipped))))
                .filter(|(_, share)| *share > 0.0),
        })
    }

    /// Fait exploser un nuage d'essence et d'air devant ce qui est visé. Faux si rien n'est à
    /// portée.
    pub fn explode(&mut self, eye: DVec3, direction: DVec3) -> Result<bool, SimulationError> {
        let Some(aim) = self.aim(eye, direction) else {
            return Ok(false);
        };
        let (radius, _) = burst::cloud();
        let center = aim.point + radius * aim.normal;
        self.note(Op::Burst(center));
        self.burst(center)?;
        Ok(true)
    }

    fn burst(&mut self, center: DVec3) -> Result<(), SimulationError> {
        self.release(center, burst::cloud(), Extent::LARGE)
    }

    /// Fait exploser un gaz de rayon (m) et d'énergie (J) donnés, suivi dans `extent`.
    fn release(
        &mut self,
        center: DVec3,
        gas: (f64, f64),
        extent: Extent,
    ) -> Result<(), SimulationError> {
        match Burst::new(center, gas, extent, &self.targets(center, extent)) {
            Ok(burst) => {
                if let Some(fire) = &mut self.fire {
                    fire.spark(center, burst.radius());
                }
                self.bursts.push(burst);
                self.events.push(Event {
                    point: center,
                    mass: 0.0,
                    part: None,
                });
            }
            Err(error) => self.broken = Some(format!("EXPLOSION: {error:?}")),
        }
        Ok(())
    }

    /// Les pièces à portée d'un souffle.
    fn targets(&self, center: DVec3, extent: Extent) -> Vec<Target> {
        (self.objects.iter())
            .filter_map(|(&id, object)| {
                let (position, orientation) = self.placed(id)?;
                let span = bounds(&*object.shape, position, orientation);
                Burst::reaches(center, extent, span).then(|| Target {
                    id,
                    panels: burst::panels(&*object.shape),
                    position,
                    orientation,
                })
            })
            .collect()
    }

    /// Pousse les pièces par le souffle des explosions, avant que la simulation n'avance.
    fn blow(&mut self) -> Result<(), SimulationError> {
        if let Some(fuse) = &mut self.fuse {
            *fuse -= TIME_STEP;
            if *fuse <= 0.0 {
                self.fuse = None;
                self.burst(CLOUD)?;
            }
        }
        if let Some((center, energy)) = self.bath.as_mut().and_then(Bath::take_blast) {
            self.release(center + POCKET * DVec3::Z, (POCKET, energy), FINE)?;
        }
        for mut burst in std::mem::take(&mut self.bursts) {
            if burst.is_blowing() {
                match burst.blow(&self.targets(burst.center(), burst.extent())) {
                    Ok(forces) => {
                        for (id, point, force) in forces {
                            self.structures.press(id, point, force);
                        }
                        self.broken = Some(format!(
                            "EXPLOSION: {:.1} BAR AU PLUS SUR UNE PIECE",
                            1e-5 * burst.strongest()
                        ));
                    }
                    Err(error) => {
                        self.broken = Some(format!("EXPLOSION: {error:?}"));
                        continue;
                    }
                }
            }
            burst.fade();
            if !burst.is_over() {
                self.bursts.push(burst);
            }
        }
        Ok(())
    }

    /// Avance le feu, et réduit les pièces de bois qui brûlent.
    fn burn(&mut self) -> Result<(), SimulationError> {
        /// Part de masse perdue avant de refaire la forme, et part qui tombe en cendres.
        const LOST: f64 = 0.02;
        const ASHES: f64 = 0.05;
        let Some(mut fire) = self.fire.take() else {
            return Ok(());
        };
        if let Some(tank) = self.tank.as_ref().filter(|t| t.liquid() == Liquid::Oil) {
            fire.raise_pool(tank.level().z);
        }
        let result = fire.step(
            || {
                self.objects
                    .keys()
                    .filter_map(|&id| self.near(id))
                    .collect()
            },
            |id| burst::panels(&*self.objects[&id].shape).area(),
        );
        if let Some(flood) = &mut self.flood {
            for (id, boiled) in fire.take_boiled() {
                flood.dry(id, boiled);
            }
        }
        let burned = match result {
            Ok(burned) => burned,
            Err(error) => {
                self.broken = Some(format!("FEU: {error:?}"));
                Vec::new()
            }
        };
        let gone: Vec<PartId> = (burned.iter())
            .filter(|(_, left)| *left < ASHES)
            .map(|(id, _)| *id)
            .collect();
        for (id, _) in burned.iter().filter(|(_, left)| *left >= ASHES) {
            // Rapporté à la masse présente, et non à celle du départ.
            let ratio = (self.objects.get(id)).and_then(|o| Some(fire.mass(*id)? / o.mass));
            if let Some(ratio) = ratio.filter(|ratio| *ratio < 1.0 - LOST) {
                self.resize(*id, ratio)?;
            }
        }
        let detonated = fire.take_detonated();
        self.fire = Some(fire);
        for (id, energy) in detonated {
            self.detonate(id, energy)?;
        }
        for id in gone {
            if self.objects.contains_key(&id) {
                self.remove_part(id)?;
            }
        }
        Ok(())
    }

    /// Une pièce explosive détone : elle disparaît et son énergie (J/kg) part en souffle,
    /// comme un gaz à 100 bar.
    fn detonate(&mut self, id: PartId, energy: f64) -> Result<(), SimulationError> {
        const PRESSURE: f64 = 1e7;
        let Some((object, (position, _))) = self.objects.get(&id).zip(self.placed(id)) else {
            return Ok(());
        };
        let energy = object.mass * energy;
        self.remove_part(id)?;
        let volume = 0.4 * energy / PRESSURE;
        let radius = (3.0 * volume / (4.0 * std::f64::consts::PI)).cbrt();
        // La boîte fine ne suit que les petits souffles.
        let (radius, extent) = if radius > 2.0 * POCKET {
            (radius.clamp(1.5 * Extent::LARGE.side, 1.2), Extent::LARGE)
        } else {
            (radius.max(POCKET), FINE)
        };
        let center = position.with_z(position.z.max(radius));
        self.release(center, (radius, energy), extent)
    }

    /// Fait réagir les métaux que l'eau ou l'air attaque.
    fn corrode(&mut self) -> Result<(), SimulationError> {
        // Seuls ces bassins contiennent de l'eau.
        let water = (self.tank.as_ref())
            .is_none_or(|t| matches!(t.liquid(), Liquid::Water | Liquid::Boiling));
        let exposed: Vec<Exposed> = (self.objects.iter())
            .filter(|(_, o)| (o.visual.material).is_some_and(|m| self.attack.concerns(m.name)))
            .filter_map(|(&id, _)| {
                let near = self.near(id)?;
                Some(Exposed {
                    id,
                    material: near.material.name,
                    density: near.material.density,
                    mass: near.mass,
                    surface: self.fire.as_ref().and_then(|fire| fire.surface(id)),
                    wet: near.wet.filter(|_| water),
                    top: (0.5 * (near.low + near.high)).with_z(near.high.z),
                    half: 0.5 * (near.high - near.low),
                })
            })
            .collect();
        let objects = &self.objects;
        let busy = self.bursts.iter().any(Burst::is_blowing);
        let area = |id| burst::panels(&*objects[&id].shape).area();
        for effect in self.attack.step(&exposed, area, busy) {
            match effect {
                Effect::Shrink(id, left) => self.resize(id, left)?,
                Effect::Remove(id) => {
                    if self.objects.contains_key(&id) {
                        self.remove_part(id)?;
                    }
                }
                Effect::Blast(top, energy) => {
                    self.release(top + POCKET * DVec3::Z, (POCKET, energy), FINE)?;
                }
            }
        }
        Ok(())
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
        self.blow()?;
        self.pour();
        self.confine();
        if self.enclosed != self.chambers.any() {
            self.enclosed = !self.enclosed;
            self.quicken();
        }
        self.spin_up();
        self.attract()?;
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
        self.electrify()?;
        self.burn()?;
        self.corrode()?;
        self.irradiate();
        self.fission()?;
        self.run_reactor();
        if let Some(instability) = &mut self.instability {
            instability.step();
        }
        self.run_plasmas();
        self.listen(&motions);
        self.falls(&motions);
        for broke in report.broken {
            self.report([broke.part]);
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
            self.report(pieces.iter().copied());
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
        if let Some(machine) = &mut self.machine {
            machine.step(TIME_STEP);
        }
        if let Some(gravitation) = &mut self.gravitation {
            gravitation.step(TIME_STEP);
        }
        if let Some(molecules) = &mut self.molecules {
            molecules.step(TIME_STEP);
        }
        if let Some(relativity) = &mut self.relativity {
            relativity.step(TIME_STEP);
        }
        if let Some(pile) = &mut self.pile {
            pile.step(TIME_STEP);
        }
        if let Some(bath) = &mut self.bath {
            bath.step(TIME_STEP);
        }
        if let Some(beaker) = &mut self.beaker {
            beaker.step(TIME_STEP);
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
            self.resize(id, left)?;
        }
        Ok(())
    }

    /// Réduit une pièce à la part `left` de sa masse, à forme égale. Sans effet sur une pièce
    /// reliée à d'autres ou de forme composée.
    fn resize(&mut self, id: PartId, left: f64) -> Result<(), SimulationError> {
        let factor = left.cbrt();
        if !(self.structures).shrink(&mut self.simulation, id, factor)? {
            return Ok(());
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
            if let Some(flood) = &mut self.flood {
                flood.forget(id);
            }
            self.chambers.forget(id);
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
        self.rubble += fracture.fragments.len();
        self.quicken();
        self.replace(whole, fracture.fragments)
    }

    /// Contacts rapides quand beaucoup de corps bougent, sauf à la précision maximale
    /// ([`Simulation::use_fast_contacts`]). Tant que peu de choses sont cassées, un
    /// empilement de masses trop différentes garde le calcul ordinaire : il finirait par
    /// s'écrouler. Un tas de gravats n'a pas cette stabilité à perdre. Une machine à gaz a peu
    /// de corps, mais des paliers et des guides toujours chargés, que le calcul ordinaire met
    /// deux fois plus longtemps à résoudre.
    fn quicken(&mut self) {
        if self.exact {
            self.simulation.stop_fast_contacts();
            return;
        }
        let (from, ratio) = match self.enclosed {
            _ if self.rubble >= HEAP => (HEAP, f64::INFINITY),
            true => MACHINE,
            false => (HEAP, EVEN),
        };
        self.simulation.use_fast_contacts(from, ratio);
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
                    make: None,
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

    /// Signale un événement, par la plus lourde de ces pièces.
    fn report(&mut self, parts: impl IntoIterator<Item = PartId>) {
        let events = parts.into_iter().filter_map(|id| {
            Some(Event {
                point: self.placed(id)?.0,
                mass: self.objects.get(&id)?.mass,
                part: Some(id),
            })
        });
        let heaviest = events.max_by(|a, b| a.mass.total_cmp(&b.mass));
        self.events.extend(heaviest);
    }

    /// Signale les pièces qui viennent de se mettre à tomber : un empilement s'écroule
    /// sans rien casser. `motions` date d'avant le pas.
    fn falls(&mut self, motions: &BTreeMap<BodyId, noise::Motion>) {
        /// Vitesse de chute (m/s), atteinte après une dizaine de centimètres.
        const FALLING: f64 = 1.5;
        let falling: Vec<PartId> = (self.objects.keys().copied())
            .filter(|&id| {
                let Some(body) = self.structures.body(id) else {
                    return false;
                };
                let before = motions
                    .get(&body)
                    .map_or(0.0, |(_, velocity, _)| velocity.z);
                let now = self.simulation.body(body).map_or(0.0, |b| b.velocity().0.z);
                before > -FALLING && now <= -FALLING
            })
            .collect();
        for id in falling {
            self.report([id]);
        }
    }

    /// Ce qui a explosé, cassé ou commencé à tomber, une seule fois.
    pub fn take_events(&mut self) -> Vec<Event> {
        std::mem::take(&mut self.events)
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
                if let Some(color) = self.attack.color(id, visual.color) {
                    (visual.color, visual.material) = (color, None);
                }
                if let Some(color) =
                    (self.fire.as_ref()).and_then(|fire| fire.color(id, visual.color))
                {
                    (visual.color, visual.material) = (color, None);
                }
                Some(Seen {
                    id,
                    drawn: Drawn {
                        position,
                        orientation,
                        visual,
                    },
                    shape: object.shape.clone(),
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
        if let Some(machine) = &self.machine {
            extras.extend(machine.drawn());
            notes = machine.lines();
        }
        if let Some(gravitation) = &self.gravitation {
            extras.extend(gravitation.drawn());
            notes = gravitation.lines();
        }
        if let Some(molecules) = &self.molecules {
            extras.extend(molecules.drawn());
            notes = molecules.lines();
        }
        if let Some(relativity) = &self.relativity {
            extras.extend(relativity.drawn());
            notes = relativity.lines();
        }
        if let Some(pile) = &self.pile {
            extras.extend(pile.drawn());
            notes = pile.lines();
        }
        if let Some(bath) = &self.bath {
            extras.extend(bath.drawn());
            notes = bath.lines();
        }
        if let Some(beaker) = &self.beaker {
            extras.extend(beaker.drawn());
            notes = beaker.lines();
        }
        notes.extend(self.attack.lines());
        extras.extend(self.attack.climate.as_ref().and_then(Climate::drawn));
        extras.extend(self.attack.drawn());
        if let Some(instability) = &self.instability {
            extras.extend(instability.drawn());
            notes = instability.lines();
        }
        if let Some(reactor) = &self.reactor {
            extras.extend(reactor.drawn());
            notes = reactor.lines();
        }
        if let Some(fusion) = &self.fusion {
            extras.extend(fusion.drawn());
            notes = fusion.lines();
        }
        if let Some(plasma) = &self.plasma {
            extras.extend(plasma.drawn());
            notes = plasma.lines();
        }
        notes.extend(self.criticality.lines());
        notes.extend(self.radiation.lines());
        extras.extend(self.radiation.drawn());
        if let Some(fire) = &self.fire {
            extras.extend(fire.drawn());
            notes.extend(fire.lines());
        }
        notes.extend(self.circuit.lines());
        extras.extend(self.circuit.drawn());
        notes.extend(self.magnetic_lines());
        extras.extend(self.magnetic.drawn());
        notes.extend(self.drive_lines());
        notes.extend(self.chambers.lines());
        extras.extend(self.chambers.drawn());
        if let Some(flood) = &self.flood {
            let (drawn, surface) = flood.drawn();
            fragments.extend(surface.map(|mesh| (flood::FLOOD_MESH, mesh)));
            extras.extend(drawn);
            notes.extend(flood.lines());
        }
        extras.extend(self.bursts.iter().flat_map(Burst::drawn));
        if let Some(fuse) = self.fuse {
            notes.push(format!(
                "LE NUAGE D ESSENCE EXPLOSE DANS {:.1} S",
                fuse.max(0.0)
            ));
            extras.push(Drawn {
                position: CLOUD,
                orientation: DQuat::IDENTITY,
                visual: Visual {
                    mesh: Mesh::Puff,
                    scale: DVec3::splat(burst::cloud().0),
                    color: [0.85, 0.80, 0.45],
                    opacity: 0.25,
                    material: None,
                },
            });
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
            fixed: self
                .objects
                .keys()
                .filter(|&&id| self.structures.anchored(id))
                .count(),
            vigor: self.radiation.vigor(),
            showcase: self.reactor.is_some()
                || self.fusion.is_some()
                || self.plasma.is_some()
                || self.instability.is_some()
                || self.molecules.is_some(),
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
            sockets: self.sockets(),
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
    shape: Arc<dyn Shape>,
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
    /// Pièces scellées, qui ne bougent pas.
    fixed: usize,
    /// Yeux du corps du joueur, et s'il touche quelque chose.
    player: Option<(DVec3, bool)>,
    /// Part de sa vitesse qu'il reste au joueur irradié.
    vigor: f64,
    /// Scène qui se regarde : l'écran ne montre que ce qu'elle a à dire.
    showcase: bool,
    /// Échauffement maximal du bloc mou (K) au-dessus de l'ambiante.
    warming: Option<f64>,
    /// Lignes propres à la scène, pour l'affichage.
    notes: Vec<String>,
    /// Trous ronds, où un axe se centre.
    sockets: Vec<drive::Socket>,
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

    /// Pièces scellées au sol, seules ou par d'autres : elles ne dorment pas, elles ne
    /// bougent jamais.
    pub fn fixed(&self) -> usize {
        self.fixed
    }

    /// Ce qui est visé : point et normale de la surface.
    pub fn target(&self, eye: DVec3, direction: DVec3) -> Option<(DVec3, DVec3)> {
        self.aim(eye, direction).map(|aim| (aim.point, aim.normal))
    }

    /// Pièces endormies.
    pub fn asleep(&self) -> usize {
        self.asleep
    }

    /// Vrai si la scène se regarde plus qu'elle ne se construit.
    pub fn showcase(&self) -> bool {
        self.showcase
    }

    /// Part de sa vitesse que sa dose laisse au joueur.
    pub fn vigor(&self) -> f64 {
        self.vigor
    }

    /// Yeux du corps du joueur, et s'il touche quelque chose.
    pub fn player(&self) -> Option<(DVec3, bool)> {
        self.player
    }

    /// La forme du pinceau, là où elle serait posée.
    pub fn preview(&self, brush: &Brush, eye: DVec3, direction: DVec3) -> Option<Drawn> {
        let aim = self.aim(eye, direction)?;
        let gaze = (eye, direction);
        let seated = drive::seat(brush, gaze, (aim.point, aim.distance), &self.sockets);
        let brush = seated.as_ref().map_or(brush, |(brush, ..)| brush);
        let model = brush.model().ok()?;
        let others = self.parts.iter().map(|part| Neighbour {
            shape: part.shape.as_ref(),
            hitbox: &part.hitbox,
            position: part.drawn.position,
            orientation: part.drawn.orientation,
        });
        Some(Drawn {
            position: match seated {
                Some((_, position, _)) => position,
                None => magnet::center(brush, &model, aim.point, aim.normal, others),
            },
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

    /// La pièce visée, avec le point et la normale de sa surface.
    pub fn hit(&self, eye: DVec3, direction: DVec3) -> Option<(PartId, DVec3, DVec3)> {
        let aim = self.aim(eye, direction)?;
        Some((aim.part?, aim.point, aim.normal))
    }

    /// Les pièces et leur apparence.
    pub fn bodies(&self) -> impl Iterator<Item = (PartId, Drawn)> {
        self.parts.iter().map(|part| (part.id, part.drawn))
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

    /// Rien ne cache `target`, vu de `eye`, à part la pièce `subject` et ce qui la
    /// touche presque.
    pub fn is_clear(&self, eye: DVec3, target: DVec3, subject: Option<PartId>) -> bool {
        const AROUND: f64 = 1.5;
        let distance = (target - eye).length();
        let direction = (target - eye).normalize_or_zero();
        self.parts
            .iter()
            .filter(|part| Some(part.id) != subject)
            .all(|part| {
                let back = part.drawn.orientation.inverse();
                let from = back * (eye - part.drawn.position);
                let hit = part.hitbox.hit(from, back * direction);
                hit.is_none_or(|(at, _)| at > distance - AROUND)
            })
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

    /// Regard d'un point vers un autre.
    fn look(from: DVec3, to: DVec3) -> (DVec3, DVec3) {
        (from, (to - from).normalize())
    }

    #[test]
    fn a_torch_lights_wood_which_burns_away() {
        let mut scene = Scene::new(Kind::Site).unwrap();
        let id = *scene.objects.keys().next().unwrap();
        let mass = scene.objects[&id].mass;
        let (eye, toward) = look(DVec3::new(-1.0, 0.0, 1.0), DVec3::new(1.4, 0.0, 0.2));
        assert_eq!(
            scene.torch(eye, -toward),
            "VISER UNE PIECE OU LE COMBUSTIBLE"
        );
        assert_eq!(scene.torch(eye, toward), "CHALUMEAU");
        let clock = std::time::Instant::now();
        let mut most = 0.0f64;
        for _ in 0..(8.0 / TIME_STEP) as u32 {
            scene.step().unwrap();
            most = most.max(scene.fire.as_ref().unwrap().power());
        }
        let left = scene.objects[&id].mass / mass;
        println!(
            "feu {most:.0} W, reste {left:.3}, {:.1} s",
            clock.elapsed().as_secs_f64()
        );
        // Le bloc brûle seul une fois le chalumeau éteint, et rétrécit.
        assert!(most > 20e3 && scene.fire.as_ref().unwrap().power() > 10e3);
        assert!(left < 0.97 && left > 0.5);
        assert!(scene.objects[&id].visual.scale.x < 0.2);
        assert!(
            scene
                .view()
                .notes()
                .iter()
                .any(|l| l.contains("PIECES EN FEU: 1"))
        );
    }

    /// Un plafond au-dessus de la nappe écarte la flamme et cache ce qu'il surmonte.
    #[test]
    fn a_ceiling_turns_the_flame_aside_and_shades_what_is_above() {
        let above = |ceiling: bool| {
            let mut scene = Scene::new(Kind::Fire).unwrap();
            for id in Vec::from_iter(scene.objects.keys().copied()) {
                scene.remove_part(id).unwrap();
            }
            for x in [-0.95, 0.95] {
                put(&mut scene, "ACIER", [x, 0.0, 0.6], [0.1, 0.1, 1.2]);
            }
            if ceiling {
                put(&mut scene, "ACIER", [0.0, 0.0, 1.35], [2.1, 2.1, 0.3]);
            }
            let clock = std::time::Instant::now();
            let mut mean = 0.0;
            for k in 0..720 {
                scene.step().unwrap();
                if k >= 360 {
                    let fire = scene.fire.as_ref().unwrap();
                    mean += fire.air_at(DVec3::new(0.0, 0.0, 2.4)).unwrap() / 360.0;
                }
            }
            let power = scene.fire.as_ref().unwrap().power();
            println!(
                "plafond {ceiling} : {mean:.0} K à 2,4 m, {:.0} kW, {:.1} s de calcul pour 6 s",
                1e-3 * power,
                clock.elapsed().as_secs_f64()
            );
            mean
        };
        let [open, roofed] = [false, true].map(above);
        assert!(roofed - AMBIENT < 0.5 * (open - AMBIENT));
    }

    #[test]
    fn water_keeps_wood_from_burning() {
        let mut scene = Scene::new(Kind::Water).unwrap();
        for _ in 0..240 {
            scene.step().unwrap();
        }
        let wet: Vec<PartId> = (scene.objects.keys().copied())
            .filter(|&id| scene.near(id).unwrap().wet.is_some())
            .collect();
        assert!(!wet.is_empty());
        let id = wet[0];
        assert!(scene.heat(id, None));
        for _ in 0..240 {
            scene.step().unwrap();
        }
        let hottest = scene.fire.as_ref().unwrap().surface(id).unwrap();
        println!("bois mouillé : {hottest:.0} K");
        assert!(hottest < 400.0);
    }

    #[test]
    fn burning_oil_heats_what_is_near() {
        for kind in [Kind::Fire, Kind::Oil] {
            let mut scene = Scene::new(kind).unwrap();
            let clock = std::time::Instant::now();
            for _ in 0..(7.0 / TIME_STEP) as u32 {
                scene.step().unwrap();
            }
            let fire = scene.fire.as_ref().unwrap();
            println!(
                "{} : {:.0} kW, {:.1} s, {:?}",
                kind.name(),
                1e-3 * fire.power(),
                clock.elapsed().as_secs_f64(),
                scene
                    .objects
                    .keys()
                    .map(|&id| fire.surface(id).map(f64::round))
                    .collect::<Vec<_>>()
            );
            let expected = if kind == Kind::Fire {
                0.9e6..1.7e6
            } else {
                3.5e6..7e6
            };
            assert!(expected.contains(&fire.power()));
            // Autour du bac, le bois prend feu ; dans le pétrole, il trempe.
            let hot = |id: &&PartId| fire.surface(**id).is_some_and(|t| t > 600.0);
            let lit = scene.objects.keys().filter(hot).count();
            assert_eq!(lit > 2, kind == Kind::Fire);
        }
    }

    #[test]
    fn an_explosion_throws_the_near_pieces_farther() {
        let mut scene = Scene::new(Kind::Blast).unwrap();
        for _ in 0..(FUSE / TIME_STEP) as u32 - 2 {
            scene.step().unwrap();
        }
        let start: BTreeMap<PartId, DVec3> = (scene.objects.keys())
            .map(|&id| (id, scene.placed(id).unwrap().0))
            .collect();
        let mut slowest = 0.0f64;
        for _ in 0..90 {
            let clock = std::time::Instant::now();
            scene.step().unwrap();
            slowest = slowest.max(clock.elapsed().as_secs_f64());
        }
        let moved: Vec<f64> = (start.iter())
            .filter_map(|(id, from)| Some(scene.placed(*id)?.0.distance(*from)))
            .collect();
        println!(
            "pas le plus long {slowest:.2} s, {} morceaux, déplacements {moved:.2?}",
            scene.len()
        );
        println!("{:?}", scene.broken);
        let most = moved.iter().copied().fold(0.0, f64::max);
        assert!(most > 0.3 && most < 30.0);
        // Au loin, un cube posé seul ne bouge presque pas.
        let mut site = Scene::new(Kind::Site).unwrap();
        let id = *site.objects.keys().next().unwrap();
        let from = site.placed(id).unwrap().0;
        site.burst(DVec3::new(-1.7, 0.0, 0.6)).unwrap();
        for _ in 0..60 {
            site.step().unwrap();
        }
        let far = site.placed(id).unwrap().0.distance(from);
        println!("à 3 m : {far:.3} m");
        assert!(far < 0.5 * most);
    }

    /// Pose un pavé de cette matière, de dimensions `size` (m).
    fn put(scene: &mut Scene, name: &str, center: [f64; 3], size: [f64; 3]) -> PartId {
        let [center, size] = [center, size].map(DVec3::from_array);
        let mut spawn = decor(center, Form::Block, size, SAND).unwrap();
        spawn.material = material(name);
        spawn.mass = spawn.material.density * size.element_product();
        scene.add(spawn, &[]).unwrap();
        *scene.objects.keys().last().unwrap()
    }

    /// Scène vide, avec un bassin de béton de 2 × 2 m, murs de 20 cm et de `high` (m).
    fn pool(high: f64) -> Scene {
        let mut scene = Scene::new(Kind::Site).unwrap();
        for id in Vec::from_iter(scene.objects.keys().copied()) {
            scene.remove_part(id).unwrap();
        }
        for sign in [-1.0, 1.0] {
            put(
                &mut scene,
                "BETON",
                [1.1 * sign, 0.0, 0.5 * high],
                [0.2, 2.4, high],
            );
            put(
                &mut scene,
                "BETON",
                [0.0, 1.1 * sign, 0.5 * high],
                [2.0, 0.2, high],
            );
        }
        scene
    }

    /// Remplit d'un coup le bassin de [`pool`] sur `depth` (m).
    fn flood_basin(scene: &mut Scene, depth: f64) {
        let flood = scene.flood.as_mut().unwrap();
        for k in 0..400 {
            let at = [k % 20, k / 20].map(|c| -0.95 + 0.1 * f64::from(c));
            flood.drop_bucket(DVec3::new(at[0], at[1], 0.0), 0.01 * depth);
        }
    }

    #[test]
    fn a_built_basin_fills_and_wood_floats_in_it_but_steel_sinks() {
        let mut scene = pool(0.8);
        let wood = put(&mut scene, "PIN", [-0.5, 0.0, 0.15], [0.4, 0.4, 0.3]);
        let steel = put(&mut scene, "ACIER", [0.5, 0.0, 0.1], [0.2, 0.2, 0.2]);
        scene.hose(Some(look(DVec3::new(0.0, -1.5, 2.5), DVec3::ZERO)));
        flood_basin(&mut scene, 0.4);
        run(&mut scene, 600);
        scene.hose(None);
        run(&mut scene, 1800);
        let flood = scene.flood.as_ref().unwrap();
        let [poured, there, away] = flood.balance();
        let (level, depth) = flood.level_at(DVec3::new(0.0, 0.7, 0.0));
        let [wood_at, steel_at] = [wood, steel].map(|id| scene.placed(id).unwrap().0);
        let draft = level - (wood_at.z - 0.15);
        let expected = 0.3 * material("PIN").density / 998.2;
        println!(
            "versé {poured:.3} m³, là {there:.3}, parti {away:.3} ; niveau {level:.3} m ; \
             bois {wood_at:.3}, tirant {draft:.3} pour {expected:.3} m ; acier {steel_at:.3}"
        );
        assert!(((there + away) / poured - 1.0).abs() < 1e-9);
        assert!(away < 0.02 * poured && depth > 0.35);
        assert!((draft / expected - 1.0).abs() < 0.05);
        assert!((steel_at.z - 0.1).abs() < 0.01);
    }

    /// L'eau versée dans un bassin s'y ajoute, et bout sur la lave.
    #[test]
    fn the_jet_fills_the_tanks() {
        for kind in [
            Kind::Water,
            Kind::Oil,
            Kind::Boiling,
            Kind::Lava,
            Kind::Melting,
        ] {
            let mut scene = Scene::new(kind).unwrap();
            run(&mut scene, 60);
            let start = scene.tank.as_ref().unwrap().volume();
            let jet = look(DVec3::new(-2.5, 0.0, 3.0), DVec3::new(0.3, 0.0, 0.6));
            let clock = std::time::Instant::now();
            for _ in 0..480 {
                scene.hose(Some(jet));
                scene.step().unwrap();
            }
            println!("4 s en {:.1} s", clock.elapsed().as_secs_f64());
            scene.hose(None);
            run(&mut scene, 240);
            assert_eq!(scene.take_broken(), None, "{}", kind.name());
            let [poured, there, away] = scene.flood.as_ref().unwrap().balance();
            let given = scene.flood.as_ref().unwrap().given();
            let tank = scene.tank.as_ref().unwrap();
            let gained = tank.volume() - start;
            println!(
                "{} : versé {poured:.4} m³, dans le bassin {given:.4}, gagné {gained:.4}, {:?}",
                kind.name(),
                tank.lines()
            );
            assert!(((there + away) / poured - 1.0).abs() < 1e-9);
            assert!(given > 0.9 * poured);
            let takes = matches!(kind, Kind::Water | Kind::Oil);
            if takes {
                assert!((gained / given - 1.0).abs() < 0.05);
            }
        }
    }

    /// Une dalle en hauteur garde l'eau au sec dessous, la porte et la rend par ses bords.
    #[test]
    fn a_roof_keeps_the_rain_off_and_sheds_it_at_its_edges() {
        let mut scene = pool(0.8);
        for id in Vec::from_iter(scene.objects.keys().copied()) {
            scene.remove_part(id).unwrap();
        }
        for x in [-0.9, 0.9] {
            put(&mut scene, "BETON", [x, 0.0, 0.5], [0.2, 2.0, 1.0]);
        }
        let slab = put(&mut scene, "BETON", [0.0, 0.0, 1.1], [2.0, 2.0, 0.2]);
        // Un muret sur la dalle ferme un côté.
        put(&mut scene, "BETON", [-0.9, 0.0, 1.35], [0.2, 2.0, 0.3]);
        let start = scene.placed(slab).unwrap().0;
        let mut dry = 0.0f64;
        for k in 0..960 {
            let jet = look(DVec3::new(0.0, 0.0, 3.0), DVec3::new(0.0, 0.01, 1.2));
            scene.hose((k < 480).then_some(jet));
            scene.step().unwrap();
            if k < 120 {
                let (_, depth) =
                    (scene.flood.as_ref().unwrap()).level_at(DVec3::new(0.05, 0.05, 0.0));
                dry = dry.max(depth);
            }
        }
        assert_eq!(scene.take_broken(), None);
        let flood = scene.flood.as_ref().unwrap();
        let [poured, there, away] = flood.balance();
        println!(
            "versé {poured:.4} m³, là {there:.4}, parti {away:.4}, sous la dalle {:.1} mm, {:?}",
            1e3 * dry,
            flood.lines()
        );
        assert!(((there + away) / poured - 1.0).abs() < 1e-9);
        assert!(dry < 1e-3);
        // Il reste sur la dalle une flaque, et le reste est au sol.
        assert!((0.002..0.02).contains(&flood.aloft()));
        assert!(scene.placed(slab).unwrap().0.distance(start) < 0.01);
    }

    /// Un bassin bâti sur une dalle : la poussée renverse un mur léger, pas un mur lourd.
    #[test]
    fn a_pool_on_a_slab_pushes_its_walls() {
        let moved = |name: &str| {
            let mut scene = pool(0.8);
            for id in Vec::from_iter(scene.objects.keys().copied()) {
                scene.remove_part(id).unwrap();
            }
            put(&mut scene, "BETON", [0.0, 0.0, 0.1], [3.0, 3.0, 0.2]);
            for sign in [-1.0, 1.0] {
                put(&mut scene, "BETON", [0.0, 1.1 * sign, 0.6], [2.0, 0.2, 0.8]);
            }
            put(&mut scene, "BETON", [1.1, 0.0, 0.6], [0.2, 2.4, 0.8]);
            let door = put(&mut scene, name, [-1.1, 0.0, 0.6], [0.2, 2.4, 0.8]);
            run(&mut scene, 10);
            scene.hose(Some(look(DVec3::new(0.0, -1.5, 2.5), DVec3::ZERO)));
            scene.hose(None);
            let before = scene.placed(door).unwrap().0;
            run(&mut scene, 4);
            flood_basin(&mut scene, 0.4);
            run(&mut scene, 360);
            assert_eq!(scene.take_broken(), None);
            let moved = scene.placed(door).unwrap().0.distance(before);
            println!("{name} sur une dalle : {moved:.3} m");
            moved
        };
        assert!(moved("BETON") < 0.02);
        assert!(moved("PIN") > 0.3);
    }

    #[test]
    fn the_jet_puts_a_wood_fire_out() {
        let burnt = |hose: bool| {
            let mut scene = Scene::new(Kind::Site).unwrap();
            let id = *scene.objects.keys().next().unwrap();
            let (eye, toward) = look(DVec3::new(-1.0, 0.0, 1.0), DVec3::new(1.4, 0.0, 0.2));
            scene.torch(eye, toward);
            run(&mut scene, 480);
            assert!(scene.fire.as_ref().unwrap().power() > 10e3);
            for _ in 0..360 {
                let at = scene.placed(id).unwrap().0;
                scene.hose(hose.then(|| look(eye, at + 0.1 * DVec3::Z)));
                scene.step().unwrap();
            }
            scene.hose(None);
            run(&mut scene, 480);
            let fire = scene.fire.as_ref().unwrap();
            println!(
                "jet {hose} : {:.0} W, surface {:?} K",
                fire.power(),
                fire.surface(id)
            );
            fire.power()
        };
        assert!(burnt(false) > 10e3);
        assert_eq!(burnt(true), 0.0);
    }

    #[test]
    fn a_heavy_wall_holds_the_flood_and_a_light_one_is_swept_away() {
        let pushed = |name: &str, depth: f64| {
            let mut scene = pool(0.8);
            // Une porte à la place d'un mur.
            let first = *scene.objects.keys().next().unwrap();
            scene.remove_part(first).unwrap();
            let door = put(&mut scene, name, [-1.1, 0.0, 0.4], [0.2, 2.4, 0.8]);
            scene.hose(Some(look(DVec3::new(0.0, -1.5, 2.5), DVec3::ZERO)));
            scene.hose(None);
            flood_basin(&mut scene, depth);
            let before = scene.placed(door).unwrap().0;
            run(&mut scene, 360);
            let moved = scene.placed(door).unwrap().0.distance(before);
            let [poured, there, away] = scene.flood.as_ref().unwrap().balance();
            println!(
                "{name}, {depth} m : {moved:.3} m, bilan {poured:.3} = {there:.3} + {away:.3}"
            );
            assert!(((there + away) / poured - 1.0).abs() < 1e-9);
            moved
        };
        // Bascule attendue à 0,61 m d'eau : `ρ g h³ l / 6 + sous-pression = poids · b / 2`.
        assert!(pushed("BETON", 0.45) < 0.02);
        assert!(pushed("BETON", 0.75) > 0.3);
        assert!(pushed("PIN", 0.3) > 0.3);
    }

    /// Verse `volume` (m³) en un tas de 2 m de côté sur le sol nu.
    fn heap(scene: &mut Scene, center: DVec3, volume: f64) {
        let flood = scene.flood.as_mut().unwrap();
        for k in 0..400 {
            let at = [k % 20, k / 20].map(|c| -0.95 + 0.1 * f64::from(c));
            flood.drop_bucket(center + DVec3::new(at[0], at[1], 0.0), volume / 400.0);
        }
    }

    #[test]
    #[ignore = "recherche des limites"]
    fn probe_flood_limits() {
        let clocked = |scene: &mut Scene, seconds: f64, name: &str| {
            let steps = (seconds / TIME_STEP) as u32;
            let (mut worst, mut sum) = (0.0f64, 0.0);
            for _ in 0..steps {
                let clock = std::time::Instant::now();
                scene.step().unwrap();
                let took = 1e3 * clock.elapsed().as_secs_f64();
                worst = worst.max(took);
                sum += took;
            }
            let clock = std::time::Instant::now();
            let view = scene.view();
            let drawing = 1e3 * clock.elapsed().as_secs_f64();
            let triangles = view
                .fragments()
                .get(&flood::FLOOD_MESH)
                .map_or(0, |m| m.len() / 3);
            println!(
                "{name} : {:.2} ms/pas (max {worst:.1}), vue {drawing:.1} ms, {triangles} triangles, \
                 bilan {:.3?}, {:?} {:?}",
                sum / f64::from(steps),
                scene.flood.as_ref().map(Flood::balance),
                scene.flood.as_ref().map(Flood::lines),
                scene.broken
            );
        };
        // Jet au sol, longtemps.
        let mut scene = pool(0.8);
        scene.hose(Some(look(
            DVec3::new(-4.0, -4.0, 1.6),
            DVec3::new(-1.5, 0.5, 0.0),
        )));
        clocked(&mut scene, 4.0, "jet 4 s");
        clocked(&mut scene, 26.0, "jet 30 s");
        // Gros volumes.
        for volume in [1.0, 5.0, 20.0, 100.0] {
            let mut scene = Scene::new(Kind::Wall).unwrap();
            scene.hose(Some(look(DVec3::new(0.0, -3.0, 2.0), DVec3::ZERO)));
            scene.hose(None);
            heap(&mut scene, DVec3::new(0.0, -2.5, 0.0), volume);
            clocked(&mut scene, 0.5, &format!("mur, {volume} m³, 0,5 s"));
            clocked(&mut scene, 3.0, &format!("mur, {volume} m³, 3,5 s"));
        }
        // Beaucoup de pièces légères dans une vague.
        for count in [5, 10, 15] {
            let mut scene = pool(0.8);
            for id in Vec::from_iter(scene.objects.keys().copied()) {
                scene.remove_part(id).unwrap();
            }
            for k in 0..count * count {
                let at = [k % count, k / count].map(|c| 0.4 * f64::from(c));
                put(
                    &mut scene,
                    "PIN",
                    [at[0] - 2.0, at[1], 0.1],
                    [0.2, 0.2, 0.2],
                );
            }
            scene.hose(Some(look(DVec3::new(0.0, -3.0, 2.0), DVec3::ZERO)));
            scene.hose(None);
            clocked(&mut scene, 1.0, &format!("{} cubes à sec", count * count));
            heap(&mut scene, DVec3::new(0.0, -2.5, 0.0), 4.0);
            clocked(
                &mut scene,
                2.0,
                &format!("{} cubes dans 4 m³", count * count),
            );
        }
        // Jet dans le bassin de la scène et contre sa vitre.
        for (eye, to) in [
            ([0.0, -2.5, 3.0], [0.0; 3]),
            ([0.0, -4.0, 1.0], [0.0, 0.0, 0.8]),
        ] {
            let mut scene = Scene::new(Kind::Water).unwrap();
            scene.hose(Some(look(DVec3::from_array(eye), DVec3::from_array(to))));
            clocked(&mut scene, 2.0, "bassin de la scène eau");
        }
        // Bassin plein.
        let mut scene = pool(0.8);
        put(&mut scene, "PIN", [-0.5, 0.0, 0.15], [0.4, 0.4, 0.3]);
        scene.hose(Some(look(DVec3::new(0.0, -1.5, 2.5), DVec3::ZERO)));
        flood_basin(&mut scene, 0.4);
        clocked(&mut scene, 3.0, "bassin");
        // Paroi mince, fente et toit.
        for (name, thick, gap) in [
            ("5 cm", 0.05, 0.0),
            ("2 cm", 0.02, 0.0),
            ("fente 5 cm", 0.2, 0.05),
        ] {
            let mut scene = pool(0.8);
            let first = *scene.objects.keys().next().unwrap();
            scene.remove_part(first).unwrap();
            let long = 0.5 * (2.4 - gap);
            for sign in [-1.0, 1.0] {
                let y = sign * 0.5 * (long + gap);
                let id = put(
                    &mut scene,
                    "ACIER",
                    [-1.0 - 0.5 * thick, y, 0.4],
                    [thick, long, 0.8],
                );
                let _ = id;
            }
            scene.hose(Some(look(DVec3::new(0.0, -1.5, 2.5), DVec3::ZERO)));
            scene.hose(None);
            flood_basin(&mut scene, 0.1);
            clocked(&mut scene, 4.0, name);
            println!(
                "   reste {:?}",
                scene
                    .flood
                    .as_ref()
                    .unwrap()
                    .level_at(DVec3::new(0.05, 0.05, 0.0))
            );
        }
    }

    #[test]
    fn the_jet_loses_no_water_in_any_scene() {
        for kind in Kind::ALL {
            let mut scene = Scene::new(kind).unwrap();
            // Au ras du sol : contre les vitres, les bocaux et les pièces.
            let (eye, to) = (DVec3::new(-0.5, -4.0, 1.0), DVec3::new(0.0, 0.0, 0.8));
            scene.hose(Some(look(eye, to)));
            run(&mut scene, 120);
            let [poured, there, away] = scene.flood.as_ref().unwrap().balance();
            println!("{} : {poured:.4} = {there:.4} + {away:.4}", kind.name());
            assert!(((there + away) / poured - 1.0).abs() < 1e-9);
            assert!(away < 0.1 * poured);
        }
    }

    /// Du sodium posé sur l'eau explose et pousse son voisin ; sur le sol sec, rien.
    #[test]
    fn sodium_explodes_in_water_but_not_in_air() {
        let mut scene = pool(0.6);
        let (eye, toward) = look(DVec3::new(0.0, 0.0, 1.5), DVec3::ZERO);
        scene.hose(Some((eye, toward)));
        scene.step().unwrap();
        scene.hose(None);
        flood_basin(&mut scene, 0.4);
        let sodium = put(&mut scene, "SODIUM", [0.0, 0.0, 0.45], [0.08; 3]);
        let lithium = put(&mut scene, "LITHIUM", [-0.6, 0.0, 0.45], [0.08; 3]);
        let dry = put(&mut scene, "SODIUM", [3.0, 0.0, 0.05], [0.1; 3]);
        let mass = |scene: &Scene, id| scene.objects.get(&id).map_or(0.0, |o| o.mass);
        let first = [sodium, lithium, dry].map(|id| mass(&scene, id));
        let (mut blasts, mut slowest, mut going) = (0, 0.0f64, false);
        for _ in 0..(20.0 / TIME_STEP) as u32 {
            let clock = std::time::Instant::now();
            scene.step().unwrap();
            slowest = slowest.max(clock.elapsed().as_secs_f64());
            let now = scene.bursts.iter().any(Burst::is_blowing);
            blasts += u32::from(now && !going);
            going = now;
        }
        let left = [sodium, lithium, dry].map(|id| mass(&scene, id));
        println!("{blasts} explosions, pas le plus long {slowest:.2} s, {first:?} puis {left:?}");
        println!("{:?} {:?}", scene.broken, scene.view().notes());
        assert!((1..=3).contains(&blasts));
        assert!(left[0] < first[0] - 0.09);
        assert!(left[1] > 0.5 * first[1] && left[2] > 0.99 * first[2]);
    }

    /// Impulsion reçue par une boîte de 20 cm à 60 cm de 64 kJ, selon le maillage, et temps
    /// de calcul.
    #[test]
    #[ignore = "mesure, à lancer en release"]
    fn probe_small_blast() {
        for (cells, side) in [
            ([24, 24, 13], 0.125),
            ([32, 32, 18], 0.09375),
            ([36, 36, 20], 0.0833),
            ([48, 48, 26], 0.0625),
        ] {
            let extent = Extent { cells, side };
            let clock = std::time::Instant::now();
            let mut scene = Scene::new(Kind::Site).unwrap();
            let id = put(&mut scene, "PIN", [0.6, 0.0, 0.1], [0.2; 3]);
            let gas = (0.1875, 64e3);
            scene
                .release(DVec3::new(0.0, 0.0, 0.3875), gas, extent)
                .unwrap();
            let mut burst = scene.bursts.pop().unwrap();
            let mut push = DVec3::ZERO;
            while burst.is_blowing() {
                let targets = scene.targets(burst.center(), extent);
                for (part, _, force) in burst.blow(&targets).unwrap() {
                    if part == id {
                        push += force * TIME_STEP;
                    }
                }
            }
            println!(
                "mailles {side} m : {push:.3} N·s, {:.0} Pa, {:.2} s",
                burst.strongest(),
                clock.elapsed().as_secs_f64()
            );
        }
    }

    #[test]
    fn a_hundred_grams_of_sodium_push_the_cubes() {
        let mut scene = Scene::new(Kind::Alkali).unwrap();
        run(&mut scene, 60);
        let places = |scene: &Scene| -> Vec<DVec3> {
            (scene.objects.keys())
                .map(|&id| scene.placed(id).unwrap().0)
                .collect()
        };
        let start = places(&scene);
        scene.adjust(1, 4);
        run(&mut scene, (9.0 / TIME_STEP) as u32);
        let moved: Vec<f64> = (places(&scene).iter().zip(&start))
            .map(|(a, b)| a.distance(*b))
            .collect();
        println!("déplacements {moved:.3?}, {:?}", scene.broken);
        assert!(moved.iter().copied().fold(0.0, f64::max) > 0.02);
        assert!(
            scene
                .view()
                .notes()
                .iter()
                .any(|l| l.starts_with("EXPLOSION"))
        );
    }

    /// À la mer, la tôle de 4 mm disparaît ; les blocs restent, l'inox intact.
    #[test]
    fn a_thin_sheet_rusts_away() {
        let mut scene = Scene::new(Kind::Rust).unwrap();
        let mass = |scene: &Scene, name: &str| -> Vec<f64> {
            (scene.objects.values())
                .filter(|o| o.visual.material.is_some_and(|m| m.name == name))
                .map(|o| o.mass)
                .collect()
        };
        let first = mass(&scene, "ACIER");
        scene.adjust(1, 5);
        run(&mut scene, (6.0 / TIME_STEP) as u32);
        println!("{:?}", scene.view().notes());
        let left = mass(&scene, "ACIER");
        assert!(first.len() == 2 && left.len() == 1);
        assert!(left[0] > 0.9 * first[0]);
        assert_eq!(mass(&scene, "ACIER INOX").len(), 1);
        // Plongés dans la mer, l'acier et le zinc continuent de s'user.
        assert!(scene.attack.climate.as_ref().unwrap().drawn().is_none());
        scene.adjust(2, 0);
        assert!(scene.attack.climate.as_ref().unwrap().drawn().is_some());
        let zinc = mass(&scene, "ZINC");
        run(&mut scene, (20.0 / TIME_STEP) as u32);
        assert!(mass(&scene, "ACIER")[0] < left[0]);
        assert!(mass(&scene, "ZINC")[0] < zinc[0]);
    }

    /// En bloc, le magnésium prend feu et se consume ; l'acier, aussi chauffé, ne brûle pas.
    #[test]
    fn magnesium_burns_but_steel_does_not() {
        let mut scene = Scene::new(Kind::Site).unwrap();
        let magnesium = put(&mut scene, "MAGNESIUM", [0.0, 0.0, 0.03], [0.06; 3]);
        let steel = put(&mut scene, "ACIER", [0.5, 0.0, 0.03], [0.06; 3]);
        let first = scene.objects[&steel].mass;
        let mut hottest = [0.0f64; 2];
        let mut lit = false;
        for step in 0..(60.0 / TIME_STEP) as u32 {
            // Le chalumeau reste allumé dix secondes.
            if step < (10.0 / TIME_STEP) as u32 && step.is_multiple_of(200) {
                scene.heat(magnesium, None);
                scene.heat(steel, None);
            }
            scene.step().unwrap();
            for (hot, id) in hottest.iter_mut().zip([magnesium, steel]) {
                let now = scene.fire.as_ref().and_then(|fire| fire.surface(id));
                *hot = hot.max(now.unwrap_or(0.0));
            }
            lit |= scene
                .view()
                .notes()
                .iter()
                .any(|l| l.starts_with("MAGNESIUM BRULE"));
        }
        let left = scene.objects.get(&magnesium).map_or(0.0, |o| o.mass);
        println!("au plus {hottest:.0?} K, reste {left:.3} kg de magnésium");
        assert!(lit && left < 0.5 * 0.375);
        assert_eq!(scene.objects[&steel].mass, first);
        // Le magnésium bout à 1 363 K : la flamme et le chalumeau ensemble le dépassent à peine.
        assert!(hottest[0] < 1400.0 && hottest[1] > 700.0);
    }

    /// La matière d'une molécule, assemblée comme dans la scène `molecule` : chaque atome
    /// `(symbole, charge, parent, ordre)` s'accroche à un précédent ; `rings` ferme les
    /// cycles.
    fn invent(atoms: &[(&str, i32, usize, u32)], rings: &[(usize, usize, u32)]) -> Created {
        use physics_molecular::{Element, Molecule, relax};
        let mut molecule = Molecule::new();
        for (k, &(symbol, charge, parent, order)) in atoms.iter().enumerate() {
            let element = Element::find(symbol).expect("élément");
            let i = if k == 0 {
                molecule.add(element)
            } else {
                molecule.attach(parent, element, order)
            };
            let i = i.expect("liaison permise");
            if charge != 0 {
                molecule.set_charge(i, charge).expect("charge permise");
            }
        }
        for &(a, b, order) in rings {
            molecule.bond(a, b, order).expect("cycle permis");
        }
        molecule.fill_hydrogens().expect("hydrogènes");
        relax(&mut molecule);
        let folder = std::env::temp_dir().join(format!("spage-monde-{}", std::process::id()));
        creations::create(&folder, &molecule).expect("une matière ou un liquide")
    }

    /// Chalumeau tenu `seconds` sur la pièce.
    fn torched(scene: &mut Scene, id: PartId, seconds: f64) {
        for step in 0..(seconds / TIME_STEP) as u32 {
            if step.is_multiple_of(200) && scene.objects.contains_key(&id) {
                scene.heat(id, None);
            }
            scene.step().unwrap();
        }
    }

    #[test]
    fn a_created_alloy_melts_under_the_torch() {
        let Created::Solid(tin) = invent(&[("Sn", 0, 0, 1), ("Sn", 0, 0, 1)], &[]) else {
            panic!("solide attendu");
        };
        let mut scene = Scene::new(Kind::Site).unwrap();
        let bar = put(&mut scene, tin.name, [0.0, 0.0, 0.05], [0.1; 3]);
        let first = scene.objects[&bar].mass;
        torched(&mut scene, bar, 30.0);
        let left = scene.objects.get(&bar).map_or(0.0, |o| o.mass);
        println!("étain créé : {left:.3} kg restent sur {first:.3}");
        assert!(left < 0.9 * first);
    }

    /// Le 1,3,5-trinitrobenzène détone ; la pièce d'acier voisine reçoit le souffle.
    #[test]
    fn a_created_explosive_detonates_when_heated() {
        let mut atoms = vec![("C", 0, 0, 1)];
        for i in 1..6 {
            atoms.push(("C", 0, i - 1, if i % 2 == 0 { 2 } else { 1 }));
        }
        // Un groupe nitro un carbone sur deux : N+ lié à un O double et à un O-.
        for k in 0..3 {
            let n = atoms.len();
            atoms.extend([("N", 1, 2 * k, 1), ("O", 0, n, 2), ("O", -1, n, 1)]);
        }
        let Created::Solid(explosive) = invent(&atoms, &[(5, 0, 2)]) else {
            panic!("solide attendu");
        };
        assert!(creations::fate(explosive.name).blast.is_some());
        let mut scene = Scene::new(Kind::Site).unwrap();
        let charge = put(&mut scene, explosive.name, [0.0, 0.0, 0.05], [0.1; 3]);
        put(&mut scene, "ACIER CR-MO", [0.4, 0.0, 0.05], [0.1; 3]);
        torched(&mut scene, charge, 30.0);
        assert!(!scene.objects.contains_key(&charge));
        println!("{:?} {:?}", scene.view().notes(), scene.broken);
        assert!(
            scene
                .broken
                .as_ref()
                .is_some_and(|t| t.contains("BAR AU PLUS"))
        );
    }

    /// Une molécule organique solide brûle : elle prend feu au chalumeau et perd sa masse.
    #[test]
    fn a_created_fuel_catches_fire() {
        // Glycine : H2N-CH2-COOH.
        let atoms = [
            ("N", 0, 0, 1),
            ("C", 0, 0, 1),
            ("C", 0, 1, 1),
            ("O", 0, 2, 2),
            ("O", 0, 2, 1),
        ];
        let Created::Solid(fuel) = invent(&atoms, &[]) else {
            panic!("solide attendu");
        };
        let mut scene = Scene::new(Kind::Site).unwrap();
        let bar = put(&mut scene, fuel.name, [0.0, 0.0, 0.05], [0.1; 3]);
        let first = scene.objects[&bar].mass;
        let mut power: f64 = 0.0;
        for step in 0..(20.0 / TIME_STEP) as u32 {
            if step.is_multiple_of(200) && scene.objects.contains_key(&bar) {
                scene.heat(bar, None);
            }
            scene.step().unwrap();
            power = power.max(scene.fire.as_ref().map_or(0.0, Fires::power));
        }
        let left = scene.objects.get(&bar).map_or(0.0, |o| o.mass);
        println!("glycine : {power:.0} W au plus, {left:.3} kg sur {first:.3}");
        assert!(power > 0.0 && left < 0.95 * first);
    }

    /// L'éthanol se verse : la nappe a sa densité et ne mouille pas.
    #[test]
    fn a_created_liquid_pours_from_the_hose() {
        let atoms = [("C", 0, 0, 1), ("C", 0, 0, 1), ("O", 0, 1, 1)];
        let Created::Liquid(ethanol) = invent(&atoms, &[]) else {
            panic!("liquide attendu");
        };
        assert!(!ethanol.water && (600.0..1000.0).contains(&ethanol.density));
        let mut scene = Scene::new(Kind::Site).unwrap();
        let pan = put(&mut scene, "PIN", [0.0, 0.0, 0.05], [0.1; 3]);
        scene.fill_hose(ethanol);
        let jet = Some((DVec3::new(-2.0, 0.0, 1.0), DVec3::new(0.9, 0.0, -0.436)));
        for _ in 0..(3.0 / TIME_STEP) as u32 {
            scene.hose(jet);
            scene.step().unwrap();
        }
        assert_eq!(scene.flood.as_ref().map(Flood::liquid), Some(ethanol));
        assert!(scene.near(pan).is_none_or(|near| near.wet.is_none()));
        // Revenir à l'eau assèche la nappe et repart avec elle.
        scene.fill_hose(Poured::WATER);
        scene.hose(jet);
        assert_eq!(scene.flood.as_ref().map(Flood::liquid), Some(Poured::WATER));
    }

    /// Un peu d'eau attise le magnésium en feu ; une lance d'incendie l'éteint.
    #[test]
    fn a_hose_puts_out_burning_magnesium() {
        let mut scene = Scene::new(Kind::Site).unwrap();
        let bar = put(&mut scene, "MAGNESIUM", [0.0, 0.0, 0.05], [0.1; 3]);
        let burning =
            |scene: &Scene| (scene.view().notes().iter()).any(|l| l.starts_with("MAGNESIUM BRULE"));
        for step in 0..(40.0 / TIME_STEP) as u32 {
            if step.is_multiple_of(200) && !burning(&scene) {
                scene.heat(bar, None);
            }
            scene.step().unwrap();
            if burning(&scene) {
                break;
            }
        }
        assert!(burning(&scene));
        // La lance suit la pièce, que l'eau pousse.
        for _ in 0..(6.0 / TIME_STEP) as u32 {
            let at = scene.placed(bar).unwrap().0;
            scene.hose(Some(look(at + DVec3::new(-0.8, 0.0, 1.8), at)));
            scene.step().unwrap();
        }
        println!("{:?}", scene.view().notes());
        assert!(!burning(&scene));
    }

    #[test]
    fn fire_and_explosions_are_saved_with_the_scenario() {
        let mut scene = Scene::new(Kind::Site).unwrap();
        let (eye, toward) = look(DVec3::new(-1.0, 0.0, 1.0), DVec3::new(1.4, 0.0, 0.2));
        scene.torch(eye, toward);
        assert!(scene.explode(eye, toward).unwrap());
        let ops = scene.scenario(Precision::default()).ops;
        assert!(matches!(ops[..], [Op::Torch(0, _), Op::Burst(_)]));
        let again = Scene::from_scenario(&scene.scenario(Precision::default())).unwrap();
        assert!(again.fire.is_some() && again.bursts.len() == 1);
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
    pub(super) fn look_at(target: DVec3) -> (DVec3, DVec3) {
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
    fn a_waiting_piece_slides_along_its_surface() {
        let mut scene = Scene::new(Kind::Site).unwrap();
        let cube = Brush {
            snap: false,
            ..Brush::default()
        };
        let first = DVec3::new(-3.0, 0.0, 0.0);
        place(&mut scene, &cube, first, Fixing::Resting);
        // Sur le dessus : à droite, puis vers le fond, le regard allant vers `+y`.
        let (eye, forward) = look_at(DVec3::new(-3.0, 0.0, 0.401));
        let mut pending = scene.prepare(&cube, eye, forward).unwrap().unwrap();
        pending.prefer(Fixing::Glue);
        let start = pending.position;
        let (pending, moved) = scene.nudge(pending, forward, 0.01, 0.001);
        let step = pending.position - start;
        assert!(moved && (step - DVec3::new(0.01, 0.001, 0.0)).length() < 1e-12);
        assert_eq!(pending.fixing(), Fixing::Glue);
        // Hors du bloc, elle n'a plus rien à quoi se coller.
        let (pending, moved) = scene.nudge(pending, forward, 1.0, 0.0);
        assert!(moved && !pending.has_choice());

        // Contre le flanc : à droite et en haut ; le sol arrête la descente.
        let forward = DVec3::new(0.3, 1.0, 0.0).normalize();
        let eye = DVec3::new(-3.0, -0.2, 0.202) - forward * 2.0;
        let pending = scene.prepare(&cube, eye, forward).unwrap().unwrap();
        let start = pending.position;
        let (pending, moved) = scene.nudge(pending, forward, 0.01, 0.02);
        let step = pending.position - start;
        assert!(moved && (step - DVec3::new(0.01, 0.0, 0.02)).length() < 1e-12);
        let before = pending.position;
        let (pending, moved) = scene.nudge(pending, forward, 0.0, -0.1);
        assert!(!moved && pending.position == before);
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

    /// Appuyé contre un mur percé, le joueur, ou une boule au sol, ne garde pas la
    /// construction éveillée.
    #[test]
    fn a_pierced_wall_sleeps_beside_the_player_and_a_ball() {
        let mut scene = Scene::new(Kind::Site).unwrap();
        let slab = Brush {
            material: Material::named("BETON").unwrap(),
            size: DVec3::new(6.0, 6.0, 0.5),
            snap: false,
            ..Brush::default()
        };
        let wall = Brush {
            size: DVec3::new(6.0, 0.5, 3.0),
            ..slab
        };
        let middle = DVec3::new(0.0, 20.0, 0.25);
        for (brush, at) in [(slab, middle), (wall, middle + DVec3::new(0.0, 2.7, 1.75))] {
            let pending = scene.pending(brush, brush.model().unwrap(), at);
            scene.confirm(pending).unwrap();
        }
        let hole = Brush {
            size: DVec3::splat(1.0),
            ..slab
        };
        for x in [-1.5, 1.5] {
            let eye = DVec3::new(x, 20.0, 2.0);
            assert_eq!(scene.drill(&hole, eye, DVec3::Y).unwrap(), Ok(()));
        }
        assert_eq!(scene.rubble, 0, "percer n'est pas casser");
        let ids: Vec<PartId> = scene.objects.keys().copied().collect();
        let built = |scene: &Scene| {
            let mut ids = ids.iter().filter(|id| scene.objects[id].brush.is_some());
            ids.all(|&id| scene.structures.asleep(&scene.simulation, id))
        };
        let eye = DVec3::new(0.0, 21.0, 2.1);
        scene.set_player(Some(eye)).unwrap();
        run(&mut scene, 240);
        assert!(built(&scene));
        scene.steer(eye + DVec3::Y * 2.0);
        run(&mut scene, 240);
        assert!(scene.view().player().unwrap().1, "le joueur touche le mur");
        assert!(built(&scene));
        scene
            .ball(DVec3::new(0.0, 18.0, 0.66), DVec3::ZERO)
            .unwrap();
        run(&mut scene, 240);
        assert!(built(&scene));
    }

    /// Pose un pavé face au joueur, fixé ainsi ; rend sa pièce.
    fn wall(scene: &mut Scene, name: &str, size: [f64; 3], fixing: Fixing) -> PartId {
        let brush = Brush {
            material: Material::named(name).unwrap(),
            size: DVec3::from_array(size),
            snap: false,
            ..Brush::default()
        };
        let at = DVec3::new(0.0, 20.0, 0.5 * size[2]);
        let mut pending = scene.pending(brush, brush.model().unwrap(), at);
        pending.prefer(fixing);
        scene.confirm(pending).unwrap();
        *scene.objects.keys().last().unwrap()
    }

    /// Un mur plus mince qu'une maille d'air arrête l'onde ; une grande pièce est touchée
    /// loin de son centre.
    #[test]
    fn an_explosion_breaks_a_thin_wall_and_spares_a_thick_slab() {
        for (name, size, breaks) in [
            ("BRIQUE", [3.0, 0.2, 2.5], true),
            ("VERRE", [3.0, 0.02, 2.5], true),
            ("BRIQUE", [12.0, 0.2, 2.5], true),
            ("MARBRE", [5.0, 5.0, 0.5], false),
        ] {
            let mut scene = Scene::new(Kind::Site).unwrap();
            wall(&mut scene, name, size, Fixing::Anchor);
            run(&mut scene, 10);
            let before = scene.len();
            let side = if size[0] > 10.0 { 5.0 } else { 0.0 };
            let target = DVec3::new(side, 20.0 - 0.5 * size[1], 0.5 * size[2]);
            let (eye, toward) = look(target - DVec3::Y * 5.0, target);
            assert!(scene.explode(eye, toward).unwrap());
            run(&mut scene, 60);
            println!("{name} {size:?} : {before} puis {}", scene.len());
            assert_eq!(scene.len() > before, breaks, "{name} {size:?}");
        }
    }

    #[test]
    fn the_torch_heats_only_where_it_aims_on_a_large_piece() {
        for name in ["MARBRE", "PIN"] {
            let mut scene = Scene::new(Kind::Site).unwrap();
            let id = wall(&mut scene, name, [5.0, 0.3, 4.0], Fixing::Anchor);
            let target = DVec3::new(1.5, 19.85, 1.0);
            let (eye, toward) = look(target - DVec3::Y * 4.0, target);
            for k in 0..480 {
                if k % 30 == 0 {
                    assert_eq!(scene.torch(eye, toward), "CHALUMEAU");
                }
                scene.step().unwrap();
            }
            let fire = scene.fire.as_ref().unwrap();
            let (at, hot) = fire.spot(id).unwrap();
            let whole = fire.surface(id).unwrap();
            println!("{name} : {hot:.0} K à l'endroit visé, {whole:.0} K ailleurs");
            assert!(at.distance(target) < 0.01);
            assert!(hot > if name == "PIN" { 600.0 } else { 900.0 } && whole < 330.0);
            assert!(scene.view().drawn(false).any(|d| {
                d.visual.mesh == Mesh::Cylinder && d.position.distance(target) < 0.01
            }));
        }
    }

    #[test]
    fn the_jet_lands_where_it_aims() {
        for target in [
            DVec3::new(-3.0, 20.0, 0.0),
            DVec3::new(-1.0, 25.0, 0.0),
            DVec3::new(-6.0, 15.5, 0.0),
        ] {
            let mut scene = Scene::new(Kind::Site).unwrap();
            let (eye, toward) = look(DVec3::new(-3.0, 17.0, 1.8), target);
            scene.hose(Some((eye, toward)));
            let (mut x, launched) = scene.hose.unwrap();
            let mut v = 10.0 * launched;
            while x.z > 0.0 {
                v += GRAVITY * 1e-4;
                x += v * 1e-4;
            }
            println!("visé {target}, tombe en {x}");
            assert!(x.distance(target) < 0.03);
        }
    }

    /// L'eau arrive au point visé de la surface d'un bassin, et le calcul tient à tout angle.
    #[test]
    fn the_jet_lands_where_it_aims_in_a_tank() {
        for [x, y] in [[0.3, 0.0], [0.8, 0.0], [0.5, 0.4], [0.4, -0.5]] {
            let mut scene = Scene::new(Kind::Water).unwrap();
            run(&mut scene, 30);
            let start = scene.tank.as_ref().unwrap().volume();
            let target = DVec3::new(x, y, scene.tank.as_ref().unwrap().level().z);
            let jet = look(DVec3::new(-2.5, 0.0, 3.0), target);
            scene.hose(Some(jet));
            let (mut at, launched) = scene.hose.unwrap();
            let mut v = 10.0 * launched;
            while at.z > target.z {
                v += GRAVITY * 1e-4;
                at += v * 1e-4;
            }
            assert!(at.distance(target) < 0.03, "visé {target}, tombe en {at}");
            for _ in 0..240 {
                scene.hose(Some(jet));
                scene.step().unwrap();
            }
            assert_eq!(scene.take_broken(), None, "visé {target}");
            let given = scene.flood.as_ref().unwrap().given();
            let gained = scene.tank.as_ref().unwrap().volume() - start;
            println!("visé {target} : entré {given:.4} m³, gagné {gained:.4}");
            assert!(given > 0.0 && (gained / given - 1.0).abs() < 0.05);
        }
    }

    #[test]
    fn a_sealed_piece_counts_as_fixed_and_a_laid_one_falls_asleep() {
        for (fixing, expected) in [(Fixing::Anchor, (1, 1)), (Fixing::Resting, (0, 2))] {
            let mut scene = Scene::new(Kind::Site).unwrap();
            wall(&mut scene, "MARBRE", [5.0, 5.0, 0.5], fixing);
            run(&mut scene, 240);
            let view = scene.view();
            assert_eq!((view.fixed(), view.asleep()), expected);
        }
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
        // L'aimant, lui, la colle contre le bloc, là où l'aperçu la montre.
        let brush = Brush {
            magnet: true,
            ..brush
        };
        let near = scene.prepare(&brush, eye, direction).unwrap().unwrap();
        assert_eq!(near.contacts.len(), 2);
        let shown = scene.view().preview(&brush, eye, direction).unwrap();
        assert_eq!(shown.position, near.position);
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
