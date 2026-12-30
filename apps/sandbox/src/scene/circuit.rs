//! Le courant dans les pièces posées, dans toutes les scènes. Rien ne relie les pièces entre
//! elles que leurs contacts : une pièce de `BATTERIE` ou un aimant qui bouge poussent le
//! courant, les métaux qui se touchent le conduisent et chauffent, l'eau en laisse passer un
//! peu, le reste isole. Voir `.agents/knowledge/physics/electromagnetism/circuits.md`.

use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use engine_core::{DQuat, DVec3, Shape, SimulationError};
use physics_electromagnetism::{
    Battery, Bit, Block, Branch, Channel, Conductor, Diode, ElectricError, Flow, Inertia, MU_0,
    Port, Response, Semiconductor, Shock, Slab, Transistor, bits, body_resistance, consistent,
    constriction, contact_voltage, entering, field_of, gain, heat_conductance, injected, linkage,
    shock, solve, solve_junctions, solve_slowly, swept, vector_potential,
};
use physics_fluids::Panels;
use physics_structures::{Fixing, Material, PartId, Support, Touch};

use super::chip::{self, CELLS, PINS, Pin, Processor};
use super::magnetism::SPREAD;
use super::water::Liquid;
use super::{
    AMBIENT, Drawn, Fires, Mesh, Object, Scene, TIME_STEP, Visual, bounds, burst, compute,
};
use crate::build::{Brush, Form, model};

/// La matière qui pousse le courant, le long du plus grand côté de la pièce.
pub const BATTERY: &str = "BATTERIE";
/// Le sel qui rend l'eau conductrice, et sa masse molaire en kg/mol.
const SALT: &str = "SEL GEMME";
const SALT_MOLE: f64 = 0.058_44;
/// Vitesse (m/s) où l'eau du bassin ronge le sel : bien plus vite qu'en vrai.
const DISSOLVING: f64 = 5e-3;
/// Conductivité de l'eau du robinet, en S/m.
const TAP_WATER: f64 = 0.05;
/// Tension (V) que l'eau prend à chaque électrode pour se décomposer : 1,23 V pour deux.
const SPLITTING: f64 = 0.615;
/// Rayon (m) d'une borne de batterie nue dans l'eau.
const POLE_RADIUS: f64 = 0.01;
/// Métaux proches d'un aimant au-delà desquels chacun a moins de mailles.
const CROWD: usize = 12;
/// Pas entre deux calculs des courants, et entre deux recherches des contacts.
const EVERY: u64 = 12;
/// Déplacement (m) et rotation (rad) à partir desquels les contacts sont cherchés à nouveau.
const MOVED: f64 = 5e-4;
/// Force d'un boulon ou d'un clou sur son contact, en N : ordre de grandeur.
const CLAMPED: f64 = 5e3;
/// Force la plus petite d'un contact, en N.
const LIGHTEST: f64 = 0.1;
/// Part du pas courant dans la force lissée d'un contact.
const SMOOTHING: f64 = 0.1;
/// Dureté d'un métal, en résistances à la traction (Tabor).
const HARDNESS: f64 = 3.0;
/// Distance (m) sous laquelle un contact n'a pas bougé, et épaisseur du bout d'une batterie qui
/// sert de borne.
const SAME: f64 = 1e-3;
const POLE: f64 = 5e-3;
/// Résistance (Ω) d'une soudure ou d'un appui au même point : presque rien.
const JOINED: f64 = 1e-9;
/// Marge (m) où une pièce qui bouge peut changer les contacts d'une autre.
const GRAZING: f64 = 5e-3;
/// Courant (A) sous lequel rien ne passe.
const NOTHING: f64 = 1e-3;
/// Échange avec l'air (W/(m²·K)) et émissivité, comme pour le feu.
const TO_AIR: f64 = 15.0;
const EMISSIVITY: f64 = 0.9;
const STEFAN: f64 = 5.670_374e-8;
/// Écart entre deux électrons dessinés, en m.
const SPACING: f64 = 0.09;
/// Temps pendant lequel une secousse ou une étincelle reste affichée, en s.
const REMEMBERED: f64 = 3.0;
/// Temps où l'éclair d'une étincelle se voit, en s, et énergie (J) de la plus faible.
const FLASH: f64 = 0.25;
const FAINT: f64 = 1e-3;
/// Distance (m) où une étincelle allume un combustible.
const KINDLING: f64 = 0.1;
/// Distance où deux chemins sont chacun un seul bout de courant, en fois leurs rayons.
const LUMPED: f64 = 2.0;
/// Part dont un courant doit changer pour que son inertie compte.
const SUDDEN: f64 = 0.02;
/// Part dont le chemin d'un courant constant peut se déplacer avant que son flux soit refait.
const DRIFTED: f64 = 0.1;
/// Volumes où le courant d'une pièce est rangé pour son inductance, au plus.
const BINS: f64 = 36.0;
/// Blocs de fer, au plus, dont la réponse au courant est calculée.
const CORE: usize = 80;
/// Distance (m) où un fort courant peut en faire naître un autre, et pas où elle est retenue.
const COUPLED: f64 = 0.12;
const COUPLING: u64 = 240;
/// Courant (A) à partir duquel il en fait naître un autre à côté.
const INDUCING: f64 = 10.0;
/// Courant (A) sous lequel les tourbillons d'une pièce isolée sont éteints.
const WHIRLING: f64 = 1.0;
/// Côté du cube de même potentiel en son centre qu'une plaque carrée de côté 1 : 2,38 / 3,53.
const FLAT: f64 = 0.675;
/// Résistance (Ω) d'un arc éteint, et tours au plus pour trouver son courant.
const CUT: f64 = 1e12;
const ARC_TURNS: usize = 60;
/// Ce qu'un arc demande de plus par mètre d'écart, en V/m.
const ARC_COLUMN: f64 = 1.2e3;
/// Champ (V/m) qui perce un oxyde : 10⁷ à 10⁸ selon l'oxyde ; la rouille, poreuse, au plus bas.
const PIERCING: f64 = 1e7;
/// Épaisseur de rouille par épaisseur de métal mangé (Pilling et Bedworth, environ 2).
const SWELLING: f64 = 2.0;
/// Part de sa vitesse propre au-delà de laquelle un métal balayé chasse le champ : 3 % de force.
const SWEPT: f64 = 0.2;
/// Mailles au plus de ce calcul, qui croît comme leur carré : les pièces les plus rapides d'abord.
const SWEPT_CELLS: usize = 600;
/// Conductivité thermique d'un semi-conducteur (W/(m·K)), celle du silicium.
const SILICON_HEAT: f64 = 148.0;
/// Résistance d'une face métallisée sur un semi-conducteur (Ω·m²), soit 1 mΩ·cm².
const METALLIZED: f64 = 1e-7;
/// Épaisseur (m) au plus d'une base pour que le courant la traverse : à l'échelle du jeu.
const BASE: f64 = 0.012;
/// Isolants d'une grille.
const INSULATORS: [&str; 3] = ["VERRE", "BOROSILICATE", "SILICE FONDUE"];
/// Grille : mobilités en surface (m²/(V·s)), capacité d'un oxyde de 20 nm (F/m²), longueur de
/// canal d'un transistor de puissance (m) et seuil (V). Comme pour la cellule, la plaque posée
/// est prise aussi mince que dans une vraie puce.
const ELECTRONS: f64 = 0.06;
const HOLES: f64 = 0.025;
const OXIDE: f64 = 1.73e-3;
const CHANNEL: f64 = 1e-5;
const THRESHOLD: f64 = 2.0;
/// Puissance lumineuse (W) sous laquelle une DEL n'éclaire rien.
const DARK: f64 = 0.01;
/// Plein soleil (W/m²), et part de la lumière reçue qu'un cristal garde en chaleur ou en
/// courant.
const SUNSHINE: f64 = 1000.0;
const ABSORBED: f64 = 0.9;
/// Nœuds d'une puce : les broches, puis son `+` et son `−`.
const CHIP_NODES: usize = PINS + 2;
const VCC: usize = PINS;
const GND: usize = PINS + 1;
/// Distance (m) à une face où un contact est sur la borne d'une puce.
const FACE: f64 = 0.003;
/// Alimentation d'une puce (V), comme un circuit CMOS de la série 4000, et sa consommation (Ω).
const LEAST: f64 = 3.0;
const MOST: f64 = 16.0;
const SUPPLY: f64 = 1000.0;
/// Résistance d'une sortie, et d'une entrée vers le `−` (Ω).
const DRIVER: f64 = 25.0;
const LEAKAGE: f64 = 1e6;
/// Mémoire interne d'un microcontrôleur, en cases.
const OWN: usize = 256;
const RAM: &str = "MEMOIRE RAM";
const FLASH_CHIP: &str = "MEMOIRE FLASH";
/// Capacité par volume d'un condensateur électrolytique (F/m³), et sa résistance série (Ω).
const FARADS: f64 = 500.0;
const SERIES: f64 = 0.1;
/// Morceaux au plus d'une longue soudure près d'un aimant : les courants y tournent.
const SEAMS: f64 = 24.0;

/// Une pièce traversée.
pub(super) struct Bar {
    name: &'static str,
    /// Une puce ou un condensateur.
    item: Option<Item>,
    /// Aucun pour une batterie.
    pub(super) metal: Option<Conductor>,
    /// Sa matière dopée, et vrai si elle est de type P.
    doped: Option<(Semiconductor, bool)>,
    /// Direction du plus grand côté et milieu, dans son repère.
    axis: DVec3,
    middle: DVec3,
    pub(super) size: DVec3,
    /// Part pleine de sa boîte, et sa surface si elle ne la remplit pas.
    fill: f64,
    round: Option<Arc<Panels>>,
    /// Sa forme, dont `round` et `surface` viennent.
    shape: Arc<dyn Shape>,
    /// Surface (m²) et masse (kg).
    surface: f64,
    pub(super) mass: f64,
    hardness: f64,
    pub(super) pose: (DVec3, DQuat),
    /// Chaleur de fusion déjà reçue, en J.
    melted: f64,
    /// Chaleur produite, en W, et courant le plus fort, en A.
    pub(super) power: f64,
    pub(super) current: f64,
    /// Température de sa surface, en K.
    heat: f64,
    /// Ses contacts, et par où le courant passe de l'un à l'autre ; rien pour une batterie.
    ports: Vec<Port>,
    pub(super) block: Option<Block>,
    failed: Option<ElectricError>,
    /// Numéro de `block`, jamais réutilisé.
    pub(super) stamp: u64,
    /// Courant fois longueur de chaque maille (A·m), dans son repère.
    pub(super) flows: Vec<DVec3>,
    /// Potentiel de chaque contact ou borne, en V, et partie du réseau où il est.
    volts: Vec<f64>,
    island: usize,
}

impl Bar {
    /// `old` : la même pièce au calcul d'avant, dont la surface ne sera pas refaite.
    fn new(object: &Object, pose: (DVec3, DQuat), old: Option<&Self>) -> Option<Self> {
        let material = object.visual.material?;
        let metal = metal(material);
        let item = Item::named(material.name);
        if metal.is_none() && material.name != BATTERY && item.is_none() {
            return None;
        }
        let (low, high) = bounds(&*object.shape, DVec3::ZERO, DQuat::IDENTITY);
        let size = high - low;
        let axis = if size.x >= size.y && size.x >= size.z {
            DVec3::X
        } else if size.y >= size.z {
            DVec3::Y
        } else {
            DVec3::Z
        };
        let fill = (object.volume / (size.x * size.y * size.z)).min(1.0);
        let (surface, round) = match old {
            Some(old) if Arc::ptr_eq(&old.shape, &object.shape) => (old.surface, old.round.clone()),
            _ => {
                let panels = burst::panels(&*object.shape);
                (panels.area(), (fill < 0.98).then(|| Arc::new(panels)))
            }
        };
        Some(Self {
            name: material.name,
            metal,
            item,
            doped: Semiconductor::doped(material.name),
            axis,
            middle: 0.5 * (low + high),
            size,
            fill,
            surface,
            round,
            shape: object.shape.clone(),
            mass: object.mass,
            hardness: HARDNESS * material.strength.tension,
            pose,
            melted: 0.0,
            power: 0.0,
            current: 0.0,
            heat: AMBIENT,
            ports: Vec::new(),
            block: None,
            failed: None,
            stamp: 0,
            flows: Vec::new(),
            volts: Vec::new(),
            island: 0,
        })
    }

    fn length(&self) -> f64 {
        self.size.dot(self.axis)
    }

    /// Section moyenne en travers de son plus grand côté, en m².
    fn section(&self) -> f64 {
        self.fill * self.size.x * self.size.y * self.size.z / self.length()
    }

    /// Un point du monde, depuis son milieu et dans son repère.
    fn local(&self, x: DVec3) -> DVec3 {
        self.pose.1.inverse() * (x - self.pose.0) - self.middle
    }

    /// Un point de son repère, depuis son milieu, dans le monde.
    pub(super) fn world(&self, x: DVec3) -> DVec3 {
        self.pose.0 + self.pose.1 * (self.middle + x)
    }

    /// Le chemin d'un ampère qui entre par chaque nœud et ressort par le premier, en bouts de
    /// conducteur dans le monde. Une batterie est droite, d'un bout à l'autre.
    fn paths(&self) -> Result<Vec<Vec<Bit>>, ElectricError> {
        let (cells, patterns): (Vec<(DVec3, DVec3)>, Vec<Vec<DVec3>>) = match &self.block {
            Some(block) if block.sizes().len() == block.centers().len() => {
                let cells = block.centers().iter().copied();
                (
                    cells.zip(block.sizes().iter().copied()).collect(),
                    block.patterns()?,
                )
            }
            _ => (
                vec![(DVec3::ZERO, self.size)],
                vec![vec![DVec3::ZERO], vec![-self.length() * self.axis]],
            ),
        };
        Ok(self.laid(&cells, &patterns))
    }

    /// Le courant de la pièce, en bouts de conducteur dans le monde.
    pub(super) fn bits(&self) -> Vec<Bit> {
        let Some(block) = &self.block else {
            return Vec::new();
        };
        let cells = block.centers().iter().copied();
        let cells: Vec<_> = cells.zip(block.sizes().iter().copied()).collect();
        self.laid(&cells, std::slice::from_ref(&self.flows))
            .pop()
            .unwrap_or_default()
    }

    /// Range chaque courant de `patterns`, connu maille par maille, en bouts de conducteur.
    fn laid(&self, cells: &[(DVec3, DVec3)], patterns: &[Vec<DVec3>]) -> Vec<Vec<Bit>> {
        // Des volumes presque cubiques, en nombre limité : le courant y est rangé.
        let mut side = self.size.min_element().max(self.size.max_element() / 12.0);
        let count = |side: f64| (self.size / side).ceil();
        while count(side).element_product() > BINS {
            side *= 1.2;
        }
        let n = count(side);
        let wide = self.size / n;
        let shared = |low: f64, high: f64, k: f64, wide: f64, half: f64| {
            let edge = k * wide - half;
            ((high.min(edge + wide) - low.max(edge)) / (high - low)).max(0.0)
        };
        let mut found = vec![Vec::new(); patterns.len()];
        for k in 0..n.element_product() as usize {
            let [nx, ny] = [n.x as usize, n.y as usize];
            let at = DVec3::new((k % nx) as f64, (k / nx % ny) as f64, (k / nx / ny) as f64);
            let shares: Vec<f64> = (cells.iter())
                .map(|(center, size)| {
                    let (low, high) = (*center - 0.5 * *size, *center + 0.5 * *size);
                    (0..3)
                        .map(|a| shared(low[a], high[a], at[a], wide[a], 0.5 * self.size[a]))
                        .product()
                })
                .collect();
            let middle = (at + 0.5) * wide - 0.5 * self.size;
            for (path, pattern) in found.iter_mut().zip(patterns) {
                let flow: DVec3 = pattern.iter().zip(&shares).map(|(j, s)| *j * *s).sum();
                if flow.length() > 1e-9 * self.length() {
                    let flow = self.pose.1 * flow;
                    bits(middle, wide, |x, side, share| {
                        path.push(Bit {
                            center: self.world(x),
                            flow: flow * share,
                            side,
                        });
                    });
                }
            }
        }
        found
    }

    /// Hauteur de son dessus au-dessus de son milieu.
    fn top(&self) -> f64 {
        let up = (self.pose.1.inverse() * DVec3::Z).abs();
        0.5 * up.dot(self.size)
    }

    /// Le contact de centre `center`, d'axes `axes` (le dernier sort de la pièce) et de
    /// demi-largeurs `half`.
    fn port(&self, center: DVec3, axes: [DVec3; 3], half: [f64; 2]) -> Port {
        let (mut low, mut high) = (DVec3::INFINITY, DVec3::NEG_INFINITY);
        for (s, t) in [(-1.0, -1.0), (-1.0, 1.0), (1.0, -1.0), (1.0, 1.0)] {
            let x = self.local(center + s * half[0] * axes[0] + t * half[1] * axes[1]);
            (low, high) = (low.min(x), high.max(x));
        }
        Port {
            normal: self.pose.1.inverse() * axes[2],
            low,
            high,
            area: 4.0 * half[0] * half[1],
        }
    }

    /// Nombre de nœuds : un par contact, ou les deux bornes d'une batterie.
    fn nodes(&self) -> usize {
        match self.item {
            _ if self.metal.is_some() => self.ports.len(),
            Some(Item::Microcontroller | Item::Microprocessor) => CHIP_NODES,
            _ => 2,
        }
    }

    /// Borne d'un boîtier à la place `place` de son repère ; aucune là où il isole. Une
    /// batterie et un condensateur en ont deux, à leurs bouts. Une puce a son alimentation
    /// aux bouts et ses broches sur ses deux grands côtés, quatre de chaque.
    fn terminal(&self, place: DVec3) -> Option<usize> {
        let at = place - self.middle;
        let along = at.dot(self.axis);
        if !matches!(
            self.item,
            Some(Item::Microcontroller | Item::Microprocessor)
        ) {
            return (along.abs() >= 0.5 * self.length() - POLE).then_some(usize::from(along > 0.0));
        }
        if along.abs() >= 0.5 * self.length() - FACE {
            return Some(if along > 0.0 { VCC } else { GND });
        }
        // Le côté : la plus grande des deux autres directions.
        let others = (DVec3::ONE - self.axis.abs()) * self.size;
        let across = if others.y >= others.x && others.y >= others.z {
            DVec3::Y
        } else if others.x >= others.z {
            DVec3::X
        } else {
            DVec3::Z
        };
        let side = at.dot(across);
        if side.abs() < 0.5 * self.size.dot(across) - FACE {
            return None;
        }
        let rank = ((along / self.length() + 0.5) * 4.0)
            .floor()
            .clamp(0.0, 3.0) as usize;
        Some(rank + if side > 0.0 { 4 } else { 0 })
    }
}

/// Ce qu'une matière conduit : les métaux, sauf les aimants de ferrite, qui sont une céramique.
fn metal(material: &Material) -> Option<Conductor> {
    Conductor::measured(material.name)
        .or_else(|| (material.family.metallic()).then(Conductor::unknown_metal))
}

/// Contact entre deux pièces : le rang du contact, ou de la borne, sur chacune.
struct Link {
    parts: [PartId; 2],
    nodes: [usize; 2],
    /// Milieu, dans le repère de chacune.
    places: [DVec3; 2],
    area: f64,
    hold: Hold,
    /// Fois que le courant a élargi la tache, qui reste soudée ensuite.
    wider: f64,
    /// Résistance (Ω) et courant (A) au dernier calcul.
    resistance: f64,
    current: f64,
    /// Normale dans le monde, du premier vers le second.
    normal: DVec3,
    /// Vrai si sa jonction borde la base d'un transistor.
    amplifies: bool,
    /// Tension d'une jonction, du côté P au côté N (V), et sa part du plein soleil.
    volts: f64,
    sun: f64,
    /// Courant que la lumière des DEL y ferait passer, en A/m².
    lamp: f64,
    /// Lumière absorbée par la face N, en W.
    warmth: f64,
}

/// Les rangs, dans un contact, du côté P et du côté N, s'il fait une jonction.
fn junction(bars: &BTreeMap<PartId, Bar>, link: &Link) -> Option<(usize, usize)> {
    if matches!(link.hold, Hold::Arc(_)) {
        return None;
    }
    let [a, b] = link.parts.map(|id| bars.get(&id).and_then(|bar| bar.doped));
    match (a?.1, b?.1) {
        (true, false) => Some((0, 1)),
        (false, true) => Some((1, 0)),
        _ => None,
    }
}

/// Les bases minces : une pièce de silicium prise, par deux faces opposées et proches, entre
/// deux pièces du type contraire. Rend le rang de ses deux contacts, elle-même et son épaisseur.
fn bases(bars: &BTreeMap<PartId, Bar>, links: &[Link]) -> Vec<([usize; 2], PartId, f64)> {
    let silicon = |id: &PartId| {
        (bars.get(id).and_then(|bar| bar.doped)).is_some_and(|(s, _)| s.name() == "SILICIUM")
    };
    // Pour chaque pièce, ses jonctions : rang, normale sortante, et où.
    let mut faces: BTreeMap<PartId, Vec<(usize, DVec3, DVec3)>> = BTreeMap::new();
    for (rank, link) in links.iter().enumerate() {
        if junction(bars, link).is_none() || !link.parts.iter().all(silicon) {
            continue;
        }
        for k in 0..2 {
            let out = if k == 0 { link.normal } else { -link.normal };
            let place = bars[&link.parts[k]].world(link.places[k]);
            (faces.entry(link.parts[k]).or_default()).push((rank, out, place));
        }
    }
    let mut used = BTreeSet::new();
    let mut found = Vec::new();
    for (id, faces) in faces {
        for (i, &(a, normal, place)) in faces.iter().enumerate() {
            let other = faces[i + 1..].iter().find(|&&(b, out, at)| {
                !used.contains(&b)
                    && normal.dot(out) < -0.9
                    && (place - at).dot(normal).abs() <= BASE
            });
            if let Some(&(b, _, at)) = other
                && !used.contains(&a)
            {
                used.extend([a, b]);
                found.push(([a, b], id, (place - at).dot(normal).abs()));
            }
        }
    }
    found
}

/// Un transistor en service : son type, les courants (A) de la base et du
/// collecteur, et la tension (V) entre collecteur et émetteur.
pub(super) struct Amplifying {
    pub(super) npn: bool,
    /// Tension de la grille d'un transistor à effet de champ, devant sa source (V).
    pub(super) gate: Option<f64>,
    pub(super) drive: f64,
    pub(super) current: f64,
    pub(super) volts: f64,
    /// Vrai si les deux jonctions sont passantes : il est fermé autant qu'il peut.
    saturated: bool,
}

/// Une pièce qui est un composant.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Item {
    Microcontroller,
    Microprocessor,
    Capacitor,
}

impl Item {
    fn named(name: &str) -> Option<Self> {
        match name {
            "MICROCONTROLEUR" => Some(Self::Microcontroller),
            "MICROPROCESSEUR" => Some(Self::Microprocessor),
            "CONDENSATEUR" => Some(Self::Capacitor),
            _ => None,
        }
    }

    /// Instructions par seconde.
    fn clock(self) -> f64 {
        match self {
            Self::Microprocessor => 4e6,
            _ => 1e6,
        }
    }
}

/// L'état d'une puce posée.
#[derive(Default)]
struct ChipState {
    cpu: Processor,
    powered: bool,
    burnt: bool,
    supply: f64,
    /// Mémoire interne d'un microcontrôleur.
    own: Vec<f64>,
}

impl Bar {
    /// Capacité (F) d'un condensateur, d'après son volume.
    fn farads(&self) -> f64 {
        FARADS * self.fill * self.size.x * self.size.y * self.size.z
    }
}

/// Une grille : un métal isolé d'une base par une plaque mince.
struct Gate {
    body: PartId,
    metal: PartId,
    /// Aire (m²) de la base sous l'isolant.
    area: f64,
}

/// Ce qui éclaire, en plus du soleil.
struct Lamp {
    /// Les pièces qui rayonnent ; aucune pour une flamme.
    parts: [Option<PartId>; 2],
    place: DVec3,
    /// Puissance rayonnée (W) et surface d'où elle part (m²).
    power: f64,
    area: f64,
    light: Light,
}

/// La couleur d'une source.
#[derive(Clone, Copy)]
enum Light {
    /// Une DEL : des photons de sa largeur de bande.
    Line(Semiconductor),
    /// Un corps gris à cette température (K) : métal rouge ou flamme.
    Warm(f64),
}

/// Une jonction en service.
pub(super) struct Working {
    pub(super) parts: [PartId; 2],
    pub(super) matter: Semiconductor,
    pub(super) volts: f64,
    pub(super) current: f64,
    sun: f64,
    lamp: f64,
    amplifies: bool,
}

/// Une étincelle : où, son énergie (J) et son âge (s).
struct Spark {
    place: DVec3,
    energy: f64,
    age: f64,
}

/// Les résistances du réseau, sans source.
struct Passive {
    branches: Vec<Branch>,
    first: BTreeMap<PartId, usize>,
    conductivities: BTreeMap<PartId, f64>,
    count: usize,
}

/// Bouts de chemin confiés à un fil : le chemin d'un disque en compte cent fois plus que celui
/// d'une barre.
const STRIDE: usize = 32;

/// Flux (Wb) des courants de chaque source le long de son chemin, les longs chemins étant
/// partagés entre plusieurs fils. Le découpage est fixe : le résultat ne dépend pas des fils.
fn linkages(jobs: &[(&[Bit], &[Bit])]) -> Vec<f64> {
    let pieces: Vec<(usize, &[Bit])> = (jobs.iter().enumerate())
        .flat_map(|(job, (path, _))| path.chunks(STRIDE).map(move |piece| (job, piece)))
        .collect();
    let parts = compute().map_from(SPREAD, pieces.len(), |k| {
        let (job, piece) = pieces[k];
        linkage(piece, |x| vector_potential(jobs[job].1, x))
    });
    let mut found = vec![0.0; jobs.len()];
    for ((job, _), part) in pieces.iter().zip(parts) {
        found[*job] += part;
    }
    found
}

/// Ce qui donne au courant son inertie.
struct Coils {
    /// Chemin d'un ampère entré par chaque nœud, et inductances entre ces chemins (H).
    paths: Vec<Vec<Bit>>,
    matrix: Vec<f64>,
    spans: Vec<Span>,
}

/// Les nœuds d'une pièce, et ce dont dépendent ses chemins.
#[derive(Clone, Copy)]
struct Span {
    part: PartId,
    stamp: u64,
    pose: (DVec3, DQuat),
    start: usize,
    nodes: usize,
}

impl Span {
    /// Vrai si les chemins de la pièce n'ont pas changé.
    fn same(&self, old: &Self) -> bool {
        self.part == old.part
            && self.stamp == old.stamp
            && self.nodes == old.nodes
            && self.pose.0.distance(old.pose.0) < MOVED
            && self.pose.1.angle_between(old.pose.1) < MOVED
    }
}

/// Un chemin réduit à un bout de courant, en son milieu, et le rayon qui le contient (m).
fn lump(path: &[Bit]) -> (Bit, f64) {
    let center = path.iter().map(|bit| bit.center).sum::<DVec3>() / path.len().max(1) as f64;
    let wide = (path.iter())
        .map(|bit| bit.center.distance(center) + bit.side)
        .fold(0.0, f64::max);
    let flow = path.iter().map(|bit| bit.flow).sum();
    let side = path.first().map_or(1.0, |bit| bit.side);
    (Bit { center, flow, side }, wide)
}

impl Coils {
    /// Les chemins des pièces, repris de `old` pour celles qui n'ont pas bougé, avec leurs
    /// inductances. Rend aussi, pour chaque nœud, son rang d'alors.
    fn new(
        bars: &BTreeMap<PartId, Bar>,
        nodes: usize,
        old: Option<&Self>,
    ) -> Result<(Self, Vec<Option<usize>>), ElectricError> {
        let mut spans = Vec::with_capacity(bars.len());
        let mut paths: Vec<Vec<Bit>> = Vec::with_capacity(nodes);
        let mut kept = Vec::with_capacity(nodes);
        for (&part, bar) in bars {
            let span = Span {
                part,
                stamp: bar.stamp,
                pose: bar.pose,
                start: paths.len(),
                nodes: bar.nodes(),
            };
            spans.push(span);
            let before = old.and_then(|old| {
                let found = old.spans.iter().find(|before| span.same(before))?;
                Some((old, found.start))
            });
            if let Some((old, start)) = before {
                paths.extend_from_slice(&old.paths[start..start + span.nodes]);
                kept.extend((start..start + span.nodes).map(Some));
            } else {
                if span.nodes > 1 {
                    paths.extend(bar.paths()?);
                }
                paths.resize(span.start + span.nodes, Vec::new());
                kept.resize(paths.len(), None);
            }
        }
        // Le dernier nœud est l'eau, dont le courant s'étale.
        paths.resize(nodes, Vec::new());
        kept.resize(nodes, None);
        // Un chemin vu de loin est un seul bout de courant.
        let lumps: Vec<(Bit, f64)> = paths.iter().map(|path| lump(path)).collect();
        let mut matrix = vec![0.0; nodes * nodes];
        let mut set = |p: usize, q: usize, value: f64| {
            (matrix[p * nodes + q], matrix[q * nodes + p]) = (value, value);
        };
        // Ce qu'il reste à calculer : les couples dont un chemin est neuf.
        let mut wanted = Vec::new();
        for p in 0..nodes {
            for q in 0..=p {
                match (old, kept[p], kept[q]) {
                    (Some(old), Some(a), Some(b)) => {
                        set(p, q, old.matrix[a * old.paths.len() + b]);
                    }
                    _ => wanted.push((p, q)),
                }
            }
        }
        let jobs: Vec<(&[Bit], &[Bit])> = (wanted.iter())
            .map(|&(p, q)| {
                let [(a, wide), (b, broad)] = [&lumps[p], &lumps[q]];
                if a.center.distance(b.center) > LUMPED * (wide + broad) {
                    (std::slice::from_ref(a), std::slice::from_ref(b))
                } else {
                    (&paths[p][..], &paths[q][..])
                }
            })
            .collect();
        for (&(p, q), value) in wanted.iter().zip(linkages(&jobs)) {
            set(p, q, value);
        }
        drop(jobs);
        Ok((
            Self {
                paths,
                matrix,
                spans,
            },
            kept,
        ))
    }

    /// Les courants (A) entrés par chaque nœud, en bouts de conducteur.
    fn trail(&self, currents: &[f64]) -> Vec<Bit> {
        (self.paths.iter().zip(currents))
            .filter(|(_, current)| current.abs() > NOTHING)
            .flat_map(|(path, current)| {
                path.iter().map(|bit| Bit {
                    flow: bit.flow * *current,
                    ..*bit
                })
            })
            .collect()
    }

    /// Flux (Wb) des courants `currents` dans chaque chemin.
    fn through(&self, currents: &[f64]) -> Vec<f64> {
        (self.matrix.chunks(self.paths.len().max(1)))
            .map(|row| row.iter().zip(currents).map(|(m, i)| m * i).sum())
            .collect()
    }
}

/// Les contacts d'une pièce, cherchés quand elle était en `pose`.
struct Touched {
    pose: (DVec3, DQuat),
    touches: Vec<Touch>,
}

fn same_place(a: &(DVec3, DQuat), b: &(DVec3, DQuat)) -> bool {
    a.0.distance(b.0) < MOVED && a.1.angle_between(b.1) < MOVED
}

fn pair_is_metal(bars: &BTreeMap<PartId, Bar>, pair: [PartId; 2]) -> bool {
    pair.iter().all(|id| bars[id].metal.is_some())
}

/// Ce qui presse un contact.
#[derive(Clone, Copy, PartialEq)]
enum Hold {
    /// Matière continue ou soudée.
    Joined,
    /// Force connue, en N.
    Clamped(f64),
    /// Posé : la force vient du moteur physique, sinon celle-ci (N).
    Resting(f64),
    /// Écartés d'autant (m) : le courant passe par un arc, tant qu'il dure.
    Arc(f64),
}

/// Une pièce de métal ou une borne dans l'eau : ses nœuds, et sa résistance vers l'eau (Ω).
struct Dip {
    part: PartId,
    nodes: Vec<usize>,
    resistance: f64,
}

#[derive(Default)]
pub struct Circuit {
    chips: BTreeMap<PartId, ChipState>,
    /// Programme choisi sur chaque microcontrôleur ou flash.
    programs: BTreeMap<PartId, usize>,
    memories: BTreeMap<PartId, [Option<PartId>; 2]>,
    ram: BTreeMap<PartId, Vec<f64>>,
    /// Tension de chaque condensateur (V).
    charge: BTreeMap<PartId, f64>,
    /// Vrai si une puce ou un condensateur a changé : le circuit est à refaire.
    switched: bool,
    amplifiers: Vec<Amplifying>,
    gates: Vec<Gate>,
    gate_volts: BTreeMap<PartId, [f64; 2]>,
    steps: u64,
    pub(super) bars: BTreeMap<PartId, Bar>,
    links: Vec<Link>,
    batteries: BTreeMap<PartId, Battery>,
    /// Où étaient les pièces qui conduisent à la dernière recherche des contacts.
    poses: BTreeMap<PartId, (DVec3, DQuat)>,
    /// Contacts de chaque pièce, et où elle était alors.
    touched: BTreeMap<PartId, Touched>,
    /// Force (N) lissée entre deux pièces posées l'une sur l'autre.
    loads: BTreeMap<(PartId, PartId), f64>,
    /// Champ (V/m) que le mouvement près d'un aimant donne à chaque maille, dans son repère.
    pub(super) fields: BTreeMap<PartId, Vec<DVec3>>,
    /// Vitesse (m/s) de chaque maille par rapport à l'aimant qui l'agite le plus, dans le même
    /// repère que `fields`.
    pub(super) speeds: BTreeMap<PartId, Vec<DVec3>>,
    /// Puissance (W) que ce mouvement donnerait seul au circuit, pièce par pièce.
    pub(super) braking: BTreeMap<PartId, f64>,
    /// Inductances ; aucune tant qu'elles ne servent pas.
    coils: Option<Coils>,
    /// Le courant du dernier calcul, en bouts de conducteur, et le fer d'alors.
    trail: Vec<Bit>,
    iron: Vec<Slab>,
    /// Nombre de pièces maillées jusqu'ici.
    stamps: u64,
    /// Pas depuis ce calcul, et vrai tant que le courant n'est pas établi.
    since: u32,
    settling: bool,
    /// Puissance lumineuse (W) de chaque DEL au dernier éclairage.
    shone: Vec<f64>,
    /// Vrai si les DEL ont changé depuis : ce qu'elles éclairent est à refaire.
    glowed: bool,
    /// Courant (A) alors entré par chaque nœud, tant que `coils` est valable.
    entered: Vec<f64>,
    /// Courant fois longueur (A·m, dans le monde) de chaque pièce lors de ce calcul.
    carried: BTreeMap<PartId, DVec3>,
    /// Courant (A) alors donné par les sources.
    drawn: f64,
    /// Le courant et le fer d'avant le dernier changement, tant que les pièces isolées d'à côté ne
    /// l'ont pas senti.
    shift: Option<(Vec<Bit>, Vec<Slab>)>,
    /// Pièces trop rouillées pour qu'un simple contact y laisse passer le courant.
    rusted: BTreeSet<PartId>,
    /// Pièces isolées où ces changements font tourner des courants : numéro des mailles et courants.
    eddies: BTreeMap<PartId, (u64, Vec<DVec3>)>,
    /// Vrai si les courants de ce pas sont déjà calculés.
    pub(super) ready: bool,
    /// Pièces voisines d'un fort courant, et dernier pas où elles l'étaient.
    coupled: BTreeMap<PartId, u64>,
    /// Le réseau du dernier calcul, sans ses batteries, si un mouvement y pousse un courant.
    passive: Option<Passive>,
    /// Vrai si les contacts ont été refaits dans ce pas, avant le calcul du courant.
    pub(super) fresh: bool,
    /// Contacts coupés depuis le dernier calcul : place et courant (A).
    opened: Vec<(DVec3, f64)>,
    sparks: Vec<Spark>,
    /// Énergie (J) de la dernière étincelle, et temps d'affichage (s).
    sparked: Option<(f64, f64)>,
    /// Métaux proches d'un aimant à la dernière recherche des contacts.
    near_magnets: BTreeSet<PartId>,
    dips: Vec<Dip>,
    /// Courant dans l'eau, en A, et sel dissous dans le bassin, en kg.
    leak: f64,
    salt: f64,
    /// Temps que chaque bloc de sel a passé dans l'eau, en s.
    soaked: BTreeMap<PartId, f64>,
    /// Dernière secousse du joueur : tension (V), courant (A) et temps d'affichage (s).
    shocked: Option<(f64, f64, f64)>,
    /// Avance des électrons dessinés, en m.
    drift: f64,
    /// Dernière pièce coupée par le courant.
    cut: Option<&'static str>,
}

/// Une branche du réseau : ce qui la porte.
#[derive(Clone, Copy)]
enum Place {
    Battery(PartId),
    Capacitor(PartId),
    Bar(PartId),
    Link(usize),
    Water,
}

impl Circuit {
    /// Résistance du volume des pièces entre leurs contacts, refaite pour celles dont un
    /// contact a bougé. Celles de `near` ont des mailles d'au plus `grain` (m).
    fn mesh(
        &mut self,
        old: &mut BTreeMap<PartId, Bar>,
        near: &BTreeSet<PartId>,
        grain: f64,
    ) -> Result<(), ElectricError> {
        let mut bare = Vec::new();
        for (id, bar) in &mut self.bars {
            if bar.metal.is_none() {
                continue;
            }
            let same = |a: &Port, b: &Port| {
                [a.low - b.low, a.high - b.high]
                    .iter()
                    .all(|gap| gap.abs().max_element() < 0.2 * SAME)
                    && a.normal.dot(b.normal) > 0.99
            };
            if let Some(before) = old.remove(id)
                && before.ports.len() == bar.ports.len()
                && before.ports.iter().zip(&bar.ports).all(|(a, b)| same(a, b))
            {
                (bar.block, bar.stamp) = (before.block, before.stamp);
            }
            if bar.block.is_none() {
                self.stamps += 1;
                bar.stamp = self.stamps;
                bare.push((near.contains(id), bar));
            }
        }
        // Une foule de métaux près d'aimants : moins de mailles chacun, pour le temps réel.
        let crowded = self.batteries.is_empty() && near.len() > CROWD;
        // Les pièces à couper en mailles, l'une indépendamment de l'autre.
        compute().for_each_mut_from(
            SPREAD,
            &mut bare,
            |_, (near, bar): &mut (bool, &mut Bar)| {
                let covers =
                    (bar.round.as_ref()).map(|panels| |x: DVec3| panels.covers(bar.middle + x));
                let inside = covers.as_ref().map(|f| f as &dyn Fn(DVec3) -> bool);
                let grain = if *near { grain } else { f64::INFINITY };
                let cut = if *near && crowded {
                    Block::coarse(bar.size, inside, &bar.ports)
                } else {
                    Block::fine(bar.size, inside, &bar.ports, grain)
                };
                match cut {
                    Ok(block) => bar.block = Some(block),
                    Err(error) => bar.failed = Some(error),
                }
            },
        );
        (self.bars.values_mut())
            .find_map(|bar| bar.failed.take())
            .map_or(Ok(()), Err)
    }

    /// Courant de chaque maille fois sa longueur (A·m) que les champs `fields` (V/m) feraient seuls
    /// passer dans leurs pièces.
    pub(super) fn stirred_by(
        &self,
        fields: &BTreeMap<PartId, Vec<DVec3>>,
    ) -> Result<BTreeMap<PartId, Vec<DVec3>>, ElectricError> {
        let Some(passive) = &self.passive else {
            return Ok(BTreeMap::new());
        };
        let mut fed = vec![0.0; passive.count];
        let mut found = BTreeMap::new();
        for (id, field) in fields {
            let (Some(block), Some(start), Some(conductivity)) = (
                self.bars.get(id).and_then(|bar| bar.block.as_ref()),
                passive.first.get(id),
                passive.conductivities.get(id),
            ) else {
                continue;
            };
            let (flows, out) = block.swirl(field, *conductivity);
            for (p, current) in out.iter().enumerate() {
                fed[start + p] += current;
            }
            found.insert(*id, flows);
        }
        let volts = solve(passive.count, &passive.branches, &fed)?.potentials;
        for (id, flows) in &mut found {
            let (bar, start) = (&self.bars[id], passive.first[id]);
            if let Some(block) = &bar.block {
                let volts = &volts[start..start + bar.ports.len()];
                let through = block.currents(volts, passive.conductivities[id]);
                flows.iter_mut().zip(through).for_each(|(a, b)| *a += b);
            }
        }
        Ok(found)
    }

    /// Les métaux balayés assez vite pour que leurs tourbillons chassent le champ, au-delà d'une
    /// part de `2 / (µ₀ σ e)`, `e` étant leur épaisseur (Reitz, 1970). Les plus rapides d'abord,
    /// jusqu'à [`SWEPT_CELLS`].
    fn swept_fast(&self) -> BTreeSet<PartId> {
        // Un circuit alimenté a son propre calcul d'inertie.
        if self.driven() {
            return BTreeSet::new();
        }
        let mut found: Vec<(f64, PartId, usize)> = (self.speeds.iter())
            .filter_map(|(id, speeds)| {
                let conductivity = self.passive.as_ref()?.conductivities.get(id)?;
                let own = 2.0 / (MU_0 * conductivity * self.bars.get(id)?.size.min_element());
                let most = speeds.iter().map(|v| v.length()).fold(0.0, f64::max);
                (most > SWEPT * own).then_some((most / own, *id, speeds.len()))
            })
            .collect();
        found.sort_by(|a, b| b.0.total_cmp(&a.0));
        let mut cells = 0;
        (found.into_iter())
            .take_while(|(_, _, count)| {
                let first = cells == 0;
                cells += count;
                first || cells <= SWEPT_CELLS
            })
            .map(|(_, id, _)| id)
            .collect()
    }

    /// Ajoute aux champs du mouvement celui des courants qu'il fait naître.
    fn sweep(&mut self, fast: &BTreeSet<PartId>) -> Result<(), ElectricError> {
        // Mailles de toutes les pièces à la suite, dans le monde.
        let mut spans = Vec::new();
        let mut cells: Vec<(DVec3, f64)> = Vec::new();
        let (mut given, mut speeds) = (Vec::new(), Vec::new());
        for (id, field) in self.fields.iter().filter(|(id, _)| fast.contains(id)) {
            let Some((bar, speed)) = self.bars.get(id).zip(self.speeds.get(id)) else {
                continue;
            };
            let Some(block) = &bar.block else { continue };
            if speed.len() != field.len() || block.centers().len() != field.len() {
                continue;
            }
            spans.push((*id, cells.len()..cells.len() + field.len(), bar.pose.1));
            cells.extend(
                (block.centers().iter().zip(block.sizes()))
                    .map(|(x, size)| (bar.world(*x), size.element_product().cbrt())),
            );
            given.extend(field.iter().map(|e| bar.pose.1 * *e));
            speeds.extend(speed.iter().map(|v| bar.pose.1 * *v));
        }
        let split = |fields: &[DVec3]| -> BTreeMap<PartId, Vec<DVec3>> {
            (spans.iter())
                .map(|(id, range, turn)| {
                    let back = turn.inverse();
                    (
                        *id,
                        fields[range.clone()].iter().map(|e| back * *e).collect(),
                    )
                })
                .collect()
        };
        let own = |fields: &[DVec3]| {
            let flows = self.stirred_by(&split(fields))?;
            let mut trail = Vec::with_capacity(cells.len());
            let mut twist = vec![DVec3::ZERO; cells.len()];
            for (id, range, turn) in &spans {
                let Some(flows) = flows.get(id) else { continue };
                if let Some(block) = &self.bars[id].block {
                    let own = block.twist(flows);
                    (twist[range.clone()].iter_mut().zip(own)).for_each(|(to, h)| *to = *turn * h);
                }
                trail.extend((cells[range.clone()].iter().zip(flows)).map(
                    |((center, side), flow)| Bit {
                        center: *center,
                        flow: *turn * *flow,
                        side: *side,
                    },
                ));
            }
            Ok(compute().map_from(16 * SPREAD, cells.len(), |k| {
                MU_0 * (field_of(&trail, cells[k].0) + twist[k])
            }))
        };
        let found = split(&swept(&given, &speeds, 1e-2, own)?);
        self.fields.extend(found);
        Ok(())
    }

    /// Force (N) d'un contact ; aucune s'il est soudé.
    fn force(&self, link: &Link) -> Option<f64> {
        match link.hold {
            Hold::Joined | Hold::Arc(_) => None,
            Hold::Clamped(force) => Some(force),
            Hold::Resting(guess) => {
                let known = self.loads.get(&(link.parts[0], link.parts[1]));
                Some(known.copied().unwrap_or(guess).max(LIGHTEST))
            }
        }
    }

    /// Courants de toutes les branches, `heat` donnant la température d'une pièce (K). `iron` :
    /// les blocs aimantés de la scène, dont le courant change aussitôt l'aimantation.
    fn settle(
        &mut self,
        heat: impl Fn(PartId) -> f64,
        iron: &mut [Slab],
    ) -> Result<(), ElectricError> {
        let mut first = BTreeMap::new();
        let mut count = 0;
        for (&id, bar) in &self.bars {
            first.insert(id, count);
            count += bar.nodes();
        }
        let sea = count;
        count += 1;
        let mut places = Vec::new();
        let mut branches = Vec::new();
        let mut fed = vec![0.0; count];
        let mut conductivities = BTreeMap::new();
        let mut pushed: BTreeMap<PartId, Vec<DVec3>> = BTreeMap::new();
        for (&id, bar) in &self.bars {
            let start = first[&id];
            if let Some(battery) = self.batteries.get(&id).filter(|b| !b.dead()) {
                places.push(Place::Battery(id));
                branches.push(Branch {
                    ends: [start, start + 1],
                    resistance: battery.resistance(),
                    emf: battery.emf(),
                });
            }
            match bar.item {
                Some(Item::Capacitor) => {
                    // Euler implicite : `v = v₀ + i Δt / C`, avec sa résistance série.
                    places.push(Place::Capacitor(id));
                    branches.push(Branch {
                        ends: [start, start + 1],
                        resistance: TIME_STEP / bar.farads() + SERIES,
                        emf: self.charge.get(&id).copied().unwrap_or(0.0),
                    });
                }
                Some(_) => {
                    let state = self.chips.get(&id);
                    let powered = state.filter(|chip| chip.powered);
                    let mut branch = |from: usize, to: usize, resistance: f64| {
                        places.push(Place::Bar(id));
                        branches.push(Branch {
                            ends: [start + from, start + to],
                            resistance,
                            emf: 0.0,
                        });
                    };
                    if !state.is_some_and(|chip| chip.burnt) {
                        branch(VCC, GND, SUPPLY);
                    }
                    // Une sortie tire sa broche vers le `+` ou le `−` ; une entrée presque pas.
                    for pin in 0..PINS {
                        match powered.map_or(Pin::Input, |chip| chip.cpu.pins[pin]) {
                            Pin::High => branch(pin, VCC, DRIVER),
                            Pin::Low => branch(pin, GND, DRIVER),
                            Pin::Input => branch(pin, GND, LEAKAGE),
                        }
                    }
                }
                None => {}
            }
            let (Some(metal), Some(block)) = (&bar.metal, &bar.block) else {
                continue;
            };
            let conductivity = 1.0 / metal.resistivity(heat(id).min(metal.melting_point()));
            conductivities.insert(id, conductivity);
            for p in 0..bar.ports.len() {
                for q in 0..p {
                    let conductance = block.link(p, q) * conductivity;
                    if conductance > 0.0 {
                        places.push(Place::Bar(id));
                        branches.push(Branch {
                            ends: [start + p, start + q],
                            resistance: 1.0 / conductance,
                            emf: 0.0,
                        });
                    }
                }
            }
            if let Some(fields) = self.fields.get(&id)
                && fields.len() == block.centers().len()
            {
                let (flows, out) = block.swirl(fields, conductivity);
                for (p, current) in out.iter().enumerate() {
                    fed[start + p] += current;
                }
                pushed.insert(id, flows);
            }
        }
        // Tension que chaque contact supporte avant de fondre.
        let mut limits = Vec::new();
        let mut arcs = Vec::new();
        let mut diodes = Vec::new();
        let mut junctions = Vec::new();
        for rank in 0..self.links.len() {
            let link = &self.links[rank];
            if let Hold::Arc(gap) = link.hold {
                let [least, weakest] = self.arc_between(link.parts);
                let volts = least + ARC_COLUMN * gap;
                arcs.push((branches.len(), volts, weakest));
                places.push(Place::Link(rank));
                branches.push(Branch {
                    ends: [0, 1].map(|k| first[&link.parts[k]] + link.nodes[k]),
                    resistance: if link.current.abs() < weakest {
                        CUT
                    } else {
                        volts / link.current.abs()
                    },
                    emf: 0.0,
                });
                continue;
            }
            if let Some((p, n)) = junction(&self.bars, link) {
                let [a, b] = [p, n].map(|k| &self.bars[&link.parts[k]]);
                let ((low, _), (high, _)) = (a.doped.expect("dopé"), b.doped.expect("dopé"));
                let t = heat(link.parts[p]).max(heat(link.parts[n]));
                junctions.push((rank, branches.len()));
                diodes.push(Diode {
                    branch: branches.len(),
                    reversed: p == 1,
                    junction: {
                        let mut junction = low.junction(&high, link.area, t, link.sun);
                        junction.photo += link.lamp * link.area;
                        junction
                    },
                    volts: link.volts,
                });
                places.push(Place::Link(rank));
                branches.push(Branch {
                    ends: [0, 1].map(|k| first[&link.parts[k]] + link.nodes[k]),
                    resistance: 1.0,
                    emf: 0.0,
                });
                continue;
            }
            // Une borne de batterie a les propriétés du plomb.
            let sides = link.parts.map(|id| {
                let bar = &self.bars[&id];
                let lead = || Conductor::measured("PLOMB");
                let metal = bar
                    .metal
                    .or_else(lead)
                    .unwrap_or(Conductor::unknown_metal());
                let t = if bar.metal.is_some() {
                    heat(id)
                } else {
                    AMBIENT
                };
                (metal, t.min(metal.melting_point()), bar.hardness)
            });
            // Sur un semi-conducteur, la face est métallisée, comme sur une puce : le courant
            // passe par toute son aire, sans s'étrangler.
            // Une résistance a de même ses deux bouts métallisés.
            let doped = (link.parts.iter()).any(|id| {
                let bar = &self.bars[id];
                bar.doped.is_some() || bar.name == "CARBONE"
            });
            let resistance = match self.force(link) {
                _ if doped => METALLIZED / link.area,
                None => JOINED,
                Some(force) => {
                    let hardness = sides[0].2.min(sides[1].2);
                    let rho = sides.map(|(metal, t, _)| metal.resistivity(t));
                    constriction(rho, force, hardness, link.area)? / link.wider
                }
            };
            let melts = sides.map(|(metal, ..)| metal.melting_point());
            let hottest = melts[0].min(melts[1]);
            let t = sides[0].1.max(sides[1].1);
            if !doped {
                limits.push((branches.len(), contact_voltage(hottest, t).max(0.05)));
            }
            places.push(Place::Link(rank));
            branches.push(Branch {
                ends: [0, 1].map(|k| first[&link.parts[k]] + link.nodes[k]),
                resistance: resistance.max(JOINED),
                emf: 0.0,
            });
        }
        // Les transistors : deux de ces jonctions autour d'une base mince.
        let mut transistors = Vec::new();
        let mut triples = Vec::new();
        self.links
            .iter_mut()
            .for_each(|link| link.amplifies = false);
        let mut channels = Vec::new();
        let mut fields = Vec::new();
        // Les parties reliées : une grille n'a de tension que dans la même que sa source.
        let islands = if self.gates.is_empty() {
            Vec::new()
        } else {
            solve(count, &branches, &vec![0.0; count])?.islands
        };
        for (ranks, base, width) in bases(&self.bars, &self.links) {
            let diode = ranks.map(|rank| junctions.iter().position(|&(r, _)| r == rank));
            let [Some(e), Some(c)] = diode else { continue };
            let saturation = (diodes[e].junction.saturation).min(diodes[c].junction.saturation);
            // Le gain de chaque côté, pris comme émetteur, selon son dopage et la base.
            for (d, rank) in [(e, ranks[0]), (c, ranks[1])] {
                let link = &self.links[rank];
                let side = &self.bars[&link.parts[usize::from(link.parts[0] == base)]];
                diodes[d].junction.saturation = saturation / gain(side.name, width);
                diodes[d].junction.photo = 0.0;
            }
            // Le nœud de chacun des deux contacts qui n'est pas sur la base.
            let outer = ranks.map(|rank| {
                let link = &mut self.links[rank];
                link.amplifies = true;
                let k = usize::from(link.parts[0] == base);
                first[&link.parts[k]] + link.nodes[k]
            });
            let npn = self.bars[&base].doped.is_some_and(|(_, p)| p);
            let ends = if npn { [outer[1], outer[0]] } else { outer };
            transistors.push(Transistor {
                forward: e,
                backward: c,
                ends,
                saturation,
                current: 0.0,
            });
            triples.push((ranks, base, npn));
            // Une grille isolée sur la base ouvre en plus un canal entre ses deux côtés.
            let gate = (self.gates.iter()).find(|gate| gate.body == base);
            let gate = gate.and_then(|gate| Some((first.get(&gate.metal)?, gate.area)));
            if let Some((&node, area)) = gate
                && islands.get(node) == islands.get(outer[0])
            {
                // Un canal N se forme dans une base P.
                let p = !npn;
                let mobility = if p { HOLES } else { ELECTRONS };
                channels.push(Channel {
                    gate: node,
                    ends: outer,
                    strength: mobility * OXIDE * (area / width.max(1e-3)) / CHANNEL,
                    threshold: THRESHOLD,
                    p,
                    volts: self.gate_volts.get(&base).copied().unwrap_or_default(),
                    current: 0.0,
                });
                fields.push((ranks, base, p));
            }
        }
        let mut flow = solve_junctions(
            count,
            &mut branches,
            &fed,
            &mut diodes,
            &mut transistors,
            &mut channels,
        )?;
        // La tension d'un arc ne dépend presque pas du courant : `R = U / I`. Si la source ne la
        // fournit pas, le courant baisse à chaque tour, et l'arc s'éteint.
        for _ in 0..if arcs.is_empty() { 0 } else { ARC_TURNS } {
            let mut change = 0.0f64;
            for &(i, volts, weakest) in &arcs {
                let branch = &mut branches[i];
                let current = flow.currents[i].abs();
                let new = if current < weakest {
                    CUT
                } else {
                    volts / current
                };
                change = change.max((new / branch.resistance - 1.0).abs());
                branch.resistance = new;
            }
            if change < 1e-3 {
                break;
            }
            flow = solve_junctions(
                count,
                &mut branches,
                &fed,
                &mut diodes,
                &mut transistors,
                &mut channels,
            )?;
        }
        // Un contact trop chargé fond et s'élargit : sa tension redescend.
        for _ in 0..20 {
            let mut worst = 1.0f64;
            for &(i, limit) in &limits {
                let excess = (flow.currents[i] * branches[i].resistance).abs() / limit;
                if excess > 1.01
                    && let Place::Link(rank) = places[i]
                {
                    worst = worst.max(excess);
                    branches[i].resistance /= excess;
                    self.links[rank].wider *= excess;
                }
            }
            if worst <= 1.01 {
                break;
            }
            flow = solve_junctions(
                count,
                &mut branches,
                &fed,
                &mut diodes,
                &mut transistors,
                &mut channels,
            )?;
        }
        // L'eau : chaque électrode lui prend sa part de la tension qui la décompose.
        let dry = branches.len();
        if self.dips.len() > 1 {
            for dip in &self.dips {
                for node in &dip.nodes {
                    places.push(Place::Water);
                    branches.push(Branch {
                        ends: [first[&dip.part] + node, sea],
                        resistance: dip.resistance * dip.nodes.len() as f64,
                        emf: 0.0,
                    });
                }
            }
            flow = solve_junctions(
                count,
                &mut branches,
                &fed,
                &mut diodes,
                &mut transistors,
                &mut channels,
            )?;
            for i in dry..branches.len() {
                branches[i].emf = -SPLITTING * flow.currents[i].signum();
            }
            for _ in 0..4 {
                flow = solve_junctions(
                    count,
                    &mut branches,
                    &fed,
                    &mut diodes,
                    &mut transistors,
                    &mut channels,
                )?;
                // Une électrode que cette tension arrêterait ne laisse rien passer.
                let mut stopped = false;
                for i in dry..branches.len() {
                    if branches[i].emf * flow.currents[i] > 0.0 && branches[i].resistance < 1e9 {
                        branches[i].resistance = 1e12;
                        stopped = true;
                    }
                }
                if !stopped {
                    break;
                }
            }
        }
        let inner: Vec<bool> = (places.iter())
            .map(|place| {
                matches!(
                    place,
                    Place::Battery(_) | Place::Bar(_) | Place::Capacitor(_)
                )
            })
            .collect();
        // Ce qui traverse les bases, pour le reste du calcul, est un courant imposé.
        let (flow, lead) = self.hold_back(
            flow,
            &branches,
            &inner,
            &injected(&fed, &transistors, &channels),
            iron,
        )?;
        // Ce que le mouvement seul ferait passer : de quoi freiner sans dépasser.
        self.braking.clear();
        if !pushed.is_empty() {
            for branch in &mut branches {
                branch.emf = 0.0;
            }
            self.passive = Some(Passive {
                branches: branches.clone(),
                first: first.clone(),
                conductivities: conductivities.clone(),
                count,
            });
            let alone = solve(count, &branches, &fed)?;
            for (id, swirls) in &pushed {
                let (bar, start) = (&self.bars[id], first[id]);
                let (Some(block), Some(fields)) = (&bar.block, self.fields.get(id)) else {
                    continue;
                };
                let volts = &alone.potentials[start..start + bar.ports.len()];
                let flows = block.currents(volts, conductivities[id]);
                let given: f64 = (flows.iter().zip(swirls).zip(fields))
                    .map(|((j, swirl), e)| (*j + *swirl).dot(*e))
                    .sum();
                self.braking.insert(*id, given.abs());
            }
        }
        let potentials = flow.potentials.clone();
        let into = entering(count, &branches, &inner, &flow);
        for (id, bar) in &mut self.bars {
            let start = first[id];
            (bar.power, bar.current, bar.heat) = (0.0, 0.0, heat(*id));
            bar.volts = flow.potentials[start..start + bar.nodes()].to_vec();
            bar.island = flow.islands.get(start).copied().unwrap_or(start);
            if let (Some(block), Some(conductivity)) = (&bar.block, conductivities.get(id)) {
                // Un courant qui change crée une tension qui ne le pousse pas.
                let volts: Vec<f64> = (bar.volts.iter().zip(&lead[start..]))
                    .map(|(v, lead)| v + lead)
                    .collect();
                bar.flows = block.currents(&volts, *conductivity);
                if let Some(swirls) = pushed.get(id) {
                    for (flow, swirl) in bar.flows.iter_mut().zip(swirls) {
                        *flow += *swirl;
                    }
                    // Sa chaleur : ce que le mouvement lui donne, plus ce qui entre par ses contacts.
                    let moved: f64 = (bar.flows.iter().zip(&self.fields[id]))
                        .map(|(flow, field)| flow.dot(*field))
                        .sum();
                    let entered: f64 = (volts.iter().enumerate())
                        .map(|(p, v)| v * (into[start + p] - fed[start + p]))
                        .sum();
                    bar.power = (moved + entered).max(0.0);
                }
            }
        }
        for (diode, &(rank, _)) in diodes.iter().zip(&junctions) {
            self.links[rank].volts = diode.volts;
        }
        self.leak = 0.0;
        for ((place, branch), current) in places.iter().zip(&branches).zip(flow.currents) {
            // Un reste d'arrondi n'est pas un courant.
            let current = if current.abs() < 1e-6 { 0.0 } else { current };
            let power = branch.resistance * current * current;
            match place {
                Place::Battery(id) => {
                    let bar = self.bars.get_mut(id).expect("pièce du réseau");
                    (bar.current, bar.power) = (current, bar.power + power);
                }
                Place::Bar(id) if pushed.contains_key(id) => {}
                Place::Bar(id) => {
                    self.bars.get_mut(id).expect("pièce du réseau").power += power;
                }
                Place::Link(rank) => {
                    let glows = junction(&self.bars, &self.links[*rank]).map(|(p, _)| {
                        let part = self.links[*rank].parts[p];
                        let light = self.bars[&part].doped.map_or(0.0, |(s, _)| s.light());
                        (light, if p == 0 { current } else { -current })
                    });
                    let link = &mut self.links[*rank];
                    (link.resistance, link.current) = (branch.resistance, current);
                    // Une jonction chauffe de `V I`, moins sa lumière ; au soleil, elle fournit.
                    let power = match glows {
                        Some((light, forward)) => {
                            link.resistance = JOINED;
                            (link.volts * forward).max(0.0) * (1.0 - light)
                        }
                        None => power,
                    };
                    for id in link.parts {
                        let bar = self.bars.get_mut(&id).expect("pièce du réseau");
                        bar.power += 0.5 * power;
                        if bar.metal.is_some() {
                            bar.current = bar.current.max(current.abs());
                        }
                    }
                }
                Place::Capacitor(id) => {
                    let bar = self.bars.get_mut(id).expect("pièce du réseau");
                    bar.current = current.abs();
                    bar.power += SERIES * current * current;
                }
                Place::Water => self.leak += 0.5 * current.abs(),
            }
        }
        // Le courant qui traverse chaque base passe aussi par ses deux contacts.
        self.amplifiers.clear();
        self.gate_volts.clear();
        for (channel, &(_, base, _)) in channels.iter().zip(&fields) {
            self.gate_volts.insert(base, channel.volts);
        }
        let bipolar = (transistors.iter().zip(&triples))
            .map(|(t, &(ranks, base, npn))| (ranks, base, t.ends, t.current, npn, None));
        let field = (channels.iter().zip(&fields)).map(|(c, &(ranks, base, p))| {
            // La tension de la grille devant la source.
            let [gate, end] = c.volts;
            let source = if p { end.max(0.0) } else { end.min(0.0) };
            (ranks, base, c.ends, c.current, !p, Some(gate - source))
        });
        for (ranks, base, [from, to], across, npn, gate) in bipolar.chain(field) {
            let volts = potentials[from] - potentials[to];
            let collector = ranks[1];
            // Une base à grille, sans rien d'autre, n'est pas un transistor à jonctions.
            let idle = gate.is_none()
                && across.abs() < NOTHING
                && self.gates.iter().any(|g| g.body == base);
            let mut drive = 0.0_f64;
            for rank in ranks {
                let link = &mut self.links[rank];
                let k = usize::from(link.parts[0] == base);
                let node = first[&link.parts[k]] + link.nodes[k];
                let toward_base = if link.parts[1] == base { 1.0 } else { -1.0 };
                drive += link.current * toward_base;
                link.current += across * toward_base * if node == from { 1.0 } else { -1.0 };
                let through = link.current.abs();
                for id in link.parts {
                    let bar = self.bars.get_mut(&id).expect("pièce du réseau");
                    bar.current = bar.current.max(through);
                }
            }
            for id in self.links[collector].parts {
                let bar = self.bars.get_mut(&id).expect("pièce du réseau");
                bar.power += 0.5 * (volts * across).max(0.0);
            }
            let link = &self.links[collector];
            if idle {
                continue;
            }
            self.amplifiers.push(Amplifying {
                npn,
                gate,
                drive: drive.abs(),
                current: link.current.abs(),
                volts: volts.abs(),
                saturated: link.volts > 0.4,
            });
        }
        Ok(())
    }

    /// Courants qu'un courant voisin qui change fait tourner dans une pièce isolée :
    /// `E = −ΔA / Δt`, `A` étant le potentiel vecteur des circuits, du fer et de ces courants
    /// eux-mêmes, à la fin du pas (Euler implicite). Ils s'éteignent ensuite dans la résistance.
    fn whirl(&mut self, heat: impl Fn(PartId) -> f64, iron: &[Slab]) -> Result<(), ElectricError> {
        let shift = self.shift.take();
        if shift.is_none() && self.eddies.is_empty() {
            return Ok(());
        }
        let before = std::mem::take(&mut self.eddies);
        // Du fer qui bouge est déjà compté avec les aimants.
        let still = shift.as_ref().is_some_and(|(_, old)| {
            old.len() == iron.len()
                && (old.iter().zip(iron)).all(|(a, b)| a.center.distance(b.center) < SAME)
        });
        let soft = |slabs: &[Slab], x: DVec3| -> DVec3 {
            (slabs.iter().filter(|slab| still && slab.soft.is_some()))
                .map(|slab| slab.potential(x))
                .sum()
        };
        for id in self.coupled.keys() {
            let Some(bar) = self.bars.get(id).filter(|_| !self.fields.contains_key(id)) else {
                continue;
            };
            let (Some(metal), Some(block)) = (&bar.metal, &bar.block) else {
                continue;
            };
            // Par un seul contact, aucun courant ne sort.
            if bar.ports.len() > 1 {
                continue;
            }
            let conductivity = 1.0 / metal.resistivity(heat(*id).min(metal.melting_point()));
            let (turn, back) = (bar.pose.1, bar.pose.1.inverse());
            let cells: Vec<(DVec3, f64)> = (block.centers().iter().zip(block.sizes()))
                .map(|(x, size)| {
                    let volume = size.element_product();
                    // Un cube, ou un carré plat de même potentiel en son centre.
                    let side = volume
                        .cbrt()
                        .max(FLAT * (volume / size.min_element()).sqrt());
                    (bar.world(*x), side)
                })
                .collect();
            let potential = |flows: &[DVec3]| -> Vec<DVec3> {
                let bits: Vec<Bit> = (cells.iter().zip(flows))
                    .map(|((center, side), flow)| Bit {
                        center: *center,
                        flow: turn * *flow,
                        side: *side,
                    })
                    .collect();
                compute().map_from(16 * SPREAD, cells.len(), |k| {
                    back * vector_potential(&bits, cells[k].0)
                })
            };
            let mut given = vec![DVec3::ZERO; cells.len()];
            if let Some((trail, old)) = &shift {
                given = compute().map_from(SPREAD, cells.len(), |k| {
                    let x = cells[k].0;
                    let change = vector_potential(&self.trail, x) - vector_potential(trail, x)
                        + soft(iron, x)
                        - soft(old, x);
                    -(back * change) / TIME_STEP
                });
            }
            if let Some((stamp, flows)) = before.get(id)
                && *stamp == bar.stamp
            {
                (given.iter_mut().zip(potential(flows))).for_each(|(e, a)| *e += a / TIME_STEP);
            }
            let fields = consistent(&given, 1e-2, |fields| {
                let own = potential(&block.swirl(fields, conductivity).0);
                Ok(own.into_iter().map(|a| -a / TIME_STEP).collect())
            })?;
            let (flows, _) = block.swirl(&fields, conductivity);
            // Un tour à mi-chemin du bord.
            let around = 0.5 * std::f64::consts::PI * bar.size.max_element();
            let current = flows.iter().map(|flow| flow.length()).sum::<f64>() / around;
            let power: f64 = flows.iter().zip(&fields).map(|(j, e)| j.dot(*e)).sum();
            if current > WHIRLING {
                self.eddies.insert(*id, (bar.stamp, flows.clone()));
                let bar = self.bars.get_mut(id).expect("pièce du réseau");
                (bar.flows, bar.current, bar.power) = (flows, current, power.max(0.0));
            }
        }
        Ok(())
    }

    /// Ce que chaque pièce transporte, en A·m : la somme des courants entrés par ses contacts, chacun
    /// multiplié par sa place. Un contact qui se partage ou se déplace un peu n'y change rien.
    fn carry(&self, into: &[f64]) -> BTreeMap<PartId, DVec3> {
        let mut found = BTreeMap::new();
        let mut start = 0;
        for (&id, bar) in &self.bars {
            let sum: DVec3 = (bar.ports.iter().zip(&into[start..]))
                .map(|(port, current)| *current * bar.world(0.5 * (port.low + port.high)))
                .sum();
            found.insert(id, sum);
            start += bar.nodes();
        }
        found
    }

    /// Vrai si chaque pièce transporte presque ce qu'elle transportait au dernier calcul du flux.
    fn alike(&self, into: &[f64]) -> bool {
        let now = self.carry(into);
        let most = now.values().map(|x| x.length()).fold(0.0, f64::max);
        now.len() == self.carried.len()
            && now.iter().all(|(id, now)| {
                (self.carried.get(id)).is_some_and(|old| now.distance(*old) < DRIFTED * most)
            })
    }

    /// Retient le courant `flow` qu'aurait le réseau sans inertie : il ne change pas plus vite que
    /// son flux, dans l'air et dans le fer. Un circuit coupé rend son énergie en étincelle.
    fn hold_back(
        &mut self,
        flow: Flow,
        branches: &[Branch],
        inner: &[bool],
        fed: &[f64],
        iron: &mut [Slab],
    ) -> Result<(Flow, Vec<f64>), ElectricError> {
        let nodes = flow.potentials.len();
        let duration = f64::from(self.since.max(1)) * TIME_STEP;
        let opened = std::mem::take(&mut self.opened);
        let strongest = |x: &[f64]| x.iter().fold(0.0f64, |a, b| a.max(b.abs()));
        // Un aimant qui passe ne fait naître que des courants établis bien avant qu'il ait bougé
        // de sa taille : sans source, rien à retenir.
        let driven = branches.iter().any(|branch| branch.emf != 0.0);
        if self.trail.is_empty() && !(driven && strongest(&flow.currents) >= INDUCING) {
            self.settling = false;
            return Ok((flow, vec![0.0; nodes]));
        }
        // Un moteur qui tourne garde presque le même courant : le flux est refait moins souvent.
        let entered = |flow: &Flow| -> Vec<f64> {
            let mut found = entering(nodes, branches, inner, flow);
            found.iter_mut().zip(fed).for_each(|(x, sent)| *x -= sent);
            found
        };
        let given = |flow: &Flow| -> f64 {
            (branches.iter().zip(&flow.currents))
                .filter(|(branch, _)| branch.emf != 0.0)
                .map(|(_, current)| current.abs())
                .sum()
        };
        let drawn = given(&flow);
        let into = entered(&flow);
        if !self.settling
            && opened.is_empty()
            && u64::from(self.since) < EVERY
            && !self.carried.is_empty()
            && (drawn - self.drawn).abs() < SUDDEN * drawn
            && self.alike(&into)
        {
            return Ok((flow, vec![0.0; nodes]));
        }
        let old = self.coils.take();
        let (coils, kept) = Coils::new(&self.bars, nodes, old.as_ref())?;
        // Le flux d'avant le long de chaque chemin, et celui du fer sans les courants.
        let trail = &self.trail;
        // Les courants d'avant, rangés aux nœuds d'à présent.
        let past: Option<Vec<f64>> = (old.as_ref())
            .filter(|old| self.entered.len() == old.paths.len())
            .map(|_| {
                (kept.iter())
                    .map(|before| before.map_or(0.0, |before| self.entered[before]))
                    .collect()
            });
        let mut flux: Vec<f64> = match &old {
            Some(old) if self.entered.len() == old.paths.len() => {
                // Entre pièces restées en place, les inductances suffisent.
                let mut currents = vec![0.0; nodes];
                let mut left = self.entered.clone();
                for (now, before) in currents.iter_mut().zip(&kept) {
                    if let Some(before) = before {
                        *now = std::mem::take(&mut left[*before]);
                    }
                }
                let moved = old.trail(&left);
                let own = coils.through(&currents);
                let jobs: Vec<(&[Bit], &[Bit])> = (0..nodes)
                    .map(|p| {
                        let source = if kept[p].is_some() { &moved } else { trail };
                        (&coils.paths[p][..], &source[..])
                    })
                    .collect();
                (linkages(&jobs).into_iter().enumerate())
                    .map(|(p, more)| {
                        if kept[p].is_some() {
                            own[p] + more
                        } else {
                            more
                        }
                    })
                    .collect()
            }
            _ => {
                let jobs: Vec<(&[Bit], &[Bit])> =
                    (coils.paths.iter().map(|path| (&path[..], &trail[..]))).collect();
                linkages(&jobs)
            }
        };
        let now = coils.through(&into);
        let changed: Vec<f64> = flux.iter().zip(&now).map(|(a, b)| a - b).collect();
        let sudden = strongest(&changed) > SUDDEN * strongest(&now).max(strongest(&flux));
        let mut found = flow;
        let mut lead = vec![0.0; nodes];
        if sudden {
            let mut matrix = coils.matrix.clone();
            // Le fer que ces courants aimantent le plus.
            let currents = coils.trail(&into);
            let louder = if currents.is_empty() {
                trail
            } else {
                &currents
            };
            let mut core: Vec<(f64, usize)> = (iron.iter().enumerate())
                .filter(|(_, slab)| slab.soft.is_some())
                .map(|(i, slab)| {
                    let volume = slab.half.element_product();
                    (field_of(louder, slab.center).length() * volume, i)
                })
                .collect();
            core.sort_by(|a, b| b.0.total_cmp(&a.0));
            core.truncate(CORE);
            let slabs: Vec<Slab> = core.iter().map(|(_, i)| iron[*i]).collect();
            let old: Vec<Slab> = if self.iron.len() == iron.len() {
                core.iter().map(|(_, i)| self.iron[*i]).collect()
            } else {
                slabs.clone()
            };
            // Saturé, le fer ne suit plus un courant qui monte ; il suit celui qu'on coupe.
            let ready: Vec<Slab> = (slabs.iter())
                .map(|slab| Slab {
                    magnetization: if opened.is_empty() {
                        slab.magnetization
                    } else {
                        DVec3::ZERO
                    },
                    ..*slab
                })
                .collect();
            let response = Response::new(&ready);
            let answer = |bits: &[Bit]| -> Vec<Slab> {
                let applied: Vec<DVec3> = slabs
                    .iter()
                    .map(|slab| field_of(bits, slab.center))
                    .collect();
                (response.of(&applied).into_iter().zip(&slabs))
                    .map(|(magnetization, slab)| Slab {
                        magnetization,
                        ..*slab
                    })
                    .collect()
            };
            let through = |path: &Vec<Bit>, slabs: &[Slab]| {
                linkage(path, |x| slabs.iter().map(|slab| slab.potential(x)).sum())
            };
            let mut used = answer(trail);
            // Ce que le fer rend de son énergie : elle ne grandit plus une fois qu'il est saturé.
            let mut lent = used.clone();
            if !opened.is_empty() {
                for (own, lent) in used.iter_mut().zip(&mut lent) {
                    let most = own.soft.unwrap_or(0.0);
                    let share = (most / own.magnetization.length().max(1.0)).min(1.0);
                    own.magnetization *= share;
                    lent.magnetization *= share * share;
                }
            }
            let mut base = slabs.clone();
            for (slab, own) in base.iter_mut().zip(&used) {
                slab.magnetization -= own.magnetization;
            }
            if !slabs.is_empty() {
                // Ce que chaque chemin reçoit de chaque bloc pour une aimantation unité selon
                // chacun de ses axes : le potentiel d'un bloc lui est proportionnel, et la
                // matrice s'en déduit sans repasser par les bouts des chemins.
                let reach = compute().map_from(SPREAD, nodes, |q| {
                    let per_slab = slabs.iter().map(|slab| {
                        DVec3::from_array([DVec3::X, DVec3::Y, DVec3::Z].map(|magnetization| {
                            let unit = Slab {
                                magnetization,
                                ..*slab
                            };
                            linkage(&coils.paths[q], |x| unit.potential(x))
                        }))
                    });
                    per_slab.collect::<Vec<DVec3>>()
                });
                let answered = compute().map_from(SPREAD, nodes, |p| {
                    let path = &coils.paths[p];
                    if path.is_empty() {
                        return vec![0.0; nodes];
                    }
                    let own = answer(path);
                    (reach.iter())
                        .map(|received| {
                            (received.iter().zip(&own))
                                .map(|(unit, slab)| unit.dot(slab.magnetization))
                                .sum()
                        })
                        .collect::<Vec<f64>>()
                });
                for (p, path) in coils.paths.iter().enumerate() {
                    if path.is_empty() {
                        continue;
                    }
                    // Une inductance mutuelle est la même dans les deux sens ; la réponse
                    // discrète du fer ne l'est pas tout à fait, d'où la moyenne. Un chemin vide
                    // n'en a aucune.
                    let row: Vec<f64> = (0..nodes)
                        .map(|q| {
                            if coils.paths[q].is_empty() {
                                0.0
                            } else {
                                0.5 * (answered[p][q] + answered[q][p])
                            }
                        })
                        .collect();
                    // Les courants d'avant passent par la même matrice que ceux cherchés :
                    // calculés autrement, des courants constants induiraient une tension. Un
                    // circuit coupé garde la saturation de `used`.
                    flux[p] += match &past {
                        Some(past) if opened.is_empty() => {
                            let held: f64 = row.iter().zip(past).map(|(m, i)| m * i).sum();
                            through(path, &old) - through(path, &slabs) + held
                        }
                        _ => through(path, &old) - through(path, &base),
                    };
                    (matrix[p * nodes..].iter_mut().zip(row)).for_each(|(m, own)| *m += own);
                }
            }
            let inertia = Inertia {
                inner,
                matrix: &matrix,
                before: &flux,
                duration,
            };
            (found, lead) = solve_slowly(nodes, branches, fed, inertia)?;
            let trail_now = coils.trail(&entered(&found));
            // L'aimantation suit le courant, sans dépasser la saturation.
            let after = answer(&trail_now);
            for (((_, i), base), own) in core.iter().zip(&base).zip(&after) {
                let most = iron[*i].soft.unwrap_or(0.0);
                iron[*i].magnetization =
                    (base.magnetization + own.magnetization).clamp_length_max(most);
            }
            if !opened.is_empty() {
                // Bilan : énergie du champ perdue, plus ce que la source a donné, moins la chaleur.
                let held = |bits: &[Bit], own: &[Slab]| {
                    0.5 * linkage(bits, |x| {
                        vector_potential(bits, x)
                            + own.iter().map(|slab| slab.potential(x)).sum::<DVec3>()
                    })
                };
                let given: f64 = (branches.iter().zip(&found.currents))
                    .map(|(b, i)| b.emf * i - b.resistance * i * i)
                    .sum();
                let energy = held(trail, &lent) - held(&trail_now, &after) + given * duration;
                let total: f64 = opened.iter().map(|(_, current)| current).sum();
                for (place, current) in opened {
                    let energy = energy * current / total;
                    if energy > FAINT {
                        self.sparks.push(Spark {
                            place,
                            energy,
                            age: 0.0,
                        });
                        self.sparked = Some((energy, REMEMBERED));
                    }
                }
            }
        }
        self.entered = entered(&found);
        self.carried = self.carry(&self.entered);
        self.drawn = given(&found);
        let trail = std::mem::replace(&mut self.trail, coils.trail(&self.entered));
        let iron = std::mem::replace(&mut self.iron, iron.to_vec());
        // Le premier état du pas, s'il est calculé deux fois.
        self.shift.get_or_insert((trail, iron));
        // Établi quand l'inertie ne retient plus rien : le courant est celui des résistances.
        let late: Vec<f64> = (self.entered.iter().zip(&into))
            .map(|(a, b)| a - b)
            .collect();
        self.settling = sudden && strongest(&late) > SUDDEN * strongest(&into);
        self.since = 0;
        self.coils = Some(coils);
        Ok((found, lead))
    }

    pub fn lines(&self) -> Vec<String> {
        let mut lines = Vec::new();
        for (id, battery) in &self.batteries {
            let Some(bar) = self.bars.get(id) else {
                continue;
            };
            let current = bar.current;
            let volts = battery.emf() - battery.resistance() * current;
            let state = if battery.dead() {
                "DETRUITE: SON ACIDE A BOUILLI"
            } else if battery.level() == 0.0 {
                "VIDE"
            } else if current < -NOTHING {
                "ELLE SE RECHARGE"
            } else if current.abs() < NOTHING {
                "AUCUNE BOUCLE FERMEE, PAS DE COURANT"
            } else if volts < 0.3 * battery.emf() {
                "COURT CIRCUIT: ELLE CHAUFFE PLUS QUE LE RESTE"
            } else {
                "ELLE DEBITE"
            };
            lines.push(format!(
                "BATTERIE {:.1} V: {current:.1} A SOUS {volts:.1} V, CHARGE {:.0} %, {:.0} C",
                battery.emf(),
                100.0 * battery.level(),
                battery.temperature() - 273.15
            ));
            lines.push(state.into());
        }
        if self.leak > NOTHING {
            lines.push(format!(
                "L EAU CONDUIT {:.1} A ET SE DECOMPOSE ({:.1} KG DE SEL DISSOUS)",
                self.leak, self.salt
            ));
        } else if self.salt > 0.0 {
            lines.push(format!("EAU SALEE: {:.1} KG DE SEL DISSOUS", self.salt));
        }
        let mut live: Vec<&Bar> = (self.bars.values())
            .filter(|bar| bar.metal.is_some() && bar.current > NOTHING)
            .collect();
        live.sort_by(|a, b| b.power.total_cmp(&a.power));
        for bar in live.iter().take(4) {
            let guess = match bar.metal {
                Some(metal) if metal.estimated() => " (RESISTANCE ESTIMEE)",
                _ => "",
            };
            lines.push(format!(
                "{}: {:.0} A, RECOIT {:.0} W, SURFACE A {:.0} C{guess}",
                bar.name,
                bar.current,
                bar.power,
                bar.heat - 273.15
            ));
        }
        for amplifier in &self.amplifiers {
            let state = if amplifier.current < NOTHING {
                "BLOQUE, RIEN NE COMMANDE SA BASE"
            } else if amplifier.saturated {
                "SATURE, IL LAISSE TOUT PASSER"
            } else {
                "IL AMPLIFIE"
            };
            let kind = if amplifier.npn { "NPN" } else { "PNP" };
            if let Some(gate) = amplifier.gate {
                let kind = if amplifier.npn { "N" } else { "P" };
                lines.push(format!(
                    "TRANSISTOR A EFFET DE CHAMP {kind}: GRILLE {gate:.1} V, {:.1} A SOUS {:.1} V",
                    amplifier.current, amplifier.volts
                ));
                lines.push(if amplifier.current < NOTHING {
                    "FERME: LA GRILLE N OUVRE PAS LE CANAL".into()
                } else {
                    "OUVERT PAR SA GRILLE, QUI NE PREND AUCUN COURANT".into()
                });
                continue;
            }
            lines.push(format!(
                "TRANSISTOR {kind}: BASE {:.0} MA, COLLECTEUR {:.1} A SOUS {:.1} V",
                1e3 * amplifier.drive,
                amplifier.current,
                amplifier.volts
            ));
            lines.push(state.into());
        }
        let mut working: Vec<Working> = self.junctions().filter(|w| !w.amplifies).collect();
        working.sort_by(|a, b| {
            (b.volts * b.current)
                .abs()
                .total_cmp(&(a.volts * a.current).abs())
        });
        for Working {
            matter,
            volts,
            current,
            sun,
            lamp,
            ..
        } in working.into_iter().take(7)
        {
            let name = matter.name();
            let power = volts * current;
            lines.push(if power < -0.01 {
                format!(
                    "PANNEAU SOLAIRE: FOURNIT {:.1} W ({:.0} A SOUS {volts:.2} V)",
                    -power, -current
                )
            } else if current < -NOTHING && (sun > 0.0 || lamp > 0.0) {
                format!(
                    "CELLULE {name} ECLAIREE: {:.0} MA SOUS {volts:.2} V",
                    -1e3 * current
                )
            } else if current > NOTHING && matter.light() > 0.0 {
                format!(
                    "{name}: ECLAIRE {:.1} W ({current:.1} A SOUS {volts:.1} V)",
                    matter.light() * power
                )
            } else if current > NOTHING {
                format!("DIODE {name}: PASSANTE, {current:.1} A SOUS {volts:.2} V")
            } else if volts < -0.5 {
                format!("DIODE {name}: BLOQUEE, {:.1} V A REBOURS", -volts)
            } else if sun > 0.0 && name == "SILICIUM" {
                format!("PANNEAU SOLAIRE: A VIDE, {volts:.2} V, FERMEZ LA BOUCLE")
            } else {
                format!("DIODE {name}: AUCUN COURANT")
            });
        }
        self.chip_lines(&mut lines);
        if let Some((volts, amps, _)) = self.shocked {
            let effect = match shock(amps) {
                Shock::Nothing => "RIEN DE SENTI",
                Shock::Felt => "PICOTEMENT",
                Shock::Painful => "DOULEUR, MUSCLES CONTRACTES",
                Shock::Deadly => "DANGER DE MORT",
            };
            lines.push(format!(
                "LE JOUEUR TOUCHE {volts:.0} V: {:.0} MA, {effect}",
                1e3 * amps
            ));
        }
        for (_, current, volts) in self.arcs() {
            lines.push(format!(
                "ARC ELECTRIQUE: {current:.0} A SOUS {volts:.0} V, ECARTE PLUS POUR L ETEINDRE"
            ));
        }
        if let Some((energy, _)) = self.sparked {
            lines.push(format!(
                "ETINCELLE: {energy:.2} J, LE CHAMP DU COURANT COUPE"
            ));
        }
        if let Some(name) = self.cut {
            lines.push(format!("{name}: FONDU PAR LE COURANT, CIRCUIT COUPE"));
        }
        lines
    }

    /// Bornes des batteries, et électrons, qui vont du moins au plus par l'extérieur.
    pub fn drawn(&self) -> Vec<Drawn> {
        let mut drawn = Vec::new();
        // La lueur des DEL : une enveloppe autour de leurs deux pièces.
        for working in self.junctions() {
            let power = working.matter.light() * working.volts * working.current;
            if power < 0.05 {
                continue;
            }
            let color = if working.matter.name() == "DEL ROUGE" {
                [1.0, 0.12, 0.08]
            } else {
                [0.25, 0.45, 1.0]
            };
            for id in working.parts {
                let Some(bar) = self.bars.get(&id) else {
                    continue;
                };
                let swell = 0.01 * power.cbrt().clamp(0.5, 3.0);
                drawn.push(Drawn {
                    position: bar.world(bar.middle),
                    orientation: bar.pose.1,
                    visual: Visual {
                        mesh: Mesh::Cube,
                        scale: bar.size + DVec3::splat(swell),
                        color,
                        opacity: 0.45,
                        material: None,
                    },
                });
            }
        }
        let mut put = |position, orientation, mesh, scale, color| {
            drawn.push(Drawn {
                position,
                orientation,
                visual: Visual {
                    mesh,
                    scale,
                    color,
                    opacity: 1.0,
                    material: None,
                },
            });
        };
        for spark in &self.sparks {
            // De moins en moins large en s'éteignant.
            let wide = 0.02 * spark.energy.cbrt().clamp(0.5, 4.0) * (1.0 - spark.age / FLASH);
            for k in 0..7 {
                let turn = 2.4 * f64::from(k);
                let out = DVec3::new(turn.cos(), turn.sin(), 0.3 * f64::from(k % 3));
                let at = spark.place
                    + if k == 0 {
                        DVec3::ZERO
                    } else {
                        1.5 * wide * out
                    };
                let size = if k == 0 { wide } else { 0.3 * wide };
                let color = [0.85, 0.92, 1.0];
                put(at, DQuat::IDENTITY, Mesh::Sphere, DVec3::splat(size), color);
            }
        }
        for (place, current, _) in self.arcs() {
            let wide = 0.004 * current.cbrt().clamp(1.0, 8.0);
            let color = [0.80, 0.88, 1.0];
            let mesh = Mesh::Sphere;
            put(place, DQuat::IDENTITY, mesh, DVec3::splat(wide), color);
        }
        for id in self.batteries.keys() {
            let Some(bar) = self.bars.get(id) else {
                continue;
            };
            for (side, color) in [(-1.0, [0.10, 0.20, 0.75]), (1.0, [0.85, 0.10, 0.10])] {
                let at = bar.world(side * 0.42 * bar.length() * bar.axis);
                let at = at + DVec3::Z * (bar.top() + 0.004);
                put(at, bar.pose.1, Mesh::Sphere, DVec3::splat(0.02), color);
            }
        }
        for bar in self.bars.values().filter(|bar| bar.metal.is_some()) {
            let Some(block) = bar.block.as_ref().filter(|_| bar.current > NOTHING) else {
                continue;
            };
            let up = bar.pose.1.inverse() * DVec3::Z;
            let ceiling = 0.5 * up.abs().dot(bar.size);
            for ((center, size), flow) in block.centers().iter().zip(block.sizes()).zip(&bar.flows)
            {
                let Some(way) = flow.try_normalize() else {
                    continue;
                };
                // Seules les mailles du dessus se voient ; courant de la maille, en A.
                let length = way.abs().dot(*size);
                let on_top = center.dot(up) + 0.5 * up.abs().dot(*size) > ceiling - 2e-3;
                if !on_top || flow.length() / length < 0.03 * bar.current {
                    continue;
                }
                let middle = bar.world(*center);
                let lift = bar.top() - (middle - bar.world(DVec3::ZERO)).z + 0.006;
                let way = bar.pose.1 * way;
                // Le même pas d'une maille à l'autre, compté le long du courant.
                let start = way.dot(middle) - 0.5 * length;
                let mut place = start + (-self.drift - start).rem_euclid(SPACING);
                while place < start + length {
                    let at = middle + way * (place - way.dot(middle)) + DVec3::Z * lift;
                    let color = [0.98, 0.90, 0.20];
                    put(
                        at,
                        DQuat::IDENTITY,
                        Mesh::Sphere,
                        DVec3::splat(0.008),
                        color,
                    );
                    place += SPACING;
                }
            }
        }
        drawn
    }

    /// Tension de toutes les batteries en série, en V.
    fn highest(&self) -> f64 {
        self.batteries.values().map(Battery::emf).sum()
    }

    /// Tension (V) et courant (A) les plus faibles d'un arc entre deux pièces : la moyenne de leurs
    /// métaux, un seul des deux s'usant à la fois. Une borne compte comme le métal qui la touche.
    fn arc_between(&self, parts: [PartId; 2]) -> [f64; 2] {
        let metals = parts.map(|id| self.bars.get(&id).and_then(|bar| bar.metal));
        let known: Vec<[f64; 2]> = metals.iter().flatten().map(Conductor::arc).collect();
        let known = if known.is_empty() {
            vec![Conductor::unknown_metal().arc()]
        } else {
            known
        };
        [0, 1].map(|k| known.iter().map(|arc| arc[k]).sum::<f64>() / known.len() as f64)
    }

    fn chip_lines(&self, lines: &mut Vec<String>) {
        let library = chip::library();
        for (id, bar) in &self.bars {
            let Some(item) = bar.item else { continue };
            if item == Item::Capacitor {
                lines.push(format!(
                    "CONDENSATEUR {:.0} MF: {:.1} V",
                    1e3 * bar.farads(),
                    self.charge.get(id).copied().unwrap_or(0.0)
                ));
                continue;
            }
            let holder = match item {
                Item::Microcontroller => Some(*id),
                _ => self.memories.get(id).and_then(|m| m[0]),
            };
            let program = holder.map(|holder| {
                let rank = self.programs.get(&holder).copied().unwrap_or(0);
                library.0[rank % library.0.len()].name.as_str()
            });
            let state = self.chips.get(id);
            lines.push(match (state, program) {
                (Some(chip), _) if chip.burnt => {
                    format!("{}: GRILLEE, PLUS DE {MOST:.0} V", bar.name)
                }
                (_, None) => format!("{}: AUCUN PROGRAMME, ACCOLER UNE FLASH", bar.name),
                (Some(chip), Some(program)) if chip.powered => format!(
                    "{}: PROGRAMME {program}, ALIMENTE EN {:.1} V",
                    bar.name, chip.supply
                ),
                (_, Some(program)) => format!(
                    "{}: PROGRAMME {program}, PAS ALIMENTE ({LEAST:.0} A {MOST:.0} V AUX BOUTS)",
                    bar.name
                ),
            });
            if let Some(chip) = state.filter(|chip| chip.powered) {
                let pins: Vec<&str> = (chip.cpu.pins.iter())
                    .map(|pin| match pin {
                        Pin::Input => "-",
                        Pin::Low => "0",
                        Pin::High => "1",
                    })
                    .collect();
                lines.push(format!("BROCHES 0 A 7: {}", pins.join(" ")));
                if let Some(shown) = chip.cpu.shown {
                    lines.push(format!(
                        "LA PUCE AFFICHE: {}",
                        (shown * 100.0).round() / 100.0
                    ));
                }
            }
        }
        lines.extend(library.1.iter().cloned());
    }

    /// Les DEL qui éclairent.
    fn lamps(&self) -> impl Iterator<Item = Lamp> + '_ {
        self.links.iter().filter_map(|link| {
            let (p, _) = junction(&self.bars, link)?;
            let bar = &self.bars[&link.parts[0]];
            let matter = self.bars[&link.parts[p]].doped?.0;
            let current = if p == 0 { link.current } else { -link.current };
            let power = matter.light() * link.volts * current;
            (power > DARK).then(|| Lamp {
                parts: link.parts.map(Some),
                place: bar.world(link.places[0]),
                power,
                area: link.area,
                light: Light::Line(matter),
            })
        })
    }

    /// Les jonctions, avec leur tension et leur courant du côté P au côté N.
    pub(super) fn junctions(&self) -> impl Iterator<Item = Working> + '_ {
        self.links.iter().filter_map(|link| {
            let (p, _) = junction(&self.bars, link)?;
            Some(Working {
                parts: link.parts,
                amplifies: link.amplifies,
                matter: self.bars[&link.parts[p]].doped?.0,
                volts: link.volts,
                current: if p == 0 { link.current } else { -link.current },
                sun: link.sun,
                lamp: link.lamp,
            })
        })
    }

    /// Vrai si les batteries, en série, peuvent entretenir un arc : un contact qui s'ouvre est alors
    /// suivi à chaque pas.
    fn can_arc(&self) -> bool {
        let least = (self.bars.values().filter_map(|bar| bar.metal))
            .map(|metal| metal.arc()[0])
            .fold(f64::INFINITY, f64::min);
        self.driven() && self.highest() > least
    }

    /// Les arcs qui durent : place, courant (A) et tension (V).
    pub(super) fn arcs(&self) -> impl Iterator<Item = (DVec3, f64, f64)> {
        self.links.iter().filter_map(|link| {
            let current = link.current.abs();
            if !matches!(link.hold, Hold::Arc(_)) || current < self.arc_between(link.parts)[1] {
                return None;
            }
            let [a, b] = [0, 1].map(|k| (self.bars.get(&link.parts[k]), link.places[k]));
            let middle = 0.5 * (a.0?.world(a.1) + b.0?.world(b.1));
            Some((middle, current, current * link.resistance))
        })
    }

    /// Vrai si les pièces d'un circuit à batterie viennent d'être refaites, donc sans courant.
    pub(super) fn emptied(&self) -> bool {
        self.fresh && !self.batteries.is_empty()
    }

    /// Vrai si une batterie est là, sans encore faire passer de courant.
    pub(super) fn idle(&self) -> bool {
        !self.driven() && !self.batteries.is_empty()
    }

    /// Vrai si une batterie fait passer un courant.
    pub(super) fn driven(&self) -> bool {
        !self.trail.is_empty()
    }

    /// Chaleur produite par tous les courants, en W.
    #[cfg(test)]
    pub fn heat(&self) -> f64 {
        self.bars.values().map(|bar| bar.power).sum()
    }

    /// Courant débité par la première batterie, en A.
    #[cfg(test)]
    pub fn supplied(&self) -> f64 {
        (self.batteries.keys().next())
            .and_then(|id| self.bars.get(id))
            .map_or(0.0, |bar| bar.current)
    }
}

impl Scene {
    /// Calcule les courants, s'ils ont pu changer.
    pub(super) fn conduct(&mut self) {
        // Une batterie, ou un semi-conducteur que le soleil peut faire débiter.
        let is_battery = |o: &Object| {
            (o.visual.material).is_some_and(|m| {
                m.name == BATTERY
                    || Item::named(m.name).is_some()
                    || Semiconductor::doped(m.name).is_some()
            })
        };
        let near_magnets = self.magnetic.stirred();
        if near_magnets.is_empty() && !self.objects.values().any(is_battery) {
            if !self.circuit.bars.is_empty() {
                self.circuit = Circuit {
                    cut: self.circuit.cut,
                    salt: self.circuit.salt,
                    soaked: std::mem::take(&mut self.circuit.soaked),
                    sparks: std::mem::take(&mut self.circuit.sparks),
                    sparked: self.circuit.sparked,
                    programs: std::mem::take(&mut self.circuit.programs),
                    ..Circuit::default()
                };
            }
            return;
        }
        self.weigh();
        self.circuit.since += 1;
        // Une tension née du mouvement change à chaque pas, un courant qui s'établit aussi.
        let moving = !self.circuit.fields.is_empty()
            || self.circuit.switched
            || self.circuit.glowed
            || self.circuit.settling
            || self.circuit.emptied()
            || !self.circuit.eddies.is_empty()
            || self.circuit.can_arc() && self.rewired(&self.conductors());
        if moving || self.circuit.steps.is_multiple_of(EVERY) {
            let (rewired, result) = self.rewire(near_magnets);
            let rewired = std::mem::take(&mut self.circuit.fresh) || rewired;
            if rewired || self.circuit.steps.is_multiple_of(EVERY) {
                self.dip();
            }
            // Le fer proche d'un circuit qui va se fermer : il retient le courant dès le premier pas.
            if rewired && self.circuit.idle() {
                self.magnetic_pieces();
            }
            self.illuminate();
            let fire = &self.fire;
            let surface = |id| fire.as_ref().and_then(|f| f.surface(id)).unwrap_or(AMBIENT);
            let (circuit, slabs) = (&mut self.circuit, &mut self.magnetic.slabs);
            let mut settled = result.and_then(|()| circuit.settle(surface, slabs));
            let fast = circuit.swept_fast();
            if settled.is_ok() && !fast.is_empty() {
                settled = (circuit.sweep(&fast)).and_then(|()| circuit.settle(surface, slabs));
            }
            if settled.is_ok() {
                settled = circuit.whirl(surface, slabs);
            }
            if let Err(error) = settled {
                for bar in self.circuit.bars.values_mut() {
                    (bar.power, bar.current) = (0.0, 0.0);
                    bar.flows.clear();
                }
                self.circuit.trail.clear();
                self.circuit.entered.clear();
                self.circuit.carried.clear();
                self.broken = Some(format!("COURANT: {error}"));
            }
            let shone: Vec<f64> = self.sources().iter().map(|lamp| lamp.power).collect();
            let changed = shone.len() != self.circuit.shone.len()
                || (shone.iter().zip(&self.circuit.shone))
                    .any(|(a, b)| (a - b).abs() > 0.05 * a.max(*b));
            self.circuit.glowed = changed;
            self.kindle();
            self.shake();
        }
    }

    /// Les DEL allumées, les flammes et les pièces chauffées au rouge.
    fn sources(&self) -> Vec<Lamp> {
        let mut sources: Vec<Lamp> = self.circuit.lamps().collect();
        let Some(fire) = &self.fire else {
            return sources;
        };
        sources.extend(fire.glows().map(|glow| Lamp {
            parts: [glow.part; 2],
            place: glow.place,
            power: glow.power,
            area: glow.area,
            light: Light::Warm(glow.temperature),
        }));
        sources
    }

    /// La lumière que reçoit chaque jonction, du soleil et des autres sources : le côté N,
    /// mince comme dans une cellule, doit les regarder. Sa face est vue en neuf points, pour
    /// une ombre partielle.
    fn illuminate(&mut self) {
        let sun = crate::sun::direction();
        let lamps = self.sources();
        let lit: Vec<(usize, f64, f64, f64)> = (self.circuit.links.iter().enumerate())
            .filter_map(|(rank, link)| {
                let (p, n) = junction(&self.circuit.bars, link)?;
                let toward_n = if p == 0 { link.normal } else { -link.normal };
                let top = &self.circuit.bars[&link.parts[n]];
                let center = top.world(DVec3::ZERO);
                // La face extérieure de la pièce N, et ses deux autres axes.
                let local = top.pose.1.inverse() * toward_n;
                let axis = local.abs().max_position();
                let out = 0.5 * top.size[axis] * local[axis].signum();
                let face: [DVec3; 9] = std::array::from_fn(|i| {
                    let mut at = DVec3::ZERO;
                    at[axis] = out + 1e-4 * local[axis].signum();
                    at[(axis + 1) % 3] = (i % 3) as f64 / 3.0 - 1.0 / 3.0;
                    at[(axis + 2) % 3] = (i / 3) as f64 / 3.0 - 1.0 / 3.0;
                    at[(axis + 1) % 3] *= top.size[(axis + 1) % 3];
                    at[(axis + 2) % 3] *= top.size[(axis + 2) % 3];
                    center + top.pose.1 * at
                });
                let facing = toward_n.dot(sun).max(0.0);
                let bright = if facing == 0.0 {
                    0.0
                } else {
                    let clear = face.iter().filter(|eye| self.aim(**eye, sun).is_none());
                    facing * clear.count() as f64 / 9.0
                };
                let low = self.circuit.bars[&link.parts[p]].doped?.0;
                let high = top.doped?.0;
                let (mut lamp, mut received) = (0.0, SUNSHINE * bright);
                let other = |source: &&Lamp| {
                    !(source.parts.iter().flatten()).any(|part| link.parts.contains(part))
                };
                for source in lamps.iter().filter(other) {
                    for eye in face {
                        let away = source.place - eye;
                        let reach = away.length();
                        let toward = away / reach.max(1e-6);
                        let facing = toward_n.dot(toward).max(0.0);
                        let hidden = facing > 0.0
                            && self.aim(eye, toward).is_some_and(|hit| {
                                hit.distance < reach
                                    && hit
                                        .part
                                        .is_none_or(|part| !source.parts.contains(&Some(part)))
                            });
                        if facing == 0.0 || hidden {
                            continue;
                        }
                        // La source rayonne de tous côtés ; au plus près, toute sa puissance
                        // passe par sa propre surface.
                        let spread = 4.0 * std::f64::consts::PI * reach * reach;
                        let irradiance = source.power * facing / (spread + source.area) / 9.0;
                        received += irradiance;
                        lamp += match source.light {
                            Light::Line(matter) => low.harvest(&high, irradiance, &matter),
                            Light::Warm(t) => low.glow(&high, irradiance, t),
                        };
                    }
                }
                Some((rank, bright, lamp, ABSORBED * received * link.area))
            })
            .collect();
        self.circuit.shone = lamps.iter().map(|lamp| lamp.power).collect();
        for (rank, sun, lamp, warmth) in lit {
            let link = &mut self.circuit.links[rank];
            (link.sun, link.lamp, link.warmth) = (sun, lamp, warmth);
        }
    }

    /// Refait les contacts si une pièce a bougé ; vrai si c'est le cas.
    pub(super) fn rewire(&mut self, near: BTreeSet<PartId>) -> (bool, Result<(), ElectricError>) {
        let poses = self.conductors();
        let near = self.couple(&poses, near);
        let skin = self.circuit.highest() / (PIERCING * SWELLING);
        let rusted = self.attack.thicker(skin);
        if !self.rewired(&poses)
            && near == self.circuit.near_magnets
            && rusted == self.circuit.rusted
        {
            return (false, Ok(()));
        }
        self.circuit.rusted = rusted;
        let result = self.wire(poses, &near);
        self.circuit.near_magnets = near;
        (true, result)
    }

    /// Fait passer le courant, chauffe ce qu'il traverse et retire ce qu'il fait fondre.
    pub(super) fn electrify(&mut self) -> Result<(), SimulationError> {
        self.dissolve()?;
        // Un aimant qui bouge l'a déjà fait calculer dans ce pas.
        if !std::mem::take(&mut self.circuit.ready) {
            self.conduct();
        }
        if self.circuit.bars.is_empty() {
            return Ok(());
        }
        self.circuit.steps += 1;
        self.circuit.drift = (self.circuit.drift + 0.25 * TIME_STEP).rem_euclid(SPACING);
        if let Some((.., left)) = &mut self.circuit.shocked {
            *left -= TIME_STEP;
            if *left <= 0.0 {
                self.circuit.shocked = None;
            }
        }
        if let Some((_, left)) = &mut self.circuit.sparked {
            *left -= TIME_STEP;
            if *left <= 0.0 {
                self.circuit.sparked = None;
            }
        }
        self.circuit.sparks.retain_mut(|spark| {
            spark.age += TIME_STEP;
            spark.age < FLASH
        });
        for (id, battery) in &mut self.circuit.batteries {
            let current = self.circuit.bars.get(id).map_or(0.0, |bar| bar.current);
            battery.advance(current, TIME_STEP, AMBIENT);
        }
        self.compute();
        self.warm_up()
    }

    /// Les mémoires qu'une puce touche : la flash du programme, et la RAM.
    fn find_memories(
        &self,
        bars: &BTreeMap<PartId, Bar>,
        poses: &BTreeMap<PartId, (DVec3, DQuat)>,
    ) -> BTreeMap<PartId, [Option<PartId>; 2]> {
        let mut found = BTreeMap::new();
        for (&id, bar) in bars {
            if !matches!(bar.item, Some(Item::Microcontroller | Item::Microprocessor)) {
                continue;
            }
            let Some(&(position, turn)) = poses.get(&id) else {
                continue;
            };
            let touches = (self.structures).touching(
                &self.simulation,
                &*self.objects[&id].shape,
                position,
                turn,
            );
            let mut memories = [None; 2];
            for touch in touches {
                let Support::Part(other) = touch.support else {
                    continue;
                };
                let name = (self.objects.get(&other)).and_then(|o| o.visual.material);
                match name.map(|m| m.name) {
                    Some(FLASH_CHIP) => memories[0] = Some(other),
                    Some(RAM) => memories[1] = Some(other),
                    _ => {}
                }
            }
            found.insert(id, memories);
        }
        found
    }

    /// Fait avancer les puces d'un pas, d'après les tensions du dernier calcul.
    fn compute(&mut self) {
        let circuit = &mut self.circuit;
        circuit.switched = false;
        let library = chip::library();
        for (&id, bar) in &circuit.bars {
            let Some(item) = bar.item else { continue };
            if item == Item::Capacitor {
                if let [low, high] = bar.volts[..] {
                    // Ce qui tombe aux bornes de la résistance série n'est pas chargé.
                    let held = circuit.charge.entry(id).or_default();
                    let stored = TIME_STEP / bar.farads();
                    *held += (high - low - *held) * stored / (stored + SERIES);
                }
                // Tant qu'il se charge, le circuit est refait à chaque pas.
                circuit.switched |= bar.current > NOTHING;
                continue;
            }
            if bar.volts.len() != CHIP_NODES {
                continue;
            }
            let supply = bar.volts[VCC] - bar.volts[GND];
            let memories = circuit.memories.get(&id).copied().unwrap_or_default();
            let state = circuit.chips.entry(id).or_default();
            state.burnt |= supply > MOST;
            let powered = !state.burnt && supply >= LEAST;
            let before = (state.powered, state.cpu.pins);
            state.powered = powered;
            state.supply = supply;
            if powered {
                // Un microprocesseur n'a ni programme ni mémoire à lui.
                let program = match item {
                    Item::Microcontroller => Some(id),
                    _ => memories[0],
                };
                let program = program.and_then(|holder| {
                    let rank = circuit.programs.get(&holder).copied().unwrap_or(0);
                    library.0.get(rank % library.0.len())
                });
                let volts = std::array::from_fn(|pin| bar.volts[pin] - bar.volts[GND]);
                let memory: &mut [f64] = match memories[1] {
                    Some(ram) => {
                        let cells = circuit.ram.entry(ram).or_default();
                        cells.resize(CELLS, 0.0);
                        cells
                    }
                    None if item == Item::Microcontroller => {
                        state.own.resize(OWN, 0.0);
                        &mut state.own
                    }
                    None => &mut [],
                };
                if let Some(program) = program {
                    let clock = item.clock();
                    (state.cpu).run(program, TIME_STEP, clock, supply, volts, memory);
                }
            } else {
                // Sans courant, le processeur repart de zéro et la RAM s'efface.
                state.cpu = Processor::default();
                state.own.clear();
                if let Some(ram) = memories[1] {
                    circuit.ram.remove(&ram);
                }
            }
            circuit.switched |= before != (state.powered, state.cpu.pins);
        }
    }

    /// Change le programme d'une puce ou d'une flash ; rien pour une autre pièce.
    pub(super) fn next_program(&mut self, id: PartId) -> Option<&'static str> {
        let name = self.objects.get(&id)?.visual.material?.name;
        if name != FLASH_CHIP && Item::named(name) != Some(Item::Microcontroller) {
            return None;
        }
        let rank = self.circuit.programs.entry(id).or_default();
        *rank = (*rank + 1) % chip::library().0.len();
        // Les puces qui lisent ce programme repartent du début ; une grillée le reste.
        let circuit = &mut self.circuit;
        for (&chip, state) in &mut circuit.chips {
            let flash = circuit.memories.get(&chip).and_then(|found| found[0]);
            if chip == id || flash == Some(id) {
                state.cpu = Processor::default();
            }
        }
        self.circuit.switched = true;
        Some("PROGRAMME SUIVANT   (U ENCORE: LE SUIVANT)")
    }

    /// Une étincelle allume la nappe de combustible toute proche : il suffit de 0,2 mJ.
    fn kindle(&mut self) {
        let fresh: Vec<DVec3> = (self.circuit.sparks.iter())
            .filter(|spark| spark.age == 0.0)
            .map(|spark| spark.place)
            .chain(self.circuit.arcs().map(|(place, ..)| place))
            .collect();
        if let Some(fire) = &mut self.fire {
            for x in fresh {
                fire.spark(x, KINDLING);
            }
        }
    }

    /// Ajoute aux métaux proches d'un aimant ceux qu'un fort courant côtoie : s'il change, il y
    /// en fait naître un autre.
    fn couple(
        &mut self,
        poses: &BTreeMap<PartId, (DVec3, DQuat)>,
        mut near: BTreeSet<PartId>,
    ) -> BTreeSet<PartId> {
        let circuit = &mut self.circuit;
        let step = circuit.steps;
        if step.is_multiple_of(EVERY) {
            // Un circuit ouvert peut se fermer d'un coup : ce qui l'entoure est prêt d'avance.
            let idle = circuit.idle();
            let strong: Vec<(DVec3, DVec3)> = (circuit.bars.values())
                .filter(|bar| bar.current.abs() > INDUCING || idle && !bar.ports.is_empty())
                .map(|bar| {
                    let turn = bar.pose.1;
                    let half = 0.5 * bar.size;
                    let reach = (turn * (DVec3::X * half.x)).abs()
                        + (turn * (DVec3::Y * half.y)).abs()
                        + (turn * (DVec3::Z * half.z)).abs();
                    let middle = bar.world(DVec3::ZERO);
                    (middle - reach - COUPLED, middle + reach + COUPLED)
                })
                .collect();
            if !strong.is_empty() {
                for (id, (position, turn)) in poses {
                    let (low, high) = bounds(&*self.objects[id].shape, *position, *turn);
                    let close =
                        |(a, b): &(DVec3, DVec3)| low.cmple(*b).all() && high.cmpge(*a).all();
                    if strong.iter().any(close) {
                        circuit.coupled.insert(*id, step);
                    }
                }
            }
            circuit
                .coupled
                .retain(|id, seen| *seen + COUPLING > step && poses.contains_key(id));
        }
        near.extend(circuit.coupled.keys());
        near
    }

    /// Le sel posé dans le bassin s'y dissout, et l'eau conduit mieux.
    fn dissolve(&mut self) -> Result<(), SimulationError> {
        if !(self.tank.as_ref()).is_some_and(|tank| tank.liquid() == Liquid::Water) {
            return Ok(());
        }
        let salt: Vec<PartId> = (self.objects.iter())
            .filter(|(_, o)| o.visual.material.is_some_and(|m| m.name == SALT))
            .map(|(id, _)| *id)
            .collect();
        for id in salt {
            if self.near(id).is_none_or(|near| near.wet.is_none()) {
                continue;
            }
            let object = &self.objects[&id];
            let (low, high) = bounds(&*object.shape, DVec3::ZERO, DQuat::IDENTITY);
            let (thickness, mass) = ((high - low).min_element(), object.mass);
            let soaked = self.circuit.soaked.entry(id).or_default();
            *soaked += TIME_STEP;
            if *soaked * DISSOLVING > 0.5 * thickness {
                self.circuit.soaked.remove(&id);
                self.circuit.salt += mass;
                self.remove_part(id)?;
            }
        }
        Ok(())
    }

    /// Conductivité de l'eau, en S/m : celle du robinet, et celle du sel dissous (NaCl à 25 °C).
    fn water_conductivity(&self) -> f64 {
        let volume = self.tank.as_ref().map_or(0.0, super::water::Tank::volume);
        if self.circuit.salt == 0.0 || volume == 0.0 {
            return TAP_WATER;
        }
        // En mol/L, borné par la saturation ; S·cm²/mol, ajusté sur 107 à 0,1 et 86 à 1 mol/L.
        let strength = (self.circuit.salt / SALT_MOLE / (1e3 * volume)).min(5.4);
        TAP_WATER + 0.1 * strength * 126.4 / (1.0 + 0.5 * strength.sqrt())
    }

    /// Ce qui trempe dans l'eau : une électrode vue comme une sphère de même surface,
    /// `R = 1 / (4 π σ a)`.
    fn dip(&mut self) {
        self.circuit.dips.clear();
        let watery = match &self.tank {
            Some(tank) => matches!(tank.liquid(), Liquid::Water | Liquid::Boiling),
            None => self.flood.is_some(),
        };
        if !watery {
            return;
        }
        let conductivity = self.water_conductivity();
        let mut dips = Vec::new();
        for (&id, bar) in self.circuit.bars.iter().filter(|(_, bar)| bar.nodes() > 0) {
            let Some((_, share)) = self.near(id).and_then(|near| near.wet) else {
                continue;
            };
            let resist = |radius: f64| 1.0 / (4.0 * std::f64::consts::PI * conductivity * radius);
            if bar.metal.is_some() {
                let radius = (share * bar.surface / (4.0 * std::f64::consts::PI)).sqrt();
                dips.push(Dip {
                    part: id,
                    nodes: (0..bar.nodes()).collect(),
                    resistance: resist(radius.max(1e-3)),
                });
            } else {
                dips.extend([0, 1].map(|pole| Dip {
                    part: id,
                    nodes: vec![pole],
                    resistance: resist(POLE_RADIUS),
                }));
            }
        }
        self.circuit.dips = dips;
    }

    /// Relève la force qui presse les pièces du circuit l'une contre l'autre.
    fn weigh(&mut self) {
        let bars = &self.circuit.bars;
        if bars.is_empty() {
            return;
        }
        // Seul ce qui presse les faces compte, pas le frottement : la normale de chaque contact.
        let mut normals: BTreeMap<(PartId, PartId), DVec3> = BTreeMap::new();
        for link in &self.circuit.links {
            let [a, b] = link.parts;
            for k in 0..2 {
                let bar = bars.get(&link.parts[k]);
                if let Some((bar, port)) = bar.and_then(|b| Some((b, b.ports.get(link.nodes[k])?)))
                {
                    normals.insert((a.min(b), a.max(b)), bar.pose.1 * port.normal);
                }
            }
        }
        // Un contact peut être rendu des deux côtés : un total par sens.
        let mut now: BTreeMap<(PartId, PartId), [f64; 2]> = BTreeMap::new();
        for contact in self
            .simulation
            .contact_impulses()
            .iter()
            .filter(|c| !c.impact)
        {
            let (Some(a), Some(b)) = (
                self.structures.part_at(contact.body, contact.part),
                self.structures.part_at(contact.other.0, contact.other.1),
            ) else {
                continue;
            };
            if bars.contains_key(&a) && bars.contains_key(&b) {
                let pair = (a.min(b), a.max(b));
                let push = (normals.get(&pair)).map_or(contact.impulse.length(), |normal| {
                    contact.impulse.dot(*normal).abs()
                });
                now.entry(pair).or_default()[usize::from(a > b)] += push / TIME_STEP;
            }
        }
        let still =
            |id| self.structures.anchored(id) || self.structures.asleep(&self.simulation, id);
        // Endormies, deux pièces se pressent comme avant.
        (self.circuit.loads).retain(|(a, b), load| {
            if !bars.contains_key(a) || !bars.contains_key(b) {
                return false;
            }
            if !now.contains_key(&(*a, *b)) && !(still(*a) && still(*b)) {
                *load *= 1.0 - SMOOTHING;
            }
            true
        });
        for (pair, sums) in now {
            let force = sums[0].max(sums[1]);
            let load = self.circuit.loads.entry(pair).or_insert(force);
            *load += SMOOTHING * (force - *load);
        }
    }

    /// Ce que sent le joueur s'il touche deux pièces de tensions différentes.
    fn shake(&mut self) {
        let Some(player) = &self.player else { return };
        let mut felt: BTreeMap<usize, [f64; 2]> = BTreeMap::new();
        for (body, rank) in player.touched(&self.simulation) {
            let part = self.structures.part_at(body, rank);
            let Some(bar) = part.and_then(|id| self.circuit.bars.get(&id)) else {
                continue;
            };
            if bar.metal.is_none() || bar.volts.is_empty() {
                continue;
            }
            let volts = bar.volts.iter().sum::<f64>() / bar.volts.len() as f64;
            let range = felt.entry(bar.island).or_insert([volts; 2]);
            *range = [range[0].min(volts), range[1].max(volts)];
        }
        let most = felt
            .values()
            .map(|[low, high]| high - low)
            .fold(0.0, f64::max);
        if most > 1.0 {
            let amps = most / body_resistance(most, false);
            self.circuit.shocked = Some((most, amps, REMEMBERED));
        }
    }

    /// Les pièces qui conduisent, et où elles sont.
    pub(super) fn conductors(&self) -> BTreeMap<PartId, (DVec3, DQuat)> {
        (self.objects.iter())
            .filter(|(_, o)| {
                // Les isolants de grille comptent aussi : les déplacer change le circuit.
                let conducts = |m: &Material| {
                    metal(m).is_some()
                        || m.name == BATTERY
                        || INSULATORS.contains(&m.name)
                        || Item::named(m.name).is_some()
                        || m.name == RAM
                        || m.name == FLASH_CHIP
                };
                o.visual.material.is_some_and(conducts)
            })
            .filter_map(|(&id, _)| Some((id, self.placed(id)?)))
            .collect()
    }

    /// Vrai si une pièce qui conduit a bougé, ou si l'une est venue ou partie.
    fn rewired(&self, now: &BTreeMap<PartId, (DVec3, DQuat)>) -> bool {
        let old = &self.circuit.poses;
        old.len() != now.len()
            || now.iter().any(|(id, (position, turn))| {
                old.get(id).is_none_or(|(x, q)| {
                    position.distance(*x) > MOVED || turn.angle_between(*q) > MOVED
                })
            })
    }

    /// Les grilles : sur une base, une plaque isolante mince, et de l'autre côté un métal.
    fn find_gates(
        &self,
        bars: &BTreeMap<PartId, Bar>,
        links: &[Link],
        poses: &BTreeMap<PartId, (DVec3, DQuat)>,
    ) -> Vec<Gate> {
        let insulates = |id: &PartId| {
            (self.objects.get(id).and_then(|o| o.visual.material))
                .is_some_and(|m| INSULATORS.contains(&m.name))
        };
        let touching = |id: PartId| {
            let (position, turn) = poses[&id];
            (self.structures).touching(&self.simulation, &*self.objects[&id].shape, position, turn)
        };
        let mut gates = Vec::new();
        for (_, body, _) in bases(bars, links) {
            for under in touching(body) {
                let Support::Part(plate) = under.support else {
                    continue;
                };
                if !insulates(&plate) || !poses.contains_key(&plate) {
                    continue;
                }
                let [.., normal] = under.axes();
                // Le métal d'en face : un autre contact de la plaque, à peine plus loin.
                let metal = (touching(plate).into_iter()).find_map(|over| {
                    let Support::Part(metal) = over.support else {
                        return None;
                    };
                    let bar = bars.get(&metal)?;
                    let across = (over.center() - under.center()).dot(normal).abs();
                    (metal != body
                        && bar.doped.is_none()
                        && bar.metal.is_some()
                        // Sans aucun contact, elle n'a pas de tension dans le circuit.
                        && !bar.ports.is_empty()
                        && (1e-4..=BASE).contains(&across))
                    .then_some(metal)
                });
                if let Some(metal) = metal {
                    gates.push(Gate {
                        body,
                        metal,
                        area: under.area(),
                    });
                    break;
                }
            }
        }
        gates
    }

    /// Une pièce traversée, à la place `pose`.
    fn bar(&self, id: PartId, pose: (DVec3, DQuat)) -> Option<Bar> {
        let object = self.objects.get(&id)?;
        let old = self.circuit.bars.get(&id);
        let mut bar = Bar::new(object, pose, old)?;
        bar.melted = old.map_or(0.0, |old| old.melted);
        Some(bar)
    }

    /// Suit les contacts de proche en proche, à partir des batteries et des métaux proches
    /// d'un aimant.
    fn wire(
        &mut self,
        poses: BTreeMap<PartId, (DVec3, DQuat)>,
        near_magnets: &BTreeSet<PartId>,
    ) -> Result<(), ElectricError> {
        let mut bars = BTreeMap::new();
        let mut reached = Vec::new();
        for (&id, &pose) in &poses {
            let starts = |bar: &Bar| {
                bar.metal.is_none() || bar.doped.is_some() || near_magnets.contains(&id)
            };
            if let Some(bar) = self.bar(id, pose).filter(starts) {
                bars.insert(id, bar);
                reached.push(id);
            }
        }
        let fixings: BTreeMap<(PartId, PartId), Fixing> = (self.structures.fixings())
            .filter_map(|(part, support, fixing)| match support {
                Support::Part(other) => Some(((part.min(other), part.max(other)), fixing)),
                Support::Ground => None,
            })
            .collect();
        let old = std::mem::take(&mut self.circuit.links);
        let loose_magnet = self.loose_magnet();
        let mut links = Vec::new();
        let mut done = BTreeSet::new();
        // Une pièce immobile dont aucune voisine n'a bougé garde ses contacts.
        let mut touched = std::mem::take(&mut self.circuit.touched);
        // Où sont les pièces qui ont bougé, et où elles étaient.
        let mut stirred: Vec<(DVec3, DVec3)> = Vec::new();
        touched.retain(|id, seen| {
            let Some(pose) = poses.get(id) else {
                return false;
            };
            let same = same_place(&seen.pose, pose);
            if !same {
                stirred.push(bounds(&*self.objects[id].shape, seen.pose.0, seen.pose.1));
            }
            same
        });
        stirred.extend(
            (poses.iter())
                .filter(|(id, _)| !touched.contains_key(id))
                .map(|(id, (x, turn))| bounds(&*self.objects[id].shape, *x, *turn)),
        );
        while let Some(id) = reached.pop() {
            let shape = &*self.objects[&id].shape;
            let (position, turn) = poses[&id];
            let (low, high) = bounds(shape, position, turn);
            let known = (touched.get(&id)).filter(|_| {
                stirred
                    .iter()
                    .all(|(a, b)| low.cmpgt(*b + GRAZING).any() || high.cmplt(*a - GRAZING).any())
            });
            let touches = match known {
                Some(seen) => seen.touches.clone(),
                None => {
                    let found = (self.structures).touching(&self.simulation, shape, position, turn);
                    let seen = Touched {
                        pose: poses[&id],
                        touches: found.clone(),
                    };
                    touched.insert(id, seen);
                    found
                }
            };
            done.insert(id);
            for touch in touches {
                let Support::Part(other) = touch.support else {
                    continue;
                };
                // Un contact déjà vu de l'autre côté ne compte qu'une fois.
                if done.contains(&other) {
                    continue;
                }
                let Some(pose) = poses.get(&other) else {
                    continue;
                };
                let new = if bars.contains_key(&other) {
                    None
                } else {
                    let Some(bar) = self.bar(other, *pose) else {
                        continue;
                    };
                    Some(bar)
                };
                let far = new.as_ref().unwrap_or_else(|| &bars[&other]);
                let pair = [&bars[&id], far];
                let lightest = pair[0].mass.min(pair[1].mass);
                let hold = match fixings.get(&(id.min(other), id.max(other))) {
                    Some(Fixing::Weld | Fixing::Whole) => Hold::Joined,
                    // La colle, le mortier et le ciment isolent.
                    Some(Fixing::Glue | Fixing::Mortar | Fixing::Cement) => continue,
                    Some(Fixing::Bolts | Fixing::Nails) => Hold::Clamped(CLAMPED),
                    // Un écrou ou un clou perce la rouille, le poids d'une pièce non.
                    _ if [id, other]
                        .iter()
                        .any(|id| self.circuit.rusted.contains(id)) =>
                    {
                        continue;
                    }
                    _ => Hold::Resting(9.81 * lightest),
                };
                let places = pair.map(|bar| bar.local(touch.center()));
                // Un boîtier isole, sauf à ses bornes.
                let terminals = [0, 1].map(|k| {
                    if pair[k].metal.is_some() {
                        Some(0)
                    } else {
                        pair[k].terminal(places[k])
                    }
                });
                let [Some(first_terminal), Some(second_terminal)] = terminals else {
                    continue;
                };
                let terminals = [first_terminal, second_terminal];
                if let Some(bar) = new {
                    bars.insert(other, bar);
                    reached.push(other);
                }
                let [u, v, normal] = touch.axes();
                // Une longue soudure près d'un aimant est coupée : le courant peut y passer
                // dans un sens d'un côté, dans l'autre plus loin.
                let half = touch.half();
                let long = usize::from(half[1] > half[0]);
                let seams = if hold == Hold::Joined
                    && let Some(width) = loose_magnet
                    && near_magnets.contains(&id)
                    && pair_is_metal(&bars, [id, other])
                {
                    (half[long] / half[1 - long].max(0.5 * width))
                        .ceil()
                        .clamp(1.0, SEAMS)
                } else {
                    1.0
                };
                for seam in 0..seams as usize {
                    let mut half = half;
                    half[long] /= seams;
                    let along = half[long] * (2.0 * seam as f64 + 1.0 - seams);
                    let center = touch.center() + along * [u, v][long];
                    let places = [id, other].map(|part| bars[&part].local(center));
                    let mut nodes = [0; 2];
                    for (k, part) in [id, other].into_iter().enumerate() {
                        let bar = bars.get_mut(&part).expect("pièce suivie");
                        let out = if k == 0 { normal } else { -normal };
                        nodes[k] = if bar.metal.is_some() {
                            bar.ports.push(bar.port(center, [u, v, out], half));
                            bar.ports.len() - 1
                        } else {
                            terminals[k]
                        };
                    }
                    // Toujours dans le même ordre, pour retrouver l'ancien contact.
                    let (mut parts, mut places) = ([id, other], places);
                    if other < id {
                        parts.reverse();
                        places.reverse();
                        nodes.reverse();
                    }
                    let wider = old.iter().find(|link| {
                        link.parts == parts
                            && (0..2).all(|k| link.places[k].distance(places[k]) < SAME)
                    });
                    links.push(Link {
                        parts,
                        nodes,
                        places,
                        area: touch.area() / seams,
                        hold,
                        wider: wider.map_or(1.0, |link| link.wider),
                        resistance: f64::INFINITY,
                        current: wider.map_or(0.0, |link| link.current),
                        normal: if other < id { -normal } else { normal },
                        volts: wider.map_or(0.0, |link| link.volts),
                        sun: 0.0,
                        lamp: 0.0,
                        warmth: 0.0,
                        amplifies: false,
                    });
                }
            }
        }
        self.circuit.gates = self.find_gates(&bars, &links, &poses);
        self.circuit.memories = self.find_memories(&bars, &poses);
        let circuit = &mut self.circuit;
        // Ce qui ne se touche plus et portait un courant.
        let mut arcs: Vec<Link> = Vec::new();
        for link in &old {
            if link.current.abs() < circuit.arc_between(link.parts)[1] {
                continue;
            }
            if links.iter().any(|new| new.parts == link.parts) {
                continue;
            }
            let old = link.parts.map(|id| circuit.bars.get(&id));
            if let Some(bar) = old[0]
                && link.current.abs() > 1.0
                && !matches!(link.hold, Hold::Arc(_))
            {
                let place = bar.world(link.places[0]);
                circuit.opened.push((place, link.current.abs()));
            }
            // Les deux pièces sont encore là : un arc peut les relier, là où elles se touchaient.
            // Il choisit un seul endroit.
            let ([Some(a), Some(b)], false) = (old, arcs.iter().any(|arc| arc.parts == link.parts))
            else {
                continue;
            };
            if !link.parts.iter().all(|id| bars.contains_key(id)) {
                continue;
            }
            let mut nodes = link.nodes;
            for (k, before) in [a, b].into_iter().enumerate() {
                let bar = bars.get_mut(&link.parts[k]).expect("pièce suivie");
                if let Some(port) = before.ports.get(link.nodes[k])
                    && bar.metal.is_some()
                {
                    bar.ports.push(*port);
                    nodes[k] = bar.ports.len() - 1;
                }
            }
            let [x, y] = [0, 1].map(|k| bars[&link.parts[k]].world(link.places[k]));
            arcs.push(Link {
                hold: Hold::Arc(x.distance(y)),
                nodes,
                wider: 1.0,
                ..*link
            });
        }
        links.append(&mut arcs);
        circuit.batteries.retain(|id, _| bars.contains_key(id));
        for (&id, bar) in bars.iter().filter(|(_, bar)| bar.name == BATTERY) {
            if !circuit.batteries.contains_key(&id)
                && let Ok(battery) = Battery::new(bar.length(), bar.section(), bar.mass, AMBIENT)
            {
                circuit.batteries.insert(id, battery);
            }
        }
        circuit.links = links;
        circuit.touched = touched;
        let mut before = std::mem::replace(&mut circuit.bars, bars);
        circuit.poses = poses;
        circuit.mesh(
            &mut before,
            near_magnets,
            0.5 * loose_magnet.unwrap_or(f64::INFINITY),
        )
    }

    /// Fait suivre la température d'une pièce du circuit ; faux si c'est impossible.
    fn follow_heat(&mut self, id: PartId) -> bool {
        if (self.fire.as_ref()).is_some_and(|fire| fire.surface(id).is_some()) {
            return true;
        }
        let (Some(near), Some(bar)) = (self.near(id), self.circuit.bars.get(&id)) else {
            return false;
        };
        (self.fire)
            .get_or_insert_with(|| Fires::new(None).with_haste(self.haste))
            .follow(&near, || bar.surface);
        true
    }

    /// Donne aux pièces la chaleur du courant, et la fait passer d'une pièce à celle qu'elle
    /// touche ; à leur fusion, elles la gardent jusqu'à couler, et le circuit se coupe.
    fn warm_up(&mut self) -> Result<(), SimulationError> {
        // La chaleur des pièces va plus vite qu'en vrai ; la batterie, non.
        let hasty = self.haste * TIME_STEP;
        let mut shared = Vec::new();
        for (rank, link) in self.circuit.links.iter().enumerate() {
            let [a, b] = link.parts.map(|id| &self.circuit.bars[&id]);
            let touching = !matches!(link.hold, Hold::Arc(_));
            if touching && a.metal.is_some() && b.metal.is_some() && (a.heat - b.heat).abs() > 5.0 {
                shared.push(rank);
            }
        }
        for rank in shared {
            let link = &self.circuit.links[rank];
            let (parts, area, resistance) = (link.parts, link.area, link.resistance);
            let mut half = 0.0;
            for id in parts {
                // Une demi-épaisseur de chaque pièce s'ajoute au contact.
                let bar = &self.circuit.bars[&id];
                let metal = bar.metal.unwrap_or(Conductor::unknown_metal());
                let t = bar.heat.min(metal.melting_point());
                let length = 0.5 * bar.size.min_element();
                half += match bar.doped {
                    // Un cristal conduit la chaleur par ses vibrations, pas par ses porteurs.
                    Some(_) => heat_conductance(1.0, t) * length / (SILICON_HEAT * area),
                    None => metal.resistance(t, length, area),
                };
            }
            if !resistance.is_finite() || !parts.iter().all(|id| self.follow_heat(*id)) {
                continue;
            }
            let Some(fire) = &mut self.fire else { continue };
            let [Some(hot), Some(cold)] = parts.map(|id| fire.surface(id)) else {
                continue;
            };
            let passed = heat_conductance(resistance + half, 0.5 * (hot + cold)) * hasty;
            // Au plus un dixième de ce qui les mettrait à la même température (500 J/(kg·K)).
            let lightest = parts.map(|id| self.circuit.bars[&id].mass);
            let passed = passed.min(0.1 * 500.0 * lightest[0].min(lightest[1]));
            let heat = passed * (hot - cold);
            fire.draw(parts[0], heat);
            fire.draw(parts[1], -heat);
        }
        // La lumière absorbée chauffe la face d'une cellule, moins ce qu'elle rend en courant.
        let warmed: Vec<(PartId, f64)> = (self.circuit.links.iter())
            .filter(|link| link.warmth > DARK)
            .filter_map(|link| {
                let (p, n) = junction(&self.circuit.bars, link)?;
                let forward = if p == 0 { link.current } else { -link.current };
                let given = (-link.volts * forward).max(0.0);
                Some((link.parts[n], (link.warmth - given).max(0.0)))
            })
            .collect();
        for (id, heat) in warmed {
            if self.follow_heat(id)
                && let Some(fire) = &mut self.fire
            {
                fire.draw(id, -heat * hasty);
            }
        }
        let mut gone = Vec::new();
        let hot: Vec<PartId> = (self.circuit.bars.iter())
            .filter(|(_, bar)| bar.metal.is_some() && bar.power > 0.0)
            .map(|(id, _)| *id)
            .collect();
        for id in hot {
            // Un courant qui ne chauffe presque pas ne vaut pas un suivi.
            let bar = &self.circuit.bars[&id];
            let followed = (self.fire.as_ref()).is_some_and(|fire| fire.surface(id).is_some());
            if (!followed && bar.power < bar.surface) || !self.follow_heat(id) {
                continue;
            }
            let Some(fire) = &mut self.fire else { continue };
            let bar = self.circuit.bars.get_mut(&id).expect("pièce du circuit");
            let (Some(metal), Some(surface)) = (bar.metal, fire.surface(id)) else {
                continue;
            };
            let melting = metal.melting_point();
            if surface < melting {
                fire.draw(id, -bar.power * hasty);
                continue;
            }
            let lost = bar.surface
                * (TO_AIR * (melting - AMBIENT)
                    + EMISSIVITY * STEFAN * (melting.powi(4) - AMBIENT.powi(4)));
            fire.draw(id, -bar.power.min(lost) * hasty);
            bar.melted += (bar.power - lost).max(0.0) * hasty;
            if bar.melted >= metal.melting_heat() * bar.mass {
                gone.push((id, bar.name));
            }
        }
        for (id, name) in gone {
            self.circuit.cut = Some(name);
            self.remove_part(id)?;
        }
        Ok(())
    }

    /// Vitesse (m/s) de la matière d'une pièce au point `x` du monde.
    #[cfg(test)]
    pub(super) fn velocity_at(&self, id: PartId, x: DVec3) -> DVec3 {
        let moving = |body: &engine_core::BodyId| {
            !self.structures.anchored(id) && self.simulation.body(*body).is_some()
        };
        let Some(body) = self.structures.body(id).filter(moving) else {
            return DVec3::ZERO;
        };
        let spin = self
            .simulation
            .rotation(body)
            .map_or(DVec3::ZERO, |r| r.angular_velocity);
        (self.simulation.body(body)).map_or(DVec3::ZERO, |b| {
            b.velocity().0 + spin.cross(x - b.position().0)
        })
    }
}

/// Une pièce de scène, qu'on peut prendre comme modèle.
pub(super) fn block(
    name: &str,
    center: [f64; 3],
    size: [f64; 3],
) -> Result<super::Spawn, SimulationError> {
    let material = Material::named(name).expect("matériau de la table");
    let size = DVec3::from_array(size);
    let shape = model(Form::Block, size, 6)?;
    Ok(super::Spawn {
        position: DVec3::from_array(center),
        orientation: DQuat::IDENTITY,
        velocity: DVec3::ZERO,
        mass: material.density * shape.volume,
        model: shape,
        color: material.color,
        material,
        brush: Some(Brush {
            size,
            material,
            ..Brush::default()
        }),
    })
}

/// La scène `circuit` : une batterie, deux rails de cuivre et une barre d'inox qui rougit ; à
/// côté, une barre de plomb et une de cuivre à poser en travers.
pub fn pieces() -> Result<Vec<super::Spawn>, SimulationError> {
    [
        (BATTERY, [0.0, -1.2, 0.1], [0.25, 0.17, 0.20]),
        ("CUIVRE", [-0.1405, -0.75, 0.015], [0.03, 1.07, 0.03]),
        ("CUIVRE", [0.1405, -0.75, 0.015], [0.03, 1.07, 0.03]),
        ("ACIER INOX", [0.0, -0.35, 0.036], [0.40, 0.012, 0.012]),
        ("PLOMB", [0.7, -0.6, 0.01], [0.40, 0.02, 0.02]),
        ("CUIVRE", [0.7, -0.9, 0.015], [0.40, 0.03, 0.03]),
    ]
    .into_iter()
    .map(|(name, center, size)| block(name, center, size))
    .collect()
}

/// La scène `transistor` : une DEL bleue commandée par la base d'un transistor, une rouge par la
/// grille d'un transistor à effet de champ.
pub fn transistor_pieces() -> Result<Vec<super::Spawn>, SimulationError> {
    [
        (BATTERY, [0.0, -1.2, 0.1], [0.25, 0.17, 0.20]),
        ("CUIVRE", [-0.1405, -0.75, 0.015], [0.03, 1.07, 0.03]),
        ("CUIVRE", [0.1405, -0.75, 0.015], [0.03, 1.07, 0.03]),
        // Du rail `+` (à droite) au rail `−` : la DEL, puis le transistor N, P mince, N.
        ("INGAN P", [0.1105, -0.6, 0.015], [0.03, 0.03, 0.03]),
        ("INGAN N", [0.0805, -0.6, 0.015], [0.03, 0.03, 0.03]),
        ("SILICIUM N", [0.0205, -0.6, 0.015], [0.09, 0.03, 0.03]),
        ("SILICIUM P", [-0.0295, -0.585, 0.015], [0.01, 0.06, 0.03]),
        ("SILICIUM N", [-0.08, -0.6, 0.015], [0.091, 0.03, 0.03]),
        // La commande de la base : une patte, l'interrupteur à retirer, et une fine barre de
        // silicium qui ne laisse passer qu'un petit courant.
        ("CUIVRE", [-0.0145, -0.54, 0.015], [0.04, 0.03, 0.03]),
        ("CUIVRE", [0.0205, -0.54, 0.015], [0.03, 0.03, 0.03]),
        ("SILICIUM N", [0.0805, -0.54, 0.0025], [0.09, 0.005, 0.005]),
        // À effet de champ, avec une DEL rouge : la même base, et sur son bout une plaque de
        // silice puis la grille, reliée au `+` par un autre interrupteur.
        ("ALINGAP P", [0.1105, -0.85, 0.015], [0.03, 0.03, 0.03]),
        ("ALINGAP N", [0.0805, -0.85, 0.015], [0.03, 0.03, 0.03]),
        ("SILICIUM N", [0.0205, -0.85, 0.015], [0.09, 0.03, 0.03]),
        ("SILICIUM P", [-0.0295, -0.865, 0.015], [0.01, 0.06, 0.03]),
        ("SILICIUM N", [-0.08, -0.85, 0.015], [0.091, 0.03, 0.03]),
        (
            "SILICE FONDUE",
            [-0.0295, -0.8975, 0.015],
            [0.01, 0.005, 0.03],
        ),
        ("CUIVRE", [-0.0145, -0.915, 0.015], [0.04, 0.03, 0.03]),
        ("CUIVRE", [0.0205, -0.915, 0.015], [0.03, 0.03, 0.03]),
        ("CUIVRE", [0.0805, -0.915, 0.015], [0.09, 0.03, 0.03]),
    ]
    .into_iter()
    .map(|(name, center, size)| block(name, center, size))
    .collect()
}

/// La scène `puce` : un microcontrôleur alimenté par ses deux bouts, une DEL sur la broche 0
/// et une sur la broche 4, et un bloc de cuivre qui met la broche 3 au `+`.
pub fn chip_pieces() -> Result<Vec<super::Spawn>, SimulationError> {
    [
        (BATTERY, [0.0, -1.2, 0.1], [0.25, 0.17, 0.20]),
        ("CUIVRE", [-0.1405, -0.75, 0.015], [0.03, 1.07, 0.03]),
        ("CUIVRE", [0.1405, -0.75, 0.015], [0.03, 1.07, 0.03]),
        ("MICROCONTROLEUR", [0.0, -0.6, 0.015], [0.251, 0.06, 0.03]),
        // Chaque DEL : le côté P sur la broche, le côté N plus loin, jusqu'au rail `−`.
        ("INGAN P", [-0.0805, -0.645, 0.015], [0.03, 0.03, 0.03]),
        ("INGAN N", [-0.0955, -0.675, 0.015], [0.06, 0.03, 0.03]),
        ("ALINGAP P", [-0.0805, -0.555, 0.015], [0.03, 0.03, 0.03]),
        ("ALINGAP N", [-0.0955, -0.525, 0.015], [0.06, 0.03, 0.03]),
        // Le bouton : du rail `+` à la broche 3.
        ("CUIVRE", [0.0955, -0.645, 0.015], [0.06, 0.03, 0.03]),
    ]
    .into_iter()
    .map(|(name, center, size)| block(name, center, size))
    .collect()
}

/// La scène `diode` : une DEL bleue et une rouge, chacune avec une barre de silicium qui limite
/// son courant, une diode montée à l'envers, et à côté une cellule au soleil.
pub fn junction_pieces() -> Result<Vec<super::Spawn>, SimulationError> {
    let mut list = vec![
        (BATTERY, [0.0, -1.2, 0.1], [0.25, 0.17, 0.20]),
        ("CUIVRE", [-0.1405, -0.75, 0.015], [0.03, 1.07, 0.03]),
        ("CUIVRE", [0.1405, -0.75, 0.015], [0.03, 1.07, 0.03]),
    ];
    // Du rail `+` (à droite) au rail `−` : le côté P, le côté N, puis la barre.
    for (p, n, y) in [
        ("INGAN P", "INGAN N", -0.45),
        ("ALINGAP P", "ALINGAP N", -0.7),
    ] {
        list.push((p, [0.1105, y, 0.015], [0.03, 0.03, 0.03]));
        list.push((n, [0.0805, y, 0.015], [0.03, 0.03, 0.03]));
        list.push(("SILICIUM N", [-0.03, y, 0.015], [0.191, 0.03, 0.03]));
    }
    // À l'envers : le côté N vers le `+`.
    list.extend([
        ("SILICIUM N", [0.1105, -0.95, 0.015], [0.03, 0.03, 0.03]),
        ("SILICIUM P", [0.0805, -0.95, 0.015], [0.03, 0.03, 0.03]),
        ("CUIVRE", [-0.03, -0.95, 0.015], [0.191, 0.03, 0.03]),
        // La cellule : silicium P sur une semelle de cuivre, N dessus, au soleil ; la barre du
        // haut ferme la boucle par le plot.
        ("CUIVRE", [0.75, -0.7, 0.005], [0.44, 0.30, 0.01]),
        ("SILICIUM P", [0.68, -0.7, 0.015], [0.30, 0.30, 0.01]),
        ("SILICIUM N", [0.68, -0.7, 0.025], [0.30, 0.30, 0.01]),
        ("CUIVRE", [0.935, -0.7, 0.02], [0.03, 0.03, 0.02]),
        ("CUIVRE", [0.87, -0.7, 0.0375], [0.16, 0.03, 0.015]),
    ]);
    list.into_iter()
        .map(|(name, center, size)| block(name, center, size))
        .collect()
}

/// Scène `solaire` : cinq cellules en série allument une DEL rouge, dont la lumière fait
/// débiter un capteur au silicium que le soleil ne voit pas.
pub fn solar_pieces() -> Result<Vec<super::Spawn>, SimulationError> {
    const Y: f64 = -0.6;
    let mut list = Vec::new();
    for k in 0..6 {
        let x = -0.4 + 0.2 * f64::from(k);
        if k < 5 {
            list.push(("CUIVRE", [x - 0.015, Y, 0.005], [0.15, 0.15, 0.01]));
            list.push(("SILICIUM P", [x, Y, 0.015], [0.12, 0.12, 0.01]));
            list.push(("SILICIUM N", [x, Y, 0.025], [0.12, 0.12, 0.01]));
        } else {
            list.push(("CUIVRE", [x - 0.07, Y, 0.005], [0.04, 0.15, 0.01]));
        }
        if k > 0 {
            // Du dessus de la cellule d'avant à la semelle de celle-ci, par un plot.
            list.push(("CUIVRE", [x - 0.08, Y, 0.02], [0.02, 0.03, 0.02]));
            list.push(("CUIVRE", [x - 0.125, Y, 0.0375], [0.11, 0.03, 0.015]));
        }
    }
    // La DEL, entre les deux bouts de la série, et le capteur devant elle, en court-circuit.
    let (led, eye) = (Y - 0.255, Y - 0.36);
    list.extend([
        ("CUIVRE", [-0.475, Y - 0.175, 0.005], [0.03, 0.20, 0.01]),
        ("CUIVRE", [0.53, Y - 0.175, 0.005], [0.03, 0.20, 0.01]),
        ("ALINGAP P", [-0.445, led, 0.005], [0.03, 0.03, 0.01]),
        ("ALINGAP N", [-0.415, led, 0.005], [0.03, 0.03, 0.01]),
        ("CUIVRE", [0.0575, led, 0.005], [0.915, 0.03, 0.01]),
        ("SILICIUM N", [-0.43, eye, 0.015], [0.08, 0.01, 0.03]),
        ("SILICIUM P", [-0.43, eye - 0.01, 0.015], [0.06, 0.01, 0.03]),
        ("CUIVRE", [-0.415, eye - 0.02, 0.015], [0.10, 0.01, 0.03]),
        ("CUIVRE", [-0.38, eye - 0.005, 0.015], [0.02, 0.02, 0.03]),
    ]);
    list.into_iter()
        .map(|(name, center, size)| block(name, center, size))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scene::Kind;

    /// Les cinq cellules allument la DEL, qui fait débiter le capteur ; une planche sur une
    /// cellule éteint la DEL, et le capteur avec elle.
    #[test]
    fn cells_in_series_light_a_led_that_a_sensor_sees() {
        let mut scene = Scene::new(Kind::Solar).unwrap();
        run(&mut scene, 0.5);
        let read = |scene: &Scene| {
            let lit = (scene.circuit.junctions()).find(|w| w.matter.name() == "DEL ROUGE");
            let sensor = (scene.circuit.junctions())
                .find(|w| w.lamp > 0.0 && w.matter.name() == "SILICIUM" && w.sun == 0.0);
            (
                lit.map_or(0.0, |w| w.current),
                sensor.map_or(0.0, |w| -w.current),
            )
        };
        let (led, sensor) = read(&scene);
        println!("{}", scene.circuit.lines().join("\n"));
        assert!(led > 1.0, "{led} A dans la DEL");
        assert!((0.002..0.1).contains(&sensor), "{sensor} A au capteur");
        assert!(
            scene.circuit.lines().join("\n").contains("ECLAIREE"),
            "capteur"
        );
        // Une planche juste au soleil de la troisième cellule.
        let shade = crate::sun::direction() * 0.5 + DVec3::new(0.0, -0.6, 0.03);
        put(&mut scene, "PIN", shade.to_array(), [0.30, 0.30, 0.02]);
        run(&mut scene, 1.0);
        let (led, sensor) = read(&scene);
        assert!(led < 0.01 && sensor < 1e-4, "{led} A, {sensor} A");
    }

    /// Une planche sur un bord d'une cellule n'en cache qu'une partie ; au soleil, la cellule
    /// chauffe.
    #[test]
    fn a_cell_is_partly_shaded_and_warms_in_the_sun() {
        let mut scene = Scene::new(Kind::Solar).unwrap();
        run(&mut scene, 0.5);
        let suns =
            |scene: &Scene| -> Vec<f64> { (scene.circuit.junctions()).map(|w| w.sun).collect() };
        let before = suns(&scene);
        let shade = crate::sun::direction() * 0.5 + DVec3::new(0.0, -0.51, 0.03);
        put(&mut scene, "PIN", shade.to_array(), [0.30, 0.10, 0.02]);
        run(&mut scene, 20.0);
        let after = suns(&scene);
        let partly = (before.iter().zip(&after)).any(|(a, b)| *b > 0.0 && *b < 0.9 * a);
        assert!(partly, "{before:?} {after:?}");
        let warmest = (scene.circuit.junctions())
            .flat_map(|w| w.parts)
            .filter_map(|id| scene.fire.as_ref()?.surface(id))
            .fold(0.0, f64::max);
        assert!((303.0..343.0).contains(&warmest), "{warmest} K");
    }

    /// Une barre de métal au rouge donne du courant à une cellule qui la regarde.
    #[test]
    fn a_red_hot_bar_lights_a_cell() {
        let mut scene = Scene::new(Kind::Circuit).unwrap();
        run(&mut scene, 8.0);
        let fire = scene.fire.as_ref().expect("la barre chauffe");
        let glow = (fire.glows())
            .max_by(|a, b| a.power.total_cmp(&b.power))
            .expect("au rouge");
        println!("{} K, {} W", glow.temperature, glow.power);
        // Une cellule debout, côté N vers la barre, loin du circuit.
        let at = glow.place + DVec3::new(0.0, 0.0, 0.25);
        put(&mut scene, "SILICIUM N", at.to_array(), [0.2, 0.2, 0.01]);
        let back = at + DVec3::new(0.0, 0.0, 0.01);
        put(&mut scene, "SILICIUM P", back.to_array(), [0.2, 0.2, 0.01]);
        run(&mut scene, 0.3);
        let lamp = (scene.circuit.junctions())
            .map(|w| w.lamp)
            .fold(0.0, f64::max);
        assert!(lamp > 0.0, "{lamp}");
    }

    /// Courant (A) dans la DEL bleue (broche 0) et dans la rouge (broche 4).
    fn leds(scene: &Scene) -> [f64; 2] {
        ["DEL BLEUE", "DEL ROUGE"].map(|name| {
            (scene.circuit.junctions())
                .filter(|w| w.matter.name() == name)
                .map(|w| w.current)
                .sum()
        })
    }

    #[test]
    fn a_chip_runs_its_program_and_drives_its_pins() {
        let mut scene = Scene::new(Kind::Chip).unwrap();
        // Le clignotant : une DEL, puis l'autre, une demi-seconde chacune.
        run(&mut scene, 0.25);
        let [blue, red] = leds(&scene);
        println!("{}", scene.circuit.lines().join("\n"));
        assert!(blue > 0.1 && red < 1e-3, "{blue} A, {red} A");
        run(&mut scene, 0.5);
        let [blue, red] = leds(&scene);
        assert!(blue < 1e-3 && red > 0.1, "{blue} A, {red} A");
        // Au programme suivant, le bouton choisit la DEL.
        let chip = find(&scene, "MICROCONTROLEUR")[0];
        assert!(scene.circuit.programs.is_empty());
        scene.drive(chip);
        run(&mut scene, 0.3);
        let [blue, red] = leds(&scene);
        assert!(blue > 0.1 && red < 1e-3, "appuyé : {blue} A, {red} A");
        let button = (find(&scene, "CUIVRE").into_iter())
            .find(|&id| (scene.placed(id).unwrap().0.x - 0.0955).abs() < 0.005)
            .expect("bouton");
        scene.remove_part(button).unwrap();
        run(&mut scene, 0.3);
        let [blue, red] = leds(&scene);
        assert!(blue < 1e-3 && red > 0.1, "relâché : {blue} A, {red} A");
    }

    #[test]
    fn a_processor_needs_its_memory_chips() {
        let mut scene = Scene::new(Kind::Wall).unwrap();
        let rail = [0.03, 1.07, 0.03];
        put(&mut scene, BATTERY, [0.0, -1.2, 0.1], [0.25, 0.17, 0.20]);
        put(&mut scene, "CUIVRE", [-0.1405, -0.75, 0.015], rail);
        put(&mut scene, "CUIVRE", [0.1405, -0.75, 0.015], rail);
        let chip = [0.251, 0.06, 0.03];
        put(&mut scene, "MICROPROCESSEUR", [0.0, -0.6, 0.015], chip);
        run(&mut scene, 0.2);
        let lines = scene.circuit.lines().join("\n");
        assert!(lines.contains("AUCUN PROGRAMME"), "{lines}");
        // La flash posée dessus donne le programme ; le compteur est le troisième.
        let flash = put(
            &mut scene,
            FLASH_CHIP,
            [0.0, -0.6, 0.04],
            [0.06, 0.06, 0.02],
        );
        scene.drive(flash);
        scene.drive(flash);
        run(&mut scene, 1.5);
        let lines = scene.circuit.lines().join("\n");
        assert!(lines.contains("PROGRAMME COMPTEUR"), "{lines}");
        assert!(lines.contains("LA PUCE AFFICHE: 2"), "{lines}");
    }

    #[test]
    fn a_capacitor_charges_through_a_resistor() {
        let mut scene = Scene::new(Kind::Wall).unwrap();
        let rail = [0.03, 1.07, 0.03];
        put(&mut scene, BATTERY, [0.0, -1.2, 0.1], [0.25, 0.17, 0.20]);
        put(&mut scene, "CUIVRE", [-0.1405, -0.75, 0.015], rail);
        put(&mut scene, "CUIVRE", [0.1405, -0.75, 0.015], rail);
        let size = [0.06, 0.03, 0.03];
        let condenser = put(&mut scene, "CONDENSATEUR", [-0.0955, -0.6, 0.015], size);
        let size = [0.191, 0.03, 0.03];
        put(&mut scene, "CARBONE", [0.03, -0.6, 0.015], size);
        // `τ = R C`, avec 0,1 Ω·m et 500 F/m³.
        let tau = 0.1 * 0.191 / 9e-4 * 500.0 * 0.06 * 9e-4;
        run(&mut scene, tau);
        let volts = scene.circuit.charge[&condenser].abs();
        let expected = 12.7 * (1.0 - (-1.0_f64).exp());
        assert!(
            (volts - expected).abs() < 0.3,
            "{volts} au lieu de {expected}"
        );
        run(&mut scene, 5.0 * tau);
        let volts = scene.circuit.charge[&condenser].abs();
        assert!((volts - 12.7).abs() < 0.2, "{volts}");
    }

    #[test]
    fn a_small_current_in_the_base_drives_a_large_one() {
        let mut scene = Scene::new(Kind::Transistor).unwrap();
        run(&mut scene, 3.0);
        let lines = scene.circuit.lines();
        println!("{}", lines.join("\n"));
        let [amplifier, field] = &scene.circuit.amplifiers[..] else {
            panic!("deux transistors");
        };
        // La grille ouvre le canal sans prendre de courant.
        let gate = field.gate.expect("effet de champ");
        assert!(
            gate > 4.0 && field.current > 2.0,
            "{gate} V, {} A",
            field.current
        );
        assert!(field.drive < 1e-3, "{}", field.drive);
        assert!(
            amplifier.npn && amplifier.current > 3.0,
            "{}",
            amplifier.current
        );
        assert!(
            amplifier.drive < 0.1 * amplifier.current,
            "{}",
            amplifier.drive
        );
        let lit = |scene: &Scene, name: &str| {
            (scene.circuit.junctions())
                .filter(|w| w.matter.name() == name)
                .map(|w| w.current)
                .sum::<f64>()
        };
        let (blue, red) = (lit(&scene, "DEL BLEUE"), lit(&scene, "DEL ROUGE"));
        assert!(blue > 3.0 && red > 2.0, "{blue} A, {red} A");
        // Retirer l'interrupteur : plus rien à la base, la DEL s'éteint.
        let remove = |scene: &mut Scene, y: f64| {
            let switch = (find(scene, "CUIVRE").into_iter())
                .find(|&id| {
                    let at = scene.placed(id).unwrap().0;
                    (at - DVec3::new(0.0205, y, 0.015)).length() < 0.005
                })
                .expect("interrupteur");
            scene.remove_part(switch).unwrap();
            run(scene, 1.0);
        };
        remove(&mut scene, -0.54);
        assert!(lit(&scene, "DEL BLEUE") < 1e-3);
        assert!(lit(&scene, "DEL ROUGE") > 2.0);
        remove(&mut scene, -0.915);
        let red = lit(&scene, "DEL ROUGE");
        assert!(red < 1e-3, "{red}");
    }

    #[test]
    fn junctions_light_block_and_generate() {
        let mut scene = Scene::new(Kind::Diode).unwrap();
        run(&mut scene, 1.0);
        let working: Vec<Working> = scene.circuit.junctions().collect();
        for w in &working {
            println!("{} : {:.3} V, {:.3} A", w.matter.name(), w.volts, w.current);
        }
        let lines = scene.circuit.lines();
        println!("{}", lines.join("\n"));
        let of = |name: &str| {
            (working.iter())
                .filter(|w| w.matter.name() == name)
                .map(|w| (w.volts, w.current))
                .collect::<Vec<_>>()
        };
        let [(volts, amps)] = of("DEL BLEUE")[..] else {
            panic!("une DEL bleue")
        };
        assert!(
            (2.5..3.3).contains(&volts) && amps > 2.0,
            "{volts} V {amps} A"
        );
        let [(volts, amps)] = of("DEL ROUGE")[..] else {
            panic!("une DEL rouge")
        };
        assert!(
            (1.5..2.2).contains(&volts) && amps > 2.0,
            "{volts} V {amps} A"
        );
        let silicon = of("SILICIUM");
        assert!(
            silicon.iter().any(|&(v, i)| v < -10.0 && i.abs() < 1e-3),
            "{silicon:?}"
        );
        // La cellule débite : le courant sort par son côté P.
        assert!(
            silicon.iter().any(|&(v, i)| v > 0.2 && i < -0.5),
            "{silicon:?}"
        );
        // Les pièces tiennent : rien ne fond en dix secondes.
        run(&mut scene, 9.0);
        assert!(scene.circuit.cut.is_none(), "{:?}", scene.circuit.cut);
        // Une planche entre la cellule et le soleil : elle ne débite plus.
        let shade = crate::sun::direction() * 0.5 + DVec3::new(0.68, -0.7, 0.03);
        put(&mut scene, "PIN", shade.to_array(), [0.9, 0.9, 0.02]);
        scene.conduct();
        scene.conduct();
        scene.circuit.steps = 0;
        scene.conduct();
        let generating = (scene.circuit.junctions()).any(|w| w.current < -0.5);
        assert!(!generating, "à l'ombre");
    }

    fn run(scene: &mut Scene, seconds: f64) {
        for _ in 0..(seconds / TIME_STEP) as u32 {
            scene.step().unwrap();
        }
    }

    fn find(scene: &Scene, name: &str) -> Vec<PartId> {
        (scene.objects.iter())
            .filter(|(_, o)| o.visual.material.is_some_and(|m| m.name == name))
            .map(|(id, _)| *id)
            .collect()
    }

    fn put(scene: &mut Scene, name: &str, center: [f64; 3], size: [f64; 3]) -> PartId {
        scene.add(block(name, center, size).unwrap(), &[]).unwrap();
        *scene.objects.keys().next_back().unwrap()
    }

    /// Le circuit de départ : le courant suit la loi d'Ohm, la barre rougit, et l'enlever
    /// coupe tout.
    #[test]
    fn a_steel_bar_glows_and_removing_it_stops_the_current() {
        let mut scene = Scene::new(Kind::Circuit).unwrap();
        run(&mut scene, 0.2);
        let start = scene.circuit.supplied();
        println!("{:#?}", scene.circuit.lines());
        assert!((500.0..2000.0).contains(&start), "{start}");
        run(&mut scene, 8.0);
        let bar = find(&scene, "ACIER INOX")[0];
        let t = scene.fire.as_ref().unwrap().surface(bar).unwrap();
        let hot = scene.circuit.supplied();
        println!("{t} K {:#?}", scene.circuit.lines());
        // La barre rayonne presque toute la puissance reçue ; le reste part dans les rails.
        let live = &scene.circuit.bars[&bar];
        let lost =
            live.surface * (15.0 * (t - AMBIENT) + 0.9 * STEFAN * (t.powi(4) - AMBIENT.powi(4)));
        assert!(
            (0.8..0.99).contains(&(lost / live.power)),
            "{lost} {}",
            live.power
        );
        assert!(t > 1100.0 && t < 1672.0 && hot < start);
        scene.remove_part(bar).unwrap();
        run(&mut scene, 0.2);
        assert_eq!(scene.circuit.supplied(), 0.0);
        assert!(scene.circuit.lines()[1].contains("AUCUNE BOUCLE"));
    }

    /// Une barre de plomb à la place de l'inox : un fusible. Le cuivre des rails tient.
    #[test]
    fn a_lead_bar_melts_like_a_fuse() {
        let mut scene = Scene::new(Kind::Circuit).unwrap();
        let steel = find(&scene, "ACIER INOX")[0];
        scene.remove_part(steel).unwrap();
        put(
            &mut scene,
            "PLOMB",
            [0.0, -0.35, 0.036],
            [0.40, 0.012, 0.012],
        );
        run(&mut scene, 0.2);
        println!("{:#?}", scene.circuit.lines());
        assert!(scene.circuit.supplied() > 1000.0);
        run(&mut scene, 6.0);
        println!("{:#?}", scene.circuit.lines());
        assert_eq!(
            (find(&scene, "PLOMB").len(), find(&scene, "CUIVRE").len()),
            (1, 3)
        );
        assert_eq!(scene.circuit.supplied(), 0.0);
        assert!(scene.circuit.lines().last().unwrap().contains("PLOMB"));
    }

    /// Le bois, la colle et le boîtier isolent ; la soudure conduit.
    #[test]
    fn insulators_stop_the_current() {
        for (name, flows) in [("PIN", false), ("VERRE", false), ("ARGENT", true)] {
            let mut scene = Scene::new(Kind::Circuit).unwrap();
            let steel = find(&scene, "ACIER INOX")[0];
            scene.remove_part(steel).unwrap();
            put(&mut scene, name, [0.0, -0.35, 0.041], [0.40, 0.02, 0.02]);
            run(&mut scene, 0.2);
            assert_eq!(scene.circuit.supplied() > 100.0, flows, "{name}");
        }
        // Une barre contre le milieu de la batterie ne touche aucune borne.
        let mut scene = Scene::new(Kind::Circuit).unwrap();
        put(
            &mut scene,
            "CUIVRE",
            [0.0, -1.3005, 0.05],
            [0.1, 0.03, 0.03],
        );
        run(&mut scene, 0.2);
        let bars = find(&scene, "CUIVRE");
        // Une voisine que rien ne touche peut être suivie, mais rien n'y passe.
        let live = |bar: &&Bar| bar.current > 0.0;
        let live = scene.circuit.bars.values().filter(live).count();
        assert_eq!((bars.len(), live), (4, 4));
        let last = scene.circuit.bars.get(bars.last().unwrap());
        assert!(last.is_none_or(|bar| bar.current == 0.0));
    }

    /// La bobine près du tube : le courant établi ne chauffe pas plus que la batterie ne
    /// donne, et le fer ne le fait plus calculer à neuf à chaque pas.
    #[test]
    fn a_steady_current_beside_iron_induces_nothing() {
        let mut scene = Scene::new(Kind::Coil).unwrap();
        run(&mut scene, 0.5);
        let circuit = &scene.circuit;
        let heat: f64 = circuit.bars.values().map(|bar| bar.power).sum();
        let given: f64 = (circuit.batteries.iter())
            .map(|(id, b)| b.emf() * circuit.bars.get(id).map_or(0.0, |bar| bar.current))
            .sum();
        assert!(!circuit.settling);
        assert!((heat / given - 1.0).abs() < 1e-2, "{heat} {given}");
    }

    /// Deux batteries bout à bout font deux fois la tension.
    #[test]
    fn batteries_add_up() {
        let mut scene = Scene::new(Kind::Wall).unwrap();
        for x in [-0.1255, 0.1255] {
            put(&mut scene, BATTERY, [x, -2.0, 0.1], [0.25, 0.17, 0.20]);
        }
        run(&mut scene, 0.2);
        let circuit = &scene.circuit;
        assert_eq!((circuit.links.len(), circuit.bars.len()), (1, 2));
        assert!(circuit.supplied().abs() < 1e-6);
        // Refermées par trois barres : la même loi d'Ohm avec le double de tension.
        for (x, name) in [(-0.2660, "CUIVRE"), (0.2660, "CUIVRE")] {
            put(&mut scene, name, [x, -1.75, 0.015], [0.03, 0.67, 0.03]);
        }
        put(
            &mut scene,
            "ACIER INOX",
            [0.0, -1.5, 0.036],
            [0.64, 0.012, 0.012],
        );
        run(&mut scene, 0.1);
        let circuit = &scene.circuit;
        let current = circuit.supplied();
        let heat: f64 = circuit.bars.values().map(|bar| bar.power).sum();
        let given = circuit.batteries.values().map(|b| b.emf()).sum::<f64>() * current;
        println!("{:#?}", circuit.lines());
        // La chaleur dans les batteries est comptée avec le reste.
        assert!(
            current > 500.0 && (heat / given - 1.0).abs() < 1e-3,
            "{heat} {given}"
        );
    }

    /// Coût d'un pas avec cent pièces d'acier en tas mobile, avec et sans batterie.
    #[test]
    #[ignore = "mesure, à lancer en release"]
    fn circuit_cost() {
        for battery in [false, true] {
            let mut scene = Scene::new(Kind::Wall).unwrap();
            for k in 0..100 {
                let [x, y, z] = [k % 5, k / 5 % 5, k / 25].map(f64::from);
                let at = [2.0 + 0.21 * x, 0.21 * y, 0.3 + 0.22 * z];
                put(&mut scene, "ACIER", at, [0.2, 0.2, 0.2]);
            }
            if battery {
                put(&mut scene, BATTERY, [2.0, -1.0, 0.1], [0.25, 0.17, 0.20]);
            }
            let clock = std::time::Instant::now();
            let mut worst = 0.0f64;
            for _ in 0..240 {
                let step = std::time::Instant::now();
                scene.electrify().unwrap();
                worst = worst.max(step.elapsed().as_secs_f64());
                scene.step().unwrap();
            }
            println!(
                "batterie {battery} : {:.2} ms par pas, courant au pire {:.2} ms",
                1e3 * clock.elapsed().as_secs_f64() / 240.0,
                1e3 * worst
            );
        }
    }

    /// Un pont de cuivre épais : court-circuit, la batterie bout la première.
    #[test]
    #[ignore = "long : deux minutes simulées"]
    fn a_short_circuit_ruins_the_battery() {
        let mut scene = Scene::new(Kind::Circuit).unwrap();
        put(&mut scene, "CUIVRE", [0.0, -0.8, 0.046], [0.40, 0.03, 0.03]);
        run(&mut scene, 0.2);
        println!("{:#?}", scene.circuit.lines());
        assert!(scene.circuit.lines()[1].contains("COURT CIRCUIT"));
        run(&mut scene, 120.0);
        println!("{:#?}", scene.circuit.lines());
        assert!(scene.circuit.lines()[1].contains("DETRUITE"));
    }

    /// Une plaque large mène mieux qu'une barre de même longueur et moins qu'une barre aussi
    /// large ; la force d'un poids posé dessus améliore le contact.
    #[test]
    fn weight_improves_a_contact() {
        let mut scene = Scene::new(Kind::Circuit).unwrap();
        run(&mut scene, 1.0);
        let bar = find(&scene, "ACIER INOX")[0];
        let contact = |scene: &Scene| {
            let links = &scene.circuit.links;
            let link = links.iter().find(|link| link.parts.contains(&bar)).unwrap();
            (
                link.resistance * link.wider,
                scene.circuit.force(link).unwrap(),
            )
        };
        let (light, weight) = contact(&scene);
        // Chaque bout porte la moitié de la barre : 0,45 kg.
        assert!((weight - 2.2).abs() < 0.4, "{weight} N");
        put(
            &mut scene,
            "GRANITE",
            [0.0, -0.35, 0.093],
            [0.40, 0.20, 0.10],
        );
        run(&mut scene, 1.0);
        let (heavy, force) = contact(&scene);
        println!("{light:e} Ω sous {weight:.1} N, {heavy:e} sous {force:.0} N");
        // 21,6 kg de pierre : 106 N par bout de plus.
        assert!((force - 108.0).abs() < 15.0, "{force} N");
        assert!(heavy < 0.4 * light);
    }

    /// La barre rougie chauffe les rails qu'elle touche.
    #[test]
    fn heat_passes_to_the_parts_touched() {
        let mut scene = Scene::new(Kind::Circuit).unwrap();
        run(&mut scene, 6.0);
        let rail = find(&scene, "CUIVRE")[0];
        let live = &scene.circuit.bars[&rail];
        println!("rail à {} K, {} W de courant", live.heat, live.power);
        assert!(live.heat > AMBIENT + 5.0);
    }

    /// Des batteries trempées : l'eau du robinet laisse passer peu, salée beaucoup plus.
    #[test]
    fn water_carries_current_and_salt_helps() {
        let mut scene = Scene::new(Kind::Water).unwrap();
        put(&mut scene, BATTERY, [0.0, 0.0, 0.12], [0.25, 0.17, 0.20]);
        run(&mut scene, 0.3);
        let fresh = scene.circuit.leak;
        // Deux bornes de 1 cm : 159 Ω chacune, pour 12,7 V moins 1,23.
        assert!((fresh - 11.49 / 318.0).abs() < 2e-3, "{fresh}");
        put(&mut scene, SALT, [0.6, 0.3, 0.06], [0.1, 0.1, 0.1]);
        run(&mut scene, 11.0);
        println!("{:#?}", scene.circuit.lines());
        assert!((scene.circuit.salt - 2.17).abs() < 0.01);
        assert!(scene.circuit.leak > 4.0 * fresh, "{}", scene.circuit.leak);
        assert!(find(&scene, SALT).is_empty());
    }

    /// Le joueur entre deux plaques reliées aux bornes : 4 mA sous 12,7 V, un picotement.
    #[test]
    fn the_player_feels_the_voltage() {
        use crate::player::RADIUS;
        let mut scene = Scene::new(Kind::Wall).unwrap();
        let length = 2.0 * RADIUS - 0.004;
        put(&mut scene, BATTERY, [0.0, -2.0, 0.1], [length, 0.17, 0.20]);
        for side in [-1.0, 1.0] {
            let x = side * (0.5 * length + 0.0155);
            put(&mut scene, "CUIVRE", [x, -2.5, 0.5], [0.03, 1.2, 1.0]);
        }
        run(&mut scene, 0.2);
        assert!(scene.circuit.shocked.is_none());
        let eye = DVec3::new(0.0, -2.0 - 0.1 - RADIUS - 0.05, 1.6);
        scene.set_player(Some(eye)).unwrap();
        run(&mut scene, 0.3);
        let (volts, amps, _) = scene.circuit.shocked.unwrap();
        println!("{:#?}", scene.circuit.lines());
        assert!((volts - 12.72).abs() < 0.05 && (amps - 12.72 / 3250.0).abs() < 1e-4);
    }

    /// Une barre sautille sur ses deux appuis : quatre batteries en série y entretiennent un arc de
    /// chaque côté, une seule n'en a pas la tension.
    #[test]
    fn an_arc_needs_enough_volts() {
        for count in [1, 4] {
            let mut scene = Scene::new(Kind::Wall).unwrap();
            for k in 0..count {
                let x = 2.0 + 0.25 * f64::from(k);
                put(&mut scene, BATTERY, [x, -2.0, 0.1], [0.25, 0.17, 0.2]);
            }
            let far = 1.875 + 0.25 * f64::from(count);
            for x in [1.875 - 0.015, far + 0.015] {
                put(&mut scene, "CUIVRE", [x, -2.0, 0.12], [0.03, 0.06, 0.24]);
            }
            let (middle, long) = (0.5 * (1.875 + far), far - 1.875 + 0.06);
            let bar = put(
                &mut scene,
                "CUIVRE",
                [middle, -2.0, 0.255],
                [long, 0.03, 0.03],
            );
            run(&mut scene, 0.2);
            let before = scene.circuit.supplied();
            assert!(before > 1000.0, "{before} A");
            let body = scene.structures.body(bar).unwrap();
            let push = DVec3::Z * 0.32 * scene.objects[&bar].mass;
            scene.simulation.apply_impulse(body, push).unwrap();
            let mut arcs = Vec::new();
            for step in 0..14 {
                scene.step().unwrap();
                let now: Vec<_> = scene.circuit.arcs().collect();
                println!(
                    "{count} : {step}, {:.0} A, {now:.3?}",
                    scene.circuit.supplied()
                );
                arcs.extend(now);
            }
            if count == 1 {
                assert!(arcs.is_empty());
            } else {
                assert!(arcs.len() > 4);
                assert!(arcs.iter().all(|(.., volts)| (13.0..25.0).contains(volts)));
            }
            // Retombée, elle referme le circuit.
            run(&mut scene, 0.4);
            assert_eq!(scene.circuit.arcs().count(), 0);
            assert!(scene.circuit.supplied() > 0.9 * before);
        }
    }

    /// Le courant monte plus lentement autour d'un noyau de fer dès la première fermeture.
    #[test]
    fn a_core_slows_the_first_current() {
        let rise = |core: bool| {
            let mut scene = Scene::new(Kind::Wall).unwrap();
            let (gadget, [_, ring, iron]) = crate::objects::coil();
            let parts = scene.furnish(&gadget, DVec3::new(2.0, -2.0, 0.0)).unwrap();
            // L'anneau prendrait sa part du flux.
            scene.remove_part(parts[ring]).unwrap();
            if !core {
                scene.remove_part(parts[iron]).unwrap();
            }
            let mut found = Vec::new();
            for _ in 0..4 {
                scene.step().unwrap();
                found.push(scene.circuit.supplied());
            }
            found
        };
        let [bare, first] = [false, true].map(rise);
        println!("sans noyau {bare:.0?}, avec {first:.0?}");
        // Ce qui manque au courant établi, après un pas : le fer sature vite à 2 000 A.
        let missing = |rise: &[f64]| rise[3] - rise[0];
        assert!(missing(&first) > 2.0 * missing(&bare));
    }

    /// Couper une bobine : une étincelle, et le flux du noyau passe à l'anneau.
    #[test]
    fn an_opened_coil_sparks_and_feeds_the_ring() {
        let mut scene = Scene::new(Kind::Wall).unwrap();
        let (gadget, [switch, ring, _]) = crate::objects::coil();
        let parts = scene.furnish(&gadget, DVec3::new(2.0, -2.0, 0.0)).unwrap();
        for k in 0..60 {
            scene.step().unwrap();
            if k % 4 == 0 {
                let ring = scene.circuit.bars.get(&parts[ring]).map(|b| b.current);
                println!("{k} {} A, anneau {ring:?}", scene.circuit.supplied());
            }
        }
        let before = scene.circuit.supplied();
        assert!(before > 500.0, "{before} A");
        scene.remove_part(parts[switch]).unwrap();
        let (mut strongest, mut spark) = (0.0f64, None);
        for k in 0..60 {
            scene.step().unwrap();
            let now = scene
                .circuit
                .bars
                .get(&parts[ring])
                .map_or(0.0, |b| b.current);
            strongest = strongest.max(now.abs());
            spark = spark.or(scene.circuit.sparked);
            if k % 4 == 0 {
                println!(
                    "{k} {} A, anneau {now}, {spark:?}",
                    scene.circuit.supplied()
                );
            }
        }
        assert!(scene.circuit.supplied().abs() < 1e-3);
        let (energy, _) = spark.expect("une étincelle");
        println!("{energy} J, {strongest} A");
        assert!((0.05..50.0).contains(&energy), "{energy} J");
        assert!(strongest > 20.0, "{strongest} A");
    }

    /// Une plaque isolée au-dessus d'une boucle : repoussée quand le courant s'établit, attirée
    /// quand il cesse. La charge qui y tourne en tout ne dépend que de la variation du flux :
    /// `∫ J dt = −σ ΔA`, rendu sans divergence, quelle que soit son inductance.
    #[test]
    fn a_changing_current_stirs_a_lone_plate() {
        let mut scene = Scene::new(Kind::Wall).unwrap();
        let [x, y] = [2.0, -1.0];
        put(&mut scene, BATTERY, [x, y - 1.2, 0.1], [0.25, 0.17, 0.20]);
        for side in [-0.1405, 0.1405] {
            let size = [0.03, 1.07, 0.03];
            put(&mut scene, "CUIVRE", [x + side, y - 0.75, 0.015], size);
        }
        put(&mut scene, "PIN", [x, y - 0.7, 0.025], [0.1, 0.4, 0.05]);
        let center = [x, y - 0.7, 0.0525];
        let plate = put(&mut scene, "ALUMINIUM", center, [0.3, 0.3, 0.005]);
        run(&mut scene, 0.2);
        let switch = [x, y - 0.35, 0.045];
        let switch = put(&mut scene, "CUIVRE", switch, [0.34, 0.03, 0.03]);
        let mut up = 0.0;
        for k in 0..60 {
            scene.step().unwrap();
            let force = scene.magnetic.force_on(plate);
            up += force.z * TIME_STEP;
            if k < 6 {
                println!("{force} N, {} A", scene.circuit.supplied());
            }
        }
        let bar = &scene.circuit.bars[&plate];
        let (block, sigma) = (
            bar.block.as_ref().unwrap(),
            1.0 / bar.metal.as_ref().unwrap().resistivity(AMBIENT),
        );
        let given: Vec<DVec3> = (block.centers().iter())
            .map(|x| bar.pose.1.inverse() * vector_potential(&scene.circuit.trail, bar.world(*x)))
            .collect();
        let expected = block.swirl(&given, sigma).0;
        let mut turned = vec![DVec3::ZERO; expected.len()];
        scene.remove_part(switch).unwrap();
        let mut down = 0.0;
        for k in 0..60 {
            scene.step().unwrap();
            down += scene.magnetic.force_on(plate).z * TIME_STEP;
            let flows = &scene.circuit.bars[&plate].flows;
            (turned.iter_mut().zip(flows)).for_each(|(to, j)| *to += *j * TIME_STEP);
            if k < 6 {
                println!("{} A", scene.circuit.bars[&plate].current);
            }
        }
        let size = |v: &[DVec3]| v.iter().map(|x| x.length_squared()).sum::<f64>().sqrt();
        let gap: Vec<DVec3> = (turned.iter().zip(&expected))
            .map(|(a, b)| *a - *b)
            .collect();
        println!("{up} et {down} N·s, écart {}", size(&gap) / size(&expected));
        assert!(up > 0.0 && down <= 0.0, "{up} {down}");
        assert!(size(&gap) < 0.05 * size(&expected));
        assert!(scene.circuit.eddies.is_empty());
    }

    /// La rouille isole : une barre d'acier posée ne ferme plus le circuit.
    #[test]
    fn rust_stops_a_battery() {
        let mut scene = Scene::new(Kind::Wall).unwrap();
        let [x, y] = [2.0, -1.0];
        put(&mut scene, BATTERY, [x, y - 1.2, 0.1], [0.25, 0.17, 0.20]);
        for side in [-0.1405, 0.1405] {
            let size = [0.03, 1.07, 0.03];
            put(&mut scene, "CUIVRE", [x + side, y - 0.75, 0.015], size);
        }
        let bar = put(
            &mut scene,
            "ACIER",
            [x, y - 0.35, 0.045],
            [0.34, 0.03, 0.03],
        );
        scene.attack.rust(bar, 0.0);
        run(&mut scene, 0.3);
        assert!(scene.circuit.supplied() > 100.0);
        // Une fleur de rouille, plus mince que ce que 12 V percent, puis 20 µm.
        scene.attack.rust(bar, 3e-7);
        run(&mut scene, 0.3);
        assert!(scene.circuit.supplied() > 100.0);
        scene.attack.rust(bar, 1e-5);
        run(&mut scene, 0.3);
        assert!(scene.circuit.supplied().abs() < 1e-3);
    }
}
