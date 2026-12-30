//! Radioactivité des pièces, dans toutes les scènes : une pièce d'une matière
//! radioactive se désintègre, chauffe, et irradie à travers les pièces qui sont sur
//! le trajet. La scène `radioactivite` ajoute une source d'essai et trois détecteurs.
//! Voir `.agents/knowledge/physics/nuclear/radioactivity.md`.

mod sickness;

use std::collections::BTreeMap;
use std::sync::Arc;

use engine_core::{DQuat, DVec3, Primitive, Shape, SimulationError};
use physics_radioactivity::{
    DALTON, Layer, Matter, Sample, air_kerma_rate, alpha_range_in_air, beta_range_in_air,
};
use physics_structures::{Family, Material, PartId};

use super::nuclear::Reactor;
use super::water::Liquid;
use super::{
    Drawn, Fires, Mesh, Object, Scene, Spawn, TIME_STEP, Visual, bounds, burst, decor, material,
};
use crate::build::Form;

/// Âge des pièces quand on les pose, en s : un mois après leur purification.
const AGE: f64 = 30.0 * 86_400.0;
/// Pas entre deux mesures de la dose.
const PERIOD: u32 = 30;
/// Les sources d'essai, 1 g chacune, et leur nom affiché.
const TRIALS: [(&str, &str); 6] = [
    ("CO-60", "COBALT 60"),
    ("CS-137", "CESIUM 137"),
    ("Ra", "RADIUM 226"),
    ("AM-241", "AMERICIUM 241"),
    ("SR-90", "STRONTIUM 90"),
    ("U", "URANIUM NATUREL"),
];
const TRIAL_MASS: f64 = 1e-3;
/// Temps écoulé par seconde de jeu, en s, et son nom.
const PACES: [(f64, &str); 5] = [
    (1.0, "TEMPS REEL"),
    (86_400.0, "1 JOUR PAR SECONDE"),
    (2_592_000.0, "1 MOIS PAR SECONDE"),
    (31_557_600.0, "1 AN PAR SECONDE"),
    (3_155_760_000.0, "1 SIECLE PAR SECONDE"),
];
const SOURCE: DVec3 = DVec3::new(0.3, 0.0, 0.02);
/// Détecteurs, à 1 m de la source d'essai.
const PROBES: [(DVec3, &str); 3] = [
    (DVec3::new(-0.7, 0.0, 0.02), "SANS ECRAN (A GAUCHE)"),
    (DVec3::new(1.3, 0.0, 0.02), "5 CM DE PLOMB (A DROITE)"),
    (DVec3::new(0.3, 1.0, 0.02), "20 CM DE BETON (AU FOND)"),
];

/// Symbole de l'élément radioactif, ou noyau, d'une matière.
fn radioactive(name: &str) -> Option<Result<&'static str, &'static str>> {
    let element = match name {
        "COBALT 60" => return Some(Ok("CO-60")),
        "CESIUM 137" => return Some(Ok("CS-137")),
        "STRONTIUM 90" => return Some(Ok("SR-90")),
        "POTASSIUM" => "K",
        "TECHNETIUM" => "Tc",
        "PROMETHIUM" => "Pm",
        "POLONIUM" => "Po",
        "RADIUM" => "Ra",
        "ACTINIUM" => "Ac",
        "THORIUM" => "Th",
        "PROTACTINIUM" => "Pa",
        "URANIUM" => "U",
        "URANIUM ENRICHI" => return Some(Ok("U-235")),
        "NEPTUNIUM" => "Np",
        "PLUTONIUM" => "Pu",
        "AMERICIUM" => "Am",
        "CURIUM" => "Cm",
        "BERKELIUM" => "Bk",
        "CALIFORNIUM" => "Cf",
        "EINSTEINIUM" => "Es",
        _ => return None,
    };
    Some(Err(element))
}

fn sample(kind: Result<&str, &str>, mass: f64) -> Option<Sample> {
    let mut sample = match kind {
        Ok(nuclide) => Sample::pure(nuclide, mass),
        Err(element) => Sample::element(element, mass),
    }?;
    sample.age(AGE);
    Some(sample)
}

/// Ce dont est fait un écran, pour les photons.
fn matter(of: &Material) -> Matter {
    let z = match of.name {
        "ACIER" | "ACIER INOX" | "ACIER CR-MO" | "FONTE" | "FER" => 26,
        "AIMANT NEODYME" | "AIMANT FERRITE" => 26,
        "LAITON" | "BRONZE" | "BRONZE HUILE" | "CUPRONICKEL" | "CUIVRE" => 29,
        "ALU 6061" | "ALU 2014" | "ALUMINIUM" => 13,
        "ALLIAGE TITANE" | "TITANE" => 22,
        "LITHIUM" => 3,
        "BERYLLIUM" => 4,
        "SODIUM" => 11,
        "MAGNESIUM" => 12,
        "POTASSIUM" => 19,
        "CALCIUM" => 20,
        "SCANDIUM" => 21,
        "VANADIUM" => 23,
        "CHROME" => 24,
        "MANGANESE" => 25,
        "COBALT" | "COBALT 60" => 27,
        "NICKEL" => 28,
        "ZINC" => 30,
        "GALLIUM" => 31,
        "RUBIDIUM" => 37,
        "STRONTIUM" | "STRONTIUM 90" => 38,
        "YTTRIUM" => 39,
        "ZIRCONIUM" => 40,
        "NIOBIUM" => 41,
        "MOLYBDENE" => 42,
        "TECHNETIUM" => 43,
        "RUTHENIUM" => 44,
        "RHODIUM" => 45,
        "PALLADIUM" => 46,
        "ARGENT" => 47,
        "CADMIUM" => 48,
        "INDIUM" => 49,
        "ETAIN" => 50,
        "CESIUM" | "CESIUM 137" => 55,
        "BARYUM" => 56,
        "LANTHANE" => 57,
        "CERIUM" => 58,
        "PRASEODYME" => 59,
        "NEODYME" => 60,
        "PROMETHIUM" => 61,
        "SAMARIUM" => 62,
        "EUROPIUM" => 63,
        "GADOLINIUM" => 64,
        "TERBIUM" => 65,
        "DYSPROSIUM" => 66,
        "HOLMIUM" => 67,
        "ERBIUM" => 68,
        "THULIUM" => 69,
        "YTTERBIUM" => 70,
        "LUTECIUM" => 71,
        "HAFNIUM" => 72,
        "TANTALE" => 73,
        "TUNGSTENE" => 74,
        "RHENIUM" => 75,
        "OSMIUM" => 76,
        "IRIDIUM" => 77,
        "PLATINE" => 78,
        "OR" => 79,
        "THALLIUM" => 81,
        "PLOMB" => 82,
        "BISMUTH" => 83,
        "POLONIUM" => 84,
        "RADIUM" => 88,
        "ACTINIUM" => 89,
        "THORIUM" => 90,
        "PROTACTINIUM" => 91,
        "URANIUM" | "URANIUM ENRICHI" => 92,
        "GRAPHITE" => 6,
        "CARBURE DE BORE" => 6,
        _ => match of.family {
            Family::Wood | Family::Plastic => return Matter::Water,
            Family::Glass => return Matter::Borosilicate,
            Family::Stone => return Matter::Concrete,
            Family::Mineral if of.name.starts_with("SILICIUM") => 14,
            Family::Mineral => return Matter::Concrete,
            // Au-delà de l'uranium, la table du NIST s'arrête.
            Family::Metal | Family::Alloy => 92,
        },
    };
    Matter::Element(z)
}

/// Une pièce, telle que les photons la voient.
pub(super) struct Block {
    pub of: &'static Material,
    matter: Matter,
    density: f64,
    position: DVec3,
    turn: DQuat,
    parts: Vec<(Primitive, DVec3, DQuat)>,
    /// Le repère de la source d'essai : elle est nue, en son centre.
    bare: bool,
}

impl Block {
    fn new(object: &Object, of: &'static Material, position: DVec3, turn: DQuat) -> Self {
        let shape: &Arc<dyn Shape> = &object.shape;
        let parts = shape.primitives().unwrap_or_else(|| {
            let (low, high) = bounds(&**shape, DVec3::ZERO, DQuat::IDENTITY);
            let half = 0.5 * (high - low);
            vec![(Primitive::Box { half }, 0.5 * (low + high), DQuat::IDENTITY)]
        });
        Self {
            of,
            matter: matter(of),
            density: of.density,
            position,
            turn,
            parts,
            bare: false,
        }
    }

    /// Boîte alignée qui contient la pièce.
    pub fn span(&self) -> (DVec3, DVec3) {
        let mut low = DVec3::INFINITY;
        let mut high = DVec3::NEG_INFINITY;
        for &(primitive, offset, rotation) in &self.parts {
            let half = half_sizes(primitive);
            for k in 0..8 {
                let sign = |bit: u32| if k & bit == 0 { -1.0 } else { 1.0 };
                let corner = offset + rotation * (half * DVec3::new(sign(1), sign(2), sign(4)));
                let at = self.position + self.turn * corner;
                low = low.min(at);
                high = high.max(at);
            }
        }
        (low, high)
    }

    /// Surface de la pièce, m².
    pub fn area(&self) -> f64 {
        use std::f64::consts::PI;
        (self.parts.iter())
            .map(|&(primitive, ..)| match primitive {
                Primitive::Box { half } => {
                    8.0 * (half.x * half.y + half.y * half.z + half.z * half.x)
                }
                Primitive::Sphere { radius } => 4.0 * PI * radius * radius,
                Primitive::Cylinder {
                    half_height,
                    radius,
                } => 2.0 * PI * radius * (radius + 2.0 * half_height),
                Primitive::Capsule {
                    half_length,
                    radius,
                } => 4.0 * PI * radius * (radius + half_length),
            })
            .sum()
    }

    /// Si `point` est dans la pièce, la direction de sa surface pour les fuites de
    /// neutrons : radiale pour ce qui est rond, toutes les faces pour une boîte.
    pub fn normal_at(&self, point: DVec3) -> Option<[f64; 3]> {
        let local = self.turn.inverse() * (point - self.position);
        self.parts
            .iter()
            .find_map(|&(primitive, offset, rotation)| {
                let x = rotation.inverse() * (local - offset);
                let radial = |v: DVec3| (self.turn * (rotation * v)).normalize_or_zero();
                match primitive {
                    Primitive::Box { half } => x.abs().cmple(half).all().then_some([1.0; 3]),
                    Primitive::Sphere { radius } => {
                        (x.length() <= radius).then(|| radial(x).to_array())
                    }
                    Primitive::Cylinder {
                        half_height,
                        radius,
                    } => (x.z.abs() <= half_height && x.truncate().length() <= radius).then(|| {
                        let mut n = radial(x.with_z(0.0)).abs();
                        n.z = 1.0;
                        n.to_array()
                    }),
                    Primitive::Capsule {
                        half_length,
                        radius,
                    } => (x.z.abs() <= half_length + radius && x.truncate().length() <= radius)
                        .then(|| radial(x.with_z(0.0)).to_array()),
                }
            })
    }

    /// Longueur (m) du segment `from`-`to` à l'intérieur de la pièce.
    fn chord(&self, from: DVec3, to: DVec3) -> f64 {
        let local = |x: DVec3| self.turn.inverse() * (x - self.position);
        let (from, to) = (local(from), local(to));
        (self.parts.iter())
            .map(|&(primitive, offset, rotation)| {
                let inside = |x: DVec3| rotation.inverse() * (x - offset);
                crossed(primitive, inside(from), inside(to))
            })
            .sum()
    }

    /// Points d'où partent les photons de cette pièce, et leurs poids.
    fn points(&self) -> Vec<(DVec3, f64)> {
        if self.bare {
            return vec![(self.position, 1.0)];
        }
        let mut points = Vec::new();
        for &(primitive, offset, rotation) in &self.parts {
            let half = match primitive {
                Primitive::Box { half } => half,
                Primitive::Sphere { radius } => DVec3::splat(radius / 3.0_f64.sqrt()),
                Primitive::Cylinder {
                    half_height,
                    radius,
                } => DVec3::new(0.7 * radius, 0.7 * radius, half_height),
                Primitive::Capsule {
                    half_length,
                    radius,
                } => DVec3::new(0.7 * radius, 0.7 * radius, half_length),
            };
            let volume = half.element_product();
            points.extend((0..8).map(|k| {
                let sign = |bit: u32| if k & bit == 0 { -0.5 } else { 0.5 };
                let at = offset + rotation * (half * DVec3::new(sign(1), sign(2), sign(4)));
                (self.position + self.turn * at, volume)
            }));
        }
        let total: f64 = points.iter().map(|(_, w)| w).sum();
        points.iter_mut().for_each(|(_, w)| *w /= total);
        points
    }
}

/// Demi-côtés de la boîte qui contient la forme.
fn half_sizes(primitive: Primitive) -> DVec3 {
    match primitive {
        Primitive::Box { half } => half,
        Primitive::Sphere { radius } => DVec3::splat(radius),
        Primitive::Cylinder {
            half_height,
            radius,
        } => DVec3::new(radius, radius, half_height),
        Primitive::Capsule {
            half_length,
            radius,
        } => DVec3::new(radius, radius, half_length + radius),
    }
}

/// Longueur du segment `a`-`b` dans la forme, centrée et dans son repère.
fn crossed(primitive: Primitive, a: DVec3, b: DVec3) -> f64 {
    let way = b - a;
    let (mut enter, mut leave) = (0.0_f64, 1.0_f64);
    let mut slab = |start: f64, step: f64, half: f64| {
        if step.abs() < 1e-12 {
            if start.abs() > half {
                leave = -1.0;
            }
            return;
        }
        let (u, v) = ((-half - start) / step, (half - start) / step);
        enter = enter.max(u.min(v));
        leave = leave.min(u.max(v));
    };
    let round = |from: DVec3, step: DVec3, radius: f64| {
        let (q, p) = (step.length_squared(), from.dot(step));
        let root = p * p - q * (from.length_squared() - radius * radius);
        if q < 1e-24 {
            return (from.length_squared() <= radius * radius).then_some((0.0, 1.0));
        }
        (root > 0.0).then(|| ((-p - root.sqrt()) / q, (-p + root.sqrt()) / q))
    };
    let curved = match primitive {
        Primitive::Box { half } => {
            slab(a.x, way.x, half.x);
            slab(a.y, way.y, half.y);
            slab(a.z, way.z, half.z);
            None
        }
        Primitive::Sphere { radius } => Some(round(a, way, radius)),
        Primitive::Cylinder {
            half_height,
            radius,
        } => {
            slab(a.z, way.z, half_height);
            Some(round(a.with_z(0.0), way.with_z(0.0), radius))
        }
        // Prise pour un cylindre qui couvre ses calottes.
        Primitive::Capsule {
            half_length,
            radius,
        } => {
            slab(a.z, way.z, half_length + radius);
            Some(round(a.with_z(0.0), way.with_z(0.0), radius))
        }
    };
    match curved {
        Some(Some((u, v))) => (enter, leave) = (enter.max(u), leave.min(v)),
        Some(None) => return 0.0,
        None => {}
    }
    (leave - enter).max(0.0) * way.length()
}

/// Raies réunies par tranches d'énergie de 9 %, en gardant le nombre de photons et
/// l'énergie : des centaines de raies coûteraient trop, derrière chaque écran.
fn grouped(photons: &[(f64, f64)]) -> Vec<(f64, f64)> {
    let mut bins: BTreeMap<i32, (f64, f64)> = BTreeMap::new();
    for &(energy, rate) in photons {
        let bin = bins
            .entry((12.0 * energy.log2()).floor() as i32)
            .or_default();
        bin.0 += energy * rate;
        bin.1 += rate;
    }
    (bins.values())
        .map(|&(energy, rate)| (energy / rate, rate))
        .collect()
}

/// Une pièce radioactive suivie.
struct Source {
    sample: Sample,
    /// Masse de la pièce, ou de la source d'essai, en kg.
    mass: f64,
    photons: Vec<(f64, f64)>,
    heat: f64,
    activity: f64,
    /// Sa part du débit, Gy/s, à l'œil puis aux trois détecteurs, à sa dernière
    /// mesure.
    seen: Option<[f64; 4]>,
}

impl Source {
    fn new(sample: Sample, mass: f64) -> Self {
        let mut source = Self {
            sample,
            mass,
            photons: Vec::new(),
            heat: 0.0,
            activity: 0.0,
            seen: None,
        };
        source.refresh();
        source
    }

    fn refresh(&mut self) {
        self.photons = grouped(&self.sample.photons());
        self.heat = self.sample.heat();
        self.activity = self.sample.activity();
    }
}

/// Ce que la scène `radioactivite` règle.
struct Bench {
    part: Option<PartId>,
    trial: usize,
    pace: usize,
    days: f64,
    rates: [f64; 3],
}

#[derive(Default)]
pub struct Radiation {
    sources: BTreeMap<PartId, Source>,
    /// Noyaux activés de pièces qui ne font pas encore une source.
    pending: BTreeMap<PartId, f64>,
    bench: Option<Bench>,
    count: u32,
    /// Débit de dose des photons à l'œil du joueur, Gy/s.
    here: f64,
    /// Dose reçue par le joueur depuis le début, Sv.
    dose: f64,
    /// Temps vécu par le corps depuis qu'il est malade, s : il suit l'accélération
    /// de la scène.
    ill: f64,
    /// Débit de ce qui n'est pas une pièce radioactive (réactions), Sv/s.
    reactions: f64,
}

/// Ce qui est entre une source et celui qui la regarde : les pièces, et l'eau d'un
/// bassin.
pub(super) struct Surroundings {
    pub blocks: BTreeMap<PartId, Block>,
    pub water: Option<Block>,
}

impl Surroundings {
    /// Les couches traversées de `from` à `to`, sans les pièces `skip`, l'air en
    /// dernier.
    pub fn layers(&self, from: DVec3, to: DVec3, skip: &[PartId]) -> Vec<Layer> {
        let pieces = (self.blocks.iter())
            .filter(|(id, b)| !b.bare && !skip.contains(id))
            .map(|(_, b)| (b, b.chord(from, to)));
        // L'eau ne compte que hors des pièces qui y trempent.
        let mut layers: Vec<Layer> = pieces
            .filter(|(_, thickness)| *thickness > 0.0)
            .map(|(b, thickness)| Layer {
                matter: b.matter,
                density: b.density,
                thickness,
            })
            .collect();
        let mut solid: f64 = layers.iter().map(|l| l.thickness).sum();
        if let Some(water) = &self.water {
            let thickness = (water.chord(from, to) - solid).max(0.0);
            if thickness > 0.0 {
                solid += thickness;
                layers.push(Layer {
                    matter: Matter::Water,
                    density: 1000.0,
                    thickness,
                });
            }
        }
        layers.push(Layer {
            matter: Matter::Air,
            density: 1.2,
            thickness: (from.distance(to) - solid).max(0.0),
        });
        layers
    }
}

/// Débit de dose à `point` d'une pièce vue à travers ce qui l'entoure. De loin
/// (cinq fois sa taille), elle est prise pour un point.
fn rate(source: &Source, block: &Block, around: &Surroundings, point: DVec3) -> f64 {
    if source.photons.is_empty() {
        return 0.0;
    }
    let (low, high) = block.span();
    let far = point.distance(0.5 * (low + high)) > 5.0 * (high - low).length();
    let points = if far {
        vec![(0.5 * (low + high), 1.0)]
    } else {
        block.points()
    };
    (points.into_iter())
        .map(|(from, weight)| {
            let layers = around.layers(from, point, &[]);
            let distance = from.distance(point).max(0.01);
            weight * air_kerma_rate(&source.photons, distance, &layers)
        })
        .sum()
}

/// Noyaux qu'un flux de neutrons lents rend radioactifs : `(noyau produit, section
/// en barns, masse molaire de la cible, part de la masse de la pièce)`.
fn targets(name: &str) -> Option<(&'static str, f64, f64, f64)> {
    Some(match name {
        "SODIUM" => ("NA-24", 0.53, 23.0, 1.0),
        "ALUMINIUM" => ("AL-28", 0.231, 27.0, 1.0),
        "ALU 6061" | "ALU 2014" => ("AL-28", 0.231, 27.0, 0.95),
        "MANGANESE" => ("MN-56", 13.3, 54.9, 1.0),
        "COBALT" => ("CO-60", 37.2, 58.9, 1.0),
        "OR" => ("AU-198", 98.7, 197.0, 1.0),
        // Le manganèse des aciers, environ 0,6 %.
        "ACIER" | "ACIER CR-MO" | "FER" | "FONTE" => ("MN-56", 13.3, 54.9, 0.006),
        "ACIER INOX" => ("MN-56", 13.3, 54.9, 0.015),
        _ => return None,
    })
}

/// Une dose en Sv, écrite.
fn sieverts(dose: f64) -> String {
    match dose {
        d if d >= 1.0 => format!("{d:.2} SV"),
        d if d >= 1e-3 => format!("{:.2} MSV", 1e3 * d),
        d => format!("{:.2} USV", 1e6 * d),
    }
}

/// Débit en Gy/s, écrit par heure.
fn per_hour(rate: f64) -> String {
    let hourly = rate * 3600.0;
    let (value, unit) = match hourly {
        h if h >= 1.0 => (h, "GY/H"),
        h if h >= 1e-3 => (1e3 * h, "MGY/H"),
        h => (1e6 * h, "UGY/H"),
    };
    if value > 0.0 && value < 0.01 {
        format!("{value:.1e} {unit}").to_uppercase()
    } else {
        format!("{value:.2} {unit}")
    }
}

/// Temps pour recevoir 1 mGy, la dose qu'une année ne doit pas dépasser pour le public.
fn until_limit(rate: f64) -> String {
    let seconds = 1e-3 / rate;
    match seconds {
        s if s > 31_557_600.0 => "PLUS D UN AN".into(),
        s if s > 86_400.0 => format!("{:.0} JOURS", s / 86_400.0),
        s if s > 3600.0 => format!("{:.0} H", s / 3600.0),
        s if s > 60.0 => format!("{:.0} MIN", s / 60.0),
        s => format!("{s:.2} S"),
    }
}

impl Radiation {
    /// La scène `radioactivite`, avec sa source d'essai.
    pub fn bench() -> Self {
        Self {
            bench: Some(Bench {
                part: None,
                trial: 0,
                pace: 0,
                days: 0.0,
                rates: [0.0; 3],
            }),
            ..Self::default()
        }
    }

    /// La pièce qui porte la source d'essai.
    pub fn hold(&mut self, id: PartId) {
        if let Some(bench) = &mut self.bench
            && bench.part.is_none()
        {
            bench.part = Some(id);
        }
    }

    /// Ajoute `dose` Sv au joueur, qui la reçoit au débit `rate`.
    pub fn expose(&mut self, dose: f64, rate: f64) {
        if dose.is_finite() && rate.is_finite() {
            self.dose += dose;
            self.reactions += rate;
        }
    }

    /// Active la pièce `id` (de matière `name` et de masse `mass`) qu'ont
    /// traversée `fluence` neutrons lents par m².
    pub fn activate(&mut self, id: PartId, name: &str, mass: f64, fluence: f64) {
        let Some((product, barns, molar, share)) = targets(name) else {
            return;
        };
        let nuclei = share * mass / (molar * DALTON);
        let atoms = fluence * barns * 1e-28 * nuclei;
        // Sous quelques noyaux, ce n'est pas encore une source : ils s'ajoutent.
        if !self.sources.contains_key(&id) {
            let held = self.pending.entry(id).or_default();
            *held += atoms;
            if *held < 1e3 {
                return;
            }
        }
        let atoms = self.pending.remove(&id).unwrap_or(atoms);
        self.sources
            .entry(id)
            .or_insert_with(|| Source::new(Sample::empty(), mass))
            .sample
            .add(product, atoms);
    }

    /// Ce que la maladie laisse de vitesse au joueur, de 0 à 1.
    pub fn vigor(&self) -> f64 {
        sickness::vigor(self.dose, self.ill)
    }

    /// Fait passer `time` secondes pour le corps du joueur.
    fn live(&mut self, time: f64) {
        if self.dose >= sickness::THRESHOLD {
            self.ill += time;
        }
    }

    /// Activité de la pièce `id`, Bq.
    #[cfg(test)]
    pub fn activity(&self, id: PartId) -> f64 {
        self.sources.get(&id).map_or(0.0, |s| s.sample.activity())
    }

    /// Dose reçue par le joueur, Sv.
    #[cfg(test)]
    pub fn dose(&self) -> f64 {
        self.dose
    }

    pub fn adjust(&mut self, next: i32, faster: i32) {
        let Some(bench) = &mut self.bench else {
            return;
        };
        bench.pace = (bench.pace as i32 + faster).clamp(0, PACES.len() as i32 - 1) as usize;
        if next != 0 {
            bench.trial = (bench.trial as i32 + next).rem_euclid(TRIALS.len() as i32) as usize;
            bench.days = 0.0;
            if let Some(id) = bench.part {
                self.sources.remove(&id);
            }
            // Mesure sans attendre.
            self.count = 0;
        }
    }

    pub fn lines(&self) -> Vec<String> {
        let mut lines = Vec::new();
        if let Some(bench) = &self.bench {
            lines.push(format!(
                "SOURCE: 1 G DE {}   (FLECHES GAUCHE ET DROITE)",
                TRIALS[bench.trial].1
            ));
            lines.push(format!(
                "{}, {:.2} AN ECOULES   (FLECHES HAUT ET BAS)",
                PACES[bench.pace].1,
                bench.days / 365.25
            ));
            if let Some(source) = bench.part.and_then(|id| self.sources.get(&id)) {
                let line = format!(
                    "ACTIVITE: {:.2e} BQ   CHALEUR: {:.2e} W",
                    source.activity, source.heat
                );
                lines.push(line.to_uppercase());
                let beta = source.sample.beta_endpoint();
                lines.push(format!(
                    "DANS L AIR, ALPHA ARRETES EN {:.0} CM, BETA EN {:.1} M AU PLUS",
                    100.0 * alpha_range_in_air(5000.0),
                    beta_range_in_air(beta)
                ));
            }
            for ((_, name), rate) in PROBES.iter().zip(bench.rates) {
                lines.push(format!("{name}: {}", per_hour(rate)));
            }
        }
        if !self.sources.is_empty() {
            let activity: f64 = self.sources.values().map(|s| s.activity).sum();
            let heat: f64 = self.sources.values().map(|s| s.heat).sum();
            if self.bench.is_none() {
                let line = format!("RADIOACTIVITE: {activity:.2e} BQ, {heat:.2e} W DE CHALEUR");
                lines.push(line.to_uppercase());
            }
            lines.push(format!(
                "GAMMA ICI: {}   1 MGY RECU EN {}",
                per_hour(self.here),
                until_limit(self.here)
            ));
        }
        if self.dose > 1e-7 {
            if self.reactions > 0.0 {
                let line = format!("NEUTRONS ET REACTIONS ICI: {:.2e} SV/S", self.reactions);
                lines.push(line.to_uppercase());
            }
            lines.push(format!(
                "DOSE RECUE: {}   {}",
                sieverts(self.dose),
                sickness::outlook(self.dose)
            ));
        }
        lines.extend(sickness::line(self.dose, self.ill));
        lines
    }

    pub fn drawn(&self) -> Vec<Drawn> {
        if self.bench.is_none() {
            return Vec::new();
        }
        (PROBES.iter())
            .map(|&(position, _)| Drawn {
                position,
                orientation: DQuat::IDENTITY,
                visual: Visual {
                    mesh: Mesh::Sphere,
                    scale: DVec3::splat(0.06),
                    color: [0.15, 0.75, 0.3],
                    opacity: 1.0,
                    material: None,
                },
            })
            .collect()
    }
}

/// Les pièces de la scène `radioactivite` : la source d'essai et les deux écrans.
pub(super) fn contents() -> Result<Vec<Spawn>, SimulationError> {
    let piece = |at: DVec3, size: DVec3, name: &str| {
        let of = material(name);
        decor(at, Form::Block, size, of.color).map(|spawn| Spawn {
            material: of,
            mass: of.density * size.element_product(),
            ..spawn
        })
    };
    Ok(vec![
        // La source d'essai d'abord : la scène la reconnaît à son rang.
        piece(SOURCE, DVec3::splat(0.04), "ACIER INOX")?,
        piece(
            DVec3::new(0.8, 0.0, 0.15),
            DVec3::new(0.05, 0.5, 0.3),
            "PLOMB",
        )?,
        piece(
            DVec3::new(0.3, 0.5, 0.15),
            DVec3::new(0.5, 0.2, 0.3),
            "BETON",
        )?,
    ])
}

impl Scene {
    /// Les pièces et l'eau, telles que les rayonnements les traversent.
    pub(super) fn surroundings(&self) -> Surroundings {
        let trial = self.radiation.bench.as_ref().and_then(|b| b.part);
        let blocks = (self.objects.iter())
            .filter_map(|(&id, object)| {
                let (position, turn) = self.placed(id)?;
                let of = object.visual.material?;
                let mut block = Block::new(object, of, position, turn);
                block.bare = trial == Some(id);
                Some((id, block))
            })
            .collect();
        let water = (self.tank.as_ref())
            .filter(|t| matches!(t.liquid(), Liquid::Water | Liquid::Boiling))
            .and_then(|tank| {
                let level = tank.level();
                let of = Material::named("BETON")?;
                Some(Block {
                    of,
                    matter: Matter::Water,
                    density: 1000.0,
                    position: DVec3::Z * 0.5 * level.z,
                    turn: DQuat::IDENTITY,
                    parts: vec![(
                        Primitive::Box {
                            half: level.with_z(0.5 * level.z),
                        },
                        DVec3::ZERO,
                        DQuat::IDENTITY,
                    )],
                    bare: false,
                })
            });
        Surroundings { blocks, water }
    }

    /// Fait se désintégrer les pièces radioactives, les chauffe et mesure la dose.
    pub(super) fn irradiate(&mut self) {
        let radiation = &mut self.radiation;
        radiation.reactions = 0.0;
        let bench = (radiation.bench.as_ref()).map(|b| (b.part, b.trial, b.pace));
        let pace = bench.map_or(1.0, |(_, _, pace)| PACES[pace].0);
        let lived = self.reactor.as_ref().map_or(pace, Reactor::pace);
        radiation.live(TIME_STEP * lived);
        radiation
            .sources
            .retain(|id, _| self.objects.contains_key(id));
        for (&id, object) in &self.objects {
            let (kind, mass) = match bench {
                Some((Some(part), trial, _)) if part == id => {
                    let name = TRIALS[trial].0;
                    let kind = if name.contains('-') {
                        Ok(name)
                    } else {
                        Err(name)
                    };
                    (Some(kind), TRIAL_MASS)
                }
                _ => {
                    let of = object.visual.material;
                    (of.and_then(|m| radioactive(m.name)), object.mass)
                }
            };
            let Some(kind) = kind else { continue };
            if let Some(source) = radiation.sources.get_mut(&id) {
                // La pièce a perdu de la matière.
                if mass < source.mass {
                    source.sample.keep(mass / source.mass);
                    source.mass = mass;
                    source.refresh();
                }
            } else if let Some(sample) = sample(kind, mass) {
                radiation.sources.insert(id, Source::new(sample, mass));
                radiation.count = 0;
            }
        }
        if radiation.sources.is_empty() {
            radiation.here = 0.0;
            return;
        }
        self.measure(pace);
        self.radiation.dose += self.radiation.here * TIME_STEP;
        self.radiation.count += 1;
        self.decay_heat();
    }

    /// Vieillit et mesure les sources **chacune son tour**, une fois en `PERIOD`
    /// pas : un pas ne paie jamais pour toutes à la fois.
    fn measure(&mut self, pace: f64) {
        let turn = (self.radiation.count % PERIOD) as usize;
        let elapsed = f64::from(PERIOD) * TIME_STEP * pace;
        let started = self.radiation.count > 0;
        let mut fresh = 0;
        let mut due = Vec::new();
        for (rank, (&id, source)) in self.radiation.sources.iter_mut().enumerate() {
            let turning = rank % PERIOD as usize == turn;
            if turning && started && source.seen.is_some() {
                source.sample.age(elapsed);
                source.refresh();
            }
            // Une source neuve est mesurée sans attendre son tour, quatre au plus
            // par pas.
            let new = source.seen.is_none() && fresh < 4;
            fresh += usize::from(new);
            if turning || new {
                due.push(id);
            }
        }
        if turn == 0
            && started
            && let Some(bench) = &mut self.radiation.bench
        {
            bench.days += elapsed / 86_400.0;
        }
        if !due.is_empty() {
            let around = self.surroundings();
            let eye = self.target;
            let bench = self.radiation.bench.is_some();
            for id in due {
                let Some(source) = self.radiation.sources.get_mut(&id) else {
                    continue;
                };
                let Some(block) = around.blocks.get(&id) else {
                    continue;
                };
                let mut seen = [0.0; 4];
                seen[0] = rate(source, block, &around, eye);
                if bench {
                    for (value, (at, _)) in seen[1..].iter_mut().zip(PROBES) {
                        *value = rate(source, block, &around, at);
                    }
                }
                source.seen = Some(seen);
            }
        }
        let radiation = &mut self.radiation;
        let total = |k: usize| {
            (radiation.sources.values())
                .filter_map(|s| s.seen.map(|seen| seen[k]))
                .sum::<f64>()
        };
        radiation.here = total(0);
        let rates = [total(1), total(2), total(3)];
        if let Some(bench) = &mut radiation.bench {
            bench.rates = rates;
        }
    }

    /// Donne aux pièces la chaleur de leurs désintégrations, accélérée comme les autres.
    fn decay_heat(&mut self) {
        let hasty = self.haste * TIME_STEP;
        let heats: Vec<(PartId, f64)> = (self.radiation.sources.iter())
            .map(|(&id, source)| (id, source.heat))
            .collect();
        for (id, heat) in heats {
            self.warm(id, heat * hasty);
        }
    }

    /// Donne `energy` J à une pièce. Sous 1 W/m² pendant ce pas, elle n'est pas
    /// suivie.
    pub(super) fn warm(&mut self, id: PartId, energy: f64) {
        let followed = (self.fire.as_ref()).is_some_and(|fire| fire.surface(id).is_some());
        if !followed {
            let Some(near) = self.near(id) else { return };
            let area = burst::panels(&*self.objects[&id].shape).area();
            // Moins de 1 W/m² ne se voit pas : la pièce n'est pas suivie.
            if energy < area * self.haste * TIME_STEP {
                return;
            }
            (self.fire)
                .get_or_insert_with(|| Fires::new(None).with_haste(self.haste))
                .follow(&near, || area);
        }
        if let Some(fire) = &mut self.fire {
            fire.draw(id, -energy);
        }
    }

    /// Débits de dose aux détecteurs de la scène `radioactivite`, Gy/s.
    #[cfg(test)]
    fn probes(&self) -> [f64; 3] {
        self.radiation.bench.as_ref().map_or([0.0; 3], |b| b.rates)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scene::Kind;

    fn run(scene: &mut Scene, steps: u32) {
        (0..steps).for_each(|_| scene.step().unwrap());
    }

    #[test]
    fn a_chord_is_as_long_as_what_the_ray_crosses() {
        let ball = Primitive::Sphere { radius: 1.0 };
        let across = |shape, a: [f64; 3], b: [f64; 3]| crossed(shape, a.into(), b.into());
        assert!((across(ball, [-5.0, 0.0, 0.0], [5.0, 0.0, 0.0]) - 2.0).abs() < 1e-12);
        assert!((across(ball, [0.0, 0.0, 0.0], [5.0, 0.0, 0.0]) - 1.0).abs() < 1e-12);
        assert_eq!(across(ball, [-5.0, 2.0, 0.0], [5.0, 2.0, 0.0]), 0.0);
        let slab = Primitive::Box {
            half: DVec3::new(0.1, 1.0, 1.0),
        };
        assert!((across(slab, [-1.0, 0.0, 0.0], [1.0, 0.0, 0.0]) - 0.2).abs() < 1e-12);
        assert_eq!(across(slab, [0.5, 0.0, 0.0], [1.0, 0.0, 0.0]), 0.0);
        let can = Primitive::Cylinder {
            half_height: 0.5,
            radius: 1.0,
        };
        assert!((across(can, [0.0, 0.0, -2.0], [0.0, 0.0, 2.0]) - 1.0).abs() < 1e-12);
        assert!((across(can, [-3.0, 0.0, 0.0], [3.0, 0.0, 0.0]) - 2.0).abs() < 1e-12);
    }

    #[test]
    fn lead_and_concrete_shield_the_trial_source() {
        let mut scene = Scene::new(Kind::Radioactivity).unwrap();
        run(&mut scene, 2);
        let [bare, lead, concrete] = scene.probes();
        // Cobalt 60, 1 g à 1 m : environ 0,307 µGy m²/(MBq h) × 4,2e7 MBq.
        assert!(
            (bare * 3600.0 / 12.8 - 1.0).abs() < 0.1,
            "{}",
            bare * 3600.0
        );
        // Faisceau étroit : exp(−0,0577 cm²/g × 11,34 × 5 cm) ≈ 0,038, à peu près
        // doublé par les photons diffusés.
        assert!((0.05..0.1).contains(&(lead / bare)), "{}", lead / bare);
        assert!(
            (0.12..0.25).contains(&(concrete / bare)),
            "{}",
            concrete / bare
        );
        // Le césium 137 est plus faible, et le plomb l'arrête mieux.
        scene.adjust(1, 0);
        run(&mut scene, 2);
        let [cesium, behind, _] = scene.probes();
        assert!(cesium < 0.5 * bare);
        assert!(behind / cesium < lead / bare);
    }

    #[test]
    fn every_trial_source_runs_and_decays() {
        let mut scene = Scene::new(Kind::Radioactivity).unwrap();
        scene.adjust(0, 3);
        for _ in TRIALS {
            run(&mut scene, 121);
            assert!(scene.probes().iter().all(|r| r.is_finite() && *r >= 0.0));
            assert!(scene.radiation.lines().len() >= 8);
            scene.adjust(1, 0);
        }
        // Un an par seconde : le cobalt perd 12 % de son activité.
        run(&mut scene, 2);
        let part = scene.radiation.bench.as_ref().unwrap().part.unwrap();
        let start = scene.radiation.sources[&part].activity;
        run(&mut scene, 120);
        let ratio = scene.radiation.sources[&part].activity / start;
        assert!((ratio - 0.877).abs() < 0.04, "{ratio}");
    }

    #[test]
    #[ignore = "mesure du coût, à lancer en release"]
    fn probe_cost_of_many_sources() {
        let mut scene = Scene::new(Kind::Radioactivity).unwrap();
        let of = Material::named("URANIUM").unwrap();
        for i in 0..40 {
            let size = DVec3::splat(0.1);
            let at = DVec3::new(
                f64::from(i % 8) * 0.2 - 0.8,
                -0.6 - f64::from(i / 8) * 0.2,
                0.05,
            );
            let spawn = decor(at, Form::Block, size, of.color).unwrap();
            let spawn = Spawn {
                material: of,
                mass: of.density * size.element_product(),
                ..spawn
            };
            scene.add(spawn, &[]).unwrap();
        }
        run(&mut scene, 2);
        // Un pas sur trente mesure la dose.
        let mut worst = 0.0_f64;
        let start = std::time::Instant::now();
        for _ in 0..120 {
            let step = std::time::Instant::now();
            scene.step().unwrap();
            worst = worst.max(step.elapsed().as_secs_f64());
        }
        println!(
            "43 pièces dont 41 sources : {:.2} ms par pas en moyenne, pire {:.1} ms",
            start.elapsed().as_secs_f64() / 120.0 * 1e3,
            worst * 1e3
        );
    }

    #[test]
    fn the_water_of_a_tank_is_a_screen() {
        let mut scene = Scene::new(Kind::Water).unwrap();
        scene.step().unwrap();
        let around = scene.surroundings();
        let depth = around.water.as_ref().unwrap().span().1.z;
        let up = around.layers(DVec3::Z * 0.01, DVec3::Z * 3.0, &around_ids(&around));
        let water: f64 = (up.iter().filter(|l| l.matter == Matter::Water))
            .map(|l| l.thickness)
            .sum();
        assert!((water - (depth - 0.01)).abs() < 1e-9, "{water} {depth}");
    }

    fn around_ids(around: &Surroundings) -> Vec<PartId> {
        around.blocks.keys().copied().collect()
    }

    #[test]
    fn a_polonium_piece_warms_itself() {
        let mut scene = Scene::new(Kind::Radioactivity).unwrap();
        let part = scene.radiation.bench.as_ref().unwrap().part.unwrap();
        scene.objects.get_mut(&part).unwrap().visual.material = Material::named("ACIER INOX");
        let lead = (scene.objects.iter())
            .find(|(_, o)| o.visual.material.is_some_and(|m| m.name == "PLOMB"))
            .map(|(id, _)| *id)
            .unwrap();
        scene.objects.get_mut(&lead).unwrap().visual.material = Material::named("POLONIUM");
        run(&mut scene, 240);
        let surface = scene.fire.as_ref().and_then(|f| f.surface(lead)).unwrap();
        assert!(surface > 400.0 && surface.is_finite(), "{surface}");
    }
}
