//! Ce que l'eau et l'air font aux métaux posés, dans toutes les scènes : le lithium et le
//! sodium réagissent, et explosent s'ils trempent ; dans la scène `rouille`, le fer et le zinc
//! se corrodent, des années en quelques secondes. Voir
//! `.agents/knowledge/physics/chemistry/corrosion.md` et `redox.md`.

use std::collections::{BTreeMap, BTreeSet};

use engine_core::{DQuat, DVec3};
use physics_chemistry::{AlkaliMetal, Atmosphere, Bath, Corroding};
use physics_structures::PartId;

use super::{Drawn, Mesh, TIME_STEP, Visual};

/// Température de l'air (K) et son humidité relative, choisie.
const AIR: f64 = 293.15;
const HUMIDITY: f64 = 0.5;
/// Sous cette masse (kg), un reste de lithium ou de sodium n'explose plus et disparaît.
const CRUMB: f64 = 1e-3;
/// Part de masse perdue avant de refaire la forme, et part sous laquelle la pièce tombe en
/// poussière.
const LOST: f64 = 0.02;
const DUST: f64 = 0.05;
/// Années par seconde de jeu.
const SPEEDS: [f64; 5] = [0.0, 0.5, 1.0, 2.0, 5.0];

/// Où se trouvent les métaux de la scène `rouille`.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Place {
    Air(Atmosphere),
    Water(Bath),
}

const PLACES: [(Place, &str); 8] = [
    (Place::Air(Atmosphere::Dry), "AIR C1: INTERIEUR SEC"),
    (Place::Air(Atmosphere::Rural), "AIR C2: CAMPAGNE"),
    (Place::Air(Atmosphere::Urban), "AIR C3: VILLE"),
    (Place::Air(Atmosphere::Industrial), "AIR C4: USINE OU COTE"),
    (Place::Air(Atmosphere::Marine), "AIR C5: COTE TRES SALEE"),
    (Place::Air(Atmosphere::Extreme), "AIR CX: EN MER"),
    (Place::Water(Bath::Fresh), "PLONGE DANS L EAU DOUCE"),
    (Place::Water(Bath::Sea), "PLONGE DANS LA MER"),
];

impl Place {
    /// Profondeur (m) perdue par face.
    fn depth(self, metal: Corroding, years: f64) -> f64 {
        match self {
            Self::Air(air) => metal.depth(air, years),
            Self::Water(bath) => metal.immersed_depth(bath, years),
        }
        .unwrap_or(0.0)
    }
}

/// Milieu et temps de la scène `rouille`.
pub struct Climate {
    place: usize,
    speed: usize,
    years: f64,
}

impl Climate {
    pub fn new() -> Self {
        Self {
            place: 4,
            speed: 2,
            years: 0.0,
        }
    }

    pub fn adjust(&mut self, next: i32, faster: i32) {
        let moved = |at: usize, by: i32, count: usize| {
            (at as i32).saturating_add(by).clamp(0, count as i32 - 1) as usize
        };
        self.place = moved(self.place, next, PLACES.len());
        self.speed = moved(self.speed, faster, SPEEDS.len());
    }

    fn lines(&self) -> Vec<String> {
        let (place, name) = PLACES[self.place];
        let years = self.years;
        let depth = |metal: Corroding| format!("-{:.0} UM", 1e6 * place.depth(metal, years));
        vec![
            format!("{name}   (FLECHES GAUCHE ET DROITE)"),
            format!(
                "TEMPS: {years:.1} ANS, {:.1} PAR SECONDE (FLECHES HAUT ET BAS)",
                SPEEDS[self.speed]
            ),
            format!(
                "ICI DEPUIS LE DEBUT: ACIER {}, ZINC {} PAR FACE",
                depth(Corroding::Steel),
                depth(Corroding::Zinc)
            ),
            "4 FE + 3 O2 + 6 H2O -> 4 FE(OH)3   L INOX N EST PAS ATTAQUE".into(),
        ]
    }
}

fn alkali(name: &str) -> Option<AlkaliMetal> {
    match name {
        "LITHIUM" => Some(AlkaliMetal::Lithium),
        "SODIUM" => Some(AlkaliMetal::Sodium),
        _ => None,
    }
}

fn corroding(name: &str) -> Option<Corroding> {
    match name {
        "FER" | "ACIER" | "ACIER CR-MO" | "FONTE" => Some(Corroding::Steel),
        "ZINC" => Some(Corroding::Zinc),
        _ => None,
    }
}

/// Une pièce, telle que la scène la voit.
pub struct Exposed {
    pub id: PartId,
    pub material: &'static str,
    pub density: f64,
    /// Masse, en kg, de la forme actuelle.
    pub mass: f64,
    /// Température de sa surface, en K, si elle a chauffé.
    pub surface: Option<f64>,
    /// Température de l'eau (K) et part mouillée ; 1 si la pièce trempe.
    pub wet: Option<(f64, f64)>,
    /// Dessus de la pièce.
    pub top: DVec3,
}

struct Piece {
    /// Masse et surface au départ, et masse qui reste.
    first: f64,
    area: f64,
    mass: f64,
    /// Épaisseur (m) attaquée par l'air.
    depth: f64,
    /// Temps passé dans l'eau depuis le début ou la dernière explosion, en s.
    soaked: f64,
    metal: Metal,
    /// L'explosion attendue, si la pièce trempe.
    delay: Option<f64>,
    wet: bool,
    /// Assez chaude pour ne plus seulement ternir : le feu s'en occupe.
    hot: bool,
}

#[derive(Clone, Copy, PartialEq)]
enum Metal {
    Alkali(AlkaliMetal),
    Corroding(Corroding),
}

/// Ce que la scène doit faire d'une pièce.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Effect {
    /// Réduire à cette part de sa masse.
    Shrink(PartId, f64),
    Remove(PartId),
    /// Libérer cette énergie (J) en ce point.
    Blast(DVec3, f64),
}

pub struct Attack {
    pieces: BTreeMap<PartId, Piece>,
    pub climate: Option<Climate>,
}

impl Climate {
    /// L'eau, quand les métaux y sont plongés.
    pub fn drawn(&self) -> Option<Drawn> {
        let color = match PLACES[self.place].0 {
            Place::Air(_) => return None,
            Place::Water(Bath::Fresh) => [0.45, 0.70, 0.75],
            Place::Water(Bath::Sea) => [0.10, 0.35, 0.50],
        };
        Some(Drawn {
            position: DVec3::new(0.0, -1.6, 0.25),
            orientation: DQuat::IDENTITY,
            visual: Visual {
                mesh: Mesh::Cube,
                scale: DVec3::new(1.1, 0.75, 0.25),
                color,
                opacity: 0.35,
                material: None,
            },
        })
    }
}

impl Attack {
    pub fn new(climate: Option<Climate>) -> Self {
        Self {
            pieces: BTreeMap::new(),
            climate,
        }
    }

    /// Vrai si l'eau ou l'air attaque ce matériau ici.
    pub fn concerns(&self, material: &str) -> bool {
        alkali(material).is_some() || (self.climate.is_some() && corroding(material).is_some())
    }

    /// Arrête le temps du climat et donne à une pièce déjà suivie cette épaisseur mangée (m).
    #[cfg(test)]
    pub fn rust(&mut self, id: PartId, depth: f64) {
        self.climate.get_or_insert_with(Climate::new).speed = 0;
        if let Some(piece) = self.pieces.get_mut(&id) {
            piece.depth = depth;
        }
    }

    /// Les pièces dont l'air a mangé plus de `depth` (m) : leur rouille est plus épaisse encore.
    pub fn thicker(&self, depth: f64) -> BTreeSet<PartId> {
        (self.pieces.iter())
            .filter(|(_, piece)| piece.depth > depth)
            .map(|(id, _)| *id)
            .collect()
    }

    /// Avance d'un pas. `area` donne la surface d'une pièce nouvelle. Une seule pièce explose
    /// à la fois, et aucune si `busy`.
    pub fn step(
        &mut self,
        exposed: &[Exposed],
        area: impl Fn(PartId) -> f64,
        mut busy: bool,
    ) -> Vec<Effect> {
        let mut effects = Vec::new();
        self.pieces
            .retain(|id, _| exposed.iter().any(|e| e.id == *id));
        let mut aging = None;
        if let Some(climate) = &mut self.climate {
            let from = climate.years;
            climate.years += SPEEDS[climate.speed] * TIME_STEP;
            aging = Some((PLACES[climate.place].0, from, climate.years));
        }
        for part in exposed {
            let metal = (alkali(part.material).map(Metal::Alkali))
                .or_else(|| corroding(part.material).map(Metal::Corroding));
            let Some(metal) = metal else { continue };
            let piece = self.pieces.entry(part.id).or_insert_with(|| Piece {
                first: part.mass,
                area: area(part.id),
                mass: part.mass,
                depth: 0.0,
                soaked: 0.0,
                metal,
                delay: None,
                wet: false,
                hot: false,
            });
            // Le feu a pu en brûler aussi.
            piece.mass = piece.mass.min(part.mass);
            match metal {
                Metal::Alkali(metal) => {
                    if let Some(energy) = piece.react(metal, part, busy) {
                        busy = true;
                        effects.push(Effect::Blast(part.top, energy));
                    }
                    if piece.mass < CRUMB {
                        effects.push(Effect::Remove(part.id));
                        continue;
                    }
                }
                Metal::Corroding(metal) => {
                    let Some((place, from, to)) = aging else {
                        continue;
                    };
                    let depth = |years| place.depth(metal, years);
                    piece.depth += depth(to) - depth(from);
                    // La surface reste celle du départ : une tôle s'amincit.
                    piece.mass = piece.first - part.density * piece.area * piece.depth;
                    if piece.mass < DUST * piece.first {
                        effects.push(Effect::Remove(part.id));
                        continue;
                    }
                }
            }
            let left = piece.mass / part.mass;
            if left < 1.0 - LOST {
                effects.push(Effect::Shrink(part.id, left));
            }
        }
        effects
    }

    /// Couleur d'une pièce rouillée, ternie, ou qui brûle sur l'eau.
    pub fn color(&self, id: PartId, plain: [f32; 3]) -> Option<[f32; 3]> {
        let piece = self.pieces.get(&id)?;
        // Épaisseur qui change la couleur aux deux tiers : choix de dessin.
        let (tint, scale) = match piece.metal {
            Metal::Alkali(AlkaliMetal::Sodium) if piece.wet => return Some([1.0, 0.70, 0.20]),
            Metal::Alkali(_) => ([0.86, 0.86, 0.82], 1e-6),
            Metal::Corroding(Corroding::Steel) => ([0.45, 0.20, 0.08], 40e-6),
            Metal::Corroding(Corroding::Zinc) => ([0.80, 0.82, 0.82], 5e-6),
        };
        let share = (1.0 - (-piece.depth / scale).exp()) as f32;
        (share > 0.01).then(|| std::array::from_fn(|k| plain[k] + share * (tint[k] - plain[k])))
    }

    pub fn lines(&self) -> Vec<String> {
        let mut lines = self.climate.as_ref().map_or_else(Vec::new, Climate::lines);
        for metal in [AlkaliMetal::Sodium, AlkaliMetal::Lithium] {
            let name = match metal {
                AlkaliMetal::Lithium => "LITHIUM",
                AlkaliMetal::Sodium => "SODIUM",
            };
            let own = || (self.pieces.values()).filter(|p| p.metal == Metal::Alkali(metal));
            let mass: f64 = own().map(|p| p.mass).sum();
            let soon = (own().filter_map(|p| Some(p.delay? - p.soaked))).reduce(f64::min);
            if let Some(soon) = soon {
                lines.push(format!(
                    "{name} DANS L EAU: EXPLOSION DANS {:.0} S, RESTE {mass:.2} KG",
                    soon.max(0.0)
                ));
            } else if own().any(|p| p.wet) {
                lines.push(format!(
                    "{name} MOUILLE: IL REAGIT SANS EXPLOSER, RESTE {mass:.2} KG"
                ));
            } else if own().any(|p| !p.hot) {
                lines.push(format!("{name} A L AIR HUMIDE: IL TERNIT SANS EXPLOSER"));
            }
        }
        lines
    }
}

impl Piece {
    /// Fait réagir un métal alcalin ; rend l'énergie (J) de l'explosion s'il y en a une.
    fn react(&mut self, metal: AlkaliMetal, part: &Exposed, busy: bool) -> Option<f64> {
        let [solid, _] = metal.compounds();
        let area = self.area * (self.mass / self.first).cbrt().powi(2);
        let (water, share) = part.wet.unwrap_or((AIR, 0.0));
        let by_air = metal.humid_air_rate(AIR, HUMIDITY) * solid.molar_mass();
        self.depth += (1.0 - share) * by_air * TIME_STEP / part.density;
        let by_water = metal.rate(water, 0.0) * solid.molar_mass();
        let eaten = area * (share * by_water + (1.0 - share) * by_air) * TIME_STEP;
        self.mass = (self.mass - eaten).max(0.0);
        self.wet = share > 0.0;
        self.hot = part.surface.is_some_and(|t| t > 400.0);
        // Un simple film d'eau ne fait pas exploser : tous les essais sont dans un bain.
        self.delay = (share >= 1.0 && self.mass >= CRUMB)
            .then(|| metal.plunged_explosion_delay(part.surface.unwrap_or(AIR), water))
            .flatten();
        let Some(delay) = self.delay else {
            self.soaked = 0.0;
            return None;
        };
        self.soaked += TIME_STEP;
        if busy || self.soaked < delay {
            return None;
        }
        self.soaked = 0.0;
        let gone = metal.engaged(self.mass);
        self.mass -= gone;
        Some(metal.blast_energy(gone))
    }
}
