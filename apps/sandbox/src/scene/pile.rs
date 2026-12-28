//! La scène `pile` : deux métaux dans deux solutions, ou une batterie, reliés par une lampe ou un générateur.
//! Tension, courant et quantités viennent de `physics-chemistry` ; le temps est accéléré, et
//! les électrons sont un dessin.

use engine_core::{DQuat, DVec3};
use physics_chemistry::{
    Cathode, Cell, Circuit, Compound, Couple, FARADAY, Half, HotCell, Pole, Redox, phosphate_fade,
};

use super::{Drawn, Mesh, Visual};

/// Température (K), volume de chaque solution (m³), métal au départ (mol) et résistance
/// interne (Ω, choisie).
const ROOM: f64 = 298.15;
const VOLUME: f64 = 1e-4;
const METAL: f64 = 0.1;
const INTERNAL: f64 = 1.0;
/// Résistance de la lampe, en Ω, et puissance qui la fait briller pleinement, en W.
const LAMP: f64 = 10.0;
const BRIGHT: f64 = 0.15;
/// Secondes calculées par seconde de jeu : une heure.
const SPEED: f64 = 3600.0;
/// Chaleur que gardent les deux bacs d'eau (J/K), et chaleur cédée à l'air (W/K) : ordre de
/// grandeur, 10 W/(m²·K) sur 5 dm².
const STORED: f64 = 2.0 * VOLUME * 1e3 * 4186.0;
const COOLED: f64 = 0.5;
/// Usure (part de capacité) à partir de laquelle la batterie est refaite plus petite.
const WEAR: f64 = 1e-3;
/// Secondes calculées par seconde de jeu dans le four, et sa température (°C) au premier cran
/// et par cran.
const BAKING: f64 = 60.0;
const OVEN: [f64; 2] = [100.0, 10.0];
/// Puissance (W) des réactions au-delà de laquelle le gaz qui sort est dessiné en feu.
const FLAMING: f64 = 20.0;
/// Cran du générateur, en V, et nombre de crans.
const NOTCH: f64 = 0.2;
const NOTCHES: i32 = 20;

/// Bacs : distance au milieu, profondeur, et demi-côtés (m).
const APART: f64 = 0.42;
const DEPTH: f64 = -2.0;
const JAR: DVec3 = DVec3::new(0.26, 0.20, 0.25);
/// Hauteur du fil, et place de la lampe.
const WIRE: f64 = 1.0;
const DOTS: usize = 14;

const GREY: [f32; 3] = [0.55, 0.57, 0.60];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Model {
    ZincCopper,
    IronCopper,
    CopperSilver,
    ZincSilver,
    Concentration,
    Lead,
    Lithium,
    /// Un petit élément chargé, dans un four.
    Oven(Cathode),
}

/// Un côté : l'ion et le solide de la pile chargée, le couple, et ce qu'il y a au départ
/// (mol).
struct Side {
    ion: Compound,
    solid: Compound,
    couple: Couple,
    amounts: Vec<(Compound, f64)>,
}

impl Model {
    const ALL: [Self; 9] = [
        Self::ZincCopper,
        Self::IronCopper,
        Self::CopperSilver,
        Self::ZincSilver,
        Self::Concentration,
        Self::Lead,
        Self::Lithium,
        Self::Oven(Cathode::IronPhosphate),
        Self::Oven(Cathode::CobaltOxide),
    ];

    fn name(self) -> &'static str {
        match self {
            Self::ZincCopper => "PILE DANIELL: ZINC ET CUIVRE",
            Self::IronCopper => "PILE: FER ET CUIVRE",
            Self::CopperSilver => "PILE: CUIVRE ET ARGENT",
            Self::ZincSilver => "PILE: ZINC ET ARGENT",
            Self::Concentration => "PILE DE CONCENTRATION: CUIVRE ET CUIVRE",
            Self::Lead => "BATTERIE AU PLOMB, UN ELEMENT",
            Self::Lithium => "BATTERIE LITHIUM-FER-PHOSPHATE",
            Self::Oven(Cathode::IronPhosphate) => "BATTERIE LITHIUM-FER-PHOSPHATE DANS UN FOUR",
            Self::Oven(Cathode::CobaltOxide) => "BATTERIE LITHIUM-COBALT DANS UN FOUR",
        }
    }

    /// Vrai si les solides restent sur les plaques au lieu de se dissoudre.
    fn battery(self) -> bool {
        matches!(self, Self::Lead | Self::Lithium | Self::Oven(_))
    }

    /// Borne négative, puis borne positive.
    fn sides(self) -> [Side; 2] {
        let litres = 1e3 * VOLUME;
        let metal = |ion: Compound, solid: Compound, strength: f64| Side {
            ion,
            solid,
            couple: Couple::new(ion, solid).expect("un métal et son ion"),
            amounts: vec![(ion, strength * litres), (solid, METAL)],
        };
        let zinc = || metal(Compound::zinc_ion(), Compound::zinc(), 0.5);
        let copper = |strength| metal(Compound::copper_ion(), Compound::copper(), strength);
        let silver = || metal(Compound::silver_ion(), Compound::silver(), 0.5);
        // Oxydant, réducteur, puis lequel des deux est là quand la batterie est chargée.
        let plate = |ion, [high, low]: [Compound; 2], solid, others: &[(Compound, f64)]| {
            let spent = if solid == high { low } else { high };
            let mut amounts = vec![(solid, METAL), (spent, 0.1 * METAL)];
            amounts.extend_from_slice(others);
            Side {
                ion,
                solid,
                couple: Couple::with_ion(high, low, ion).expect("deux états d'une plaque"),
                amounts,
            }
        };
        match self {
            Self::ZincCopper => [zinc(), copper(0.5)],
            Self::IronCopper => [
                metal(Compound::ferrous_ion(), Compound::iron(), 0.5),
                copper(0.5),
            ],
            Self::CopperSilver => [copper(0.5), silver()],
            Self::ZincSilver => [zinc(), silver()],
            Self::Concentration => [copper(0.01), copper(1.0)],
            // Acide sulfurique à 4,5 mol/L, compté comme entièrement séparé en ions.
            Self::Lead => {
                let (sulfate, spent) = (Compound::sulfate(), Compound::lead_sulfate());
                let (lead, dioxide) = (Compound::lead(), Compound::lead_dioxide());
                let sulfates = (sulfate, 4.5 * litres);
                let acid = [sulfates, (Compound::proton(), 9.0 * litres)];
                [
                    plate(sulfate, [spent, lead], lead, &[sulfates]),
                    plate(sulfate, [dioxide, spent], dioxide, &acid),
                ]
            }
            // Assez d'ions de chaque côté : dans une vraie batterie, ils traversent.
            Self::Lithium | Self::Oven(_) => {
                let ion = Compound::lithium_ion();
                let (full, empty) = (Compound::lithiated_graphite(), Compound::graphite());
                let (high, low) = (
                    Compound::iron_phosphate(),
                    Compound::lithium_iron_phosphate(),
                );
                let ions = [(ion, 2.0 * METAL)];
                [
                    plate(ion, [empty, full], full, &ions),
                    plate(ion, [high, low], high, &ions),
                ]
            }
        }
    }

    fn cell(self) -> Cell {
        let [negative, positive] = self.sides().map(|side| {
            Half::new(side.couple, VOLUME, &side.amounts).expect("tous les composés présents")
        });
        Cell::new(positive, negative, INTERNAL, ROOM).expect("deux demi-piles complètes")
    }
}

/// Tension (V) d'une batterie de voiture : six éléments au plomb, à leur potentiel normal.
pub fn car_battery() -> f64 {
    let [negative, positive] = Model::Lead.sides().map(|side| side.couple);
    let cell = Redox::new(&positive, &negative).expect("deux couples du plomb");
    6.0 * cell.voltage(ROOM)
}

fn metal_name(metal: Compound) -> &'static str {
    match metal.name() {
        "Zn" => "ZINC",
        "Fe" => "FER",
        "Cu" => "CUIVRE",
        "Pb" => "PLOMB",
        "PbO2" => "DIOXYDE DE PLOMB",
        "LiC6" => "GRAPHITE PLEIN DE LITHIUM",
        "FePO4" => "PHOSPHATE DE FER",
        _ => "ARGENT",
    }
}

fn metal_color(metal: Compound) -> [f32; 3] {
    match metal.name() {
        "Zn" => [0.60, 0.64, 0.70],
        "Fe" => [0.33, 0.33, 0.36],
        "Cu" => [0.72, 0.40, 0.24],
        "Pb" => [0.38, 0.40, 0.44],
        "PbO2" => [0.28, 0.14, 0.10],
        "LiC6" => [0.55, 0.42, 0.12],
        "FePO4" => [0.45, 0.45, 0.42],
        _ => [0.86, 0.87, 0.88],
    }
}

/// Couleur de l'ion en solution : bleu pour le cuivre, vert pâle pour le fer.
fn ion_color(ion: Compound) -> [f32; 3] {
    match ion.name() {
        "Cu2+" => [0.05, 0.30, 0.85],
        "Fe2+" => [0.45, 0.75, 0.45],
        _ => [0.78, 0.86, 0.90],
    }
}

pub struct Pile {
    model: Model,
    cell: Cell,
    /// 0 : circuit ouvert ; 1 : lampe ; au-delà : crans du générateur.
    link: i32,
    /// Avance des électrons sur le fil, en parts du fil.
    drift: f64,
    /// Échauffement, en K.
    warmth: f64,
    /// Charge débitée depuis le début, en capacités, et part de capacité perdue.
    cycles: f64,
    worn: f64,
    /// Temps (s), travail et perte (J) d'avant la dernière usure.
    before: [f64; 3],
    /// L'élément du four.
    hot: Option<HotCell>,
}

impl Pile {
    pub fn new() -> Self {
        let model = Model::ZincCopper;
        let mut pile = Self {
            model,
            cell: model.cell(),
            link: 1,
            drift: 0.0,
            warmth: 0.0,
            cycles: 0.0,
            worn: 0.0,
            before: [0.0; 3],
            hot: None,
        };
        pile.connect();
        pile
    }

    fn circuit(&self) -> Circuit {
        match self.link {
            0 => Circuit::Open,
            1 => Circuit::Load(LAMP),
            k => Circuit::Source(NOTCH * f64::from(k - 1)),
        }
    }

    fn connect(&mut self) {
        let circuit = self.circuit();
        (self.cell.connect(circuit)).expect("résistance positive ou tension finie");
    }

    /// Change de pile, remise à neuf, et ce qui relie ses bornes.
    pub fn adjust(&mut self, next: i32, link: i32) {
        if next != 0 {
            let count = Model::ALL.len() as i32;
            let rank = Model::ALL.iter().position(|&m| m == self.model);
            let rank = (rank.unwrap_or(0) as i32 + next).rem_euclid(count);
            self.model = Model::ALL[rank as usize];
            self.cell = self.model.cell();
            (self.warmth, self.cycles, self.worn) = (0.0, 0.0, 0.0);
            self.before = [0.0; 3];
            let baked = |model: Model| matches!(model, Model::Oven(_));
            // Le même réglage ne veut plus dire la même chose.
            if baked(self.model) != self.hot.is_some() {
                self.link = if baked(self.model) { 5 } else { 1 };
            }
            self.hot = match self.model {
                Model::Oven(cathode) => HotCell::new(cathode, ROOM).ok(),
                _ => None,
            };
        }
        self.link = (self.link + link).clamp(0, NOTCHES + 1);
        self.connect();
    }

    /// Température du four, en °C.
    fn oven(&self) -> f64 {
        OVEN[0] + OVEN[1] * f64::from(self.link)
    }

    pub fn step(&mut self, time: f64) {
        let oven = 273.15 + self.oven();
        if let Some(hot) = &mut self.hot {
            (hot.advance(oven, 0.0, BAKING * time)).expect("four et durée strictement positifs");
            return;
        }
        let passed = SPEED * time;
        let (charge, heat) = (self.cell.charge(), self.cell.heat());
        (self.cell.advance(passed)).expect("durée strictement positive");
        // La chaleur du pas est répandue sur sa durée.
        let power = (self.cell.heat() - heat) / passed;
        let settled = power / COOLED;
        self.warmth = settled + (self.warmth - settled) * (-passed * COOLED / STORED).exp();
        self.cycles += (self.cell.charge() - charge).max(0.0) / (FARADAY * METAL);
        self.wear();
        let pace = (3.0 * self.cell.current()).clamp(-0.5, 0.5);
        self.drift = (self.drift + pace * time).rem_euclid(1.0);
    }

    /// Retire à la batterie au lithium ce que l'usure lui a pris.
    fn wear(&mut self) {
        if self.model != Model::Lithium {
            return;
        }
        let lost = phosphate_fade(self.cycles, ROOM + self.warmth);
        let more = (lost - self.worn) / (1.0 - self.worn);
        if more > WEAR
            && let Ok(cell) = self.cell.worn(more)
        {
            let old = [self.cell.time(), self.cell.work(), self.cell.lost()];
            self.before = std::array::from_fn(|k| self.before[k] + old[k]);
            (self.cell, self.worn) = (cell, lost);
        }
    }

    /// Bacs, un par borne.
    pub fn walls() -> [(DVec3, DVec3); 2] {
        [-APART, APART].map(|x| (DVec3::new(x, DEPTH, JAR.z), JAR))
    }

    /// Concentration de l'ion (mol/L) et moles de métal d'un côté.
    fn contents(&self, side: usize) -> [f64; 2] {
        let pole = [Pole::Negative, Pole::Positive][side];
        let Side { ion, solid, .. } = self.model.sides()[side];
        [
            self.cell.amount(pole, ion) / (1e3 * VOLUME),
            self.cell.amount(pole, solid),
        ]
    }

    fn oven_lines(&self, hot: &HotCell) -> Vec<String> {
        let celsius = |t: f64| t - 273.15;
        let state = if hot.vented() && hot.power() > FLAMING {
            "ELLE S EMBALLE: SES REACTIONS LA CHAUFFENT PLUS QUE LE FOUR"
        } else if hot.vented() {
            "LA SOUPAPE S EST OUVERTE: BATTERIE DETRUITE"
        } else if celsius(hot.temperature()) > self.oven() + 2.0 {
            "ELLE COMMENCE A SE DECOMPOSER"
        } else {
            "ELLE TIENT"
        };
        vec![
            format!("{}   (FLECHES GAUCHE ET DROITE)", self.model.name()),
            format!("FOUR A {:.0} C (FLECHES HAUT ET BAS)", self.oven()),
            format!(
                "BATTERIE A {:.0} C, AU PLUS {:.0} C",
                celsius(hot.temperature()),
                celsius(hot.hottest())
            ),
            state.into(),
            format!(
                "CHALEUR DE SES REACTIONS: {:.1} KJ   PUISSANCE: {:.1} W",
                1e-3 * hot.released(),
                hot.power()
            ),
            "ELEMENT CYLINDRIQUE DE 40 G, CHARGE A FOND".into(),
            format!(
                "TEMPS CALCULE: {:.0} MIN (UNE MINUTE PAR SECONDE)",
                hot.time() / 60.0
            ),
        ]
    }

    pub fn lines(&self) -> Vec<String> {
        if let Some(hot) = &self.hot {
            return self.oven_lines(hot);
        }
        let current = self.cell.current();
        let link = match self.circuit() {
            Circuit::Open => "RIEN, CIRCUIT OUVERT".into(),
            Circuit::Load(r) => format!("LAMPE DE {r:.0} OHM"),
            Circuit::Source(u) => format!("GENERATEUR DE {u:.1} V"),
        };
        let state = if current.abs() < 1e-4 {
            "AUCUN COURANT"
        } else if current > 0.0 {
            "LA PILE DEBITE"
        } else {
            "LA PILE SE RECHARGE"
        };
        let [negative, positive] = self.model.sides().map(|side| side.couple);
        let equation = match Redox::new(&positive, &negative) {
            Ok(reaction) if current >= 0.0 => reaction.equation(),
            Ok(_) => Redox::new(&negative, &positive)
                .map(|r| r.equation())
                .unwrap_or_default(),
            Err(_) => "LES DEUX SOLUTIONS TENDENT VERS LA MEME CONCENTRATION".into(),
        };
        let mut lines = vec![
            format!("{}   (FLECHES GAUCHE ET DROITE)", self.model.name()),
            format!("BORNES RELIEES PAR: {link} (FLECHES HAUT ET BAS)"),
            format!(
                "TENSION A VIDE: {:.3} V   COURANT: {current:.3} A   {state}",
                self.cell.voltage(),
            ),
            format!("REACTION: {}", equation.to_uppercase()),
        ];
        for (side, pole) in ["BORNE -", "BORNE +"].into_iter().enumerate() {
            let Side { ion, solid, .. } = self.model.sides()[side];
            let [strength, moles] = self.contents(side);
            let electrode = if moles == 0.0 && self.model.battery() {
                "DECHARGE".into()
            } else if moles == 0.0 {
                "ENTIEREMENT DISSOUS".into()
            } else {
                format!("{:.2} G", 1e3 * moles * solid.molar_mass())
            };
            lines.push(format!(
                "{pole}: {} {electrode}, {} {strength:.3} MOL/L",
                metal_name(solid),
                ion.name().to_uppercase()
            ));
        }
        lines.push(format!(
            "ENERGIE DONNEE: {:.0} J   PERDUE DANS LA PILE: {:.0} J",
            self.before[1] + self.cell.work(),
            (self.before[2] + self.cell.lost()).max(0.0)
        ));
        lines.push(match self.model {
            Model::Lithium => format!(
                "CHAUFFE DE {:.2} C   DEBITE {:.1} FOIS SA CHARGE, CAPACITE PERDUE: {:.2} %",
                self.warmth,
                self.cycles,
                100.0 * self.worn
            ),
            _ => format!("CHAUFFE DE {:.2} C", self.warmth),
        });
        lines.push(format!(
            "TEMPS CALCULE: {:.1} H (UNE HEURE PAR SECONDE)",
            (self.before[0] + self.cell.time()) / 3600.0
        ));
        lines
    }

    /// Point du fil à la part `way` du chemin, de la borne négative à la positive.
    fn on_wire(way: f64) -> DVec3 {
        let low = 2.0 * JAR.z + 0.12;
        let [rise, across] = [WIRE - low, 2.0 * APART];
        let at = way * (2.0 * rise + across);
        let (x, z) = if at < rise {
            (-APART, low + at)
        } else if at < rise + across {
            (at - rise - APART, WIRE)
        } else {
            (APART, WIRE - (at - rise - across))
        };
        DVec3::new(x, DEPTH, z)
    }

    pub fn drawn(&self) -> Vec<Drawn> {
        let body = |position, mesh, scale, color, opacity| Drawn {
            position,
            orientation: DQuat::IDENTITY,
            visual: Visual {
                mesh,
                scale,
                color,
                opacity,
                material: None,
            },
        };
        let mut drawn = Vec::new();
        if let Some(hot) = &self.hot {
            // Grossie dix fois.
            let center = DVec3::new(0.0, DEPTH, 0.5);
            let glow = ((hot.temperature() - 700.0) / 500.0).clamp(0.0, 1.0) as f32;
            let color = [0.20 + 0.8 * glow, 0.35 - 0.1 * glow, 0.60 - 0.5 * glow];
            let battery = DVec3::new(0.09, 0.09, 0.325);
            drawn.push(body(center, Mesh::Cylinder, battery, color, 1.0));
            let above = |high: f64| center + DVec3::Z * (0.325 + high);
            if hot.vented() {
                let flaming = hot.power() > FLAMING;
                let smoke = DVec3::splat(0.18);
                drawn.push(body(above(0.45), Mesh::Puff, smoke, [0.80; 3], 0.3));
                if flaming {
                    let flame = DVec3::new(0.08, 0.08, 0.22);
                    drawn.push(body(above(0.2), Mesh::Puff, flame, [1.0, 0.55, 0.12], 0.8));
                }
            }
            let oven = DVec3::new(0.35, 0.35, 0.60);
            drawn.push(body(
                center.with_z(0.6),
                Mesh::Cube,
                oven,
                [1.0, 0.75, 0.55],
                0.10,
            ));
            return drawn;
        }
        let level = 0.8 * JAR.z;
        for (side, (center, half)) in Self::walls().into_iter().enumerate() {
            let Side { ion, solid, .. } = self.model.sides()[side];
            let [strength, moles] = self.contents(side);
            let share = strength.clamp(0.0, 1.0).sqrt() as f32;
            let water = [0.80, 0.88, 0.92];
            let tint = ion_color(ion);
            let color = std::array::from_fn(|k| water[k] + share * (tint[k] - water[k]));
            // L'épaisseur d'un métal suit sa masse ; la plaque d'une batterie reste.
            let battery = self.model.battery();
            let thick = if battery { 0.03 } else { 0.03 * moles / METAL };
            if thick > 1e-5 {
                let plate = DVec3::new(thick, 0.09, 0.27);
                let place = center + DVec3::Z * 0.09;
                drawn.push(body(place, Mesh::Cube, plate, metal_color(solid), 1.0));
            }
            drawn.push(body(
                DVec3::new(center.x, center.y, level + 0.005),
                Mesh::Cube,
                DVec3::new(half.x - 0.01, half.y - 0.01, level),
                color,
                0.45,
            ));
            drawn.push(body(center, Mesh::Cube, half, [0.85, 0.92, 0.95], 0.12));
        }
        // Pont salin.
        let bridge = 2.0 * JAR.z + 0.06;
        let salt = [0.93, 0.90, 0.80];
        let reach = APART - JAR.x + 0.06;
        let behind = DEPTH + 0.13;
        let radius = 0.022;
        drawn.push(body(
            DVec3::new(0.0, behind, bridge),
            Mesh::Cube,
            DVec3::new(reach + radius, radius, radius),
            salt,
            1.0,
        ));
        for x in [-reach, reach] {
            drawn.push(body(
                DVec3::new(x, behind, bridge - 0.12),
                Mesh::Cube,
                DVec3::new(radius, radius, 0.12),
                salt,
                1.0,
            ));
        }
        let wire = 0.007;
        let low = 2.0 * JAR.z + 0.10;
        for x in [-APART, APART] {
            drawn.push(body(
                DVec3::new(x, DEPTH, 0.5 * (low + WIRE)),
                Mesh::Cube,
                DVec3::new(wire, wire, 0.5 * (WIRE - low)),
                GREY,
                1.0,
            ));
        }
        drawn.push(body(
            DVec3::new(0.0, DEPTH, WIRE),
            Mesh::Cube,
            DVec3::new(APART, wire, wire),
            GREY,
            1.0,
        ));
        if self.link != 0 {
            drawn.extend((0..DOTS).map(|k| {
                let way = (k as f64 / DOTS as f64 + self.drift).fract();
                let color = [0.95, 0.85, 0.15];
                let size = DVec3::splat(0.016);
                body(Self::on_wire(way), Mesh::Sphere, size, color, 1.0)
            }));
        }
        let device = DVec3::new(0.0, DEPTH, WIRE);
        match self.circuit() {
            Circuit::Open => {
                let gap = DVec3::new(0.10, 0.03, 0.03);
                drawn.push(body(device, Mesh::Cube, gap, [0.15; 3], 1.0));
            }
            Circuit::Load(r) => {
                let power = r * self.cell.current().powi(2);
                let glow = (power / BRIGHT).clamp(0.0, 1.0).sqrt() as f32;
                let color = [0.25 + 0.75 * glow, 0.25 + 0.67 * glow, 0.22 + 0.2 * glow];
                drawn.push(body(device, Mesh::Sphere, DVec3::splat(0.09), color, 1.0));
                if glow > 0.05 {
                    let halo = DVec3::splat(0.09 + 0.12 * f64::from(glow));
                    drawn.push(body(device, Mesh::Sphere, halo, [1.0, 0.9, 0.5], 0.2));
                }
            }
            Circuit::Source(_) => {
                let case = DVec3::new(0.14, 0.09, 0.08);
                drawn.push(body(device, Mesh::Cube, case, [0.75, 0.15, 0.12], 1.0));
            }
        }
        drawn
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_cell_runs_with_every_link() {
        let mut pile = Pile::new();
        for _ in Model::ALL {
            for link in 0..=NOTCHES + 1 {
                pile.adjust(1, 0);
                pile.adjust(-1, link - pile.link);
                for _ in 0..200 {
                    pile.step(0.25);
                }
                assert!(pile.lines().len() >= 7);
                assert!(
                    (pile.drawn().iter())
                        .all(|d| { d.position.is_finite() && d.visual.scale.min_element() > 0.0 })
                );
                assert!(pile.cell.lost() > -1e-6, "{link}");
            }
            pile.adjust(1, 0);
        }
    }

    #[test]
    fn the_lamp_goes_out_and_a_generator_recharges_the_cell() {
        let mut pile = Pile::new();
        assert!(pile.lines()[2].contains("LA PILE DEBITE"));
        for _ in 0..60 {
            pile.step(1.0);
        }
        assert!(
            pile.lines()[2].contains("AUCUN COURANT"),
            "{:?}",
            pile.lines()
        );
        assert!(pile.contents(1)[0] < 1e-3);
        pile.adjust(0, 7);
        assert!(pile.lines()[1].contains("GENERATEUR DE 1.4 V"));
        assert!(
            pile.lines()[2].contains("SE RECHARGE"),
            "{:?}",
            pile.lines()
        );
        for _ in 0..60 {
            pile.step(1.0);
        }
        assert!(pile.contents(1)[0] > 0.5);
    }

    #[test]
    fn batteries_run_down_and_recharge() {
        for (model, volts) in [(Model::Lead, 2.0..2.3), (Model::Lithium, 3.2..3.4)] {
            let mut pile = Pile::new();
            while pile.model != model {
                pile.adjust(1, 0);
            }
            println!("{:?}", pile.lines());
            assert!(volts.contains(&pile.cell.voltage()));
            for _ in 0..200 {
                pile.step(1.0);
            }
            assert!(pile.contents(0)[1] < 1e-6, "{:?}", pile.lines());
            pile.adjust(0, NOTCHES);
            for _ in 0..200 {
                pile.step(1.0);
            }
            assert!(pile.contents(0)[1] > 0.99 * METAL, "{:?}", pile.lines());
            println!("{:?}", pile.lines());
            assert_eq!(pile.worn > 0.0, model == Model::Lithium);
            assert!(pile.warmth.abs() < 5.0 && pile.before[0] + pile.cell.time() > 1e6);
        }
    }

    /// Au four à 160 °C, la batterie au cobalt s'emballe ; celle au phosphate tient.
    #[test]
    fn a_cobalt_battery_runs_away_first() {
        let mut pile = Pile::new();
        let mut hottest = Vec::new();
        for model in [Cathode::IronPhosphate, Cathode::CobaltOxide].map(Model::Oven) {
            while pile.model != model {
                pile.adjust(1, 0);
            }
            pile.adjust(0, 6 - pile.link);
            let mut wild = false;
            for _ in 0..900 {
                pile.step(0.1);
                wild |= pile.lines()[3].contains("S EMBALLE");
            }
            println!("{:?}", pile.lines());
            hottest.push((pile.hot.as_ref().unwrap().hottest() - 273.15, wild));
        }
        assert!(hottest[0].0 < 175.0 && !hottest[0].1);
        assert!(hottest[1].0 > 250.0 && hottest[1].1);
        pile.adjust(1, 0);
        assert!(pile.hot.is_none() && pile.link == 1);
    }
}
