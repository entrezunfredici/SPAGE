//! La scène `melange` : un litre d'eau où l'on verse, cran par cran, de quoi neutraliser,
//! précipiter, colorer ou dégager un gaz ; et des métaux qui brûlent, en ruban ou en poudre.
//! Quantités, pH, chaleur et durées viennent de `physics-chemistry` ; la craie et le zinc se
//! dissolvent peu à peu, le reste est immédiat ; bulles, flamme et étincelles sont un dessin.

use engine_core::{DQuat, DVec3};
use physics_chemistry::{Change, Compound, Couple, Dissolving, MetalFire, Phase, Redox, Solution};

use super::{Drawn, Mesh, Visual};

/// Eau (m³) et sa température (K).
const VOLUME: f64 = 1e-3;
const ROOM: f64 = 298.15;
/// Chaleur massique de l'eau, en J/(kg·K).
const CAPACITY: f64 = 4186.0;
const NOTCHES: i32 = 20;
/// Secondes calculées par seconde de jeu, pour les solides en poudre.
const SPEED: f64 = 10.0;
/// Bac : centre et demi-côtés ; hauteur de l'eau (m).
const JAR: DVec3 = DVec3::new(0.0, -2.0, 0.35);
const HALF: DVec3 = DVec3::new(0.32, 0.32, 0.35);
const LEVEL: f64 = 0.55;
const BUBBLES: usize = 24;
/// Cran où commence la taille des grains : 100 µm.
const GRAIN: i32 = 7;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Recipe {
    Neutral,
    Buffer,
    Chalk,
    Silver,
    Rust,
    Zinc,
    Copper,
    Ammonia,
    Gold,
    Barium,
    Alumina,
    Nail,
    Violet,
    Bleach,
    Fizz,
    Cold,
    Hot,
    Lime,
    Burning,
    Dust(MetalFire),
}

impl Recipe {
    const ALL: [Self; 24] = [
        Self::Neutral,
        Self::Buffer,
        Self::Chalk,
        Self::Silver,
        Self::Rust,
        Self::Zinc,
        Self::Copper,
        Self::Ammonia,
        Self::Gold,
        Self::Barium,
        Self::Alumina,
        Self::Nail,
        Self::Violet,
        Self::Bleach,
        Self::Fizz,
        Self::Cold,
        Self::Hot,
        Self::Lime,
        Self::Burning,
        Self::Dust(MetalFire::Iron),
        Self::Dust(MetalFire::Aluminium),
        Self::Dust(MetalFire::Magnesium),
        Self::Dust(MetalFire::Zinc),
        Self::Dust(MetalFire::Copper),
    ];

    fn name(self) -> &'static str {
        match self {
            Self::Neutral => "ACIDE CHLORHYDRIQUE DANS LA SOUDE",
            Self::Buffer => "SOUDE DANS LE VINAIGRE",
            Self::Chalk => "VINAIGRE SUR LA CRAIE",
            Self::Silver => "EAU SALEE DANS UN SEL D ARGENT",
            Self::Rust => "SOUDE DANS UN SEL DE FER",
            Self::Zinc => "ACIDE CHLORHYDRIQUE SUR LE ZINC",
            Self::Copper => "SOUDE DANS LE SULFATE DE CUIVRE",
            Self::Ammonia => "AMMONIAQUE DANS LE SULFATE DE CUIVRE",
            Self::Gold => "IODURE DE POTASSIUM DANS UN SEL DE PLOMB",
            Self::Barium => "SULFATE DANS UN SEL DE BARYUM",
            Self::Alumina => "SOUDE DANS UN SEL D ALUMINIUM",
            Self::Nail => "FER DANS LE SULFATE DE CUIVRE",
            Self::Violet => "PERMANGANATE DANS UN SEL DE FER ACIDE",
            Self::Bleach => "ACIDE DANS L EAU DE JAVEL: GAZ TOXIQUE, NE JAMAIS LE FAIRE",
            Self::Fizz => "VINAIGRE SUR LE BICARBONATE",
            Self::Cold => "NITRATE D AMMONIUM DANS L EAU: ELLE REFROIDIT",
            Self::Hot => "SOUDE EN PASTILLES DANS L EAU: ELLE CHAUFFE",
            Self::Lime => "CHAUX VIVE DANS L EAU",
            Self::Burning => "MAGNESIUM QUI BRULE DANS L AIR",
            Self::Dust(MetalFire::Iron) => "POUDRE DE FER DANS UNE FLAMME",
            Self::Dust(MetalFire::Aluminium) => "POUDRE D ALUMINIUM DANS UNE FLAMME",
            Self::Dust(MetalFire::Magnesium) => "POUDRE DE MAGNESIUM DANS UNE FLAMME",
            Self::Dust(MetalFire::Zinc) => "POUDRE DE ZINC DANS UNE FLAMME",
            Self::Dust(_) => "POUDRE DE CUIVRE DANS UNE FLAMME",
        }
    }

    /// Ce qu'il y a au départ, puis ce qu'ajoute un cran, en mol. Les ions qui ne font rien
    /// (nitrate, sodium du sel) ne sont pas comptés.
    fn amounts(self) -> [Vec<(Compound, f64)>; 2] {
        let soda = |n| vec![(Compound::sodium_ion(), n), (Compound::hydroxide(), n)];
        let acid = |n| vec![(Compound::proton(), n), (Compound::chloride(), n)];
        let vinegar = |n| vec![(Compound::acetic_acid(), n)];
        match self {
            Self::Neutral => [soda(0.1), acid(0.01)],
            Self::Buffer => [vinegar(0.1), soda(0.01)],
            Self::Chalk => [vec![(Compound::calcite(), 0.1)], vinegar(0.02)],
            Self::Silver => [
                vec![(Compound::silver_ion(), 0.02)],
                vec![(Compound::chloride(), 0.002)],
            ],
            Self::Rust => [vec![(Compound::ferric_ion(), 0.02)], soda(0.005)],
            Self::Zinc => [vec![(Compound::zinc(), 0.1)], acid(0.02)],
            Self::Copper => [vec![(Compound::blue_vitriol(), 0.05)], soda(0.01)],
            Self::Ammonia => [
                vec![(Compound::blue_vitriol(), 0.05)],
                vec![(Compound::ammonia(), 0.1)],
            ],
            Self::Gold => [
                vec![(Compound::lead_ion(), 0.02), (Compound::nitrate(), 0.04)],
                vec![(Compound::potassium_iodide(), 0.004)],
            ],
            Self::Barium => [
                vec![(Compound::barium_ion(), 0.02), (Compound::chloride(), 0.04)],
                vec![(Compound::sodium_sulfate(), 0.002)],
            ],
            Self::Alumina => [
                vec![
                    (Compound::aluminium_ion(), 0.02),
                    (Compound::chloride(), 0.06),
                ],
                soda(0.01),
            ],
            Self::Nail => [
                vec![(Compound::blue_vitriol(), 0.05)],
                vec![(Compound::iron(), 0.005)],
            ],
            Self::Violet => [
                vec![
                    (Compound::green_vitriol(), 0.05),
                    (Compound::proton(), 0.2),
                    (Compound::sulfate(), 0.1),
                ],
                vec![(Compound::potassium_permanganate(), 0.001)],
            ],
            Self::Bleach => [
                vec![
                    (Compound::sodium_ion(), 0.4),
                    (Compound::hypochlorite(), 0.2),
                    (Compound::chloride(), 0.2),
                ],
                acid(0.04),
            ],
            Self::Fizz => [vec![(Compound::sodium_bicarbonate(), 0.1)], vinegar(0.01)],
            Self::Cold => [Vec::new(), vec![(Compound::ammonium_nitrate(), 0.1)]],
            Self::Hot => [Vec::new(), vec![(Compound::sodium_hydroxide(), 0.1)]],
            Self::Lime => [Vec::new(), vec![(Compound::quicklime(), 0.1)]],
            Self::Burning => [Vec::new(), vec![(Compound::magnesium(), 0.04)]],
            // Un gramme, quelle que soit la taille des grains.
            Self::Dust(metal) => {
                let metal = metal.metal();
                [Vec::new(), vec![(metal, 1e-3 / metal.molar_mass())]]
            }
        }
    }

    /// Vrai s'il n'y a pas d'eau.
    fn dry(self) -> bool {
        matches!(self, Self::Burning | Self::Dust(_))
    }

    /// Cran de départ.
    fn start(self) -> i32 {
        if matches!(self, Self::Dust(_)) {
            GRAIN
        } else {
            0
        }
    }

    /// Solide en poudre : rayon des grains (m) et masse volumique (kg/m³).
    fn powder(self) -> Option<[f64; 2]> {
        match self {
            Self::Chalk => Some([5e-5, 2710.0]),
            Self::Zinc => Some([1e-4, 7140.0]),
            _ => None,
        }
    }

    /// La réaction principale.
    fn change(self) -> Change {
        let one = |from: [Compound; 2], to: &[(Compound, f64)]| {
            Change::new(&from.map(|c| (c, 1.0)), to).expect("réaction équilibrée")
        };
        let several = |from: &[(Compound, f64)], to: &[(Compound, f64)]| {
            Change::new(from, to).expect("réaction équilibrée")
        };
        let (water, acetate) = (Compound::water(), Compound::acetate());
        match self {
            Self::Neutral => one([Compound::proton(), Compound::hydroxide()], &[(water, 1.0)]),
            Self::Buffer => one(
                [Compound::acetic_acid(), Compound::hydroxide()],
                &[(acetate, 1.0), (water, 1.0)],
            ),
            Self::Chalk => Change::new(
                &[(Compound::calcite(), 1.0), (Compound::acetic_acid(), 2.0)],
                &[
                    (Compound::calcium_ion(), 1.0),
                    (acetate, 2.0),
                    (Compound::carbon_dioxide(), 1.0),
                    (water, 1.0),
                ],
            )
            .expect("réaction équilibrée"),
            Self::Silver => one(
                [Compound::silver_ion(), Compound::chloride()],
                &[(Compound::silver_chloride(), 1.0)],
            ),
            Self::Rust => Change::new(
                &[(Compound::ferric_ion(), 1.0), (Compound::hydroxide(), 3.0)],
                &[(Compound::ferric_hydroxide(), 1.0)],
            )
            .expect("réaction équilibrée"),
            Self::Zinc => {
                let gains = Couple::new(Compound::proton(), Compound::hydrogen());
                let loses = Couple::new(Compound::zinc_ion(), Compound::zinc());
                (gains.and_then(|gains| Redox::new(&gains, &loses?)))
                    .expect("deux couples")
                    .change()
            }
            Self::Copper => several(
                &[(Compound::copper_ion(), 1.0), (Compound::hydroxide(), 2.0)],
                &[(Compound::copper_hydroxide(), 1.0)],
            ),
            Self::Ammonia => several(
                &[(Compound::copper_ion(), 1.0), (Compound::ammonia(), 4.0)],
                &[(Compound::copper_ammine(), 1.0)],
            ),
            Self::Gold => several(
                &[(Compound::lead_ion(), 1.0), (Compound::iodide(), 2.0)],
                &[(Compound::lead_iodide(), 1.0)],
            ),
            Self::Barium => one(
                [Compound::barium_ion(), Compound::sulfate()],
                &[(Compound::barium_sulfate(), 1.0)],
            ),
            Self::Alumina => several(
                &[
                    (Compound::aluminium_ion(), 1.0),
                    (Compound::hydroxide(), 3.0),
                ],
                &[(Compound::aluminium_hydroxide(), 1.0)],
            ),
            Self::Nail => one(
                [Compound::iron(), Compound::copper_ion()],
                &[(Compound::copper(), 1.0), (Compound::ferrous_ion(), 1.0)],
            ),
            Self::Violet => several(
                &[
                    (Compound::permanganate(), 1.0),
                    (Compound::ferrous_ion(), 5.0),
                    (Compound::proton(), 8.0),
                ],
                &[
                    (Compound::manganous_ion(), 1.0),
                    (Compound::ferric_ion(), 5.0),
                    (water, 4.0),
                ],
            ),
            Self::Bleach => several(
                &[
                    (Compound::hypochlorite(), 1.0),
                    (Compound::chloride(), 1.0),
                    (Compound::proton(), 2.0),
                ],
                &[(Compound::chlorine(), 1.0), (water, 1.0)],
            ),
            Self::Fizz => one(
                [Compound::sodium_bicarbonate(), Compound::acetic_acid()],
                &[
                    (Compound::sodium_ion(), 1.0),
                    (acetate, 1.0),
                    (Compound::carbon_dioxide(), 1.0),
                    (water, 1.0),
                ],
            ),
            Self::Cold => several(
                &[(Compound::ammonium_nitrate(), 1.0)],
                &[(Compound::ammonium(), 1.0), (Compound::nitrate(), 1.0)],
            ),
            Self::Hot => several(
                &[(Compound::sodium_hydroxide(), 1.0)],
                &[(Compound::sodium_ion(), 1.0), (Compound::hydroxide(), 1.0)],
            ),
            Self::Lime => one(
                [Compound::quicklime(), water],
                &[(Compound::calcium_hydroxide(), 1.0)],
            ),
            Self::Burning => Change::burning(Compound::magnesium()).expect("son oxyde est connu"),
            Self::Dust(metal) => Change::burning(metal.metal()).expect("son oxyde est connu"),
        }
    }
}

pub struct Beaker {
    recipe: Recipe,
    poured: i32,
    /// Absente quand rien n'est dans l'eau.
    solution: Option<Solution>,
    /// La poudre et son bain, qui remplacent alors `solution`.
    grains: Option<Dissolving>,
    age: f64,
    fault: Option<String>,
}

impl Beaker {
    pub fn new() -> Self {
        let mut beaker = Self {
            recipe: Recipe::Neutral,
            poured: 0,
            solution: None,
            grains: None,
            age: 0.0,
            fault: None,
        };
        beaker.mix();
        beaker
    }

    fn mix(&mut self) {
        self.fault = None;
        (self.solution, self.grains) = (None, None);
        if self.recipe.dry() {
            return;
        }
        let [first, notch] = self.recipe.amounts();
        let mixed = Solution::new(VOLUME, ROOM).and_then(|solution| {
            let mut solution = solution;
            if self.recipe == Recipe::Zinc {
                solution = solution.with_change(self.recipe.change());
            }
            let powder = self.recipe.powder();
            // Le zinc en poudre a sa propre vitesse.
            if powder.is_none() {
                solution = solution.exchanging_electrons();
            }
            if powder.is_none() {
                solution.pour(&first)?;
            }
            let added: Vec<_> = (notch.iter())
                .map(|(c, n)| (*c, n * f64::from(self.poured)))
                .collect();
            solution.pour(&added)?;
            let Some([radius, density]) = powder else {
                return Ok((Some(solution), None));
            };
            let (solid, moles) = first[0];
            let grains = Dissolving::new(solution, solid, moles, radius, density)?;
            Ok((None, Some(grains)))
        });
        match mixed {
            Ok(mixed) => (self.solution, self.grains) = mixed,
            Err(error) => self.fault = Some(format!("MELANGE: {error:?}").to_uppercase()),
        }
    }

    /// Change de mélange, et ce qui est versé, en crans.
    pub fn adjust(&mut self, next: i32, more: i32) {
        if next != 0 {
            let count = Recipe::ALL.len() as i32;
            let rank = Recipe::ALL.iter().position(|&r| r == self.recipe);
            let rank = (rank.unwrap_or(0) as i32 + next).rem_euclid(count);
            self.recipe = Recipe::ALL[rank as usize];
            self.poured = self.recipe.start();
        }
        let before = self.poured;
        self.poured = before.saturating_add(more).clamp(0, NOTCHES);
        if next == 0
            && self.poured >= before
            && let Some(grains) = &mut self.grains
        {
            // Verser de l'acide n'efface pas ce qui a déjà réagi ; en ôter recommence.
            let [_, notch] = self.recipe.amounts();
            let added: Vec<_> = (notch.iter())
                .map(|(c, n)| (*c, n * f64::from(self.poured - before)))
                .collect();
            if let Err(error) = grains.pour(&added) {
                self.fault = Some(format!("MELANGE: {error:?}").to_uppercase());
            }
            return;
        }
        self.age = 0.0;
        self.mix();
    }

    fn bath(&self) -> Option<&Solution> {
        (self.solution.as_ref()).or_else(|| Some(self.grains.as_ref()?.solution()))
    }

    pub fn step(&mut self, time: f64) {
        self.age += time;
        if let Some(grains) = &mut self.grains
            && let Err(error) = grains.advance(SPEED * time)
        {
            self.fault = Some(format!("MELANGE: {error:?}").to_uppercase());
        }
    }

    pub fn walls() -> [(DVec3, DVec3); 1] {
        [(JAR, HALF)]
    }

    /// Solides et leur quantité (mol).
    fn solids(&self) -> Vec<(Compound, f64)> {
        if let Some(grains) = &self.grains {
            let [first, _] = self.recipe.amounts();
            return Vec::from_iter((grains.left() > 1e-9).then(|| (first[0].0, grains.left())));
        }
        (self.solution.iter())
            .flat_map(Solution::contents)
            .filter(|(c, n)| c.phase() == Phase::Solid && *n > 1e-6)
            .collect()
    }

    /// Diamètre des grains d'une poudre, en m.
    fn grain(&self) -> f64 {
        1e-5 * 10f64.powf(f64::from(self.poured) / f64::from(GRAIN))
    }

    fn dust_lines(&self, metal: MetalFire) -> Vec<String> {
        let size = self.grain();
        let burns = metal.grain_burns(size);
        let heat = self.recipe.change().heat() / metal.metal().molar_mass();
        vec![
            format!("{}   (FLECHES GAUCHE ET DROITE)", self.recipe.name()),
            format!("GRAINS DE {:.0} UM (FLECHES HAUT ET BAS)", 1e6 * size),
            format!(
                "REACTION: {}",
                self.recipe.change().equation().to_uppercase()
            ),
            if burns {
                format!(
                    "CHAQUE GRAIN BRULE EN {:.1} MS",
                    1e3 * metal.grain_time(size)
                )
            } else if metal == MetalFire::Copper {
                "CETTE POUDRE NE S ENFLAMME PAS, DISENT LES ESSAIS".into()
            } else {
                "GRAINS TROP GROS: ILS PERDENT PLUS DE CHALEUR QU ILS N EN DONNENT".into()
            },
            format!(
                "CHALEUR DE 1 G: {:.1} KJ",
                if burns { 1e-6 * heat } else { 0.0 }
            ),
            if metal.sustains() {
                "MEME EN BLOC, CE METAL BRULE".into()
            } else {
                "EN BLOC, CE METAL NE PREND PAS FEU".into()
            },
        ]
    }

    pub fn lines(&self) -> Vec<String> {
        if let Recipe::Dust(metal) = self.recipe {
            return self.dust_lines(metal);
        }
        let [_, notch] = self.recipe.amounts();
        let moles = notch[0].1 * f64::from(self.poured);
        let change = self.recipe.change();
        let mut lines = vec![
            format!("{}   (FLECHES GAUCHE ET DROITE)", self.recipe.name()),
            format!(
                "{}: {moles:.3} MOL (FLECHES HAUT ET BAS)",
                if self.recipe == Recipe::Burning {
                    "BRULE"
                } else {
                    "VERSE"
                }
            ),
            format!("REACTION: {}", change.equation().to_uppercase()),
        ];
        lines.extend(self.fault.clone());
        if let Some(solution) = self.bath() {
            lines.push(format!("PH: {:.2}", solution.ph()));
            lines.push(match self.solids()[..] {
                [] => "AUCUN SOLIDE".into(),
                ref solids => {
                    let named: Vec<String> = (solids.iter())
                        .map(|(c, n)| {
                            let grams = 1e3 * n * c.molar_mass();
                            format!("{} {grams:.2} G", c.name().to_uppercase())
                        })
                        .collect();
                    format!("SOLIDE: {}", named.join(", "))
                }
            });
            let gases: Vec<String> = (solution.contents())
                .filter(|(c, n)| c.phase() == Phase::Gas && *n > 1e-6)
                .map(|(c, _)| c.name().to_uppercase())
                .collect();
            lines.push(format!(
                "GAZ DEGAGE: {:.2} L {}",
                1e3 * solution.gas_volume(),
                gases.join(", ")
            ));
            let heat = solution.heat();
            lines.push(format!(
                "CHALEUR: {:.2} KJ, SOIT {:+.2} C POUR CETTE EAU",
                1e-3 * heat,
                heat / (1e3 * VOLUME * CAPACITY)
            ));
        } else if self.fault.is_none() {
            lines.push(format!(
                "CHALEUR DEGAGEE: {:.1} KJ",
                1e-3 * moles * change.heat()
            ));
            let made: Vec<String> = (change.terms().iter())
                .filter(|(c, n)| *n > 0.0 && c.phase() == Phase::Solid)
                .map(|(c, n)| {
                    let grams = 1e3 * n * moles * c.molar_mass();
                    format!("{} {grams:.2} G", c.name().to_uppercase())
                })
                .collect();
            lines.push(format!("IL RESTE: {}", made.join(", ")));
        }
        lines.push(match &self.grains {
            Some(grains) => format!(
                "POUDRE: {:.2} G PAR MINUTE   TEMPS CALCULE: {:.0} S (X{SPEED:.0})",
                60e3 * grains.rate() * self.recipe.amounts()[0][0].0.molar_mass(),
                grains.time()
            ),
            None if self.recipe == Recipe::Burning => "LA VITESSE N EST PAS CALCULEE ICI".into(),
            None => "ENTRE CORPS DISSOUS, LA REACTION EST IMMEDIATE".into(),
        });
        lines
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
        let inside = |low: f64, high: f64| {
            [
                JAR.with_z(0.5 * (low + high)),
                DVec3::new(HALF.x - 0.012, HALF.y - 0.012, 0.5 * (high - low)),
            ]
        };
        let mut drawn = Vec::new();
        let glass = body(JAR, Mesh::Cube, HALF, [0.85, 0.92, 0.95], 0.12);
        if let Recipe::Dust(metal) = self.recipe {
            drawn.extend(self.sparks(metal));
            drawn.push(glass);
            return drawn;
        }
        let Some(solution) = self.bath() else {
            // La flamme du magnésium est d'un blanc vif.
            if self.poured > 0 && self.fault.is_none() {
                let size = 0.05 + 0.006 * f64::from(self.poured);
                let waver = 1.0 + 0.1 * (23.0 * self.age).sin();
                let place = JAR.with_z(0.12 + size);
                for (wide, opacity) in [(1.0, 1.0), (1.8, 0.35)] {
                    let scale = DVec3::splat(size * wide * waver);
                    drawn.push(body(place, Mesh::Sphere, scale, [1.0, 1.0, 0.97], opacity));
                }
            }
            drawn.push(glass);
            return drawn;
        };
        let solids = self.solids();
        let mut floor = 0.012;
        for (compound, n) in solids {
            // Le dépôt est grossi pour se voir.
            let high = (floor + 0.004 + 1.2 * n).min(0.8 * LEVEL);
            if high <= floor {
                break;
            }
            let color = match compound.name() {
                "Fe(OH)3" => [0.55, 0.25, 0.08],
                "Zn" => [0.60, 0.64, 0.70],
                "Fe" => [0.33, 0.33, 0.36],
                "Cu" => [0.72, 0.40, 0.24],
                "Cu(OH)2" => [0.25, 0.60, 0.85],
                "PbI2" => [0.98, 0.82, 0.05],
                _ => [0.95, 0.95, 0.93],
            };
            let [center, half] = inside(floor, high);
            drawn.push(body(center, Mesh::Cube, half, color, 1.0));
            floor = high;
        }
        let [center, half] = inside(floor, LEVEL);
        drawn.push(body(center, Mesh::Cube, half, tint(solution), 0.5));
        let bubbling = (self.grains.as_ref()).is_none_or(|grains| grains.rate() > 1e-7);
        if bubbling && solution.gas_volume() > 1e-6 {
            drawn.extend((0..BUBBLES).map(|k| {
                let k = k as f64;
                let rise = (0.6 * self.age + 0.618 * k).fract();
                let (turn, away) = (2.399_963 * k, 0.27 * (0.754_878 * k).fract().sqrt());
                let at = DVec3::new(
                    JAR.x + away * turn.cos(),
                    JAR.y + away * turn.sin(),
                    floor + rise * (LEVEL - floor),
                );
                let size = DVec3::splat(0.008 + 0.006 * rise);
                body(at, Mesh::Sphere, size, [0.95, 0.97, 1.0], 0.7)
            }));
        }
        drawn.push(glass);
        drawn
    }
}

impl Beaker {
    /// Flamme, et grains qui y brillent le temps de brûler.
    fn sparks(&self, metal: MetalFire) -> Vec<Drawn> {
        let ball = |position, size: f64, color, opacity| Drawn {
            position,
            orientation: DQuat::IDENTITY,
            visual: Visual {
                mesh: Mesh::Sphere,
                scale: DVec3::splat(size),
                color,
                opacity,
                material: None,
            },
        };
        let flame = JAR.with_z(0.10);
        let mut drawn = vec![ball(flame, 0.05, [1.0, 0.55, 0.15], 0.8)];
        let size = self.grain();
        let burns = metal.grain_burns(size);
        let color = match metal {
            MetalFire::Iron => [1.0, 0.75, 0.25],
            MetalFire::Zinc => [0.75, 0.95, 0.90],
            _ => [1.0, 1.0, 0.97],
        };
        // Le vol dure une demi-seconde ; un grain éteint retombe gris.
        let shining = metal.grain_time(size) / 0.5;
        drawn.extend((0..BUBBLES).map(|k| {
            let k = k as f64;
            let way = (0.8 * self.age + 0.618 * k).fract();
            let (turn, away) = (2.399_963 * k, 0.26 * way);
            let at = DVec3::new(
                JAR.x + away * turn.cos(),
                JAR.y + away * turn.sin(),
                0.12 + 1.6 * way * (1.0 - way) + 0.1 * (0.754_878 * k).fract(),
            );
            if burns && way < shining.max(0.15) {
                ball(at, 0.010, color, 1.0)
            } else {
                ball(at, 0.005, [0.30, 0.30, 0.32], 1.0)
            }
        }));
        drawn
    }
}

/// Couleur de l'eau : celle d'un ion coloré s'il y en a assez, sinon celle d'un indicateur.
fn tint(solution: &Solution) -> [f32; 3] {
    let seen = [
        (Compound::permanganate(), 1e-5, [0.45, 0.05, 0.50]),
        (Compound::copper_ammine(), 1e-3, [0.10, 0.10, 0.70]),
        (Compound::dissolved_iodine(), 1e-4, [0.55, 0.30, 0.05]),
        (Compound::copper_ion(), 2e-3, [0.20, 0.55, 0.90]),
        (Compound::ferric_ion(), 2e-3, [0.90, 0.70, 0.25]),
        (Compound::ferrous_ion(), 2e-3, [0.65, 0.85, 0.65]),
    ];
    (seen.into_iter())
        .find(|(ion, least, _)| solution.concentration(*ion) > *least)
        .map_or_else(|| dye(solution.ph()), |(_, _, color)| color)
}

/// Teinte d'un indicateur universel : rouge acide, vert neutre, violet basique.
fn dye(ph: f64) -> [f32; 3] {
    let colors: [[f32; 3]; 5] = [
        [0.90, 0.10, 0.12],
        [0.95, 0.60, 0.10],
        [0.25, 0.70, 0.30],
        [0.15, 0.35, 0.80],
        [0.45, 0.10, 0.60],
    ];
    let at = ((ph - 1.0) / 3.0).clamp(0.0, 3.999);
    let (k, part) = (at as usize, at.fract() as f32);
    std::array::from_fn(|c| colors[k][c] + part * (colors[k + 1][c] - colors[k][c]))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_mixture_settles_at_every_notch() {
        let mut beaker = Beaker::new();
        for recipe in Recipe::ALL {
            assert_eq!(beaker.recipe, recipe);
            beaker.adjust(0, -NOTCHES);
            for notch in 0..=NOTCHES {
                assert_eq!(beaker.fault, None, "{recipe:?}, {notch}");
                assert!(beaker.lines().len() >= 6);
                assert!(
                    (beaker.drawn().iter())
                        .all(|d| d.position.is_finite() && d.visual.scale.min_element() > 0.0)
                );
                beaker.adjust(0, 1);
            }
            beaker.adjust(1, 0);
        }
    }

    #[test]
    fn the_acid_turns_the_soda_neutral_then_acid() {
        let mut beaker = Beaker::new();
        let ph = |b: &Beaker| b.solution.as_ref().unwrap().ph();
        assert!(ph(&beaker) > 12.9);
        beaker.adjust(0, 10);
        assert!((ph(&beaker) - 7.0).abs() < 0.01, "{}", ph(&beaker));
        beaker.adjust(0, 10);
        assert!(ph(&beaker) < 1.1);
    }

    #[test]
    fn powders_dissolve_over_time_and_acid_can_be_added() {
        let mut beaker = Beaker::new();
        while beaker.recipe != Recipe::Zinc {
            beaker.adjust(1, 0);
        }
        beaker.adjust(0, 5);
        let left = |b: &Beaker| b.grains.as_ref().unwrap().left();
        for _ in 0..100 {
            beaker.step(0.1);
        }
        let first = left(&beaker);
        println!("après 100 s : {first:.4} mol, {:?}", beaker.lines());
        assert!(first < 0.099 && first > 0.05);
        beaker.adjust(0, 10);
        assert_eq!(left(&beaker), first);
        for _ in 0..3000 {
            beaker.step(0.1);
        }
        assert_eq!(left(&beaker), 0.0);
        assert!(beaker.solids().is_empty());
        beaker.adjust(0, -1);
        assert_eq!(left(&beaker), 0.1);
    }

    /// La réaction écrite est bien celle que trouve le solveur.
    #[test]
    fn new_mixtures_show_what_they_announce() {
        let mut beaker = Beaker::new();
        for (recipe, formed) in [
            (Recipe::Copper, "CU(OH)2"),
            (Recipe::Gold, "PBI2"),
            (Recipe::Barium, "BASO4"),
            (Recipe::Nail, "CU 2.5"),
            (Recipe::Bleach, "L CL2"),
            (Recipe::Fizz, "L CO2"),
            (Recipe::Cold, "SOIT -"),
            (Recipe::Hot, "SOIT +"),
            (Recipe::Lime, "CA(OH)2"),
        ] {
            while beaker.recipe != recipe {
                beaker.adjust(1, 0);
            }
            beaker.adjust(0, 8);
            println!("{:?}", beaker.lines());
            assert!(
                (beaker.lines().iter().skip(3)).any(|l| l.contains(formed)),
                "{recipe:?}"
            );
        }
        while beaker.recipe != Recipe::Dust(MetalFire::Iron) {
            beaker.adjust(1, 0);
        }
        assert!(beaker.lines()[3].contains("BRULE EN"));
        beaker.adjust(0, NOTCHES);
        assert!(beaker.lines()[3].contains("TROP GROS"));
    }
}
