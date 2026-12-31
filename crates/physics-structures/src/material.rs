//! Matériaux. Valeurs indicatives lues dans des sources, ou **estimées**.
//! Sources et réserves : `.agents/knowledge/physics/mechanics/structures.md`.
//! Table générée : modifier le générateur ou la table avec la fiche.

use std::sync::Mutex;

use engine_core::DVec3;

use crate::Strength;

/// Famille, qui décide des fixations possibles.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Family {
    /// Bois.
    Wood,
    /// Pierre, béton, brique.
    Stone,
    /// Alliage métallique.
    Alloy,
    /// Métal pur du tableau périodique.
    Metal,
    /// Verre : solide amorphe fragile.
    Glass,
    /// Minéral en monocristal, gemmes comprises.
    Mineral,
    /// Matière plastique.
    Plastic,
}

impl Family {
    /// Toutes les familles, dans l'ordre d'affichage.
    pub const ALL: [Self; 7] = [
        Self::Wood,
        Self::Stone,
        Self::Alloy,
        Self::Metal,
        Self::Glass,
        Self::Mineral,
        Self::Plastic,
    ];

    /// Nom affiché, sans accents.
    pub fn name(self) -> &'static str {
        match self {
            Self::Wood => "BOIS",
            Self::Stone => "PIERRES",
            Self::Alloy => "ALLIAGES",
            Self::Metal => "METAUX",
            Self::Glass => "VERRES",
            Self::Mineral => "MINERAUX",
            Self::Plastic => "PLASTIQUES",
        }
    }

    /// Vrai pour les métaux et les alliages.
    pub fn metallic(self) -> bool {
        matches!(self, Self::Alloy | Self::Metal)
    }
}

/// Matériau homogène.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Material {
    /// Nom affiché, sans accents.
    pub name: &'static str,
    /// Famille.
    pub family: Family,
    /// Masse volumique en kg/m³.
    pub density: f64,
    /// Résistances en Pa.
    pub strength: Strength,
    /// Vrai si une résistance n'a pas de source : valeur de remplacement.
    pub estimated: bool,
    /// Couleur d'affichage.
    pub color: [f32; 3],
}

impl Material {
    /// Ténacité `K_Ic` en Pa·√m, et vrai si elle est **estimée**. Voir la
    /// fiche pour les valeurs lues.
    pub fn fracture_toughness(&self) -> (f64, bool) {
        let (megapascals, estimated) = match self.name {
            // Milieu de l'intervalle 0,2 à 1,4.
            "BETON" => (0.8, false),
            "ACIER" => (50.0, false),
            "ALUMINIUM" => (21.0, false),
            "ALLIAGE TITANE" => (95.0, false),
            "VERRE" => (0.75, false),
            "QUARTZ" | "AMETHYSTE" => (1.5, false),
            "GRENAT" => (1.4, false),
            // Plan le plus faible du saphir, même cristal que le rubis.
            "RUBIS" | "SAPHIR" => (2.38, false),
            "DIAMANT" => (2.0, false),
            "TOPAZE" => (1.04, false),
            // Plans de clivage, ceux des coupes de ces deux cristaux.
            "FLUORITE" => (0.51, false),
            "CALCITE" => (0.2, false),
            // Béryl, plus faible des deux plans prismatiques mesurés.
            "EMERAUDE" => (0.196, false),
            "ALU 6061" | "ALU 2014" => (27.0, true),
            _ => match self.family {
                // Rupture en travers des fibres.
                Family::Wood => (5.0, true),
                Family::Stone => (1.0, true),
                Family::Alloy => (40.0, true),
                Family::Metal => (30.0, true),
                Family::Glass => (0.75, true),
                // Bas de l'intervalle 1 à 1,8 mesuré sur des silicates.
                Family::Mineral => (1.0, true),
                Family::Plastic => (3.0, true),
            },
        };
        (megapascals * 1e6, estimated)
    }

    /// Longueur caractéristique `(K_Ic / f_t)²`, en m : une pièce nettement
    /// plus petite n'emmagasine pas assez d'énergie pour se fendre à sa
    /// résistance.
    pub fn characteristic_length(&self) -> f64 {
        (self.fracture_toughness().0 / self.strength.tension).powi(2)
    }

    /// Normales unités des plans de clivage parfait, dans le repère de la pièce
    /// (axes du cristal confondus avec ceux de la pièce). Vide : la matière n'a
    /// pas assez de clivages pour se fendre seulement ainsi, elle suit les plans
    /// ordinaires. Voir la fiche.
    pub fn cleavage(&self) -> Vec<DVec3> {
        match self.name {
            // Cubique {001}.
            "SEL GEMME" => vec![DVec3::X, DVec3::Y, DVec3::Z],
            // Octaédrique {111}.
            "DIAMANT" | "FLUORITE" => [[1.0, 1.0], [1.0, -1.0], [-1.0, 1.0], [-1.0, -1.0]]
                .map(|[x, y]| DVec3::new(x, y, 1.0).normalize())
                .to_vec(),
            // Rhomboédrique : trois normales à 74° 55' l'une de l'autre, à égale
            // distance de l'axe `z`, soit cos(74° 55') = (3 c² - 1) / 2.
            "CALCITE" => {
                let between = (74.0_f64 + 55.0 / 60.0).to_radians().cos();
                let height = ((2.0 * between + 1.0) / 3.0).sqrt();
                let radius = (1.0 - height * height).sqrt();
                [0.0_f64, 120.0, 240.0]
                    .map(|angle| {
                        let (sin, cos) = angle.to_radians().sin_cos();
                        DVec3::new(radius * cos, radius * sin, height)
                    })
                    .to_vec()
            }
            _ => Vec::new(),
        }
    }

    /// Matière des éclats si la pièce entière éclate à la première fissure :
    /// le verre trempé perd alors ses contraintes internes.
    pub fn shards(&self) -> Option<&'static Material> {
        (self.name == "VERRE TREMPE")
            .then(|| Self::named("VERRE"))
            .flatten()
    }

    /// Opacité d'affichage, de 0 à 1 : choix visuel, sans modèle d'absorption.
    pub fn opacity(&self) -> f32 {
        match self.name {
            "VERRE" | "VERRE TREMPE" | "BOROSILICATE" | "SILICE FONDUE" | "DIAMANT" => 0.35,
            "QUARTZ" | "TOPAZE" | "SEL GEMME" => 0.5,
            "AMETHYSTE" | "FLUORITE" | "CALCITE" => 0.6,
            "RUBIS" | "SAPHIR" | "EMERAUDE" => 0.65,
            "GRENAT" => 0.8,
            "OBSIDIENNE" => 0.95,
            _ => 1.0,
        }
    }

    /// Coefficient de frottement propre, s'il s'écarte de celui des autres matières. Deux
    /// corps frottent avec la moyenne géométrique des leurs : le PTFE donne 0,05 contre une
    /// matière à 0,5, le bronze fritté imprégné d'huile des paliers 0,07.
    pub fn friction(&self) -> Option<f64> {
        match self.name {
            "PTFE" => Some(0.005),
            "BRONZE HUILE" => Some(0.01),
            _ => None,
        }
    }

    /// Matériau de ce nom, de la table ou créé en cours de route.
    pub fn named(name: &str) -> Option<&'static Material> {
        Self::all().find(|material| material.name == name)
    }

    /// La table, puis les matériaux créés.
    pub fn all() -> impl Iterator<Item = &'static Material> {
        MATERIALS.iter().chain(created())
    }

    /// Inscrit un matériau créé pendant l'exécution (résistances en Pa) ; il vit jusqu'à
    /// la fin du programme. Un nom déjà pris rend le matériau existant, inchangé.
    pub fn register(
        name: &str,
        family: Family,
        density: f64,
        strength: Strength,
        color: [f32; 3],
    ) -> &'static Material {
        if let Some(existing) = Self::named(name) {
            return existing;
        }
        let material = Box::leak(Box::new(Material {
            name: Box::leak(name.into()),
            family,
            density,
            strength,
            estimated: true,
            color,
        }));
        CREATED
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .push(material);
        material
    }
}

/// Les matériaux créés, dans l'ordre de leur création.
static CREATED: Mutex<Vec<&'static Material>> = Mutex::new(Vec::new());

fn created() -> Vec<&'static Material> {
    CREATED.lock().unwrap_or_else(|e| e.into_inner()).clone()
}

/// `strengths` : traction, compression, cisaillement en MPa.
const fn m(
    name: &'static str,
    family: Family,
    density: f64,
    strengths: [f64; 3],
    estimated: bool,
    color: [f32; 3],
) -> Material {
    Material {
        name,
        family,
        density,
        strength: Strength::megapascals(strengths[0], strengths[1], strengths[2]),
        estimated,
        color,
    }
}

/// Matériau fragile dont seule la traction (MPa) est donnée : compression 8 fois
/// plus grande (critère de Griffith) et cisaillement égal à la traction (rupture
/// à la contrainte principale maximale). Toujours marqué estimé.
const fn brittle(
    name: &'static str,
    family: Family,
    density: f64,
    tension: f64,
    color: [f32; 3],
) -> Material {
    let strengths = [tension, 8.0 * tension, tension];
    m(name, family, density, strengths, true, color)
}

/// Tous les matériaux, groupés par famille.
#[rustfmt::skip]
pub const MATERIALS: &[Material] = &[
    m("PIN", Family::Wood, 500.0, [40.0, 40.0, 8.0], false, [0.72, 0.52, 0.28]),
    m("CHENE", Family::Wood, 700.0, [55.0, 50.0, 12.0], true, [0.55, 0.38, 0.20]),
    m("GRANITE", Family::Stone, 2700.0, [4.8, 130.0, 5.4], false, [0.55, 0.50, 0.50]),
    m("CALCAIRE", Family::Stone, 2500.0, [2.1, 60.0, 4.3], false, [0.78, 0.74, 0.62]),
    m("GRES", Family::Stone, 2300.0, [2.1, 60.0, 3.2], false, [0.74, 0.55, 0.38]),
    m("MARBRE", Family::Stone, 2600.0, [3.2, 64.4, 5.4], false, [0.86, 0.86, 0.88]),
    m("ARDOISE", Family::Stone, 2750.0, [3.5, 95.0, 3.2], false, [0.28, 0.32, 0.38]),
    m("BETON", Family::Stone, 2700.0, [2.8, 43.0, 2.8], true, [0.62, 0.62, 0.60]),
    // Carbone aggloméré : la matière des résistances.
    m("CARBONE", Family::Stone, 2000.0, [5.0, 40.0, 5.0], true, [0.35, 0.24, 0.16]),
    m("GRAPHITE", Family::Stone, 1700.0, [30.0, 100.0, 15.0], true, [0.16, 0.16, 0.17]),
    m("CARBURE DE BORE", Family::Stone, 2520.0, [300.0, 2000.0, 200.0], true, [0.10, 0.10, 0.12]),
    // Une céramique, comme la brique, mais aimantée.
    m("AIMANT FERRITE", Family::Stone, 4900.0, [34.0, 700.0, 34.0], true, [0.22, 0.22, 0.24]),
    m("BRIQUE", Family::Stone, 1900.0, [2.8, 80.0, 2.8], true, [0.70, 0.30, 0.22]),
    m("ACIER", Family::Alloy, 7800.0, [400.0, 400.0, 300.0], false, [0.45, 0.50, 0.58]),
    m("ACIER INOX", Family::Alloy, 7860.0, [620.0, 620.0, 465.0], false, [0.68, 0.70, 0.74]),
    m("ACIER CR-MO", Family::Alloy, 7850.0, [1110.0, 1110.0, 832.5], false, [0.35, 0.38, 0.45]),
    m("FONTE", Family::Alloy, 7300.0, [200.0, 200.0, 260.0], false, [0.30, 0.30, 0.32]),
    m("LAITON", Family::Alloy, 8730.0, [500.0, 500.0, 300.0], false, [0.80, 0.66, 0.30]),
    m("BRONZE", Family::Alloy, 8800.0, [300.0, 300.0, 180.0], true, [0.66, 0.46, 0.24]),
    // SAE 841, fritté et plein d'huile, pour les paliers.
    m("BRONZE HUILE", Family::Alloy, 6600.0, [96.0, 76.0, 50.0], true, [0.52, 0.36, 0.20]),
    m("CUPRONICKEL", Family::Alloy, 8940.0, [350.0, 350.0, 210.0], false, [0.72, 0.66, 0.58]),
    m("ALU 6061", Family::Alloy, 2700.0, [300.0, 300.0, 195.0], false, [0.74, 0.76, 0.80]),
    m("ALU 2014", Family::Alloy, 2800.0, [483.0, 483.0, 313.9], false, [0.70, 0.74, 0.80]),
    // Aimants frittés, milieu des valeurs publiées .
    m("AIMANT NEODYME", Family::Alloy, 7500.0, [80.0, 1000.0, 80.0], true, [0.74, 0.74, 0.76]),
    m("ALLIAGE TITANE", Family::Alloy, 4500.0, [900.0, 900.0, 540.0], true, [0.56, 0.56, 0.60]),
    m("LITHIUM", Family::Metal, 534.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("BERYLLIUM", Family::Metal, 1850.0, [448.0, 448.0, 268.8], false, [0.60, 0.62, 0.66]),
    m("SODIUM", Family::Metal, 968.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("MAGNESIUM", Family::Metal, 1738.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("ALUMINIUM", Family::Metal, 2700.0, [45.0, 45.0, 27.0], false, [0.78, 0.80, 0.84]),
    m("POTASSIUM", Family::Metal, 890.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("CALCIUM", Family::Metal, 1550.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("SCANDIUM", Family::Metal, 2985.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("TITANE", Family::Metal, 4506.0, [300.0, 300.0, 180.0], false, [0.60, 0.62, 0.66]),
    m("VANADIUM", Family::Metal, 6110.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("CHROME", Family::Metal, 7150.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("MANGANESE", Family::Metal, 7210.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("FER", Family::Metal, 7860.0, [350.0, 350.0, 210.0], false, [0.42, 0.40, 0.40]),
    m("COBALT", Family::Metal, 8900.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("COBALT 60", Family::Metal, 8900.0, [50.0, 50.0, 30.0], true, [0.45, 0.62, 0.42]),
    m("NICKEL", Family::Metal, 8908.0, [160.0, 160.0, 96.0], false, [0.60, 0.62, 0.66]),
    m("CUIVRE", Family::Metal, 8960.0, [210.0, 210.0, 126.0], false, [0.80, 0.46, 0.30]),
    m("ZINC", Family::Metal, 7140.0, [200.0, 200.0, 120.0], false, [0.60, 0.62, 0.66]),
    m("GALLIUM", Family::Metal, 5910.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("RUBIDIUM", Family::Metal, 1532.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("STRONTIUM", Family::Metal, 2640.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("STRONTIUM 90", Family::Metal, 2640.0, [50.0, 50.0, 30.0], true, [0.45, 0.62, 0.42]),
    m("YTTRIUM", Family::Metal, 4472.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("ZIRCONIUM", Family::Metal, 6520.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("NIOBIUM", Family::Metal, 8570.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("MOLYBDENE", Family::Metal, 10280.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("TECHNETIUM", Family::Metal, 11000.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("RUTHENIUM", Family::Metal, 12450.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("RHODIUM", Family::Metal, 12410.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("PALLADIUM", Family::Metal, 12023.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("ARGENT", Family::Metal, 10490.0, [170.0, 170.0, 102.0], false, [0.86, 0.87, 0.90]),
    m("CADMIUM", Family::Metal, 8650.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("INDIUM", Family::Metal, 7310.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("ETAIN", Family::Metal, 7265.0, [15.0, 15.0, 9.0], false, [0.60, 0.62, 0.66]),
    m("CESIUM", Family::Metal, 1930.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("CESIUM 137", Family::Metal, 1930.0, [50.0, 50.0, 30.0], true, [0.45, 0.62, 0.42]),
    m("BARYUM", Family::Metal, 3510.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("LANTHANE", Family::Metal, 6162.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("CERIUM", Family::Metal, 6770.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("PRASEODYME", Family::Metal, 6770.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("NEODYME", Family::Metal, 7010.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("PROMETHIUM", Family::Metal, 7260.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("SAMARIUM", Family::Metal, 7520.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("EUROPIUM", Family::Metal, 5244.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("GADOLINIUM", Family::Metal, 7900.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("TERBIUM", Family::Metal, 8230.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("DYSPROSIUM", Family::Metal, 8540.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("HOLMIUM", Family::Metal, 8790.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("ERBIUM", Family::Metal, 9066.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("THULIUM", Family::Metal, 9320.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("YTTERBIUM", Family::Metal, 6900.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("LUTECIUM", Family::Metal, 9841.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("HAFNIUM", Family::Metal, 13310.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("TANTALE", Family::Metal, 16690.0, [200.0, 200.0, 120.0], false, [0.60, 0.62, 0.66]),
    m("TUNGSTENE", Family::Metal, 19250.0, [550.0, 550.0, 330.0], false, [0.60, 0.62, 0.66]),
    m("RHENIUM", Family::Metal, 21020.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("OSMIUM", Family::Metal, 22590.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("IRIDIUM", Family::Metal, 22560.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("PLATINE", Family::Metal, 21450.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("OR", Family::Metal, 19300.0, [100.0, 100.0, 60.0], false, [0.92, 0.74, 0.28]),
    m("THALLIUM", Family::Metal, 11850.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("PLOMB", Family::Metal, 11340.0, [12.0, 12.0, 7.2], false, [0.38, 0.40, 0.48]),
    m("BISMUTH", Family::Metal, 9780.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("POLONIUM", Family::Metal, 9196.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("RADIUM", Family::Metal, 5500.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("ACTINIUM", Family::Metal, 10000.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("THORIUM", Family::Metal, 11700.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("PROTACTINIUM", Family::Metal, 15370.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("URANIUM", Family::Metal, 19100.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("URANIUM ENRICHI", Family::Metal, 18750.0, [50.0, 50.0, 30.0], true, [0.45, 0.62, 0.42]),
    m("NEPTUNIUM", Family::Metal, 20200.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("PLUTONIUM", Family::Metal, 19816.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("AMERICIUM", Family::Metal, 12000.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("CURIUM", Family::Metal, 13510.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("BERKELIUM", Family::Metal, 14780.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("CALIFORNIUM", Family::Metal, 15100.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("EINSTEINIUM", Family::Metal, 8840.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    brittle("VERRE", Family::Glass, 2530.0, 41.0, [0.66, 0.84, 0.80]),
    brittle("VERRE TREMPE", Family::Glass, 2530.0, 164.0, [0.56, 0.80, 0.78]),
    brittle("BOROSILICATE", Family::Glass, 2230.0, 25.0, [0.78, 0.88, 0.90]),
    m("SILICE FONDUE", Family::Glass, 2203.0, [48.3, 1100.0, 48.3], true, [0.86, 0.92, 0.96]),
    brittle("OBSIDIENNE", Family::Glass, 2400.0, 35.0, [0.10, 0.09, 0.12]),
    brittle("QUARTZ", Family::Mineral, 2650.0, 41.0, [0.90, 0.90, 0.92]),
    brittle("AMETHYSTE", Family::Mineral, 2650.0, 41.0, [0.56, 0.34, 0.74]),
    brittle("RUBIS", Family::Mineral, 4010.0, 300.0, [0.78, 0.06, 0.20]),
    brittle("SAPHIR", Family::Mineral, 4020.0, 300.0, [0.10, 0.22, 0.68]),
    brittle("EMERAUDE", Family::Mineral, 2760.0, 41.0, [0.08, 0.62, 0.36]),
    brittle("DIAMANT", Family::Mineral, 3520.0, 1600.0, [0.88, 0.96, 1.00]),
    brittle("TOPAZE", Family::Mineral, 3530.0, 41.0, [0.92, 0.68, 0.30]),
    brittle("GRENAT", Family::Mineral, 4050.0, 41.0, [0.48, 0.08, 0.12]),
    brittle("FLUORITE", Family::Mineral, 3180.0, 36.54, [0.46, 0.70, 0.62]),
    brittle("CALCITE", Family::Mineral, 2710.0, 4.83, [0.92, 0.88, 0.76]),
    brittle("SEL GEMME", Family::Mineral, 2170.0, 3.9, [0.94, 0.84, 0.82]),
    // Semi-conducteurs dopés : silicium, et les deux cristaux des DEL.
    brittle("SILICIUM P", Family::Mineral, 2330.0, 120.0, [0.30, 0.32, 0.45]),
    brittle("SILICIUM N", Family::Mineral, 2330.0, 120.0, [0.42, 0.42, 0.48]),
    brittle("SILICIUM P+", Family::Mineral, 2330.0, 120.0, [0.20, 0.22, 0.40]),
    brittle("SILICIUM N+", Family::Mineral, 2330.0, 120.0, [0.30, 0.30, 0.38]),
    brittle("ALINGAP P", Family::Mineral, 4400.0, 100.0, [0.45, 0.12, 0.10]),
    brittle("ALINGAP N", Family::Mineral, 4400.0, 100.0, [0.62, 0.22, 0.16]),
    brittle("INGAN P", Family::Mineral, 6100.0, 300.0, [0.10, 0.16, 0.42]),
    brittle("INGAN N", Family::Mineral, 6100.0, 300.0, [0.22, 0.32, 0.64]),
    m("PTFE", Family::Plastic, 2170.0, [25.0, 25.0, 15.0], true, [0.94, 0.94, 0.92]),
    // Batterie au plomb de voiture, vue comme une matière : 17 kg pour 8,5 L, boîtier de plastique.
    m("BATTERIE", Family::Plastic, 2000.0, [30.0, 30.0, 18.0], true, [0.13, 0.13, 0.15]),
    // Composants : puces et condensateur, dans leurs boîtiers.
    m("MICROCONTROLEUR", Family::Plastic, 1900.0, [60.0, 100.0, 36.0], true, [0.08, 0.08, 0.09]),
    m("MICROPROCESSEUR", Family::Plastic, 2300.0, [60.0, 100.0, 36.0], true, [0.20, 0.22, 0.24]),
    m("MEMOIRE RAM", Family::Plastic, 1900.0, [60.0, 100.0, 36.0], true, [0.06, 0.22, 0.10]),
    m("MEMOIRE FLASH", Family::Plastic, 1900.0, [60.0, 100.0, 36.0], true, [0.22, 0.08, 0.22]),
    m("CONDENSATEUR", Family::Plastic, 1400.0, [30.0, 30.0, 18.0], true, [0.10, 0.20, 0.45]),
];

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cleavage_planes_have_the_angles_of_their_crystal() {
        for (name, count, degrees) in [
            ("SEL GEMME", 3, 90.0),
            // Entre faces de l'octaèdre : arccos(1/3).
            ("DIAMANT", 4, (1.0_f64 / 3.0).acos().to_degrees()),
            ("CALCITE", 3, 74.0 + 55.0 / 60.0),
        ] {
            let planes = Material::named(name).unwrap().cleavage();
            assert_eq!(planes.len(), count);
            for (i, a) in planes.iter().enumerate() {
                assert!((a.length() - 1.0).abs() <= 1e-12);
                for b in &planes[..i] {
                    let found = a.dot(*b).abs().acos().to_degrees();
                    assert!((found - degrees).abs() <= 1e-9, "{name} : {found}");
                }
            }
        }
    }

    #[test]
    fn the_table_is_grouped_by_family_with_unique_names_and_valid_values() {
        for (i, material) in MATERIALS.iter().enumerate() {
            let same = MATERIALS.iter().filter(|m| m.name == material.name);
            assert_eq!(same.count(), 1, "{}", material.name);
            let Strength {
                tension,
                compression,
                shear,
            } = material.strength;
            for value in [material.density, tension, compression, shear] {
                assert!(value.is_finite() && value > 0.0, "{}", material.name);
            }
            // Une famille forme un seul bloc.
            if i > 0 && MATERIALS[i - 1].family != material.family {
                assert!(MATERIALS[..i].iter().all(|m| m.family != material.family));
            }
        }
        for family in Family::ALL {
            assert!(MATERIALS.iter().any(|m| m.family == family));
        }
    }
}
