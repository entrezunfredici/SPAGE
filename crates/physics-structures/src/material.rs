//! Matériaux. Valeurs indicatives lues dans des sources, ou **estimées**.
//! Sources et réserves : `.agents/knowledge/physics/mechanics/structures.md`.
//! Table générée : modifier le générateur ou la table avec la fiche.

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
}

impl Family {
    /// Toutes les familles, dans l'ordre d'affichage.
    pub const ALL: [Self; 4] = [Self::Wood, Self::Stone, Self::Alloy, Self::Metal];

    /// Nom affiché, sans accents.
    pub fn name(self) -> &'static str {
        match self {
            Self::Wood => "BOIS",
            Self::Stone => "PIERRES",
            Self::Alloy => "ALLIAGES",
            Self::Metal => "METAUX",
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
            "ALU 6061" | "ALU 2014" => (27.0, true),
            _ => match self.family {
                // Rupture en travers des fibres.
                Family::Wood => (5.0, true),
                Family::Stone => (1.0, true),
                Family::Alloy => (40.0, true),
                Family::Metal => (30.0, true),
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

    /// Matériau de ce nom.
    pub fn named(name: &str) -> Option<&'static Material> {
        MATERIALS.iter().find(|material| material.name == name)
    }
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
    m("BRIQUE", Family::Stone, 1900.0, [2.8, 80.0, 2.8], true, [0.70, 0.30, 0.22]),
    m("ACIER", Family::Alloy, 7800.0, [400.0, 400.0, 300.0], false, [0.45, 0.50, 0.58]),
    m("ACIER INOX", Family::Alloy, 7860.0, [620.0, 620.0, 465.0], false, [0.68, 0.70, 0.74]),
    m("ACIER CR-MO", Family::Alloy, 7850.0, [1110.0, 1110.0, 832.5], false, [0.35, 0.38, 0.45]),
    m("FONTE", Family::Alloy, 7300.0, [200.0, 200.0, 260.0], false, [0.30, 0.30, 0.32]),
    m("LAITON", Family::Alloy, 8730.0, [500.0, 500.0, 300.0], false, [0.80, 0.66, 0.30]),
    m("BRONZE", Family::Alloy, 8800.0, [300.0, 300.0, 180.0], true, [0.66, 0.46, 0.24]),
    m("CUPRONICKEL", Family::Alloy, 8940.0, [350.0, 350.0, 210.0], false, [0.72, 0.66, 0.58]),
    m("ALU 6061", Family::Alloy, 2700.0, [300.0, 300.0, 195.0], false, [0.74, 0.76, 0.80]),
    m("ALU 2014", Family::Alloy, 2800.0, [483.0, 483.0, 313.9], false, [0.70, 0.74, 0.80]),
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
    m("NICKEL", Family::Metal, 8908.0, [160.0, 160.0, 96.0], false, [0.60, 0.62, 0.66]),
    m("CUIVRE", Family::Metal, 8960.0, [210.0, 210.0, 126.0], false, [0.80, 0.46, 0.30]),
    m("ZINC", Family::Metal, 7140.0, [200.0, 200.0, 120.0], false, [0.60, 0.62, 0.66]),
    m("GALLIUM", Family::Metal, 5910.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("RUBIDIUM", Family::Metal, 1532.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("STRONTIUM", Family::Metal, 2640.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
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
    m("NEPTUNIUM", Family::Metal, 20200.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("PLUTONIUM", Family::Metal, 19816.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("AMERICIUM", Family::Metal, 12000.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("CURIUM", Family::Metal, 13510.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("BERKELIUM", Family::Metal, 14780.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("CALIFORNIUM", Family::Metal, 15100.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
    m("EINSTEINIUM", Family::Metal, 8840.0, [50.0, 50.0, 30.0], true, [0.60, 0.62, 0.66]),
];
