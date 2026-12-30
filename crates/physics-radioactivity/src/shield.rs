//! Photons à travers la matière : `I = I₀ exp(−(μ/ρ) ρ x)`, et dose dans l'air
//! d'une source ponctuelle. Les photons déviés qui atteignent quand même le point
//! (rayonnement diffusé) sont comptés par un facteur d'accumulation `B`, celui
//! d'un milieu infini fait de l'écran qui arrête le plus.

use crate::KEV;
use crate::buildup::{DEPTHS, ENERGIES, TABLE};
use crate::coefficients::{
    AIR, ALPHA_RANGE, BOROSILICATE, CONCRETE, ELECTRON_RANGE, ELEMENTS, WATER,
};

/// Masse volumique de l'air sec au niveau de la mer (NIST), kg/m³.
const AIR_DENSITY: f64 = 1.204_8;

/// Composition d'un écran.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Matter {
    /// Air sec.
    Air,
    /// Eau liquide, aussi prise pour le bois et les plastiques.
    Water,
    /// Béton ordinaire.
    Concrete,
    /// Verre borosilicaté.
    Borosilicate,
    /// Élément de numéro atomique donné ; au-delà de 92, l'uranium.
    Element(u8),
}

impl Matter {
    fn table(self) -> &'static [(f64, f64, f64)] {
        match self {
            Self::Air => AIR,
            Self::Water => WATER,
            Self::Concrete => CONCRETE,
            Self::Borosilicate => BOROSILICATE,
            Self::Element(z) => ELEMENTS[usize::from(z.clamp(1, 92)) - 1],
        }
    }

    /// Coefficients massiques d'atténuation et d'absorption d'énergie en m²/kg,
    /// interpolés en échelle logarithmique ; bornés à la table (10 keV à 10 MeV).
    pub fn attenuation(self, energy: f64) -> (f64, f64) {
        let table = self.table();
        let next = table.partition_point(|row| row.0 < energy);
        let next = next.clamp(1, table.len() - 1);
        let (low, high) = (table[next - 1], table[next]);
        let energy = energy.clamp(low.0, high.0);
        // Deux lignes à la même énergie : un seuil d'absorption.
        let way = if high.0 > low.0 {
            (energy / low.0).ln() / (high.0 / low.0).ln()
        } else {
            1.0
        };
        let between = |a: f64, b: f64| 0.1 * a * (b / a).powf(way);
        (between(low.1, high.1), between(low.2, high.2))
    }
}

/// Écran traversé.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Layer {
    /// Ce dont il est fait.
    pub matter: Matter,
    /// Sa masse volumique, kg/m³.
    pub density: f64,
    /// Longueur traversée, m.
    pub thickness: f64,
}

/// Facteur d'accumulation derrière `depth` libres parcours de `matter`, interpolé
/// dans la table ; 1 sans écran.
pub fn scatter_factor(matter: Matter, energy: f64, depth: f64) -> f64 {
    // Le milieu calculé le plus proche.
    let near = match matter {
        Matter::Air | Matter::Water => Matter::Water,
        Matter::Concrete | Matter::Borosilicate => Matter::Concrete,
        Matter::Element(z) => match z {
            0..=9 => Matter::Water,
            10..=19 => Matter::Element(13),
            20..=39 => Matter::Element(26),
            40..=61 => Matter::Element(50),
            62..=77 => Matter::Element(74),
            78..=86 => Matter::Element(82),
            _ => Matter::Element(92),
        },
    };
    let rows = (TABLE.iter().find(|(m, _)| *m == near)).map_or(&TABLE[0].1, |(_, rows)| rows);
    let next = ENERGIES
        .partition_point(|e| *e < energy)
        .clamp(1, ENERGIES.len() - 1);
    let (low, high) = (ENERGIES[next - 1], ENERGIES[next]);
    let way = (energy.clamp(low, high) / low).ln() / (high / low).ln();
    // `ln B` est presque linéaire par morceaux en profondeur ; au-delà de la
    // table, il reste à sa dernière valeur.
    let at = |row: &[f64; 6]| {
        let depth = depth.clamp(0.0, DEPTHS[DEPTHS.len() - 1]);
        let next = DEPTHS.partition_point(|d| *d < depth).min(DEPTHS.len() - 1);
        let (from, start) = match next {
            0 => (0.0, 0.0),
            n => (DEPTHS[n - 1], row[n - 1].ln()),
        };
        start + (row[next].ln() - start) * (depth - from) / (DEPTHS[next] - from)
    };
    (at(&rows[next - 1]) * (1.0 - way) + at(&rows[next]) * way).exp()
}

/// Débit de kerma dans l'air (Gy/s) à `distance` m d'une source ponctuelle de
/// photons `(keV, par seconde)`, derrière `layers`, diffusé compris. L'air du
/// trajet est compté s'il est donné parmi les écrans.
pub fn air_kerma_rate(photons: &[(f64, f64)], distance: f64, layers: &[Layer]) -> f64 {
    kerma(photons, distance, layers, true)
}

/// Le même, des seuls photons jamais déviés (faisceau étroit).
pub fn direct_kerma_rate(photons: &[(f64, f64)], distance: f64, layers: &[Layer]) -> f64 {
    kerma(photons, distance, layers, false)
}

fn kerma(photons: &[(f64, f64)], distance: f64, layers: &[Layer], scattered: bool) -> f64 {
    let sum: f64 = photons
        .iter()
        .map(|&(energy, rate)| {
            let mut total = 0.0;
            let mut thickest = (Matter::Air, 0.0);
            for l in layers {
                let depth = l.matter.attenuation(energy).0 * l.density * l.thickness;
                total += depth;
                if depth > thickest.1 {
                    thickest = (l.matter, depth);
                }
            }
            let build = match scattered && total > 0.0 {
                true => scatter_factor(thickest.0, energy, total),
                false => 1.0,
            };
            rate * energy * KEV * Matter::Air.attenuation(energy).1 * build * (-total).exp()
        })
        .sum();
    sum / (4.0 * std::f64::consts::PI * distance * distance)
}

fn range(table: &[(f64, f64)], energy: f64) -> f64 {
    if energy <= 0.0 {
        return 0.0;
    }
    let next = table.partition_point(|row| row.0 < energy);
    let next = next.clamp(1, table.len() - 1);
    let (low, high) = (table[next - 1], table[next]);
    let way = (energy / low.0).ln() / (high.0 / low.0).ln();
    // De g/cm² à kg/m², puis en mètres d'air.
    10.0 * low.1 * (high.1 / low.1).powf(way) / AIR_DENSITY
}

/// Portée dans l'air (m) d'un électron de `energy` keV (ralentissement continu).
pub fn beta_range_in_air(energy: f64) -> f64 {
    range(ELECTRON_RANGE, energy)
}

/// Portée dans l'air (m) d'une particule alpha de `energy` keV.
pub fn alpha_range_in_air(energy: f64) -> f64 {
    range(ALPHA_RANGE, energy)
}
