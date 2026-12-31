//! Le corps fait d'un grand nombre de la molécule dessinée : son état, sa densité, sa
//! tenue, ce qu'il fait au feu et dans l'eau.
//!
//! Trois cas, d'après les éléments : corps **moléculaire** (non-métaux), **sel** ionique
//! (métal et non-métal), **alliage** (métaux seuls). Ce sont des estimations ; chaque fiche
//! dit d'où elles viennent. Valeurs mesurées, rayons ioniques et propriétés des métaux :
//! **écrits de mémoire**.

use std::f64::consts::PI;

use crate::joback;
use crate::stability::{Stability, Verdict, analyse};
use crate::{AVOGADRO, Molecule};

/// Température ambiante, K.
const ROOM: f64 = 293.15;

/// Famille de corps.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Class {
    /// Molécules qui se tiennent entre elles par de faibles forces.
    Molecular,
    /// Ions rangés en cristal.
    Ionic,
    /// Métaux alliés.
    Metallic,
}

/// État à 20 °C sous une atmosphère.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Solide.
    Solid,
    /// Liquide.
    Liquid,
    /// Gaz.
    Gas,
}

/// D'où viennent les températures de changement d'état.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Method {
    /// Valeurs mesurées d'un corps connu.
    Measured,
    /// Contributions de groupes de Joback.
    Joback,
    /// Règle grossière : ordre de grandeur seulement.
    Rough,
}

/// La fiche d'un corps.
#[derive(Debug, Clone, Copy)]
pub struct Matter {
    /// Famille.
    pub class: Class,
    /// Stabilité de la molécule ; un sel ou un alliage n'est jugé que sur ses charges.
    pub stability: Stability,
    /// État à 20 °C.
    pub state: State,
    /// Fusion, K.
    pub melting: f64,
    /// Chaleur de fusion, J/kg (règles grossières hors Joback).
    pub latent: f64,
    /// Ébullition, K, si elle est estimée.
    pub boiling: Option<f64>,
    /// Masse volumique dans son état à 20 °C (gaz : sous 1 atm), kg/m³.
    pub density: f64,
    /// Résistances à la traction, à la compression et au cisaillement du solide, Pa.
    pub strength: Option<[f64; 3]>,
    /// Se dissout dans l'eau (règle grossière).
    pub soluble: bool,
    /// Conduit le courant à l'état solide.
    pub conducts: bool,
    /// Chaleur de combustion dans l'air, J/kg, s'il brûle.
    pub combustion: Option<f64>,
    /// D'où viennent les températures.
    pub method: Method,
}

impl Matter {
    /// Vrai si une pièce solide peut en être faite à 20 °C.
    pub fn buildable(&self) -> bool {
        self.state == State::Solid
            && self.strength.is_some()
            && !matches!(self.stability.verdict, Verdict::Radical | Verdict::Unstable)
    }
}

/// Corps courants : (formule, fusion K, ébullition K, masse volumique liquide ou solide
/// kg/m³, enthalpie de formation du gaz kJ/mol).
#[rustfmt::skip]
const KNOWN: &[(&str, f64, f64, f64, f64)] = &[
    ("H2O", 273.15, 373.15, 998.0, -241.8),
    ("H3N", 195.4, 239.8, 682.0, -45.9),
    ("CO2", 216.6, 194.7, 1562.0, -393.5),
    ("CO", 68.1, 81.6, 789.0, -110.5),
    ("CH4", 90.7, 111.7, 423.0, -74.6),
    ("H2", 14.0, 20.3, 71.0, 0.0),
    ("O2", 54.4, 90.2, 1141.0, 0.0),
    ("N2", 63.2, 77.4, 807.0, 0.0),
    ("O3", 80.0, 161.8, 1350.0, 142.7),
    ("F2", 53.5, 85.0, 1505.0, 0.0),
    ("Cl2", 171.6, 239.1, 1562.0, 0.0),
    ("Br2", 265.8, 332.0, 3103.0, 30.9),
    ("I2", 386.9, 457.4, 4933.0, 62.4),
    ("FH", 189.6, 292.7, 991.0, -273.3),
    ("HF", 189.6, 292.7, 991.0, -273.3),
    ("ClH", 159.0, 188.1, 1190.0, -92.3),
    ("HCl", 159.0, 188.1, 1190.0, -92.3),
    ("H2S", 187.7, 212.9, 949.0, -20.6),
    ("O2S", 200.0, 263.1, 1430.0, -296.8),
    ("H2O2", 272.7, 423.3, 1450.0, -136.3),
    ("CHN", 259.8, 298.8, 687.0, 135.1),
    ("He", 0.95, 4.2, 125.0, 0.0),
    ("Ne", 24.6, 27.1, 1207.0, 0.0),
    ("Ar", 83.8, 87.3, 1395.0, 0.0),
    ("Kr", 115.8, 119.9, 2413.0, 0.0),
    ("Xe", 161.4, 165.1, 2942.0, 0.0),
];

fn known(molecule: &Molecule) -> Option<&'static (&'static str, f64, f64, f64, f64)> {
    if molecule.fragments().len() != 1 || molecule.net_charge() != 0 || molecule.unpaired() > 0 {
        return None;
    }
    let formula = molecule.formula();
    KNOWN.iter().find(|row| row.0 == formula)
}

pub(crate) fn measured_formation(molecule: &Molecule) -> Option<f64> {
    known(molecule).map(|row| 1e3 * row.4)
}

/// Volume de van der Waals d'une molécule, Å³ : Zhao, Abraham et Zissimos, *J. Org. Chem.*
/// 68, 7368 (2003), de mémoire ; les éléments absents de l'article sont pris à 30.
fn volume(molecule: &Molecule) -> f64 {
    let atoms: f64 = (molecule.atoms().iter())
        .map(|a| match a.element.symbol {
            "H" => 7.24,
            "C" => 20.58,
            "N" => 15.60,
            "O" => 14.71,
            "F" => 13.31,
            "Cl" => 22.45,
            "Br" => 26.52,
            "I" => 32.52,
            "P" | "S" => 24.43,
            "Si" => 38.79,
            "B" => 40.48,
            _ => 30.0,
        })
        .sum();
    let bonds = molecule.bonds().len() as f64;
    let rings = bonds + molecule.fragments().len() as f64 - molecule.atoms().len() as f64;
    (atoms - 5.92 * bonds - 3.8 * rings.max(0.0)).max(10.0)
}

/// Règle quand rien d'autre ne s'applique : chaque atome lourd et chaque liaison hydrogène
/// possible ajoutent à la chaleur de vaporisation ; ébullition par la règle de Trouton
/// (`ΔH / T = 88 J/(mol·K)`).
fn rough(molecule: &Molecule) -> (f64, f64, f64, f64) {
    let atoms = molecule.atoms();
    let heavy = atoms.iter().filter(|a| a.element.number > 2).count() as f64;
    let donors = (0..atoms.len())
        .filter(|&i| {
            atoms[i].element.symbol == "H"
                && (molecule.neighbours(i))
                    .any(|(n, _)| matches!(atoms[n].element.symbol, "N" | "O" | "F"))
        })
        .count() as f64;
    let vaporization = 1e3 * (4.0 + 4.5 * heavy + 15.0 * donors);
    let boiling = vaporization / 88.0;
    (0.6 * boiling, boiling, 0.15 * vaporization, vaporization)
}

fn molecular(molecule: &Molecule, stability: Stability) -> Matter {
    let row = known(molecule);
    let (melting, boiling, fusion, vaporization, method) = if let Some(row) = row {
        // Trouton pour la chaleur de vaporisation.
        (row.1, row.2, 15.0 * row.1, 88.0 * row.2, Method::Measured)
    } else if let Some(e) = joback::estimate(molecule) {
        (
            e.melting,
            e.boiling,
            e.fusion,
            e.vaporization,
            Method::Joback,
        )
    } else {
        let (melting, boiling, fusion, vaporization) = rough(molecule);
        (melting, boiling, fusion, vaporization, Method::Rough)
    };
    // Un corps dont la fusion dépasse l'ébullition se sublime.
    let state = if ROOM >= boiling {
        State::Gas
    } else if ROOM >= melting {
        State::Liquid
    } else {
        State::Solid
    };
    let molar = molecule.mass() * AVOGADRO;
    // Part du volume que les molécules occupent : 0,68 dans un cristal, 0,55 en liquide.
    let packing = if state == State::Solid { 0.68 } else { 0.55 };
    let condensed = molar / (AVOGADRO * volume(molecule) * 1e-30 / packing);
    let density = match (state, row) {
        (State::Gas, _) => molar * 101_325.0 / (crate::stability::GAS * ROOM),
        (_, Some(row)) => row.3,
        _ => condensed,
    };
    let strength = (state == State::Solid).then(|| {
        // Densité d'énergie de cohésion, puis `E ≈ 4 ×`, et traction `E / 2000`.
        let cohesion = (fusion + vaporization) / (molar / condensed);
        let tension = (4.0 * cohesion / 2000.0).clamp(0.2e6, 80e6);
        [tension, 5.0 * tension, 1.5 * tension]
    });
    let atoms = molecule.atoms();
    let polar = (0..atoms.len()).any(|i| matches!(atoms[i].element.symbol, "O" | "N"));
    let heavy = atoms.iter().filter(|a| a.element.number > 2).count();
    let oxygens = atoms.iter().filter(|a| a.element.symbol == "O").count();
    let nitrogens = atoms.iter().filter(|a| a.element.symbol == "N").count();
    let soluble = polar && heavy <= 4 * (oxygens + nitrogens);
    Matter {
        class: Class::Molecular,
        stability,
        state,
        melting,
        latent: fusion / molar,
        boiling: Some(boiling),
        density,
        strength,
        soluble,
        conducts: false,
        combustion: combustion(molecule, &stability),
        method,
    }
}

/// Chaleur rendue en brûlant dans l'air (CO2, vapeur d'eau, N2, SO2), J/kg ; rien si le
/// corps ne brûle pas.
fn combustion(molecule: &Molecule, stability: &Stability) -> Option<f64> {
    let count = |s: &str| {
        (molecule.atoms().iter())
            .filter(|a| a.element.symbol == s)
            .count() as f64
    };
    let burnt = -393.5e3 * count("C") - 120.9e3 * count("H") - 296.8e3 * count("S");
    let heat = (stability.formation? - burnt) / (molecule.mass() * AVOGADRO);
    (heat > 3e6).then_some(heat)
}

/// Rayon ionique (Å) et charge usuelle d'un métal dans un sel.
fn cation(symbol: &str) -> (f64, f64) {
    match symbol {
        "Li" => (0.76, 1.0),
        "Be" => (0.45, 2.0),
        "Na" => (1.02, 1.0),
        "Mg" => (0.72, 2.0),
        "Al" => (0.535, 3.0),
        "K" => (1.38, 1.0),
        "Ca" => (1.00, 2.0),
        "Sc" => (0.745, 3.0),
        "Ti" => (0.605, 4.0),
        "V" => (0.64, 3.0),
        "Cr" => (0.615, 3.0),
        "Mn" => (0.83, 2.0),
        "Fe" => (0.645, 3.0),
        "Co" => (0.745, 2.0),
        "Ni" => (0.69, 2.0),
        "Cu" => (0.73, 2.0),
        "Zn" => (0.74, 2.0),
        "Zr" => (0.72, 4.0),
        "Mo" => (0.65, 4.0),
        "Pd" => (0.86, 2.0),
        "Ag" => (1.15, 1.0),
        "Sn" => (0.69, 4.0),
        "Pb" => (1.19, 2.0),
        _ => (0.7, 3.0),
    }
}

/// Rayon ionique (Å) d'un anion à un seul élément.
fn anion(symbol: &str) -> f64 {
    match symbol {
        "F" => 1.33,
        "Cl" => 1.81,
        "Br" => 1.96,
        "I" => 2.20,
        "O" => 1.40,
        "S" => 1.84,
        "Se" => 1.98,
        "N" => 1.46,
        _ => 1.7,
    }
}

/// Sel : énergie de réseau par l'équation de Kapustinskii, fusion par une règle calée sur
/// NaCl et MgO (`14 U^0,656`), densité d'un cristal cubique d'ions au contact.
fn ionic(molecule: &Molecule, stability: Stability) -> Matter {
    let atoms = molecule.atoms();
    let metals: Vec<&str> = (atoms.iter().filter(|a| a.element.metal))
        .map(|a| a.element.symbol)
        .collect();
    let others: Vec<&str> = (atoms.iter().filter(|a| !a.element.metal))
        .map(|a| a.element.symbol)
        .collect();
    let positive: f64 = metals.iter().map(|s| cation(s).1).sum();
    let up = positive / metals.len() as f64;
    let small = metals.iter().map(|s| cation(s).0).sum::<f64>() / metals.len() as f64;
    let simple = others.iter().all(|&s| s == others[0]);
    // Anion d'un élément, ou groupe entier (sulfate, hydroxyde) pris comme une sphère.
    let (big, anions) = if simple {
        (anion(others[0]), others.len() as f64)
    } else {
        let groups = (molecule.net_charge() == 0)
            .then(|| molecule.fragments().len().saturating_sub(metals.len()))
            .filter(|&n| n > 0)
            .unwrap_or(1) as f64;
        let each = volume(molecule) / groups;
        ((3.0 * each / (4.0 * PI)).cbrt(), groups)
    };
    let down = (positive / anions).max(1.0);
    let ions = metals.len() as f64 + anions;
    let apart = small + big;
    // kJ/mol, avec les rayons en pm.
    let lattice = 1.202e5 * ions * up * down / (100.0 * apart) * (1.0 - 34.5 / (100.0 * apart));
    let melting = 14.0 * lattice.powf(0.656);
    let density = molecule.mass() / (ions * apart.powi(3) * 1e-30);
    // Résistances du sel gemme, à proportion de l'énergie de réseau.
    let hold = lattice / ions / 393.0;
    let state = if melting > ROOM {
        State::Solid
    } else {
        State::Liquid
    };
    Matter {
        class: Class::Ionic,
        stability,
        state,
        melting,
        latent: 12.0 * ions * melting / (molecule.mass() * AVOGADRO),
        boiling: None,
        density,
        strength: Some([2e6 * hold, 25e6 * hold, 4e6 * hold]),
        soluble: up * down <= 2.0,
        conducts: false,
        combustion: None,
        method: Method::Rough,
    }
}

/// Métal pur : masse volumique (kg/m³), fusion (K), résistance à la traction (MPa).
fn metal(symbol: &str) -> [f64; 3] {
    match symbol {
        "Li" => [534.0, 453.7, 15.0],
        "Be" => [1850.0, 1560.0, 370.0],
        "Na" => [968.0, 370.9, 10.0],
        "Mg" => [1738.0, 923.0, 190.0],
        "Al" => [2700.0, 933.5, 90.0],
        "K" => [862.0, 336.5, 8.0],
        "Ca" => [1550.0, 1115.0, 110.0],
        "Sc" => [2985.0, 1814.0, 255.0],
        "Ti" => [4506.0, 1941.0, 434.0],
        "V" => [6110.0, 2183.0, 800.0],
        "Cr" => [7150.0, 2180.0, 418.0],
        "Mn" => [7260.0, 1519.0, 496.0],
        "Fe" => [7874.0, 1811.0, 350.0],
        "Co" => [8900.0, 1768.0, 760.0],
        "Ni" => [8908.0, 1728.0, 460.0],
        "Cu" => [8960.0, 1358.0, 220.0],
        "Zn" => [7140.0, 692.7, 120.0],
        "Zr" => [6520.0, 2128.0, 330.0],
        "Mo" => [10280.0, 2896.0, 550.0],
        "Pd" => [12020.0, 1828.0, 180.0],
        "Ag" => [10490.0, 1235.0, 170.0],
        "Sn" => [7310.0, 505.0, 15.0],
        "W" => [19250.0, 3695.0, 980.0],
        "Pt" => [21450.0, 2041.0, 165.0],
        "Au" => [19300.0, 1337.0, 120.0],
        _ => [11340.0, 600.6, 17.0],
    }
}

/// Alliage : moyennes par atome, volumes additifs. Les phases, le durcissement et les
/// composés intermétalliques sont ignorés.
fn metallic(molecule: &Molecule, stability: Stability) -> Matter {
    let atoms = molecule.atoms();
    let count = atoms.len() as f64;
    let mean = |k: usize| {
        atoms
            .iter()
            .map(|a| metal(a.element.symbol)[k])
            .sum::<f64>()
            / count
    };
    let mass: f64 = atoms.iter().map(|a| a.element.mass).sum();
    let space: f64 = (atoms.iter())
        .map(|a| a.element.mass / metal(a.element.symbol)[0])
        .sum();
    let melting = mean(1);
    let tension = 1e6 * mean(2);
    Matter {
        class: Class::Metallic,
        stability,
        state: if melting > ROOM {
            State::Solid
        } else {
            State::Liquid
        },
        melting,
        // Règle de Richard : entropie de fusion d'environ R par atome.
        latent: crate::stability::GAS * melting * count / (molecule.mass() * AVOGADRO),
        boiling: None,
        density: mass / space,
        strength: Some([tension, tension, 0.6 * tension]),
        soluble: false,
        conducts: true,
        combustion: None,
        method: Method::Rough,
    }
}

/// La fiche du corps fait de cette molécule, supposée au repos. Rien sans atome.
pub fn matter(molecule: &Molecule) -> Option<Matter> {
    let atoms = molecule.atoms();
    if atoms.is_empty() {
        return None;
    }
    let mut stability = analyse(molecule);
    let metals = atoms.iter().filter(|a| a.element.metal).count();
    let matter = if metals == 0 {
        molecular(molecule, stability)
    } else {
        // Un sel ou un alliage : les valences d'une molécule isolée ne le jugent pas.
        stability.verdict = Verdict::Stable;
        if metals == atoms.len() {
            metallic(molecule, stability)
        } else {
            ionic(molecule, stability)
        }
    };
    Some(matter)
}
