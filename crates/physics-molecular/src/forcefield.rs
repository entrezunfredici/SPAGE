//! Le champ de forces UFF : Rappé, Casewit, Colwell, Goddard et Skiff, « UFF, a full
//! periodic table force field », *J. Am. Chem. Soc.* 114, 10024 (1992).
//!
//! L'article n'a pas été relu : paramètres et formules sont repris des sources de RDKit
//! (`Code/ForceField/UFF`, licence BSD), qui le mettent en œuvre. Les calculs internes
//! sont en Å et kcal/mol, unités de la table.
//!
//! Ajouts, absents de RDKit : des charges partielles (QEq) et leur interaction entre
//! atomes non voisins, comme le propose l'article UFF, d'où viennent les liaisons
//! hydrogène et l'attraction des ions ; les formes à cinq et six doublets (VSEPR) ; une liaison de Morse, qui peut casser,
//! pour les réactions.

use std::collections::VecDeque;

use engine_core::DVec3;

use crate::charges::equilibrate;
use crate::{ANGSTROM, KCAL_PER_MOL, Molecule, bonds};

/// Énergie potentielle d'une molécule, par terme, J.
#[derive(Debug, Clone, Copy, Default)]
pub struct Energy {
    /// Allongement des liaisons.
    pub bonds: f64,
    /// Ouverture des angles.
    pub angles: f64,
    /// Rotation autour des liaisons.
    pub torsions: f64,
    /// Sortie du plan d'un atome plan.
    pub inversions: f64,
    /// Van der Waals entre atomes non liés.
    pub van_der_waals: f64,
    /// Attraction et répulsion des charges.
    pub electrostatic: f64,
}

impl Energy {
    /// La somme, J.
    pub fn total(&self) -> f64 {
        self.bonds
            + self.angles
            + self.torsions
            + self.inversions
            + self.van_der_waals
            + self.electrostatic
    }
}

/// Énergie potentielle de la molécule telle qu'elle est placée.
pub fn energy(molecule: &Molecule) -> Energy {
    let field = Field::new(molecule);
    let positions = angstroms(molecule);
    let parts = field.evaluate(&positions, &mut vec![DVec3::ZERO; positions.len()]);
    Energy {
        bonds: parts[0] * KCAL_PER_MOL,
        angles: parts[1] * KCAL_PER_MOL,
        torsions: parts[2] * KCAL_PER_MOL,
        inversions: parts[3] * KCAL_PER_MOL,
        van_der_waals: parts[4] * KCAL_PER_MOL,
        electrostatic: parts[5] * KCAL_PER_MOL,
    }
}

/// Charges partielles des atomes de la molécule telle qu'elle est placée.
pub fn charges(molecule: &Molecule) -> Vec<f64> {
    Field::new(molecule).charges
}

pub(crate) fn angstroms(molecule: &Molecule) -> Vec<DVec3> {
    (molecule.atoms().iter())
        .map(|a| a.position / ANGSTROM)
        .collect()
}

/// Paramètres d'un type d'atome : rayon de liaison (Å), angle (degrés), distance (Å) et
/// profondeur (kcal/mol) de van der Waals, charge effective, barrières de torsion des
/// hybridations sp3 et sp2 (kcal/mol), électronégativité.
struct Kind {
    name: &'static str,
    r: f64,
    theta: f64,
    x: f64,
    d: f64,
    z: f64,
    v: f64,
    u: f64,
    chi: f64,
    /// Dureté, eV.
    hard: f64,
}

macro_rules! kinds {
    ($($name:literal $r:literal $theta:literal $x:literal $d:literal $z:literal $v:literal $u:literal $chi:literal $hard:literal;)*) => {
        &[$(Kind { name: $name, r: $r, theta: $theta, x: $x, d: $d, z: $z, v: $v, u: $u, chi: $chi, hard: $hard }),*]
    };
}

static KINDS: &[Kind] = kinds![
    "H_" 0.354 180.0 2.886 0.044 0.712 0.0 0.0 4.528 6.9452;
    "He4+4" 0.849 90.0 2.362 0.056 0.098 0.0 0.0 9.66 14.92;
    "Li" 1.336 180.0 2.451 0.025 1.026 0.0 2.0 3.006 2.386;
    "Be3+2" 1.074 109.47 2.745 0.085 1.565 0.0 2.0 4.877 4.443;
    "B_3" 0.838 109.47 4.083 0.18 1.755 0.0 2.0 5.11 4.75;
    "B_2" 0.828 120.0 4.083 0.18 1.755 0.0 2.0 5.11 4.75;
    "C_3" 0.757 109.47 3.851 0.105 1.912 2.119 2.0 5.343 5.063;
    "C_R" 0.729 120.0 3.851 0.105 1.912 0.0 2.0 5.343 5.063;
    "C_2" 0.732 120.0 3.851 0.105 1.912 0.0 2.0 5.343 5.063;
    "C_1" 0.706 180.0 3.851 0.105 1.912 0.0 2.0 5.343 5.063;
    "N_3" 0.7 106.7 3.66 0.069 2.544 0.45 2.0 6.899 5.88;
    "N_R" 0.699 120.0 3.66 0.069 2.544 0.0 2.0 6.899 5.88;
    "N_2" 0.685 111.2 3.66 0.069 2.544 0.0 2.0 6.899 5.88;
    "N_1" 0.656 180.0 3.66 0.069 2.544 0.0 2.0 6.899 5.88;
    "O_3" 0.658 104.51 3.5 0.06 2.3 0.018 2.0 8.741 6.682;
    "O_R" 0.68 110.0 3.5 0.06 2.3 0.0 2.0 8.741 6.682;
    "O_2" 0.634 120.0 3.5 0.06 2.3 0.0 2.0 8.741 6.682;
    "O_1" 0.639 180.0 3.5 0.06 2.3 0.0 2.0 8.741 6.682;
    "F_" 0.668 180.0 3.364 0.05 1.735 0.0 2.0 10.874 7.474;
    "Ne4+4" 0.92 90.0 3.243 0.042 0.194 0.0 2.0 11.04 10.55;
    "Na" 1.539 180.0 2.983 0.03 1.081 0.0 1.25 2.843 2.296;
    "Mg3+2" 1.421 109.47 3.021 0.111 1.787 0.0 1.25 3.951 3.693;
    "Al3" 1.244 109.47 4.499 0.505 1.792 0.0 1.25 4.06 3.59;
    "Si3" 1.117 109.47 4.295 0.402 2.323 1.225 1.25 4.168 3.487;
    "P_3+3" 1.101 93.8 4.147 0.305 2.863 2.4 1.25 5.463 4.0;
    "P_3+5" 1.056 109.47 4.147 0.305 2.863 2.4 1.25 5.463 4.0;
    "S_3+2" 1.064 92.1 4.035 0.274 2.703 0.484 1.25 6.928 4.486;
    "S_3+4" 1.049 103.2 4.035 0.274 2.703 0.484 1.25 6.928 4.486;
    "S_3+6" 1.027 109.47 4.035 0.274 2.703 0.484 1.25 6.928 4.486;
    "S_2" 0.854 120.0 4.035 0.274 2.703 0.0 1.25 6.928 4.486;
    "Cl" 1.044 180.0 3.947 0.227 2.348 0.0 1.25 8.564 4.946;
    "Ar4+4" 1.032 90.0 3.868 0.185 0.3 0.0 1.25 9.465 6.355;
    "K_" 1.953 180.0 3.812 0.035 1.165 0.0 0.7 2.421 1.92;
    "Ca6+2" 1.761 90.0 3.399 0.238 2.141 0.0 0.7 3.231 2.88;
    "Br" 1.192 180.0 4.189 0.251 2.519 0.0 0.7 7.79 4.425;
    "Kr4+4" 1.147 90.0 4.141 0.22 0.452 0.0 0.7 8.505 5.715;
    "I_" 1.382 180.0 4.5 0.339 2.65 0.0 0.2 6.822 3.762;
    "Xe4+4" 1.267 90.0 4.404 0.332 0.556 0.0 0.2 7.595 4.975;
    "Sc3+3" 1.513 109.47 3.295 0.019 2.592 0.0 0.7 3.395 3.08;
    "Ti3+4" 1.412 109.47 3.175 0.017 2.659 0.0 0.7 3.47 3.38;
    "Ti6+4" 1.412 90.0 3.175 0.017 2.659 0.0 0.7 3.47 3.38;
    "V_3+5" 1.402 109.47 3.144 0.016 2.679 0.0 0.7 3.65 3.41;
    "Cr6+3" 1.345 90.0 3.023 0.015 2.463 0.0 0.7 3.415 3.865;
    "Mn6+2" 1.382 90.0 2.961 0.013 2.43 0.0 0.7 3.325 4.105;
    "Fe3+2" 1.27 109.47 2.912 0.013 2.43 0.0 0.7 3.76 4.14;
    "Fe6+2" 1.335 90.0 2.912 0.013 2.43 0.0 0.7 3.76 4.14;
    "Co6+3" 1.241 90.0 2.872 0.014 2.43 0.0 0.7 4.105 4.175;
    "Ni4+2" 1.164 90.0 2.834 0.015 2.43 0.0 0.7 4.465 4.205;
    "Cu3+1" 1.302 109.47 3.495 0.005 1.756 0.0 0.7 4.2 4.22;
    "Zn3+2" 1.193 109.47 2.763 0.124 1.308 0.0 0.7 5.106 4.285;
    "Ge3" 1.197 109.47 4.28 0.379 2.789 0.701 0.7 4.051 3.438;
    "As3+3" 1.211 92.1 4.23 0.309 2.864 1.5 0.7 5.188 3.809;
    "Se3+2" 1.19 90.6 4.205 0.291 2.764 0.335 0.7 6.428 4.131;
    "Zr3+4" 1.564 109.47 3.124 0.069 3.667 0.0 0.2 3.4 3.55;
    "Mo6+6" 1.467 90.0 3.052 0.056 3.4 0.0 0.2 3.465 3.755;
    "Mo3+6" 1.484 109.47 3.052 0.056 3.4 0.0 0.2 3.465 3.755;
    "Pd4+2" 1.338 90.0 2.899 0.048 3.21 0.0 0.2 4.32 4.0;
    "Ag1+1" 1.386 180.0 3.148 0.036 1.956 0.0 0.2 4.436 3.134;
    "Sn3" 1.398 109.47 4.392 0.567 2.961 0.199 0.2 3.987 3.124;
    "W_6+6" 1.392 90.0 3.069 0.067 3.7 0.0 0.1 4.63 3.31;
    "W_3+4" 1.526 109.47 3.069 0.067 3.7 0.0 0.1 4.63 3.31;
    "Pt4+2" 1.364 90.0 2.754 0.08 3.382 0.0 0.1 4.79 4.43;
    "Au4+3" 1.262 90.0 3.293 0.039 2.625 0.0 0.1 4.894 2.586;
    "Pb3" 1.459 109.47 4.297 0.663 2.846 0.1 0.1 3.9 3.53;
];

fn kind(name: &str) -> &'static Kind {
    (KINDS.iter().find(|k| k.name == name)).expect("type UFF dans la table")
}

/// Géométrie autour d'un atome.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Shape {
    Linear,
    Trigonal,
    Tetrahedral,
    /// Plan carré ou octaèdre : angles droits.
    Octahedral,
    /// Cinq ou six doublets autour d'un non-métal : angles fixés voisin par voisin.
    Expanded,
}

/// Les six atomes de chaque cycle aromatique : un cycle de six carbones ou azotes, où
/// chacun porte une liaison double et deux au moins de ces doubles sont dans le cycle.
fn aromatic_bonds(molecule: &Molecule) -> Vec<(usize, usize)> {
    fn walk(molecule: &Molecule, path: &mut Vec<usize>, found: &mut Vec<(usize, usize)>) {
        let last = path[path.len() - 1];
        for (next, _) in molecule.neighbours(last) {
            if path.len() == 6 && next == path[0] {
                let edges: Vec<(usize, usize)> =
                    (0..6).map(|i| (path[i], path[(i + 1) % 6])).collect();
                let doubles = edges
                    .iter()
                    .filter(|&&(a, b)| molecule.neighbours(a).any(|(n, o)| n == b && o == 2))
                    .count();
                if doubles >= 2 {
                    found.extend(edges);
                }
            } else if path.len() < 6 && next > path[0] && !path.contains(&next) {
                path.push(next);
                walk(molecule, path, found);
                path.pop();
            }
        }
    }
    let mut found = Vec::new();
    for start in 0..molecule.atoms().len() {
        let fits = |i: usize| {
            matches!(molecule.atoms()[i].element.symbol, "C" | "N")
                && molecule.neighbours(i).filter(|&(_, o)| o == 2).count() == 1
        };
        if fits(start) {
            let mut here = Vec::new();
            walk(molecule, &mut vec![start], &mut here);
            found.extend(
                here.chunks(6)
                    .filter(|r| r.iter().all(|e| fits(e.0)))
                    .flatten(),
            );
        }
    }
    found
}

/// Type UFF et géométrie de chaque atome, d'après ses liaisons et ses doublets.
fn typed(molecule: &Molecule, aromatic: &[(usize, usize)]) -> Vec<(&'static Kind, Shape)> {
    let atoms = molecule.atoms();
    let count = |i: usize, order: u32| molecule.neighbours(i).filter(|n| n.1 == order).count();
    (0..atoms.len())
        .map(|i| {
            let symbol = atoms[i].element.symbol;
            let used = molecule.used_valence(i);
            let near = molecule.neighbours(i).count();
            let ring = aromatic.iter().any(|&(a, _)| a == i);
            let sp = count(i, 3) > 0 || count(i, 2) > 1;
            let sp2 = count(i, 2) == 1;
            // Un doublet à côté d'une liaison double se conjugue avec elle.
            let conjugated = molecule
                .neighbours(i)
                .any(|(n, _)| matches!(atoms[n].element.symbol, "C" | "N") && count(n, 2) > 0);
            let domains = near as u32 + molecule.lone_pairs(i);
            if !atoms[i].element.metal && domains >= 5 && near >= 2 {
                let name = match symbol {
                    "P" => "P_3+5",
                    "S" if used > 4 => "S_3+6",
                    "S" => "S_3+4",
                    other => generic(other),
                };
                return (kind(name), Shape::Expanded);
            }
            if atoms[i].element.metal
                && !matches!(symbol, "Li" | "Be" | "Na" | "Mg" | "Al" | "K" | "Ca")
            {
                return metal_type(symbol, near);
            }
            let plain = match domains {
                _ if near >= 5 => Shape::Octahedral,
                0..=2 => Shape::Linear,
                3 => Shape::Trigonal,
                _ => Shape::Tetrahedral,
            };
            let (name, shape) = match symbol {
                "C" if ring => ("C_R", Shape::Trigonal),
                "C" if sp => ("C_1", Shape::Linear),
                "C" if sp2 => ("C_2", Shape::Trigonal),
                "C" => ("C_3", Shape::Tetrahedral),
                "N" if ring => ("N_R", Shape::Trigonal),
                "N" if sp => ("N_1", Shape::Linear),
                "N" if sp2 => ("N_2", Shape::Trigonal),
                "N" if conjugated => ("N_R", Shape::Trigonal),
                "N" => ("N_3", Shape::Tetrahedral),
                "O" if count(i, 3) > 0 => ("O_1", Shape::Linear),
                "O" if sp2 => ("O_2", Shape::Trigonal),
                "O" if conjugated && near == 2 => ("O_R", Shape::Trigonal),
                "O" => ("O_3", Shape::Tetrahedral),
                "B" if near >= 4 => ("B_3", Shape::Tetrahedral),
                "B" => ("B_2", plain),
                "P" if used > 3 => ("P_3+5", Shape::Tetrahedral),
                "P" => ("P_3+3", Shape::Tetrahedral),
                "S" if used > 4 => ("S_3+6", plain),
                "S" if used > 2 && near > 1 => ("S_3+4", plain),
                "S" if near == 1 && used == 2 => ("S_2", Shape::Trigonal),
                "S" => ("S_3+2", Shape::Tetrahedral),
                other => (generic(other), plain),
            };
            (kind(name), shape)
        })
        .collect()
}

/// Le type unique d'un élément qui n'en a qu'un.
fn generic(symbol: &str) -> &'static str {
    (KINDS.iter().map(|k| k.name))
        .find(|name| {
            let tail = &name[symbol.len().min(name.len())..];
            name.starts_with(symbol) && !tail.starts_with(char::is_lowercase)
        })
        .expect("type UFF pour chaque élément")
}

/// Métaux de transition et métaux lourds : le type et la forme suivent le nombre de
/// voisins ; Ni, Pd, Pt et Au à quatre voisins sont plans carrés.
fn metal_type(symbol: &str, near: usize) -> (&'static Kind, Shape) {
    let crowded = near >= 5;
    let name = match symbol {
        "Ti" if crowded => "Ti6+4",
        "Ti" => "Ti3+4",
        "Fe" if crowded => "Fe6+2",
        "Fe" => "Fe3+2",
        "Mo" if crowded => "Mo6+6",
        "Mo" => "Mo3+6",
        "W" if crowded => "W_6+6",
        "W" => "W_3+4",
        other => generic(other),
    };
    let square = matches!(symbol, "Ni" | "Pd" | "Pt" | "Au");
    let shape = match near {
        5.. => Shape::Octahedral,
        4 if square => Shape::Octahedral,
        4 => Shape::Tetrahedral,
        3 => Shape::Trigonal,
        _ => Shape::Linear,
    };
    (kind(name), shape)
}

/// Sommets d'une bipyramide trigonale ou d'un octaèdre occupés par des voisins : les
/// doublets prennent les places équatoriales de la première, deux places opposées du
/// second.
fn vertices(domains: u32, ligands: usize) -> Vec<DVec3> {
    let third = |k: u32| {
        let (sin, cos) = (f64::from(k) * std::f64::consts::TAU / 3.0).sin_cos();
        DVec3::new(cos, sin, 0.0)
    };
    let all = if domains == 5 {
        vec![DVec3::Z, DVec3::NEG_Z, third(0), third(1), third(2)]
    } else {
        // Les deux dernières places, opposées, vont d'abord aux doublets.
        vec![
            DVec3::X,
            DVec3::NEG_X,
            DVec3::Y,
            DVec3::NEG_Y,
            DVec3::Z,
            DVec3::NEG_Z,
        ]
    };
    all.into_iter().take(ligands).collect()
}

/// Pour chaque voisin, le sommet qui lui ressemble le plus : celui des rangements dont les
/// angles sont les plus proches des angles actuels.
fn assign(current: &[DVec3], ideal: &[DVec3]) -> Vec<DVec3> {
    fn walk(
        current: &[DVec3],
        ideal: &[DVec3],
        chosen: &mut Vec<usize>,
        cost: f64,
        best: &mut (f64, Vec<usize>),
    ) {
        let next = chosen.len();
        if next == current.len() {
            *best = (cost, chosen.clone());
            return;
        }
        for v in 0..ideal.len() {
            if chosen.contains(&v) {
                continue;
            }
            let extra: f64 = (chosen.iter().enumerate())
                .map(|(k, &w)| (current[next].dot(current[k]) - ideal[v].dot(ideal[w])).powi(2))
                .sum();
            if cost + extra < best.0 {
                chosen.push(v);
                walk(current, ideal, chosen, cost + extra, best);
                chosen.pop();
            }
        }
    }
    let mut best = (f64::INFINITY, Vec::new());
    walk(current, ideal, &mut Vec::new(), 0.0, &mut best);
    best.1.iter().map(|&v| ideal[v]).collect()
}

/// Longueur naturelle d'une liaison d'ordre `order` (Å) : rayons, correction de Pauling
/// pour les liaisons multiples, correction d'électronégativité.
fn rest_length(order: f64, i: &Kind, j: &Kind) -> f64 {
    let pauling = -0.1332 * (i.r + j.r) * order.ln();
    let polar = i.r * j.r * (i.chi.sqrt() - j.chi.sqrt()).powi(2) / (i.chi * i.r + j.chi * j.r);
    i.r + j.r + pauling - polar
}

/// Constante de Coulomb réduite de la table UFF.
const G: f64 = 332.06;

#[derive(Debug)]
struct Stretch {
    atoms: [usize; 2],
    rest: f64,
    stiffness: f64,
    /// Liaison de Morse : profondeur (kcal/mol) et raideur `α` (1/Å).
    morse: Option<[f64; 2]>,
}

/// Part gardée des charges induites : calée pour que l'eau porte la charge de l'oxygène
/// du modèle TIP3P (`−0,83`), ce qui donne aussi la liaison hydrogène du dimère.
const INDUCED: f64 = 0.84;

#[derive(Debug)]
struct Bend {
    atoms: [usize; 3],
    stiffness: f64,
    /// Coefficients de l'énergie en puissances de `cos θ`.
    series: [f64; 5],
    /// Formes linéaire, trigonale et octaédrique : une barrière empêche leurs voisins
    /// de se superposer.
    guard: bool,
}

#[derive(Debug)]
struct Twist {
    atoms: [usize; 4],
    barrier: f64,
    fold: u32,
    sign: f64,
}

#[derive(Debug)]
struct Flat {
    atoms: [usize; 4],
    stiffness: f64,
    c: [f64; 3],
}

/// La molécule traduite en termes d'énergie.
#[derive(Debug)]
pub(crate) struct Field {
    stretches: Vec<Stretch>,
    bends: Vec<Bend>,
    twists: Vec<Twist>,
    flats: Vec<Flat>,
    /// Paires à plus de deux liaisons l'une de l'autre : (i, j, distance, profondeur).
    pairs: Vec<(usize, usize, f64, f64)>,
    radii: Vec<f64>,
    /// Charges partielles, en charges élémentaires.
    charges: Vec<f64>,
}

impl Field {
    /// Les termes de la molécule telle qu'elle est placée.
    pub(crate) fn new(molecule: &Molecule) -> Self {
        Self::with(molecule, false)
    }

    /// `breakable` : liaisons de Morse, pour les réactions.
    pub(crate) fn with(molecule: &Molecule, breakable: bool) -> Self {
        let here = angstroms(molecule);
        let aromatic = aromatic_bonds(molecule);
        let types = typed(molecule, &aromatic);
        let atoms = molecule.atoms();
        let count = atoms.len();
        let order = |a: usize, b: usize| -> f64 {
            if aromatic.iter().any(|&e| e == (a, b) || e == (b, a)) {
                return 1.5;
            }
            let (_, given) = (molecule.neighbours(a).find(|n| n.0 == b)).expect("atomes liés");
            // Liaison amide : entre simple et double.
            let amide = |n: usize, c: usize| {
                types[n].0.name == "N_R"
                    && atoms[c].element.symbol == "C"
                    && (molecule.neighbours(c))
                        .any(|(o, m)| m == 2 && atoms[o].element.symbol == "O")
            };
            if given == 1 && (amide(a, b) || amide(b, a)) {
                1.41
            } else {
                f64::from(given)
            }
        };
        let near: Vec<Vec<usize>> = (0..count)
            .map(|i| molecule.neighbours(i).map(|n| n.0).collect())
            .collect();

        let stretches = (molecule.bonds().iter())
            .map(|bond| {
                let (i, j) = (types[bond.a].0, types[bond.b].0);
                let rest = rest_length(order(bond.a, bond.b), i, j);
                let stiffness = 2.0 * G * i.z * j.z / rest.powi(3);
                let morse = breakable.then(|| {
                    let (a, b) = (atoms[bond.a].element, atoms[bond.b].element);
                    let depth = bonds::dissociation(a, b, bond.order) / 4.184;
                    [depth, (stiffness / (2.0 * depth)).sqrt()]
                });
                Stretch {
                    atoms: [bond.a, bond.b],
                    rest,
                    stiffness,
                    morse,
                }
            })
            .collect();

        let bonded = |a: usize, b: usize| near[a].contains(&b);
        // Angle d'un sommet plan dans un petit cycle (ou à côté), en degrés.
        let strained = |i: usize, j: usize, k: usize| -> Option<f64> {
            let third = |a: usize| near[j].iter().any(|&o| o != a && bonded(a, o));
            let fourth = |a: usize| {
                near[j]
                    .iter()
                    .any(|&o| o != a && near[a].iter().any(|&p| p != j && bonded(p, o)))
            };
            if bonded(i, k) {
                Some(60.0)
            } else if third(i) || third(k) {
                Some(150.0)
            } else if near[i].iter().any(|&p| p != j && bonded(p, k)) {
                Some(90.0)
            } else if fourth(i) || fourth(k) {
                Some(135.0)
            } else {
                None
            }
        };
        let mut bends = Vec::new();
        for (j, (centre, shape)) in types.iter().enumerate() {
            let targets = (*shape == Shape::Expanded).then(|| {
                let domains = near[j].len() as u32 + molecule.lone_pairs(j);
                let current: Vec<DVec3> = (near[j].iter())
                    .map(|&n| (here[n] - here[j]).normalize_or_zero())
                    .collect();
                assign(&current, &vertices(domains.min(6), current.len()))
            });
            for (a, &i) in near[j].iter().enumerate() {
                for (b, &k) in near[j].iter().enumerate().skip(a + 1) {
                    let ring = (*shape == Shape::Trigonal)
                        .then(|| strained(i, j, k))
                        .flatten();
                    let (cos0, sin0) = if let Some(targets) = &targets {
                        let cos = targets[a].dot(targets[b]).clamp(-1.0, 1.0);
                        (cos, (1.0 - cos * cos).sqrt())
                    } else {
                        let angle = ring.unwrap_or(centre.theta);
                        let (sin, cos) = angle.to_radians().sin_cos();
                        (cos, sin)
                    };
                    let r12 = rest_length(order(i, j), types[i].0, centre);
                    let r23 = rest_length(order(j, k), centre, types[k].0);
                    let r13 = (r12 * r12 + r23 * r23 - 2.0 * r12 * r23 * cos0).sqrt();
                    let inner = 3.0 * r12 * r23 * (1.0 - cos0 * cos0) - r13 * r13 * cos0;
                    let stiffness = 2.0 * G * types[i].0.z * types[k].0.z / r13.powi(5) * inner;
                    let c2 = 1.0 / (4.0 * (sin0 * sin0).max(1e-8));
                    let c1 = -4.0 * c2 * cos0;
                    let c0 = c2 * (2.0 * cos0 * cos0 + 1.0);
                    let general = ([c0 - c2, c1, 2.0 * c2, 0.0, 0.0], false);
                    let (series, guard) = match shape {
                        _ if ring.is_some() => general,
                        Shape::Tetrahedral => general,
                        // 1 + cos θ
                        Shape::Linear => ([1.0, 1.0, 0.0, 0.0, 0.0], true),
                        // (1 − cos 3θ) / 9
                        Shape::Trigonal => ([1.0 / 9.0, 3.0 / 9.0, 0.0, -4.0 / 9.0, 0.0], true),
                        // (1 − cos 4θ) / 16
                        Shape::Octahedral => ([0.0, 0.0, 0.5, 0.0, -0.5], true),
                        Shape::Expanded if cos0 < -0.99 => ([1.0, 1.0, 0.0, 0.0, 0.0], false),
                        // (cos θ − cos θ0)² / 2 sin² θ0
                        Shape::Expanded => {
                            let k = 0.5 / (sin0 * sin0);
                            ([k * cos0 * cos0, -2.0 * k * cos0, k, 0.0, 0.0], false)
                        }
                    };
                    bends.push(Bend {
                        atoms: [i, j, k],
                        stiffness,
                        series,
                        guard,
                    });
                }
            }
        }

        let mut twists = Vec::new();
        for bond in molecule.bonds() {
            let (j, k) = (bond.a, bond.b);
            let flat = |a: usize| types[a].1 == Shape::Trigonal;
            let twisting = |a: usize| flat(a) || types[a].1 == Shape::Tetrahedral;
            if !twisting(j) || !twisting(k) {
                continue;
            }
            let ends: Vec<(usize, usize)> = (near[j].iter().filter(|&&i| i != k))
                .flat_map(|&i| {
                    near[k]
                        .iter()
                        .filter(move |&&l| l != j && l != i)
                        .map(move |&l| (i, l))
                })
                .collect();
            let share = ends.len() as f64;
            for (i, l) in ends {
                let group6 = |a: usize| matches!(atoms[a].element.symbol, "O" | "S");
                let joined = order(j, k);
                let conjugate =
                    |a: &Kind, b: &Kind| 5.0 * (a.u * b.u).sqrt() * (1.0 + 4.18 * joined.ln());
                let (mut barrier, mut fold, mut sign) = (1.0, 6, 1.0);
                if !flat(j) && !flat(k) {
                    (barrier, fold, sign) = ((types[j].0.v * types[k].0.v).sqrt(), 3, -1.0);
                    if joined == 1.0 && group6(j) && group6(k) {
                        let own = |a: usize| -> f64 {
                            if atoms[a].element.symbol == "O" {
                                2.0
                            } else {
                                6.8
                            }
                        };
                        (barrier, fold) = ((own(j) * own(k)).sqrt(), 2);
                    }
                } else if flat(j) && flat(k) {
                    (barrier, fold) = (conjugate(types[j].0, types[k].0), 2);
                } else if joined == 1.0 {
                    let (bent, plane) = if flat(j) { (k, j) } else { (j, k) };
                    if group6(bent) && !group6(plane) {
                        (barrier, fold, sign) = (conjugate(types[j].0, types[k].0), 2, -1.0);
                    } else if flat(i) || flat(l) {
                        (barrier, fold, sign) = (2.0, 3, -1.0);
                    }
                }
                twists.push(Twist {
                    atoms: [i, j, k, l],
                    barrier: barrier / share,
                    fold,
                    sign,
                });
            }
        }

        let mut flats = Vec::new();
        for (j, (_, shape)) in types.iter().enumerate() {
            let symbol = atoms[j].element.symbol;
            let planar = matches!(symbol, "C" | "N" | "O") && *shape == Shape::Trigonal;
            if near[j].len() != 3 || !(planar || symbol == "P") {
                continue;
            }
            let (stiffness, c) = if symbol == "P" {
                let w = 84.4339f64.to_radians();
                let c1 = -4.0 * w.cos();
                let c0 = -(c1 * w.cos() + (2.0 * w).cos());
                (22.0 / (c0 + c1 + 1.0) / 3.0, [c0, c1, 1.0])
            } else {
                let carbonyl = symbol == "C" && near[j].iter().any(|&n| types[n].0.name == "O_2");
                let k = if carbonyl { 50.0 } else { 6.0 };
                (k / 3.0, [1.0, -1.0, 0.0])
            };
            let [a, b, d] = [near[j][0], near[j][1], near[j][2]];
            for (i, k, l) in [(a, b, d), (a, d, b), (b, d, a)] {
                flats.push(Flat {
                    atoms: [i, j, k, l],
                    stiffness,
                    c,
                });
            }
        }

        let parameters: Vec<(f64, f64)> = types.iter().map(|t| (t.0.chi, t.0.hard)).collect();
        let mut charges = equilibrate(molecule, &parameters, &here);
        // La charge formelle d'un ion reste entière.
        for (q, atom) in charges.iter_mut().zip(atoms) {
            let formal = f64::from(atom.charge);
            *q = formal + INDUCED * (*q - formal);
        }
        let mut pairs = Vec::new();
        for i in 0..count {
            // Nombre de liaisons depuis `i`, jusqu'à deux.
            let mut steps = vec![u32::MAX; count];
            steps[i] = 0;
            let mut queue = VecDeque::from([i]);
            while let Some(a) = queue.pop_front() {
                for &b in &near[a] {
                    if steps[b] > steps[a] + 1 && steps[a] < 2 {
                        steps[b] = steps[a] + 1;
                        queue.push_back(b);
                    }
                }
            }
            for j in (i + 1..count).filter(|&j| steps[j] == u32::MAX) {
                let (a, b) = (types[i].0, types[j].0);
                pairs.push((i, j, (a.x * b.x).sqrt(), (a.d * b.d).sqrt()));
            }
        }

        Self {
            stretches,
            bends,
            twists,
            flats,
            pairs,
            radii: types.iter().map(|t| t.0.r).collect(),
            charges,
        }
    }

    /// Longueur (Å) où une liaison de Morse cède : `α (r − r0) = 3`.
    pub(crate) fn breaking_length(&self, a: usize, b: usize) -> Option<f64> {
        (self.stretches.iter())
            .find(|s| s.atoms == [a, b] || s.atoms == [b, a])
            .and_then(|s| s.morse.map(|[_, alpha]| s.rest + 3.0 / alpha))
    }

    /// Rayon de liaison de l'atome, Å.
    pub(crate) fn reach(&self, atom: usize) -> f64 {
        self.radii[atom]
    }

    /// Énergie par terme (kcal/mol) et gradient (kcal/mol/Å) ; positions en Å.
    pub(crate) fn evaluate(&self, at: &[DVec3], gradient: &mut [DVec3]) -> [f64; 6] {
        gradient.fill(DVec3::ZERO);
        let mut parts = [0.0; 6];
        for term in &self.stretches {
            let [i, j] = term.atoms;
            let d = at[i] - at[j];
            let length = d.length();
            let extra = length - term.rest;
            let (value, slope) = match term.morse {
                Some([depth, alpha]) => {
                    let fall = (-alpha * extra).exp();
                    let gap = 1.0 - fall;
                    (depth * gap * gap, 2.0 * depth * alpha * gap * fall)
                }
                None => (0.5 * term.stiffness * extra * extra, term.stiffness * extra),
            };
            parts[0] += value;
            let pull = d * (slope / length.max(1e-9));
            gradient[i] += pull;
            gradient[j] -= pull;
        }
        for term in &self.bends {
            let [i, j, k] = term.atoms;
            let (cos, grads) = cos_angle(at[i] - at[j], at[k] - at[j]);
            let [c0, c1, c2, c3, c4] = term.series;
            let mut value = term.stiffness * (c0 + cos * (c1 + cos * (c2 + cos * (c3 + cos * c4))));
            let mut slope =
                term.stiffness * (c1 + cos * (2.0 * c2 + cos * (3.0 * c3 + cos * 4.0 * c4)));
            // En dessous de 60 degrés. Ces formes ont aussi un minimum à 0, faux :
            // deux voisins superposés. Terme propre à ce code, nul et de pente nulle au
            // seuil.
            if term.guard && cos > 0.5 {
                let over = cos - 0.5;
                value += 4.0 * term.stiffness * over * over;
                slope += 8.0 * term.stiffness * over;
            }
            parts[1] += value;
            gradient[i] += slope * grads[0];
            gradient[k] += slope * grads[1];
            gradient[j] -= slope * (grads[0] + grads[1]);
        }
        for term in &self.twists {
            let [i, j, k, l] = term.atoms;
            let Some((cos, grads)) = cos_torsion([at[i], at[j], at[k], at[l]]) else {
                continue;
            };
            let (wave, slope) = chebyshev(term.fold, cos);
            parts[2] += 0.5 * term.barrier * (1.0 - term.sign * wave);
            let slope = -0.5 * term.barrier * term.sign * slope;
            for (atom, grad) in term.atoms.into_iter().zip(grads) {
                gradient[atom] += slope * grad;
            }
        }
        for term in &self.flats {
            let [i, j, k, l] = term.atoms;
            let Some((cos, grads)) = cos_normal([at[i], at[j], at[k], at[l]]) else {
                continue;
            };
            let sin = (1.0 - cos * cos).max(0.0).sqrt();
            let [c0, c1, c2] = term.c;
            parts[3] += term.stiffness * (c0 + c1 * sin + c2 * (2.0 * sin * sin - 1.0));
            let slope = term.stiffness * (c1 + 4.0 * c2 * sin) * (-cos / sin.max(1e-8));
            for (atom, grad) in term.atoms.into_iter().zip(grads) {
                gradient[atom] += slope * grad;
            }
        }
        for &(i, j, far, depth) in &self.pairs {
            let d = at[i] - at[j];
            let squared = d.length_squared().max(1e-4);
            let six = (far * far / squared).powi(3);
            parts[4] += depth * (six * six - 2.0 * six);
            let push = d * (12.0 * depth * (six - six * six) / squared);
            gradient[i] += push;
            gradient[j] -= push;
            // Charges écrantées sur 0,5 Å.
            let product = G * self.charges[i] * self.charges[j];
            let softened = squared + 0.25;
            let value = product / softened.sqrt();
            parts[5] += value;
            let pull = d * (-value / softened);
            gradient[i] += pull;
            gradient[j] -= pull;
        }
        parts
    }
}

/// Cosinus de l'angle entre `u` et `v`, et son gradient par rapport à chacun.
fn cos_angle(u: DVec3, v: DVec3) -> (f64, [DVec3; 2]) {
    let (a, b) = (u.length().max(1e-9), v.length().max(1e-9));
    let (u, v) = (u / a, v / b);
    let cos = u.dot(v).clamp(-1.0, 1.0);
    (cos, [(v - cos * u) / a, (u - cos * v) / b])
}

/// Cosinus de l'angle de torsion i-j-k-l et son gradient ; rien si trois sont alignés.
fn cos_torsion([i, j, k, l]: [DVec3; 4]) -> Option<(f64, [DVec3; 4])> {
    let (r1, r2, r3, r4) = (i - j, k - j, j - k, l - k);
    let (t1, t2) = (r1.cross(r2), r3.cross(r4));
    if t1.length_squared() < 1e-10 || t2.length_squared() < 1e-10 {
        return None;
    }
    let (cos, [a, b]) = cos_angle(t1, t2);
    let (gi, gl) = (r2.cross(a), b.cross(r3));
    let gj = -r2.cross(a) - a.cross(r1) + r4.cross(b);
    let gk = a.cross(r1) - r4.cross(b) - b.cross(r3);
    Some((cos, [gi, gj, gk, gl]))
}

/// Cosinus de l'angle entre la liaison j-l et la normale au plan i-j-k, et son gradient.
fn cos_normal([i, j, k, l]: [DVec3; 4]) -> Option<(f64, [DVec3; 4])> {
    let (r1, r2) = (i - j, k - j);
    let normal = r1.cross(r2);
    if normal.length_squared() < 1e-10 {
        return None;
    }
    let (cos, [a, e]) = cos_angle(normal, l - j);
    let (gi, gk) = (r2.cross(a), a.cross(r1));
    Some((cos, [gi, -(gi + gk + e), gk, e]))
}

/// `cos nφ` en fonction de `cos φ` (polynôme de Tchebychev) et sa dérivée.
fn chebyshev(n: u32, x: f64) -> (f64, f64) {
    let (mut before, mut here) = (1.0, x);
    let (mut slope_before, mut slope) = (0.0, 1.0);
    for _ in 1..n {
        (before, here, slope_before, slope) = (
            here,
            2.0 * x * here - before,
            slope,
            2.0 * here + 2.0 * x * slope - slope_before,
        );
    }
    (here, slope)
}
