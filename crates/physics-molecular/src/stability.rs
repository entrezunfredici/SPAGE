//! La molécule tient-elle ? Forme, électrons, chaleur de formation, ce que sa
//! décomposition libérerait, et la température que sa liaison la plus faible supporte.

use crate::bonds::dissociation;
use crate::joback;
use crate::{Molecule, frequencies};

/// Constante des gaz, J/(mol·K).
pub(crate) const GAS: f64 = 8.314_462_618;
/// Fréquence d'essai d'une rupture de liaison, s⁻¹ : ordre de grandeur usuel.
const ATTEMPT: f64 = 1e15;
/// Durée que la liaison doit tenir, s.
const HOLD: f64 = 3600.0;
/// Énergie de décomposition au-delà de laquelle le corps est tenu pour explosif, J/kg.
const EXPLOSIVE: f64 = 3.0e6;

/// Ce qu'on pense de la molécule.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Verdict {
    /// Tient à la température ambiante et au-delà.
    Stable,
    /// Se décompose à une température modérée.
    Fragile,
    /// Tient, mais sa décomposition libère beaucoup d'énergie.
    Explosive,
    /// Des électrons seuls : elle réagit au premier contact.
    Radical,
    /// Ne tient pas : forme instable ou liaison trop faible.
    Unstable,
}

/// L'analyse d'une molécule au repos.
#[derive(Debug, Clone, Copy)]
pub struct Stability {
    /// Le jugement.
    pub verdict: Verdict,
    /// Enthalpie de formation du gaz, J/mol ; aucune pour un ion ou un métal.
    pub formation: Option<f64>,
    /// Énergie libérée en se décomposant en corps simples et oxydes, J/kg ; négative si
    /// la décomposition en absorbe.
    pub release: f64,
    /// Énergie de la liaison la plus faible, J/mol ; aucune sans liaison.
    pub weakest: Option<f64>,
    /// Température où cette liaison cède en une heure, K.
    pub holds_until: Option<f64>,
}

/// La température (K) où une liaison d'énergie `energy` (J/mol) cède en une heure :
/// loi d'Arrhenius, `k = A exp(−D/RT)`.
pub fn breaking_temperature(energy: f64) -> f64 {
    energy / (GAS * (ATTEMPT * HOLD).ln())
}

/// Liaisons d'un cycle de trois ou quatre atomes : tension en J/mol par cycle.
fn strain(molecule: &Molecule) -> (f64, Vec<(usize, usize)>) {
    let near = |a: usize, b: usize| molecule.neighbours(a).any(|n| n.0 == b);
    let count = molecule.atoms().len();
    let (mut total, mut bonds) = (0.0, Vec::new());
    for a in 0..count {
        for (b, _) in molecule.neighbours(a) {
            for (c, _) in molecule.neighbours(b) {
                if c == a {
                    continue;
                }
                // Chaque cycle compté une fois : `a` est son plus petit numéro.
                if near(c, a) && a < b && b < c {
                    total += 115e3;
                    bonds.extend([(a, b), (b, c), (c, a)]);
                }
                for (d, _) in molecule.neighbours(c) {
                    if d != a && d != b && near(d, a) && a < b && a < c && a < d && b < d {
                        total += 110e3;
                        bonds.extend([(a, b), (b, c), (c, d), (d, a)]);
                    }
                }
            }
        }
    }
    (total, bonds)
}

/// Enthalpie de formation gazeuse : Joback pour les organiques qu'il couvre, sinon les
/// énergies de liaison. J/mol.
pub(crate) fn formation(molecule: &Molecule) -> Option<f64> {
    let atoms = molecule.atoms();
    let metal = atoms.iter().any(|a| a.element.metal);
    let ion = molecule
        .fragments()
        .iter()
        .any(|f| f.iter().map(|&i| atoms[i].charge).sum::<i32>() != 0);
    if metal || ion || atoms.is_empty() {
        return None;
    }
    if let Some(value) = crate::material::measured_formation(molecule) {
        return Some(value);
    }
    let (strained, _) = strain(molecule);
    if strained == 0.0
        && let Some(estimate) = joback::estimate(molecule)
    {
        return Some(estimate.formation);
    }
    let parts: f64 = atoms.iter().map(|a| a.element.atomization).sum();
    let held: f64 = (molecule.bonds().iter())
        .map(|b| dissociation(atoms[b.a].element, atoms[b.b].element, b.order))
        .sum();
    // Résonance : cycles aromatiques, et charges séparées (nitro, CO, ozone).
    let doubles = |i: usize| molecule.neighbours(i).filter(|n| n.1 == 2).count();
    let aromatic = molecule
        .bonds()
        .iter()
        .filter(|b| molecule.in_ring(b.a, b.b) && doubles(b.a) == 1 && doubles(b.b) == 1)
        .count();
    let rings = (aromatic / 6) as f64;
    let pairs = atoms.iter().filter(|a| a.charge > 0).count() as f64;
    Some(1e3 * (parts - held - 150.0 * rings - 80.0 * pairs) + strained)
}

/// Enthalpie (J/mol) des produits les plus stables faits des atomes de la molécule : sans
/// autre oxygène que le sien.
fn products(molecule: &Molecule) -> f64 {
    let count = |s: &str| {
        (molecule.atoms().iter())
            .filter(|a| a.element.symbol == s)
            .count() as f64
    };
    let mut oxygen = count("O");
    let mut hydrogen = count("H");
    let mut total = 0.0;
    // Les métaux et le silicium prennent l'oxygène les premiers : (élément, oxygènes par
    // atome, enthalpie de l'oxyde par atome, kJ/mol).
    let oxides = [
        ("Mg", 1.0, -601.6),
        ("Al", 1.5, -837.9),
        ("Si", 2.0, -910.9),
        ("B", 1.5, -636.8),
        ("Ti", 2.0, -944.0),
        ("Li", 0.5, -299.0),
        ("Na", 0.5, -207.1),
        ("Fe", 1.5, -412.1),
        ("Zn", 1.0, -350.5),
        ("Cu", 1.0, -157.3),
        ("P", 2.5, -752.0),
    ];
    for (symbol, needs, enthalpy) in oxides {
        let burnt = count(symbol).min(oxygen / needs);
        oxygen -= burnt * needs;
        total += burnt * enthalpy;
    }
    for (halogen, enthalpy) in [("F", -273.3), ("Cl", -92.3), ("Br", -36.3)] {
        let acid = count(halogen).min(hydrogen);
        hydrogen -= acid;
        total += acid * enthalpy;
    }
    let water = (hydrogen / 2.0).min(oxygen);
    oxygen -= water;
    total += water * -241.8;
    let monoxide = count("C").min(oxygen);
    oxygen -= monoxide;
    let dioxide = monoxide.min(oxygen);
    oxygen -= dioxide;
    total += (monoxide - dioxide) * -110.5 + dioxide * -393.5;
    let sulfur = count("S").min(oxygen / 2.0);
    total += sulfur * -296.8;
    1e3 * total
}

/// Analyse la molécule, supposée au repos (voir [`crate::relax`]).
pub fn analyse(molecule: &Molecule) -> Stability {
    let atoms = molecule.atoms();
    let formation = formation(molecule);
    let release = formation.map_or(0.0, |f| {
        (f - products(molecule)) / (molecule.mass() * crate::AVOGADRO)
    });
    let (_, ringed) = strain(molecule);
    let metals = atoms.iter().any(|a| a.element.metal);
    let weakest = (molecule.bonds().iter())
        .map(|b| {
            let energy = dissociation(atoms[b.a].element, atoms[b.b].element, b.order);
            let tense = ringed
                .iter()
                .any(|&(x, y)| (x, y) == (b.a, b.b) || (y, x) == (b.a, b.b));
            1e3 * (energy - if tense { 80.0 } else { 0.0 })
        })
        .reduce(f64::min);
    // Une liaison métallique ou ionique ne se compare pas à une liaison isolée.
    let holds_until = weakest.filter(|_| !metals).map(breaking_temperature);
    let crooked = frequencies(molecule).first().is_some_and(|&w| w < -50.0);
    let verdict = if molecule.unpaired() > 0 {
        Verdict::Radical
    } else if crooked || holds_until.is_some_and(|t| t < 293.0) {
        Verdict::Unstable
    } else if release > EXPLOSIVE {
        Verdict::Explosive
    } else if holds_until.is_some_and(|t| t < 450.0) {
        Verdict::Fragile
    } else {
        Verdict::Stable
    };
    Stability {
        verdict,
        formation,
        release,
        weakest,
        holds_until,
    }
}
