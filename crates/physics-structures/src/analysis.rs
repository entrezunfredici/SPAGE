//! Efforts dans les liaisons : méthode des raideurs sur des pièces rigides.
//!
//! Chaque pièce a six petits déplacements, chaque liaison réunit deux pièces (ou
//! une pièce et le sol) par une raideur proportionnelle à sa section. Les efforts
//! sont **exacts** quand la structure est un arbre : la statique les fixe alors.
//! Avec des boucles ou plusieurs appuis, leur répartition dépend des raideurs et
//! n'est qu'approchée.

use std::cmp::Ordering;

use engine_core::DVec3;

use crate::Strength;

/// Charge appliquée à une pièce, inertie comprise.
#[derive(Debug, Clone, Copy)]
pub struct Load {
    /// Centre de masse de la pièce.
    pub center: DVec3,
    /// Force totale en N.
    pub force: DVec3,
    /// Moment autour du centre, en N·m.
    pub moment: DVec3,
}

/// Section de contact fixée.
#[derive(Debug, Clone, Copy)]
pub struct Link {
    /// Rang de la première pièce.
    pub a: usize,
    /// Rang de la seconde ; `None` pour le sol.
    pub b: Option<usize>,
    /// Centre de la section.
    pub center: DVec3,
    /// Deux directions dans la section, puis la normale de `a` vers `b`.
    pub axes: [DVec3; 3],
    /// Demi-largeurs de la section selon les deux premières directions, en m.
    pub half: [f64; 2],
}

/// Efforts transmis par une liaison.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Effort {
    /// Effort normal en N, positif en traction.
    pub normal: f64,
    /// Effort tranchant en N.
    pub shear: f64,
    /// Moments de flexion autour des deux directions de la section, en N·m.
    pub bending: [f64; 2],
    /// Moment de torsion en N·m.
    pub torsion: f64,
    /// Force exercée sur la première pièce, dans le monde.
    pub force: DVec3,
    /// Moment correspondant au centre de la section.
    pub moment: DVec3,
}

/// Plus petite demi-largeur de section retenue : 5 mm.
const SMALLEST: f64 = 5e-3;

/// Rapport entre la contrainte la plus défavorable et la résistance ; au-delà de
/// 1 la liaison cède. Section rectangulaire, formules de résistance des matériaux.
pub fn utilization(effort: &Effort, half: [f64; 2], strength: &Strength) -> f64 {
    let [u, v] = half.map(|h| 2.0 * h.max(SMALLEST));
    let area = u * v;
    // Modules de flexion : autour de la première direction, la contrainte varie
    // selon la seconde.
    let bending =
        effort.bending[0].abs() * 6.0 / (u * v * v) + effort.bending[1].abs() * 6.0 / (v * u * u);
    let stretched = (effort.normal / area + bending).max(0.0);
    let squeezed = (-effort.normal / area + bending).max(0.0);
    let (narrow, wide) = (u.min(v), u.max(v));
    let sheared =
        1.5 * effort.shear / area + effort.torsion.abs() / (0.208 * narrow * narrow * wide);
    let ratio = |stress: f64, limit: f64| {
        if stress <= 0.0 {
            0.0
        } else {
            stress / limit.max(f64::MIN_POSITIVE)
        }
    };
    ratio(stretched, strength.tension)
        .max(ratio(squeezed, strength.compression))
        .max(ratio(sheared, strength.shear))
}

type Block = [[f64; 12]; 6];

/// Raideurs d'une liaison : translation, puis rotation selon ses axes.
fn stiffness(link: &Link) -> (f64, [f64; 3]) {
    let [hu, hv] = link.half.map(|h| h.max(SMALLEST));
    let area = 4.0 * hu * hv;
    // Moments quadratiques d'un rectangle.
    let (about_u, about_v) = (area * hv * hv / 3.0, area * hu * hu / 3.0);
    (area, [about_u, about_v, about_u + about_v])
}

/// Matrice qui donne le déplacement relatif (translation puis rotation) à partir
/// des inconnues `(d_a, θ_a, d_b, θ_b)`.
fn relative(link: &Link, loads: &[Load]) -> Block {
    let mut block = [[0.0; 12]; 6];
    let mut add = |part: Option<usize>, offset: usize, sign: f64| {
        let Some(part) = part else {
            return;
        };
        let arm = link.center - loads[part].center;
        // d + θ × r = d - [r]× θ.
        let cross = [
            [0.0, -arm.z, arm.y],
            [arm.z, 0.0, -arm.x],
            [-arm.y, arm.x, 0.0],
        ];
        for row in 0..3 {
            block[row][offset + row] += sign;
            for column in 0..3 {
                block[row][offset + 3 + column] -= sign * cross[row][column];
            }
            block[3 + row][offset + 3 + row] += sign;
        }
    };
    add(Some(link.a), 0, -1.0);
    add(link.b, 6, 1.0);
    block
}

/// Élimination de Gauss à pivot partiel, gardée pour d'autres seconds membres. Seulement
/// les termes non nuls : une pièce ne touche que ses voisines, et relire tous les zéros
/// d'un bâti de 60 pièces prenait un quart du pas de la machine à soupapes.
#[derive(Debug)]
struct Factored {
    /// Ce dont la matrice dépend (bits des centres et des liaisons) : une
    /// factorisation ne sert qu'à l'identique.
    key: Vec<u64>,
    /// Sous la diagonale, par colonne : ligne et multiplicateur.
    lower: Vec<Vec<(usize, f64)>>,
    /// Au-dessus, par ligne : colonne et terme de la matrice réduite.
    upper: Vec<Vec<(usize, f64)>>,
    diagonal: Vec<f64>,
    /// Ligne échangée avec chaque pivot.
    swaps: Vec<usize>,
    /// Pivots nuls (ligne sans raideur), sans élimination.
    skipped: Vec<bool>,
}

impl Factored {
    fn new(key: Vec<u64>, mut matrix: Vec<Vec<f64>>) -> Self {
        let (swaps, skipped) = Self::factor(&mut matrix);
        let mut lower = vec![Vec::new(); matrix.len()];
        let mut upper = vec![Vec::new(); matrix.len()];
        for (row, values) in matrix.iter().enumerate() {
            for (column, &value) in values.iter().enumerate().filter(|(_, v)| **v != 0.0) {
                match column.cmp(&row) {
                    Ordering::Less => lower[column].push((row, value)),
                    Ordering::Greater => upper[row].push((column, value)),
                    Ordering::Equal => {}
                }
            }
        }
        Self {
            key,
            lower,
            upper,
            diagonal: matrix.iter().enumerate().map(|(k, row)| row[k]).collect(),
            swaps,
            skipped,
        }
    }

    /// Élimine en place. Sur une tranche et non sur le `Vec` possédé : mesuré
    /// deux fois et demie plus rapide (40 ms contre 95 à 100 pour 1 200
    /// inconnues), le compilateur gardant alors mieux l'adresse des lignes.
    fn factor(matrix: &mut [Vec<f64>]) -> (Vec<usize>, Vec<bool>) {
        let size = matrix.len();
        let mut swaps = Vec::with_capacity(size);
        let mut skipped = vec![false; size];
        // Fin de chaque ligne : au-delà, que des zéros. Une pièce ne touche que ses
        // voisines, et soustraire un multiple de zéro ne change rien.
        let mut ends: Vec<usize> = matrix
            .iter()
            .map(|row| row.iter().rposition(|&v| v != 0.0).map_or(0, |k| k + 1))
            .collect();
        for pivot in 0..size {
            let best = (pivot..size)
                .max_by(|&a, &b| matrix[a][pivot].abs().total_cmp(&matrix[b][pivot].abs()))
                .unwrap_or(pivot);
            matrix.swap(pivot, best);
            ends.swap(pivot, best);
            swaps.push(best);
            let head = matrix[pivot][pivot];
            if head.abs() < 1e-14 {
                skipped[pivot] = true;
                continue;
            }
            let (upper, lower) = matrix.split_at_mut(pivot + 1);
            let end = ends[pivot];
            let source = &upper[pivot][pivot..end];
            for (row, last) in lower.iter_mut().zip(&mut ends[pivot + 1..]) {
                let factor = row[pivot] / head;
                if factor != 0.0 {
                    for (value, known) in row[pivot..end].iter_mut().zip(source) {
                        *value -= factor * known;
                    }
                    *last = end.max(*last);
                    row[pivot] = factor;
                } else if row[pivot] != 0.0 {
                    // Quotient sous-normal arrondi à zéro : rien à éliminer.
                    row[pivot] = 0.0;
                }
            }
        }
        (swaps, skipped)
    }

    /// Résout en place pour le second membre `values`. Mêmes opérations, dans le
    /// même ordre pour chaque ligne, que l'élimination menée avec lui : mêmes bits.
    /// Les lignes sans raideur restent nulles.
    fn solve(&self, values: &mut [f64]) {
        let size = values.len();
        for (pivot, &best) in self.swaps.iter().enumerate() {
            values.swap(pivot, best);
        }
        for pivot in 0..size {
            if self.skipped[pivot] {
                continue;
            }
            let value = values[pivot];
            for &(row, factor) in &self.lower[pivot] {
                values[row] -= factor * value;
            }
        }
        for row in (0..size).rev() {
            let known: f64 = (self.upper[row].iter())
                .map(|&(column, term)| term * values[column])
                .sum();
            let head = self.diagonal[row];
            values[row] = if head.abs() < 1e-14 {
                0.0
            } else {
                (values[row] - known) / head
            };
        }
    }
}

/// Factorisations gardées d'un ensemble de pièces, d'un pas à l'autre : tant que
/// pièces et liaisons sont aux mêmes places (un mur immobile), seules les charges
/// changent et la matrice n'est pas refaite.
#[derive(Debug, Default)]
pub(crate) struct Factors {
    kept: Vec<Factored>,
}

/// Factorisations gardées par ensemble : les efforts sous les appuis lissés et
/// ceux du dernier pas partagent la même matrice ; un appui qui se soulève en
/// demande une autre.
const KEPT: usize = 2;

/// Ce dont dépend la matrice des raideurs.
fn key(loads: &[Load], links: &[Link]) -> Vec<u64> {
    let mut key = Vec::with_capacity(1 + 3 * loads.len() + 17 * links.len());
    key.push(loads.len() as u64);
    for load in loads {
        key.extend(load.center.to_array().map(f64::to_bits));
    }
    for link in links {
        key.push(link.a as u64);
        key.push(link.b.map_or(u64::MAX, |b| b as u64));
        key.extend(link.center.to_array().map(f64::to_bits));
        for axis in link.axes {
            key.extend(axis.to_array().map(f64::to_bits));
        }
        key.extend(link.half.map(f64::to_bits));
    }
    key
}

/// Matrice des raideurs ; les six inconnues d'une pièce de référence sont
/// fixées à zéro.
fn assemble(
    loads: &[Load],
    links: &[Link],
    pinned: &[bool],
    index: &impl Fn(&Link, usize) -> Option<usize>,
) -> Vec<Vec<f64>> {
    let size = 6 * loads.len();
    let mut matrix = vec![vec![0.0; size]; size];
    for link in links {
        let block = relative(link, loads);
        let (slide, turn) = stiffness(link);
        // Raideur de rotation dans le repère du monde : Σ k e eᵀ.
        let mut weights = [[0.0; 6]; 6];
        for i in 0..3 {
            weights[i][i] = slide;
            for j in 0..3 {
                weights[3 + i][3 + j] = (0..3)
                    .map(|axis| turn[axis] * link.axes[axis][i] * link.axes[axis][j])
                    .sum();
            }
        }
        // `Bᵀ W B`, sans les termes nuls, qui font presque toute la somme : les
        // autres sont ajoutés dans le même ordre, donc mêmes bits.
        for p in 0..12 {
            let Some(row) = index(link, p) else {
                continue;
            };
            let mut terms = [(0, 0.0); 36];
            let mut count = 0;
            for r in (0..6).filter(|&r| block[r][p] != 0.0) {
                for (s, weight) in weights[r].iter().enumerate() {
                    if *weight != 0.0 {
                        terms[count] = (s, block[r][p] * weight);
                        count += 1;
                    }
                }
            }
            for (q, column) in (0..12).filter_map(|q| Some((q, index(link, q)?))) {
                let entry = &mut matrix[row][column];
                for &(s, term) in &terms[..count] {
                    if block[s][q] != 0.0 {
                        *entry += term * block[s][q];
                    }
                }
            }
        }
    }
    for (i, _) in pinned.iter().enumerate().filter(|(_, p)| **p) {
        for k in 6 * i..6 * i + 6 {
            for other in 0..size {
                matrix[k][other] = 0.0;
                matrix[other][k] = 0.0;
            }
            matrix[k][k] = 1.0;
        }
    }
    matrix
}

/// Efforts de chaque liaison sous ces charges.
///
/// Un groupe sans liaison au sol doit avoir des charges équilibrées (inertie
/// comprise) : une de ses pièces sert de référence.
pub fn solve(loads: &[Load], links: &[Link]) -> Vec<Effort> {
    solve_kept(&mut Factors::default(), loads, links)
}

/// Comme [`solve`], en reprenant une factorisation de `factors` si pièces et
/// liaisons n'ont pas bougé (mêmes bits qu'une factorisation neuve).
pub(crate) fn solve_kept(factors: &mut Factors, loads: &[Load], links: &[Link]) -> Vec<Effort> {
    let parts = loads.len();
    // Pièces reliées entre elles, et au sol.
    let mut group: Vec<usize> = (0..parts).collect();
    loop {
        let mut changed = false;
        for link in links {
            if let Some(b) = link.b {
                let low = group[link.a].min(group[b]);
                changed |= group[link.a] != low || group[b] != low;
                group[link.a] = low;
                group[b] = low;
            }
        }
        if !changed {
            break;
        }
    }
    let grounded = |g: usize| links.iter().any(|l| l.b.is_none() && group[l.a] == g);
    // Les six inconnues d'une pièce de référence sont fixées à zéro.
    let pinned: Vec<bool> = (0..parts).map(|i| group[i] == i && !grounded(i)).collect();

    let size = 6 * parts;
    let mut values = vec![0.0; size];
    for (i, load) in loads.iter().enumerate() {
        for k in 0..3 {
            values[6 * i + k] = load.force[k];
            values[6 * i + 3 + k] = load.moment[k];
        }
    }
    for (i, _) in pinned.iter().enumerate().filter(|(_, p)| **p) {
        values[6 * i..6 * i + 6].fill(0.0);
    }
    let index = |link: &Link, k: usize| -> Option<usize> {
        let part = if k < 6 { Some(link.a) } else { link.b }?;
        Some(6 * part + k % 6)
    };
    let key = key(loads, links);
    let found = match factors.kept.iter().position(|f| f.key == key) {
        Some(found) => found,
        None => {
            let matrix = assemble(loads, links, &pinned, &index);
            if factors.kept.len() == KEPT {
                factors.kept.remove(0);
            }
            factors.kept.push(Factored::new(key, matrix));
            factors.kept.len() - 1
        }
    };
    factors.kept[found].solve(&mut values);

    links
        .iter()
        .map(|link| {
            let block = relative(link, loads);
            let mut change = [0.0; 6];
            for (row, value) in change.iter_mut().enumerate() {
                *value = (0..12)
                    .filter_map(|p| Some(block[row][p] * values[index(link, p)?]))
                    .sum();
            }
            let (slide, turn) = stiffness(link);
            // Force et moment exercés sur `a`.
            let force = DVec3::new(change[0], change[1], change[2]) * slide;
            let twist = DVec3::new(change[3], change[4], change[5]);
            let moment: DVec3 = (0..3)
                .map(|axis| link.axes[axis] * (turn[axis] * link.axes[axis].dot(twist)))
                .sum();
            let normal = force.dot(link.axes[2]);
            Effort {
                normal,
                shear: (force - link.axes[2] * normal).length(),
                bending: [moment.dot(link.axes[0]), moment.dot(link.axes[1])],
                torsion: moment.dot(link.axes[2]),
                force,
                moment,
            }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    const G: f64 = engine_core::EARTH_GRAVITY;

    fn weight(center: DVec3, mass: f64) -> Load {
        Load {
            center,
            force: -DVec3::Z * mass * G,
            moment: DVec3::ZERO,
        }
    }

    /// Section carrée de 20 cm, normale selon `normal`.
    fn square(a: usize, b: Option<usize>, center: DVec3, normal: DVec3) -> Link {
        let (u, v) = normal.any_orthonormal_pair();
        Link {
            a,
            b,
            center,
            axes: [u, v, normal],
            half: [0.1, 0.1],
        }
    }

    fn bending(effort: &Effort) -> f64 {
        effort.bending[0].hypot(effort.bending[1])
    }

    #[test]
    fn a_column_carries_what_is_above() {
        // Deux pièces empilées sur le sol : 10 kg et 30 kg.
        let loads = [
            weight(DVec3::new(0.0, 0.0, 0.5), 10.0),
            weight(DVec3::new(0.0, 0.0, 1.5), 30.0),
        ];
        let links = [
            square(0, None, DVec3::ZERO, -DVec3::Z),
            square(0, Some(1), DVec3::new(0.0, 0.0, 1.0), DVec3::Z),
        ];
        let efforts = solve(&loads, &links);
        assert!((efforts[0].normal + 40.0 * G).abs() <= 1e-6, "{efforts:?}");
        assert!((efforts[1].normal + 30.0 * G).abs() <= 1e-6, "{efforts:?}");
        assert!(
            efforts
                .iter()
                .all(|e| e.shear <= 1e-6 && bending(e) <= 1e-6)
        );
    }

    #[test]
    fn a_cantilever_bends_at_its_root() {
        // Poutre de deux pièces encastrée en x = 0 : moments Σ m g x.
        let loads = [
            weight(DVec3::new(0.5, 0.0, 0.0), 20.0),
            weight(DVec3::new(1.5, 0.0, 0.0), 8.0),
        ];
        let links = [
            square(0, None, DVec3::ZERO, -DVec3::X),
            square(0, Some(1), DVec3::X, DVec3::X),
        ];
        let efforts = solve(&loads, &links);
        assert!((efforts[0].shear - 28.0 * G).abs() <= 1e-6, "{efforts:?}");
        assert!((bending(&efforts[0]) - (20.0 * 0.5 + 8.0 * 1.5) * G).abs() <= 1e-6);
        assert!((efforts[1].shear - 8.0 * G).abs() <= 1e-6);
        assert!((bending(&efforts[1]) - 8.0 * 0.5 * G).abs() <= 1e-6);
        assert!(efforts.iter().all(|e| e.normal.abs() <= 1e-6));
    }

    #[test]
    fn two_equal_supports_share_a_symmetric_load() {
        // Un plateau de 40 kg sur deux pieds égaux : structure hyperstatique.
        let loads = [weight(DVec3::new(0.0, 0.0, 1.0), 40.0)];
        let links = [
            square(0, None, DVec3::new(-1.0, 0.0, 1.0), -DVec3::Z),
            square(0, None, DVec3::new(1.0, 0.0, 1.0), -DVec3::Z),
        ];
        for effort in solve(&loads, &links) {
            assert!((effort.normal + 20.0 * G).abs() <= 1e-6, "{effort:?}");
        }
    }

    #[test]
    fn a_floating_group_with_balanced_loads() {
        // Deux pièces qu'on tire en sens opposés avec 100 N : traction pure.
        let pull = |x: f64, force: f64| Load {
            center: DVec3::new(x, 0.0, 0.0),
            force: DVec3::X * force,
            moment: DVec3::ZERO,
        };
        let loads = [pull(-0.5, -100.0), pull(0.5, 100.0)];
        let efforts = solve(&loads, &[square(0, Some(1), DVec3::ZERO, DVec3::X)]);
        assert!((efforts[0].normal - 100.0).abs() <= 1e-9, "{efforts:?}");
    }

    /// L'élimination d'avant la factorisation gardée (15 décembre 2026) : la
    /// référence au bit près.
    fn eliminate(matrix: &mut [Vec<f64>], values: &mut [f64]) {
        let size = values.len();
        for pivot in 0..size {
            let best = (pivot..size)
                .max_by(|&a, &b| matrix[a][pivot].abs().total_cmp(&matrix[b][pivot].abs()))
                .unwrap_or(pivot);
            matrix.swap(pivot, best);
            values.swap(pivot, best);
            let head = matrix[pivot][pivot];
            if head.abs() < 1e-14 {
                continue;
            }
            let (upper, lower) = matrix.split_at_mut(pivot + 1);
            let source = &upper[pivot];
            for (offset, row) in lower.iter_mut().enumerate() {
                let factor = row[pivot] / head;
                if factor != 0.0 {
                    for column in pivot..size {
                        row[column] -= factor * source[column];
                    }
                    values[pivot + 1 + offset] -= factor * values[pivot];
                }
            }
        }
        for row in (0..size).rev() {
            let known: f64 = ((row + 1)..size).map(|c| matrix[row][c] * values[c]).sum();
            let head = matrix[row][row];
            values[row] = if head.abs() < 1e-14 {
                0.0
            } else {
                (values[row] - known) / head
            };
        }
    }

    /// Une factorisation reprise pour d'autres charges donne les mêmes bits que
    /// l'élimination menée avec elles.
    #[test]
    fn a_kept_factorization_gives_the_same_bits() {
        // Mur de 4 × 3 pièces décalées (boucles), ancré par sa rangée du bas, et
        // deux pièces libres reliées entre elles (groupe flottant, pièce pinnée).
        let mut centers = Vec::new();
        let mut links = Vec::new();
        for row in 0..3 {
            for column in 0..4 {
                let shift = if row % 2 == 0 { 0.0 } else { 0.1 };
                centers.push(DVec3::new(
                    0.2 * column as f64 + shift,
                    0.0,
                    0.1 * row as f64 + 0.05,
                ));
                let me = centers.len() - 1;
                if row == 0 {
                    links.push(square(me, None, centers[me] - DVec3::Z * 0.05, -DVec3::Z));
                } else {
                    let below = me - 4;
                    let at = (centers[me] + centers[below]) * 0.5;
                    links.push(square(below, Some(me), at, DVec3::Z));
                    if column > 0 {
                        links.push(square(below - 1, Some(me), at - DVec3::X * 0.1, DVec3::Z));
                    }
                }
                if column > 0 {
                    let at = (centers[me] + centers[me - 1]) * 0.5;
                    links.push(square(me - 1, Some(me), at, DVec3::X));
                }
            }
        }
        centers.push(DVec3::new(3.0, 0.0, 1.0));
        centers.push(DVec3::new(3.2, 0.0, 1.0));
        links.push(square(12, Some(13), DVec3::new(3.1, 0.0, 1.0), DVec3::X));
        let loads = |seed: f64| -> Vec<Load> {
            centers
                .iter()
                .enumerate()
                .map(|(i, &center)| {
                    let wave = (seed + i as f64).sin();
                    let force = if i >= 12 {
                        // Groupe flottant équilibré.
                        DVec3::X * if i == 12 { -50.0 } else { 50.0 }
                    } else {
                        DVec3::new(10.0 * wave, 3.0, -100.0 - 20.0 * wave)
                    };
                    Load {
                        center,
                        force,
                        moment: DVec3::new(wave, -0.5 * wave, 0.2),
                    }
                })
                .collect()
        };
        let reference = |loads: &[Load]| -> Vec<u64> {
            // Même assemblage et mêmes inconnues que `solve_kept`, puis l'ancienne
            // élimination ; on compare les déplacements, d'où viennent les efforts.
            let parts = loads.len();
            let pinned: Vec<bool> = (0..parts).map(|i| i == 12).collect();
            let index = |link: &Link, k: usize| -> Option<usize> {
                let part = if k < 6 { Some(link.a) } else { link.b }?;
                Some(6 * part + k % 6)
            };
            let mut matrix = assemble(loads, &links, &pinned, &index);
            let mut values: Vec<f64> = loads
                .iter()
                .flat_map(|l| [l.force.to_array(), l.moment.to_array()].concat())
                .collect();
            values[72..78].fill(0.0);
            eliminate(&mut matrix, &mut values);
            values.into_iter().map(f64::to_bits).collect()
        };
        let mut factors = Factors::default();
        let bits = |efforts: Vec<Effort>| -> Vec<u64> {
            efforts
                .iter()
                .flat_map(|e| [e.force.to_array(), e.moment.to_array()].concat())
                .map(f64::to_bits)
                .collect()
        };
        for seed in [0.0, 1.3, 2.7] {
            let loads = loads(seed);
            let kept = bits(solve_kept(&mut factors, &loads, &links));
            assert_eq!(factors.kept.len(), 1, "factorisation reprise");
            let fresh = bits(solve(&loads, &links));
            assert_eq!(kept, fresh);
            // Et l'ancienne élimination, sur les déplacements.
            let mut again = Factors::default();
            let key = key(&loads, &links);
            let _ = solve_kept(&mut again, &loads, &links);
            let mut values: Vec<f64> = loads
                .iter()
                .flat_map(|l| [l.force.to_array(), l.moment.to_array()].concat())
                .collect();
            values[72..78].fill(0.0);
            again.kept[0].solve(&mut values);
            assert_eq!(again.kept[0].key, key);
            assert_eq!(
                values.into_iter().map(f64::to_bits).collect::<Vec<_>>(),
                reference(&loads)
            );
        }
        // Une pièce déplacée : nouvelle factorisation.
        let mut moved = loads(0.0);
        moved[3].center.x += 1e-9;
        let _ = solve_kept(&mut factors, &moved, &links);
        assert_eq!(factors.kept.len(), 2);
    }

    #[test]
    fn utilization_matches_hand_calculation() {
        let strength = Strength::megapascals(1.0, 10.0, 2.0);
        // Section 0,2 × 0,2 m, traction de 20 kN : 0,5 MPa.
        let pull = Effort {
            normal: 20_000.0,
            ..Effort::default()
        };
        assert!((utilization(&pull, [0.1, 0.1], &strength) - 0.5).abs() <= 1e-12);
        // Flexion : σ = 6 M / (b h²) = 6 × 800 / 0,008 = 0,6 MPa.
        let bent = Effort {
            bending: [800.0, 0.0],
            ..Effort::default()
        };
        assert!((utilization(&bent, [0.1, 0.1], &strength) - 0.6).abs() <= 1e-12);
    }
}
