//! Efforts dans les liaisons : méthode des raideurs sur des pièces rigides.
//!
//! Chaque pièce a six petits déplacements, chaque liaison réunit deux pièces (ou
//! une pièce et le sol) par une raideur proportionnelle à sa section. Les efforts
//! sont **exacts** quand la structure est un arbre : la statique les fixe alors.
//! Avec des boucles ou plusieurs appuis, leur répartition dépend des raideurs et
//! n'est qu'approchée.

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

/// Résout `matrice × x = x` en place (pivot partiel). Les lignes sans raideur
/// restent nulles.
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

/// Efforts de chaque liaison sous ces charges.
///
/// Un groupe sans liaison au sol doit avoir des charges équilibrées (inertie
/// comprise) : une de ses pièces sert de référence.
pub fn solve(loads: &[Load], links: &[Link]) -> Vec<Effort> {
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
    let mut matrix = vec![vec![0.0; size]; size];
    let mut values = vec![0.0; size];
    for (i, load) in loads.iter().enumerate() {
        for k in 0..3 {
            values[6 * i + k] = load.force[k];
            values[6 * i + 3 + k] = load.moment[k];
        }
    }
    let index = |link: &Link, k: usize| -> Option<usize> {
        let part = if k < 6 { Some(link.a) } else { link.b }?;
        Some(6 * part + k % 6)
    };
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
        for p in 0..12 {
            let Some(row) = index(link, p) else {
                continue;
            };
            for q in 0..12 {
                let Some(column) = index(link, q) else {
                    continue;
                };
                for r in 0..6 {
                    for s in 0..6 {
                        matrix[row][column] += block[r][p] * weights[r][s] * block[s][q];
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
            values[k] = 0.0;
        }
    }
    eliminate(&mut matrix, &mut values);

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
