//! Charges partielles par égalisation des électronégativités (QEq) : A. K. Rappé et
//! W. A. Goddard III, *J. Phys. Chem.* 95, 3358 (1991). Article non relu ; électronégativités
//! et duretés de la table UFF. L'interaction entre deux charges proches est écrantée à la
//! manière d'Ohno, au lieu des intégrales de Slater de l'article.

use engine_core::DVec3;

use crate::Molecule;

/// `e² / 4πε₀`, eV·Å.
const COULOMB: f64 = 14.399_645;

/// Charges des atomes. Chaque morceau garde la somme de ses charges formelles.
/// `parameters` : électronégativité et dureté (eV) de chaque atome ; positions en Å.
pub(crate) fn equilibrate(
    molecule: &Molecule,
    parameters: &[(f64, f64)],
    at: &[DVec3],
) -> Vec<f64> {
    let count = at.len();
    let fragments = molecule.fragments();
    let size = count + fragments.len();
    let mut matrix = vec![0.0; size * (size + 1)];
    let width = size + 1;
    for i in 0..count {
        matrix[i * width + size] = -parameters[i].0;
        for j in 0..count {
            matrix[i * width + j] = if i == j {
                2.0 * parameters[i].1
            } else {
                let shield = COULOMB / (parameters[i].1 + parameters[j].1);
                COULOMB / at[i].distance(at[j]).hypot(shield)
            };
        }
    }
    for (k, group) in fragments.iter().enumerate() {
        let row = count + k;
        for &i in group {
            matrix[row * width + i] = 1.0;
            matrix[i * width + row] = 1.0;
            matrix[row * width + size] += f64::from(molecule.atoms()[i].charge);
        }
    }
    let mut solved = solve(&mut matrix, size);
    solved.truncate(count);
    solved
}

/// Système linéaire `A x = b` donné en matrice augmentée, par pivot de Gauss partiel.
fn solve(matrix: &mut [f64], size: usize) -> Vec<f64> {
    let width = size + 1;
    for column in 0..size {
        let pivot = (column..size)
            .max_by(|&a, &b| {
                let value = |r: usize| matrix[r * width + column].abs();
                value(a).total_cmp(&value(b))
            })
            .expect("une ligne");
        for k in 0..width {
            matrix.swap(column * width + k, pivot * width + k);
        }
        let head = matrix[column * width + column];
        if head.abs() < 1e-12 {
            continue;
        }
        for row in column + 1..size {
            let factor = matrix[row * width + column] / head;
            for k in column..width {
                matrix[row * width + k] -= factor * matrix[column * width + k];
            }
        }
    }
    let mut x = vec![0.0; size];
    for row in (0..size).rev() {
        let known: f64 = (row + 1..size)
            .map(|k| matrix[row * width + k] * x[k])
            .sum();
        let head = matrix[row * width + row];
        if head.abs() >= 1e-12 {
            x[row] = (matrix[row * width + size] - known) / head;
        }
    }
    x
}
