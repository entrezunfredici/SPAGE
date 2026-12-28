//! Équilibre chimique : enthalpie libre minimale à atomes donnés, par la méthode de Newton de
//! Gordon et McBride (NASA RP-1311).

use crate::{ChemistryError, Element, GAS_CONSTANT, Mixture, STANDARD_PRESSURE, Species};

const PRODUCTS: [Species; 10] = [
    Species::nitrogen(),
    Species::oxygen(),
    Species::carbon_dioxide(),
    Species::carbon_monoxide(),
    Species::water(),
    Species::hydrogen(),
    Species::hydroxyl(),
    Species::atomic_hydrogen(),
    Species::atomic_oxygen(),
    Species::nitric_oxide(),
];

const PASSES: usize = 300;

pub(crate) fn at(mixture: &Mixture, t: f64, p: f64) -> Result<Mixture, ChemistryError> {
    if !(t.is_finite() && t > 0.0 && p.is_finite() && p > 0.0) {
        return Err(ChemistryError::InvalidInput(
            "température et pression strictement positives",
        ));
    }
    let elements: Vec<Element> = (Element::GASES.into_iter())
        .filter(|e| mixture.atoms(*e) > 0.0)
        .collect();
    let [carbon, oxygen] = [Element::Carbon, Element::Oxygen].map(|e| mixture.atoms(e));
    if oxygen < carbon * (1.0 + 1e-9) {
        return Err(ChemistryError::InvalidInput(
            "assez d'oxygène pour brûler tout le carbone",
        ));
    }
    // Par mole d'atomes.
    let size: f64 = elements.iter().map(|e| mixture.atoms(*e)).sum();
    let wanted: Vec<f64> = elements.iter().map(|e| mixture.atoms(*e) / size).collect();
    let species: Vec<Species> = (PRODUCTS.into_iter())
        .filter(|s| (Element::GASES.iter()).all(|e| s.atoms(*e) == 0 || elements.contains(e)))
        .collect();
    let count = |s: &Species, k: usize| f64::from(s.atoms(elements[k]));
    let own: Vec<f64> = (species.iter())
        .map(|s| s.gibbs(t) / (GAS_CONSTANT * t) + (p / STANDARD_PRESSURE).ln())
        .collect();
    let m = elements.len();
    let mut total = 0.5f64;
    let mut logs = vec![(total / species.len() as f64).ln(); species.len()];
    for _ in 0..PASSES {
        let moles: Vec<f64> = logs.iter().map(|l| l.exp()).collect();
        let sum: f64 = moles.iter().sum();
        let potential: Vec<f64> = (own.iter().zip(&logs))
            .map(|(g, l)| g + l - total.ln())
            .collect();
        let mut matrix = vec![vec![0.0; m + 2]; m + 1];
        for (i, s) in species.iter().enumerate() {
            for k in 0..m {
                let a = count(s, k) * moles[i];
                for (j, entry) in matrix[k].iter_mut().take(m).enumerate() {
                    *entry += a * count(s, j);
                }
                matrix[k][m] += a;
                matrix[m][k] += a;
                matrix[k][m + 1] += a * (potential[i] - 1.0);
            }
            matrix[m][m + 1] += moles[i] * potential[i];
        }
        for k in 0..m {
            matrix[k][m + 1] += wanted[k];
        }
        matrix[m][m] = sum - total;
        matrix[m][m + 1] += total - sum;
        let x = solve(matrix).ok_or(ChemistryError::NotFound)?;
        let growth = x[m];
        let changes: Vec<f64> = (species.iter().zip(&potential))
            .map(|(s, g)| (0..m).map(|k| count(s, k) * x[k]).sum::<f64>() + growth - g)
            .collect();
        // Une espèce majeure change d'un facteur e² au plus ; une trace n'en devient pas une.
        let mut damping: f64 = (2.0 / (5.0 * growth.abs())).min(1.0);
        for (change, log) in changes.iter().zip(&logs) {
            let share = log - total.ln();
            if share > -18.4 {
                damping = damping.min(2.0 / change.abs());
            } else if *change > 0.0 {
                damping = damping.min(((-9.21 - share) / (change - growth)).abs());
            }
        }
        for (log, change) in logs.iter_mut().zip(&changes) {
            *log = (*log + damping * change).max(-300.0);
        }
        total *= (damping * growth).exp();
        let moved = (changes.iter().zip(&moles))
            .map(|(c, n)| (c * n).abs() / total)
            .fold(growth.abs(), f64::max);
        if damping == 1.0 && moved < 1e-13 {
            let parts = (species.iter().zip(&logs))
                .map(|(s, l)| (*s, l.exp() * size))
                .collect();
            return Ok(Mixture { parts });
        }
    }
    Err(ChemistryError::NotFound)
}

/// Résout un système linéaire, second membre en dernière colonne ; `None` s'il est
/// singulier.
pub(crate) fn solve(mut a: Vec<Vec<f64>>) -> Option<Vec<f64>> {
    let n = a.len();
    for column in 0..n {
        let pivot =
            (column..n).max_by(|&i, &j| a[i][column].abs().total_cmp(&a[j][column].abs()))?;
        a.swap(column, pivot);
        if a[column][column] == 0.0 || !a[column][column].is_finite() {
            return None;
        }
        let head = a[column].clone();
        for row in a.iter_mut().skip(column + 1) {
            let factor = row[column] / head[column];
            for (value, h) in row.iter_mut().zip(&head).skip(column) {
                *value -= factor * h;
            }
        }
    }
    let mut x = vec![0.0; n];
    for i in (0..n).rev() {
        let known: f64 = (i + 1..n).map(|j| a[i][j] * x[j]).sum();
        x[i] = (a[i][n] - known) / a[i][i];
    }
    Some(x)
}
