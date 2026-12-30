//! `N(t) = exp(A t) N(0)` pour une chaîne avec embranchements (équations de
//! Bateman), par mise à l'échelle et élévations au carré.
//!
//! La formule analytique de Bateman se perd en différences quand les demi-vies
//! vont de la microseconde à des milliards d'années. Ici tous les termes sont
//! positifs, et après chaque carré la diagonale `exp(−λ t)` et la somme de
//! chaque colonne (aucun noyau ne disparaît) sont remises à leurs valeurs exactes.

use crate::data::NUCLIDES;

/// Fait vieillir `atoms` (un nombre par noyau de la table) de `seconds`.
pub(crate) fn evolve(atoms: &mut [f64], seconds: f64) {
    // Les noyaux présents et leurs descendants ; l'ordre de la table garde la
    // matrice triangulaire.
    let mut wanted: Vec<bool> = atoms.iter().map(|&n| n > 0.0).collect();
    for i in 0..NUCLIDES.len() {
        if wanted[i] {
            NUCLIDES[i]
                .daughters
                .iter()
                .for_each(|&(d, _)| wanted[d] = true);
        }
    }
    let ids: Vec<usize> = (0..NUCLIDES.len()).filter(|&i| wanted[i]).collect();
    let size = ids.len();
    let rates: Vec<f64> = ids.iter().map(|&i| NUCLIDES[i].decay_constant()).collect();
    let fastest = rates.iter().copied().fold(0.0, f64::max);
    if fastest * seconds <= 0.0 {
        return;
    }
    let halvings = (fastest * seconds / 0.5).log2().ceil().max(0.0) as i32;
    let small = seconds / 2.0_f64.powi(halvings);

    // exp(A τ) = exp(−q τ) exp((A + q I) τ), où (A + q I) n'a que des positifs.
    let mut step = vec![0.0; size * size];
    for (column, &id) in ids.iter().enumerate() {
        step[column * size + column] = (fastest - rates[column]) * small;
        for &(daughter, share) in NUCLIDES[id].daughters {
            let row = ids.binary_search(&daughter).expect("descendant suivi");
            step[row * size + column] += share * rates[column] * small;
        }
    }
    let mut result = identity(size);
    let mut term = identity(size);
    for k in 1..=20 {
        term = product(&term, &step, size);
        term.iter_mut().for_each(|v| *v /= f64::from(k));
        result.iter_mut().zip(&term).for_each(|(r, t)| *r += t);
    }
    let scale = (-fastest * small).exp();
    result.iter_mut().for_each(|v| *v *= scale);
    restore(&mut result, &rates, small);
    for k in 1..=halvings {
        result = product(&result, &result, size);
        restore(&mut result, &rates, small * 2.0_f64.powi(k));
    }

    let before: Vec<f64> = ids.iter().map(|&i| atoms[i]).collect();
    for (row, &id) in ids.iter().enumerate() {
        atoms[id] = (0..=row).map(|c| result[row * size + c] * before[c]).sum();
    }
}

/// Diagonale exacte, et reste de chaque colonne ramené à `1 − exp(−λ t)`.
fn restore(matrix: &mut [f64], rates: &[f64], time: f64) {
    let size = rates.len();
    for (column, rate) in rates.iter().enumerate() {
        matrix[column * size + column] = (-rate * time).exp();
        let others: f64 = (column + 1..size).map(|r| matrix[r * size + column]).sum();
        if others > 0.0 {
            let right = -(-rate * time).exp_m1() / others;
            (column + 1..size).for_each(|r| matrix[r * size + column] *= right);
        }
    }
}

fn identity(size: usize) -> Vec<f64> {
    let mut matrix = vec![0.0; size * size];
    (0..size).for_each(|i| matrix[i * size + i] = 1.0);
    matrix
}

/// Produit de deux matrices triangulaires inférieures.
fn product(a: &[f64], b: &[f64], size: usize) -> Vec<f64> {
    let mut c = vec![0.0; size * size];
    for i in 0..size {
        for k in 0..=i {
            let left = a[i * size + k];
            if left != 0.0 {
                for j in 0..=k {
                    c[i * size + j] += left * b[k * size + j];
                }
            }
        }
    }
    c
}
