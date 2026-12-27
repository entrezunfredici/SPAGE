//! Préconditionneur du frottement : balayages de Gauss-Seidel symétriques, et blocs
//! rigides pour les grands mouvements qu'ils atteignent mal. Sans effet sur la solution.
//! Voir `.agents/knowledge/physics/fluid-dynamics/free-surface.md`.

use engine_core::DVec3;

/// Mouvements d'un bloc rigide : trois translations, trois rotations.
const MODES: usize = 6;

/// Plus petit pivot gardé, en part de la diagonale : en dessous, le mouvement est
/// impossible ou déjà décrit par un autre.
const SMALLEST: f64 = 1e-10;

/// Et en part d'une maille pleine : des restes de liquide, dont le mouvement ne compte pas,
/// n'y donneraient que du bruit.
const LIGHTEST: f64 = 1e-8;

/// Une inconnue d'un bloc rigide.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Site {
    pub(crate) block: usize,
    /// Mouvements du bloc qui la déplacent, et de combien.
    modes: [(usize, f64); 3],
}

impl Site {
    /// Vitesse le long de `axis`. `lever` : effet d'une rotation unité du bloc, nul le long
    /// de cet axe.
    pub(crate) fn new(block: usize, axis: usize, lever: DVec3) -> Self {
        let first = MODES * block;
        let (b, c) = ((axis + 1) % 3, (axis + 2) % 3);
        Self {
            block,
            modes: [
                (first + axis, 1.0),
                (first + 3 + b, lever[b]),
                (first + 3 + c, lever[c]),
            ],
        }
    }
}

/// Balayages : lignes des faces libres, triées, sans leur diagonale.
#[derive(Debug, Default)]
pub(crate) struct Sweeps {
    /// Pour chaque ligne : début, début des colonnes suivantes, fin dans `entries`.
    bounds: Vec<[u32; 3]>,
    entries: Vec<(u32, f64)>,
    diagonal: Vec<f64>,
    inverse: Vec<f64>,
}

impl Sweeps {
    /// Ajoute la ligne suivante. `diagonal` est strictement positive.
    pub(crate) fn push(&mut self, diagonal: f64, others: impl Iterator<Item = (u32, f64)> + Clone) {
        let row = self.bounds.len() as u32;
        let start = self.entries.len() as u32;
        self.entries
            .extend(others.clone().filter(|(j, _)| *j < row));
        let middle = self.entries.len() as u32;
        self.entries.extend(others.filter(|(j, _)| *j > row));
        self.bounds.push([start, middle, self.entries.len() as u32]);
        self.diagonal.push(diagonal);
        self.inverse.push(1.0 / diagonal);
    }

    fn sum(&self, from: u32, to: u32, x: &[f64]) -> f64 {
        // Quatre sommes à la fois : chaque addition n'attend plus la précédente.
        let (fours, rest) = self.entries[from as usize..to as usize].as_chunks::<4>();
        let mut sums = [0.0; 4];
        for four in fours {
            for (sum, &(j, value)) in sums.iter_mut().zip(four) {
                *sum += value * x[j as usize];
            }
        }
        for (sum, &(j, value)) in sums.iter_mut().zip(rest) {
            *sum += value * x[j as usize];
        }
        (sums[0] + sums[1]) + (sums[2] + sums[3])
    }

    /// Produit de la ligne `i` par `x`.
    pub(crate) fn row(&self, i: usize, x: &[f64]) -> f64 {
        let [start, _, end] = self.bounds[i];
        self.diagonal[i] * x[i] + self.sum(start, end, x)
    }

    /// Un balayage dans chaque sens, depuis zéro.
    pub(crate) fn apply(&self, r: &[f64], x: &mut [f64]) {
        for (i, [start, middle, _]) in self.bounds.iter().enumerate() {
            x[i] = (r[i] - self.sum(*start, *middle, x)) * self.inverse[i];
        }
        for (i, [_, middle, end]) in self.bounds.iter().enumerate().rev() {
            x[i] -= self.sum(*middle, *end, x) * self.inverse[i];
        }
    }
}

/// Matrice des blocs rigides, puis sa factorisation `Uᵀ U`.
#[derive(Debug)]
pub(crate) struct Blocks {
    size: usize,
    /// Triangle haut, par lignes de longueur `size`.
    upper: Vec<f64>,
    /// Fin des termes non nuls de chaque ligne.
    ends: Vec<usize>,
}

impl Blocks {
    pub(crate) fn new(blocks: usize) -> Self {
        let size = MODES * blocks;
        Self {
            size,
            upper: vec![0.0; size * size],
            ends: Vec::new(),
        }
    }

    /// Ajoute le lien `value` entre deux inconnues, dans un seul sens.
    pub(crate) fn link(&mut self, from: &Site, to: &Site, value: f64) {
        if from.block > to.block {
            return;
        }
        for (row, a) in from.modes {
            for (column, b) in to.modes {
                self.upper[row * self.size + column] += value * a * b;
            }
        }
    }

    /// Ajoute `value` entre les mouvements `row` et `column` d'un même bloc.
    pub(crate) fn add(&mut self, block: usize, row: usize, column: usize, value: f64) {
        let first = MODES * block;
        self.upper[(first + row) * self.size + first + column] += value;
    }

    /// Interdit un mouvement d'un bloc.
    pub(crate) fn hold(&mut self, block: usize, mode: usize) {
        let k = MODES * block + mode;
        for other in 0..self.size {
            self.upper[k * self.size + other] = 0.0;
            self.upper[other * self.size + k] = 0.0;
        }
    }

    /// Matrice entière des blocs à partir de `block`, avant factorisation.
    pub(crate) fn corner(&self, block: usize) -> Vec<f64> {
        let first = MODES * block;
        let at = |i: usize, j: usize| self.upper[i.min(j) * self.size + i.max(j)];
        (first..self.size)
            .flat_map(|i| (first..self.size).map(move |j| at(i, j)))
            .collect()
    }

    pub(crate) fn factorize(&mut self) {
        let n = self.size;
        let starts: Vec<f64> = (0..n).map(|k| self.upper[k * n + k]).collect();
        for (k, start) in starts.into_iter().enumerate() {
            let (above, below) = self.upper.split_at_mut((k + 1) * n);
            let row = &mut above[k * n..];
            let pivot = row[k];
            // La diagonale garde l'inverse du pivot, nul pour un mouvement écarté.
            let scale = if pivot > LIGHTEST.max(SMALLEST * start) {
                1.0 / pivot.sqrt()
            } else {
                0.0
            };
            row[k] = scale;
            row[k + 1..].iter_mut().for_each(|v| *v *= scale);
            let end = row
                .iter()
                .rposition(|v| *v != 0.0)
                .map_or(k + 1, |last| last + 1);
            for i in k + 1..end {
                let part = row[i];
                if part != 0.0 {
                    let first = (i - k - 1) * n;
                    let target = &mut below[first + i..first + end];
                    for (t, v) in target.iter_mut().zip(&row[i..end]) {
                        *t -= part * v;
                    }
                }
            }
            self.ends.push(end.max(k + 1));
        }
    }

    pub(crate) fn solve(&self, x: &mut [f64]) {
        let n = self.size;
        for k in 0..n {
            let row = &self.upper[k * n..k * n + self.ends[k]];
            let value = x[k] * row[k];
            x[k] = value;
            for (x, a) in x[k + 1..].iter_mut().zip(&row[k + 1..]) {
                *x -= a * value;
            }
        }
        for k in (0..n).rev() {
            let row = &self.upper[k * n..k * n + self.ends[k]];
            x[k] = (x[k] - dot(&row[k + 1..], &x[k + 1..])) * row[k];
        }
    }

    /// Ajoute à `sums` l'effort `value` sur une inconnue.
    pub(crate) fn gather(sums: &mut [f64], site: &Site, value: f64) {
        for (mode, a) in site.modes {
            sums[mode] += a * value;
        }
    }

    /// Déplacement d'une inconnue pour les mouvements `moves`.
    pub(crate) fn spread(moves: &[f64], site: &Site) -> f64 {
        let [a, b, c] = site.modes.map(|(mode, a)| a * moves[mode]);
        a + b + c
    }

    pub(crate) fn size(&self) -> usize {
        self.size
    }
}

/// Produit scalaire en quatre sommes, que le compilateur vectorise. `b` peut être plus long.
fn dot(a: &[f64], b: &[f64]) -> f64 {
    let mut sums = [0.0; 4];
    let (fours, rest) = a.as_chunks::<4>();
    let (others, _) = b.as_chunks::<4>();
    for (a, b) in fours.iter().zip(others) {
        for k in 0..4 {
            sums[k] += a[k] * b[k];
        }
    }
    let tail: f64 = rest
        .iter()
        .zip(&b[4 * fours.len()..])
        .map(|(a, b)| a * b)
        .sum();
    sums.iter().sum::<f64>() + tail
}
