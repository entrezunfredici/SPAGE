//! Préconditionneur du frottement : balayages de Gauss-Seidel symétriques, et blocs
//! rigides pour les grands mouvements qu'ils atteignent mal. Sans effet sur la solution.
//! Voir `.agents/knowledge/physics/fluid-dynamics/free-surface.md`.

use engine_core::{Compute, DVec3};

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

/// Lignes à partir desquelles les balayages se font par tranches indépendantes, et leur nombre :
/// fixe, pour que le résultat ne dépende pas du nombre de fils.
const MANY: usize = 3000;
const SLICES: usize = 6;

/// Balayages : lignes des faces libres, triées, sans leur diagonale.
#[derive(Debug, Default)]
pub(crate) struct Sweeps {
    /// Pour chaque ligne : début, début de sa tranche, début des colonnes suivantes, fin de sa
    /// tranche, et fin dans `entries`.
    bounds: Vec<[u32; 5]>,
    /// Lignes par tranche.
    slice: usize,
    entries: Vec<(u32, f64)>,
    diagonal: Vec<f64>,
    inverse: Vec<f64>,
}

impl Sweeps {
    /// Pour `rows` lignes, à ajouter ensuite.
    pub(crate) fn new(rows: usize) -> Self {
        let slices = if rows < MANY { 1 } else { SLICES };
        Self {
            slice: rows.div_ceil(slices).max(1),
            ..Self::default()
        }
    }

    /// Ajoute la ligne suivante. `diagonal` est strictement positive.
    pub(crate) fn push(&mut self, diagonal: f64, others: impl Iterator<Item = (u32, f64)> + Clone) {
        let row = self.bounds.len() as u32;
        let slice = self.slice as u32;
        let first = row / slice * slice;
        let mut bounds = [self.entries.len() as u32; 5];
        let ranges = [
            0..first,
            first..row,
            row + 1..first + slice,
            first + slice..u32::MAX,
        ];
        for (end, range) in bounds[1..].iter_mut().zip(ranges) {
            (self.entries).extend(others.clone().filter(|(j, _)| range.contains(j)));
            *end = self.entries.len() as u32;
        }
        self.bounds.push(bounds);
        self.diagonal.push(diagonal);
        self.inverse.push(1.0 / diagonal);
    }

    /// `x` commence à la colonne `first`.
    fn sum(&self, from: u32, to: u32, x: &[f64], first: usize) -> f64 {
        // Quatre sommes à la fois : chaque addition n'attend plus la précédente.
        let (fours, rest) = self.entries[from as usize..to as usize].as_chunks::<4>();
        let mut sums = [0.0; 4];
        for four in fours {
            for (sum, &(j, value)) in sums.iter_mut().zip(four) {
                *sum += value * x[j as usize - first];
            }
        }
        for (sum, &(j, value)) in sums.iter_mut().zip(rest) {
            *sum += value * x[j as usize - first];
        }
        (sums[0] + sums[1]) + (sums[2] + sums[3])
    }

    /// Produit de la ligne `i` par `x`.
    pub(crate) fn row(&self, i: usize, x: &[f64]) -> f64 {
        let [start, .., end] = self.bounds[i];
        self.diagonal[i] * x[i] + self.sum(start, end, x, 0)
    }

    /// Un balayage dans chaque sens, depuis zéro, qui ignore les liens entre tranches.
    pub(crate) fn apply(&self, compute: &Compute, r: &[f64], x: &mut [f64]) {
        let mut slices: Vec<&mut [f64]> = x.chunks_mut(self.slice).collect();
        compute.for_each_mut_from(2, &mut slices, |k, x| {
            let first = k * self.slice;
            for i in 0..x.len() {
                let [_, near, middle, ..] = self.bounds[first + i];
                let before = self.sum(near, middle, x, first);
                x[i] = (r[first + i] - before) * self.inverse[first + i];
            }
            for i in (0..x.len()).rev() {
                let [_, _, middle, near, _] = self.bounds[first + i];
                x[i] -= self.sum(middle, near, x, first) * self.inverse[first + i];
            }
        });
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
