//! Équation de Poisson de la pression sur les seules mailles de liquide, avec
//! pression nulle à la surface : gradient conjugué préconditionné.

use engine_core::Compute;

use crate::{Grid, interface::surface_distance};

/// Pas de voisine : paroi, ou surface.
const NONE: usize = usize::MAX;

/// `Σ (φᵢ − φⱼ) / h² + Σ φᵢ / (θ h²) = second membre` : `j` parcourt les voisines
/// sous pression, `θ h` est la distance à la surface. Matrice symétrique.
#[derive(Debug, Clone, Default)]
pub(crate) struct Pressure {
    /// Maille de grille de chaque inconnue.
    cells: Vec<usize>,
    diagonal: Vec<f64>,
    /// Inconnues voisines : côtés bas puis haut de chaque axe.
    neighbors: Vec<[usize; 6]>,
    /// `1 / h²` par axe.
    coupling: [f64; 3],
    /// Inverse des pivots de la factorisation incomplète.
    pivots: Vec<f64>,
}

/// La résolution n'a pas atteint la précision demandée.
#[derive(Debug)]
pub(crate) struct NotConverged;

impl Pressure {
    /// Système pour les mailles `pressurized`.
    pub(crate) fn new(
        grid: &Grid,
        compute: &Compute,
        fraction: &[f64],
        pressurized: &[bool],
    ) -> Self {
        let cells: Vec<usize> = (0..grid.len()).filter(|&i| pressurized[i]).collect();
        let mut unknown = vec![NONE; grid.len()];
        for (k, &i) in cells.iter().enumerate() {
            unknown[i] = k;
        }
        let coupling = grid.spacing.map(|h| 1.0 / (h * h));
        let rows = compute.map(cells.len(), |k| {
            let i = cells[k];
            let at = grid.coordinates(i);
            let (mut diagonal, mut neighbors) = (0.0, [NONE; 6]);
            for axis in (0..3).filter(|&a| !grid.is_invariant(a)) {
                let sides = [
                    grid.previous(i, axis, at[axis]),
                    grid.next(i, axis, at[axis]),
                ];
                for (side, j) in sides.into_iter().enumerate() {
                    let Some(j) = j else { continue };
                    neighbors[2 * axis + side] = unknown[j];
                    diagonal += if pressurized[j] {
                        coupling[axis]
                    } else {
                        coupling[axis] / surface_distance(grid, fraction, [i, j], axis, side == 1)
                    };
                }
            }
            (diagonal, neighbors)
        });
        let (diagonal, neighbors): (Vec<f64>, Vec<[usize; 6]>) = rows.into_iter().unzip();
        let mut system = Self {
            cells,
            diagonal,
            neighbors,
            coupling,
            pivots: Vec::new(),
        };
        system.factorize();
        system
    }

    /// Couplages de l'inconnue `k` : voisine et `1 / h²`.
    fn couplings(&self, k: usize) -> impl Iterator<Item = (usize, f64)> {
        self.neighbors[k]
            .into_iter()
            .enumerate()
            .filter(|&(_, j)| j != NONE)
            .map(|(side, j)| (j, self.coupling[side / 2]))
    }

    /// Cholesky incomplète modifiée, sans remplissage : `M = (E + L) E⁻¹ (E + Lᵀ)`.
    fn factorize(&mut self) {
        /// Part du remplissage ignoré reportée sur la diagonale, et plus petit
        /// pivot accepté : valeurs usuelles, sans effet sur la solution.
        const COMPENSATION: f64 = 0.97;
        const SMALLEST: f64 = 0.25;
        self.pivots = vec![0.0; self.cells.len()];
        for k in 0..self.cells.len() {
            let mut pivot = self.diagonal[k];
            for (j, c) in self.couplings(k).filter(|&(j, _)| j < k) {
                let ignored: f64 = self
                    .couplings(j)
                    .filter(|&(l, _)| l > j && l != k)
                    .map(|(_, c)| c)
                    .sum();
                pivot -= c * (c + COMPENSATION * ignored) * self.pivots[j];
            }
            if pivot < SMALLEST * self.diagonal[k] {
                pivot = self.diagonal[k];
            }
            // Diagonale nulle : maille fermée de toutes parts, sans inconnue.
            self.pivots[k] = if pivot > 0.0 { 1.0 / pivot } else { 0.0 };
        }
    }

    fn precondition(&self, residual: &[f64], out: &mut [f64]) {
        let n = residual.len();
        for k in 0..n {
            let sum: f64 = self
                .couplings(k)
                .filter(|&(j, _)| j < k)
                .map(|(j, c)| c * out[j])
                .sum();
            out[k] = (residual[k] + sum) * self.pivots[k];
        }
        for k in (0..n).rev() {
            let sum: f64 = self
                .couplings(k)
                .filter(|&(j, _)| j > k)
                .map(|(j, c)| c * out[j])
                .sum();
            out[k] += sum * self.pivots[k];
        }
    }

    fn row(&self, x: &[f64], k: usize) -> f64 {
        self.couplings(k)
            .fold(self.diagonal[k] * x[k], |sum, (j, c)| sum - c * x[j])
    }

    /// Résout à partir de l'estimation `solution`, jusqu'à ce que le plus grand
    /// résidu soit sous `tolerance`. Les deux tableaux couvrent toute la grille.
    pub(crate) fn solve(
        &self,
        compute: &Compute,
        source: &[f64],
        solution: &mut [f64],
        tolerance: f64,
    ) -> Result<(), NotConverged> {
        const MOST_ITERATIONS: usize = 5000;
        let n = self.cells.len();
        let mut x: Vec<f64> = self.cells.iter().map(|&i| solution[i]).collect();
        let mut residual = compute.map(n, |k| source[self.cells[k]] - self.row(&x, k));
        let largest = |r: &[f64]| r.iter().fold(0.0, |m: f64, r| m.max(r.abs()));
        let mut z = vec![0.0; n];
        let mut product = vec![0.0; n];
        self.precondition(&residual, &mut z);
        let mut direction = z.clone();
        let mut energy = compute.sum(n, |k| z[k] * residual[k]);
        let mut iterations = 0;
        while largest(&residual) > tolerance {
            compute.for_each_mut(&mut product, |k, p| *p = self.row(&direction, k));
            let step = energy / compute.sum(n, |k| direction[k] * product[k]);
            iterations += 1;
            if iterations > MOST_ITERATIONS || !step.is_finite() {
                return Err(NotConverged);
            }
            compute.for_each_mut(&mut x, |k, x| *x += step * direction[k]);
            compute.for_each_mut(&mut residual, |k, r| *r -= step * product[k]);
            self.precondition(&residual, &mut z);
            let next = compute.sum(n, |k| z[k] * residual[k]);
            let turn = next / energy;
            energy = next;
            compute.for_each_mut(&mut direction, |k, d| *d = z[k] + turn * *d);
        }
        solution.fill(0.0);
        for (&i, x) in self.cells.iter().zip(x) {
            solution[i] = x;
        }
        Ok(())
    }
}
