//! Équation de Poisson de la pression sur les seules mailles de liquide, avec
//! pression imposée à la surface : gradient conjugué préconditionné.

use engine_core::{Compute, DVec3};

use crate::{
    Grid,
    body::{Body, Immersion},
    interface::surface_distance,
};

/// Pas de voisine : paroi, ou surface.
const NONE: usize = usize::MAX;

/// `Σ (φᵢ − φⱼ) / h² + Σ φᵢ / (θ h²) = second membre` : `j` parcourt les voisines
/// sous pression, `θ h` est la distance à la surface. Près d'un corps, chaque
/// terme est multiplié par la part libre de la face, et l'action de la pression
/// sur le corps ajoute un terme (Batty et al.). Matrice symétrique.
#[derive(Debug, Clone, Default)]
pub(crate) struct Pressure {
    /// Maille de grille de chaque inconnue.
    cells: Vec<usize>,
    tension: Tension,
    /// Effet de la tension de surface sur le second membre, par unité de durée.
    lift: Vec<f64>,
    diagonal: Vec<f64>,
    /// Inconnues voisines : côtés bas puis haut de chaque axe.
    neighbors: Vec<[usize; 6]>,
    /// Leurs couplages : part libre de la face `/ h²`.
    weights: Vec<[f64; 6]>,
    /// Corps libres de bouger sous la pression.
    bodies: Vec<Reaction>,
    /// Inverse des pivots de la factorisation incomplète.
    pivots: Vec<f64>,
}

/// Tension de surface. Vide : aucune.
#[derive(Debug, Clone, Default)]
pub(crate) struct Tension {
    /// Tension divisée par la masse volumique (m³/s²).
    pub(crate) strength: f64,
    /// Courbure des mailles qui bordent la surface.
    pub(crate) curvature: Vec<Option<f64>>,
}

impl Tension {
    /// Pression à la surface, à `part` du chemin de la maille `i` à la maille `j`,
    /// divisée par la masse volumique. Une simple moyenne des deux courbures créerait,
    /// tout près d'un centre, une force démesurée.
    pub(crate) fn between(&self, i: usize, j: usize, part: f64) -> f64 {
        let at = |i: usize| self.curvature.get(i).copied().flatten();
        self.strength
            * match (at(i), at(j)) {
                (Some(a), Some(b)) => a + part * (b - a),
                (a, b) => a.or(b).unwrap_or(0.0),
            }
    }
}

/// Réponse d'un corps à la pression.
#[derive(Debug, Clone)]
pub(crate) struct Reaction {
    /// Inconnues bordant le corps, et leur effort pour une pression unité.
    pub(crate) borders: Vec<(usize, [DVec3; 2])>,
    pub(crate) body: Body,
    /// Impulsion par unité de potentiel : masse de liquide d'une maille.
    pub(crate) mass: f64,
}

impl Reaction {
    pub(crate) fn impulse(&self, potential: impl Fn(usize) -> f64) -> [DVec3; 2] {
        let mut sum = [DVec3::ZERO; 2];
        for (k, [along, turn]) in &self.borders {
            let push = self.mass * potential(*k);
            sum[0] += *along * push;
            sum[1] += *turn * push;
        }
        sum
    }

    /// Ajoute à `product` le débit que le corps, poussé par le potentiel `x`, fait
    /// entrer dans les mailles.
    pub(crate) fn react(&self, x: &[f64], product: &mut [f64]) {
        let mut moved = self.body.clone();
        (moved.velocity, moved.angular_velocity) = (DVec3::ZERO, DVec3::ZERO);
        moved.push(self.impulse(|k| x[k]));
        for (k, [along, turn]) in &self.borders {
            product[*k] += along.dot(moved.velocity) + turn.dot(moved.angular_velocity);
        }
    }
}

/// La résolution n'a pas atteint la précision demandée.
#[derive(Debug)]
pub(crate) struct NotConverged;

impl Pressure {
    /// Système pour les mailles `pressurized` d'un liquide de masse volumique
    /// `density`.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn new(
        grid: &Grid,
        compute: &Compute,
        fraction: &[f64],
        pressurized: &[bool],
        density: f64,
        immersion: &Immersion,
        bodies: &[Body],
        tension: Tension,
    ) -> Self {
        let cells: Vec<usize> = (0..grid.len())
            .filter(|&i| pressurized[i] && !immersion.is_closed(grid, i))
            .collect();
        let mut unknown = vec![NONE; grid.len()];
        for (k, &i) in cells.iter().enumerate() {
            unknown[i] = k;
        }
        let coupling = grid.spacing.map(|h| 1.0 / (h * h));
        let rows = compute.map(cells.len(), |k| {
            let i = cells[k];
            let at = grid.coordinates(i);
            let (mut diagonal, mut neighbors, mut weights) = (0.0, [NONE; 6], [0.0; 6]);
            let mut lift = 0.0;
            for axis in (0..3).filter(|&a| !grid.is_invariant(a)) {
                let sides = [
                    grid.previous(i, axis, at[axis]),
                    grid.next(i, axis, at[axis]),
                ];
                for (side, j) in sides.into_iter().enumerate() {
                    let Some(j) = j else { continue };
                    let face = if side == 1 { j } else { i };
                    let weight = coupling[axis] * immersion.open(axis, face);
                    if weight == 0.0 {
                        continue;
                    }
                    neighbors[2 * axis + side] = unknown[j];
                    weights[2 * axis + side] = weight;
                    diagonal += if pressurized[j] {
                        weight
                    } else {
                        let part = surface_distance(grid, fraction, [i, j], axis, side == 1);
                        lift += weight / part * tension.between(i, j, part);
                        weight / part
                    };
                }
            }
            ((diagonal, lift), (neighbors, weights))
        });
        let (own, couplings): (Vec<_>, Vec<_>) = rows.into_iter().unzip();
        let (diagonal, lift) = own.into_iter().unzip();
        let (neighbors, weights) = couplings.into_iter().unzip();
        let bodies = immersion
            .borders(grid, bodies)
            .into_iter()
            .zip(bodies)
            .map(|(borders, body)| Reaction {
                borders: borders
                    .into_iter()
                    .filter(|(i, _)| unknown[*i] != NONE)
                    .map(|(i, border)| (unknown[i], border))
                    .collect(),
                body: body.clone(),
                mass: density * grid.cell_volume(),
            })
            .collect();
        let mut system = Self {
            cells,
            tension,
            lift,
            diagonal,
            neighbors,
            weights,
            bodies,
            pivots: Vec::new(),
        };
        system.factorize();
        system
    }

    /// Couplages de l'inconnue `k` : voisine et poids.
    fn couplings(&self, k: usize) -> impl Iterator<Item = (usize, f64)> {
        self.neighbors[k]
            .into_iter()
            .zip(self.weights[k])
            .filter(|&(j, _)| j != NONE)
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

    /// Ajoute à `product` l'effet de la réaction des corps au potentiel `x`.
    fn react(&self, x: &[f64], product: &mut [f64]) {
        for reaction in &self.bodies {
            reaction.react(x, product);
        }
    }

    /// Impulsion et moment d'impulsion que chaque corps reçoit du potentiel
    /// `solution`, donné sur toute la grille.
    pub(crate) fn impulses(&self, solution: &[f64]) -> Vec<[DVec3; 2]> {
        self.bodies
            .iter()
            .map(|reaction| reaction.impulse(|k| solution[self.cells[k]]))
            .collect()
    }

    /// Ajoute à `source` l'effet de la tension de surface pendant `duration`.
    pub(crate) fn pull(&self, source: &mut [f64], duration: f64) {
        for (&i, lift) in self.cells.iter().zip(&self.lift) {
            source[i] += duration * lift;
        }
    }

    pub(crate) fn tension(&self) -> &Tension {
        &self.tension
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
        let mut product = compute.map(n, |k| self.row(&x, k));
        self.react(&x, &mut product);
        let mut residual = compute.map(n, |k| source[self.cells[k]] - product[k]);
        let largest = |r: &[f64]| r.iter().fold(0.0, |m: f64, r| m.max(r.abs()));
        let mut z = vec![0.0; n];
        self.precondition(&residual, &mut z);
        let mut direction = z.clone();
        let mut energy = compute.sum(n, |k| z[k] * residual[k]);
        let mut iterations = 0;
        while largest(&residual) > tolerance {
            compute.for_each_mut(&mut product, |k, p| *p = self.row(&direction, k));
            self.react(&direction, &mut product);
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
