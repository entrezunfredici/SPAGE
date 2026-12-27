//! Pression d'un fluide dont la masse volumique varie, ou qui entoure des corps :
//! gradient conjugué, préconditionné par la résolution directe de la boîte pleine.

use engine_core::{Compute, DVec3};

use crate::{
    conjugate::{NotConverged, Reaction},
    flow::Faces,
    grid::Links,
    poisson::Poisson,
};

/// `Σ wᵢⱼ (pᵢ − pⱼ) + réaction des corps = second membre`, où `wᵢⱼ` vaut la part libre
/// de la face divisée par `ρ h²`. Matrice symétrique, positive ou nulle. Le nombre
/// d'itérations ne dépend presque pas de la grille.
#[derive(Debug, Clone)]
pub(crate) struct Weighted<'a> {
    pub(crate) grid: &'a Links,
    pub(crate) compute: &'a Compute,
    pub(crate) poisson: &'a Poisson,
    /// Rangés à la face basse de chaque maille ; nuls sur les parois.
    pub(crate) weights: Faces,
    pub(crate) bodies: Vec<Reaction>,
    /// Masse volumique typique, pour le préconditionneur.
    pub(crate) density: f64,
}

/// Part des liens sous laquelle une maille est presque fermée ; sans effet sur la
/// solution.
const NARROW: f64 = 0.7;

impl Weighted<'_> {
    fn row(&self, x: &[f64], i: usize) -> f64 {
        let mut sum = 0.0;
        for a in (0..3).filter(|&a| !self.grid.is_invariant(a)) {
            if let Some(j) = self.grid.neighbor(i, a, false) {
                sum += self.weights[a][i] * (x[i] - x[j]);
            }
            if let Some(j) = self.grid.neighbor(i, a, true) {
                sum += self.weights[a][j] * (x[i] - x[j]);
            }
        }
        sum
    }

    /// Somme des poids de la maille, et celle d'une maille sans corps ni paroi.
    fn links(&self, i: usize) -> [f64; 2] {
        let mut sums = [0.0; 2];
        for a in (0..3).filter(|&a| !self.grid.is_invariant(a)) {
            let h = self.grid.spacing[a];
            sums[0] += self.weights[a][i];
            sums[0] += self
                .grid
                .neighbor(i, a, true)
                .map_or(0.0, |j| self.weights[a][j]);
            sums[1] += 2.0 / (self.density * h * h);
        }
        sums
    }

    fn product(&self, x: &[f64], out: &mut [f64]) {
        self.compute.for_each_mut(out, |i, p| *p = self.row(x, i));
        for body in &self.bodies {
            body.react(x, out);
        }
    }

    /// Impulsion et moment d'impulsion que la pression donne à chaque corps.
    pub(crate) fn impulses(&self, solution: &[f64]) -> Vec<[DVec3; 2]> {
        (self.bodies.iter())
            .map(|body| body.impulse(|i| solution[i]))
            .collect()
    }

    /// Résout à partir de l'estimation `x`, jusqu'à ce que le plus grand résidu soit
    /// sous `tolerance`.
    pub(crate) fn solve(
        &self,
        source: &[f64],
        x: &mut [f64],
        tolerance: f64,
    ) -> Result<usize, NotConverged> {
        const MOST_ITERATIONS: usize = 1000;
        let (n, compute) = (x.len(), self.compute);
        let mut product = vec![0.0; n];
        self.product(x, &mut product);
        let mut residual = compute.map(n, |i| source[i] - product[i]);
        let largest = |r: &[f64]| r.iter().fold(0.0, |m: f64, r| m.max(r.abs()));
        let mut scratch = vec![0.0; n];
        let mut z = Vec::new();
        // La boîte pleine ignore qu'une maille presque fermée est à peine liée aux autres :
        // sa propre équation la complète.
        let narrow: Vec<(usize, f64)> = if self.bodies.is_empty() {
            Vec::new()
        } else {
            let sums = compute.map(n, |i| self.links(i));
            (sums.into_iter().enumerate())
                .filter(|&(_, [own, full])| own > 0.0 && own < NARROW * full)
                .map(|(i, [own, _])| (i, 1.0 / own))
                .collect()
        };
        let mut precondition = |residual: &[f64], z: &mut Vec<f64>| {
            z.clear();
            z.extend_from_slice(residual);
            self.poisson.solve(compute, z, &mut scratch);
            compute.for_each_mut(z, |_, z| *z *= -self.density);
            for &(i, inverse) in &narrow {
                z[i] += inverse * residual[i];
            }
        };
        precondition(&residual, &mut z);
        let mut direction = z.clone();
        let mut energy = compute.sum(n, |i| z[i] * residual[i]);
        let mut iterations = 0;
        // `max` ignore les valeurs non finies : l'énergie les montre.
        if !energy.is_finite() {
            return Err(NotConverged);
        }
        while largest(&residual) > tolerance {
            self.product(&direction, &mut product);
            let step = energy / compute.sum(n, |i| direction[i] * product[i]);
            iterations += 1;
            if iterations > MOST_ITERATIONS || !step.is_finite() {
                return Err(NotConverged);
            }
            compute.for_each_mut(x, |i, x| *x += step * direction[i]);
            compute.for_each_mut(&mut residual, |i, r| *r -= step * product[i]);
            precondition(&residual, &mut z);
            let next = compute.sum(n, |i| z[i] * residual[i]);
            let turn = next / energy;
            energy = next;
            compute.for_each_mut(&mut direction, |i, d| *d = z[i] + turn * *d);
        }
        Ok(iterations)
    }
}
