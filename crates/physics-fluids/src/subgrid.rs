//! Tourbillons plus petits que la maille : modèle de Smagorinsky.

use engine_core::Compute;

use crate::{FluidError, flow::Faces, flow::beyond, gas::HEAVY, grid::Links};

/// Viscosité turbulente `(C Δ)² |S|`, au centre des mailles.
#[derive(Debug, Clone)]
pub(crate) struct Subgrid {
    /// `(C Δ)²`, en m².
    area: f64,
    pub(crate) prandtl: f64,
    /// En m²/s.
    pub(crate) viscosity: Vec<f64>,
    /// Cisaillement sur l'arête commune aux faces basses `b` et `c` de chaque maille,
    /// rangé selon l'axe restant.
    pub(crate) shears: [Vec<f64>; 3],
}

impl Subgrid {
    pub(crate) fn new(grid: &Links, constant: f64, prandtl: f64) -> Result<Self, FluidError> {
        if !(constant.is_finite() && constant >= 0.0 && prandtl.is_finite() && prandtl > 0.0) {
            return Err(FluidError::InvalidInput(
                "constante de Smagorinsky positive, Prandtl turbulent strictement positif",
            ));
        }
        let axes: Vec<f64> = (0..3)
            .filter(|&a| !grid.is_invariant(a))
            .map(|a| grid.spacing[a])
            .collect();
        let size = axes
            .iter()
            .product::<f64>()
            .powf(1.0 / axes.len().max(1) as f64);
        Ok(Self {
            area: (constant * size).powi(2),
            prandtl,
            viscosity: vec![0.0; grid.len()],
            shears: std::array::from_fn(|_| vec![0.0; grid.len()]),
        })
    }

    pub(crate) fn update(&mut self, compute: &Compute, grid: &Links, velocity: &Faces, slip: bool) {
        shear_all(compute, grid, velocity, slip, &mut self.shears);
        let (area, shears) = (self.area, &self.shears);
        compute.for_each_mut_from(HEAVY, &mut self.viscosity, |i, v| {
            *v = area * strain(grid, velocity, shears, slip, i);
        });
    }

    /// Plus grande viscosité turbulente, en m²/s.
    pub(crate) fn most(&self) -> f64 {
        self.viscosity.iter().copied().fold(0.0, f64::max)
    }

    /// `∇·(2 ν_t S)` pour la composante `a`, à la face basse de la maille `i`.
    pub(crate) fn force(
        &self,
        grid: &Links,
        velocity: &Faces,
        slip: bool,
        a: usize,
        i: usize,
    ) -> f64 {
        // Contre une paroi, les tourbillons s'éteignent : pas de frottement turbulent.
        friction(
            grid,
            &self.viscosity,
            &self.shears,
            velocity,
            slip,
            a,
            i,
            |_, _| 0.0,
        )
    }
}

/// Cisaillement de toutes les arêtes, rangé comme dans [`Subgrid`].
pub(crate) fn shear_all(
    compute: &Compute,
    grid: &Links,
    velocity: &Faces,
    slip: bool,
    shears: &mut [Vec<f64>; 3],
) {
    for (axis, shears) in shears.iter_mut().enumerate() {
        let (a, b) = ((axis + 1) % 3, (axis + 2) % 3);
        shears.resize(grid.len(), 0.0);
        compute.for_each_mut_from(HEAVY, shears, |i, s| {
            let at = grid.coordinates(i).map(|c| c as isize);
            *s = shear(grid, velocity, slip, a, b, at);
        });
    }
}

/// `∇·(2 μ S)` pour la composante `a`, à la face basse de la maille `i`, où la viscosité
/// `mu` est donnée par maille, et `wall(b, haut)` sur les parois de l'axe `b`.
#[allow(clippy::too_many_arguments)]
pub(crate) fn friction(
    grid: &Links,
    mu: &[f64],
    shears: &[Vec<f64>; 3],
    velocity: &Faces,
    slip: bool,
    a: usize,
    i: usize,
    wall: impl Fn(usize, bool) -> f64,
) -> f64 {
    let at = grid.coordinates(i).map(|c| c as isize);
    let Some(behind) = grid.neighbor(i, a, false) else {
        return 0.0;
    };
    (0..3)
        .filter(|&b| !grid.is_invariant(b))
        .map(|b| {
            let h = grid.spacing[b];
            if a == b {
                let mut before = at;
                before[a] -= 1;
                let pull = |cell: usize, at| 2.0 * mu[cell] * stretch(grid, velocity, slip, a, at);
                return (pull(i, at) - pull(behind, before)) / h;
            }
            let rub = |high: bool| {
                let edges = &shears[3 - a - b];
                let Some(side) = grid.neighbor(i, b, high) else {
                    let mu = wall(b, high);
                    if mu == 0.0 {
                        return 0.0;
                    }
                    // Une arête posée sur la paroi haute n'est pas rangée.
                    let mut edge = at;
                    edge[b] += isize::from(high);
                    return mu * shear(grid, velocity, slip, a, b, edge);
                };
                let corner = grid.neighbor(side, a, false).unwrap_or(side);
                let mean = 0.25 * (mu[i] + mu[behind] + mu[side] + mu[corner]);
                mean * edges[if high { side } else { i }]
            };
            (rub(true) - rub(false)) / h
        })
        .sum()
}

/// `∂u_a/∂x_a` au centre de la maille.
fn stretch(grid: &Links, velocity: &Faces, slip: bool, a: usize, at: [isize; 3]) -> f64 {
    let mut after = at;
    after[a] += 1;
    let u = |at| beyond(grid, velocity, slip, a, at);
    (u(after) - u(at)) / grid.spacing[a]
}

/// `∂u_a/∂x_b + ∂u_b/∂x_a` sur l'arête commune aux faces basses `a` et `b`.
fn shear(grid: &Links, velocity: &Faces, slip: bool, a: usize, b: usize, at: [isize; 3]) -> f64 {
    let slope = |a: usize, b: usize| {
        let mut before = at;
        before[b] -= 1;
        let u = |at| beyond(grid, velocity, slip, a, at);
        (u(at) - u(before)) / grid.spacing[b]
    };
    slope(a, b) + slope(b, a)
}

/// `|S| = √(2 S_ij S_ij)` au centre de la maille, en 1/s.
fn strain(grid: &Links, velocity: &Faces, shears: &[Vec<f64>; 3], slip: bool, i: usize) -> f64 {
    let at = grid.coordinates(i).map(|c| c as isize);
    let mut sum = 0.0;
    for (axis, edges) in shears.iter().enumerate() {
        if !grid.is_invariant(axis) {
            sum += 2.0 * stretch(grid, velocity, slip, axis, at).powi(2);
        }
        let (a, b) = ((axis + 1) % 3, (axis + 2) % 3);
        let after = grid.neighbor(i, a, true);
        for (cell, up) in [(Some(i), 0), (after, 1)] {
            for high in [false, true] {
                let corner = cell.and_then(|c| {
                    if high {
                        grid.neighbor(c, b, true)
                    } else {
                        Some(c)
                    }
                });
                // Une arête posée sur la paroi haute n'est pas rangée.
                let value = corner.map_or_else(
                    || {
                        let mut edge = at;
                        edge[a] += up;
                        edge[b] += isize::from(high);
                        shear(grid, velocity, slip, a, b, edge)
                    },
                    |c| edges[c],
                );
                sum += 0.25 * value * value;
            }
        }
    }
    sum.sqrt()
}
