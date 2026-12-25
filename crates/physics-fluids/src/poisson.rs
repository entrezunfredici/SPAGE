//! Résolution directe de `∇²φ = d` au centre des mailles.
//!
//! Sur une grille régulière, le laplacien est une somme d'opérateurs à une
//! dimension dont les vecteurs propres sont connus : cosinus entre deux parois
//! (flux nul), sinus et cosinus sur un axe périodique. On passe dans cette base
//! axe par axe, on divise par la valeur propre, on revient. Pas d'itération, donc
//! pas de tolérance à choisir ; coût `2 N (nx + ny + nz)`.

use std::f64::consts::PI;

use engine_core::Compute;

use crate::Grid;

#[derive(Debug, Clone)]
pub(crate) struct Poisson {
    grid: Grid,
    /// Vecteurs propres orthonormés de chaque axe, rangés par lignes ; vide si
    /// l'axe n'a qu'une maille.
    modes: [Vec<f64>; 3],
    /// Transposées des précédentes.
    transposed: [Vec<f64>; 3],
    /// Valeurs propres de chaque axe (1/m²), négatives ou nulles.
    eigenvalues: [Vec<f64>; 3],
}

impl Poisson {
    pub(crate) fn new(grid: Grid) -> Self {
        let axes: [_; 3] = std::array::from_fn(|axis| {
            let n = grid.cells[axis];
            axis_modes(n, grid.spacing[axis], grid.is_periodic(axis))
        });
        let modes: [Vec<f64>; 3] = std::array::from_fn(|a| axes[a].0.clone());
        let transposed = std::array::from_fn(|axis| {
            let n = grid.cells[axis];
            (0..modes[axis].len())
                .map(|i| modes[axis][i % n * n + i / n])
                .collect()
        });
        Self {
            grid,
            transposed,
            modes,
            eigenvalues: axes.map(|(_, values)| values),
        }
    }

    /// Remplace `d` par la solution `φ` de moyenne nulle. La moyenne de `d`, que
    /// le laplacien ne peut pas produire, est ignorée. `scratch` : même taille.
    pub(crate) fn solve(&self, compute: &Compute, d: &mut Vec<f64>, scratch: &mut Vec<f64>) {
        for axis in 0..3 {
            let pair = [&self.modes[axis][..], &self.transposed[axis]];
            self.apply(compute, axis, pair, d, scratch);
        }
        compute.for_each_mut(d, |i, value| {
            let at = self.grid.coordinates(i);
            let sum: f64 = (0..3).map(|a| self.eigenvalues[a][at[a]]).sum();
            *value = if i == 0 { 0.0 } else { *value / sum };
        });
        for axis in 0..3 {
            let pair = [&self.transposed[axis][..], &self.modes[axis]];
            self.apply(compute, axis, pair, d, scratch);
        }
    }

    /// Multiplie par `matrix` (de transposée `transposed`) le long d'un axe, par
    /// combinaisons de lignes entières selon `x` : la mémoire est lue dans l'ordre
    /// et le calcul se vectorise.
    fn apply(
        &self,
        compute: &Compute,
        axis: usize,
        [matrix, transposed]: [&[f64]; 2],
        values: &mut Vec<f64>,
        scratch: &mut Vec<f64>,
    ) {
        if matrix.is_empty() {
            return;
        }
        let (n, stride) = (self.grid.cells[axis], self.grid.stride(axis));
        let width = self.grid.cells[0];
        let input: &[f64] = values;
        let mut lines: Vec<&mut [f64]> = scratch.chunks_mut(width).collect();
        // Au moins 2048 mailles pour répartir, comme `Compute` par défaut.
        compute.for_each_mut_from(2048_usize.div_ceil(width), &mut lines, |line, out| {
            let start = line * width;
            out.fill(0.0);
            let mut add = |weight: f64, row: &[f64]| {
                for (o, x) in out.iter_mut().zip(row) {
                    *o += weight * x;
                }
            };
            if axis == 0 {
                for (j, x) in input[start..start + width].iter().enumerate() {
                    add(*x, &transposed[j * n..(j + 1) * n]);
                }
            } else {
                let row = start / stride % n;
                let first = start - row * stride;
                for (j, m) in matrix[row * n..(row + 1) * n].iter().enumerate() {
                    let from = first + j * stride;
                    add(*m, &input[from..from + width]);
                }
            }
        });
        std::mem::swap(values, scratch);
    }
}

/// Vecteurs propres (par lignes) et valeurs propres du laplacien à une
/// dimension. Le mode 0 est la constante, de valeur propre exactement nulle.
fn axis_modes(n: usize, spacing: f64, periodic: bool) -> (Vec<f64>, Vec<f64>) {
    if n == 1 {
        return (Vec::new(), vec![0.0]);
    }
    let size = n as f64;
    let mut modes = Vec::with_capacity(n * n);
    let mut values = Vec::with_capacity(n);
    for k in 0..n {
        // Nombre d'onde, en radians par maille.
        let wave = if periodic {
            2.0 * PI * k.div_ceil(2) as f64 / size
        } else {
            PI * k as f64 / size
        };
        // Sur un axe périodique : constante, puis paires cosinus et sinus, puis
        // l'alternance +1, −1 si `n` est pair.
        let alone = k == 0 || (periodic && k + 1 == n && n.is_multiple_of(2));
        let scale = if alone {
            1.0 / size.sqrt()
        } else {
            (2.0 / size).sqrt()
        };
        for j in 0..n {
            let j = j as f64;
            modes.push(
                scale
                    * if !periodic {
                        (wave * (j + 0.5)).cos()
                    } else if alone || k % 2 == 1 {
                        (wave * j).cos()
                    } else {
                        (wave * j).sin()
                    },
            );
        }
        let half = 2.0 * (wave / 2.0).sin() / spacing;
        values.push(-half * half);
    }
    (modes, values)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Boundary;

    #[test]
    fn the_solution_has_the_asked_laplacian() {
        // Tailles paires et impaires, une et deux mailles, bords mélangés.
        let (p, w) = (Boundary::Periodic, Boundary::STILL);
        for (cells, boundaries) in [
            ([8, 7, 5], [p, p, w]),
            ([6, 1, 9], [w, p, p]),
            ([2, 5, 1], [p, w, w]),
            ([5, 4, 3], [w, w, w]),
        ] {
            let grid = Grid::new(cells, [0.1, 0.2, 0.15], boundaries).unwrap();
            let n = grid.len();
            let mut d: Vec<f64> = (0..n).map(|i| ((i * i) as f64 * 0.7).sin()).collect();
            let mean = d.iter().sum::<f64>() / n as f64;
            d.iter_mut().for_each(|x| *x -= mean);
            let (mut phi, mut scratch) = (d.clone(), vec![0.0; n]);
            Poisson::new(grid).solve(&Compute::serial(), &mut phi, &mut scratch);
            for i in 0..n {
                let at = grid.coordinates(i);
                let laplacian: f64 = (0..3)
                    .map(|a| {
                        let flux = |j: Option<usize>| j.map_or(0.0, |j| phi[j] - phi[i]);
                        (flux(grid.next(i, a, at[a])) + flux(grid.previous(i, a, at[a])))
                            / (grid.spacing[a] * grid.spacing[a])
                    })
                    .sum();
                assert!((laplacian - d[i]).abs() < 1e-12, "{cells:?} maille {i}");
            }
            assert!(phi.iter().sum::<f64>().abs() < 1e-13);
        }
    }
}
