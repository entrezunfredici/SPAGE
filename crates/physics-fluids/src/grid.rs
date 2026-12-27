//! Grille décalée et bords.

use engine_core::DVec3;

use crate::FluidError;

/// Comportement des deux bords d'un axe.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Boundary {
    /// Ce qui sort d'un côté rentre de l'autre. Un axe périodique d'une seule
    /// maille est une direction d'invariance : `[n, m, 1]` est un problème plan.
    Periodic,
    /// Deux parois imperméables où le fluide adhère. `low` et `high` sont leurs
    /// vitesses (m/s), parallèles à la paroi : leur composante le long de l'axe
    /// doit être nulle.
    Walls {
        /// Vitesse de la paroi du côté des petites coordonnées.
        low: DVec3,
        /// Vitesse de la paroi du côté des grandes coordonnées.
        high: DVec3,
    },
}

impl Boundary {
    /// Deux parois immobiles.
    pub const STILL: Self = Self::Walls {
        low: DVec3::ZERO,
        high: DVec3::ZERO,
    };
}

/// Grille régulière dont un coin est à l'origine. La pression est au centre des
/// mailles, chaque composante de la vitesse au centre des faces qu'elle traverse
/// (Harlow et Welch).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Grid {
    pub(crate) cells: [usize; 3],
    pub(crate) spacing: [f64; 3],
    pub(crate) boundaries: [Boundary; 3],
}

impl Grid {
    /// `cells` mailles par axe, de côtés `spacing` (m).
    pub fn new(
        cells: [usize; 3],
        spacing: [f64; 3],
        boundaries: [Boundary; 3],
    ) -> Result<Self, FluidError> {
        let count = cells[0]
            .checked_mul(cells[1])
            .and_then(|n| n.checked_mul(cells[2]));
        if count.is_none_or(|n| n == 0) {
            return Err(FluidError::InvalidGrid("au moins une maille par axe"));
        }
        if count.is_some_and(|n| n >= u32::MAX as usize) {
            return Err(FluidError::InvalidGrid("moins de 2³² mailles"));
        }
        if !spacing.iter().all(|h| h.is_finite() && *h > 0.0) {
            return Err(FluidError::InvalidGrid("côtés strictement positifs"));
        }
        for (axis, boundary) in boundaries.iter().enumerate() {
            if let Boundary::Walls { low, high } = boundary {
                if !(low.is_finite() && high.is_finite()) {
                    return Err(FluidError::InvalidGrid("vitesses de paroi finies"));
                }
                if low[axis] != 0.0 || high[axis] != 0.0 {
                    return Err(FluidError::InvalidGrid(
                        "une paroi ne se déplace que parallèlement à elle-même",
                    ));
                }
            }
        }
        Ok(Self {
            cells,
            spacing,
            boundaries,
        })
    }

    /// Nombre de mailles par axe.
    pub fn cells(&self) -> [usize; 3] {
        self.cells
    }

    /// Côtés d'une maille, en m.
    pub fn spacing(&self) -> DVec3 {
        DVec3::from_array(self.spacing)
    }

    /// Nombre total de mailles.
    #[allow(clippy::len_without_is_empty)] // une grille n'est jamais vide
    pub fn len(&self) -> usize {
        self.cells.iter().product()
    }

    /// Indice de la maille, ou `None` hors de la grille. `x` varie le plus vite.
    pub fn index(&self, cell: [usize; 3]) -> Option<usize> {
        let [nx, ny, _] = self.cells;
        (0..3)
            .all(|axis| cell[axis] < self.cells[axis])
            .then(|| cell[0] + nx * (cell[1] + ny * cell[2]))
    }

    /// Centre de la maille (m), où se trouve la pression.
    pub fn cell_center(&self, index: usize) -> DVec3 {
        let at = self.coordinates(index);
        DVec3::from_array(std::array::from_fn(|a| {
            (at[a] as f64 + 0.5) * self.spacing[a]
        }))
    }

    /// Centre de la face de la maille du côté des petites coordonnées de `axis`
    /// (m), où se trouve cette composante de la vitesse.
    pub fn face_center(&self, axis: usize, index: usize) -> DVec3 {
        let mut center = self.cell_center(index);
        center[axis] = self.coordinates(index)[axis] as f64 * self.spacing[axis];
        center
    }

    /// Volume d'une maille, en m³.
    pub fn cell_volume(&self) -> f64 {
        self.spacing.iter().product()
    }

    /// Part de chaque maille où `level(x)` est positif : liquide de départ d'une
    /// [`crate::FreeSurfaceFlow`]. `level` est continu et vaut à peu près la
    /// distance à la surface (m), positive dans le liquide ; exact pour un plan
    /// parallèle à la grille, sinon échantillonné à 1/16 de maille.
    pub fn fractions(&self, level: impl Fn(DVec3) -> f64) -> Vec<f64> {
        const PARTS: usize = 16;
        let parts: [usize; 3] =
            std::array::from_fn(|a| if self.is_invariant(a) { 1 } else { PARTS });
        let size = DVec3::from_array(self.spacing);
        let reach = 0.5 * size.length();
        (0..self.len())
            .map(|i| {
                let center = self.cell_center(i);
                let middle = level(center);
                if middle.abs() > 2.0 * reach {
                    return if middle > 0.0 { 1.0 } else { 0.0 };
                }
                let mut sum = 0.0;
                for part in 0..parts.iter().product() {
                    let at = [
                        part % parts[0],
                        part / parts[0] % parts[1],
                        part / (parts[0] * parts[1]),
                    ];
                    let offset = DVec3::from_array(std::array::from_fn(|a| {
                        (at[a] as f64 + 0.5) / parts[a] as f64 - 0.5
                    }));
                    let x = center + offset * size;
                    // Pente par rapport à la direction de la surface : la petite
                    // maille est coupée par un plan, pas comptée en tout ou rien.
                    let slope: f64 = (0..3)
                        .filter(|&a| parts[a] > 1)
                        .map(|a| {
                            let mut step = DVec3::ZERO;
                            step[a] = 0.5 * size[a] / parts[a] as f64;
                            (level(x + step) - level(x - step)).abs()
                        })
                        .sum();
                    let here = level(x);
                    sum += if slope > 0.0 {
                        (0.5 + here / slope).clamp(0.0, 1.0)
                    } else if here > 0.0 {
                        1.0
                    } else {
                        0.0
                    };
                }
                sum / parts.iter().product::<usize>() as f64
            })
            .collect()
    }

    pub(crate) fn coordinates(&self, index: usize) -> [usize; 3] {
        let [nx, ny, _] = self.cells;
        let (row, layer) = (index / nx, index / (nx * ny));
        [index - row * nx, row - layer * ny, layer]
    }

    pub(crate) fn stride(&self, axis: usize) -> usize {
        self.cells[..axis].iter().product()
    }

    pub(crate) fn is_periodic(&self, axis: usize) -> bool {
        self.boundaries[axis] == Boundary::Periodic
    }

    /// Vrai si rien ne varie le long de l'axe.
    pub(crate) fn is_invariant(&self, axis: usize) -> bool {
        self.cells[axis] == 1 && self.is_periodic(axis)
    }

    /// Vrai si la face basse de la maille est une paroi.
    pub(crate) fn is_wall_face(&self, axis: usize, coordinate: usize) -> bool {
        coordinate == 0 && !self.is_periodic(axis)
    }

    /// Mailles dont le centre ou une face basse peut être à moins de `reach` (m) de
    /// `center`, par indice croissant : une boîte, sans tenir compte des bords
    /// périodiques.
    pub(crate) fn around(&self, center: DVec3, reach: f64) -> Vec<usize> {
        let [xs, ys, zs] = std::array::from_fn(|a| {
            let (at, reach) = (center[a] / self.spacing[a], reach / self.spacing[a]);
            let first = (at - reach - 1.0).floor().max(0.0) as usize;
            let end = ((at + reach + 1.0).ceil().max(0.0) as usize).min(self.cells[a]);
            // Rien ne varie le long d'un axe d'invariance, mais la distance s'y compte.
            first.min(end)..end
        });
        let [nx, ny, _] = self.cells;
        let mut cells = Vec::with_capacity(xs.len() * ys.len() * zs.len());
        for z in zs {
            for y in ys.clone() {
                cells.extend(xs.clone().map(|x| x + nx * (y + ny * z)));
            }
        }
        cells
    }

    /// Maille suivante, ou `None` contre une paroi. `at` est la coordonnée de la
    /// maille le long de l'axe.
    pub(crate) fn next(&self, index: usize, axis: usize, at: usize) -> Option<usize> {
        let stride = self.stride(axis);
        if at + 1 < self.cells[axis] {
            Some(index + stride)
        } else {
            self.is_periodic(axis).then(|| index - at * stride)
        }
    }

    /// Maille précédente, ou `None` contre une paroi.
    pub(crate) fn previous(&self, index: usize, axis: usize, at: usize) -> Option<usize> {
        let stride = self.stride(axis);
        if at > 0 {
            Some(index - stride)
        } else {
            self.is_periodic(axis)
                .then(|| index + (self.cells[axis] - 1) * stride)
        }
    }

    /// Maille voisine vers les grandes coordonnées (`forward`) ou les petites.
    pub(crate) fn neighbor(&self, index: usize, axis: usize, forward: bool) -> Option<usize> {
        // Une seule coordonnée : cette fonction est appelée partout.
        let [nx, ny, _] = self.cells;
        let at = match axis {
            0 => index % nx,
            1 => index / nx % ny,
            _ => index / (nx * ny),
        };
        if forward {
            self.next(index, axis, at)
        } else {
            self.previous(index, axis, at)
        }
    }
}

/// Grille dont les voisines de chaque maille sont rangées d'avance : les retrouver par
/// divisions coûtait plus que les calculs qui les lisent.
#[derive(Debug, Clone)]
pub(crate) struct Links {
    grid: Grid,
    /// Côtés bas puis haut de chaque axe ; [`Links::NONE`] contre une paroi.
    table: std::sync::Arc<[[u32; 6]]>,
}

impl Links {
    const NONE: u32 = u32::MAX;

    pub(crate) fn new(grid: Grid) -> Self {
        let table = (0..grid.len())
            .map(|i| {
                std::array::from_fn(|k| {
                    (grid.neighbor(i, k / 2, k % 2 == 1))
                        .and_then(|j| u32::try_from(j).ok())
                        .unwrap_or(Self::NONE)
                })
            })
            .collect();
        Self { grid, table }
    }

    /// Comme [`Grid::neighbor`].
    pub(crate) fn neighbor(&self, index: usize, axis: usize, forward: bool) -> Option<usize> {
        let j = self.table[index][2 * axis + usize::from(forward)];
        (j != Self::NONE).then_some(j as usize)
    }
}

impl std::ops::Deref for Links {
    type Target = Grid;

    fn deref(&self) -> &Grid {
        &self.grid
    }
}
