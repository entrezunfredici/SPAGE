//! Viscosité d'un liquide à surface libre : étape implicite, écrite comme un
//! minimum (Batty et Bridson, 2008). Voir
//! `.agents/knowledge/physics/fluid-dynamics/free-surface.md`.

use engine_core::{Compute, DMat3, DVec3};

use crate::{
    Grid,
    body::{Body, Immersion},
    conjugate::NotConverged,
    flow::Faces,
};

/// Distance au corps, en mailles, sous laquelle une face le suit : le lien serait
/// trop raide.
const CLOSEST: f64 = 0.01;

/// Vitesses du liquide aux faces, et de translation et rotation des corps ; ou les
/// efforts qui leur correspondent.
#[derive(Debug, Clone)]
pub(crate) struct Motion {
    pub(crate) faces: Faces,
    pub(crate) bodies: Vec<[DVec3; 2]>,
}

/// Minimum de `Σ m/2 |u − u*|² + dt ∫ ν D:D`, divisé par la masse d'une maille
/// pleine. L'absence de frottement à la surface libre en découle, et une rotation
/// d'ensemble n'est pas freinée. Une face dont le centre est dans un corps
/// suit ce corps ; une face proche lui est liée selon sa distance. L'effort lui est
/// rendu.
pub(crate) struct Viscous<'a> {
    grid: &'a Grid,
    compute: &'a Compute,
    bodies: &'a [Body],
    /// Pour chaque corps, les faces dont le centre est dedans : axe, maille.
    covers: Vec<Vec<(usize, usize)>>,
    /// Et les faces proches : axe, maille, raideur du lien.
    ties: Vec<Vec<(usize, usize, f64)>>,
    /// Masse d'une maille pleine, en kg.
    unit: f64,
    /// Part de liquide portée par chaque face.
    mass: Faces,
    /// `2 ν dt` fois la part de liquide de chaque maille.
    stretch: Vec<f64>,
    /// `ν dt` fois la part de liquide autour de chaque arête, rangée par axe
    /// parallèle ; nul sur les parois.
    shear: [Vec<f64>; 3],
    /// Adhérence aux parois parallèles à la face.
    walls: Faces,
    /// Inverse de la diagonale : préconditionneur.
    faces: Faces,
    /// Le même pour les corps ; nul le long d'un axe tenu.
    inverse: Vec<(DVec3, DMat3)>,
}

impl<'a> Viscous<'a> {
    /// `known` : faces dont la vitesse est gardée d'un pas à l'autre. Les autres sont
    /// prolongées : leur liquide est porté par les faces gardées voisines, sans quoi
    /// son poids manquerait au frottement de toute la couche. `amount` vaut `ν dt`
    /// (m²).
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn new(
        grid: &'a Grid,
        compute: &'a Compute,
        fraction: &[f64],
        immersion: &Immersion,
        bodies: &'a [Body],
        known: &[Vec<bool>; 3],
        density: f64,
        amount: f64,
    ) -> Self {
        let n = grid.len();
        let c = fraction;
        let mut covers = vec![Vec::new(); bodies.len()];
        let mut ties = covers.iter().map(|_| Vec::new()).collect::<Vec<_>>();
        let mut known = known.clone();
        let near = grid.spacing.into_iter().fold(f64::MAX, f64::min);
        for axis in (0..3).filter(|&a| !bodies.is_empty() && !grid.is_invariant(a)) {
            let closest = compute.map(n, |i| {
                grid.previous(i, axis, grid.coordinates(i)[axis])?;
                let x = grid.face_center(axis, i);
                (bodies.iter().enumerate())
                    .filter(|(_, body)| !body.is_beyond(x, near))
                    .map(|(k, body)| (k, body.distance(x).0))
                    .min_by(|a, b| a.1.total_cmp(&b.1))
                    .filter(|(_, distance)| *distance < near)
            });
            for (i, found) in closest.into_iter().enumerate() {
                let Some((k, distance)) = found else { continue };
                if distance <= CLOSEST * near {
                    covers[k].push((axis, i));
                    known[axis][i] = false;
                } else {
                    // La face voisine, dans le corps, compte déjà pour une maille.
                    let hold = amount * (1.0 / (near * distance) - 1.0 / (near * near));
                    let before = grid.neighbor(i, axis, false).unwrap_or(i);
                    ties[k].push((axis, i, hold * 0.5 * (c[i] + c[before])));
                }
            }
        }
        let mass = std::array::from_fn(|axis| {
            if grid.is_invariant(axis) {
                return vec![0.0; n];
            }
            let own = compute.map(n, |i| {
                grid.previous(i, axis, grid.coordinates(i)[axis])
                    .map_or(0.0, |j| 0.5 * immersion.open(axis, i) * (c[i] + c[j]))
            });
            let known = &known[axis];
            let mut mass = own.clone();
            for i in (0..n).filter(|&i| !known[i] && own[i] > 0.0) {
                let bearers = || {
                    (0..3)
                        .filter(|&b| !grid.is_invariant(b))
                        .flat_map(|b| [false, true].map(|forward| grid.neighbor(i, b, forward)))
                        .flatten()
                        .filter(|&j| known[j])
                };
                let count = bearers().count();
                if count > 0 {
                    mass[i] -= own[i];
                    for j in bearers() {
                        mass[j] += own[i] / count as f64;
                    }
                }
            }
            mass
        });
        let shear = std::array::from_fn(|along| {
            let (a, b) = others(along);
            if grid.is_invariant(a) || grid.is_invariant(b) {
                return vec![0.0; n];
            }
            compute.map(n, |i| {
                let at = grid.coordinates(i);
                let Some(left) = grid.previous(i, a, at[a]) else {
                    return 0.0;
                };
                let (Some(below), Some(corner)) =
                    (grid.previous(i, b, at[b]), grid.previous(left, b, at[b]))
                else {
                    return 0.0;
                };
                0.25 * amount * (c[i] + c[left] + c[below] + c[corner])
            })
        });
        let walls = std::array::from_fn(|axis| {
            compute.map(n, |i| {
                let at = grid.coordinates(i);
                let Some(j) = grid.previous(i, axis, at[axis]) else {
                    return 0.0;
                };
                // La paroi est à une demi-maille, sur une demi-maille d'épaisseur.
                (0..3)
                    .filter(|&b| b != axis && !grid.is_periodic(b))
                    .map(|b| {
                        let sides =
                            usize::from(at[b] == 0) + usize::from(at[b] + 1 == grid.cells[b]);
                        amount * sides as f64 * (c[i] + c[j]) / grid.spacing[b].powi(2)
                    })
                    .sum()
            })
        });
        let mut system = Self {
            grid,
            compute,
            bodies,
            covers,
            ties,
            unit: density * grid.cell_volume(),
            mass,
            stretch: c.iter().map(|c| 2.0 * amount * c).collect(),
            shear,
            walls,
            faces: Default::default(),
            inverse: Vec::new(),
        };
        system.precondition();
        system
    }

    fn precondition(&mut self) {
        let grid = self.grid;
        let stiffness: Faces = std::array::from_fn(|axis| {
            self.compute.map(grid.len(), |i| {
                let at = grid.coordinates(i);
                let Some(j) = grid
                    .previous(i, axis, at[axis])
                    .filter(|_| !grid.is_invariant(axis))
                else {
                    return 0.0;
                };
                let square = |a: usize| grid.spacing[a] * grid.spacing[a];
                let mut sum =
                    self.walls[axis][i] + (self.stretch[i] + self.stretch[j]) / square(axis);
                for b in (0..3).filter(|&b| b != axis && !grid.is_invariant(b)) {
                    let shear = &self.shear[3 - axis - b];
                    sum +=
                        (shear[i] + grid.next(i, b, at[b]).map_or(0.0, |k| shear[k])) / square(b);
                }
                sum
            })
        });
        let mut held = stiffness.clone();
        for &(axis, i, hold) in self.ties.iter().flatten() {
            held[axis][i] += hold;
        }
        for &(axis, i) in self.covers.iter().flatten() {
            held[axis][i] = 0.0;
        }
        self.faces = std::array::from_fn(|axis| {
            self.compute.map(grid.len(), |i| {
                let sum = self.mass[axis][i] + held[axis][i];
                if sum > 0.0 { 1.0 / sum } else { 0.0 }
            })
        });

        self.inverse = self
            .bodies
            .iter()
            .zip(self.covers.iter().zip(&self.ties))
            .map(|(body, (cover, ties))| {
                let mut slide = DVec3::splat(body.mass() / self.unit);
                let mut turn = body.world_inertia() * (1.0 / self.unit);
                let covered = cover.iter().map(|&(axis, i)| (axis, i, stiffness[axis][i]));
                for (axis, i, hold) in covered.chain(ties.iter().copied()) {
                    let lever = self.lever(body, axis, i);
                    slide[axis] += hold;
                    turn +=
                        DMat3::from_cols(lever * lever.x, lever * lever.y, lever * lever.z) * hold;
                }
                let free = body.free_axes();
                (
                    free / slide,
                    if body.spins() {
                        turn.inverse()
                    } else {
                        DMat3::ZERO
                    },
                )
            })
            .collect();
    }

    /// Effet d'une rotation unité sur la face `i`, le long de `axis`.
    fn lever(&self, body: &Body, axis: usize, i: usize) -> DVec3 {
        let mut along = DVec3::ZERO;
        along[axis] = 1.0;
        (self.grid.face_center(axis, i) - body.position).cross(along)
    }

    /// Vitesse du corps `k` à la face `i`.
    fn speed(&self, k: usize, [slide, turn]: &[DVec3; 2], axis: usize, i: usize) -> f64 {
        slide[axis] + turn.dot(self.lever(&self.bodies[k], axis, i))
    }

    /// Donne aux faces couvertes la vitesse de leur corps.
    fn follow(&self, bodies: &[[DVec3; 2]], faces: &mut Faces) {
        for (k, cover) in self.covers.iter().enumerate() {
            for &(axis, i) in cover {
                faces[axis][i] = self.speed(k, &bodies[k], axis, i);
            }
        }
    }

    /// Frottement visqueux qui s'oppose au mouvement `motion`.
    fn friction(&self, motion: &Motion) -> Motion {
        let (grid, compute, n) = (self.grid, self.compute, self.grid.len());
        let mixed: Faces;
        let u = if self.bodies.is_empty() {
            &motion.faces
        } else {
            let mut faces = motion.faces.clone();
            self.follow(&motion.bodies, &mut faces);
            mixed = faces;
            &mixed
        };
        let stretch: Faces = std::array::from_fn(|a| {
            if grid.is_invariant(a) {
                return Vec::new();
            }
            compute.map(n, |i| {
                if self.stretch[i] == 0.0 {
                    return 0.0;
                }
                let after = grid
                    .next(i, a, grid.coordinates(i)[a])
                    .map_or(0.0, |j| u[a][j]);
                self.stretch[i] * (after - u[a][i]) / grid.spacing[a]
            })
        });
        let shear: Faces = std::array::from_fn(|along| {
            let (a, b) = others(along);
            compute.map(n, |i| {
                let weight = self.shear[along][i];
                if weight == 0.0 {
                    return 0.0;
                }
                let at = grid.coordinates(i);
                let (left, below) = (grid.previous(i, a, at[a]), grid.previous(i, b, at[b]));
                let (Some(left), Some(below)) = (left, below) else {
                    return 0.0;
                };
                weight
                    * ((u[a][i] - u[a][below]) / grid.spacing[b]
                        + (u[b][i] - u[b][left]) / grid.spacing[a])
            })
        });
        let mut faces: Faces = std::array::from_fn(|axis| {
            if grid.is_invariant(axis) {
                return vec![0.0; n];
            }
            compute.map(n, |i| {
                let at = grid.coordinates(i);
                let Some(j) = grid.previous(i, axis, at[axis]) else {
                    return 0.0;
                };
                let mut sum = self.walls[axis][i] * u[axis][i]
                    + (stretch[axis][j] - stretch[axis][i]) / grid.spacing[axis];
                for b in (0..3).filter(|&b| b != axis && !grid.is_invariant(b)) {
                    let shear = &shear[3 - axis - b];
                    let after = grid.next(i, b, at[b]).map_or(0.0, |k| shear[k]);
                    sum += (shear[i] - after) / grid.spacing[b];
                }
                sum
            })
        });
        let bodies = (self.bodies.iter().enumerate())
            .map(|(k, body)| {
                let mut sum = [DVec3::ZERO; 2];
                let mut give = |axis: usize, i: usize, force: f64| {
                    sum[0][axis] += force;
                    sum[1] += self.lever(body, axis, i) * force;
                };
                for &(axis, i) in &self.covers[k] {
                    give(axis, i, std::mem::take(&mut faces[axis][i]));
                }
                for &(axis, i, hold) in &self.ties[k] {
                    let force = hold * (u[axis][i] - self.speed(k, &motion.bodies[k], axis, i));
                    faces[axis][i] += force;
                    give(axis, i, -force);
                }
                sum
            })
            .collect();
        Motion { faces, bodies }
    }

    /// Inertie et frottement, pour un changement de vitesse `change`.
    fn apply(&self, change: &Motion) -> Motion {
        let mut sum = self.friction(change);
        for ((sum, mass), x) in sum.faces.iter_mut().zip(&self.mass).zip(&change.faces) {
            self.compute.for_each_mut(sum, |i, f| *f += mass[i] * x[i]);
        }
        for ((sum, body), x) in sum.bodies.iter_mut().zip(self.bodies).zip(&change.bodies) {
            sum[0] += x[0] * (body.mass() / self.unit);
            sum[1] += body.world_inertia() * x[1] * (1.0 / self.unit);
        }
        sum
    }

    fn preconditioned(&self, residual: &Motion) -> Motion {
        Motion {
            faces: std::array::from_fn(|axis| {
                let (r, inverse) = (&residual.faces[axis], &self.faces[axis]);
                self.compute.map(r.len(), |i| r[i] * inverse[i])
            }),
            bodies: residual
                .bodies
                .iter()
                .zip(&self.inverse)
                .map(|(r, (slide, turn))| [*slide * r[0], *turn * r[1]])
                .collect(),
        }
    }

    fn dot(&self, a: &Motion, b: &Motion) -> f64 {
        let faces: f64 = (a.faces.iter().zip(&b.faces))
            .map(|(a, b)| self.compute.sum(a.len(), |i| a[i] * b[i]))
            .sum();
        let bodies = a.bodies.iter().zip(&b.bodies);
        faces
            + bodies
                .map(|(a, b)| a[0].dot(b[0]) + a[1].dot(b[1]))
                .sum::<f64>()
    }

    /// `a += scale · b`.
    fn add(&self, a: &mut Motion, scale: f64, b: &Motion) {
        for (a, b) in a.faces.iter_mut().zip(&b.faces) {
            self.compute.for_each_mut(a, |i, a| *a += scale * b[i]);
        }
        for (a, b) in a.bodies.iter_mut().zip(&b.bodies) {
            a[0] += scale * b[0];
            a[1] += scale * b[1];
        }
    }

    /// Fait agir le frottement sur `motion`, à `tolerance` près (m/s). Rend
    /// l'impulsion et le moment d'impulsion reçus par chaque corps.
    pub(crate) fn solve(
        &self,
        motion: &mut Motion,
        tolerance: f64,
    ) -> Result<Vec<[DVec3; 2]>, NotConverged> {
        const MOST_ITERATIONS: usize = 5000;
        // L'inconnue est le changement de vitesse : nul pour un mouvement rigide.
        let mut residual = self.friction(motion);
        for r in residual.faces.iter_mut().flatten() {
            *r = -*r;
        }
        for r in residual.bodies.iter_mut().flatten() {
            *r = -*r;
        }
        let mut z = self.preconditioned(&residual);
        let mut direction = z.clone();
        let mut energy = self.dot(&z, &residual);
        // Sur les faces, le résidu et non son quotient par la diagonale : celle d'une face
        // presque sans liquide est minuscule, et sa vitesse sans importance.
        let largest = |r: &Motion, z: &Motion| {
            let faces = (r.faces.iter().flatten()).fold(0.0, |m: f64, r| m.max(r.abs()));
            (z.bodies.iter().zip(self.bodies)).fold(faces, |m, (z, body)| {
                m.max(z[0].length()).max(z[1].length() * body.radius())
            })
        };
        let mut iterations = 0;
        while largest(&residual, &z) > tolerance {
            let product = self.apply(&direction);
            let step = energy / self.dot(&direction, &product);
            iterations += 1;
            if iterations > MOST_ITERATIONS || !step.is_finite() {
                return Err(NotConverged);
            }
            self.add(motion, step, &direction);
            self.add(&mut residual, -step, &product);
            z = self.preconditioned(&residual);
            let next = self.dot(&z, &residual);
            let turn = next / energy;
            energy = next;
            for (d, z) in direction.faces.iter_mut().zip(&z.faces) {
                self.compute.for_each_mut(d, |i, d| *d = z[i] + turn * *d);
            }
            for (d, z) in direction.bodies.iter_mut().zip(&z.bodies) {
                *d = [z[0] + turn * d[0], z[1] + turn * d[1]];
            }
        }
        if self.bodies.is_empty() {
            return Ok(Vec::new());
        }
        self.follow(&motion.bodies, &mut motion.faces);
        let received = self.friction(motion).bodies;
        Ok(received
            .into_iter()
            .map(|[push, turn]| [-push * self.unit, -turn * self.unit])
            .collect())
    }
}

/// Les deux autres axes.
fn others(axis: usize) -> (usize, usize) {
    ((axis + 1) % 3, (axis + 2) % 3)
}
