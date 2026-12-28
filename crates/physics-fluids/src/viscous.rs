//! Viscosité d'un liquide à surface libre : étape implicite, écrite comme un
//! minimum (Batty et Bridson, 2008). Voir
//! `.agents/knowledge/physics/fluid-dynamics/free-surface.md`.

use std::collections::BTreeMap;

use engine_core::{Compute, DMat3, DVec3};

use crate::{
    Grid,
    body::{Body, Immersion},
    conjugate::NotConverged,
    flow::Faces,
    precondition::{Blocks, Site, Sweeps},
};

/// Distance au corps, en mailles, sous laquelle une face le suit : le lien serait
/// trop raide.
const CLOSEST: f64 = 0.01;

/// Côté le plus petit d'un bloc rigide du préconditionneur, en mailles, et nombre de blocs
/// au-delà duquel il double. Sans effet sur la solution.
const BLOCK: usize = 4;
const MOST_BLOCKS: usize = 64;

/// Lignes à partir desquelles un produit par la matrice est réparti sur les fils.
const LONG: usize = 3000;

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
    /// Frottement de chaque face selon la vitesse des autres.
    matrix: Matrix,
    /// Préconditionneur : faces libres (axe, maille), leurs balayages et leurs blocs.
    free: Vec<(usize, usize)>,
    sweeps: Sweeps,
    sites: Vec<Site>,
    blocks: Blocks,
    /// Le même pour les corps ; nul le long d'un axe tenu.
    inverse: Vec<(DVec3, DMat3)>,
    /// Liens des faces libres avec les corps : face, corps, effort par vitesse.
    borders: Vec<(usize, usize, [DVec3; 2])>,
    /// Matrice pleine des corps entre eux, inertie comprise.
    solids: Vec<f64>,
}

/// Vitesses des faces libres, et de translation et rotation des corps à la suite.
struct Flat {
    faces: Vec<f64>,
    bodies: Vec<f64>,
}

/// Matrice creuse, rangée par ligne ; les faces des trois axes s'y suivent.
#[derive(Default)]
struct Matrix {
    /// Début de chaque ligne dans `entries`, puis la fin.
    starts: Vec<usize>,
    /// Colonne et valeur.
    entries: Vec<(u32, f64)>,
}

impl Matrix {
    fn row(&self, row: usize) -> &[(u32, f64)] {
        &self.entries[self.starts[row]..self.starts[row + 1]]
    }

    fn times(&self, row: usize, u: &[f64]) -> f64 {
        (self.row(row).iter())
            .map(|&(column, value)| value * u[column as usize])
            .sum()
    }
}

/// Une ligne : la face, 2 voisines le long de l'axe, et 3 faces pour chacune de ses 4
/// arêtes.
#[derive(Default, Clone, Copy)]
struct Row {
    entries: [(u32, f64); 15],
    count: usize,
}

impl Row {
    fn push(&mut self, column: usize, value: f64) {
        if value != 0.0 {
            self.entries[self.count] = (column as u32, value);
            self.count += 1;
        }
    }
}

impl<'a> Viscous<'a> {
    /// `known` : faces dont la vitesse est gardée d'un pas à l'autre. Les autres sont
    /// prolongées : leur liquide est porté par les faces gardées voisines, sans quoi
    /// son poids manquerait au frottement de toute la couche. `amount` vaut `ν dt`
    /// (m²) dans chaque maille.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn new(
        grid: &'a Grid,
        compute: &'a Compute,
        fraction: &[f64],
        immersion: &Immersion,
        bodies: &'a [Body],
        known: &[Vec<bool>; 3],
        density: f64,
        amount: &[f64],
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
                    let hold = 1.0 / (near * distance) - 1.0 / (near * near);
                    let before = grid.neighbor(i, axis, false).unwrap_or(i);
                    let wet = 0.5 * (amount[i] * c[i] + amount[before] * c[before]);
                    ties[k].push((axis, i, hold * wet));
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
                // Moyenne harmonique : entre deux couches, la moins visqueuse glisse.
                let around = [i, left, below, corner];
                let wet: f64 = around.iter().map(|&j| c[j]).sum();
                let ease: f64 = around.iter().map(|&j| c[j] / amount[j]).sum();
                if wet > 0.0 {
                    0.25 * wet * wet / ease
                } else {
                    0.0
                }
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
                        let wet = amount[i] * c[i] + amount[j] * c[j];
                        sides as f64 * wet / grid.spacing[b].powi(2)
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
            stretch: c.iter().zip(amount).map(|(c, a)| 2.0 * a * c).collect(),
            shear,
            walls,
            matrix: Matrix::default(),
            free: Vec::new(),
            sweeps: Sweeps::default(),
            sites: Vec::new(),
            blocks: Blocks::new(0),
            inverse: Vec::new(),
            borders: Vec::new(),
            solids: Vec::new(),
        };
        system.matrix = system.assemble();
        system.precondition();
        system
    }

    /// Étirement des mailles, cisaillement des arêtes et parois, réunis par face.
    fn assemble(&self) -> Matrix {
        let (grid, n) = (self.grid, self.grid.len());
        let mut matrix = Matrix::default();
        matrix.starts.push(0);
        for axis in 0..3 {
            let rows = self.compute.map(n, |i| {
                let mut row = Row::default();
                let at = grid.coordinates(i);
                let Some(j) = grid
                    .previous(i, axis, at[axis])
                    .filter(|_| !grid.is_invariant(axis))
                else {
                    return row;
                };
                let square = |a: usize| grid.spacing[a] * grid.spacing[a];
                let mut own = self.walls[axis][i];
                for (cell, beside) in [(j, Some(j)), (i, grid.next(i, axis, at[axis]))] {
                    let weight = self.stretch[cell] / square(axis);
                    own += weight;
                    if let Some(beside) = beside {
                        row.push(axis * n + beside, -weight);
                    }
                }
                for b in (0..3).filter(|&b| b != axis && !grid.is_invariant(b)) {
                    let shear = &self.shear[3 - axis - b];
                    let cross = 1.0 / (grid.spacing[axis] * grid.spacing[b]);
                    let edges = [
                        (Some(i), grid.previous(i, b, at[b]), 1.0),
                        (grid.next(i, b, at[b]), grid.next(i, b, at[b]), -1.0),
                    ];
                    for (edge, beside, sign) in edges {
                        let (Some(edge), Some(beside)) = (edge, beside) else {
                            continue;
                        };
                        let weight = shear[edge];
                        let Some(left) = grid.previous(edge, axis, at[axis]) else {
                            continue;
                        };
                        own += weight / square(b);
                        row.push(axis * n + beside, -weight / square(b));
                        row.push(b * n + edge, sign * weight * cross);
                        row.push(b * n + left, -sign * weight * cross);
                    }
                }
                row.push(axis * n + i, own);
                row
            });
            for row in rows {
                matrix.entries.extend_from_slice(&row.entries[..row.count]);
                matrix.starts.push(matrix.entries.len());
            }
        }
        matrix
    }

    fn precondition(&mut self) {
        const NONE: u32 = u32::MAX;
        let n = self.grid.len();
        let own = |row: usize| {
            let mut entries = self.matrix.row(row).iter();
            entries
                .find(|(j, _)| *j as usize == row)
                .map_or(0.0, |e| e.1)
        };
        let stiffness: Faces =
            std::array::from_fn(|axis| self.compute.map(n, |i| own(axis * n + i)));
        let mut held = stiffness.clone();
        for &(axis, i, hold) in self.ties.iter().flatten() {
            held[axis][i] += hold;
        }
        for &(axis, i) in self.covers.iter().flatten() {
            held[axis][i] = f64::NAN;
        }
        // Les trois faces d'une maille se suivent : les balayages y gagnent.
        let mut rank = vec![NONE; 3 * n];
        self.free = Vec::with_capacity(n);
        for i in 0..n {
            for axis in 0..3 {
                if self.mass[axis][i] + held[axis][i] > 0.0 {
                    rank[axis * n + i] = self.free.len() as u32;
                    self.free.push((axis, i));
                }
            }
        }
        self.sweeps = Sweeps::new(self.free.len());
        for &(axis, i) in &self.free {
            let row = self.matrix.row(axis * n + i).iter();
            let others = row.map(|&(j, value)| (rank[j as usize], value));
            self.sweeps.push(
                self.mass[axis][i] + held[axis][i],
                others.filter(|(j, _)| *j != NONE),
            );
        }
        self.block(&rank);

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

    /// Répartit les faces libres en blocs rigides, suivis des corps. `rank` : place de chaque
    /// face parmi les libres.
    fn block(&mut self, rank: &[u32]) {
        let (grid, n) = (self.grid, self.grid.len());
        let mut side = BLOCK;
        let counts = loop {
            let counts = grid.cells.map(|cells| cells.div_ceil(side));
            if counts.iter().product::<usize>() <= MOST_BLOCKS {
                break counts;
            }
            side *= 2;
        };
        // Les blocs sans liquide n'en sont pas ; l'axe le plus long varie le moins vite.
        let place = |i: usize| {
            let [x, y, z] = grid.coordinates(i).map(|k| k / side);
            y + counts[1] * (z + counts[2] * x)
        };
        let mut numbers = vec![usize::MAX; counts.iter().product()];
        for &(_, i) in &self.free {
            numbers[place(i)] = 0;
        }
        let mut count = 0;
        for number in numbers.iter_mut().filter(|n| **n == 0) {
            *number = count;
            count += 1;
        }
        let size = DVec3::from_array(grid.spacing) * side as f64;
        self.sites = (self.free.iter())
            .map(|&(axis, i)| {
                let at = grid.coordinates(i).map(|k| k / side);
                let center = DVec3::from_array(at.map(|k| k as f64 + 0.5)) * size;
                let mut along = DVec3::ZERO;
                along[axis] = 1.0;
                let lever = (grid.face_center(axis, i) - center).cross(along);
                Site::new(numbers[place(i)], axis, lever)
            })
            .collect();
        let of_body = |k: usize, axis: usize, i: usize| {
            Site::new(count + k, axis, self.lever(&self.bodies[k], axis, i))
        };
        let mut covered = BTreeMap::new();
        for (k, cover) in self.covers.iter().enumerate() {
            for &(axis, i) in cover {
                covered.insert(axis * n + i, of_body(k, axis, i));
            }
        }
        let site = |row: usize| match rank[row] {
            u32::MAX => covered.get(&row),
            rank => Some(&self.sites[rank as usize]),
        };
        let mut blocks = Blocks::new(count + self.bodies.len());
        let mut borders = Vec::new();
        for (k, cover) in self.covers.iter().enumerate() {
            for &(axis, i) in cover {
                let mut along = DVec3::ZERO;
                along[axis] = 1.0;
                let lever = self.lever(&self.bodies[k], axis, i);
                for &(j, value) in self.matrix.row(axis * n + i) {
                    let face = rank[j as usize];
                    if face != u32::MAX {
                        borders.push((face as usize, k, [along * value, lever * value]));
                    }
                }
            }
        }
        let rows = (self.free.iter().map(|&(axis, i)| axis * n + i)).chain(covered.keys().copied());
        for row in rows {
            let Some(from) = site(row) else { continue };
            for &(j, value) in self.matrix.row(row) {
                if let Some(to) = site(j as usize) {
                    blocks.link(from, to, value);
                }
            }
        }
        for (site, &(axis, i)) in self.sites.iter().zip(&self.free) {
            blocks.link(site, site, self.mass[axis][i]);
        }
        for (k, ties) in self.ties.iter().enumerate() {
            for &(axis, i, hold) in ties {
                let body = of_body(k, axis, i);
                blocks.link(&body, &body, hold);
                let face = rank[axis * n + i];
                if face != u32::MAX {
                    let site = &self.sites[face as usize];
                    blocks.link(site, site, hold);
                    blocks.link(site, &body, -hold);
                    let mut along = DVec3::ZERO;
                    along[axis] = -hold;
                    borders.push((
                        face as usize,
                        k,
                        [along, self.lever(&self.bodies[k], axis, i) * -hold],
                    ));
                }
            }
        }
        for (k, body) in self.bodies.iter().enumerate() {
            let inertia = body.world_inertia();
            for a in 0..3 {
                blocks.add(count + k, a, a, body.mass() / self.unit);
                for b in 0..3 {
                    blocks.add(count + k, 3 + a, 3 + b, inertia.col(b)[a] / self.unit);
                }
            }
            for a in 0..3 {
                if body.free_axes()[a] == 0.0 {
                    blocks.hold(count + k, a);
                }
                if !body.spins() {
                    blocks.hold(count + k, 3 + a);
                }
            }
        }
        self.solids = blocks.corner(count);
        self.borders = borders;
        blocks.factorize();
        self.blocks = blocks;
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
        let n = self.grid.len();
        let mut u = motion.faces.concat();
        for (k, cover) in self.covers.iter().enumerate() {
            for &(axis, i) in cover {
                u[axis * n + i] = self.speed(k, &motion.bodies[k], axis, i);
            }
        }
        let mut faces: Faces = std::array::from_fn(|axis| {
            self.compute.map(n, |i| self.matrix.times(axis * n + i, &u))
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
                    let force =
                        hold * (u[axis * n + i] - self.speed(k, &motion.bodies[k], axis, i));
                    faces[axis][i] += force;
                    give(axis, i, -force);
                }
                sum
            })
            .collect();
        Motion { faces, bodies }
    }

    /// Effort demandé par un changement de vitesse `change`.
    fn apply(&self, change: &Flat, product: &mut Flat) {
        self.compute
            .for_each_mut_from(LONG, &mut product.faces, |i, p| {
                *p = self.sweeps.row(i, &change.faces);
            });
        let bodies = &change.bodies;
        for (row, p) in product.bodies.iter_mut().enumerate() {
            let solids = &self.solids[row * bodies.len()..];
            *p = solids.iter().zip(bodies).map(|(a, x)| a * x).sum();
        }
        for (face, k, [push, turn]) in &self.borders {
            let own = 6 * k..6 * k + 6;
            let (slide, spin) = pair(&bodies[own.clone()]);
            product.faces[*face] += push.dot(slide) + turn.dot(spin);
            let x = change.faces[*face];
            let given = push.to_array().into_iter().chain(turn.to_array());
            for (p, a) in product.bodies[own].iter_mut().zip(given) {
                *p += a * x;
            }
        }
    }

    fn smooth(&self, residual: &Flat, z: &mut Flat, moves: &mut [f64]) {
        self.sweeps
            .apply(self.compute, &residual.faces, &mut z.faces);
        moves.fill(0.0);
        for (site, r) in self.sites.iter().zip(&residual.faces) {
            Blocks::gather(moves, site, *r);
        }
        let first = moves.len() - residual.bodies.len();
        moves[first..].copy_from_slice(&residual.bodies);
        self.blocks.solve(moves);
        for (site, z) in self.sites.iter().zip(&mut z.faces) {
            *z += Blocks::spread(moves, site);
        }
        for (k, (slide, turn)) in self.inverse.iter().enumerate() {
            let own = 6 * k..6 * k + 6;
            let (push, twist) = pair(&residual.bodies[own.clone()]);
            let alone = [*slide * push, *turn * twist];
            let alone = alone.iter().flat_map(|v| v.to_array());
            for ((z, m), a) in z.bodies[own.clone()]
                .iter_mut()
                .zip(&moves[first..][own])
                .zip(alone)
            {
                *z = m + a;
            }
        }
    }

    fn dot(&self, a: &Flat, b: &Flat) -> f64 {
        let bodies: f64 = a.bodies.iter().zip(&b.bodies).map(|(a, b)| a * b).sum();
        bodies + self.compute.sum(a.faces.len(), |i| a.faces[i] * b.faces[i])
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
        let start = self.friction(motion);
        let mut residual = Flat {
            faces: (self.free.iter())
                .map(|&(axis, i)| -start.faces[axis][i])
                .collect(),
            bodies: (start.bodies.iter().flatten())
                .flat_map(|v| (-*v).to_array())
                .collect(),
        };
        let empty = || Flat {
            faces: vec![0.0; residual.faces.len()],
            bodies: vec![0.0; residual.bodies.len()],
        };
        let (mut change, mut z, mut product) = (empty(), empty(), empty());
        let mut moves = vec![0.0; self.blocks.size()];
        self.smooth(&residual, &mut z, &mut moves);
        let mut direction = empty();
        let mut energy = f64::INFINITY;
        // `z` estime l'erreur de vitesse. Sur une face presque sans liquide, sa vitesse est
        // sans importance : le résidu, bien plus petit, suffit.
        let largest = |r: &Flat, z: &Flat| {
            let faces = (r.faces.iter().zip(&z.faces))
                .fold(0.0, |m: f64, (r, z)| m.max(r.abs().min(z.abs())));
            (z.bodies.chunks(6).zip(self.bodies)).fold(faces, |m, (z, body)| {
                let (slide, turn) = pair(z);
                m.max(slide.length()).max(turn.length() * body.radius())
            })
        };
        let mut iterations = 0;
        while largest(&residual, &z) > tolerance {
            let next = self.dot(&z, &residual);
            let turn = next / energy;
            energy = next;
            let advance = |d: &mut [f64], z: &[f64]| {
                for (d, z) in d.iter_mut().zip(z) {
                    *d = z + turn * *d;
                }
            };
            advance(&mut direction.faces, &z.faces);
            advance(&mut direction.bodies, &z.bodies);
            self.apply(&direction, &mut product);
            let step = energy / self.dot(&direction, &product);
            iterations += 1;
            if iterations > MOST_ITERATIONS || !step.is_finite() {
                return Err(NotConverged);
            }
            let add = |a: &mut [f64], scale: f64, b: &[f64]| {
                for (a, b) in a.iter_mut().zip(b) {
                    *a += scale * b;
                }
            };
            add(&mut change.faces, step, &direction.faces);
            add(&mut change.bodies, step, &direction.bodies);
            add(&mut residual.faces, -step, &product.faces);
            add(&mut residual.bodies, -step, &product.bodies);
            self.smooth(&residual, &mut z, &mut moves);
        }
        for (&(axis, i), change) in self.free.iter().zip(&change.faces) {
            motion.faces[axis][i] += change;
        }
        for (body, change) in motion.bodies.iter_mut().zip(change.bodies.chunks(6)) {
            let (slide, turn) = pair(change);
            body[0] += slide;
            body[1] += turn;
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

/// Translation et rotation rangées à la suite.
fn pair(v: &[f64]) -> (DVec3, DVec3) {
    (DVec3::from_slice(v), DVec3::from_slice(&v[3..]))
}
