//! `−∇·D∇φ + Σ φ = sources` sur une grille de cubes, deux groupes, itérations de la
//! puissance pour `k` (surrelaxation de Gauss-Seidel).
//!
//! Une face tournée vers le vide laisse sortir le courant partiel de Marshak. La
//! surface en escalier d'un corps rond est plus grande que la vraie : chaque face
//! est pondérée par `|n_face · n_surface|`, dont la somme redonne l'aire exacte.
//!
//! Le vide ne disperse pas : ce qui sort d'une face file en ligne droite, réparti en
//! cosinus, et rentre dans la première maille pleine rencontrée. Deux blocs séparés
//! (sans face commune) se voient donc. Un bloc ne se voit pas lui-même : les marches
//! de l'escalier d'un corps rond se renverraient des neutrons que sa vraie surface,
//! convexe, ne renvoie pas. L'intérieur d'un corps creux n'est donc pas couplé.

use crate::media::Medium;

/// Une maille de la grille.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Cell {
    /// Rang du milieu.
    pub medium: usize,
    /// Normale sortante de la surface la plus proche.
    pub normal: [f64; 3],
}

/// Le cœur : une grille et ses milieux. Hors des mailles pleines, le vide.
#[derive(Debug, Clone, PartialEq)]
pub struct Core {
    /// Mailles selon les trois axes.
    pub size: [usize; 3],
    /// Côté d'une maille, m.
    pub side: f64,
    /// Milieux présents.
    pub media: Vec<Medium>,
    /// Mailles, `x` variant le plus vite.
    pub cells: Vec<Option<Cell>>,
}

/// Flux fondamental, normalisé à une fission par seconde.
#[derive(Debug, Clone, PartialEq)]
pub struct Flux {
    /// Facteur de multiplication effectif.
    pub k: f64,
    /// Flux rapide et lent par maille, m⁻² s⁻¹.
    pub flux: [Vec<f64>; 2],
    /// Fissions par seconde dans chaque maille (somme : 1).
    pub fissions: Vec<f64>,
    /// Temps moyen entre une naissance et la fission suivante, s.
    pub generation: f64,
    /// Neutrons partis pour de bon, par fission et par groupe.
    pub leakage: [f64; 2],
}

/// Directions tirées de chaque face tournée vers le vide.
const RAYS: usize = 32;

/// Une face à raccorder : sa maille (rang dans les pochoirs) et son côté.
struct Open {
    stencil: usize,
    side: usize,
    face: Face,
}

/// Une face tournée vers le vide.
struct Face {
    /// Aire effective, en faces de maille.
    weight: f64,
    /// `a = D / (h/2 + 2 D)` : courant sortant par unité de flux de la maille.
    out: f64,
}

/// Les faces et, pour chacune, les faces que son rayonnement atteint.
struct Gaps {
    /// `(rang dans les pochoirs, face)`.
    faces: Vec<(usize, Face)>,
    /// `(face touchée, part)` de la face `i` : de `starts[i]` à `starts[i + 1]`.
    hits: Vec<(usize, f64)>,
    starts: Vec<usize>,
}

impl Gaps {
    /// Courants entrants d'après les flux : `J⁺ = a φ + (1 − 4a) J⁻`, puis transport.
    fn update(&self, stencils: &[Stencil], flux: &[f64], incoming: &mut [f64]) {
        let out: Vec<f64> = (self.faces.iter().zip(incoming.iter()))
            .map(|((stencil, f), &back)| {
                let current = f.out * flux[stencils[*stencil].cell] + (1.0 - 4.0 * f.out) * back;
                current.max(0.0) * f.weight
            })
            .collect();
        incoming.iter_mut().for_each(|v| *v = 0.0);
        for (i, current) in out.iter().enumerate() {
            for &(j, share) in &self.hits[self.starts[i]..self.starts[i + 1]] {
                incoming[j] += share * current / self.faces[j].1.weight;
            }
        }
    }
}

struct Stencil {
    cell: usize,
    near: [(usize, f64); 6],
    count: usize,
    diagonal: f64,
    leak: f64,
}

impl Core {
    /// Grille vide.
    pub fn new(size: [usize; 3], side: f64, media: Vec<Medium>) -> Self {
        Self {
            size,
            side,
            media,
            cells: vec![None; size[0] * size[1] * size[2]],
        }
    }

    /// Remplit la grille : `fill` reçoit le centre d'une maille (m, depuis le coin).
    pub fn fill(&mut self, fill: impl Fn([f64; 3]) -> Option<Cell>) {
        let [nx, ny, _] = self.size;
        for (i, cell) in self.cells.iter_mut().enumerate() {
            let at = [i % nx, i / nx % ny, i / (nx * ny)];
            *cell = fill(at.map(|a| (a as f64 + 0.5) * self.side));
        }
    }

    fn stencils(&self, group: usize) -> (Vec<Stencil>, Vec<Open>) {
        let [nx, ny, nz] = self.size;
        let strides = [1, nx, nx * ny];
        let limits = [nx, ny, nz];
        let h = self.side;
        let mut all = Vec::new();
        let mut open = Vec::new();
        for (i, cell) in self.cells.iter().enumerate() {
            let Some(cell) = cell else { continue };
            let at = [i % nx, i / nx % ny, i / (nx * ny)];
            let own = self.media[cell.medium].groups[group];
            let d = own.diffusion();
            let mut stencil = Stencil {
                cell: i,
                near: [(0, 0.0); 6],
                count: 0,
                diagonal: own.removal(),
                leak: 0.0,
            };
            for axis in 0..3 {
                for forward in [false, true] {
                    let next = match forward {
                        true if at[axis] + 1 < limits[axis] => Some(i + strides[axis]),
                        false if at[axis] > 0 => Some(i - strides[axis]),
                        _ => None,
                    };
                    match next.and_then(|j| Some((j, self.cells[j]?))) {
                        Some((j, other)) => {
                            let e = self.media[other.medium].groups[group].diffusion();
                            let link = 2.0 * d * e / (d + e) / (h * h);
                            stencil.near[stencil.count] = (j, link);
                            stencil.count += 1;
                            stencil.diagonal += link;
                        }
                        None => {
                            let weight = cell.normal[axis].abs();
                            let out = d / (0.5 * h + 2.0 * d);
                            stencil.leak += weight * out / h;
                            stencil.diagonal += weight * out / h;
                            if weight > 1e-6 {
                                let side = 2 * axis + usize::from(forward);
                                open.push(Open {
                                    stencil: all.len(),
                                    side,
                                    face: Face { weight, out },
                                });
                            }
                        }
                    }
                }
            }
            all.push(stencil);
        }
        (all, open)
    }

    /// La première face qu'un rayon parti de la face `side` de la maille `from`
    /// atteint à travers le vide, en suivant les mailles.
    fn reached(&self, from: usize, side: usize, way: [f64; 3]) -> Option<(usize, usize)> {
        let [nx, ny, nz] = self.size;
        let limits = [nx, ny, nz];
        let mut at = [from % nx, from / nx % ny, from / (nx * ny)].map(|a| a as isize);
        // Le rayon part du milieu de la face.
        let mut next = way.map(|w| 0.5 / w.abs());
        next[side / 2] = 0.0;
        loop {
            let axis = (0..3)
                .min_by(|&a, &b| next[a].total_cmp(&next[b]))
                .expect("trois axes");
            at[axis] += if way[axis] > 0.0 { 1 } else { -1 };
            if at[axis] < 0 || at[axis] >= limits[axis] as isize {
                return None;
            }
            next[axis] += 1.0 / way[axis].abs();
            let [x, y, z] = at.map(|a| a as usize);
            let cell = x + nx * (y + ny * z);
            if self.cells[cell].is_some() {
                let entry = 2 * axis + usize::from(way[axis] < 0.0);
                return Some((cell, entry));
            }
        }
    }

    /// Numéro du bloc de chaque maille pleine : les mailles liées par une face.
    fn blocks(&self) -> Vec<usize> {
        let [nx, ny, nz] = self.size;
        let mut block = vec![usize::MAX; self.cells.len()];
        for start in 0..self.cells.len() {
            if self.cells[start].is_none() || block[start] != usize::MAX {
                continue;
            }
            block[start] = start;
            let mut left = vec![start];
            while let Some(i) = left.pop() {
                let at = [i % nx, i / nx % ny, i / (nx * ny)];
                let near = [
                    (at[0] > 0).then(|| i - 1),
                    (at[0] + 1 < nx).then(|| i + 1),
                    (at[1] > 0).then(|| i - nx),
                    (at[1] + 1 < ny).then(|| i + nx),
                    (at[2] > 0).then(|| i - nx * ny),
                    (at[2] + 1 < nz).then(|| i + nx * ny),
                ];
                for j in near.into_iter().flatten() {
                    if self.cells[j].is_some() && block[j] == usize::MAX {
                        block[j] = start;
                        left.push(j);
                    }
                }
            }
        }
        block
    }

    fn gaps(&self, stencils: &[Stencil], open: Vec<Open>) -> Gaps {
        let mut rank = std::collections::HashMap::new();
        for (i, open) in open.iter().enumerate() {
            rank.insert((stencils[open.stencil].cell, open.side), i);
        }
        let mut gaps = Gaps {
            faces: Vec::new(),
            hits: Vec::new(),
            starts: vec![0],
        };
        let block = self.blocks();
        for Open {
            stencil,
            side,
            face,
        } in open
        {
            gaps.faces.push((stencil, face));
            let axis = side / 2;
            let sign = if side % 2 == 1 { 1.0 } else { -1.0 };
            let first = gaps.hits.len();
            for k in 0..RAYS {
                // Répartition en cosinus autour de la normale, en spirale.
                let u = (k as f64 + 0.5) / RAYS as f64;
                let turn = k as f64 * 2.399_963_229_728_653 + 0.3;
                let mut way = [0.0; 3];
                way[axis] = sign * (1.0 - u).sqrt();
                way[(axis + 1) % 3] = u.sqrt() * turn.cos();
                way[(axis + 2) % 3] = u.sqrt() * turn.sin();
                let found = self.reached(stencils[stencil].cell, side, way);
                let own = block[stencils[stencil].cell];
                // Une face sans poids ne reçoit rien.
                let other = found.filter(|hit| block[hit.0] != own);
                if let Some(&face) = other.and_then(|hit| rank.get(&hit)) {
                    match gaps.hits[first..].iter_mut().find(|h| h.0 == face) {
                        Some(hit) => hit.1 += 1.0 / RAYS as f64,
                        None => gaps.hits.push((face, 1.0 / RAYS as f64)),
                    }
                }
            }
            gaps.starts.push(gaps.hits.len());
        }
        gaps
    }

    /// Flux fondamental. `guess` : un flux d'un cœur voisin, pour partir de près.
    /// `None` s'il n'y a rien de fissile.
    pub fn solve(&self, guess: Option<&Flux>) -> Option<Flux> {
        let count = self.cells.len();
        let fissile = self.cells.iter().flatten().any(|c| {
            let groups = self.media[c.medium].groups;
            groups.iter().any(|g| g.fission > 0.0)
        });
        if !fissile {
            return None;
        }
        let [(fast, fast_open), (slow, slow_open)] = [self.stencils(0), self.stencils(1)];
        let gaps = [self.gaps(&fast, fast_open), self.gaps(&slow, slow_open)];
        let stencils = [fast, slow];
        let mut incoming = gaps.each_ref().map(|g| vec![0.0; g.faces.len()]);
        let medium = |i: usize| self.media[self.cells[i].expect("maille pleine").medium];
        let mut flux = match guess {
            Some(g) if g.flux[0].len() == count => g.flux.clone(),
            _ => [vec![1.0; count], vec![1.0; count]],
        };
        let mut k = guess.map_or(1.0, |g| g.k.max(1e-6));
        let produced = |flux: &[Vec<f64>; 2], i: usize| {
            let groups = medium(i).groups;
            (0..2)
                .map(|g| groups[g].nu * groups[g].fission * flux[g][i])
                .sum::<f64>()
        };
        let mut source = vec![0.0; count];
        stencils[0]
            .iter()
            .for_each(|s| source[s.cell] = produced(&flux, s.cell));
        for _ in 0..3000 {
            let total: f64 = source.iter().sum();
            if total <= 0.0 {
                return None;
            }
            for group in 0..2 {
                gaps[group].update(&stencils[group], &flux[group], &mut incoming[group]);
                let mut entering = vec![0.0; count];
                for ((stencil, face), &current) in gaps[group].faces.iter().zip(&incoming[group]) {
                    let cell = stencils[group][*stencil].cell;
                    entering[cell] += 4.0 * face.weight * face.out * current / self.side;
                }
                let right: Vec<f64> = stencils[group]
                    .iter()
                    .map(|s| {
                        let m = medium(s.cell).groups;
                        let scattered = if group == 1 {
                            m[0].down * flux[0][s.cell]
                        } else {
                            0.0
                        };
                        m[group].birth * source[s.cell] / k + scattered + entering[s.cell]
                    })
                    .collect();
                for _ in 0..6 {
                    for (s, right) in stencils[group].iter().zip(&right) {
                        let near: f64 = (s.near[..s.count].iter())
                            .map(|&(j, link)| link * flux[group][j])
                            .sum();
                        let exact = (right + near) / s.diagonal.max(f64::MIN_POSITIVE);
                        let value = &mut flux[group][s.cell];
                        *value += 1.6 * (exact - *value);
                    }
                }
            }
            let mut next = vec![0.0; count];
            stencils[0]
                .iter()
                .for_each(|s| next[s.cell] = produced(&flux, s.cell));
            let after: f64 = next.iter().sum();
            let found = k * after / total;
            let done = (found - k).abs() < 2e-6 * found;
            k = found;
            source = next;
            if done {
                break;
            }
        }
        // Normalisation : une fission par seconde.
        let volume = self.side.powi(3);
        let mut fissions = vec![0.0; count];
        for s in &stencils[0] {
            let groups = medium(s.cell).groups;
            fissions[s.cell] = (0..2)
                .map(|g| groups[g].fission * flux[g][s.cell])
                .sum::<f64>()
                * volume;
        }
        let rate: f64 = fissions.iter().sum();
        if !(rate > 0.0 && k.is_finite()) {
            return None;
        }
        fissions.iter_mut().for_each(|f| *f /= rate);
        for group in &mut flux {
            group.iter_mut().for_each(|f| *f /= rate);
        }
        for current in &mut incoming {
            current.iter_mut().for_each(|c| *c /= rate);
        }
        let mut held = 0.0;
        let mut born = 0.0;
        let mut leakage = [0.0; 2];
        for group in 0..2 {
            // Ce qui rentre n'a pas fui.
            for ((_, face), &current) in gaps[group].faces.iter().zip(&incoming[group]) {
                leakage[group] -= 4.0 * face.weight * face.out * current * self.side.powi(2);
            }
            for s in &stencils[group] {
                let own = medium(s.cell).groups[group];
                let value = flux[group][s.cell] * volume;
                held += value / own.speed;
                born += own.nu * own.fission * value;
                leakage[group] += s.leak * value;
            }
        }
        Some(Flux {
            k,
            flux,
            fissions,
            generation: held / born,
            leakage,
        })
    }
}
