//! Élément tétraédrique linéaire, élasticité corotationnelle.
//!
//! Formules : Sifakis et Barbič, *FEM Simulation of 3D Deformable Solids*
//! (SIGGRAPH 2012), §3.4 et §4 ; Müller et Gross, *Interactive Virtual
//! Materials* (2004), §2.3 pour la rigidité tournée de l'élément.

use engine_core::Compute;
use glam::{DMat3, DQuat, DVec3};

use crate::{DeformableError, Material, TetMesh};

/// Données de repos d'un tétraèdre.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Element {
    pub(crate) nodes: [usize; 4],
    /// Inverse de `D_m = [Y₀−Y₃, Y₁−Y₃, Y₂−Y₃]`.
    pub(crate) dm_inv: DMat3,
    /// Volume au repos (m³).
    pub(crate) volume: f64,
    /// Dilatation thermique libre `s = 1 + α ΔT` : `F = F_e (s I)`.
    pub(crate) stretch: f64,
    /// Facteur du module de Young de l'élément (`E(T)/E` ; `1` sans dépendance).
    pub(crate) modulus: f64,
}

/// Éléments qui touchent chaque sommet, dans l'ordre croissant des éléments :
/// l'assemblage « par sommet » additionne dans le même ordre que l'assemblage en
/// série, donc donne les mêmes bits, et se parallélise sans écriture concurrente.
#[derive(Debug, Clone)]
pub(crate) struct Incidence {
    start: Vec<usize>,
    /// `(élément, coin 0..4)`.
    entries: Vec<(usize, usize)>,
}

impl Incidence {
    pub(crate) fn new(elements: &[Element], nodes: usize) -> Self {
        let mut count = vec![0usize; nodes + 1];
        for e in elements {
            for &n in &e.nodes {
                count[n + 1] += 1;
            }
        }
        for i in 0..nodes {
            count[i + 1] += count[i];
        }
        let mut next = count.clone();
        let mut entries = vec![(0, 0); count[nodes]];
        for (i, e) in elements.iter().enumerate() {
            for (corner, &n) in e.nodes.iter().enumerate() {
                entries[next[n]] = (i, corner);
                next[n] += 1;
            }
        }
        Self {
            start: count,
            entries,
        }
    }

    /// `out[n] = Σ parts[élément][coin]` sur les éléments de `n`, dans l'ordre.
    pub(crate) fn gather<T>(&self, compute: &Compute, parts: &[[T; 4]], out: &mut [T])
    where
        T: Copy + Default + Send + Sync + std::ops::AddAssign,
    {
        compute.for_each_mut(out, |node, value| {
            let mut sum = T::default();
            for &(element, corner) in &self.entries[self.start[node]..self.start[node + 1]] {
                sum += parts[element][corner];
            }
            *value = sum;
        });
    }
}

/// Contribution d'un élément aux quatre sommets : `h` pour les trois premiers,
/// `−(somme)` pour le quatrième.
fn corners(h: DMat3) -> [DVec3; 4] {
    [
        h.x_axis,
        h.y_axis,
        h.z_axis,
        -(h.x_axis + h.y_axis + h.z_axis),
    ]
}

pub(crate) fn elements(mesh: &TetMesh) -> Vec<Element> {
    mesh.tets
        .iter()
        .map(|&nodes| {
            let [a, b, c, d] = nodes;
            let dm = DMat3::from_cols(
                mesh.rest[a] - mesh.rest[d],
                mesh.rest[b] - mesh.rest[d],
                mesh.rest[c] - mesh.rest[d],
            );
            Element {
                nodes,
                dm_inv: dm.inverse(),
                volume: dm.determinant().abs() / 6.0,
                stretch: 1.0,
                modulus: 1.0,
            }
        })
        .collect()
}

/// Gradient de déformation `F = D_s D_m⁻¹`.
pub(crate) fn gradient(element: &Element, x: &[DVec3]) -> DMat3 {
    let [a, b, c, d] = element.nodes;
    DMat3::from_cols(x[a] - x[d], x[b] - x[d], x[c] - x[d]) * element.dm_inv
}

/// Rotation `R` de la décomposition polaire `F = R S`, par l'itération de
/// Higham `R ← ½ (γ R + γ⁻¹ R⁻ᵀ)` avec mise à l'échelle. Un élément plat ou
/// retourné passe par [`nearest_rotation`] ; `None` si `F` n'est pas fini.
pub(crate) fn rotation(f: DMat3) -> Option<DMat3> {
    let det = f.determinant();
    if !det.is_finite() {
        return None;
    }
    if det <= 0.0 {
        return Some(nearest_rotation(f));
    }
    let norm = |m: DMat3| m.to_cols_array().iter().map(|v| v * v).sum::<f64>().sqrt();
    let mut r = f;
    for _ in 0..60 {
        let inverse_t = r.inverse().transpose();
        let gamma = (norm(inverse_t) / norm(r)).sqrt();
        let next = (r * gamma + inverse_t * (1.0 / gamma)) * 0.5;
        let change = norm(next - r);
        r = next;
        if change <= 1e-15 * norm(r) {
            return Some(r);
        }
    }
    Some(r)
}

/// Rotation propre (`det R = 1`) qui rend `tr(Rᵀ F)` le plus grand, même si `F` est plat ou
/// retourné : quaternion propre de la plus grande valeur propre de la matrice symétrique
/// 4 × 4 de Horn (1987), par rotations de Jacobi. Prolonge la rotation polaire, à laquelle
/// elle est égale quand `det F > 0`.
fn nearest_rotation(f: DMat3) -> DMat3 {
    let (x, y, z) = (f.x_axis, f.y_axis, f.z_axis);
    let mut m = [
        [x.x + y.y + z.z, y.z - z.y, z.x - x.z, x.y - y.x],
        [y.z - z.y, x.x - y.y - z.z, x.y + y.x, z.x + x.z],
        [z.x - x.z, x.y + y.x, y.y - x.x - z.z, y.z + z.y],
        [x.y - y.x, z.x + x.z, y.z + z.y, z.z - x.x - y.y],
    ];
    let mut v = [[0.0_f64; 4]; 4];
    for (i, row) in v.iter_mut().enumerate() {
        row[i] = 1.0;
    }
    // La convergence est quadratique : une dizaine de tours suffit largement.
    for _ in 0..12 {
        for p in 0..3 {
            for q in p + 1..4 {
                if m[p][q] == 0.0 {
                    continue;
                }
                let theta = (m[q][q] - m[p][p]) / (2.0 * m[p][q]);
                let t = theta.signum() / (theta.abs() + theta.hypot(1.0));
                let c = 1.0 / t.hypot(1.0);
                let s = t * c;
                for row in &mut m {
                    (row[p], row[q]) = (c * row[p] - s * row[q], s * row[p] + c * row[q]);
                }
                for k in 0..4 {
                    (m[p][k], m[q][k]) = (c * m[p][k] - s * m[q][k], s * m[p][k] + c * m[q][k]);
                }
                for row in &mut v {
                    (row[p], row[q]) = (c * row[p] - s * row[q], s * row[p] + c * row[q]);
                }
            }
        }
    }
    let best = (1..4).fold(0, |best, k| if m[k][k] > m[best][best] { k } else { best });
    let [w, i, j, k] = [v[0][best], v[1][best], v[2][best], v[3][best]];
    DMat3::from_quat(DQuat::from_xyzw(i, j, k, w).normalize())
}

fn trace(m: DMat3) -> f64 {
    m.x_axis.x + m.y_axis.y + m.z_axis.z
}

/// Énergie élastique (J) : `Σ W (μ ‖F − R‖² + (λ/2) tr²(Rᵀ F − I))`.
pub(crate) fn energy(
    elements: &[Element],
    compute: &Compute,
    material: &Material,
    x: &[DVec3],
) -> Result<f64, DeformableError> {
    let (mu, lambda) = (material.mu(), material.lambda());
    let per_element = compute.map(elements.len(), |i| {
        let e = &elements[i];
        // Part élastique du gradient : `F_e = F / s` ; énergie par volume au repos
        // `s³ Ψ(F_e)` (le volume sans contrainte vaut `s³ W`).
        let f = gradient(e, x) * (1.0 / e.stretch);
        let r = rotation(f).ok_or(DeformableError::InvertedElement(i))?;
        let diff = f - r;
        let squared: f64 = diff.to_cols_array().iter().map(|v| v * v).sum();
        let t = trace(r.transpose() * f - DMat3::IDENTITY);
        Ok(e.modulus * e.stretch.powi(3) * e.volume * (mu * squared + 0.5 * lambda * t * t))
    });
    // Somme dans l'ordre des éléments : mêmes bits que la boucle en série.
    per_element
        .into_iter()
        .try_fold(0.0, |total, v| Ok(total + v?))
}

/// Force élastique de chaque sommet (N) ; rend aussi les rotations des éléments.
///
/// `P = 2 μ (F − R) + λ tr(Rᵀ F − I) R`, `H = −W P D_m⁻ᵀ`, `f₃ = −f₀ − f₁ − f₂`.
pub(crate) fn forces(
    elements: &[Element],
    incidence: &Incidence,
    compute: &Compute,
    material: &Material,
    x: &[DVec3],
    out: &mut [DVec3],
) -> Result<Vec<DMat3>, DeformableError> {
    let (mu, lambda) = (material.mu(), material.lambda());
    if !compute.is_parallel(elements.len()) {
        return forces_serial(elements, material, x, out);
    }
    let per_element = compute.map(elements.len(), |i| {
        let e = &elements[i];
        let f = gradient(e, x) * (1.0 / e.stretch);
        let r = rotation(f).ok_or(DeformableError::InvertedElement(i))?;
        let p = ((f - r) * (2.0 * mu) + r * (lambda * trace(r.transpose() * f - DMat3::IDENTITY)))
            * e.modulus;
        // `∂(s³ Ψ(F/s))/∂F = s² P(F_e)`.
        let h = -(p * e.dm_inv.transpose()) * (e.volume * e.stretch * e.stretch);
        Ok((r, corners(h)))
    });
    let mut rotations = Vec::with_capacity(elements.len());
    let mut parts = Vec::with_capacity(elements.len());
    for item in per_element {
        let (r, c) = item?;
        rotations.push(r);
        parts.push(c);
    }
    incidence.gather(compute, &parts, out);
    Ok(rotations)
}

/// Produit `K δ` (N), avec `K = −∂f/∂x` linéarisée à rotations **fixées** :
/// `dP = R [2 μ sym(Rᵀ dF) + λ tr(Rᵀ dF) I]`, symétrique et semi-définie
/// positive (Müller et Gross : `K_e = R K₀ Rᵀ`).
#[allow(clippy::too_many_arguments)]
pub(crate) fn stiffness_apply(
    elements: &[Element],
    incidence: &Incidence,
    compute: &Compute,
    material: &Material,
    rotations: &[DMat3],
    delta: &[DVec3],
    out: &mut [DVec3],
    scratch: &mut Vec<[DVec3; 4]>,
) {
    let (mu, lambda) = (material.mu(), material.lambda());
    if !compute.is_parallel(elements.len()) {
        return stiffness_apply_serial(elements, material, rotations, delta, out);
    }
    scratch.resize(elements.len(), [DVec3::ZERO; 4]);
    compute.for_each_mut(scratch, |i, part| {
        let e = &elements[i];
        let [a, b, c, d] = e.nodes;
        *part = response(
            e,
            &rotations[i],
            mu * e.modulus,
            lambda * e.modulus,
            [delta[a], delta[b], delta[c], delta[d]],
        );
    });
    incidence.gather(compute, scratch, out);
}

/// `forces` en série, sans tableau intermédiaire (petits maillages) : mêmes bits.
fn forces_serial(
    elements: &[Element],
    material: &Material,
    x: &[DVec3],
    out: &mut [DVec3],
) -> Result<Vec<DMat3>, DeformableError> {
    let (mu, lambda) = (material.mu(), material.lambda());
    out.fill(DVec3::ZERO);
    let mut rotations = Vec::with_capacity(elements.len());
    for (i, e) in elements.iter().enumerate() {
        let f = gradient(e, x) * (1.0 / e.stretch);
        let r = rotation(f).ok_or(DeformableError::InvertedElement(i))?;
        let p = ((f - r) * (2.0 * mu) + r * (lambda * trace(r.transpose() * f - DMat3::IDENTITY)))
            * e.modulus;
        let h = -(p * e.dm_inv.transpose()) * (e.volume * e.stretch * e.stretch);
        let [a, b, c, d] = e.nodes;
        out[a] += h.x_axis;
        out[b] += h.y_axis;
        out[c] += h.z_axis;
        out[d] -= h.x_axis + h.y_axis + h.z_axis;
        rotations.push(r);
    }
    Ok(rotations)
}

/// `stiffness_apply` en série, sans tableau intermédiaire : mêmes bits.
fn stiffness_apply_serial(
    elements: &[Element],
    material: &Material,
    rotations: &[DMat3],
    delta: &[DVec3],
    out: &mut [DVec3],
) {
    let (mu, lambda) = (material.mu(), material.lambda());
    out.fill(DVec3::ZERO);
    for (e, r) in elements.iter().zip(rotations) {
        let [a, b, c, d] = e.nodes;
        let h = response(
            e,
            r,
            mu * e.modulus,
            lambda * e.modulus,
            [delta[a], delta[b], delta[c], delta[d]],
        );
        out[a] += h[0];
        out[b] += h[1];
        out[c] += h[2];
        out[d] += h[3];
    }
}

/// Couplage thermomécanique : à `F` donné, `g = s² P(F/s)` (dérivée de l'énergie
/// par volume au repos, sans le facteur de module) et `∂g/∂s`. La rotation de
/// `F/s` est celle de `F` (`s > 0`), donc
/// `g = 2 μ (s F − s² R) + λ (s tr(Rᵀ F) − 3 s²) R` et
/// `∂g/∂s = 2 μ (F − 2 s R) + λ (tr(Rᵀ F) − 6 s) R`.
pub(crate) fn stress_and_stretch_rate(
    e: &Element,
    f: DMat3,
    mu: f64,
    lambda: f64,
) -> Option<(DMat3, DMat3, DMat3)> {
    stress_and_stretch_rate_at(e.stretch, f, mu, lambda)
}

/// Comme [`stress_and_stretch_rate`], pour une dilatation `s` donnée (éléments
/// quadratiques : `s` moyen de leurs parties linéaires).
pub(crate) fn stress_and_stretch_rate_at(
    s: f64,
    f: DMat3,
    mu: f64,
    lambda: f64,
) -> Option<(DMat3, DMat3, DMat3)> {
    let r = rotation(f)?;
    let t = trace(r.transpose() * f);
    let g = (f * s - r * (s * s)) * (2.0 * mu) + r * (lambda * (s * t - 3.0 * s * s));
    let dg = (f - r * (2.0 * s)) * (2.0 * mu) + r * (lambda * (t - 6.0 * s));
    Some((g, dg, r))
}

/// `wᵀ K_e w` d'un élément, `K_e` à la rotation `r` (module compris).
pub(crate) fn quadratic(e: &Element, r: &DMat3, mu: f64, lambda: f64, w: [DVec3; 4]) -> f64 {
    let k_w = response(e, r, mu * e.modulus, lambda * e.modulus, w);
    k_w.iter().zip(&w).map(|(a, b)| a.dot(*b)).sum()
}

/// Produit doublement contracté `A : B`.
pub(crate) fn contract(a: DMat3, b: DMat3) -> f64 {
    a.to_cols_array()
        .iter()
        .zip(b.to_cols_array())
        .map(|(x, y)| x * y)
        .sum()
}

/// Réponse `K_e δ` d'un élément aux déplacements `delta` de ses quatre sommets.
fn response(e: &Element, r: &DMat3, mu: f64, lambda: f64, delta: [DVec3; 4]) -> [DVec3; 4] {
    let d_ds = DMat3::from_cols(
        delta[0] - delta[3],
        delta[1] - delta[3],
        delta[2] - delta[3],
    );
    let d_f = d_ds * e.dm_inv;
    let local = r.transpose() * d_f;
    let sym = (local + local.transpose()) * 0.5;
    let d_p = *r * (sym * (2.0 * mu) + DMat3::IDENTITY * (lambda * trace(local)));
    // `K δ = −df` avec `dH = −W dP D_m⁻ᵀ` : le signe s'annule.
    // `d(s² P(F/s)) = s dP(F_e; dF)`.
    corners((d_p * e.dm_inv.transpose()) * (e.volume * e.stretch))
}

/// Place des blocs `3 × 3` de `K` : une ligne par sommet, une colonne par
/// sommet voisin (qui partage un élément), dans l'ordre croissant. Ne dépend que
/// du maillage : calculée une fois.
#[derive(Debug, Clone)]
pub(crate) struct Pattern {
    /// Début de chaque ligne dans `columns` (`sommets + 1` entrées).
    rows: Vec<usize>,
    columns: Vec<usize>,
    /// Pour chaque entrée de l'incidence (élément, coin), la place des quatre
    /// blocs `K_coin,b` dans la ligne du coin.
    slots: Vec<[usize; 4]>,
}

impl Pattern {
    pub(crate) fn new(elements: &[Element], incidence: &Incidence) -> Self {
        let nodes = incidence.start.len() - 1;
        let mut rows = Vec::with_capacity(nodes + 1);
        rows.push(0);
        let mut columns = Vec::new();
        let mut slots = vec![[0; 4]; incidence.entries.len()];
        for node in 0..nodes {
            let range = incidence.start[node]..incidence.start[node + 1];
            let mut near: Vec<usize> = incidence.entries[range.clone()]
                .iter()
                .flat_map(|&(element, _)| elements[element].nodes)
                .collect();
            near.sort_unstable();
            near.dedup();
            let base = columns.len();
            for entry in range {
                let element = &elements[incidence.entries[entry].0];
                slots[entry] = element
                    .nodes
                    .map(|other| base + near.binary_search(&other).expect("voisin de l'élément"));
            }
            columns.extend(near);
            rows.push(columns.len());
        }
        Self {
            rows,
            columns,
            slots,
        }
    }

    /// `K` à rotations fixées, par blocs. Bloc des coins `a`, `b` d'un élément,
    /// avec `q_c = R g_c` (`g_c` : lignes de `D_m⁻¹`, `g₃ = −g₀ − g₁ − g₂`) :
    /// `K_ab = W s e [μ (q_a·q_b) I + μ q_b q_aᵀ + λ q_a q_bᵀ]`, développement de
    /// [`response`] (`e` : facteur du module). Chaque ligne additionne ses
    /// éléments dans l'ordre croissant : mêmes bits quel que soit le nombre de fils.
    pub(crate) fn assemble(
        &self,
        elements: &[Element],
        incidence: &Incidence,
        compute: &Compute,
        material: &Material,
        rotations: &[DMat3],
    ) -> Vec<DMat3> {
        let (mu, lambda) = (material.mu(), material.lambda());
        let mut blocks = vec![DMat3::ZERO; self.columns.len()];
        let mut lines: Vec<&mut [DMat3]> = Vec::with_capacity(self.rows.len() - 1);
        let mut rest = blocks.as_mut_slice();
        for pair in self.rows.windows(2) {
            let (line, tail) = rest.split_at_mut(pair[1] - pair[0]);
            lines.push(line);
            rest = tail;
        }
        compute.for_each_mut(&mut lines, |node, line| {
            let base = self.rows[node];
            for entry in incidence.start[node]..incidence.start[node + 1] {
                let (index, corner) = incidence.entries[entry];
                let (e, r) = (&elements[index], rotations[index]);
                let g = e.dm_inv.transpose();
                let q = [
                    g.x_axis,
                    g.y_axis,
                    g.z_axis,
                    -(g.x_axis + g.y_axis + g.z_axis),
                ]
                .map(|column| r * column);
                let weight = e.volume * e.stretch * e.modulus;
                let (mu, lambda) = (mu * weight, lambda * weight);
                let qa = q[corner];
                for (qb, slot) in q.iter().zip(self.slots[entry]) {
                    let block = DMat3::from_cols(
                        qa * (lambda * qb.x) + *qb * (mu * qa.x),
                        qa * (lambda * qb.y) + *qb * (mu * qa.y),
                        qa * (lambda * qb.z) + *qb * (mu * qa.z),
                    ) + DMat3::from_diagonal(DVec3::splat(mu * qa.dot(*qb)));
                    line[slot - base] += block;
                }
            }
        });
        blocks
    }

    /// Structure donnée ligne par ligne (`rows` : début de chaque ligne dans
    /// `columns`), pour d'autres éléments : [`Self::assemble`] n'y sert pas.
    pub(crate) fn from_rows(rows: Vec<usize>, columns: Vec<usize>) -> Self {
        Self {
            rows,
            columns,
            slots: Vec::new(),
        }
    }

    /// Nombre de sommets.
    pub(crate) fn nodes(&self) -> usize {
        self.rows.len() - 1
    }

    /// Places des blocs de la ligne `node` (dans les blocs assemblés).
    pub(crate) fn row(&self, node: usize) -> std::ops::Range<usize> {
        self.rows[node]..self.rows[node + 1]
    }

    /// Voisins de `node` (lui compris), en ordre croissant : colonnes de sa ligne.
    pub(crate) fn neighbours(&self, node: usize) -> &[usize] {
        &self.columns[self.row(node)]
    }

    /// `out = K x` pour des blocs rendus par [`Self::assemble`].
    pub(crate) fn apply(
        &self,
        compute: &Compute,
        blocks: &[DMat3],
        x: &[DVec3],
        out: &mut [DVec3],
    ) {
        compute.for_each_mut(out, |node, value| {
            let range = self.rows[node]..self.rows[node + 1];
            let mut sum = DVec3::ZERO;
            for (&column, block) in self.columns[range.clone()].iter().zip(&blocks[range]) {
                sum += *block * x[column];
            }
            *value = sum;
        });
    }
}

/// Diagonale de `K` (coefficients `K[3i+a, 3i+a]`), pour le préconditionneur de
/// Jacobi : la réponse de chaque élément à un déplacement unité d'un sommet, selon
/// un axe.
pub(crate) fn stiffness_diagonal(
    elements: &[Element],
    incidence: &Incidence,
    compute: &Compute,
    material: &Material,
    rotations: &[DMat3],
    out: &mut [DVec3],
) {
    let (mu, lambda) = (material.mu(), material.lambda());
    let parts = compute.map(elements.len(), |i| {
        let (e, r) = (&elements[i], &rotations[i]);
        let mut diagonal = [DVec3::ZERO; 4];
        for (corner, entry) in diagonal.iter_mut().enumerate() {
            for axis in 0..3 {
                let mut delta = [DVec3::ZERO; 4];
                delta[corner][axis] = 1.0;
                entry[axis] =
                    response(e, r, mu * e.modulus, lambda * e.modulus, delta)[corner][axis];
            }
        }
        diagonal
    });
    incidence.gather(compute, &parts, out);
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::DQuat;

    /// La matrice assemblée donne le même produit que la réponse élément par
    /// élément, à l'arrondi près.
    #[test]
    fn the_assembled_stiffness_multiplies_like_the_elements() {
        let mesh = TetMesh::block(DVec3::new(1.0, 0.5, 0.3), (4, 3, 2)).unwrap();
        let material = Material::new(2e6, 0.35, 1000.0).unwrap();
        let mut elements = elements(&mesh);
        for (i, e) in elements.iter_mut().enumerate() {
            e.stretch = 1.0 + 0.01 * (i % 3) as f64;
            e.modulus = 1.0 - 0.1 * (i % 4) as f64;
        }
        let incidence = Incidence::new(&elements, mesh.rest.len());
        let rotations: Vec<DMat3> = (0..elements.len())
            .map(|i| {
                let axis = DVec3::new(1.0, (i as f64).sin(), 0.5).normalize();
                DMat3::from_quat(DQuat::from_axis_angle(axis, 0.1 * i as f64))
            })
            .collect();
        let delta: Vec<DVec3> = (0..mesh.rest.len())
            .map(|k| DVec3::new((k as f64).sin(), (2.0 * k as f64).cos(), 0.3) * 1e-3)
            .collect();
        let compute = Compute::serial();
        let mut expected = vec![DVec3::ZERO; delta.len()];
        let mut scratch = Vec::new();
        stiffness_apply(
            &elements,
            &incidence,
            &compute,
            &material,
            &rotations,
            &delta,
            &mut expected,
            &mut scratch,
        );
        let pattern = Pattern::new(&elements, &incidence);
        let blocks = pattern.assemble(&elements, &incidence, &compute, &material, &rotations);
        let mut found = vec![DVec3::ZERO; delta.len()];
        pattern.apply(&compute, &blocks, &delta, &mut found);
        let scale = expected.iter().map(|v| v.length()).fold(0.0, f64::max);
        for (a, b) in expected.iter().zip(&found) {
            assert!((*a - *b).length() <= 1e-13 * scale, "{a} contre {b}");
        }
        // Symétrique, comme `K`.
        let largest = blocks
            .iter()
            .flat_map(|b| b.to_cols_array())
            .fold(0.0, |m: f64, v| m.max(v.abs()));
        for node in 0..delta.len() {
            for slot in pattern.rows[node]..pattern.rows[node + 1] {
                let other = pattern.columns[slot];
                let back = (pattern.rows[other]..pattern.rows[other + 1])
                    .find(|&s| pattern.columns[s] == node)
                    .unwrap();
                let difference = blocks[slot] - blocks[back].transpose();
                assert!(
                    difference
                        .to_cols_array()
                        .iter()
                        .all(|v| v.abs() <= 1e-12 * largest)
                );
            }
        }
    }

    #[test]
    fn the_polar_rotation_recovers_a_rotation_times_a_stretch() {
        let q = DQuat::from_axis_angle(DVec3::new(1.0, 2.0, -1.0).normalize(), 0.9);
        let stretch = DMat3::from_cols(
            DVec3::new(1.2, 0.1, 0.0),
            DVec3::new(0.1, 0.9, 0.05),
            DVec3::new(0.0, 0.05, 1.1),
        );
        let r = rotation(DMat3::from_quat(q) * stretch).unwrap();
        let expected = DMat3::from_quat(q);
        assert!(
            (r - expected)
                .to_cols_array()
                .iter()
                .all(|v| v.abs() <= 1e-13)
        );
        // Retourné ou plat : une vraie rotation, pas une symétrie.
        for z in [-0.4, 0.0] {
            let f = expected * DMat3::from_diagonal(DVec3::new(1.2, 0.9, z));
            let found = rotation(f).unwrap();
            assert!((found.determinant() - 1.0).abs() < 1e-14);
            assert!(
                (found - expected)
                    .to_cols_array()
                    .iter()
                    .all(|v| v.abs() < 1e-14)
            );
        }
        assert!(rotation(DMat3::from_diagonal(DVec3::new(1.0, f64::NAN, 1.0))).is_none());
    }
}
