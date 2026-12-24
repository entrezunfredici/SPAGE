//! Tétraèdres **quadratiques** à 10 nœuds (coins et milieux des arêtes), même
//! élasticité corotationnelle que les tétraèdres linéaires, rotation prise en
//! chaque point d'intégration.
//!
//! Un tétraèdre linéaire a une déformation constante : en flexion, il ne peut
//! pas représenter la variation de la déformation dans l'épaisseur, et une poutre
//! fine maillée de deux éléments dans l'épaisseur est 5 à 7 fois trop raide
//! (verrouillage, mesuré le 23 décembre 2026). Le tétraèdre quadratique a une
//! déformation linéaire dans l'élément : il représente exactement la flexion
//! pure d'une poutre (déplacements de degré 2).
//!
//! Fonctions de forme, en coordonnées barycentriques `Lₐ` : coin `Nₐ = Lₐ (2 Lₐ − 1)`,
//! milieu de l'arête `ab` : `N_ab = 4 Lₐ L_b` (Zienkiewicz, Taylor et Zhu, *The
//! Finite Element Method: Its Basis and Fundamentals*, 7e éd., 2013, § 6.6).
//! Intégration à 4 points de Hammer, exacte pour le degré 2 (même ouvrage,
//! tableau 6.4) : la rigidité d'un élément à bords droits l'est donc exactement.
//!
//! Le reste du solide (masses concentrées, chaleur, contacts, contrôle des
//! éléments retournés) travaille sur la **subdivision** de chaque élément en 8
//! tétraèdres linéaires, qui a exactement les mêmes nœuds : 4 tétraèdres de coin
//! et l'octaèdre central coupé selon une diagonale.

use std::collections::BTreeMap;

use engine_core::Compute;
use glam::{DMat3, DVec3};

use crate::element::{Element, Pattern, rotation};
use crate::{DeformableError, Material, TetMesh};

/// Points d'intégration par élément.
const POINTS: usize = 4;
/// Règle de Hammer à 4 points : `(α, β, β, β)` et permutations, poids `V/4`.
const ALPHA: f64 = 0.585_410_196_624_968_5;
const BETA: f64 = 0.138_196_601_125_010_5;
/// Arêtes d'un tétraèdre, dans l'ordre des nœuds 4 à 9 de l'élément.
const EDGES: [(usize, usize); 6] = [(0, 1), (0, 2), (0, 3), (1, 2), (1, 3), (2, 3)];

/// Un tétraèdre quadratique au repos.
#[derive(Debug, Clone)]
pub(crate) struct Element10 {
    /// Coins, puis milieux des arêtes dans l'ordre de [`EDGES`].
    pub(crate) nodes: [usize; 10],
    /// Gradients des fonctions de forme au repos, en chaque point d'intégration.
    gradients: [[DVec3; 10]; POINTS],
    /// Poids d'un point d'intégration : `V/4` (m³).
    weight: f64,
    /// Ses 8 tétraèdres linéaires (rangs dans les éléments du solide), dont il
    /// tire sa dilatation thermique et son facteur de module (moyennes).
    pub(crate) parts: [usize; 8],
}

/// Les éléments quadratiques d'un solide et leur assemblage.
#[derive(Debug, Clone)]
pub(crate) struct Quadratic {
    pub(crate) elements: Vec<Element10>,
    /// Éléments de chaque nœud, dans l'ordre croissant : `(élément, nœud local)`.
    start: Vec<usize>,
    entries: Vec<(usize, usize)>,
    /// Pour chaque entrée, la place des 10 blocs `K_nœud,b` dans la ligne du nœud.
    slots: Vec<[usize; 10]>,
    /// Structure de la rigidité assemblée.
    pattern: Pattern,
}

/// Subdivise `mesh` : nœuds de milieu d'arête ajoutés **après** les sommets
/// d'origine (dont les indices ne changent pas), 8 tétraèdres linéaires par
/// élément. Rend le maillage subdivisé et les 10 nœuds de chaque élément.
pub(crate) fn refine(mesh: &TetMesh) -> Result<(TetMesh, Vec<[usize; 10]>), DeformableError> {
    let mut rest = mesh.rest.clone();
    let mut middle: BTreeMap<(usize, usize), usize> = BTreeMap::new();
    let mut quadratic = Vec::with_capacity(mesh.tets.len());
    let mut tets = Vec::with_capacity(8 * mesh.tets.len());
    for corners in &mesh.tets {
        let mut nodes = [0; 10];
        nodes[..4].copy_from_slice(corners);
        for (k, &(a, b)) in EDGES.iter().enumerate() {
            let (p, q) = (corners[a], corners[b]);
            let key = (p.min(q), p.max(q));
            nodes[4 + k] = *middle.entry(key).or_insert_with(|| {
                rest.push((mesh.rest[p] + mesh.rest[q]) * 0.5);
                rest.len() - 1
            });
        }
        let [c0, c1, c2, c3, m01, m02, m03, m12, m13, m23] = nodes;
        let pieces = [
            [c0, m01, m02, m03],
            [c1, m01, m12, m13],
            [c2, m02, m12, m23],
            [c3, m03, m13, m23],
            // Octaèdre central, autour de la diagonale `m02 – m13`.
            [m02, m13, m01, m12],
            [m02, m13, m12, m23],
            [m02, m13, m23, m03],
            [m02, m13, m03, m01],
        ];
        let sign = |t: [usize; 4]| {
            DMat3::from_cols(
                rest[t[0]] - rest[t[3]],
                rest[t[1]] - rest[t[3]],
                rest[t[2]] - rest[t[3]],
            )
            .determinant()
            .signum()
        };
        let parent = sign(*corners);
        for mut piece in pieces {
            // Même orientation que l'élément d'origine.
            if sign(piece) != parent {
                piece.swap(0, 1);
            }
            tets.push(piece);
        }
        quadratic.push(nodes);
    }
    Ok((TetMesh::new(rest, tets)?, quadratic))
}

impl Quadratic {
    /// Éléments à 10 nœuds `nodes` sur les positions de repos `rest` ; l'élément
    /// `i` a pour parties les tétraèdres linéaires `8 i .. 8 i + 8`.
    pub(crate) fn new(rest: &[DVec3], nodes: Vec<[usize; 10]>) -> Self {
        let elements: Vec<Element10> = nodes
            .into_iter()
            .enumerate()
            .map(|(index, nodes)| {
                let [a, b, c, d] = [nodes[0], nodes[1], nodes[2], nodes[3]];
                let dm = DMat3::from_cols(rest[a] - rest[d], rest[b] - rest[d], rest[c] - rest[d]);
                let inverse = dm.inverse();
                // `(L₀, L₁, L₂) = D_m⁻¹ (X − X₃)` : gradients = lignes de `D_m⁻¹`.
                let mut slopes = [inverse.row(0), inverse.row(1), inverse.row(2), DVec3::ZERO];
                slopes[3] = -(slopes[0] + slopes[1] + slopes[2]);
                let gradients = std::array::from_fn(|point| {
                    let l: [f64; 4] =
                        std::array::from_fn(|k| if k == point { ALPHA } else { BETA });
                    let mut g = [DVec3::ZERO; 10];
                    for corner in 0..4 {
                        g[corner] = slopes[corner] * (4.0 * l[corner] - 1.0);
                    }
                    for (k, &(i, j)) in EDGES.iter().enumerate() {
                        g[4 + k] = (slopes[j] * l[i] + slopes[i] * l[j]) * 4.0;
                    }
                    g
                });
                Element10 {
                    nodes,
                    gradients,
                    weight: dm.determinant().abs() / 6.0 / POINTS as f64,
                    parts: std::array::from_fn(|k| 8 * index + k),
                }
            })
            .collect();
        let count = rest.len();
        let mut start = vec![0usize; count + 1];
        for e in &elements {
            for &n in &e.nodes {
                start[n + 1] += 1;
            }
        }
        for i in 0..count {
            start[i + 1] += start[i];
        }
        let mut next = start.clone();
        let mut entries = vec![(0, 0); start[count]];
        for (i, e) in elements.iter().enumerate() {
            for (local, &n) in e.nodes.iter().enumerate() {
                entries[next[n]] = (i, local);
                next[n] += 1;
            }
        }
        let mut rows = Vec::with_capacity(count + 1);
        rows.push(0);
        let mut columns = Vec::new();
        let mut slots = vec![[0; 10]; entries.len()];
        for node in 0..count {
            let range = start[node]..start[node + 1];
            let mut near: Vec<usize> = entries[range.clone()]
                .iter()
                .flat_map(|&(element, _)| elements[element].nodes)
                .collect();
            near.sort_unstable();
            near.dedup();
            let base = columns.len();
            for entry in range {
                let element = &elements[entries[entry].0];
                slots[entry] = element
                    .nodes
                    .map(|other| base + near.binary_search(&other).expect("voisin de l'élément"));
            }
            columns.extend(near);
            rows.push(columns.len());
        }
        Self {
            elements,
            start,
            entries,
            slots,
            pattern: Pattern::from_rows(rows, columns),
        }
    }

    /// Structure de la rigidité assemblée (voisins par élément quadratique).
    pub(crate) fn pattern(&self) -> &Pattern {
        &self.pattern
    }

    /// Dilatation thermique libre et facteur de module d'un élément : moyennes
    /// sur ses parties linéaires, pondérées par leur volume.
    fn state(e: &Element10, parts: &[Element]) -> (f64, f64) {
        let (mut volume, mut stretch, mut modulus) = (0.0, 0.0, 0.0);
        for &k in &e.parts {
            let part = &parts[k];
            volume += part.volume;
            stretch += part.stretch * part.volume;
            modulus += part.modulus * part.volume;
        }
        (stretch / volume, modulus / volume)
    }

    /// `out[n] = Σ parts[élément][nœud local]`, dans l'ordre des éléments.
    fn gather(&self, compute: &Compute, parts: &[[DVec3; 10]], out: &mut [DVec3]) {
        compute.for_each_mut(out, |node, value| {
            let mut sum = DVec3::ZERO;
            for &(element, local) in &self.entries[self.start[node]..self.start[node + 1]] {
                sum += parts[element][local];
            }
            *value = sum;
        });
    }

    /// Gradient de déformation au point `point`.
    fn gradient(e: &Element10, point: usize, x: &[DVec3]) -> DMat3 {
        let mut f = DMat3::ZERO;
        for (&n, g) in e.nodes.iter().zip(&e.gradients[point]) {
            f += DMat3::from_cols(x[n] * g.x, x[n] * g.y, x[n] * g.z);
        }
        f
    }

    /// Énergie élastique (J), comme [`crate::element::energy`] en chaque point.
    pub(crate) fn energy(
        &self,
        parts: &[Element],
        compute: &Compute,
        material: &Material,
        x: &[DVec3],
    ) -> Result<f64, DeformableError> {
        let (mu, lambda) = (material.mu(), material.lambda());
        let per_element = compute.map(self.elements.len(), |i| {
            let e = &self.elements[i];
            let (s, modulus) = Self::state(e, parts);
            let mut total = 0.0;
            for point in 0..POINTS {
                let f = Self::gradient(e, point, x) * (1.0 / s);
                let r = rotation(f).ok_or(DeformableError::InvertedElement(e.parts[0]))?;
                let diff = f - r;
                let squared: f64 = diff.to_cols_array().iter().map(|v| v * v).sum();
                let t = trace(r.transpose() * f - DMat3::IDENTITY);
                total += modulus * s.powi(3) * e.weight * (mu * squared + 0.5 * lambda * t * t);
            }
            Ok(total)
        });
        per_element
            .into_iter()
            .try_fold(0.0, |total, v| Ok(total + v?))
    }

    /// Forces élastiques (N) ; rend les rotations de chaque point (4 par
    /// élément). `f_n = −Σ_q W_q s² P_q ∇N_n(q)`.
    pub(crate) fn forces(
        &self,
        parts: &[Element],
        compute: &Compute,
        material: &Material,
        x: &[DVec3],
        out: &mut [DVec3],
    ) -> Result<Vec<DMat3>, DeformableError> {
        let (mu, lambda) = (material.mu(), material.lambda());
        let per_element = compute.map(self.elements.len(), |i| {
            let e = &self.elements[i];
            let (s, modulus) = Self::state(e, parts);
            let mut rotations = [DMat3::ZERO; POINTS];
            let mut contribution = [DVec3::ZERO; 10];
            for (point, slot) in rotations.iter_mut().enumerate() {
                let f = Self::gradient(e, point, x) * (1.0 / s);
                let r = rotation(f).ok_or(DeformableError::InvertedElement(e.parts[0]))?;
                let p = ((f - r) * (2.0 * mu)
                    + r * (lambda * trace(r.transpose() * f - DMat3::IDENTITY)))
                    * modulus;
                for (c, g) in contribution.iter_mut().zip(&e.gradients[point]) {
                    *c -= (p * *g) * (e.weight * s * s);
                }
                *slot = r;
            }
            Ok((rotations, contribution))
        });
        let mut rotations = Vec::with_capacity(POINTS * self.elements.len());
        let mut contributions = Vec::with_capacity(self.elements.len());
        for item in per_element {
            let (r, c) = item?;
            rotations.extend(r);
            contributions.push(c);
        }
        self.gather(compute, &contributions, out);
        Ok(rotations)
    }

    /// Chaleur de la déformation de chaque élément (J sur le pas), comme
    /// [`crate::Solid::mechanical_heat`] pour les tétraèdres linéaires, mais aux
    /// quatre points de quadrature : effet thermoélastique
    /// `T̄ W (f' g + f s' ∂g/∂s) : ΔF` (`F` au milieu du pas) et dissipation de
    /// Rayleigh `β wᵀ K w / h`. `T̄` est la moyenne, pondérée par le volume, des
    /// parties linéaires ; `rates(T̄)` rend `(s', f')`.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn heat_energies(
        &self,
        parts: &[Element],
        compute: &Compute,
        material: &Material,
        positions: (&[DVec3], &[DVec3]),
        w: &[DVec3],
        temperatures: &[f64],
        rates: &(impl Fn(f64) -> (f64, f64) + Sync),
        beta: f64,
        time_step: f64,
    ) -> Result<Vec<f64>, DeformableError> {
        let (mu, lambda) = (material.mu(), material.lambda());
        let (before, after) = positions;
        let per_element = compute.map(self.elements.len(), |i| {
            let e = &self.elements[i];
            let (s, modulus) = Self::state(e, parts);
            let (mut volume, mut mean) = (0.0, 0.0);
            for &k in &e.parts {
                let part = &parts[k];
                volume += part.volume;
                mean +=
                    part.volume * part.nodes.iter().map(|&n| temperatures[n]).sum::<f64>() / 4.0;
            }
            let mean = mean / volume;
            let (stretch_rate, modulus_rate) = rates(mean);
            let mut energy = 0.0;
            for point in 0..POINTS {
                let f0 = Self::gradient(e, point, before);
                let f1 = Self::gradient(e, point, after);
                let (g, dg, r) =
                    crate::element::stress_and_stretch_rate_at(s, (f0 + f1) * 0.5, mu, lambda)
                        .ok_or(DeformableError::InvertedElement(e.parts[0]))?;
                let rate = g * modulus_rate + dg * (modulus * stretch_rate);
                energy += mean * e.weight * crate::element::contract(rate, f1 - f0);
                if beta != 0.0 {
                    let d_f = Self::gradient(e, point, w);
                    let local = r.transpose() * d_f;
                    let sym = (local + local.transpose()) * 0.5;
                    let k_w = 2.0 * mu * modulus * crate::element::contract(sym, sym)
                        + lambda * modulus * trace(local) * trace(local);
                    energy += beta * e.weight * s * k_w / time_step;
                }
            }
            Ok(energy)
        });
        per_element.into_iter().collect()
    }

    /// Volumes au repos des parties linéaires de l'élément `i` (pour répartir sa chaleur).
    pub(crate) fn part_range(&self, i: usize) -> [usize; 8] {
        self.elements[i].parts
    }

    /// Produit `K δ` à rotations fixées (voir [`crate::element::stiffness_apply`]).
    pub(crate) fn stiffness_apply(
        &self,
        parts: &[Element],
        compute: &Compute,
        material: &Material,
        rotations: &[DMat3],
        delta: &[DVec3],
        out: &mut [DVec3],
    ) {
        let (mu, lambda) = (material.mu(), material.lambda());
        let contributions = compute.map(self.elements.len(), |i| {
            let e = &self.elements[i];
            let (s, modulus) = Self::state(e, parts);
            let mut contribution = [DVec3::ZERO; 10];
            for point in 0..POINTS {
                let r = rotations[POINTS * i + point];
                let mut d_f = DMat3::ZERO;
                for (&n, g) in e.nodes.iter().zip(&e.gradients[point]) {
                    d_f += DMat3::from_cols(delta[n] * g.x, delta[n] * g.y, delta[n] * g.z);
                }
                let local = r.transpose() * d_f;
                let sym = (local + local.transpose()) * 0.5;
                let d_p = r
                    * (sym * (2.0 * mu * modulus)
                        + DMat3::IDENTITY * (lambda * modulus * trace(local)));
                for (c, g) in contribution.iter_mut().zip(&e.gradients[point]) {
                    *c += (d_p * *g) * (e.weight * s);
                }
            }
            contribution
        });
        self.gather(compute, &contributions, out);
    }

    /// Blocs `3 × 3` de `K` à rotations fixées, à la place de [`Self::pattern`] :
    /// `K_ab = Σ_q W_q s e [μ (q_a·q_b) I + μ q_b q_aᵀ + λ q_a q_bᵀ]`,
    /// `q = R_q ∇N(q)`. Chaque ligne additionne ses éléments dans l'ordre
    /// croissant : mêmes bits quel que soit le nombre de fils.
    pub(crate) fn assemble(
        &self,
        parts: &[Element],
        compute: &Compute,
        material: &Material,
        rotations: &[DMat3],
    ) -> Vec<DMat3> {
        let (mu, lambda) = (material.mu(), material.lambda());
        let rows = self.pattern.nodes();
        let mut lines: Vec<Vec<DMat3>> = (0..rows)
            .map(|node| vec![DMat3::ZERO; self.pattern.row(node).len()])
            .collect();
        compute.for_each_mut(&mut lines, |node, line| {
            let base = self.pattern.row(node).start;
            for entry in self.start[node]..self.start[node + 1] {
                let (index, local) = self.entries[entry];
                let e = &self.elements[index];
                let (s, modulus) = Self::state(e, parts);
                let scale = e.weight * s * modulus;
                let (mu, lambda) = (mu * scale, lambda * scale);
                for point in 0..POINTS {
                    let r = rotations[POINTS * index + point];
                    let qa = r * e.gradients[point][local];
                    for (g, slot) in e.gradients[point].iter().zip(self.slots[entry]) {
                        let qb = r * *g;
                        let block = DMat3::from_cols(
                            qa * (lambda * qb.x) + qb * (mu * qa.x),
                            qa * (lambda * qb.y) + qb * (mu * qa.y),
                            qa * (lambda * qb.z) + qb * (mu * qa.z),
                        ) + DMat3::from_diagonal(DVec3::splat(mu * qa.dot(qb)));
                        line[slot - base] += block;
                    }
                }
            }
        });
        lines.into_iter().flatten().collect()
    }

    /// Diagonale de `K` (coefficients `K[3n+a, 3n+a]`), pour le préconditionneur.
    pub(crate) fn stiffness_diagonal(
        &self,
        parts: &[Element],
        compute: &Compute,
        material: &Material,
        rotations: &[DMat3],
        out: &mut [DVec3],
    ) {
        let (mu, lambda) = (material.mu(), material.lambda());
        let contributions = compute.map(self.elements.len(), |i| {
            let e = &self.elements[i];
            let (s, modulus) = Self::state(e, parts);
            let scale = e.weight * s * modulus;
            let mut diagonal = [DVec3::ZERO; 10];
            for point in 0..POINTS {
                let r = rotations[POINTS * i + point];
                for (d, g) in diagonal.iter_mut().zip(&e.gradients[point]) {
                    let q = r * *g;
                    *d += (DVec3::splat(mu * q.length_squared()) + q * q * (mu + lambda)) * scale;
                }
            }
            diagonal
        });
        self.gather(compute, &contributions, out);
    }
}

fn trace(m: DMat3) -> f64 {
    m.x_axis.x + m.y_axis.y + m.z_axis.z
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::DQuat;

    /// Rigidité assemblée, produit élément par élément et diagonale : même `K`,
    /// pour des rotations, dilatations et modules différents d'un point à l'autre.
    #[test]
    fn the_assembled_stiffness_matches_the_element_products() {
        let mesh = TetMesh::block(DVec3::new(1.0, 0.5, 0.3), (2, 2, 1)).unwrap();
        let (refined, nodes) = refine(&mesh).unwrap();
        let material = Material::new(2e6, 0.35, 1000.0).unwrap();
        let mut parts = crate::element::elements(&refined);
        for (i, e) in parts.iter_mut().enumerate() {
            e.stretch = 1.0 + 0.01 * (i % 3) as f64;
            e.modulus = 1.0 - 0.1 * (i % 4) as f64;
        }
        let quadratic = Quadratic::new(&refined.rest, nodes);
        let count = POINTS * quadratic.elements.len();
        let rotations: Vec<DMat3> = (0..count)
            .map(|i| {
                let axis = DVec3::new(1.0, (i as f64).sin(), 0.5).normalize();
                DMat3::from_quat(DQuat::from_axis_angle(axis, 0.1 * i as f64))
            })
            .collect();
        let n = refined.rest.len();
        let delta: Vec<DVec3> = (0..n)
            .map(|k| DVec3::new((k as f64).sin(), (2.0 * k as f64).cos(), 0.3) * 1e-3)
            .collect();
        let compute = Compute::serial();
        let mut direct = vec![DVec3::ZERO; n];
        quadratic.stiffness_apply(&parts, &compute, &material, &rotations, &delta, &mut direct);
        let blocks = quadratic.assemble(&parts, &compute, &material, &rotations);
        let mut assembled = vec![DVec3::ZERO; n];
        quadratic
            .pattern()
            .apply(&compute, &blocks, &delta, &mut assembled);
        let scale = direct.iter().map(|v| v.length()).fold(0.0, f64::max);
        for (a, b) in direct.iter().zip(&assembled) {
            assert!((*a - *b).length() <= 1e-12 * scale, "{a} contre {b}");
        }
        let mut diagonal = vec![DVec3::ZERO; n];
        quadratic.stiffness_diagonal(&parts, &compute, &material, &rotations, &mut diagonal);
        for (node, d) in diagonal.iter().enumerate() {
            let own = quadratic
                .pattern()
                .neighbours(node)
                .binary_search(&node)
                .unwrap();
            let block = blocks[quadratic.pattern().row(node).start + own];
            for axis in 0..3 {
                let entry = block.col(axis)[axis];
                assert!(
                    (d[axis] - entry).abs() <= 1e-12 * entry.abs(),
                    "{} contre {entry}",
                    d[axis]
                );
            }
        }
    }
}
