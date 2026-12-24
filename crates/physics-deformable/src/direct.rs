//! Résolution directe des systèmes de Newton : Cholesky en profil (« enveloppe »)
//! après une renumérotation de Cuthill-McKee inverse.
//!
//! Une barre d'acier fine est très mal conditionnée : le gradient conjugué y fait
//! plus de mille itérations par itération de Newton (mesuré le 24 décembre 2026 :
//! barre de 2 m × 3 cm, 480 tétraèdres, ~1 700 itérations, 40 ms par pas). La
//! factorisation exacte, elle, ne dépend pas du conditionnement : son coût est
//! fixé par la largeur du profil, petite pour un maillage allongé.
//!
//! Sources : George et Liu, *Computer Solution of Large Sparse Positive Definite
//! Systems* (Prentice-Hall, 1981), ch. 4 (méthode de l'enveloppe et
//! Cuthill-McKee inverse) ; Cuthill et McKee, « Reducing the bandwidth of sparse
//! symmetric matrices », *Proc. 24th ACM National Conference* (1969).

use std::collections::VecDeque;

use glam::{DMat3, DVec3};

use crate::DeformableError;
use crate::contact::PenaltyContact;
use crate::element::Pattern;

/// Coût de factorisation (`Σ largeur²` des lignes) au-delà duquel on garde le
/// gradient conjugué : `5e7` correspond à une dizaine de millisecondes. Un bloc
/// massif de 24 576 tétraèdres dépasse ce seuil de loin (profil de plusieurs
/// milliers de colonnes), une barre ou un petit solide reste dessous.
const DIRECT_LIMIT: f64 = 5e7;

/// Disposition de la factorisation : renumérotation et profil, fixés par le
/// maillage.
#[derive(Debug, Clone)]
pub(crate) struct Envelope {
    /// Nouveau rang de chaque sommet.
    rank: Vec<usize>,
    /// Première colonne de chaque ligne scalaire (numérotation nouvelle).
    first: Vec<usize>,
    /// Début de chaque ligne dans le stockage (`3 × sommets + 1` entrées).
    start: Vec<usize>,
    /// Coût de la factorisation : `Σ largeur²` des lignes.
    cost: f64,
    /// Part de ce coût accordée d'abord au gradient conjugué (`1` ; `0` pour
    /// toujours factoriser, dans les tests).
    pub(crate) trial: f64,
}

impl Envelope {
    /// Disposition pour la structure `pattern`, ou `None` si la factorisation
    /// coûterait plus que [`DIRECT_LIMIT`].
    pub(crate) fn new(pattern: &Pattern) -> Option<Self> {
        let nodes = pattern.nodes();
        let order = reverse_cuthill_mckee(pattern);
        let mut rank = vec![0; nodes];
        for (new, &old) in order.iter().enumerate() {
            rank[old] = new;
        }
        let mut first = vec![0; 3 * nodes];
        for (new, &old) in order.iter().enumerate() {
            let lowest = pattern
                .neighbours(old)
                .iter()
                .map(|&other| rank[other])
                .min()
                .unwrap_or(new)
                .min(new);
            for axis in 0..3 {
                first[3 * new + axis] = 3 * lowest;
            }
        }
        let mut start = Vec::with_capacity(3 * nodes + 1);
        start.push(0);
        let mut cost = 0.0;
        for (row, &column) in first.iter().enumerate() {
            let width = row - column + 1;
            cost += (width * width) as f64;
            start.push(start[row] + width);
        }
        (cost <= DIRECT_LIMIT).then_some(Self {
            rank,
            first,
            start,
            cost,
            trial: 1.0,
        })
    }

    /// Coût de la factorisation (`Σ largeur²` des lignes, en opérations), fois la
    /// part accordée au gradient conjugué.
    pub(crate) fn budget(&self) -> f64 {
        self.cost * self.trial
    }

    /// Résout `P (mass_shift M + stiff_shift K + pénalité) P δ = rhs` avec
    /// `δ = P δ`, où `P` est la projection des sommets (blocs `projections`,
    /// symétriques et idempotents) et `rhs` déjà projeté : la matrice factorisée est
    /// `P A P + (I − P)`, définie positive dès que `P A P` l'est sur l'image de `P`.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn solve(
        &self,
        pattern: &Pattern,
        blocks: &[DMat3],
        masses: &[f64],
        mass_shift: f64,
        stiff_shift: f64,
        touching: &[PenaltyContact],
        projections: &[DMat3],
        rhs: &[DVec3],
    ) -> Result<Vec<DVec3>, DeformableError> {
        let values = self.factorize(
            pattern,
            blocks,
            masses,
            (mass_shift, stiff_shift),
            touching,
            projections,
        )?;
        Ok(self.apply_inverse(&values, projections, rhs))
    }

    /// Factorisation de `P A P + (I − P)` (voir [`Self::solve`]), à réutiliser
    /// avec [`Self::apply_inverse`] pour plusieurs seconds membres.
    pub(crate) fn factorize(
        &self,
        pattern: &Pattern,
        blocks: &[DMat3],
        masses: &[f64],
        (mass_shift, stiff_shift): (f64, f64),
        touching: &[PenaltyContact],
        projections: &[DMat3],
    ) -> Result<Vec<f64>, DeformableError> {
        let nodes = self.rank.len();
        let mut values = vec![0.0; *self.start.last().unwrap_or(&0)];
        // Ajoute le bloc `block` en (sommet `a`, sommet `b`), partie inférieure.
        let add = |a: usize, b: usize, block: DMat3, values: &mut [f64]| {
            let (ra, rb) = (self.rank[a], self.rank[b]);
            if ra < rb {
                return;
            }
            for i in 0..3 {
                for j in 0..3 {
                    let (row, column) = (3 * ra + i, 3 * rb + j);
                    if column > row {
                        continue;
                    }
                    values[self.start[row] + column - self.first[row]] += block.col(j)[i];
                }
            }
        };
        for a in 0..nodes {
            let (pa, range) = (projections[a], pattern.row(a));
            for (&b, block) in pattern.neighbours(a).iter().zip(&blocks[range]) {
                let mut full = *block * stiff_shift;
                if a == b {
                    full += DMat3::from_diagonal(DVec3::splat(mass_shift * masses[a]));
                }
                add(a, b, pa * full * projections[b], &mut values);
            }
        }
        // Pénalité des faces : `k wᵢ wⱼ n nᵀ`, entre sommets d'une même face.
        for c in touching {
            let outer = DMat3::from_cols(
                c.normal * c.normal.x,
                c.normal * c.normal.y,
                c.normal * c.normal.z,
            );
            let sample = &c.sample;
            for (a, wa) in sample.nodes.iter().zip(&sample.weights) {
                for (b, wb) in sample.nodes.iter().zip(&sample.weights) {
                    let block = projections[*a] * outer * (c.stiffness * wa * wb) * projections[*b];
                    add(*a, *b, block, &mut values);
                }
            }
        }
        // `I − P` sur la diagonale : les directions bloquées restent découplées.
        for (a, p) in projections.iter().enumerate() {
            add(a, a, DMat3::IDENTITY - *p, &mut values);
        }
        self.factor(&mut values)?;
        Ok(values)
    }

    /// `δ = P (P A P + (I − P))⁻¹ rhs` pour une factorisation de
    /// [`Self::factorize`] ; `rhs` déjà projeté.
    pub(crate) fn apply_inverse(
        &self,
        values: &[f64],
        projections: &[DMat3],
        rhs: &[DVec3],
    ) -> Vec<DVec3> {
        let nodes = self.rank.len();
        let mut x = vec![0.0; 3 * nodes];
        for (a, value) in rhs.iter().enumerate() {
            for axis in 0..3 {
                x[3 * self.rank[a] + axis] = value[axis];
            }
        }
        self.substitute(values, &mut x);
        (0..nodes)
            .map(|a| {
                let r = 3 * self.rank[a];
                projections[a] * DVec3::new(x[r], x[r + 1], x[r + 2])
            })
            .collect()
    }

    /// Cholesky `A = L Lᵀ` en place, ligne par ligne (George et Liu, § 4.3).
    fn factor(&self, values: &mut [f64]) -> Result<(), DeformableError> {
        for row in 0..self.first.len() {
            let (base, begin) = (self.start[row], self.first[row]);
            for column in begin..row {
                let (other, from) = (self.start[column], self.first[column]);
                let low = begin.max(from);
                let mut sum = values[base + column - begin];
                let (left, right) = values.split_at(base);
                let a = &right[low - begin..column - begin];
                let b = &left[other + low - from..other + column - from];
                sum -= a.iter().zip(b).map(|(x, y)| x * y).sum::<f64>();
                values[base + column - begin] = sum / values[other + column - from];
            }
            let line = &values[base..base + row - begin];
            let pivot = values[base + row - begin] - line.iter().map(|x| x * x).sum::<f64>();
            if pivot.is_nan() || pivot <= 0.0 {
                return Err(DeformableError::NotConverged(
                    "factorisation (rigidité singulière : blocages insuffisants ?)",
                ));
            }
            values[base + row - begin] = pivot.sqrt();
        }
        Ok(())
    }

    /// `L y = b` puis `Lᵀ x = y`, en place.
    fn substitute(&self, values: &[f64], x: &mut [f64]) {
        for row in 0..x.len() {
            let (base, begin) = (self.start[row], self.first[row]);
            let line = &values[base..base + row - begin];
            let sum: f64 = line.iter().zip(&x[begin..row]).map(|(l, y)| l * y).sum();
            x[row] = (x[row] - sum) / values[base + row - begin];
        }
        for row in (0..x.len()).rev() {
            let (base, begin) = (self.start[row], self.first[row]);
            x[row] /= values[base + row - begin];
            let value = x[row];
            for (column, l) in (begin..row).zip(&values[base..base + row - begin]) {
                x[column] -= l * value;
            }
        }
    }
}

/// Ordre de Cuthill-McKee inverse : parcours en largeur depuis un sommet
/// pseudo-périphérique de chaque composante, voisins par degré croissant, puis
/// ordre renversé (George et Liu, § 4.3.1).
fn reverse_cuthill_mckee(pattern: &Pattern) -> Vec<usize> {
    let nodes = pattern.nodes();
    let degree = |node: usize| pattern.neighbours(node).len();
    let mut placed = vec![false; nodes];
    let mut order = Vec::with_capacity(nodes);
    let mut by_degree: Vec<usize> = (0..nodes).collect();
    by_degree.sort_by_key(|&node| (degree(node), node));
    for &seed in &by_degree {
        if placed[seed] {
            continue;
        }
        let root = peripheral(pattern, seed);
        let mut queue = VecDeque::from([root]);
        placed[root] = true;
        while let Some(node) = queue.pop_front() {
            order.push(node);
            let mut next: Vec<usize> = pattern
                .neighbours(node)
                .iter()
                .copied()
                .filter(|&other| !placed[other])
                .collect();
            next.sort_by_key(|&other| (degree(other), other));
            for other in next {
                placed[other] = true;
                queue.push_back(other);
            }
        }
    }
    order.reverse();
    order
}

/// Sommet pseudo-périphérique de la composante de `seed` : le dernier niveau d'un
/// parcours en largeur, tant que l'excentricité grandit (Gibbs, Poole et
/// Stockmeyer 1976, repris par George et Liu, § 4.3.2).
fn peripheral(pattern: &Pattern, seed: usize) -> usize {
    let mut root = seed;
    let mut depth = 0;
    loop {
        let levels = levels(pattern, root);
        let last = levels.last().expect("au moins la racine");
        let far = *last
            .iter()
            .min_by_key(|&&node| (pattern.neighbours(node).len(), node))
            .expect("niveau non vide");
        if levels.len() <= depth {
            return root;
        }
        depth = levels.len();
        root = far;
    }
}

/// Niveaux d'un parcours en largeur depuis `root`.
fn levels(pattern: &Pattern, root: usize) -> Vec<Vec<usize>> {
    let mut seen = vec![false; pattern.nodes()];
    seen[root] = true;
    let mut levels = vec![vec![root]];
    loop {
        let mut next = Vec::new();
        for &node in levels.last().expect("au moins la racine") {
            for &other in pattern.neighbours(node) {
                if !seen[other] {
                    seen[other] = true;
                    next.push(other);
                }
            }
        }
        if next.is_empty() {
            return levels;
        }
        levels.push(next);
    }
}

#[cfg(test)]
mod tests {
    use crate::{Material, Obstacle, Scheme, Solid, State, TetMesh};
    use glam::DVec3;

    /// Barre d'acier encastrée en `x = 0`.
    fn steel_bar(divisions: usize) -> (Solid, Vec<(usize, [bool; 3])>) {
        let mesh = TetMesh::block(DVec3::new(2.0, 0.03, 0.03), (divisions, 2, 2)).unwrap();
        let solid = Solid::new(mesh, Material::new(210e9, 0.3, 7800.0).unwrap());
        let fixed = (0..solid.mesh.rest.len())
            .filter(|&i| solid.mesh.rest[i].x.abs() < 1e-12)
            .map(|i| (i, [true; 3]))
            .collect();
        (solid, fixed)
    }

    /// Le même solide, toujours factorisé.
    fn factored(solid: &Solid) -> Solid {
        let mut copy = solid.clone();
        copy.direct.as_mut().expect("profil étroit").trial = 0.0;
        copy
    }

    /// Le même solide, résolu par le gradient conjugué.
    fn iterative(solid: &Solid) -> Solid {
        let mut copy = solid.clone();
        copy.direct = None;
        copy
    }

    fn gap(a: &State, b: &State) -> f64 {
        a.positions
            .iter()
            .zip(&b.positions)
            .map(|(p, q)| (*p - *q).length())
            .fold(0.0, f64::max)
    }

    #[test]
    fn a_long_bar_is_solved_directly_and_a_massive_block_is_not() {
        let (bar, _) = steel_bar(80);
        let envelope = bar.direct.as_ref().expect("barre : profil étroit");
        // Le profil ne grandit pas avec la longueur : au plus quelques tranches.
        let widest = (0..envelope.first.len())
            .map(|row| row - envelope.first[row] + 1)
            .max()
            .unwrap();
        assert!(widest <= 3 * 2 * 9, "profil de {widest} colonnes");
        let block = TetMesh::block(DVec3::splat(1.0), (16, 16, 16)).unwrap();
        let solid = Solid::new(block, Material::new(1e6, 0.3, 1000.0).unwrap());
        assert!(solid.direct.is_none());
    }

    /// Pas dynamiques d'une barre fléchie : mêmes positions qu'avec le gradient
    /// conjugué, à la précision de Newton près.
    #[test]
    fn the_direct_steps_match_the_conjugate_gradient() {
        let (solid, fixed) = steel_bar(20);
        let solid = factored(&solid);
        let reference = iterative(&solid);
        let mut loads: Vec<DVec3> = solid
            .masses
            .iter()
            .map(|m| DVec3::Z * (-9.81 * m))
            .collect();
        let tip: Vec<usize> = (0..loads.len())
            .filter(|&i| (solid.mesh.rest[i].x - 2.0).abs() < 1e-12)
            .collect();
        for &i in &tip {
            loads[i] += DVec3::new(0.0, 40.0, -150.0) / tip.len() as f64;
        }
        for scheme in [Scheme::BackwardEuler, Scheme::Trapezoidal] {
            let (mut a, mut b) = (solid.rest_state(), solid.rest_state());
            for _ in 0..40 {
                solid
                    .step(&mut a, &loads, &fixed, 1.0 / 120.0, scheme)
                    .unwrap();
                reference
                    .step(&mut b, &loads, &fixed, 1.0 / 120.0, scheme)
                    .unwrap();
            }
            let deflection = solid.mesh.rest[tip[0]].z - a.positions[tip[0]].z;
            assert!(deflection > 1e-4, "flèche {deflection}");
            assert!(gap(&a, &b) <= 1e-9 * deflection, "écart {:e}", gap(&a, &b));
        }
    }

    /// Équilibre statique : même solution ; un solide sans blocage est refusé
    /// comme par le gradient conjugué.
    #[test]
    fn the_static_solution_matches_and_a_free_solid_is_refused() {
        let (solid, fixed) = steel_bar(20);
        let solid = factored(&solid);
        let loads: Vec<DVec3> = solid
            .masses
            .iter()
            .map(|m| DVec3::Z * (-9.81 * m))
            .collect();
        let a = solid.solve_static(&loads, &fixed).unwrap();
        let b = iterative(&solid).solve_static(&loads, &fixed).unwrap();
        let worst = a
            .iter()
            .zip(&b)
            .map(|(p, q)| (*p - *q).length())
            .fold(0.0, f64::max);
        assert!(worst <= 1e-12, "écart {worst:e}");
        assert!(solid.solve_static(&loads, &[]).is_err());
    }

    /// Bloc mou qui tombe sur un plan incliné, avec frottement : sommets tenus sur
    /// une normale oblique et pénalité des faces. Chaque pas part du même état pour
    /// les deux solveurs : sur une trajectoire entière, un écart d'arrondi de
    /// `1e-16` fait basculer tôt ou tard une décision discrète du contact (sommet qui
    /// touche ou non), et les trajectoires se séparent alors de `~1e-4 m` (mesuré :
    /// accord à `1e-16` pendant dix pas, puis saut au onzième).
    #[test]
    fn contacts_on_a_tilted_plane_match_the_conjugate_gradient() {
        let mesh = TetMesh::block(DVec3::splat(0.2), (3, 3, 3)).unwrap();
        let solid = factored(&Solid::new(mesh, Material::new(2e5, 0.3, 1000.0).unwrap()));
        let reference = iterative(&solid);
        let normal = DVec3::new(0.3, 0.1, 1.0).normalize();
        let plane = [Obstacle::Plane {
            point: DVec3::new(0.1, 0.1, -0.05),
            normal,
        }];
        let loads: Vec<DVec3> = solid
            .masses
            .iter()
            .map(|m| DVec3::Z * (-9.81 * m))
            .collect();
        let mut a = solid.rest_state();
        let (mut touched, mut worst) = (0, 0.0_f64);
        for _ in 0..120 {
            let scheme = Scheme::BackwardEuler;
            let mut b = a.clone();
            touched += solid
                .step_with_contacts(&mut a, &loads, &[], 1.0 / 120.0, scheme, &plane, 0.5)
                .unwrap();
            reference
                .step_with_contacts(&mut b, &loads, &[], 1.0 / 120.0, scheme, &plane, 0.5)
                .unwrap();
            worst = worst.max(gap(&a, &b));
        }
        assert!(touched > 100, "le bloc doit rester en contact : {touched}");
        assert!(worst <= 1e-9, "écart d'un pas {worst:e}");
    }
}
