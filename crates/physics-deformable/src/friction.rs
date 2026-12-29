//! Frottement de Coulomb **dans** la réponse du solide ([ADR 0026](../../../.agents/design/adr/0026-friction-in-the-solve.md)).
//!
//! Après la résolution sans frottement, chaque contact porte une vitesse relative tangente
//! `v₀` et une borne `μ J_n` sur l'impulsion de frottement. Une impulsion tangente `J_l` au
//! contact `l` change la vitesse relative du contact `k` de `W_kl J_l`, où
//! `W = G rate/rt (P A P)⁻¹ Gᵀ` est l'opérateur de Delassus restreint aux contacts
//! (`A = mass_shift M + stiff_shift K` : la matrice du pas, voir [`crate::solve::Compliance`]).
//! Le problème de Coulomb sur les impulsions tangentes,
//! `v = v₀ + W J`, `|J_k| ≤ μ J_n,k`, collé (`v_k = 0`) à l'intérieur du disque et glissant
//! (`J_k` opposé à `v_k`) sur son bord, est résolu par Gauss-Seidel projeté (à la manière de
//! Jean et Moreau ; voir aussi Kaufman et al. 2008, Daviet et al. 2011 pour la résolution par
//! contact). Les vitesses du solide changent ensuite de `rate Σ y J / rt`.

use glam::DVec3;

use crate::DeformableError;
use crate::solve::{Scheme, Solid, State};

/// Balayages de Gauss-Seidel au plus.
const SWEEPS: usize = 200;

/// Contact frottant : un sommet tenu (un seul nœud, poids 1) ou un point de face (trois nœuds).
pub(crate) struct Frictional {
    /// Sommets du contact et poids de chacun.
    pub(crate) nodes: Vec<(usize, f64)>,
    /// Normale du contact.
    pub(crate) normal: DVec3,
    /// Borne `μ J_n` de l'impulsion de frottement (kg m/s).
    pub(crate) limit: f64,
    /// Vitesse relative tangente avant frottement (m/s).
    pub(crate) velocity: DVec3,
}

/// Impulsions de frottement et chaleur.
pub(crate) struct Friction {
    /// Impulsion tangente reçue par le solide à chaque contact (kg m/s).
    pub(crate) impulses: Vec<DVec3>,
    /// Chaleur de chaque sommet (J).
    pub(crate) heat: Vec<f64>,
}

impl Solid {
    /// Résout le frottement des `contacts` à l'état `next` (après résolution sans frottement)
    /// et met ses vitesses à jour sous les impulsions. `None` si le
    /// maillage n'a pas de factorisation directe (l'appelant garde alors la correction par
    /// sommet). `noise` : vitesse sous laquelle un contact est au repos. `recoil(k, l, J)` :
    /// variation de la vitesse relative du contact `l` par le seul recul du corps rigide qui
    /// porte `k`, quand le solide y reçoit l'impulsion `J`.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn solve_friction(
        &self,
        next: &mut State,
        contacts: &[Frictional],
        fixed: &[(usize, [bool; 3])],
        normals: &[Option<(DVec3, f64)>],
        time_step: f64,
        scheme: Scheme,
        noise: f64,
        recoil: impl Fn(usize, usize, DVec3) -> DVec3,
    ) -> Result<Option<Friction>, DeformableError> {
        let n = next.positions.len();
        let mut result = Friction {
            impulses: vec![DVec3::ZERO; contacts.len()],
            heat: vec![0.0; n],
        };
        // Contacts qui peuvent porter du frottement ; rien à faire si tous sont au repos.
        let live: Vec<usize> = (0..contacts.len())
            .filter(|&k| contacts[k].limit > 0.0)
            .collect();
        if live.is_empty() || !live.iter().any(|&k| contacts[k].velocity.length() > noise) {
            return Ok(Some(result));
        }
        let Some(compliance) =
            self.compliance(&next.positions, fixed, time_step, scheme, normals)?
        else {
            return Ok(None);
        };
        let m = live.len();
        let tangents: Vec<[DVec3; 2]> = live
            .iter()
            .map(|&k| {
                let (a, b) = contacts[k].normal.normalize().any_orthonormal_pair();
                [a, b]
            })
            .collect();
        // Réponse en déplacement à une force unité le long de chaque tangente de chaque contact.
        let mut responses: Vec<[Vec<DVec3>; 2]> = Vec::with_capacity(m);
        for (index, &k) in live.iter().enumerate() {
            let one = |axis: usize| {
                let mut force = vec![DVec3::ZERO; n];
                for &(node, weight) in &contacts[k].nodes {
                    force[node] += tangents[index][axis] * weight;
                }
                compliance.respond(&force)
            };
            responses.push([one(0), one(1)]);
        }
        // `W[(l, e'), (k, e)]` : vitesse relative du contact `l` le long de sa tangente `e'` par
        // impulsion unité du contact `k` le long de sa tangente `e`.
        let scale = compliance.rate / compliance.reaction_time;
        let size = 2 * m;
        let mut w = vec![0.0; size * size];
        for l in 0..m {
            for k in 0..m {
                for e in 0..2 {
                    let answer = recoil(live[k], live[l], tangents[k][e]);
                    for e2 in 0..2 {
                        let value: f64 = contacts[live[l]]
                            .nodes
                            .iter()
                            .map(|&(node, weight)| {
                                weight * responses[k][e][node].dot(tangents[l][e2])
                            })
                            .sum();
                        w[(2 * l + e2) * size + 2 * k + e] =
                            scale * value + answer.dot(tangents[l][e2]);
                    }
                }
            }
        }
        let start: Vec<f64> = (0..m)
            .flat_map(|index| {
                let v = contacts[live[index]].velocity;
                [v.dot(tangents[index][0]), v.dot(tangents[index][1])]
            })
            .collect();
        // Gauss-Seidel projeté : chaque contact résout son propre bloc `2 × 2`, puis se
        // projette sur le disque `|J| ≤ μ J_n`.
        let mut impulse = vec![0.0; size];
        let largest = live
            .iter()
            .map(|&k| contacts[k].limit)
            .fold(0.0_f64, f64::max);
        for _ in 0..SWEEPS {
            let mut change = 0.0_f64;
            for k in 0..m {
                let mut r = [start[2 * k], start[2 * k + 1]];
                for c in 0..size {
                    if c / 2 != k {
                        r[0] += w[(2 * k) * size + c] * impulse[c];
                        r[1] += w[(2 * k + 1) * size + c] * impulse[c];
                    }
                }
                let (a, b) = (w[(2 * k) * size + 2 * k], w[(2 * k) * size + 2 * k + 1]);
                let (c, d) = (
                    w[(2 * k + 1) * size + 2 * k],
                    w[(2 * k + 1) * size + 2 * k + 1],
                );
                let det = a * d - b * c;
                let mut j = if det.abs() > 0.0 {
                    [-(d * r[0] - b * r[1]) / det, -(-c * r[0] + a * r[1]) / det]
                } else {
                    [0.0, 0.0]
                };
                let limit = contacts[live[k]].limit;
                let length = (j[0] * j[0] + j[1] * j[1]).sqrt();
                if length > limit {
                    j = [j[0] * limit / length, j[1] * limit / length];
                }
                change = change
                    .max((j[0] - impulse[2 * k]).abs())
                    .max((j[1] - impulse[2 * k + 1]).abs());
                impulse[2 * k] = j[0];
                impulse[2 * k + 1] = j[1];
            }
            if change <= 1e-12 * largest {
                break;
            }
        }
        // Réponse du solide à ces impulsions : déplacement équivalent `Σ y J / rt`.
        let mut displacement = vec![DVec3::ZERO; n];
        for (index, &k) in live.iter().enumerate() {
            let mut total = DVec3::ZERO;
            for e in 0..2 {
                let j = impulse[2 * index + e];
                total += tangents[index][e] * j;
                for (d, y) in displacement.iter_mut().zip(&responses[index][e]) {
                    *d += *y * (j / compliance.reaction_time);
                }
            }
            result.impulses[k] = total;
        }
        // Seules les vitesses changent, comme dans la correction par sommet : déplacer aussi les
        // positions de `Δx` les écarte de l'équilibre du pas (un pavé au repos sur une colonne
        // en portait 4 % de trop, `a_resting_box_weighs_the_same_with_both_schemes`).
        for (v, d) in next.velocities.iter_mut().zip(&displacement) {
            *v += *d * compliance.rate;
        }
        // Chaleur : travail des impulsions sur la vitesse relative, moyenne avant et après.
        for (index, &k) in live.iter().enumerate() {
            let mut after = [0.0; 2];
            for (e2, slot) in after.iter_mut().enumerate() {
                *slot = start[2 * index + e2]
                    + (0..size)
                        .map(|c| w[(2 * index + e2) * size + c] * impulse[c])
                        .sum::<f64>();
            }
            let work: f64 = (0..2)
                .map(|e| impulse[2 * index + e] * 0.5 * (start[2 * index + e] + after[e]))
                .sum();
            let heat = (-work).max(0.0);
            for &(node, weight) in &contacts[k].nodes {
                result.heat[node] += heat * weight;
            }
        }
        Ok(Some(result))
    }
}
