//! Bilan d'énergie des contacts : un contact est passif.
//! Voir `.agents/knowledge/physics/mechanics/contacts.md`.
//!
//! Chaque mécanisme (impulsions, déplacement après un choc, correction des
//! recouvrements) a sa propre erreur, et certaines créent de l'énergie. Plutôt
//! que de les corriger une à une, on compare le résultat au vol libre : pour
//! chaque groupe de corps liés par un contact,
//!
//! `ΔE = Δ(énergie cinétique) - Σ F · (position - position libre) ≤ 0`
//!
//! L'excès éventuel est retiré des vitesses.

use glam::DVec3;

/// Un corps mobile avant et après la résolution des contacts.
pub(crate) struct Motion {
    pub(crate) mass: f64,
    /// Force subie pendant le pas, avant les contacts (N).
    pub(crate) force: DVec3,
    /// Position et vitesse du vol libre, exact sous la force du pas.
    pub(crate) free_position: DVec3,
    pub(crate) free_velocity: DVec3,
    /// Énergie de rotation du vol libre.
    pub(crate) free_rotation: f64,
    pub(crate) position: DVec3,
    pub(crate) velocity: DVec3,
    pub(crate) rotation: f64,
}

/// Racine de la classe d'un élément (union-find).
fn root(parents: &mut [usize], mut index: usize) -> usize {
    while parents[index] != index {
        parents[index] = parents[parents[index]];
        index = parents[index];
    }
    index
}

/// Facteur à appliquer à la vitesse angulaire de chaque corps ; les vitesses de
/// translation sont modifiées sur place.
///
/// `links` relie les corps qui ont interagi ; un indice au moins égal au nombre
/// de corps désigne un corps fixe.
pub(crate) fn dissipate(bodies: &mut [Motion], links: &[(usize, usize)]) -> Vec<f64> {
    let count = bodies.len();
    let mut parents: Vec<usize> = (0..count).collect();
    let mut anchored = vec![false; count];
    let mut touched = vec![false; count];
    for &(a, b) in links {
        for (body, other) in [(a, b), (b, a)] {
            if body < count {
                touched[body] = true;
                anchored[body] |= other >= count;
            }
        }
        if a < count && b < count {
            let (first, second) = (root(&mut parents, a), root(&mut parents, b));
            parents[first.max(second)] = first.min(second);
        }
    }

    let mut spin = vec![1.0; count];
    if links.is_empty() {
        return spin;
    }
    // Une seule passe : corps de chaque groupe, rangés sous sa racine.
    let mut groups: Vec<Vec<usize>> = vec![Vec::new(); count];
    for (i, _) in touched.iter().enumerate().filter(|(_, touched)| **touched) {
        groups[root(&mut parents, i)].push(i);
    }
    for members in groups.into_iter().filter(|members| !members.is_empty()) {
        let excess: f64 = members
            .iter()
            .map(|&i| {
                let body = &bodies[i];
                let kinetic = 0.5
                    * body.mass
                    * (body.velocity.length_squared() - body.free_velocity.length_squared());
                let work = body.force.dot(body.position - body.free_position);
                kinetic + (body.rotation - body.free_rotation) - work
            })
            .sum();
        if excess <= 0.0 {
            continue;
        }
        // Sans appui fixe, le mouvement d'ensemble du groupe est conservé.
        let drift = if members.iter().any(|&i| anchored[i]) {
            DVec3::ZERO
        } else {
            let total: f64 = members.iter().map(|&i| bodies[i].mass).sum();
            members
                .iter()
                .map(|&i| bodies[i].velocity * (bodies[i].mass / total))
                .sum()
        };
        let available: f64 = members
            .iter()
            .map(|&i| {
                let body = &bodies[i];
                0.5 * body.mass * (body.velocity - drift).length_squared() + body.rotation
            })
            .sum();
        if available <= 0.0 {
            continue;
        }
        let factor = (1.0 - excess.min(available) / available).sqrt();
        for &i in &members {
            bodies[i].velocity = drift + (bodies[i].velocity - drift) * factor;
            spin[i] = factor;
        }
    }
    spin
}

#[cfg(test)]
mod tests {
    use super::*;

    fn body(mass: f64, free: f64, velocity: f64) -> Motion {
        Motion {
            mass,
            force: DVec3::ZERO,
            free_position: DVec3::ZERO,
            free_velocity: DVec3::X * free,
            free_rotation: 0.0,
            position: DVec3::ZERO,
            velocity: DVec3::X * velocity,
            rotation: 0.0,
        }
    }

    #[test]
    fn excess_energy_is_removed_and_momentum_kept() {
        // Deux corps qui se sont « fabriqué » de l'énergie : ±2 au lieu de ±1.
        let mut bodies = [body(1.0, 3.0, 4.0), body(1.0, 1.0, 0.0)];
        // Vol libre : 5 J ; après contact : 8 J.
        dissipate(&mut bodies, &[(0, 1)]);
        let energy: f64 = bodies
            .iter()
            .map(|b| 0.5 * b.velocity.length_squared())
            .sum();
        assert!((energy - 5.0).abs() <= 1e-12, "{energy}");
        assert!((bodies[0].velocity.x + bodies[1].velocity.x - 4.0).abs() <= 1e-12);
    }

    #[test]
    fn passive_contacts_are_left_untouched() {
        let mut bodies = [body(1.0, 2.0, 1.0), body(1.0, 0.0, 5.0)];
        // Aucun lien pour le second : il n'est pas concerné.
        let spin = dissipate(&mut bodies, &[(0, 2)]);
        assert_eq!(spin, [1.0, 1.0]);
        assert_eq!(bodies[0].velocity, DVec3::X);
        assert_eq!(bodies[1].velocity, 5.0 * DVec3::X);
    }
}
