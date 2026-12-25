//! Bilan d'énergie des contacts : un contact est passif.
//! Voir `.agents/knowledge/physics/mechanics/contacts.md`.
//!
//! Chaque mécanisme (impulsions, déplacement après un choc, correction des
//! recouvrements) a sa propre erreur, et certaines créent de l'énergie. Plutôt
//! que de les corriger une à une, on compare le résultat au vol libre : pour
//! chaque groupe de corps liés par un contact,
//!
//! `ΔE = Δ(énergie cinétique) - Σ F · (position - position libre) - W_act ≤ 0`
//!
//! où `W_act` est le travail des actionneurs (moteurs de charnière) pendant le
//! pas : il est donné après le vol libre, mais n'est pas créé par le contact.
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
    /// Travail des actionneurs sur ce corps pendant le pas (J).
    pub(crate) actuator: f64,
}

/// Bilan d'énergie mécanique d'un pas, ou cumulé, par cause (J).
///
/// `total` est la variation de l'énergie mécanique des corps éveillés pendant le
/// pas (cinétique, masses ajoutées comprises, et potentielle des modèles qui en
/// définissent une). Chaque cause est mesurée par rapport au vol libre exact sous
/// les forces du pas, qui ne change pas cette énergie pour des forces constantes
/// dérivant d'un potentiel. `residual` est ce qui reste : erreur d'intégration et
/// de rotation, travail des forces sans énergie potentielle (traînée, poussée sans
/// potentiel), corps sans forme de contact.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct EnergyBalance {
    /// Variation de l'énergie mécanique.
    pub total: f64,
    /// Effet des contacts : appuis, chocs et frottement (négatif s'ils dissipent).
    pub contacts: f64,
    /// Travail des moteurs de charnière.
    pub actuators: f64,
    /// Butées, rotules et séparation des recouvrements.
    pub constraints: f64,
    /// Énergie retirée par le bilan des rebonds (énergie que les contacts auraient
    /// créée).
    pub correction: f64,
    /// Vitesses résiduelles annulées à l'endormissement.
    pub sleep: f64,
    /// Le reste (voir plus haut).
    pub residual: f64,
}

impl std::ops::AddAssign for EnergyBalance {
    fn add_assign(&mut self, other: Self) {
        self.total += other.total;
        self.contacts += other.contacts;
        self.actuators += other.actuators;
        self.constraints += other.constraints;
        self.correction += other.correction;
        self.sleep += other.sleep;
        self.residual += other.residual;
    }
}

/// Écart d'un corps au vol libre : `Δ(énergie cinétique) − F · (x − x_libre)`
/// pour la position, la vitesse et l'énergie de rotation données.
pub(crate) fn excess(body: &Motion, position: DVec3, velocity: DVec3, rotation: f64) -> f64 {
    let kinetic =
        0.5 * body.mass * (velocity.length_squared() - body.free_velocity.length_squared());
    kinetic + (rotation - body.free_rotation) - body.force.dot(position - body.free_position)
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
/// de corps désigne un corps fixe. Un excès de plus de `most` fois l'énergie du
/// groupe est laissé.
pub(crate) fn dissipate(bodies: &mut [Motion], links: &[(usize, usize)], most: f64) -> Vec<f64> {
    let count = bodies.len();
    let mut spin = vec![1.0; count];
    for (members, anchored) in groups(count, links, |_| false) {
        let excess: f64 = members
            .iter()
            .map(|&i| {
                let body = &bodies[i];
                let kinetic = 0.5
                    * body.mass
                    * (body.velocity.length_squared() - body.free_velocity.length_squared());
                let work = body.force.dot(body.position - body.free_position);
                kinetic + (body.rotation - body.free_rotation) - work - body.actuator
            })
            .sum();
        if excess <= 0.0 {
            continue;
        }
        // Sans appui fixe, le mouvement d'ensemble du groupe est conservé.
        let drift = if anchored {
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
        if available <= 0.0 || excess > most * available {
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

/// Groupes de corps reliés par `links`, dans l'ordre de leur plus petit rang, et si
/// l'un touche un corps fixe : de rang au moins `count`, ou tel que `fixed`. Un corps
/// fixe ne relie pas les groupes qui le touchent.
pub(crate) fn groups(
    count: usize,
    links: &[(usize, usize)],
    fixed: impl Fn(usize) -> bool,
) -> Vec<(Vec<usize>, bool)> {
    if links.is_empty() {
        return Vec::new();
    }
    let free = |body: usize| body < count && !fixed(body);
    let mut parents: Vec<usize> = (0..count).collect();
    let mut anchored = vec![false; count];
    let mut touched = vec![false; count];
    for &(a, b) in links {
        for (body, other) in [(a, b), (b, a)] {
            if free(body) {
                touched[body] = true;
                anchored[body] |= !free(other);
            }
        }
        if free(a) && free(b) {
            let (first, second) = (root(&mut parents, a), root(&mut parents, b));
            parents[first.max(second)] = first.min(second);
        }
    }
    // Une seule passe : corps de chaque groupe, rangés sous sa racine.
    let mut groups: Vec<Vec<usize>> = vec![Vec::new(); count];
    for (i, _) in touched.iter().enumerate().filter(|(_, touched)| **touched) {
        groups[root(&mut parents, i)].push(i);
    }
    groups
        .into_iter()
        .filter(|members| !members.is_empty())
        .map(|members| {
            let held = members.iter().any(|&i| anchored[i]);
            (members, held)
        })
        .collect()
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
            actuator: 0.0,
        }
    }

    #[test]
    fn excess_energy_is_removed_and_momentum_kept() {
        // Deux corps qui se sont « fabriqué » de l'énergie : ±2 au lieu de ±1.
        let mut bodies = [body(1.0, 3.0, 4.0), body(1.0, 1.0, 0.0)];
        // Vol libre : 5 J ; après contact : 8 J.
        dissipate(&mut bodies, &[(0, 1)], f64::INFINITY);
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
        let spin = dissipate(&mut bodies, &[(0, 2)], f64::INFINITY);
        assert_eq!(spin, [1.0, 1.0]);
        assert_eq!(bodies[0].velocity, DVec3::X);
        assert_eq!(bodies[1].velocity, 5.0 * DVec3::X);
    }
}
