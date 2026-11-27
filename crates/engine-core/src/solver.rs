//! Impulsions de contact avec rotation et frottement de Coulomb.
//! Voir `.agents/knowledge/physics/mechanics/contacts.md`.

use glam::{DMat3, DQuat, DVec3};

use crate::Collider;

/// Corps vu par la résolution. Un corps fixe a une masse inverse nulle.
pub(crate) struct Solid {
    pub(crate) id: usize,
    /// Position au début du pas.
    pub(crate) start: DVec3,
    /// Position à la fin du pas : proposée en entrée, corrigée en sortie.
    pub(crate) end: DVec3,
    /// Vitesse au début du pas.
    pub(crate) previous: DVec3,
    /// Vitesse à la fin du pas.
    pub(crate) velocity: DVec3,
    /// Orientation au début du pas, puis à la fin après résolution.
    pub(crate) orientation: DQuat,
    pub(crate) previous_angular: DVec3,
    pub(crate) angular: DVec3,
    pub(crate) inverse_mass: f64,
    /// Inverse de l'inertie dans le monde ; nulle si le corps ne tourne pas.
    pub(crate) inverse_inertia: DMat3,
    pub(crate) collider: Collider,
}

/// Contrainte en un point de contact.
pub(crate) struct Constraint {
    pub(crate) a: usize,
    pub(crate) b: usize,
    /// Rang de la pièce touchée dans chacun des deux corps.
    pub(crate) parts: (usize, usize),
    /// Point de contact dans le monde.
    pub(crate) point: DVec3,
    /// Bras de levier depuis chaque centre de masse.
    pub(crate) arm_a: DVec3,
    pub(crate) arm_b: DVec3,
    /// De `b` vers `a`.
    pub(crate) normal: DVec3,
    /// Vitesse normale à atteindre au moins.
    pub(crate) target: f64,
    pub(crate) friction: f64,
    /// Impulsion normale cumulée, jamais négative.
    pub(crate) push: f64,
    /// Impulsion de frottement cumulée, tangente.
    pub(crate) drag: DVec3,
    /// Part de l'impulsion de compression rendue ensuite ; nulle sans rebond.
    pub(crate) restitution: f64,
}

impl Constraint {
    pub(crate) fn new(
        solids: &[Solid],
        (a, b): (usize, usize),
        position: DVec3,
        centers: (DVec3, DVec3),
        normal: DVec3,
    ) -> Self {
        Self {
            a,
            b,
            parts: (0, 0),
            point: position,
            arm_a: position - centers.0,
            arm_b: position - centers.1,
            normal,
            target: 0.0,
            friction: (solids[a].collider.friction() * solids[b].collider.friction()).sqrt(),
            push: 0.0,
            drag: DVec3::ZERO,
            restitution: 0.0,
        }
    }

    /// Vitesse du point de `a` par rapport à celui de `b`.
    pub(crate) fn relative(&self, solids: &[Solid]) -> DVec3 {
        let (a, b) = (&solids[self.a], &solids[self.b]);
        a.velocity + a.angular.cross(self.arm_a) - b.velocity - b.angular.cross(self.arm_b)
    }

    /// Variation de vitesse relative selon `direction` pour une impulsion unité.
    pub(crate) fn response(&self, solids: &[Solid], direction: DVec3) -> f64 {
        let (a, b) = (&solids[self.a], &solids[self.b]);
        let turn = |arm: DVec3, inertia: DMat3| {
            let lever = arm.cross(direction);
            lever.dot(inertia * lever)
        };
        a.inverse_mass
            + b.inverse_mass
            + turn(self.arm_a, a.inverse_inertia)
            + turn(self.arm_b, b.inverse_inertia)
    }

    /// Frottement de Coulomb : adhérence si l'impulsion qui annule le
    /// glissement tient dans le cône, sinon glissement à `μ Pn`. Retourne le
    /// changement de vitesse.
    fn rub(&mut self, solids: &mut [Solid]) -> f64 {
        let (u, v) = self.normal.any_orthonormal_pair();
        // Réponse tangentielle : matrice 2 × 2 symétrique.
        let after = |direction: DVec3| {
            let (a, b) = (&solids[self.a], &solids[self.b]);
            direction * (a.inverse_mass + b.inverse_mass)
                + (a.inverse_inertia * self.arm_a.cross(direction)).cross(self.arm_a)
                + (b.inverse_inertia * self.arm_b.cross(direction)).cross(self.arm_b)
        };
        let (along_u, along_v) = (after(u), after(v));
        let (uu, uv, vv) = (along_u.dot(u), along_u.dot(v), along_v.dot(v));
        let determinant = uu * vv - uv * uv;
        if determinant <= 0.0 {
            return 0.0;
        }
        let slip = self.relative(solids);
        let (su, sv) = (slip.dot(u), slip.dot(v));
        let stop =
            u * ((uv * sv - vv * su) / determinant) + v * ((uv * su - uu * sv) / determinant);
        let limit = self.friction * self.push;
        let mut total = self.drag + stop;
        if total.length() > limit {
            // Glissement : Coulomb impose une force **opposée au glissement**.
            // La réponse 2 × 2 dévierait sa direction ; on avance donc le long
            // du glissement, d'un pas borné par la plus grande réponse.
            let largest = 0.5 * (uu + vv) + (0.25 * (uu - vv).powi(2) + uv * uv).sqrt();
            let tangent = slip - self.normal * slip.dot(self.normal);
            total = (self.drag - tangent / largest).clamp_length_max(limit);
        }
        let applied = total - self.drag;
        self.drag = total;
        self.apply(solids, applied);
        applied.length() * uu.max(vv)
    }

    pub(crate) fn apply(&self, solids: &mut [Solid], impulse: DVec3) {
        let a = &mut solids[self.a];
        a.velocity += impulse * a.inverse_mass;
        a.angular += a.inverse_inertia * self.arm_a.cross(impulse);
        let b = &mut solids[self.b];
        b.velocity -= impulse * b.inverse_mass;
        b.angular -= b.inverse_inertia * self.arm_b.cross(impulse);
    }
}

/// Itérations au plus, par défaut : précis, mais coûteux pour de hautes piles.
pub(crate) const ITERATIONS: usize = 4_000;

/// Gauss-Seidel projeté : impulsions successives et cumulées. La normale ne tire
/// jamais ; le frottement reste dans le cône `|Pt| ≤ μ Pn`.
///
/// S'arrête quand plus aucune vitesse ne change de plus de `tolerance` ;
/// retourne le dernier plus grand changement.
pub(crate) fn iterate(
    solids: &mut [Solid],
    constraints: &mut [Constraint],
    tolerance: f64,
    limit: usize,
) -> f64 {
    let mut change = 0.0;
    let count = constraints.len();
    for pass in 0..limit {
        change = 0.0_f64;
        for step in 0..count {
            // Un sens sur deux : l'information monte et descend dans une pile.
            let index = if pass % 2 == 0 {
                step
            } else {
                count - 1 - step
            };
            let c = &mut constraints[index];
            let relative = c.relative(solids);
            let response = c.response(solids, c.normal);
            let total = (c.push + (c.target - relative.dot(c.normal)) / response).max(0.0);
            let applied = total - c.push;
            c.push = total;
            change = change.max((applied * response).abs());
            c.apply(solids, c.normal * applied);

            if c.friction > 0.0 {
                change = change.max(c.rub(solids));
            }
        }
        if change <= tolerance {
            break;
        }
    }
    change
}

/// Rebond selon **Poisson** : après la compression résolue par [`iterate`], on
/// rend à chaque point une fraction de l'impulsion qu'il a reçue, puis on
/// empêche de nouveaux rapprochements. Pour un seul point c'est la loi
/// `v⁺ = -e v⁻` ; à plusieurs points, contrairement à viser `-e v⁻` en chacun,
/// cela ne crée pas d'énergie.
pub(crate) fn rebound(
    solids: &mut [Solid],
    constraints: &mut [Constraint],
    tolerance: f64,
    limit: usize,
) {
    if !constraints
        .iter()
        .any(|c| c.restitution > 0.0 && c.push > 0.0)
    {
        return;
    }
    for c in constraints.iter() {
        c.apply(solids, c.normal * (c.restitution * c.push));
    }
    // Nouvelle passe : les cumuls repartent de zéro, rien n'est repris.
    let kept: Vec<(f64, DVec3)> = constraints.iter().map(|c| (c.push, c.drag)).collect();
    for c in constraints.iter_mut() {
        c.push = 0.0;
        c.drag = DVec3::ZERO;
    }
    iterate(solids, constraints, tolerance, limit);
    for (c, (push, drag)) in constraints.iter_mut().zip(kept) {
        c.push += push * (1.0 + c.restitution);
        c.drag += drag;
    }
}
