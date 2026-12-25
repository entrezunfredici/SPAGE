//! Passages de Gauss-Seidel sur des données compactes.
//!
//! Mêmes opérations que [`Constraint::relative`] et [`Constraint::apply`], mais ce
//! qui ne change pas pendant une résolution (bras de levier, inerties) est
//! multiplié une fois, et chaque passage ne lit que ce dont il a besoin. Le
//! frottement est suivi par ses deux composantes tangentes.

use glam::DVec3;

use super::{Constraint, Prepared, Solid};

/// Impulsion d'un contact : poussée normale, puis frottement selon les deux
/// directions tangentes.
pub(super) type Impulse = [f64; 3];

#[derive(Clone, Copy)]
struct Motion {
    velocity: DVec3,
    angular: DVec3,
}

/// Une direction d'un contact : bras de levier et changement de vitesse angulaire
/// de chaque corps pour une impulsion unité.
struct Axis {
    direction: DVec3,
    lever_a: DVec3,
    lever_b: DVec3,
    turn_a: DVec3,
    turn_b: DVec3,
}

impl Axis {
    fn new(solids: &[Solid], c: &Constraint, direction: DVec3) -> Self {
        let (lever_a, lever_b) = (c.arm_a.cross(direction), c.arm_b.cross(direction));
        Self {
            direction,
            lever_a,
            lever_b,
            turn_a: solids[c.a].inverse_inertia * lever_a,
            turn_b: solids[c.b].inverse_inertia * lever_b,
        }
    }

    /// Vitesse relative des deux corps selon cette direction.
    fn speed(&self, a: &Motion, b: &Motion) -> f64 {
        self.direction.dot(a.velocity - b.velocity) + self.lever_a.dot(a.angular)
            - self.lever_b.dot(b.angular)
    }
}

/// Un contact pour sa poussée normale : lu à chaque passage.
struct Normal {
    a: usize,
    b: usize,
    inverse_masses: (f64, f64),
    axis: Axis,
    target: f64,
    response: f64,
    inverse_response: f64,
    friction: f64,
}

/// Un contact pour son frottement : lu seulement s'il pousse.
struct Tangent {
    u: Axis,
    v: Axis,
    /// Inverse de la réponse 2 × 2 : `(uu, uv, vv)` ; `None` si elle est singulière.
    inverse: Option<(f64, f64, f64)>,
    /// Inverse de la plus grande réponse.
    slowest: f64,
    /// Plus grande réponse selon `u` ou `v`.
    strongest: f64,
}

/// Contacts et corps d'une résolution. Les vitesses et impulsions des `solids` et
/// `constraints` d'origine ne changent qu'à [`Self::finish`].
pub(super) struct Kernel {
    bodies: Vec<usize>,
    motions: Vec<Motion>,
    normals: Vec<Normal>,
    tangents: Vec<Tangent>,
    pub(super) impulses: Vec<Impulse>,
}

impl Kernel {
    pub(super) fn new(solids: &[Solid], constraints: &[Constraint], prepared: &[Prepared]) -> Self {
        // Seulement les corps des contacts : un choc entre deux corps ne parcourt
        // pas la scène.
        let mut bodies: Vec<usize> = constraints.iter().flat_map(|c| [c.a, c.b]).collect();
        bodies.sort_unstable();
        bodies.dedup();
        let local = |body: usize| bodies.partition_point(|&other| other < body);
        let normals = constraints
            .iter()
            .zip(prepared)
            .map(|(c, values)| Normal {
                a: local(c.a),
                b: local(c.b),
                inverse_masses: (solids[c.a].inverse_mass, solids[c.b].inverse_mass),
                axis: Axis::new(solids, c, c.normal),
                target: c.target,
                response: values.response,
                inverse_response: 1.0 / values.response,
                friction: c.friction,
            })
            .collect();
        let tangents = constraints
            .iter()
            .zip(prepared)
            .map(|(c, values)| Tangent {
                u: Axis::new(solids, c, values.u),
                v: Axis::new(solids, c, values.v),
                inverse: (values.determinant > 0.0).then(|| {
                    let inverse = 1.0 / values.determinant;
                    (
                        values.vv * inverse,
                        -values.uv * inverse,
                        values.uu * inverse,
                    )
                }),
                slowest: 1.0 / values.largest,
                strongest: values.uu.max(values.vv),
            })
            .collect();
        let impulses = constraints
            .iter()
            .zip(prepared)
            .map(|(c, values)| [c.push, c.drag.dot(values.u), c.drag.dot(values.v)])
            .collect();
        let motions = bodies
            .iter()
            .map(|&body| Motion {
                velocity: solids[body].velocity,
                angular: solids[body].angular,
            })
            .collect();
        Self {
            bodies,
            motions,
            normals,
            tangents,
            impulses,
        }
    }

    /// Rend les vitesses et les impulsions.
    pub(super) fn finish(self, solids: &mut [Solid], constraints: &mut [Constraint]) {
        for (&body, motion) in self.bodies.iter().zip(&self.motions) {
            solids[body].velocity = motion.velocity;
            solids[body].angular = motion.angular;
        }
        for ((c, tangent), [push, along_u, along_v]) in constraints
            .iter_mut()
            .zip(&self.tangents)
            .zip(self.impulses)
        {
            c.push = push;
            c.drag = tangent.u.direction * along_u + tangent.v.direction * along_v;
        }
    }

    pub(super) fn len(&self) -> usize {
        self.normals.len()
    }

    /// Ce qui manque à la vitesse normale visée ; négatif si elle est dépassée.
    pub(super) fn missing(&self, k: usize) -> f64 {
        let n = &self.normals[k];
        n.target - n.axis.speed(&self.motions[n.a], &self.motions[n.b])
    }

    /// Résout un contact, les autres étant fixés : poussée normale jamais
    /// négative, puis frottement de Coulomb. Retourne le changement de vitesse.
    #[inline]
    pub(super) fn solve(&mut self, k: usize) -> f64 {
        let n = &self.normals[k];
        let missing = n.target - n.axis.speed(&self.motions[n.a], &self.motions[n.b]);
        let [before, drag_u, drag_v] = self.impulses[k];
        let push = (before + missing * n.inverse_response).max(0.0);
        let applied = push - before;
        let mut change = 0.0;
        if applied != 0.0 {
            self.impulses[k][0] = push;
            change = (applied * n.response).abs();
            self.push(k, applied);
        }
        // Sans poussée ni frottement acquis, il n'y a rien à calculer.
        if self.normals[k].friction > 0.0 && (push > 0.0 || drag_u != 0.0 || drag_v != 0.0) {
            change = change.max(self.rub(k));
        }
        change
    }

    /// Frottement de Coulomb : adhérence si l'impulsion qui annule le glissement
    /// tient dans le cône, sinon glissement à `μ Pn`.
    fn rub(&mut self, k: usize) -> f64 {
        let (n, t) = (&self.normals[k], &self.tangents[k]);
        let Some((uu, uv, vv)) = t.inverse else {
            return 0.0;
        };
        let (a, b) = (&self.motions[n.a], &self.motions[n.b]);
        let (su, sv) = (t.u.speed(a, b), t.v.speed(a, b));
        let [push, drag_u, drag_v] = self.impulses[k];
        let limit = n.friction * push;
        let mut u = drag_u - uu * su - uv * sv;
        let mut v = drag_v - uv * su - vv * sv;
        if u * u + v * v > limit * limit {
            // Glissement : Coulomb impose une force **opposée au glissement**. La
            // réponse 2 × 2 dévierait sa direction ; on avance donc le long du
            // glissement, d'un pas borné par la plus grande réponse.
            (u, v) = within(drag_u - su * t.slowest, drag_v - sv * t.slowest, limit);
        }
        let (du, dv) = (u - drag_u, v - drag_v);
        let strongest = t.strongest;
        (self.impulses[k][1], self.impulses[k][2]) = (u, v);
        self.drag(k, du, dv);
        (du * du + dv * dv).sqrt() * strongest
    }

    /// Applique aux corps une poussée normale.
    #[inline]
    fn push(&mut self, k: usize, amount: f64) {
        let n = &self.normals[k];
        let a = &mut self.motions[n.a];
        a.velocity += n.axis.direction * (amount * n.inverse_masses.0);
        a.angular += n.axis.turn_a * amount;
        let b = &mut self.motions[n.b];
        b.velocity -= n.axis.direction * (amount * n.inverse_masses.1);
        b.angular -= n.axis.turn_b * amount;
    }

    /// Applique aux corps une impulsion tangente.
    #[inline]
    fn drag(&mut self, k: usize, u: f64, v: f64) {
        let (n, t) = (&self.normals[k], &self.tangents[k]);
        let impulse = t.u.direction * u + t.v.direction * v;
        let a = &mut self.motions[n.a];
        a.velocity += impulse * n.inverse_masses.0;
        a.angular += t.u.turn_a * u + t.v.turn_a * v;
        let b = &mut self.motions[n.b];
        b.velocity -= impulse * n.inverse_masses.1;
        b.angular -= t.u.turn_b * u + t.v.turn_b * v;
    }

    /// Ajoute une impulsion à un contact, ramenée dans ses bornes (poussée `≥ 0`,
    /// cône de Coulomb). Retourne ce qui a été réellement ajouté.
    pub(super) fn add(&mut self, k: usize, step: Impulse) -> Impulse {
        let [push, u, v] = self.impulses[k];
        let friction = self.normals[k].friction;
        let new_push = (push + step[0]).max(0.0);
        let (new_u, new_v) = within(u + step[1], v + step[2], friction * new_push);
        let added = [new_push - push, new_u - u, new_v - v];
        self.impulses[k] = [new_push, new_u, new_v];
        if added[0] != 0.0 {
            self.push(k, added[0]);
        }
        if added[1] != 0.0 || added[2] != 0.0 {
            self.drag(k, added[1], added[2]);
        }
        added
    }
}

/// Le vecteur `(u, v)`, raccourci à la longueur `limit` au plus.
fn within(u: f64, v: f64, limit: f64) -> (f64, f64) {
    let square = u * u + v * v;
    if square > limit * limit {
        let scale = limit / square.sqrt();
        (u * scale, v * scale)
    } else {
        (u, v)
    }
}
