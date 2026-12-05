//! Rotules : un point d'un corps reste confondu avec un point du monde ou d'un
//! autre corps. Voir `.agents/knowledge/physics/mechanics/joints.md`.

use glam::{DMat3, DQuat, DVec3};

use crate::rotation::world_inverse;

/// Écart (m) et vitesse relative (m/s) sous lesquels une rotule est satisfaite.
const TOLERANCE: f64 = 1e-13;
/// Passages au plus : une chaîne de rotules est résolue de proche en proche.
const PASSES: usize = 100;

/// Une rotule : un point attaché au corps `a`, confondu avec un point du monde
/// ou attaché au corps `b`.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Pin {
    pub(crate) a: usize,
    /// Point de `a`, dans son repère.
    pub(crate) local_a: DVec3,
    pub(crate) to: Target,
}

/// Ce à quoi la rotule attache le corps.
#[derive(Debug, Clone, Copy)]
pub(crate) enum Target {
    /// Un point fixe du monde.
    World(DVec3),
    /// Un point d'un autre corps, dans son repère.
    Body(usize, DVec3),
}

/// État d'un corps pour une rotule : tout est dans le repère du monde, sauf
/// l'inverse de l'inertie.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Rigid {
    pub(crate) position: DVec3,
    pub(crate) velocity: DVec3,
    pub(crate) orientation: DQuat,
    /// Orientation au début du pas.
    pub(crate) start_orientation: DQuat,
    /// Moment cinétique.
    pub(crate) momentum: DVec3,
    pub(crate) inverse_mass: f64,
    /// Inverse de l'inertie dans le repère du corps ; nulle si le corps ne tourne pas.
    pub(crate) inverse_inertia: DMat3,
}

impl Rigid {
    fn world_inverse(&self) -> DMat3 {
        world_inverse(self.orientation, self.inverse_inertia)
    }

    /// Inverse de l'inertie, dans le monde, à l'orientation du début du pas.
    fn start_inverse(&self) -> DMat3 {
        world_inverse(self.start_orientation, self.inverse_inertia)
    }

    fn angular_velocity(&self) -> DVec3 {
        self.world_inverse() * self.momentum
    }
}

/// Matrice du produit vectoriel : `skew(a) b = a × b`.
fn skew(a: DVec3) -> DMat3 {
    DMat3::from_cols(
        DVec3::new(0.0, a.z, -a.y),
        DVec3::new(-a.z, 0.0, a.x),
        DVec3::new(a.y, -a.x, 0.0),
    )
}

/// Vue d'une rotule dans l'état courant : bras de levier, et réponse du point
/// relatif à une impulsion unité.
struct Joint {
    arm_a: DVec3,
    arm_b: Option<(usize, DVec3)>,
    /// Écart `point de a - point cible`.
    error: DVec3,
    /// Variation de vitesse relative pour une impulsion `P` : `K P`.
    response: DMat3,
}

/// Rotule vue à la **fin** du pas (`start = false`) ou au **début** (`start =
/// true`) : orientations, bras de levier et réponse. L'écart est toujours celui
/// de l'état courant.
fn view(bodies: &[Rigid], pin: &Pin, start: bool) -> Joint {
    let a = &bodies[pin.a];
    let turn = |body: &Rigid| {
        if start {
            body.start_orientation
        } else {
            body.orientation
        }
    };
    let inverse = |body: &Rigid| {
        if start {
            body.start_inverse()
        } else {
            body.world_inverse()
        }
    };
    let arm_a = turn(a) * pin.local_a;
    let mut response = point_response(a, arm_a, inverse(a));
    let (target, arm_b) = match pin.to {
        Target::World(point) => (point, None),
        Target::Body(index, local) => {
            let b = &bodies[index];
            let arm = turn(b) * local;
            response += point_response(b, arm, inverse(b));
            (b.position + b.orientation * local, Some((index, arm)))
        }
    };
    Joint {
        arm_a,
        arm_b,
        error: a.position + a.orientation * pin.local_a - target,
        response,
    }
}

/// `1/m - [r]× I⁻¹ [r]×` : réponse d'un point à une impulsion.
fn point_response(body: &Rigid, arm: DVec3, inverse_inertia: DMat3) -> DMat3 {
    let lever = skew(arm);
    DMat3::IDENTITY * body.inverse_mass - lever * inverse_inertia * lever
}

/// Rend les points de chaque rotule confondus, puis leurs vitesses égales, sans
/// que la liaison ne travaille : méthode de SHAKE et RATTLE, d'ordre 2.
///
/// 1. **Positions** (SHAKE) : la correction suit la direction de la liaison au
///    **début** du pas, comme la force de liaison réelle ; on la répète jusqu'à
///    ce que l'écart soit nul.
/// 2. La moitié de cette force a aussi agi sur la vitesse : la vitesse reçoit
///    `déplacement de correction / h` (quantité de mouvement et moment
///    cinétique). Sans ce terme, le schéma n'est que d'ordre 1.
/// 3. **Vitesses** (RATTLE) : à la position corrigée, impulsion qui annule la
///    vitesse relative des deux points.
pub(crate) fn project(bodies: &mut [Rigid], pins: &[Pin], time_step: f64) {
    let before: Vec<(DVec3, DQuat)> = bodies.iter().map(|b| (b.position, b.orientation)).collect();
    for _ in 0..PASSES {
        let mut worst = 0.0_f64;
        for pin in pins {
            let joint = view(bodies, pin, false);
            worst = worst.max(joint.error.length());
            if joint.error.length() <= TOLERANCE {
                continue;
            }
            let start = view(bodies, pin, true);
            let push = -(start.response.inverse() * joint.error);
            move_body(&mut bodies[pin.a], start.arm_a, push);
            if let Some((index, arm)) = start.arm_b {
                move_body(&mut bodies[index], arm, -push);
            }
        }
        if worst <= TOLERANCE {
            break;
        }
    }

    for (body, &(position, orientation)) in bodies.iter_mut().zip(&before) {
        body.velocity += (body.position - position) / time_step;
        if body.inverse_inertia != DMat3::ZERO {
            let turn = (body.orientation * orientation.inverse()).to_scaled_axis();
            body.momentum += body.start_inverse().inverse() * (turn / time_step);
        }
    }

    for _ in 0..PASSES {
        let mut worst = 0.0_f64;
        for pin in pins {
            let joint = view(bodies, pin, false);
            let a = &bodies[pin.a];
            let mut slip = a.velocity + a.angular_velocity().cross(joint.arm_a);
            if let Some((index, arm)) = joint.arm_b {
                let b = &bodies[index];
                slip -= b.velocity + b.angular_velocity().cross(arm);
            }
            worst = worst.max(slip.length());
            if slip.length() <= TOLERANCE {
                continue;
            }
            let impulse = -(joint.response.inverse() * slip);
            push_body(&mut bodies[pin.a], joint.arm_a, impulse);
            if let Some((index, arm)) = joint.arm_b {
                push_body(&mut bodies[index], arm, -impulse);
            }
        }
        if worst <= TOLERANCE {
            break;
        }
    }
}

/// Déplace un corps comme le ferait une force de liaison au point à `arm` du
/// centre : translation et petite rotation, avec l'inertie du début du pas.
fn move_body(body: &mut Rigid, arm: DVec3, push: DVec3) {
    body.position += push * body.inverse_mass;
    let turn = body.start_inverse() * arm.cross(push);
    if turn != DVec3::ZERO {
        body.orientation = (DQuat::from_scaled_axis(turn) * body.orientation).normalize();
    }
}

/// Donne l'impulsion `impulse` au point à `arm` du centre.
fn push_body(body: &mut Rigid, arm: DVec3, impulse: DVec3) {
    body.velocity += impulse * body.inverse_mass;
    if body.inverse_inertia != DMat3::ZERO {
        body.momentum += arm.cross(impulse);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ball(position: DVec3, velocity: DVec3) -> Rigid {
        // Sphère de 2 kg et 0,1 m de rayon : I = 2/5 m r².
        let inertia = 0.4 * 2.0 * 0.01;
        Rigid {
            position,
            velocity,
            orientation: DQuat::IDENTITY,
            start_orientation: DQuat::IDENTITY,
            momentum: DVec3::ZERO,
            inverse_mass: 0.5,
            inverse_inertia: DMat3::IDENTITY * (1.0 / inertia),
        }
    }

    #[test]
    fn a_pin_to_the_world_removes_the_radial_motion_and_the_gap() {
        // Pivot en `(0, 0, 1)` ; la boule est à 1 m en dessous, déplacée de 1 cm.
        let mut bodies = [ball(DVec3::new(0.0, 0.0, 0.01), DVec3::new(0.3, 0.0, 0.5))];
        let pin = Pin {
            a: 0,
            local_a: DVec3::new(0.0, 0.0, 1.0),
            to: Target::World(DVec3::new(0.0, 0.0, 1.0)),
        };
        project(&mut bodies, &[pin], 1e-3);
        let body = bodies[0];
        let point = body.position + body.orientation * pin.local_a;
        assert!((point - DVec3::new(0.0, 0.0, 1.0)).length() <= 1e-12);
        let slip = body.velocity
            + body
                .angular_velocity()
                .cross(body.orientation * pin.local_a);
        assert!(slip.length() <= 1e-12, "{slip}");
    }

    #[test]
    fn a_pin_between_two_bodies_keeps_their_momenta() {
        let mut bodies = [
            ball(DVec3::new(0.0, 0.0, 0.0), DVec3::new(1.0, 0.0, 0.0)),
            ball(DVec3::new(0.5, 0.0, 0.0), DVec3::new(-0.5, 0.2, 0.0)),
        ];
        let pin = Pin {
            a: 0,
            local_a: DVec3::new(0.25, 0.0, 0.0),
            to: Target::Body(1, DVec3::new(-0.25, 0.0, 0.0)),
        };
        let linear = |b: &[Rigid]| b.iter().map(|r| r.velocity / r.inverse_mass).sum::<DVec3>();
        let angular = |b: &[Rigid]| {
            b.iter()
                .map(|r| r.momentum + r.position.cross(r.velocity / r.inverse_mass))
                .sum::<DVec3>()
        };
        let (p0, l0) = (linear(&bodies), angular(&bodies));
        project(&mut bodies, &[pin], 1e-3);
        assert!((linear(&bodies) - p0).length() <= 1e-12);
        // Le moment cinétique total est pris autour de l'origine ; la correction de
        // position le déplace d'un terme `r × p` du second ordre en l'écart (nul ici).
        assert!((angular(&bodies) - l0).length() <= 1e-12);
        let (a, b) = (&bodies[0], &bodies[1]);
        let gap = a.position + a.orientation * pin.local_a
            - (b.position + b.orientation * DVec3::new(-0.25, 0.0, 0.0));
        assert!(gap.length() <= 1e-12);
    }
}
