//! Le joueur comme corps physique : il pousse et percute ce qu'il rencontre, et
//! peut être repoussé. Il vole comme la caméra, avec une force limitée.

use std::sync::Arc;

use engine_core::quantities::{Mass, Position, Velocity};
use engine_core::{BodyId, Collider, DVec3, Particle, Shape, Simulation, SimulationError};

/// Masse d'un adulte, en kg.
const MASS: f64 = 75.0;
/// Force de poussée au plus, en N : un choix de jeu.
const FORCE: f64 = 600.0;
/// Vitesse visée au plus, en m/s.
const SPEED: f64 = 6.0;
/// Temps pour rejoindre la position demandée, en s.
const REACH_TIME: f64 = 0.1;
/// Capsule verticale : demi-longueur du segment et rayon, en m.
const HALF_LENGTH: f64 = 0.55;
pub const RADIUS: f64 = 0.25;
/// Hauteur des yeux au-dessus du centre.
const EYE: f64 = 0.65;
/// Hauteur des yeux au plus bas : les pieds touchent le sol.
pub const LOWEST_EYE: f64 = EYE + HALF_LENGTH + RADIUS;

/// Avance de la caméra sur le corps, en mètres, au-delà de laquelle marcher ne
/// l'éloigne plus.
const LEAD: f64 = 1.0;
/// La même quand le corps touche quelque chose.
const LEASH: f64 = 0.2;

/// La caméra veut aller de `from` à `to`. Si cela l'éloigne trop du corps, elle
/// l'attend : marcher ne la fait jamais revenir en arrière.
pub fn walk_limit(body: DVec3, touching: bool, from: DVec3, to: DVec3) -> DVec3 {
    let limit = if touching { LEASH } else { LEAD };
    body + (to - body).clamp_length_max((from - body).length().max(limit))
}

/// Après des pas : ce qui arrête ou pousse le corps arrête ou emporte la caméra.
/// Sans contact, elle reste où elle est et le corps la rejoint.
pub fn caught(body: DVec3, touching: bool, camera: DVec3) -> DVec3 {
    if touching {
        body + (camera - body).clamp_length_max(LEASH)
    } else {
        camera
    }
}

/// Capsule sans propriétés de masse : le joueur reste debout.
#[derive(Debug)]
struct Upright;

impl Shape for Upright {
    fn support(&self, direction: DVec3) -> Option<DVec3> {
        Some(DVec3::new(0.0, 0.0, HALF_LENGTH.copysign(direction.z)))
    }

    fn rounding(&self) -> f64 {
        RADIUS
    }
}

pub struct Player {
    body: BodyId,
}

impl Player {
    pub fn new(simulation: &mut Simulation, eye: DVec3) -> Result<Self, SimulationError> {
        let center = DVec3::new(eye.x, eye.y, eye.z.max(LOWEST_EYE) - EYE);
        let particle = Particle::new(Position(center), Velocity(DVec3::ZERO), Mass(MASS))?;
        let body = simulation.add_body(particle, Vec::new())?;
        // Ni rebond ni frottement : on ne s'accroche pas aux parois.
        simulation.set_collider(body, Collider::new(Arc::new(Upright), 0.0)?)?;
        // Debout contre un mur, il ne garde pas toute la construction éveillée.
        simulation.set_light_touch(body, Some(FORCE))?;
        Ok(Self { body })
    }

    pub fn remove(self, simulation: &mut Simulation) {
        simulation.remove_body(self.body);
    }

    pub fn eye(&self, simulation: &Simulation) -> Option<DVec3> {
        let body = simulation.body(self.body)?;
        Some(body.position().0 + DVec3::Z * EYE)
    }

    /// Avant un pas : l'impulsion qui mène vers `target` (position des yeux),
    /// poids compensé, dans la limite de la force.
    pub fn drive(
        &self,
        simulation: &mut Simulation,
        target: DVec3,
        gravity: DVec3,
        time_step: f64,
    ) -> Result<(), SimulationError> {
        let (Some(body), Some(eye)) = (simulation.body(self.body), self.eye(simulation)) else {
            return Ok(());
        };
        let target = DVec3::new(target.x, target.y, target.z.max(LOWEST_EYE));
        let wanted = ((target - eye) / REACH_TIME).clamp_length_max(SPEED);
        let push = ((wanted - body.velocity().0) * MASS).clamp_length_max(FORCE * time_step);
        simulation.apply_impulse(self.body, push - gravity * (MASS * time_step))
    }

    /// Vrai si le joueur a touché autre chose que le sol pendant le dernier
    /// pas. Le sol ne doit pas freiner la caméra.
    pub fn touching(&self, simulation: &Simulation, ground: BodyId) -> bool {
        simulation
            .contact_impulses()
            .iter()
            .any(|contact| contact.body == self.body && contact.other.0 != ground)
    }

    /// Corps et pièces que le joueur a touchés pendant le dernier pas.
    pub fn touched(&self, simulation: &Simulation) -> Vec<(BodyId, usize)> {
        (simulation.contact_impulses().iter())
            .filter_map(|contact| {
                if contact.body == self.body {
                    Some(contact.other)
                } else if contact.other.0 == self.body {
                    Some((contact.body, contact.part))
                } else {
                    None
                }
            })
            .collect()
    }

    /// Vrai si une boîte du monde coupe celle du joueur.
    pub fn overlaps(&self, simulation: &Simulation, low: DVec3, high: DVec3) -> bool {
        simulation.body(self.body).is_some_and(|body| {
            let half = DVec3::new(RADIUS, RADIUS, HALF_LENGTH + RADIUS);
            let center = body.position().0;
            low.cmplt(center + half).all() && (center - half).cmplt(high).all()
        })
    }

    /// Vrai si le point est à moins de `margin` du joueur.
    pub fn near(&self, simulation: &Simulation, point: DVec3, margin: f64) -> bool {
        simulation.body(self.body).is_some_and(|body| {
            let mut from = point - body.position().0;
            from.z -= from.z.clamp(-HALF_LENGTH, HALF_LENGTH);
            from.length() < RADIUS + margin
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scene::{Kind, Scene, TIME_STEP};

    /// Courir en diagonale demande plus que ce que le corps peut suivre.
    #[test]
    fn running_never_pulls_the_camera_back() {
        let mut scene = Scene::new(Kind::Wall).unwrap();
        let mut camera = DVec3::new(0.0, -4.5, LOWEST_EYE);
        scene.set_player(Some(camera)).unwrap();
        // Le dos au mur.
        let motion = DVec3::new(6.0, -6.0, 0.0) * TIME_STEP;
        let direction = motion.normalize();
        for step in 0..240 {
            let (body, touching) = scene.view().player().unwrap();
            let before = camera;
            camera = walk_limit(body, touching, camera, camera + motion);
            scene.steer(camera);
            scene.step().unwrap();
            let (body, touching) = scene.view().player().unwrap();
            camera = caught(body, touching, camera);
            let advance = (camera - before).dot(direction);
            assert!(advance >= -1e-9, "pas {step} : {advance}");
            assert!((camera - body).length() <= LEAD + 1e-9);
        }
        // La caméra a suivi le corps : 2 s à 6 m/s au plus, élan compris.
        let run = (camera - DVec3::new(0.0, -4.5, LOWEST_EYE)).length();
        assert!(run > 10.0, "{camera}");
    }

    #[test]
    fn a_contact_keeps_the_camera_close() {
        let body = DVec3::new(1.0, 2.0, 3.0);
        let ahead = body + DVec3::X * 0.8;
        assert!((caught(body, true, ahead) - body).length() <= LEASH + 1e-9);
        assert_eq!(caught(body, false, ahead), ahead);
        // Contre un obstacle, marcher vers lui n'éloigne pas du corps.
        let near = body + DVec3::X * LEASH;
        let stopped = walk_limit(body, true, near, near + DVec3::X);
        assert!((stopped - near).length() < 1e-9);
    }
}
