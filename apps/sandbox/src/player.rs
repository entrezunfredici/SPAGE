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
