//! Poussée d'Archimède : corps entièrement immergé et sphère flottante.
//! Voir `.agents/knowledge/physics/mechanics/buoyancy.md`.

use std::f64::consts::PI;

use engine_core::quantities::{Acceleration, Energy, Force, Time};
use engine_core::{BodyState, DVec3, ForceModel, Medium, Shape, SimulationError};

use crate::{Density, shapes};

/// Volume en m³.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Volume(pub f64);

/// Poussée d'un fluide au repos et uniforme sur un corps entièrement immergé :
/// `F = -ρ V g`, où `V` est le volume de la forme du corps.
#[derive(Debug, Clone, Copy)]
pub struct Buoyancy {
    density: Density,
    gravity: Acceleration,
}

impl Buoyancy {
    /// `density` est celle du fluide et `gravity` le même champ que celui du
    /// modèle de gravité.
    pub fn new(density: Density, gravity: Acceleration) -> Result<Self, SimulationError> {
        if !(density.0.is_finite() && density.0 > 0.0) {
            return Err(SimulationError::InvalidParameter(
                "masse volumique du fluide",
                density.0,
            ));
        }
        if !gravity.0.is_finite() {
            return Err(SimulationError::NonFiniteInput("gravité"));
        }
        Ok(Self { density, gravity })
    }

    /// Masse du fluide déplacé, en kg.
    fn displaced_mass(&self, body: &BodyState<'_>) -> f64 {
        self.density.0 * shapes::volume(body)
    }
}

impl ForceModel for Buoyancy {
    fn force(&self, body: &BodyState<'_>, _time: Time) -> Force {
        Force(self.gravity.0 * -self.displaced_mass(body))
    }

    fn medium(&self) -> Option<Medium> {
        Some(Medium::FullyImmersed)
    }

    fn check_shape(&self, shape: Option<&dyn Shape>) -> Result<(), &'static str> {
        shapes::require_volume(shape)
    }

    /// `ρ V g · r`, nulle à l'origine du repère.
    fn potential_energy(&self, body: &BodyState<'_>) -> Option<Energy> {
        Some(Energy(
            self.displaced_mass(body) * self.gravity.0.dot(body.particle.position().0),
        ))
    }
}

/// Altitude `z` d'une surface libre plane et calme, en m.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SurfaceHeight(pub f64);

/// Poussée sur une sphère près d'une surface libre horizontale : le volume
/// immergé est celui d'une calotte, de nul à la sphère entière.
///
/// La position de la particule est le centre de la sphère.
#[derive(Debug, Clone, Copy)]
pub struct FloatingSphere {
    density: Density,
    surface: SurfaceHeight,
    /// Intensité du champ, dirigé vers `-z`.
    gravity: f64,
}

impl FloatingSphere {
    /// `density` est celle du liquide. `gravity` doit être dirigé vers `-z`.
    pub fn new(
        density: Density,
        surface: SurfaceHeight,
        gravity: Acceleration,
    ) -> Result<Self, SimulationError> {
        if !(density.0.is_finite() && density.0 > 0.0) {
            return Err(SimulationError::InvalidParameter(
                "masse volumique du fluide",
                density.0,
            ));
        }
        if !surface.0.is_finite() {
            return Err(SimulationError::NonFiniteInput("surface"));
        }
        let field = gravity.0;
        if !field.is_finite() {
            return Err(SimulationError::NonFiniteInput("gravité"));
        }
        if !(field.x == 0.0 && field.y == 0.0 && field.z < 0.0) {
            return Err(SimulationError::InvalidParameter(
                "gravité verticale vers le bas",
                field.z,
            ));
        }
        Ok(Self {
            density,
            surface,
            gravity: -field.z,
        })
    }

    /// Hauteur de la surface au-dessus du point le plus bas de la sphère.
    fn depth(&self, body: &BodyState<'_>, radius: f64) -> f64 {
        (self.surface.0 - (body.particle.position().0.z - radius)).max(0.0)
    }

    /// Volume immergé d'un corps sphérique : calotte `π h² (3R - h) / 3`.
    ///
    /// # Panics
    ///
    /// Si le corps n'a pas la forme d'une sphère.
    pub fn immersed_volume(&self, body: &BodyState<'_>) -> Volume {
        let radius = shapes::diameter(body) / 2.0;
        let h = self.depth(body, radius).min(2.0 * radius);
        Volume(PI * h * h * (3.0 * radius - h) / 3.0)
    }
}

impl ForceModel for FloatingSphere {
    fn force(&self, body: &BodyState<'_>, _time: Time) -> Force {
        let lift = self.density.0 * self.immersed_volume(body).0 * self.gravity;
        Force(DVec3::new(0.0, 0.0, lift))
    }

    fn medium(&self) -> Option<Medium> {
        Some(Medium::FreeSurface)
    }

    fn check_shape(&self, shape: Option<&dyn Shape>) -> Result<(), &'static str> {
        shapes::require_sphere(shape)
    }

    /// Intégrale de la poussée : `ρ g ∫ V(h) dh`, nulle hors du liquide.
    fn potential_energy(&self, body: &BodyState<'_>) -> Option<Energy> {
        let r = shapes::diameter(body) / 2.0;
        let h = self.depth(body, r);
        let integral = if h <= 2.0 * r {
            PI * h.powi(3) * (4.0 * r - h) / 12.0
        } else {
            4.0 / 3.0 * PI * r.powi(3) * (h - r)
        };
        Some(Energy(self.density.0 * self.gravity * integral))
    }
}
