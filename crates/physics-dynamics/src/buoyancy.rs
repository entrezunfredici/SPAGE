//! Poussée d'Archimède : corps entièrement immergé et sphère flottante.
//! Voir `.agents/knowledge/physics/mechanics/buoyancy.md`.

use std::f64::consts::PI;

use engine_core::quantities::{Acceleration, Energy, Force, Time};
use engine_core::{DVec3, ForceModel, Particle, SimulationError};

use crate::{Density, Diameter};

/// Volume en m³.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Volume(pub f64);

/// Poussée d'un fluide au repos et uniforme : `F = -ρ V g`.
#[derive(Debug, Clone, Copy)]
pub struct Buoyancy {
    density: Density,
    volume: Volume,
    gravity: Acceleration,
}

impl Buoyancy {
    /// `density` est celle du fluide, `volume` le volume immergé, et `gravity`
    /// le même champ que celui du modèle de gravité.
    pub fn new(
        density: Density,
        volume: Volume,
        gravity: Acceleration,
    ) -> Result<Self, SimulationError> {
        for (name, value) in [
            ("masse volumique du fluide", density.0),
            ("volume immergé", volume.0),
        ] {
            if !(value.is_finite() && value > 0.0) {
                return Err(SimulationError::InvalidParameter(name, value));
            }
        }
        if !gravity.0.is_finite() {
            return Err(SimulationError::NonFiniteInput("gravité"));
        }
        Ok(Self {
            density,
            volume,
            gravity,
        })
    }

    /// Masse du fluide déplacé, en kg.
    fn displaced_mass(&self) -> f64 {
        self.density.0 * self.volume.0
    }
}

impl ForceModel for Buoyancy {
    fn force(&self, _particle: &Particle, _time: Time) -> Force {
        Force(self.gravity.0 * -self.displaced_mass())
    }

    /// `ρ V g · r`, nulle à l'origine du repère.
    fn potential_energy(&self, particle: &Particle) -> Option<Energy> {
        Some(Energy(
            self.displaced_mass() * self.gravity.0.dot(particle.position().0),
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
    radius: f64,
    surface: SurfaceHeight,
    /// Intensité du champ, dirigé vers `-z`.
    gravity: f64,
}

impl FloatingSphere {
    /// `density` est celle du liquide. `gravity` doit être dirigé vers `-z`.
    pub fn new(
        density: Density,
        diameter: Diameter,
        surface: SurfaceHeight,
        gravity: Acceleration,
    ) -> Result<Self, SimulationError> {
        for (name, value) in [
            ("masse volumique du fluide", density.0),
            ("diamètre", diameter.0),
        ] {
            if !(value.is_finite() && value > 0.0) {
                return Err(SimulationError::InvalidParameter(name, value));
            }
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
            radius: diameter.0 / 2.0,
            surface,
            gravity: -field.z,
        })
    }

    /// Hauteur de la surface au-dessus du point le plus bas de la sphère.
    fn depth(&self, particle: &Particle) -> f64 {
        (self.surface.0 - (particle.position().0.z - self.radius)).max(0.0)
    }

    /// Volume immergé : calotte `π h² (3R - h) / 3`.
    pub fn immersed_volume(&self, particle: &Particle) -> Volume {
        let h = self.depth(particle).min(2.0 * self.radius);
        Volume(PI * h * h * (3.0 * self.radius - h) / 3.0)
    }
}

impl ForceModel for FloatingSphere {
    fn force(&self, particle: &Particle, _time: Time) -> Force {
        let lift = self.density.0 * self.immersed_volume(particle).0 * self.gravity;
        Force(DVec3::new(0.0, 0.0, lift))
    }

    /// Intégrale de la poussée : `ρ g ∫ V(h) dh`, nulle hors du liquide.
    fn potential_energy(&self, particle: &Particle) -> Option<Energy> {
        let (h, r) = (self.depth(particle), self.radius);
        let integral = if h <= 2.0 * r {
            PI * h.powi(3) * (4.0 * r - h) / 12.0
        } else {
            4.0 / 3.0 * PI * r.powi(3) * (h - r)
        };
        Some(Energy(self.density.0 * self.gravity * integral))
    }
}
