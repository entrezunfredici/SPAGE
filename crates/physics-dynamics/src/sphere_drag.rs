//! Traînée d'une sphère lisse, du régime visqueux au régime inertiel.
//! Voir `.agents/knowledge/physics/mechanics/drag.md`.

use std::f64::consts::PI;

use engine_core::quantities::{Force, Time, Velocity};
use engine_core::{BodyState, ForceModel, Medium, Shape, SimulationError};

use crate::shapes;

/// Masse volumique en kg/m³.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Density(pub f64);

/// Viscosité dynamique en Pa·s.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DynamicViscosity(pub f64);

/// Fluide au repos et uniforme.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Fluid {
    /// Masse volumique.
    pub density: Density,
    /// Viscosité dynamique.
    pub viscosity: DynamicViscosity,
}

impl Fluid {
    /// Refuse une propriété nulle, négative ou non finie.
    pub fn check(&self) -> Result<(), SimulationError> {
        for (name, value) in [
            ("masse volumique du fluide", self.density.0),
            ("viscosité du fluide", self.viscosity.0),
        ] {
            if !(value.is_finite() && value > 0.0) {
                return Err(SimulationError::InvalidParameter(name, value));
            }
        }
        Ok(())
    }
}

/// `C_D |v|` d'une sphère lisse, en m/s :
/// `C_D = 24/Re (1 + 0.152 Re^0.677) + 0.417 / (1 + 5070 Re^-0.94)`.
/// Le produit reste fini quand la vitesse tend vers zéro. Au-delà de
/// [`MAX_REYNOLDS`], `C_D` garde sa valeur à cette limite.
pub(crate) fn sphere_coefficient_times_speed(fluid: &Fluid, diameter: f64, speed: f64) -> f64 {
    let slowness = fluid.viscosity.0 / (fluid.density.0 * diameter);
    let reynolds = (speed / slowness).min(MAX_REYNOLDS);
    // `|v| / Re`, au-delà de la limite aussi.
    let slowness = slowness.max(speed / MAX_REYNOLDS);
    let viscous = 24.0 * slowness * (1.0 + 0.152 * reynolds.powf(0.677));
    let inertial = speed * 0.417 / (1.0 + 5070.0 * reynolds.powf(-0.94));
    viscous + inertial
}

/// Plus grand nombre de Reynolds couvert par la corrélation.
pub const MAX_REYNOLDS: f64 = 2e5;

/// Traînée d'une sphère lisse selon la corrélation de Clift et Gauvin.
///
/// Le régime n'est pas choisi par un seuil : le coefficient suit le nombre de
/// Reynolds, de la loi de Stokes (proportionnelle à `v`) au régime quasi
/// quadratique. Le diamètre est lu dans la forme du corps.
#[derive(Debug, Clone, Copy)]
pub struct SphereDrag {
    fluid: Fluid,
}

impl SphereDrag {
    /// Les deux propriétés du fluide doivent être finies et strictement positives.
    pub fn new(fluid: Fluid) -> Result<Self, SimulationError> {
        fluid.check()?;
        Ok(Self { fluid })
    }

    /// `Re = ρ |v| d / μ`, pour un diamètre en m.
    pub fn reynolds_number(&self, velocity: Velocity, diameter: f64) -> f64 {
        self.fluid.density.0 * velocity.0.length() * diameter / self.fluid.viscosity.0
    }
}

impl ForceModel for SphereDrag {
    /// `F = -½ ρ C_D A |v| v`.
    fn force(&self, body: &BodyState<'_>, _time: Time) -> Force {
        let velocity = body.particle.velocity();
        let diameter = shapes::diameter(body);
        let coefficient =
            sphere_coefficient_times_speed(&self.fluid, diameter, velocity.0.length());
        let area = PI * diameter * diameter / 4.0;
        Force(velocity.0 * (-0.5 * self.fluid.density.0 * area * coefficient))
    }

    fn medium(&self) -> Option<Medium> {
        Some(Medium::FullyImmersed)
    }

    fn check_shape(&self, shape: Option<&dyn Shape>) -> Result<(), &'static str> {
        shapes::require_sphere(shape)
    }

    fn check_validity(&self, body: &BodyState<'_>) -> Result<(), &'static str> {
        let reynolds = self.reynolds_number(body.particle.velocity(), shapes::diameter(body));
        if reynolds <= MAX_REYNOLDS {
            Ok(())
        } else {
            Err("traînée d'une sphère : nombre de Reynolds supérieur à 2e5")
        }
    }
}
