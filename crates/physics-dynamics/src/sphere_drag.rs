//! Traînée d'une sphère lisse, du régime visqueux au régime inertiel.
//! Voir `.agents/knowledge/physics/mechanics/drag.md`.

use std::f64::consts::PI;

use engine_core::quantities::{Force, Time, Velocity};
use engine_core::{ForceModel, Particle, SimulationError};

/// Masse volumique en kg/m³.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Density(pub f64);

/// Viscosité dynamique en Pa·s.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DynamicViscosity(pub f64);

/// Diamètre en m.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Diameter(pub f64);

/// Fluide au repos et uniforme.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Fluid {
    /// Masse volumique.
    pub density: Density,
    /// Viscosité dynamique.
    pub viscosity: DynamicViscosity,
}

/// Plus grand nombre de Reynolds couvert par la corrélation.
pub const MAX_REYNOLDS: f64 = 2e5;

/// Traînée d'une sphère lisse selon la corrélation de Clift et Gauvin.
///
/// Le régime n'est pas choisi par un seuil : le coefficient suit le nombre de
/// Reynolds, de la loi de Stokes (proportionnelle à `v`) au régime quasi
/// quadratique.
#[derive(Debug, Clone, Copy)]
pub struct SphereDrag {
    fluid: Fluid,
    diameter: Diameter,
}

impl SphereDrag {
    /// Les trois paramètres doivent être finis et strictement positifs.
    pub fn new(fluid: Fluid, diameter: Diameter) -> Result<Self, SimulationError> {
        for (name, value) in [
            ("masse volumique du fluide", fluid.density.0),
            ("viscosité du fluide", fluid.viscosity.0),
            ("diamètre", diameter.0),
        ] {
            if !(value.is_finite() && value > 0.0) {
                return Err(SimulationError::InvalidParameter(name, value));
            }
        }
        Ok(Self { fluid, diameter })
    }

    /// `Re = ρ |v| d / μ`.
    pub fn reynolds_number(&self, velocity: Velocity) -> f64 {
        self.fluid.density.0 * velocity.0.length() * self.diameter.0 / self.fluid.viscosity.0
    }
}

impl ForceModel for SphereDrag {
    /// `F = -½ ρ C_D A |v| v`, avec
    /// `C_D = 24/Re (1 + 0.152 Re^0.677) + 0.417 / (1 + 5070 Re^-0.94)`.
    fn force(&self, particle: &Particle, _time: Time) -> Force {
        let velocity = particle.velocity();
        let speed = velocity.0.length();
        let reynolds = self.reynolds_number(velocity);
        let density = self.fluid.density.0;
        let diameter = self.diameter.0;
        // On calcule `C_D |v|`, qui reste fini quand la vitesse tend vers zéro.
        let viscous = 24.0 * self.fluid.viscosity.0 / (density * diameter)
            * (1.0 + 0.152 * reynolds.powf(0.677));
        let inertial = speed * 0.417 / (1.0 + 5070.0 * reynolds.powf(-0.94));
        let area = PI * diameter * diameter / 4.0;
        Force(velocity.0 * (-0.5 * density * area * (viscous + inertial)))
    }

    fn check_validity(&self, particle: &Particle) -> Result<(), &'static str> {
        if self.reynolds_number(particle.velocity()) <= MAX_REYNOLDS {
            Ok(())
        } else {
            Err("traînée d'une sphère : nombre de Reynolds supérieur à 2e5")
        }
    }
}
