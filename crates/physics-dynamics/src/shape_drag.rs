//! Traînée d'un corps de forme quelconque dans un gaz ou un liquide en mouvement.
//! Voir `.agents/knowledge/physics/mechanics/drag.md`.

use std::f64::consts::PI;

use engine_core::quantities::{Force, Time, Velocity};
use engine_core::{BodyState, DQuat, DVec3, ForceModel, Medium, Primitive, Shape, SimulationError};

use crate::sphere_drag::{MAX_REYNOLDS, sphere_coefficient_times_speed};
use crate::{Fluid, shapes};

/// Forme simple, son centre et sa rotation dans le repère du corps
/// ([`Shape::primitives`]).
pub type Piece = (Primitive, DVec3, DQuat);

/// Force de traînée (N) sur un corps qui se déplace à `velocity` (m/s) par rapport
/// au fluide : corrélation de Clift et Gauvin pour une boule, de Hölzer et
/// Sommerfeld pour les autres formes.
///
/// Au-delà de [`MAX_REYNOLDS`], le coefficient garde sa valeur à cette limite : la
/// chute de traînée des formes arrondies n'est pas décrite. Les pièces d'un
/// assemblage s'ajoutent, sans se cacher l'une l'autre : traînée surestimée.
pub fn drag_force(fluid: &Fluid, pieces: &[Piece], orientation: DQuat, velocity: DVec3) -> DVec3 {
    let speed = velocity.length();
    if speed == 0.0 {
        return DVec3::ZERO;
    }
    let along = orientation.inverse() * (velocity / speed);
    let size = Size::of(pieces, along);
    // `C_D |v|`, fini quand la vitesse tend vers zéro.
    let coefficient = if let [(Primitive::Sphere { .. }, ..)] = pieces {
        sphere_coefficient_times_speed(fluid, size.diameter, speed)
    } else {
        size.coefficient_times_speed(fluid, speed)
    };
    let area = PI * size.diameter * size.diameter / 4.0;
    velocity * (-0.5 * fluid.density.0 * area * coefficient)
}

/// Nombre de Reynolds, sur le diamètre de la boule de même volume.
pub fn reynolds_number(fluid: &Fluid, pieces: &[Piece], speed: f64) -> f64 {
    let diameter = Size::of(pieces, DVec3::Z).diameter;
    fluid.density.0 * speed * diameter / fluid.viscosity.0
}

/// Ce que la corrélation lit dans la forme.
struct Size {
    /// Diamètre de la boule de même volume, en m.
    diameter: f64,
    /// Surface de cette boule, divisée par celle du corps.
    sphericity: f64,
    /// Section de cette boule, divisée par celle du corps vu dans le sens du
    /// mouvement.
    crosswise: f64,
}

impl Size {
    fn of(pieces: &[Piece], along: DVec3) -> Self {
        let (mut volume, mut surface, mut section) = (0.0, 0.0, 0.0);
        for (piece, _, turn) in pieces {
            let [v, s, a] = measures(piece, turn.inverse() * along);
            volume += v;
            surface += s;
            section += a;
        }
        let diameter = (6.0 * volume / PI).cbrt();
        let sphere = PI * diameter * diameter;
        Self {
            diameter,
            sphericity: (sphere / surface).min(1.0),
            crosswise: sphere / 4.0 / section,
        }
    }

    /// Hölzer et Sommerfeld (2008), forme simple : la sphéricité transverse
    /// remplace la sphéricité longitudinale.
    fn coefficient_times_speed(&self, fluid: &Fluid, speed: f64) -> f64 {
        let viscous = fluid.viscosity.0 / (fluid.density.0 * self.diameter);
        let reynolds = (speed / viscous).min(MAX_REYNOLDS);
        // `|v| / Re`, au-delà de la limite aussi.
        let viscous = viscous.max(speed / MAX_REYNOLDS);
        let stokes = 8.0 / self.crosswise.sqrt() + 16.0 / self.sphericity.sqrt();
        let middle = 3.0 / (reynolds.sqrt() * self.sphericity.powf(0.75));
        let bluntness = (-self.sphericity.log10()).max(0.0).powf(0.2);
        let inertial = 0.42 * 10_f64.powf(0.4 * bluntness) / self.crosswise;
        stokes * viscous + speed * (middle + inertial)
    }
}

/// Volume (m³), surface (m²) et section (m²) vue dans la direction unitaire `along`.
fn measures(piece: &Primitive, along: DVec3) -> [f64; 3] {
    let across = (1.0 - along.z * along.z).max(0.0).sqrt();
    match *piece {
        Primitive::Sphere { radius: r } => {
            let disc = PI * r * r;
            [4.0 / 3.0 * disc * r, 4.0 * disc, disc]
        }
        Primitive::Capsule {
            half_length: l,
            radius: r,
        } => {
            let disc = PI * r * r;
            [
                disc * (4.0 / 3.0 * r + 2.0 * l),
                4.0 * PI * r * (r + l),
                disc + 4.0 * l * r * across,
            ]
        }
        Primitive::Cylinder {
            half_height: h,
            radius: r,
        } => {
            let disc = PI * r * r;
            [
                2.0 * h * disc,
                2.0 * disc + 4.0 * PI * r * h,
                disc * along.z.abs() + 4.0 * h * r * across,
            ]
        }
        Primitive::Box { half } => {
            let faces = 4.0 * DVec3::new(half.y * half.z, half.z * half.x, half.x * half.y);
            [
                8.0 * half.element_product(),
                2.0 * faces.element_sum(),
                faces.dot(along.abs()),
            ]
        }
    }
}

/// Traînée d'un corps entièrement plongé dans un fluide, gaz ou liquide, qui se
/// déplace d'un bloc : boules, capsules, cylindres, pavés et leurs assemblages.
#[derive(Debug, Clone, Copy)]
pub struct ShapeDrag {
    fluid: Fluid,
    wind: Velocity,
}

impl ShapeDrag {
    /// `wind` est la vitesse du fluide, nulle s'il est au repos.
    pub fn new(fluid: Fluid, wind: Velocity) -> Result<Self, SimulationError> {
        fluid.check()?;
        if !wind.0.is_finite() {
            return Err(SimulationError::NonFiniteInput("vitesse du fluide"));
        }
        Ok(Self { fluid, wind })
    }
}

impl ForceModel for ShapeDrag {
    fn force(&self, body: &BodyState<'_>, _time: Time) -> Force {
        let velocity = body.particle.velocity().0 - self.wind.0;
        let pieces = shapes::pieces(body);
        Force(drag_force(&self.fluid, &pieces, body.orientation, velocity))
    }

    fn medium(&self) -> Option<Medium> {
        Some(Medium::FullyImmersed)
    }

    fn check_shape(&self, shape: Option<&dyn Shape>) -> Result<(), &'static str> {
        shapes::require_pieces(shape)
    }

    fn check_validity(&self, body: &BodyState<'_>) -> Result<(), &'static str> {
        let speed = (body.particle.velocity().0 - self.wind.0).length();
        if reynolds_number(&self.fluid, &shapes::pieces(body), speed) <= MAX_REYNOLDS {
            Ok(())
        } else {
            Err("traînée : nombre de Reynolds supérieur à 2e5")
        }
    }
}
