//! Corps rigide mobile en contact avec un solide déformable.
//!
//! Un corps rigide a six degrés de liberté (translation et rotation). Il est
//! couplé au solide par les impulsions de contact : le solide le pousse, il
//! pousse le solide (troisième loi de Newton, voir `step_with_bodies`).

use engine_core::{Capsule, Cuboid, Cylinder, Primitive, Shape, Sphere};
use glam::{DMat3, DQuat, DVec3};

use crate::DeformableError;
use crate::contact::Obstacle;

/// Corps rigide homogène : position, orientation, vitesses et charges extérieures.
///
/// L'orientation avance par `q ← exp(h ω) q`. Le terme gyroscopique
/// `ω × I ω` est négligé : exact pour une boule, erreur d'ordre `h` pour une
/// boîte qui tourne librement autour d'un axe qui n'est pas principal.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RigidBody {
    /// Forme.
    pub shape: Primitive,
    /// Masse (kg, `> 0`).
    pub mass: f64,
    /// Centre de masse (m).
    pub center: DVec3,
    /// Orientation.
    pub orientation: DQuat,
    /// Vitesse du centre de masse (m/s).
    pub velocity: DVec3,
    /// Vitesse angulaire, dans le repère du monde (rad/s).
    pub angular_velocity: DVec3,
    /// Force extérieure constante, par exemple le poids (N).
    pub load: DVec3,
    /// Moment extérieur constant autour du centre de masse (N m).
    pub torque: DVec3,
}

impl RigidBody {
    /// Corps au repos, sans charge, à `center`.
    pub fn new(shape: Primitive, mass: f64, center: DVec3) -> Result<Self, DeformableError> {
        let valid_shape = match shape {
            Primitive::Sphere { radius } => radius.is_finite() && radius > 0.0,
            Primitive::Capsule {
                half_length,
                radius,
            } => half_length.is_finite() && half_length > 0.0 && radius.is_finite() && radius > 0.0,
            Primitive::Cylinder {
                half_height,
                radius,
            } => half_height.is_finite() && half_height > 0.0 && radius.is_finite() && radius > 0.0,
            Primitive::Box { half } => half.is_finite() && half.min_element() > 0.0,
        };
        if !(valid_shape && mass.is_finite() && mass > 0.0 && center.is_finite()) {
            return Err(DeformableError::InvalidInput(
                "corps rigide : forme, masse > 0 et centre finis",
            ));
        }
        Ok(Self {
            shape,
            mass,
            center,
            orientation: DQuat::IDENTITY,
            velocity: DVec3::ZERO,
            angular_velocity: DVec3::ZERO,
            load: DVec3::ZERO,
            torque: DVec3::ZERO,
        })
    }

    /// Moments d'inertie principaux (kg m²), dans le repère du corps : ceux des
    /// formes du cœur (`engine_core`, inertie par unité de masse) fois la masse.
    /// Les quatre formes sont des corps de révolution ou des boîtes : le tenseur
    /// est diagonal.
    fn principal_inertia(&self) -> DVec3 {
        let properties = match self.shape {
            Primitive::Sphere { radius } => Sphere::new(radius).map(|s| s.mass_properties()),
            Primitive::Capsule {
                half_length,
                radius,
            } => Capsule::new(half_length, radius).map(|s| s.mass_properties()),
            Primitive::Cylinder {
                half_height,
                radius,
            } => Cylinder::new(half_height, radius).map(|s| s.mass_properties()),
            Primitive::Box { half } => Cuboid::new(half).map(|s| s.mass_properties()),
        };
        // Forme validée à la construction : les formes du cœur existent.
        let inertia = properties.ok().flatten().map_or(DMat3::ZERO, |p| p.inertia);
        DVec3::new(inertia.x_axis.x, inertia.y_axis.y, inertia.z_axis.z) * self.mass
    }

    /// Tenseur d'inertie dans le repère du monde, pour l'orientation `q`.
    fn inertia_at(&self, q: DQuat) -> DMat3 {
        let r = DMat3::from_quat(q);
        r * DMat3::from_diagonal(self.principal_inertia()) * r.transpose()
    }

    /// Inverse du tenseur d'inertie dans le repère du monde.
    pub(crate) fn inverse_inertia(&self) -> DMat3 {
        let r = DMat3::from_quat(self.orientation);
        r * DMat3::from_diagonal(1.0 / self.principal_inertia()) * r.transpose()
    }

    /// Surface du corps pour un centre et une orientation donnés.
    pub(crate) fn obstacle_at(&self, center: DVec3, orientation: DQuat) -> Obstacle {
        match self.shape {
            Primitive::Sphere { radius } => Obstacle::Sphere { center, radius },
            Primitive::Capsule {
                half_length,
                radius,
            } => Obstacle::Capsule {
                center,
                half_length,
                radius,
                orientation,
            },
            Primitive::Cylinder {
                half_height,
                radius,
            } => Obstacle::Cylinder {
                center,
                half_height,
                radius,
                orientation,
            },
            Primitive::Box { half } => Obstacle::Box {
                center,
                half,
                orientation,
            },
        }
    }

    /// Quantité de mouvement `m v` (kg m/s).
    pub fn momentum(&self) -> DVec3 {
        self.mass * self.velocity
    }

    /// Moment cinétique autour de l'origine : `c × m v + I ω` (kg m²/s).
    pub fn angular_momentum(&self) -> DVec3 {
        self.center.cross(self.momentum())
            + self.inertia_at(self.orientation) * self.angular_velocity
    }

    /// Énergie cinétique `½ m v² + ½ ω · I ω` (J).
    pub fn kinetic_energy(&self) -> f64 {
        0.5 * self.mass * self.velocity.length_squared()
            + 0.5
                * self
                    .angular_velocity
                    .dot(self.inertia_at(self.orientation) * self.angular_velocity)
    }
}
