//! Corps rigide mobile en contact avec un solide déformable.
//!
//! Un corps rigide a six degrés de liberté (translation et rotation). Il est
//! couplé au solide par les impulsions de contact : le solide le pousse, il
//! pousse le solide (troisième loi de Newton, voir `step_with_bodies`).

use glam::{DMat3, DQuat, DVec3};

use crate::DeformableError;
use crate::contact::Obstacle;

/// Forme d'un corps rigide.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum BodyShape {
    /// Boule pleine homogène.
    Sphere {
        /// Rayon (m, `> 0`).
        radius: f64,
    },
    /// Capsule pleine homogène d'axe `z` du repère du corps.
    Capsule {
        /// Demi-longueur du segment, hors calottes (m, `> 0`).
        half_length: f64,
        /// Rayon (m, `> 0`).
        radius: f64,
    },
    /// Cylindre plein homogène d'axe `z` du repère du corps.
    Cylinder {
        /// Demi-hauteur (m, `> 0`).
        half_height: f64,
        /// Rayon (m, `> 0`).
        radius: f64,
    },
    /// Boîte pleine homogène.
    Box {
        /// Demi-arêtes (m, `> 0`) dans le repère du corps.
        half: DVec3,
    },
}

/// Corps rigide homogène : position, orientation, vitesses et charges extérieures.
///
/// L'orientation avance par `q ← exp(h ω) q`. Le terme gyroscopique
/// `ω × I ω` est négligé : exact pour une boule, erreur d'ordre `h` pour une
/// boîte qui tourne librement autour d'un axe qui n'est pas principal.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RigidBody {
    /// Forme.
    pub shape: BodyShape,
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
    pub fn new(shape: BodyShape, mass: f64, center: DVec3) -> Result<Self, DeformableError> {
        let valid_shape = match shape {
            BodyShape::Sphere { radius } => radius.is_finite() && radius > 0.0,
            BodyShape::Capsule {
                half_length,
                radius,
            } => half_length.is_finite() && half_length > 0.0 && radius.is_finite() && radius > 0.0,
            BodyShape::Cylinder {
                half_height,
                radius,
            } => half_height.is_finite() && half_height > 0.0 && radius.is_finite() && radius > 0.0,
            BodyShape::Box { half } => half.is_finite() && half.min_element() > 0.0,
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

    /// Moments d'inertie principaux (kg m²), dans le repère du corps.
    fn principal_inertia(&self) -> DVec3 {
        match self.shape {
            BodyShape::Sphere { radius } => DVec3::splat(0.4 * self.mass * radius * radius),
            BodyShape::Capsule {
                half_length,
                radius: r,
            } => {
                // Cylindre et deux demi-boules, par parts de masse (théorème de Huygens).
                let length = 2.0 * half_length;
                let cylinder = r * r * length;
                let caps = 4.0 / 3.0 * r * r * r;
                let (c, s) = (cylinder / (cylinder + caps), caps / (cylinder + caps));
                let axial = c * r * r / 2.0 + s * 0.4 * r * r;
                let across = c * (r * r / 4.0 + length * length / 12.0)
                    + s * (0.4 * r * r + length * length / 4.0 + 3.0 / 8.0 * length * r);
                DVec3::new(across, across, axial) * self.mass
            }
            BodyShape::Cylinder {
                half_height,
                radius: r,
            } => {
                let h = 2.0 * half_height;
                let across = r * r / 4.0 + h * h / 12.0;
                DVec3::new(across, across, r * r / 2.0) * self.mass
            }
            BodyShape::Box { half } => {
                let sq = half * half;
                DVec3::new(sq.y + sq.z, sq.x + sq.z, sq.x + sq.y) * (self.mass / 3.0)
            }
        }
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
            BodyShape::Sphere { radius } => Obstacle::Sphere { center, radius },
            BodyShape::Capsule {
                half_length,
                radius,
            } => Obstacle::Capsule {
                center,
                half_length,
                radius,
                orientation,
            },
            BodyShape::Cylinder {
                half_height,
                radius,
            } => Obstacle::Cylinder {
                center,
                half_height,
                radius,
                orientation,
            },
            BodyShape::Box { half } => Obstacle::Box {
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
