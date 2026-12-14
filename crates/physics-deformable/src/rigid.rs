//! Corps rigide mobile en contact avec un solide déformable.
//!
//! Un corps rigide a six degrés de liberté (translation et rotation). Il est
//! couplé au solide par les impulsions de contact : le solide le pousse, il
//! pousse le solide (troisième loi de Newton, voir `step_with_bodies`).

use engine_core::{Capsule, Cuboid, Cylinder, Primitive, Shape, Sphere};
use glam::{DMat3, DQuat, DVec3};

use crate::DeformableError;
use crate::contact::Obstacle;

/// Forme simple placée dans le repère du corps.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Piece {
    /// Forme.
    pub shape: Primitive,
    /// Position du centre de la forme par rapport au centre de masse du corps (m),
    /// dans le repère du corps.
    pub offset: DVec3,
    /// Rotation de la forme dans le repère du corps.
    pub rotation: DQuat,
}

impl Piece {
    /// Forme centrée, sans rotation.
    pub fn new(shape: Primitive) -> Self {
        Self {
            shape,
            offset: DVec3::ZERO,
            rotation: DQuat::IDENTITY,
        }
    }

    fn valid(&self) -> bool {
        let shape = match self.shape {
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
        shape
            && self.offset.is_finite()
            && self.rotation.is_finite()
            && self.rotation.length_squared() > 0.0
    }
}

/// Corps rigide homogène : position, orientation, vitesses et charges extérieures.
///
/// Un corps est une ou plusieurs formes simples ([`Piece`]) rigidement liées ; son
/// tenseur d'inertie complet (autour du centre de masse, dans le repère du corps)
/// est celui du cœur pour une forme simple, ou fourni par l'appelant pour un
/// assemblage ([`Self::assembly`]).
///
/// L'orientation avance par `q ← exp(h ω) q`. Le moment cinétique `I ω` ne change que
/// par les moments reçus ; `ω` s'en déduit avec l'inertie de l'orientation de fin de
/// pas (terme gyroscopique pris en compte, au premier ordre en `h`).
#[derive(Debug, Clone, PartialEq)]
pub struct RigidBody {
    /// Formes du corps.
    pub pieces: Vec<Piece>,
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
    /// Tenseur d'inertie (kg m²) autour du centre de masse, dans le repère du corps.
    inertia: DMat3,
}

impl RigidBody {
    /// Corps d'une seule forme centrée, au repos, sans charge, à `center`.
    pub fn new(shape: Primitive, mass: f64, center: DVec3) -> Result<Self, DeformableError> {
        let piece = Piece::new(shape);
        if !piece.valid() {
            return Err(DeformableError::InvalidInput(
                "corps rigide : forme, masse > 0 et centre finis",
            ));
        }
        let properties = match shape {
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
        // Forme validée ci-dessus : les formes du cœur existent.
        let per_mass = properties.ok().flatten().map_or(DMat3::ZERO, |p| p.inertia);
        Self::assembly(vec![piece], per_mass, mass, center)
    }

    /// Corps de plusieurs formes liées. `inertia_per_mass` est le tenseur d'inertie
    /// **par unité de masse** autour du centre de masse, dans le repère du corps
    /// (`MassProperties::inertia` du cœur) : le même que celui de la simulation, pour
    /// que le solide et la simulation voient le même corps. Les décalages des formes
    /// sont relatifs au centre de masse.
    pub fn assembly(
        pieces: Vec<Piece>,
        inertia_per_mass: DMat3,
        mass: f64,
        center: DVec3,
    ) -> Result<Self, DeformableError> {
        let inertia = inertia_per_mass * mass;
        let spd = inertia.is_finite()
            && inertia.determinant() > 0.0
            && inertia.x_axis.x > 0.0
            && inertia.y_axis.y > 0.0
            && inertia.z_axis.z > 0.0;
        if !(!pieces.is_empty()
            && pieces.iter().all(Piece::valid)
            && spd
            && mass.is_finite()
            && mass > 0.0
            && center.is_finite())
        {
            return Err(DeformableError::InvalidInput(
                "corps rigide : forme, masse > 0 et centre finis",
            ));
        }
        Ok(Self {
            pieces,
            mass,
            center,
            orientation: DQuat::IDENTITY,
            velocity: DVec3::ZERO,
            angular_velocity: DVec3::ZERO,
            load: DVec3::ZERO,
            torque: DVec3::ZERO,
            inertia,
        })
    }

    /// Tenseur d'inertie dans le repère du monde, pour l'orientation `q`.
    fn inertia_at(&self, q: DQuat) -> DMat3 {
        let r = DMat3::from_quat(q);
        r * self.inertia * r.transpose()
    }

    /// Inverse du tenseur d'inertie dans le repère du monde, pour l'orientation `q`.
    pub fn inverse_inertia_at(&self, q: DQuat) -> DMat3 {
        let r = DMat3::from_quat(q);
        r * self.inertia.inverse() * r.transpose()
    }

    /// Moment cinétique de rotation `I ω` autour du centre de masse (kg m²/s), dans
    /// le repère du monde, à l'orientation courante.
    pub fn spin_momentum(&self) -> DVec3 {
        self.inertia_at(self.orientation) * self.angular_velocity
    }

    /// Surfaces du corps (une par forme) pour un centre et une orientation donnés.
    pub(crate) fn obstacles_at(&self, center: DVec3, orientation: DQuat) -> Vec<Obstacle> {
        self.pieces
            .iter()
            .map(|piece| {
                let center = center + orientation * piece.offset;
                let orientation = orientation * piece.rotation;
                match piece.shape {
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
            })
            .collect()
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
