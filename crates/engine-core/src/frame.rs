//! Référentiel accéléré ou en rotation.
//! Voir `.agents/knowledge/physics/mechanics/reference-frames.md`.

use glam::{DQuat, DVec3};

use crate::SimulationError;
use crate::quantities::{Acceleration, Position, Time, Velocity};

/// Mouvement, par rapport à un référentiel inertiel, du repère dans lequel la
/// simulation exprime positions, vitesses et orientations.
///
/// Les trois vecteurs sont donnés **dans les axes de ce repère**. Les corps
/// fixes (sol, murs) et les données des modèles de force sont immobiles dans ce
/// repère. Par défaut, le repère est inertiel.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct ReferenceFrame {
    /// Accélération de l'origine (m/s²), constante dans les axes du repère.
    origin: DVec3,
    /// Vitesse angulaire à `t = 0` (rad/s).
    spin: DVec3,
    /// Accélération angulaire (rad/s²), constante.
    spin_up: DVec3,
}

impl ReferenceFrame {
    /// Repère dont l'origine a l'accélération `origin_acceleration` et qui
    /// tourne à `Ω(t) = angular_velocity + angular_acceleration × t`.
    pub fn new(
        origin_acceleration: Acceleration,
        angular_velocity: DVec3,
        angular_acceleration: DVec3,
    ) -> Result<Self, SimulationError> {
        if !origin_acceleration.0.is_finite() {
            return Err(SimulationError::NonFiniteInput(
                "accélération du référentiel",
            ));
        }
        if !(angular_velocity.is_finite() && angular_acceleration.is_finite()) {
            return Err(SimulationError::NonFiniteInput("rotation du référentiel"));
        }
        Ok(Self {
            origin: origin_acceleration.0,
            spin: angular_velocity,
            spin_up: angular_acceleration,
        })
    }

    /// Vrai si aucune force fictive n'apparaît.
    pub fn is_inertial(&self) -> bool {
        *self == Self::default()
    }

    /// Vitesse angulaire du repère à cet instant, en rad/s.
    pub fn angular_velocity(&self, time: Time) -> DVec3 {
        self.spin + self.spin_up * time.0
    }

    /// Accélération fictive d'un point, à ajouter à `ΣF / m` :
    /// `-A - dΩ/dt × r - 2 Ω × v - Ω × (Ω × r)`.
    pub fn fictitious_acceleration(
        &self,
        position: Position,
        velocity: Velocity,
        time: Time,
    ) -> Acceleration {
        let omega = self.angular_velocity(time);
        let (r, v) = (position.0, velocity.0);
        Acceleration(
            -self.origin
                - self.spin_up.cross(r)
                - 2.0 * omega.cross(v)
                - omega.cross(omega.cross(r)),
        )
    }

    /// Passage des composantes dans les axes du début du pas vers les axes de la
    /// fin du pas. Exact si l'axe de rotation est fixe, d'ordre 2 sinon.
    pub(crate) fn axes_change(&self, time: Time, step: f64) -> DQuat {
        let middle = self.angular_velocity(Time(time.0 + 0.5 * step));
        DQuat::from_scaled_axis(-middle * step)
    }
}
