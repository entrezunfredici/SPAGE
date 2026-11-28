//! Rotation d'un corps rigide.
//! Voir `.agents/knowledge/physics/mechanics/rotation.md`.

use glam::{DMat3, DQuat, DVec3};

/// Orientation et vitesse angulaire d'un corps, dans le repère du monde.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Rotation {
    /// Passage du repère du corps au repère du monde.
    pub orientation: DQuat,
    /// Vitesse angulaire en rad/s.
    pub angular_velocity: DVec3,
}

/// État de rotation conservé : orientation et **moment cinétique**, qui reste
/// exact quand aucun couple n'agit.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Spin {
    pub(crate) orientation: DQuat,
    pub(crate) momentum: DVec3,
    /// Inverse du tenseur d'inertie dans le repère du corps.
    pub(crate) inverse_inertia: DMat3,
}

/// `I⁻¹` dans le repère du monde : `R I⁻¹ Rᵀ`.
pub(crate) fn world_inverse(orientation: DQuat, inverse_inertia: DMat3) -> DMat3 {
    let rotation = DMat3::from_quat(orientation);
    rotation * inverse_inertia * rotation.transpose()
}

impl Spin {
    pub(crate) fn angular_velocity(&self) -> DVec3 {
        world_inverse(self.orientation, self.inverse_inertia) * self.momentum
    }

    pub(crate) fn public(&self) -> Rotation {
        Rotation {
            orientation: self.orientation,
            angular_velocity: self.angular_velocity(),
        }
    }

    /// Avance d'un pas dans un repère en rotation, `momentum` valant `I ω`
    /// pour la vitesse angulaire `ω` **relative au repère**.
    ///
    /// La rotation est calculée dans le repère inertiel aligné avec le repère
    /// au début du pas, puis ramenée dans les axes de la fin : `start` et `end`
    /// sont la vitesse angulaire du repère au début et à la fin du pas,
    /// `change` le passage d'axes.
    pub(crate) fn turn_in_frame(
        &mut self,
        time_step: f64,
        (start, end): (DVec3, DVec3),
        change: DQuat,
    ) {
        let inverse = self.inverse_inertia;
        let inertia = |orientation| world_inverse(orientation, inverse).inverse();
        // Moment cinétique absolu.
        self.momentum += inertia(self.orientation) * start;
        self.turn(time_step);
        self.orientation = (change * self.orientation).normalize();
        self.momentum = change * self.momentum - inertia(self.orientation) * end;
    }

    /// Avance l'orientation à moment cinétique constant.
    ///
    /// Corps d'inertie isotrope : la vitesse angulaire est constante, la
    /// rotation est exacte. Sinon, **point milieu implicite** : avec le moment
    /// cinétique du repère du corps `m`, on résout
    /// `m* - m₀ + h/2 (J m*) × m* = 0` puis on tourne de `Cayley(h J m*)`.
    /// L'énergie et le moment cinétique sont alors conservés à l'arrondi près,
    /// quel que soit le pas ; l'orientation est d'ordre 2.
    pub(crate) fn turn(&mut self, time_step: f64) {
        if self.momentum == DVec3::ZERO {
            return;
        }
        let inertia = self.inverse_inertia;
        let diagonal = inertia.x_axis.x;
        let spread = inertia - DMat3::from_diagonal(DVec3::splat(diagonal));
        if spread
            .to_cols_array()
            .iter()
            .all(|v| v.abs() <= 1e-12 * diagonal)
        {
            let turn = self.momentum * (diagonal * time_step);
            self.orientation = (DQuat::from_scaled_axis(turn) * self.orientation).normalize();
            return;
        }

        let start = self.orientation.inverse() * self.momentum;
        let half = 0.5 * time_step;
        let mut middle = start;
        // Newton.
        for _ in 0..50 {
            let rate = inertia * middle;
            let error = middle - start + rate.cross(middle) * half;
            if error.length() <= 1e-15 * start.length() {
                break;
            }
            let jacobian = DMat3::IDENTITY + (skew(rate) - skew(middle) * inertia) * half;
            middle -= jacobian.inverse() * error;
        }
        let turn = inertia * middle * half;
        let cayley = DQuat::from_xyzw(turn.x, turn.y, turn.z, 1.0).normalize();
        self.orientation = (self.orientation * cayley).normalize();
    }
}

/// Matrice du produit vectoriel : `skew(a) b = a × b`.
fn skew(a: DVec3) -> DMat3 {
    DMat3::from_cols(
        DVec3::new(0.0, a.z, -a.y),
        DVec3::new(-a.z, 0.0, a.x),
        DVec3::new(a.y, -a.x, 0.0),
    )
}
