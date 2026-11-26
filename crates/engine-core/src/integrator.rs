use crate::quantities::{Acceleration, Position, Time, Velocity};

/// Un pas d'Euler semi-implicite : la vitesse d'abord, puis la position.
///
/// `v₁ = v₀ + h a`, `r₁ = r₀ + h v₁`, avec `a` évaluée au début du pas.
/// Retourne `(r₁, v₁)` sans valider les entrées : [`crate::Simulation`] s'en
/// charge.
pub fn semi_implicit_euler(
    position: Position,
    velocity: Velocity,
    acceleration: Acceleration,
    time_step: Time,
) -> (Position, Velocity) {
    let next_velocity = velocity + acceleration * time_step;
    let next_position = position + next_velocity * time_step;
    (next_position, next_velocity)
}

#[cfg(test)]
mod tests {
    use glam::DVec3;

    use super::*;

    #[test]
    fn position_uses_the_updated_velocity() {
        // Valeurs exactement représentables : Euler explicite donnerait x = 1.
        let (position, velocity) = semi_implicit_euler(
            Position(DVec3::ZERO),
            Velocity(DVec3::new(2.0, 0.0, 0.0)),
            Acceleration(DVec3::new(4.0, 0.0, 0.0)),
            Time(0.5),
        );
        assert_eq!(velocity, Velocity(DVec3::new(4.0, 0.0, 0.0)));
        assert_eq!(position, Position(DVec3::new(2.0, 0.0, 0.0)));
    }
}
