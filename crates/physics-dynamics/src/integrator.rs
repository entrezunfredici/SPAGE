use glam::DVec3;

/// Un pas d'Euler semi-implicite : la vitesse d'abord, puis la position.
///
/// `v₁ = v₀ + h a`, `r₁ = r₀ + h v₁`, avec `h` en s et `a` en m/s² évaluée au
/// début du pas. Retourne `(r₁, v₁)` sans valider les entrées : [`crate::Simulation`]
/// s'en charge.
pub fn semi_implicit_euler(
    position: DVec3,
    velocity: DVec3,
    acceleration: DVec3,
    time_step: f64,
) -> (DVec3, DVec3) {
    let next_velocity = velocity + acceleration * time_step;
    let next_position = position + next_velocity * time_step;
    (next_position, next_velocity)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn position_uses_the_updated_velocity() {
        // Valeurs exactement représentables : Euler explicite donnerait x = 1.
        let (position, velocity) = semi_implicit_euler(
            DVec3::ZERO,
            DVec3::new(2.0, 0.0, 0.0),
            DVec3::new(4.0, 0.0, 0.0),
            0.5,
        );
        assert_eq!(velocity, DVec3::new(4.0, 0.0, 0.0));
        assert_eq!(position, DVec3::new(2.0, 0.0, 0.0));
    }
}
