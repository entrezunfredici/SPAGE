//! Intégrateurs à pas fixe.
//! Voir `.agents/knowledge/physics/numerical-methods/time-integration.md`.

use crate::quantities::{Acceleration, Position, Time, Velocity};

/// Méthode d'avance d'un pas.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Integrator {
    /// `r₁ = r₀ + h v₀`, `v₁ = v₀ + h a₀`. Fait croître l'énergie des
    /// oscillateurs ; sert de point de comparaison.
    ExplicitEuler,
    /// Euler symplectique : `v₁ = v₀ + h a₀`, `r₁ = r₀ + h v₁`. Une seule
    /// évaluation des forces.
    SemiImplicitEuler,
    /// Verlet vitesse, ordre deux. Pour une force dépendant de la vitesse, la
    /// seconde évaluation utilise la vitesse prédite `v₀ + h a₀`.
    #[default]
    VelocityVerlet,
}

impl Integrator {
    /// Nombre d'évaluations de l'accélération par pas.
    pub fn evaluations_per_step(self) -> u32 {
        match self {
            Self::ExplicitEuler | Self::SemiImplicitEuler => 1,
            Self::VelocityVerlet => 2,
        }
    }

    /// Avance de `time_step` depuis l'état donné à l'instant `time`.
    ///
    /// `acceleration` évalue `a(r, v, t)` ; la première évaluation porte sur
    /// l'état de départ. Les entrées et les résultats ne sont pas validés :
    /// [`crate::Simulation`] s'en charge.
    pub fn step<E>(
        self,
        position: Position,
        velocity: Velocity,
        time: Time,
        time_step: Time,
        mut acceleration: impl FnMut(Position, Velocity, Time) -> Result<Acceleration, E>,
    ) -> Result<(Position, Velocity), E> {
        let h = time_step;
        let start = acceleration(position, velocity, time)?;
        Ok(match self {
            Self::ExplicitEuler => (position + velocity * h, velocity + start * h),
            Self::SemiImplicitEuler => {
                let next_velocity = velocity + start * h;
                (position + next_velocity * h, next_velocity)
            }
            Self::VelocityVerlet => {
                let half_kick = start * Time(0.5 * h.0);
                let next_position = position + (velocity + half_kick) * h;
                let predicted = velocity + start * h;
                let end = acceleration(next_position, predicted, Time(time.0 + h.0))?;
                let next_velocity = velocity + half_kick + end * Time(0.5 * h.0);
                (next_position, next_velocity)
            }
        })
    }
}

#[cfg(test)]
mod tests {
    use std::convert::Infallible;

    use glam::DVec3;

    use super::*;

    /// Un pas de 0.5 s depuis `v = 2` sous `a = 4`, valeurs exactes en binaire.
    fn one_step(integrator: Integrator) -> (f64, f64) {
        let result: Result<_, Infallible> = integrator.step(
            Position(DVec3::ZERO),
            Velocity(DVec3::new(2.0, 0.0, 0.0)),
            Time(0.0),
            Time(0.5),
            |_, _, _| Ok(Acceleration(DVec3::new(4.0, 0.0, 0.0))),
        );
        let (position, velocity) = result.unwrap();
        (position.0.x, velocity.0.x)
    }

    #[test]
    fn each_method_follows_its_update_order() {
        assert_eq!(one_step(Integrator::ExplicitEuler), (1.0, 4.0));
        assert_eq!(one_step(Integrator::SemiImplicitEuler), (2.0, 4.0));
        assert_eq!(one_step(Integrator::VelocityVerlet), (1.5, 4.0));
    }

    #[test]
    fn evaluation_count_matches_the_declared_cost() {
        for integrator in [
            Integrator::ExplicitEuler,
            Integrator::SemiImplicitEuler,
            Integrator::VelocityVerlet,
        ] {
            let mut calls = 0;
            let zero = Acceleration(DVec3::ZERO);
            let result: Result<_, Infallible> = integrator.step(
                Position(DVec3::ZERO),
                Velocity(DVec3::ZERO),
                Time(0.0),
                Time(0.1),
                |_, _, _| {
                    calls += 1;
                    Ok(zero)
                },
            );
            result.unwrap();
            assert_eq!(calls, integrator.evaluations_per_step());
        }
    }
}
