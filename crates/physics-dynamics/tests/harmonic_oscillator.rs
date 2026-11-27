//! Cas « Oscillateur harmonique » de `.agents/validation/reference-cases.md`.

use std::f64::consts::TAU;

use engine_core::quantities::{Mass, Position, Time, Velocity};
use engine_core::{DVec3, Integrator, Particle, Simulation};
use physics_dynamics::{LinearSpring, Stiffness};

/// `m = 1 kg`, `ω = 2π rad/s`, `x₀ = 1 m`, `v₀ = 0`.
fn oscillator(time_step: f64) -> Simulation {
    let particle = Particle::new(Position(DVec3::X), Velocity(DVec3::ZERO), Mass(1.0)).unwrap();
    let spring = LinearSpring::new(Position(DVec3::ZERO), Stiffness(TAU * TAU)).unwrap();
    // Valeurs de référence calculées pour Euler semi-implicite.
    Simulation::new(particle, vec![Box::new(spring)], Time(time_step))
        .unwrap()
        .with_integrator(Integrator::SemiImplicitEuler)
}

#[test]
fn first_order_convergence_at_quarter_period() {
    // (pas, nombre de pas, erreur attendue)
    let cases = [
        (0.01, 25, 0.031694),
        (0.005, 50, 0.015775),
        (0.0025, 100, 0.007870),
    ];

    let errors = cases.map(|(time_step, steps, expected)| {
        let mut simulation = oscillator(time_step);
        for _ in 0..steps {
            simulation.advance().unwrap();
        }
        // Solution continue à t = 0.25 s : x = 0, v = -ω.
        let x = simulation.particle().position().0.x;
        let v = simulation.particle().velocity().0.x;
        let error = x.hypot((v + TAU) / TAU);
        assert!((error - expected).abs() <= 1e-6, "erreur {error}");
        error
    });

    for pair in errors.windows(2) {
        let ratio = pair[0] / pair[1];
        assert!((1.95..=2.05).contains(&ratio), "rapport d'erreurs {ratio}");
    }
}

#[test]
fn energy_stays_bounded_over_many_periods() {
    let h = 0.01;
    let mut simulation = oscillator(h);
    let stiffness = TAU * TAU;
    // `E - ½ h k x v`, conservée par Euler semi-implicite.
    let invariant = |s: &Simulation| {
        let x = s.particle().position().0;
        let v = s.particle().velocity().0;
        s.mechanical_energy().0 - 0.5 * h * stiffness * x.dot(v)
    };
    let energy_0 = simulation.mechanical_energy().0;
    let invariant_0 = invariant(&simulation);

    let mut worst_energy: f64 = 0.0;
    let mut worst_invariant: f64 = 0.0;
    for _ in 0..10_000 {
        simulation.advance().unwrap();
        let energy = simulation.mechanical_energy().0;
        worst_energy = worst_energy.max((energy - energy_0).abs() / energy_0);
        worst_invariant =
            worst_invariant.max((invariant(&simulation) - invariant_0).abs() / invariant_0);
    }

    assert!(worst_energy < 0.035, "écart d'énergie {worst_energy}");
    assert!(worst_invariant < 1e-10, "dérive {worst_invariant}");
}
