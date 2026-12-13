//! Cas « Traînée » de `.agents/validation/reference-cases.md`.

use engine_core::quantities::{Acceleration, Mass, Position, Time, Velocity};
use engine_core::{
    BodyState, DVec3, ForceModel, Integrator, Particle, Simulation, SimulationError,
};
use physics_dynamics::{QuadraticDrag, QuadraticDragCoefficient, UniformGravity};

const G: f64 = engine_core::EARTH_GRAVITY;

fn gravity() -> Box<dyn ForceModel> {
    let field = Acceleration(DVec3::new(0.0, 0.0, -G));
    Box::new(UniformGravity::new(field).unwrap())
}

fn drag(c: f64) -> Box<dyn ForceModel> {
    Box::new(QuadraticDrag::new(QuadraticDragCoefficient(c)).unwrap())
}

/// Particule de 1 kg après `steps` pas.
fn run(
    position: DVec3,
    velocity: DVec3,
    forces: Vec<Box<dyn ForceModel>>,
    time_step: f64,
    steps: u64,
) -> Particle {
    let start = Particle::new(Position(position), Velocity(velocity), Mass(1.0)).unwrap();
    // Valeurs de référence calculées pour Euler semi-implicite.
    let mut simulation = Simulation::new(start, forces, Time(time_step))
        .unwrap()
        .with_integrator(Integrator::SemiImplicitEuler);
    for _ in 0..steps {
        simulation.advance().unwrap();
    }
    simulation.particle()
}

/// Compare les erreurs aux valeurs attendues puis vérifie l'ordre un.
fn check_convergence(
    exact: (f64, f64),
    expected: [(f64, f64); 3],
    simulate: impl Fn(f64, u64) -> (f64, f64),
    duration: f64,
) {
    let mut previous: Option<(f64, f64)> = None;
    for (time_step, (position_error, velocity_error)) in
        [0.02, 0.01, 0.005].into_iter().zip(expected)
    {
        let steps = (duration / time_step).round() as u64;
        let (position, velocity) = simulate(time_step, steps);
        let error = (position - exact.0, velocity - exact.1);
        assert!(
            (error.0 - position_error).abs() <= 1e-6,
            "position {error:?}"
        );
        assert!(
            (error.1 - velocity_error).abs() <= 1e-6,
            "vitesse {error:?}"
        );
        if let Some(previous) = previous {
            for ratio in [previous.0 / error.0, previous.1 / error.1] {
                assert!((1.95..=2.05).contains(&ratio), "rapport d'erreurs {ratio}");
            }
        }
        previous = Some(error);
    }
}

#[test]
fn fall_with_drag() {
    // c = 0.1 kg/m, depuis 30 m, à T = 2 s.
    let terminal = (G / 0.1).sqrt();
    let t = 2.0;
    let exact = (
        30.0 - terminal * terminal / G * (G * t / terminal).cosh().ln(),
        -terminal * (G * t / terminal).tanh(),
    );

    check_convergence(
        exact,
        [
            (-0.142806535, -0.018729664),
            (-0.071401977, -0.009380270),
            (-0.035700623, -0.004693903),
        ],
        |time_step, steps| {
            let end = run(
                DVec3::new(0.0, 0.0, 30.0),
                DVec3::ZERO,
                vec![gravity(), drag(0.1)],
                time_step,
                steps,
            );
            (end.position().0.z, end.velocity().0.z)
        },
        t,
    );
}

#[test]
fn braking_without_gravity() {
    // c = 0.1 kg/m, v₀ = 20 m/s, à T = 1 s.
    let exact = (10.0 * 3.0_f64.ln(), 20.0 / 3.0);

    check_convergence(
        exact,
        [
            (-0.256221080, -0.098734819),
            (-0.127427124, -0.049094291),
            (-0.063545636, -0.024480012),
        ],
        |time_step, steps| {
            let end = run(
                DVec3::ZERO,
                DVec3::new(20.0, 0.0, 0.0),
                vec![drag(0.1)],
                time_step,
                steps,
            );
            (end.position().0.x, end.velocity().0.x)
        },
        1.0,
    );
}

#[test]
fn opposes_velocity_in_three_dimensions() {
    let velocity = DVec3::new(3.0, -4.0, 12.0); // norme 13
    let particle = Particle::new(Position(DVec3::ZERO), Velocity(velocity), Mass(1.0)).unwrap();
    let force = drag(0.1).force(&BodyState::point(particle), Time(0.0)).0;
    let expected = velocity * -1.3;
    assert!((force - expected).length() <= 1e-12, "{force} ≠ {expected}");
}

#[test]
fn too_large_time_step_diverges() {
    // Sans gravité : v₁ = v₀ (1 - h c |v₀| / m). Ici h = 1 s, m = 1 kg, |v₀| = 1 m/s.
    let speed = |product: f64| {
        let end = run(DVec3::ZERO, DVec3::X, vec![drag(product)], 1.0, 4);
        end.velocity().0.x.abs()
    };
    assert!(speed(1.5) < 0.1);
    assert!(speed(2.5) > 1e3);
}

#[test]
fn invalid_coefficients_are_rejected() {
    for value in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        assert!(matches!(
            QuadraticDrag::new(QuadraticDragCoefficient(value)),
            Err(SimulationError::InvalidParameter(..))
        ));
    }
}
