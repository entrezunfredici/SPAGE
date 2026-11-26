//! Cas de `.agents/validation/reference-cases.md`.

use physics_dynamics::{DVec3, Particle, Simulation, SimulationError};

const POSITION_TOL: f64 = 1e-10; // m
const VELOCITY_TOL: f64 = 1e-10; // m/s
const TIME_TOL: f64 = 1e-12; // s
const GRAVITY: DVec3 = DVec3::new(0.0, 0.0, -9.81);

fn run(
    position: DVec3,
    velocity: DVec3,
    mass: f64,
    gravity: DVec3,
    time_step: f64,
    steps: u64,
) -> Simulation {
    let particle = Particle::new(position, velocity, mass).unwrap();
    let mut simulation = Simulation::new(particle, gravity, time_step).unwrap();
    for _ in 0..steps {
        simulation.advance().unwrap();
    }
    simulation
}

#[track_caller]
fn assert_close(actual: f64, expected: f64, tolerance: f64) {
    assert!(
        (actual - expected).abs() <= tolerance,
        "obtenu {actual}, attendu {expected} ± {tolerance}"
    );
}

#[track_caller]
fn assert_state(simulation: &Simulation, time: f64, position: DVec3, velocity: DVec3) {
    assert_close(simulation.time(), time, TIME_TOL);
    for axis in 0..3 {
        assert_close(
            simulation.particle().position()[axis],
            position[axis],
            POSITION_TOL,
        );
        assert_close(
            simulation.particle().velocity()[axis],
            velocity[axis],
            VELOCITY_TOL,
        );
    }
}

#[test]
fn free_motion() {
    let velocity = DVec3::new(-2.0, 0.5, 4.0);
    let simulation = run(
        DVec3::new(1.0, -2.0, 3.0),
        velocity,
        1.0,
        DVec3::ZERO,
        0.02,
        50,
    );
    assert_state(&simulation, 1.0, DVec3::new(-1.0, -1.5, 7.0), velocity);
}

#[test]
fn free_fall_error_and_first_order_convergence() {
    // (pas, nombre de pas, écart vertical signé attendu à T = 2 s)
    let cases = [
        (0.02, 100, -0.1962),
        (0.01, 200, -0.0981),
        (0.005, 400, -0.04905),
    ];
    let start = DVec3::new(0.0, 0.0, 30.0);
    let exact_z = 10.38;

    let errors = cases.map(|(time_step, steps, expected_error)| {
        let simulation = run(start, DVec3::ZERO, 1.0, GRAVITY, time_step, steps);
        assert_state(
            &simulation,
            2.0,
            DVec3::new(0.0, 0.0, exact_z + expected_error),
            DVec3::new(0.0, 0.0, -19.62),
        );
        simulation.particle().position().z - exact_z
    });

    for pair in errors.windows(2) {
        let ratio = (pair[0] / pair[1]).abs();
        assert!((1.99..=2.01).contains(&ratio), "rapport d'erreurs {ratio}");
    }
}

#[test]
fn free_fall_does_not_depend_on_mass() {
    let simulation = run(
        DVec3::new(0.0, 0.0, 30.0),
        DVec3::ZERO,
        3.0,
        GRAVITY,
        0.01,
        200,
    );
    assert_state(
        &simulation,
        2.0,
        DVec3::new(0.0, 0.0, 10.38 - 0.0981),
        DVec3::new(0.0, 0.0, -19.62),
    );
}

#[test]
fn projectile() {
    let simulation = run(
        DVec3::new(1.0, 2.0, 10.0),
        DVec3::new(4.0, -3.0, 5.0),
        1.0,
        GRAVITY,
        0.01,
        100,
    );
    assert_state(
        &simulation,
        1.0,
        DVec3::new(5.0, -1.0, 10.04595),
        DVec3::new(4.0, -3.0, -4.81),
    );
}

#[test]
fn invalid_inputs_are_rejected() {
    let zero = DVec3::ZERO;
    for mass in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        assert!(matches!(
            Particle::new(zero, zero, mass),
            Err(SimulationError::InvalidMass(_))
        ));
    }

    let particle = Particle::new(zero, zero, 1.0).unwrap();
    for time_step in [0.0, -0.1, f64::NAN, f64::INFINITY] {
        assert!(matches!(
            Simulation::new(particle, GRAVITY, time_step),
            Err(SimulationError::InvalidTimeStep(_))
        ));
    }

    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        for axis in 0..3 {
            let mut vector = zero;
            vector[axis] = bad;
            assert!(Particle::new(vector, zero, 1.0).is_err());
            assert!(Particle::new(zero, vector, 1.0).is_err());
            assert!(Simulation::new(particle, vector, 0.01).is_err());
        }
    }
}

#[test]
fn failed_step_keeps_the_previous_state() {
    let huge = DVec3::splat(f64::MAX);
    let particle = Particle::new(huge, huge, 1.0).unwrap();
    let mut simulation = Simulation::new(particle, DVec3::ZERO, 1.0).unwrap();

    assert_eq!(simulation.advance(), Err(SimulationError::NonFiniteStep(1)));
    assert_eq!(simulation.step(), 0);
    assert_eq!(simulation.particle(), &particle);
}
