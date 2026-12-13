//! Cas de translation de `.agents/validation/reference-cases.md`.

use engine_core::quantities::{Acceleration, Mass, Position, Time, Velocity};
use engine_core::{DVec3, ForceModel, Integrator, Particle, Simulation, SimulationError};
use physics_dynamics::{LinearSpring, Stiffness, UniformGravity};

const POSITION_TOL: f64 = 1e-10; // m
const VELOCITY_TOL: f64 = 1e-10; // m/s
const TIME_TOL: f64 = 1e-12; // s
const GRAVITY: DVec3 = DVec3::new(0.0, 0.0, -engine_core::EARTH_GRAVITY);

fn particle(position: DVec3, velocity: DVec3, mass: f64) -> Particle {
    Particle::new(Position(position), Velocity(velocity), Mass(mass)).unwrap()
}

fn gravity(field: DVec3) -> Box<dyn ForceModel> {
    Box::new(UniformGravity::new(Acceleration(field)).unwrap())
}

fn run(
    start: Particle,
    forces: Vec<Box<dyn ForceModel>>,
    time_step: f64,
    steps: u64,
) -> Simulation {
    // Valeurs de référence calculées pour Euler semi-implicite.
    let mut simulation = Simulation::new(start, forces, Time(time_step))
        .unwrap()
        .with_integrator(Integrator::SemiImplicitEuler);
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
    assert_close(simulation.time().0, time, TIME_TOL);
    for axis in 0..3 {
        assert_close(
            simulation.particle().position().0[axis],
            position[axis],
            POSITION_TOL,
        );
        assert_close(
            simulation.particle().velocity().0[axis],
            velocity[axis],
            VELOCITY_TOL,
        );
    }
}

#[test]
fn free_motion() {
    let velocity = DVec3::new(-2.0, 0.5, 4.0);
    let start = particle(DVec3::new(1.0, -2.0, 3.0), velocity, 1.0);
    let simulation = run(start, Vec::new(), 0.02, 50);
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
    let start = particle(DVec3::new(0.0, 0.0, 30.0), DVec3::ZERO, 1.0);
    let exact_z = 10.38;

    let errors = cases.map(|(time_step, steps, expected_error)| {
        let simulation = run(start, vec![gravity(GRAVITY)], time_step, steps);
        assert_state(
            &simulation,
            2.0,
            DVec3::new(0.0, 0.0, exact_z + expected_error),
            DVec3::new(0.0, 0.0, -19.62),
        );
        simulation.particle().position().0.z - exact_z
    });

    for pair in errors.windows(2) {
        let ratio = (pair[0] / pair[1]).abs();
        assert!((1.99..=2.01).contains(&ratio), "rapport d'erreurs {ratio}");
    }
}

#[test]
fn free_fall_does_not_depend_on_mass() {
    let start = particle(DVec3::new(0.0, 0.0, 30.0), DVec3::ZERO, 3.0);
    let simulation = run(start, vec![gravity(GRAVITY)], 0.01, 200);
    assert_state(
        &simulation,
        2.0,
        DVec3::new(0.0, 0.0, 10.38 - 0.0981),
        DVec3::new(0.0, 0.0, -19.62),
    );
}

#[test]
fn projectile() {
    let start = particle(DVec3::new(1.0, 2.0, 10.0), DVec3::new(4.0, -3.0, 5.0), 1.0);
    let simulation = run(start, vec![gravity(GRAVITY)], 0.01, 100);
    assert_state(
        &simulation,
        1.0,
        DVec3::new(5.0, -1.0, 10.04595),
        DVec3::new(4.0, -3.0, -4.81),
    );
}

#[test]
fn forces_add_up() {
    // Deux champs opposés se compensent : la vitesse reste constante.
    let start = particle(DVec3::ZERO, DVec3::X, 2.0);
    let simulation = run(start, vec![gravity(GRAVITY), gravity(-GRAVITY)], 0.1, 1);
    assert_eq!(simulation.particle().velocity(), Velocity(DVec3::X));
}

#[test]
fn invalid_inputs_are_rejected() {
    let zero = DVec3::ZERO;
    for mass in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        assert!(matches!(
            Particle::new(Position(zero), Velocity(zero), Mass(mass)),
            Err(SimulationError::InvalidMass(_))
        ));
    }

    let start = particle(zero, zero, 1.0);
    for time_step in [0.0, -0.1, f64::NAN, f64::INFINITY] {
        assert!(matches!(
            Simulation::new(start, Vec::new(), Time(time_step)),
            Err(SimulationError::InvalidTimeStep(_))
        ));
    }

    for stiffness in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        assert!(matches!(
            LinearSpring::new(Position(zero), Stiffness(stiffness)),
            Err(SimulationError::InvalidParameter(..))
        ));
    }

    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        for axis in 0..3 {
            let mut vector = zero;
            vector[axis] = bad;
            assert!(Particle::new(Position(vector), Velocity(zero), Mass(1.0)).is_err());
            assert!(Particle::new(Position(zero), Velocity(vector), Mass(1.0)).is_err());
            assert!(UniformGravity::new(Acceleration(vector)).is_err());
            assert!(LinearSpring::new(Position(vector), Stiffness(1.0)).is_err());
        }
    }
}

#[test]
fn failed_step_keeps_the_previous_state() {
    let huge = DVec3::splat(f64::MAX);
    let start = particle(huge, huge, 1.0);
    let mut simulation = Simulation::new(start, Vec::new(), Time(1.0)).unwrap();

    assert!(matches!(
        simulation.advance(),
        Err(SimulationError::NonFiniteStep(1, _))
    ));
    assert_eq!(simulation.step(), 0);
    assert_eq!(simulation.particle(), start);
}
