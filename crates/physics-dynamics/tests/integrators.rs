//! Cas « Comparaison d'intégrateurs » de `.agents/validation/reference-cases.md`.

use std::f64::consts::TAU;
use std::sync::Arc;

use engine_core::quantities::{Acceleration, Mass, Position, Time, Velocity};
use engine_core::{DVec3, ForceModel, Integrator, Particle, Simulation, SimulationError, Sphere};
use physics_dynamics::{
    Density, DynamicViscosity, Fluid, LinearSpring, QuadraticDrag, QuadraticDragCoefficient,
    SphereDrag, Stiffness, UniformGravity,
};

use Integrator::{ExplicitEuler, SemiImplicitEuler, VelocityVerlet};

const G: f64 = engine_core::EARTH_GRAVITY;

fn run(
    integrator: Integrator,
    position: DVec3,
    forces: Vec<Box<dyn ForceModel>>,
    time_step: f64,
    steps: u64,
) -> Simulation {
    let start = Particle::new(Position(position), Velocity(DVec3::ZERO), Mass(1.0)).unwrap();
    let mut simulation = Simulation::new(start, forces, Time(time_step))
        .unwrap()
        .with_integrator(integrator);
    for _ in 0..steps {
        simulation.advance().unwrap();
    }
    simulation
}

/// `ω = 2π rad/s`, lâché à `x = 1 m`.
fn oscillator(integrator: Integrator, time_step: f64, steps: u64) -> Simulation {
    let spring = LinearSpring::new(Position(DVec3::ZERO), Stiffness(TAU * TAU)).unwrap();
    run(
        integrator,
        DVec3::X,
        vec![Box::new(spring)],
        time_step,
        steps,
    )
}

fn gravity() -> Box<dyn ForceModel> {
    let field = Acceleration(DVec3::new(0.0, 0.0, -G));
    Box::new(UniformGravity::new(field).unwrap())
}

#[test]
fn oscillator_convergence_order() {
    // (méthode, erreur à h = 0.01 s, rapport attendu quand h est divisé par deux)
    let cases = [
        (ExplicitEuler, 0.050528077, 2.0),
        (SemiImplicitEuler, 0.031693788, 2.0),
        (VelocityVerlet, 0.000557224, 4.0),
    ];
    for (integrator, expected, ratio) in cases {
        let errors = [(0.01, 25), (0.005, 50), (0.0025, 100)].map(|(time_step, steps)| {
            let simulation = oscillator(integrator, time_step, steps);
            let x = simulation.particle().position().0.x;
            let v = simulation.particle().velocity().0.x;
            x.hypot((v + TAU) / TAU)
        });
        assert!(
            (errors[0] - expected).abs() <= 1e-8,
            "{integrator:?} : {errors:?}"
        );
        for pair in errors.windows(2) {
            let observed = pair[0] / pair[1];
            assert!(
                (observed / ratio - 1.0).abs() <= 0.025,
                "{integrator:?} : rapport {observed}"
            );
        }
    }
}

#[test]
fn oscillator_energy_over_ten_periods() {
    // Rapport entre l'énergie finale et l'énergie initiale, h = 0.01 s.
    let cases = [
        (ExplicitEuler, 51.422_174_104_950_07, 1e-8),
        (SemiImplicitEuler, 0.999_350_254_204_644_2, 1e-9),
        (VelocityVerlet, 0.999_999_894_481_913_2, 1e-9),
    ];
    for (integrator, expected, tolerance) in cases {
        let start = oscillator(integrator, 0.01, 0).mechanical_energy().0;
        let end = oscillator(integrator, 0.01, 1_000).mechanical_energy().0;
        let ratio = end / start;
        assert!(
            (ratio / expected - 1.0).abs() <= tolerance,
            "{integrator:?} : {ratio}"
        );
    }
}

#[test]
fn constant_acceleration() {
    // Chute de 30 m, T = 2 s, h = 0.01 s : écart vertical signé.
    let cases = [
        (ExplicitEuler, 0.0981),
        (SemiImplicitEuler, -0.0981),
        (VelocityVerlet, 0.0),
    ];
    for (integrator, expected) in cases {
        let start = DVec3::new(0.0, 0.0, 30.0);
        let simulation = run(integrator, start, vec![gravity()], 0.01, 200);
        let error = simulation.particle().position().0.z - 10.38;
        assert!(
            (error - expected).abs() <= 1e-10,
            "{integrator:?} : {error}"
        );
    }
}

#[test]
fn verlet_stays_second_order_with_velocity_dependent_force() {
    let terminal = (G / 0.1).sqrt();
    let exact_z = 30.0 - terminal * terminal / G * (G * 2.0 / terminal).cosh().ln();
    let exact_v = -terminal * (G * 2.0 / terminal).tanh();

    let errors = [(0.02, 100), (0.01, 200), (0.005, 400)].map(|(time_step, steps)| {
        let drag = QuadraticDrag::new(QuadraticDragCoefficient(0.1)).unwrap();
        let simulation = run(
            VelocityVerlet,
            DVec3::new(0.0, 0.0, 30.0),
            vec![gravity(), Box::new(drag)],
            time_step,
            steps,
        );
        (
            simulation.particle().position().0.z - exact_z,
            simulation.particle().velocity().0.z - exact_v,
        )
    });

    assert!((errors[1].0 - 0.000_013_974).abs() <= 1e-8, "{errors:?}");
    assert!((errors[1].1 - 0.000_060_540).abs() <= 1e-8, "{errors:?}");
    for pair in errors.windows(2) {
        for ratio in [pair[0].0 / pair[1].0, pair[0].1 / pair[1].1] {
            assert!((3.9..=4.1).contains(&ratio), "rapport {ratio}");
        }
    }
}

#[test]
fn validity_is_checked_at_every_evaluation() {
    // Chute d'une sphère lourde de 10 cm : Re franchit 2e5 vers 30 m/s. Avec
    // Verlet, l'état prédit est contrôlé avant que le pas soit publié.
    let air = Fluid {
        density: Density(1.2),
        viscosity: DynamicViscosity(1.8e-5),
    };
    let start = Particle::new(
        Position(DVec3::ZERO),
        Velocity(DVec3::new(0.0, 0.0, -29.9)),
        Mass(100.0),
    )
    .unwrap();
    let forces: Vec<Box<dyn ForceModel>> = vec![gravity(), Box::new(SphereDrag::new(air).unwrap())];
    let mut simulation = Simulation::new(start, forces, Time(0.1))
        .unwrap()
        .with_integrator(VelocityVerlet);
    let id = simulation.bodies().next().unwrap();
    let sphere = Arc::new(Sphere::new(0.05).unwrap());
    simulation.set_shape(id, sphere).unwrap();

    assert!(matches!(
        simulation.advance(),
        Err(SimulationError::OutOfValidity(1, _, _))
    ));
    assert_eq!(simulation.step(), 0);
    assert_eq!(simulation.particle(), start);
}
