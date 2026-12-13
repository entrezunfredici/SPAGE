//! Cas « Traînée d'une sphère » de `.agents/validation/reference-cases.md`.

use std::f64::consts::PI;
use std::sync::Arc;

use engine_core::quantities::{Acceleration, Mass, Position, Time, Velocity};
use engine_core::{
    BodyState, DVec3, ForceModel, Integrator, Particle, Simulation, SimulationError, Sphere,
};
use physics_dynamics::{Density, DynamicViscosity, Fluid, SphereDrag, UniformGravity};

const RHO: f64 = 1.2; // kg/m³
const MU: f64 = 1.8e-5; // Pa·s
const G: f64 = engine_core::EARTH_GRAVITY;

fn air() -> Fluid {
    Fluid {
        density: Density(RHO),
        viscosity: DynamicViscosity(MU),
    }
}

fn drag() -> SphereDrag {
    SphereDrag::new(air()).unwrap()
}

fn ball(diameter: f64) -> Arc<Sphere> {
    Arc::new(Sphere::new(diameter / 2.0).unwrap())
}

fn force(diameter: f64, particle: Particle) -> DVec3 {
    let shape = ball(diameter);
    drag()
        .force(&BodyState::shaped(particle, shape.as_ref()), Time(0.0))
        .0
}

fn shaped(start: Particle, diameter: f64, forces: Vec<Box<dyn ForceModel>>, h: f64) -> Simulation {
    // Valeurs de référence calculées pour Euler semi-implicite.
    let mut simulation = Simulation::new(start, forces, Time(h))
        .unwrap()
        .with_integrator(Integrator::SemiImplicitEuler);
    let id = simulation.bodies().next().unwrap();
    simulation.set_shape(id, ball(diameter)).unwrap();
    simulation
}

fn moving(velocity: DVec3, mass: f64) -> Particle {
    Particle::new(Position(DVec3::ZERO), Velocity(velocity), Mass(mass)).unwrap()
}

/// Chute depuis `z0`, au repos, sous gravité et traînée.
fn fall(z0: f64, mass: f64, diameter: f64, time_step: f64, steps: u64) -> Particle {
    let start = Particle::new(
        Position(DVec3::new(0.0, 0.0, z0)),
        Velocity(DVec3::ZERO),
        Mass(mass),
    )
    .unwrap();
    let field = Acceleration(DVec3::new(0.0, 0.0, -G));
    let forces: Vec<Box<dyn ForceModel>> = vec![
        Box::new(UniformGravity::new(field).unwrap()),
        Box::new(drag()),
    ];
    let mut simulation = shaped(start, diameter, forces, time_step);
    for _ in 0..steps {
        simulation.advance().unwrap();
    }
    simulation.particle()
}

#[test]
fn drag_coefficient_follows_reynolds_number() {
    // (Re, C_D de la corrélation). Re = 200 : exemple publié par `fluids`.
    let cases = [
        (1e-6, 24_000_316.267_692_275),
        (0.1, 247.674_593_191_447_94),
        (1.0, 27.648_082_232_301_316),
        (200.0, 0.790_540_039_800_013_3),
        (1e4, 0.410_315_151_230_299_6),
        (2e5, 0.466_999_377_609_952_9),
    ];
    let diameter = 0.01;
    for (reynolds, expected) in cases {
        let speed = reynolds * MU / (RHO * diameter);
        let force = force(diameter, moving(speed * DVec3::X, 1.0));
        let area = PI * diameter * diameter / 4.0;
        let coefficient = -force.x / (0.5 * RHO * area * speed * speed);
        assert!(
            (coefficient / expected - 1.0).abs() <= 1e-9,
            "Re {reynolds} : C_D {coefficient}"
        );
    }
}

#[test]
fn low_speed_matches_stokes_law() {
    let (diameter, speed) = (1e-6, 1e-6); // Re ≈ 6.7e-8
    let slow = force(diameter, moving(speed * DVec3::X, 1.0));
    let stokes = -3.0 * PI * MU * diameter * speed;
    assert!((slow.x / stokes - 1.0).abs() <= 1e-5);

    assert_eq!(force(diameter, moving(DVec3::ZERO, 1.0)), DVec3::ZERO);
}

#[test]
fn terminal_velocity_in_each_regime() {
    let water = |diameter: f64| 1000.0 * PI / 6.0 * diameter.powi(3);
    // (masse, diamètre, pas, nombre de pas, vitesse limite)
    let cases = [
        (water(1e-5), 1e-5, 1e-5, 1_000, 0.003_020_909_926_843_881),
        (water(1e-3), 1e-3, 1e-3, 10_000, 3.914_167_250_131_887_5),
        (0.0027, 0.04, 0.01, 1_500, 8.917_787_761_454_893),
    ];
    for (mass, diameter, time_step, steps, expected) in cases {
        let end = fall(0.0, mass, diameter, time_step, steps);
        let speed = -end.velocity().0.z;
        assert!(
            (speed / expected - 1.0).abs() <= 1e-9,
            "d {diameter} : {speed}"
        );
    }
}

#[test]
fn transient_converges_to_the_numerical_reference() {
    // Balle de ping-pong depuis 30 m, T = 2 s. Référence : RK4 à pas fin.
    let (z_ref, v_ref) = (17.611_657_562_769_512, -8.724_578_986_296_471);
    let errors = [(0.02, 100), (0.01, 200), (0.005, 400)].map(|(time_step, steps)| {
        let end = fall(30.0, 0.0027, 0.04, time_step, steps);
        (end.position().0.z - z_ref, end.velocity().0.z - v_ref)
    });
    assert!((errors[1].0 + 0.066198).abs() <= 1e-6, "{errors:?}");
    for pair in errors.windows(2) {
        for ratio in [pair[0].0 / pair[1].0, pair[0].1 / pair[1].1] {
            assert!((1.95..=2.05).contains(&ratio), "rapport d'erreurs {ratio}");
        }
    }
}

#[test]
fn refuses_to_extrapolate_beyond_its_range() {
    // d = 0.1 m dans l'air : Re = 2e5 est atteint à 30 m/s.
    let too_fast = moving(40.0 * DVec3::X, 1.0);
    let forces: Vec<Box<dyn ForceModel>> = vec![Box::new(drag())];
    let mut simulation = shaped(too_fast, 0.1, forces, 0.01);

    assert!(matches!(
        simulation.advance(),
        Err(SimulationError::OutOfValidity(1, _, _))
    ));
    assert_eq!(simulation.step(), 0);
    assert_eq!(simulation.particle(), too_fast);
}

#[test]
fn invalid_parameters_are_rejected() {
    for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        let mut thin = air();
        thin.density = Density(bad);
        let mut runny = air();
        runny.viscosity = DynamicViscosity(bad);
        for result in [SphereDrag::new(thin), SphereDrag::new(runny)] {
            assert!(matches!(result, Err(SimulationError::InvalidParameter(..))));
        }
    }
}
