//! Cas « Flottaison » et « Masse ajoutée » de `.agents/validation/reference-cases.md`.

use std::f64::consts::{PI, TAU};
use std::sync::Arc;

use engine_core::quantities::{Acceleration, Mass, Position, Time, Velocity};
use engine_core::{BodyState, DVec3, ForceModel, Particle, Simulation, SimulationError, Sphere};
use physics_dynamics::{
    Buoyancy, Density, DynamicViscosity, FloatingSphere, Fluid, SphereAddedMass, SphereDrag,
    SurfaceHeight, UniformGravity,
};

const WATER: f64 = 1000.0;
const G: f64 = engine_core::EARTH_GRAVITY;
const FIELD: DVec3 = DVec3::new(0.0, 0.0, -G);
const R: f64 = 0.05;

fn full_volume() -> f64 {
    4.0 / 3.0 * PI * R * R * R
}

fn floating() -> FloatingSphere {
    FloatingSphere::new(Density(WATER), SurfaceHeight(0.0), Acceleration(FIELD)).unwrap()
}

fn shaped(
    start: Particle,
    radius: f64,
    forces: Vec<Box<dyn ForceModel>>,
    time_step: f64,
) -> Simulation {
    let mut simulation = Simulation::new(start, forces, Time(time_step)).unwrap();
    let id = simulation.bodies().next().unwrap();
    let sphere = Arc::new(Sphere::new(radius).unwrap());
    simulation.set_shape(id, sphere).unwrap();
    simulation
}

fn gravity() -> Box<dyn ForceModel> {
    Box::new(UniformGravity::new(Acceleration(FIELD)).unwrap())
}

fn at(z: f64, mass: f64) -> Particle {
    let position = Position(DVec3::new(0.0, 0.0, z));
    Particle::new(position, Velocity(DVec3::ZERO), Mass(mass)).unwrap()
}

/// Sphère de masse volumique relative `ratio`, lâchée au repos à `z`.
fn bobbing(ratio: f64, z: f64, time_step: f64) -> Simulation {
    let start = at(z, ratio * WATER * full_volume());
    let forces: Vec<Box<dyn ForceModel>> = vec![gravity(), Box::new(floating())];
    shaped(start, R, forces, time_step)
}

#[test]
fn immersed_volume_goes_from_nothing_to_the_whole_sphere() {
    let model = floating();
    let ball = Sphere::new(R).unwrap();
    let body = |z: f64| BodyState::shaped(at(z, 1.0), &ball);
    let volume = |z: f64| model.immersed_volume(&body(z)).0;
    assert_eq!(volume(R), 0.0);
    assert_eq!(volume(1.0), 0.0);
    assert!((volume(0.0) / full_volume() - 0.5).abs() <= 1e-12);
    assert!((volume(-R) / full_volume() - 1.0).abs() <= 1e-12);
    assert!((volume(-1.0) / full_volume() - 1.0).abs() <= 1e-12);

    // Entièrement immergée : même force que la poussée d'un volume constant.
    let constant = Buoyancy::new(Density(WATER), Acceleration(FIELD));
    let deep = body(-1.0);
    let difference = model.force(&deep, Time(0.0)).0 - constant.unwrap().force(&deep, Time(0.0)).0;
    assert!(difference.length() <= 1e-12);
}

#[test]
fn floats_at_the_depth_given_by_its_density() {
    // (densité relative, altitude d'équilibre du centre)
    for (ratio, z) in [(0.5, 0.0), (0.25, 0.017364817766693033)] {
        let mut simulation = bobbing(ratio, z, 1e-3);
        for _ in 0..1000 {
            simulation.advance().unwrap();
        }
        let end = simulation.particle().position().0.z;
        assert!((end - z).abs() <= 1e-12, "densité {ratio} : {end}");
    }
}

#[test]
fn small_oscillation_has_the_expected_period() {
    // Densité 0.5 : ω² = 3 g / (2 R).
    let omega = (3.0 * G / (2.0 * R)).sqrt();
    let z0 = 1e-4;
    let steps = 80_000;
    let mut simulation = bobbing(0.5, z0, TAU / omega / f64::from(steps));
    let mut ratios = Vec::new();
    for step in 1..=steps {
        simulation.advance().unwrap();
        if step % (steps / 4) == 0 {
            ratios.push(simulation.particle().position().0.z / z0);
        }
    }
    for (actual, expected) in ratios.iter().zip([0.0, -1.0, 0.0, 1.0]) {
        assert!((actual - expected).abs() <= 1e-4, "{ratios:?}");
    }
}

#[test]
fn large_bobbing_keeps_energy_bounded() {
    // Lâchée entièrement hors de l'eau.
    let mut simulation = bobbing(0.5, 0.08, 1e-4);
    let start = simulation.mechanical_energy().0;
    let rest = bobbing(0.5, 0.0, 1e-4).mechanical_energy().0;
    for _ in 0..20_000 {
        simulation.advance().unwrap();
        let drift = (simulation.mechanical_energy().0 - start) / (start - rest);
        assert!(drift.abs() <= 1e-3, "écart d'énergie {drift}");
    }
}

/// Bulle de 0.1 mm dans l'eau, avec masse ajoutée.
fn bubble(drag: bool, time_step: f64, steps: u64) -> Simulation {
    let diameter = 1e-4;
    let volume = PI / 6.0 * diameter * diameter * diameter;
    let mut forces: Vec<Box<dyn ForceModel>> = vec![
        gravity(),
        Box::new(Buoyancy::new(Density(WATER), Acceleration(FIELD)).unwrap()),
        Box::new(SphereAddedMass::new(Density(WATER)).unwrap()),
    ];
    if drag {
        let water = Fluid {
            density: Density(WATER),
            viscosity: DynamicViscosity(1.0e-3),
        };
        forces.push(Box::new(SphereDrag::new(water).unwrap()));
    }
    let start = at(0.0, 1.2 * volume);
    let mut simulation = shaped(start, diameter / 2.0, forces, time_step);
    for _ in 0..steps {
        simulation.advance().unwrap();
    }
    simulation
}

#[test]
fn added_mass_limits_the_initial_acceleration_of_a_bubble() {
    // Sans masse ajoutée elle vaudrait environ 800 g ; avec, un peu moins de 2 g.
    let time_step = 1e-7;
    let end = bubble(false, time_step, 1);
    let acceleration = end.particle().velocity().0.z / time_step;
    assert!((acceleration / 19.549_537_110_933_76 - 1.0).abs() <= 1e-9);
}

#[test]
fn added_mass_leaves_the_terminal_velocity_unchanged() {
    let end = bubble(true, 1e-5, 1_000);
    let speed = end.particle().velocity().0.z;
    assert!(
        (speed / 0.004_972_481_712_313_441 - 1.0).abs() <= 1e-9,
        "{speed}"
    );
}

#[test]
fn invalid_parameters_are_rejected() {
    let field = Acceleration(FIELD);
    let surface = SurfaceHeight(0.0);
    for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        assert!(FloatingSphere::new(Density(bad), surface, field).is_err());
        assert!(SphereAddedMass::new(Density(bad)).is_err());
        assert!(Sphere::new(bad).is_err());
    }
    let tilted = Acceleration(DVec3::new(1.0, 0.0, -G));
    assert!(matches!(
        FloatingSphere::new(Density(WATER), surface, tilted),
        Err(SimulationError::InvalidParameter(..))
    ));
    let nowhere = SurfaceHeight(f64::NAN);
    assert!(FloatingSphere::new(Density(WATER), nowhere, field).is_err());
}
