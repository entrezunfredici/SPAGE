//! Cas « Poussée d'Archimède » de `.agents/validation/reference-cases.md`.

use std::f64::consts::PI;

use engine_core::quantities::{Acceleration, Mass, Position, Time, Velocity};
use engine_core::{DVec3, ForceModel, Particle, Simulation, SimulationError};
use physics_dynamics::{
    Buoyancy, Density, Diameter, DynamicViscosity, Fluid, SphereDrag, UniformGravity, Volume,
};

const WATER: f64 = 1000.0; // kg/m³
const FIELD: DVec3 = DVec3::new(0.0, 0.0, -9.81);

fn gravity() -> Box<dyn ForceModel> {
    Box::new(UniformGravity::new(Acceleration(FIELD)).unwrap())
}

fn buoyancy(volume: f64) -> Box<dyn ForceModel> {
    let model = Buoyancy::new(Density(WATER), Volume(volume), Acceleration(FIELD)).unwrap();
    Box::new(model)
}

/// Part du repos à l'origine.
fn run(mass: f64, forces: Vec<Box<dyn ForceModel>>, time_step: f64, steps: u64) -> Simulation {
    let start = Particle::new(Position(DVec3::ZERO), Velocity(DVec3::ZERO), Mass(mass)).unwrap();
    let mut simulation = Simulation::new(start, forces, Time(time_step)).unwrap();
    for _ in 0..steps {
        simulation.advance().unwrap();
    }
    simulation
}

#[test]
fn neutral_buoyancy_stays_at_rest() {
    // 1 L d'eau pèse 1 kg.
    let simulation = run(1.0, vec![gravity(), buoyancy(1e-3)], 0.01, 100);
    assert!(simulation.particle().position().0.length() <= 1e-12);
    assert!(simulation.particle().velocity().0.length() <= 1e-12);
}

#[test]
fn light_body_rises() {
    // m = 0.5 kg, V = 1 L : accélération +g. Euler à h = 0.01 s, T = 1 s.
    let simulation = run(0.5, vec![gravity(), buoyancy(1e-3)], 0.01, 100);
    assert!((simulation.particle().velocity().0.z - 9.81).abs() <= 1e-10);
    assert!((simulation.particle().position().0.z - 4.95405).abs() <= 1e-10);
}

#[test]
fn potential_energy_accounts_for_the_displaced_fluid() {
    let model = buoyancy(1e-3);
    let particle = Particle::new(
        Position(DVec3::new(0.0, 0.0, 2.0)),
        Velocity(DVec3::ZERO),
        Mass(1.0),
    )
    .unwrap();
    // U = ρ V g · r = 1 kg × (-9.81 m/s²) × 2 m.
    let energy = model.potential_energy(&particle).unwrap().0;
    assert!((energy + 19.62).abs() <= 1e-12);
}

#[test]
fn settling_velocity_in_water() {
    // (diamètre, pas, nombre de pas, vitesse limite) pour ρ = 2650 kg/m³.
    let cases = [
        (1e-4, 1e-4, 1_000, 0.007_956_495_939_168_704),
        (1e-2, 1e-3, 3_000, 0.734_080_118_801_769_7),
    ];
    let water = Fluid {
        density: Density(WATER),
        viscosity: DynamicViscosity(1.0e-3),
    };
    for (diameter, time_step, steps, expected) in cases {
        let volume = PI / 6.0 * f64::powi(diameter, 3);
        let drag = SphereDrag::new(water, Diameter(diameter)).unwrap();
        let simulation = run(
            2650.0 * volume,
            vec![gravity(), buoyancy(volume), Box::new(drag)],
            time_step,
            steps,
        );
        let speed = -simulation.particle().velocity().0.z;
        assert!(
            (speed / expected - 1.0).abs() <= 1e-9,
            "d {diameter} : {speed}"
        );
    }
}

#[test]
fn invalid_parameters_are_rejected() {
    let field = Acceleration(FIELD);
    for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        for result in [
            Buoyancy::new(Density(bad), Volume(1.0), field),
            Buoyancy::new(Density(WATER), Volume(bad), field),
        ] {
            assert!(matches!(result, Err(SimulationError::InvalidParameter(..))));
        }
    }
    let infinite = Acceleration(DVec3::splat(f64::INFINITY));
    assert!(Buoyancy::new(Density(WATER), Volume(1.0), infinite).is_err());
}
