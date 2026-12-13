//! Cas « Plusieurs corps » de `.agents/validation/reference-cases.md`.

use std::f64::consts::TAU;
use std::sync::Arc;

use engine_core::quantities::{Acceleration, Mass, Position, Time, Velocity};
use engine_core::{DVec3, ForceModel, Integrator, Particle, Simulation, SimulationError, Sphere};
use physics_dynamics::{
    Density, DynamicViscosity, Fluid, LinearSpring, QuadraticDrag, QuadraticDragCoefficient,
    SphereDrag, Stiffness, UniformGravity,
};

const METHODS: [Integrator; 3] = [
    Integrator::ExplicitEuler,
    Integrator::SemiImplicitEuler,
    Integrator::VelocityVerlet,
];
const FIELD: DVec3 = DVec3::new(0.0, 0.0, -engine_core::EARTH_GRAVITY);

fn particle(position: DVec3, velocity: DVec3, mass: f64) -> Particle {
    Particle::new(Position(position), Velocity(velocity), Mass(mass)).unwrap()
}

fn gravity() -> Box<dyn ForceModel> {
    Box::new(UniformGravity::new(Acceleration(FIELD)).unwrap())
}

/// Trois corps différents avec leurs modèles propres.
fn cases() -> Vec<(Particle, Vec<Box<dyn ForceModel>>)> {
    let spring = LinearSpring::new(Position(DVec3::ZERO), Stiffness(TAU * TAU)).unwrap();
    let drag = QuadraticDrag::new(QuadraticDragCoefficient(0.1)).unwrap();
    vec![
        (particle(DVec3::X, DVec3::ZERO, 1.0), vec![Box::new(spring)]),
        (
            particle(DVec3::new(0.0, 0.0, 30.0), DVec3::ZERO, 1.0),
            vec![Box::new(drag)],
        ),
        (
            particle(DVec3::ZERO, DVec3::new(4.0, -3.0, 5.0), 3.0),
            vec![],
        ),
    ]
}

/// Les trois corps dans un même monde, sous gravité commune.
fn together(integrator: Integrator) -> Simulation {
    let mut bodies = cases().into_iter();
    let (first, forces) = bodies.next().unwrap();
    let mut simulation = Simulation::new(first, forces, Time(0.01))
        .unwrap()
        .with_integrator(integrator);
    simulation.add_field(gravity()).unwrap();
    for (body, forces) in bodies {
        simulation.add_body(body, forces).unwrap();
    }
    simulation
}

fn advance(simulation: &mut Simulation, steps: u64) {
    for _ in 0..steps {
        simulation.advance().unwrap();
    }
}

#[test]
fn each_body_moves_as_if_it_were_alone() {
    for integrator in METHODS {
        let mut world = together(integrator);
        advance(&mut world, 200);
        let ids: Vec<_> = world.bodies().collect();
        assert_eq!(ids.len(), 3);

        for (id, (body, own)) in ids.into_iter().zip(cases()) {
            let mut forces = vec![gravity()];
            forces.extend(own);
            let mut alone = Simulation::new(body, forces, Time(0.01))
                .unwrap()
                .with_integrator(integrator);
            advance(&mut alone, 200);
            // Égalité exacte : mêmes opérations dans le même ordre.
            assert_eq!(world.body(id), Some(alone.particle()), "{integrator:?}");
        }
    }
}

#[test]
fn a_field_acts_on_bodies_added_later() {
    let start = particle(DVec3::new(0.0, 0.0, 30.0), DVec3::ZERO, 1.0);
    let mut simulation = Simulation::new(start, Vec::new(), Time(0.01))
        .unwrap()
        .with_integrator(Integrator::SemiImplicitEuler);
    simulation.add_field(gravity()).unwrap();
    let heavy = simulation
        .add_body(particle(start.position().0, DVec3::ZERO, 50.0), Vec::new())
        .unwrap();
    advance(&mut simulation, 200);

    let heavy = simulation.body(heavy).unwrap();
    assert_eq!(heavy.position(), simulation.particle().position());
    assert!((heavy.position().0.z - (10.38 - 0.0981)).abs() <= 1e-10);
}

#[test]
fn one_failing_body_leaves_every_body_unchanged() {
    // Le second corps sort du domaine de la traînée d'une sphère (Re > 2e5).
    let air = Fluid {
        density: Density(1.2),
        viscosity: DynamicViscosity(1.8e-5),
    };
    let drag = SphereDrag::new(air).unwrap();
    let healthy = particle(DVec3::ZERO, DVec3::X, 1.0);
    let too_fast = particle(DVec3::ZERO, 40.0 * DVec3::X, 1.0);

    let mut simulation = Simulation::new(healthy, Vec::new(), Time(0.01)).unwrap();
    let second = simulation.add_body(too_fast, vec![Box::new(drag)]).unwrap();
    let sphere = Arc::new(Sphere::new(0.05).unwrap());
    simulation.set_shape(second, sphere).unwrap();

    // L'erreur désigne le corps fautif.
    assert!(matches!(
        simulation.advance(),
        Err(SimulationError::OutOfValidity(1, body, _)) if body == second
    ));
    assert_eq!(simulation.step(), 0);
    assert_eq!(simulation.particle(), healthy);
    assert_eq!(simulation.body(second), Some(too_fast));
}

#[test]
fn results_are_reproducible() {
    for integrator in METHODS {
        let run = || {
            let mut simulation = together(integrator);
            advance(&mut simulation, 500);
            let ids = simulation.bodies();
            ids.map(|id| simulation.body(id)).collect::<Vec<_>>()
        };
        assert_eq!(run(), run());
    }
}

#[test]
fn mechanical_energy_adds_up_over_bodies() {
    let first = particle(DVec3::ZERO, DVec3::X, 2.0); // 1 J
    let mut simulation = Simulation::new(first, Vec::new(), Time(0.01)).unwrap();
    let nine = particle(DVec3::ZERO, 3.0 * DVec3::X, 2.0); // 9 J
    simulation.add_body(nine, Vec::new()).unwrap();
    assert_eq!(simulation.mechanical_energy().0, 10.0);
}
