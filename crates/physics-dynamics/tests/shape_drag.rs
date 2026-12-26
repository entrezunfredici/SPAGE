//! Cas « Traînée d'une forme quelconque » de `.agents/validation/reference-cases.md`.

use std::f64::consts::PI;
use std::sync::Arc;

use engine_core::quantities::{Acceleration, Mass, Position, Time, Velocity};
use engine_core::{
    BodyState, Cuboid, Cylinder, DQuat, DVec3, ForceModel, Particle, Plane, Shape, Simulation,
    SimulationError, Sphere,
};
use physics_dynamics::{
    Density, DynamicViscosity, Fluid, ShapeDrag, SphereDrag, UniformGravity, drag_force,
};

const AIR: Fluid = Fluid {
    density: Density(1.2),
    viscosity: DynamicViscosity(1.8e-5),
};
const WATER: Fluid = Fluid {
    density: Density(1000.0),
    viscosity: DynamicViscosity(1e-3),
};

fn moving(velocity: DVec3) -> Particle {
    Particle::new(Position(DVec3::ZERO), Velocity(velocity), Mass(1.0)).unwrap()
}

fn force(fluid: &Fluid, shape: &dyn Shape, turn: DQuat, velocity: DVec3) -> DVec3 {
    drag_force(fluid, &shape.primitives().unwrap(), turn, velocity)
}

#[test]
fn a_ball_follows_the_law_of_spheres_in_air_and_water() {
    let ball = Sphere::new(0.05).unwrap();
    for fluid in [AIR, WATER] {
        for speed in [1e-6, 1e-2, 1.5] {
            let velocity = DVec3::new(0.6, 0.0, -0.8) * speed;
            let body = BodyState::shaped(moving(velocity), &ball);
            let expected = SphereDrag::new(fluid).unwrap().force(&body, Time(0.0)).0;
            let found = force(&fluid, &ball, DQuat::IDENTITY, velocity);
            assert_eq!(found, expected);
        }
    }
}

#[test]
fn a_cube_facing_the_wind_is_near_the_measured_coefficient() {
    // Hoerner (1951), cité par Beaumont et al. : C_D = 1,05 vers Re = 1,5e5, sur la
    // section. La corrélation annonce 14 % d'écart moyen, pas pour chaque forme.
    let cube = Cuboid::new(DVec3::splat(0.2)).unwrap();
    let speed = 1.5e5 * AIR.viscosity.0 / (AIR.density.0 * 0.4);
    let push = force(&AIR, &cube, DQuat::IDENTITY, DVec3::X * speed);
    let coefficient = -push.x / (0.5 * AIR.density.0 * speed * speed * 0.16);
    assert!((coefficient / 1.05 - 1.0).abs() < 0.3, "{coefficient}");
}

#[test]
fn a_plate_is_braked_more_across_than_along() {
    let plate = Cuboid::new(DVec3::new(0.2, 0.2, 0.02)).unwrap();
    let across = force(&WATER, &plate, DQuat::IDENTITY, DVec3::Z).z.abs();
    let along = force(&WATER, &plate, DQuat::IDENTITY, DVec3::X).x.abs();
    assert!(across > 3.0 * along, "{across} N, {along} N");
    // Tourner la plaque ou le mouvement revient au même.
    let turned = force(&WATER, &plate, DQuat::from_rotation_y(PI / 2.0), DVec3::X);
    assert!((turned.x.abs() / across - 1.0).abs() < 1e-12);
}

#[test]
fn drag_is_linear_when_slow_and_quadratic_when_fast() {
    let log = Cylinder::new(0.02, 0.01).unwrap();
    let at = |speed: f64| force(&WATER, &log, DQuat::IDENTITY, DVec3::X * speed).length();
    assert!((at(2e-9) / at(1e-9) - 2.0).abs() < 1e-3);
    // Au-delà de la limite de validité, le coefficient est constant.
    assert!((at(60.0) / at(30.0) - 4.0).abs() < 1e-9);
}

#[test]
fn a_falling_box_reaches_the_speed_where_drag_balances_weight() {
    let shape = Arc::new(Cuboid::new(DVec3::new(0.05, 0.03, 0.02)).unwrap());
    let down = DVec3::new(0.0, 0.0, -engine_core::EARTH_GRAVITY);
    let wind = DVec3::new(2.0, 0.0, 0.0);
    let start = Particle::new(Position(DVec3::ZERO), Velocity(DVec3::ZERO), Mass(0.02)).unwrap();
    let laws: Vec<Box<dyn ForceModel>> = vec![
        Box::new(UniformGravity::new(Acceleration(down)).unwrap()),
        Box::new(ShapeDrag::new(AIR, Velocity(wind)).unwrap()),
    ];
    let mut simulation = Simulation::new(start, laws, Time(0.01)).unwrap();
    let id = simulation.bodies().next().unwrap();
    simulation.set_shape(id, shape.clone()).unwrap();
    for _ in 0..3000 {
        simulation.advance().unwrap();
    }
    // Elle suit le vent et sa traînée porte son poids.
    let velocity = simulation.body(id).unwrap().velocity().0;
    assert!((velocity - wind).truncate().length() < 1e-6, "{velocity}");
    let drag = force(&AIR, shape.as_ref(), DQuat::IDENTITY, velocity - wind);
    assert!((drag + down * 0.02).length() < 1e-6, "{drag}");
}

#[test]
fn what_the_law_does_not_cover_is_refused() {
    let vacuum = Fluid {
        density: Density(0.0),
        ..AIR
    };
    assert!(ShapeDrag::new(vacuum, Velocity(DVec3::ZERO)).is_err());
    let law = ShapeDrag::new(WATER, Velocity(DVec3::ZERO)).unwrap();
    assert!(law.check_shape(None).is_err());
    let plane = Plane::new(DVec3::Z).unwrap();
    assert!(law.check_shape(Some(&plane)).is_err());
    let cube = Cuboid::new(DVec3::splat(0.5)).unwrap();
    let mut simulation = Simulation::new(moving(DVec3::X), vec![], Time(0.01)).unwrap();
    let id = simulation.bodies().next().unwrap();
    simulation.set_shape(id, Arc::new(cube)).unwrap();
    simulation.add_field(Box::new(law)).unwrap();
    // Re = 1,2e6.
    assert!(matches!(
        simulation.advance(),
        Err(SimulationError::OutOfValidity(..))
    ));
}
