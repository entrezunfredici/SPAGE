//! Mise en sommeil, comparée au même calcul sans sommeil.

use std::sync::Arc;

use engine_core::quantities::{Acceleration, Mass, Position, Time, Velocity};
use engine_core::{BodyId, Collider, Cuboid, DVec3, Particle, Plane, Simulation};
use physics_dynamics::UniformGravity;

const H: f64 = 1.0 / 120.0;
const G: f64 = engine_core::EARTH_GRAVITY;
/// Côté des cubes de 10 kg.
const SIDE: f64 = 0.4;

fn cube() -> Collider {
    Collider::new(
        Arc::new(Cuboid::new(DVec3::splat(SIDE / 2.0)).unwrap()),
        0.0,
    )
    .unwrap()
    .with_friction(0.5)
    .unwrap()
}

fn particle(position: DVec3, velocity: DVec3) -> Particle {
    Particle::new(Position(position), Velocity(velocity), Mass(10.0)).unwrap()
}

fn add(simulation: &mut Simulation, position: DVec3, velocity: DVec3) -> BodyId {
    let id = simulation
        .add_body(particle(position, velocity), Vec::new())
        .unwrap();
    simulation.set_collider(id, cube()).unwrap();
    id
}

/// Sol, gravité et des cubes immobiles aux positions données.
fn world(sleeping: bool, positions: &[DVec3]) -> (Simulation, Vec<BodyId>) {
    let mut simulation =
        Simulation::new(particle(positions[0], DVec3::ZERO), Vec::new(), Time(H)).unwrap();
    if sleeping {
        simulation.use_sleeping();
    }
    simulation.use_interactive_contacts(150);
    let first = simulation.bodies().next().unwrap();
    simulation.set_collider(first, cube()).unwrap();
    let field = Acceleration(DVec3::new(0.0, 0.0, -G));
    simulation
        .add_field(Box::new(UniformGravity::new(field).unwrap()))
        .unwrap();
    let floor = Collider::new(Arc::new(Plane::new(DVec3::Z).unwrap()), 0.0)
        .unwrap()
        .with_friction(0.5)
        .unwrap();
    simulation.add_static(Position(DVec3::ZERO), floor).unwrap();
    let mut ids = vec![first];
    for &position in &positions[1..] {
        ids.push(add(&mut simulation, position, DVec3::ZERO));
    }
    (simulation, ids)
}

fn run(simulation: &mut Simulation, steps: u32) {
    for _ in 0..steps {
        simulation.advance().unwrap();
    }
}

fn position(simulation: &Simulation, id: BodyId) -> DVec3 {
    simulation.body(id).unwrap().position().0
}

/// Pile de trois cubes posés.
fn stack() -> [DVec3; 3] {
    [0, 1, 2].map(|level| DVec3::new(0.0, 0.0, SIDE * (0.5 + f64::from(level))))
}

/// Impulsion verticale reçue par un corps pendant le dernier pas.
fn support(simulation: &Simulation, id: BodyId) -> f64 {
    simulation
        .contact_impulses()
        .iter()
        .filter(|contact| contact.body == id)
        .map(|contact| contact.impulse.z)
        .sum()
}

#[test]
fn a_resting_stack_falls_asleep_and_still_weighs_on_the_floor() {
    let (mut asleep, ids) = world(true, &stack());
    let (mut awake, _) = world(false, &stack());
    run(&mut asleep, 240);
    run(&mut awake, 240);
    assert_eq!(asleep.sleeping_bodies(), 3);
    assert_eq!(awake.sleeping_bodies(), 0);
    let before: Vec<DVec3> = ids.iter().map(|&id| position(&asleep, id)).collect();
    run(&mut asleep, 600);
    run(&mut awake, 600);
    for (&id, &was) in ids.iter().zip(&before) {
        // Un dormeur ne bouge plus du tout, et reste près du calcul complet.
        assert_eq!(position(&asleep, id), was);
        assert!((was - position(&awake, id)).length() <= 2e-3, "{id:?}");
    }
    // Le sol reçoit toujours le poids des trois cubes à chaque pas.
    let weight = 30.0 * G * H;
    let on_floor: f64 = asleep
        .contact_impulses()
        .iter()
        .filter(|contact| !ids.contains(&contact.body))
        .map(|contact| -contact.impulse.z)
        .sum();
    assert!((on_floor - weight).abs() <= 0.02 * weight, "{on_floor}");
    // Le cube du bas porte son sol et les deux autres.
    let net = support(&asleep, ids[0]);
    assert!((net - 10.0 * G * H).abs() <= 0.02 * weight, "{net}");
}

#[test]
fn an_impact_wakes_the_stack_before_it_arrives() {
    let (mut asleep, ids) = world(true, &stack());
    let (mut awake, others) = world(false, &stack());
    run(&mut asleep, 240);
    run(&mut awake, 240);
    assert_eq!(asleep.sleeping_bodies(), 3);
    // Cube lancé à 12 m/s contre celui du bas, depuis 1 m.
    let from = DVec3::new(-1.4, 0.0, SIDE / 2.0 + 0.02);
    let throw = DVec3::new(12.0, 0.0, 0.0);
    let ball = add(&mut asleep, from, throw);
    let other = add(&mut awake, from, throw);
    run(&mut asleep, 30);
    run(&mut awake, 30);
    assert_eq!(asleep.sleeping_bodies(), 0);
    // Même transfert de quantité de mouvement qu'en calcul complet.
    let speed = |s: &Simulation, id| s.body(id).unwrap().velocity().0.x;
    let momentum = |s: &Simulation, bodies: &[BodyId]| -> f64 {
        bodies.iter().map(|&id| 10.0 * speed(s, id)).sum()
    };
    let mut with = ids.clone();
    with.push(ball);
    let mut without = others.clone();
    without.push(other);
    let (found, expected) = (momentum(&asleep, &with), momentum(&awake, &without));
    assert!(
        (found - expected).abs() <= 0.05 * 120.0,
        "{found} au lieu de {expected}"
    );
    assert!(position(&asleep, ids[0]).x > 0.1);
}

#[test]
fn removing_a_support_wakes_what_rested_on_it() {
    let (mut simulation, ids) = world(true, &stack());
    run(&mut simulation, 240);
    assert_eq!(simulation.sleeping_bodies(), 3);
    assert!(simulation.remove_body(ids[0]));
    assert_eq!(simulation.sleeping_bodies(), 0);
    run(&mut simulation, 120);
    assert!((position(&simulation, ids[1]).z - SIDE / 2.0).abs() <= 5e-3);
}

#[test]
fn an_impulse_wakes_and_pushes() {
    let (mut simulation, ids) = world(true, &[DVec3::new(0.0, 0.0, SIDE / 2.0)]);
    run(&mut simulation, 240);
    assert!(simulation.is_asleep(ids[0]));
    simulation
        .apply_impulse(ids[0], DVec3::new(20.0, 0.0, 0.0))
        .unwrap();
    assert!(!simulation.is_asleep(ids[0]));
    assert_eq!(simulation.body(ids[0]).unwrap().velocity().0.x, 2.0);
    run(&mut simulation, 240);
    // Freinage par frottement : v² / (2 μ g).
    let x = position(&simulation, ids[0]).x;
    assert!((x - 4.0 / (2.0 * 0.5 * G)).abs() <= 0.03, "{x}");
    assert!(simulation.is_asleep(ids[0]));
}

#[test]
fn a_body_balanced_on_an_edge_does_not_fall_asleep() {
    // Second cube dont le centre est pile au-dessus de l'arête du premier :
    // immobile au début, mais sans surface d'appui sous son centre.
    let base = DVec3::new(0.0, 0.0, SIDE / 2.0);
    let top = DVec3::new(SIDE / 2.0, 0.0, 1.5 * SIDE);
    let (mut simulation, ids) = world(true, &[base, top]);
    for _ in 0..120 {
        simulation.advance().unwrap();
        assert!(!simulation.is_asleep(ids[1]));
    }
}
