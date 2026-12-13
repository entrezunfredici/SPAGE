//! Référentiels : le calcul avec forces fictives est comparé au même mouvement
//! résolu en référentiel inertiel, puis changé de repère.
//! Voir `.agents/validation/reference-cases.md`.

use std::sync::Arc;

use engine_core::quantities::{Acceleration, Mass, Position, Time, Velocity};
use engine_core::{
    BodyId, Collider, Cuboid, DQuat, DVec3, EulerRot, ForceModel, Particle, Plane, ReferenceFrame,
    Simulation, SimulationError, Sphere,
};
use physics_dynamics::{Density, SphereAddedMass, UniformGravity};

const G: DVec3 = DVec3::new(0.0, 0.0, -engine_core::EARTH_GRAVITY);

fn gravity() -> Box<dyn ForceModel> {
    Box::new(UniformGravity::new(Acceleration(G)).unwrap())
}

fn particle(position: DVec3, velocity: DVec3) -> Particle {
    Particle::new(Position(position), Velocity(velocity), Mass(2.0)).unwrap()
}

fn frame(origin: DVec3, spin: DVec3, spin_up: DVec3) -> ReferenceFrame {
    ReferenceFrame::new(Acceleration(origin), spin, spin_up).unwrap()
}

fn run(simulation: &mut Simulation, steps: u64) {
    for _ in 0..steps {
        simulation.advance().unwrap();
    }
}

/// Corps sous gravité (le long de `z`, axe de rotation) pendant 2 s.
fn simulate(frame: ReferenceFrame, r: DVec3, v: DVec3, steps: u64) -> (DVec3, DVec3) {
    let step = Time(2.0 / steps as f64);
    let mut simulation = Simulation::new(particle(r, v), vec![gravity()], step).unwrap();
    simulation.set_reference_frame(frame);
    run(&mut simulation, steps);
    let end = simulation.particle();
    (end.position().0, end.velocity().0)
}

#[test]
fn uniform_acceleration_of_the_origin_is_exact() {
    let a = DVec3::new(3.0, -1.0, 0.5);
    let (r, v) = (DVec3::new(1.0, 2.0, 10.0), DVec3::new(4.0, -3.0, 5.0));
    let (end, speed) = simulate(frame(a, DVec3::ZERO, DVec3::ZERO), r, v, 200);
    let g = G - a;
    assert!((end - (r + 2.0 * v + 2.0 * g)).length() <= 1e-10);
    assert!((speed - (v + 2.0 * g)).length() <= 1e-10);
}

/// Repère `Ω(t) = Ω₀ + α t` autour de `z` : Coriolis, centrifuge et Euler. Avec
/// `radius > 0`, l'origine est en plus au bout d'un bras tournant (`α = 0`),
/// donc accélérée. Erreurs aux pas `h`, `h/2`, `h/4` : ordre deux attendu.
fn rotating_case(omega: f64, alpha: f64, radius: f64) {
    let (r, v) = (DVec3::new(1.0, 0.5, 3.0), DVec3::new(-0.5, 2.0, 1.0));
    let t = 2.0;
    let turn = DQuat::from_rotation_z(omega * t + 0.5 * alpha * t * t);
    let spin = DVec3::Z * omega;
    let arm = DVec3::X * radius;

    // Mouvement inertiel exact, depuis les conditions initiales du repère.
    let start = arm + r;
    let start_speed = spin.cross(arm) + v + spin.cross(r);
    let inertial = start + start_speed * t + 0.5 * G * t * t;
    let inertial_speed = start_speed + G * t;

    // Retour dans le repère.
    let end_spin = DVec3::Z * (omega + alpha * t);
    let origin = turn * arm;
    let expected = turn.inverse() * (inertial - origin);
    let expected_speed =
        turn.inverse() * (inertial_speed - end_spin.cross(origin)) - end_spin.cross(expected);

    let centripetal = -omega * omega * arm;
    let moving = frame(centripetal, spin, DVec3::Z * alpha);
    let errors = [400, 800, 1600].map(|steps| {
        let (position, velocity) = simulate(moving, r, v, steps);
        (
            (position - expected).length(),
            (velocity - expected_speed).length(),
        )
    });
    for pair in errors.windows(2) {
        for ratio in [pair[0].0 / pair[1].0, pair[0].1 / pair[1].1] {
            assert!((3.5..4.5).contains(&ratio), "{errors:?}");
        }
    }
    assert!(errors[2].0 <= 1e-4 && errors[2].1 <= 2e-4, "{errors:?}");
}

#[test]
fn rotating_frame_matches_inertial_motion() {
    rotating_case(1.5, 0.0, 0.0);
}

#[test]
fn spinning_up_frame_matches_inertial_motion() {
    rotating_case(0.5, 0.8, 0.0);
}

#[test]
fn frame_on_a_rotating_arm_matches_inertial_motion() {
    rotating_case(1.5, 0.0, 4.0);
}

/// Pavé à trois moments distincts, sans force.
fn tumbling(frame: ReferenceFrame, orientation: DQuat, angular: DVec3) -> Simulation {
    let start = particle(DVec3::ZERO, DVec3::ZERO);
    let mut simulation = Simulation::new(start, Vec::new(), Time(0.001)).unwrap();
    simulation.set_reference_frame(frame);
    let id = simulation.bodies().next().unwrap();
    let block = Arc::new(Cuboid::new(DVec3::new(0.3, 0.2, 0.1)).unwrap());
    simulation.set_shape(id, block).unwrap();
    simulation.set_rotation(id, orientation, angular).unwrap();
    simulation
}

#[test]
fn free_rotation_seen_from_a_rotating_frame_matches_inertial_rotation() {
    let (spin, spin_up) = (DVec3::new(0.0, 0.0, 2.0), DVec3::new(0.0, 0.0, 0.5));
    let start = DQuat::from_euler(EulerRot::XYZ, 0.3, -0.4, 0.9);
    let angular = DVec3::new(3.0, -2.0, 1.0);
    let mut inertial = tumbling(ReferenceFrame::default(), start, angular);
    let mut rotating = tumbling(frame(DVec3::ZERO, spin, spin_up), start, angular - spin);
    run(&mut inertial, 2000);
    run(&mut rotating, 2000);

    let t: f64 = 2.0;
    let turn = DQuat::from_rotation_z(spin.z * t + 0.5 * spin_up.z * t * t);
    let id = inertial.bodies().next().unwrap();
    let (a, b) = (
        inertial.rotation(id).unwrap(),
        rotating.rotation(id).unwrap(),
    );
    let expected = turn.inverse() * a.orientation;
    let expected_angular = turn.inverse() * a.angular_velocity - (spin + spin_up * t);
    assert!(b.orientation.dot(expected).abs() >= 1.0 - 1e-12);
    assert!((b.angular_velocity - expected_angular).length() <= 1e-9);
}

/// Cube posé à `radius` de l'axe d'un plateau tournant, immobile sur lui.
fn turntable(omega: f64, radius: f64) -> (Simulation, BodyId, DVec3) {
    let start = DVec3::new(radius, 0.0, 0.1);
    let cube = particle(start, DVec3::ZERO);
    let mut simulation = Simulation::new(cube, vec![gravity()], Time(0.001)).unwrap();
    simulation.set_reference_frame(frame(DVec3::ZERO, DVec3::Z * omega, DVec3::ZERO));
    let rough = |collider: Collider| collider.with_friction(0.5).unwrap();
    let floor = Collider::new(Arc::new(Plane::new(DVec3::Z).unwrap()), 0.0).unwrap();
    simulation
        .add_static(Position(DVec3::ZERO), rough(floor))
        .unwrap();
    let shape = Arc::new(Cuboid::new(DVec3::splat(0.1)).unwrap());
    let id = simulation.bodies().next().unwrap();
    simulation
        .set_collider(id, rough(Collider::new(shape, 0.0).unwrap()))
        .unwrap();
    (simulation, id, start)
}

/// Un objet reste sur le plateau si `Ω² r < μ g`, sinon il glisse vers
/// l'extérieur (MIT 8.01, ch. 31, exemple 4).
#[test]
fn friction_holds_on_a_turntable_up_to_the_coulomb_limit() {
    // Ω² r = 4 m/s², limite 4.905 m/s².
    let (mut held, id, start) = turntable(2.0, 1.0);
    run(&mut held, 2000);
    let end = held.body(id).unwrap().position().0;
    assert!((end - start).length() <= 1e-3, "{end}");

    // Ω² r = 6.25 m/s².
    let (mut sliding, id, start) = turntable(2.5, 1.0);
    run(&mut sliding, 500);
    let end = sliding.body(id).unwrap().position().0;
    assert!(end.truncate().length() - start.x >= 0.05, "{end}");
}

#[test]
fn fluid_models_are_refused_in_a_non_inertial_frame() {
    let added = SphereAddedMass::new(Density(1000.0)).unwrap();
    let start = particle(DVec3::ZERO, DVec3::ZERO);
    let mut simulation = Simulation::new(start, vec![Box::new(added)], Time(0.01)).unwrap();
    let id = simulation.bodies().next().unwrap();
    simulation
        .set_shape(id, Arc::new(Sphere::new(0.1).unwrap()))
        .unwrap();
    simulation.set_reference_frame(frame(DVec3::X, DVec3::ZERO, DVec3::ZERO));
    assert!(matches!(
        simulation.advance(),
        Err(SimulationError::IncompatibleModel(_))
    ));
    assert_eq!(simulation.step(), 0);
}

#[test]
fn non_finite_frames_are_refused() {
    for (a, w, alpha) in [
        (DVec3::NAN, DVec3::ZERO, DVec3::ZERO),
        (DVec3::ZERO, DVec3::INFINITY, DVec3::ZERO),
        (DVec3::ZERO, DVec3::ZERO, DVec3::NAN),
    ] {
        assert!(ReferenceFrame::new(Acceleration(a), w, alpha).is_err());
    }
}

/// Balle élastique sur un sol sans frottement : les rebonds vus d'un repère
/// tournant sont ceux du repère inertiel. Le bilan d'énergie des contacts ne
/// doit rien retirer à tort.
#[test]
fn elastic_bounces_match_the_inertial_ones() {
    let simulate = |omega: f64| {
        let r = DVec3::new(1.0, 0.0, 1.0);
        let spin = DVec3::Z * omega;
        let ball = particle(r, DVec3::new(0.5, 0.2, 0.0) - spin.cross(r));
        let mut simulation = Simulation::new(ball, vec![gravity()], Time(0.001)).unwrap();
        simulation.set_reference_frame(frame(DVec3::ZERO, spin, DVec3::ZERO));
        let floor = Collider::new(Arc::new(Plane::new(DVec3::Z).unwrap()), 1.0).unwrap();
        simulation.add_static(Position(DVec3::ZERO), floor).unwrap();
        let shape = Arc::new(Sphere::new(0.1).unwrap());
        let id = simulation.bodies().next().unwrap();
        simulation
            .set_collider(id, Collider::new(shape, 1.0).unwrap())
            .unwrap();
        run(&mut simulation, 2000);
        simulation.particle().position().0
    };
    let inertial = simulate(0.0);
    let rotating = simulate(1.5);
    let expected = DQuat::from_rotation_z(-1.5 * 2.0) * inertial;
    let error = (rotating - expected).length();
    println!("rebonds : {error} ({inertial}, {rotating})");
    assert!(error <= 2e-3, "{error}");
}
