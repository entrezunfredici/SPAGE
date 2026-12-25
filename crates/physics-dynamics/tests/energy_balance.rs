//! Bilan d'énergie par cause (`Simulation::energy_balance`), comparé à des cas dont
//! la répartition est connue.

use std::sync::Arc;

use engine_core::quantities::{Acceleration, Mass, Position, Time, Velocity};
use engine_core::{
    BodyId, Collider, Cuboid, DVec3, EnergyBalance, ForceModel, Particle, Plane, Simulation, Sphere,
};
use physics_dynamics::{QuadraticDrag, QuadraticDragCoefficient, UniformGravity};

const G: f64 = engine_core::EARTH_GRAVITY;
const H: f64 = 1.0 / 120.0;
const MASS: f64 = 10.0;

fn gravity() -> Box<dyn ForceModel> {
    Box::new(UniformGravity::new(Acceleration(DVec3::new(0.0, 0.0, -G))).unwrap())
}

fn particle(at: DVec3, velocity: DVec3) -> Particle {
    Particle::new(Position(at), Velocity(velocity), Mass(MASS)).unwrap()
}

fn floor(friction: f64) -> Collider {
    Collider::new(Arc::new(Plane::new(DVec3::Z).unwrap()), 0.0)
        .unwrap()
        .with_friction(friction)
        .unwrap()
}

fn cube(friction: f64) -> Collider {
    Collider::new(Arc::new(Cuboid::new(DVec3::splat(0.2)).unwrap()), 0.0)
        .unwrap()
        .with_friction(friction)
        .unwrap()
}

/// Une simulation à un corps, avec gravité, et le corps.
fn one(at: DVec3, velocity: DVec3, collider: Collider) -> (Simulation, BodyId) {
    let mut simulation = Simulation::new(particle(at, velocity), Vec::new(), Time(H)).unwrap();
    simulation.add_field(gravity()).unwrap();
    let id = simulation.bodies().next().unwrap();
    simulation.set_collider(id, collider).unwrap();
    (simulation, id)
}

/// Avance de `steps` pas ; vérifie à chaque pas que les causes somment au total et
/// que le total cumulé suit l'énergie mécanique.
fn run(simulation: &mut Simulation, steps: usize) -> EnergyBalance {
    simulation.track_energy();
    let start = simulation.mechanical_energy().0;
    for _ in 0..steps {
        simulation.advance().unwrap();
        let b = simulation.step_energy_balance();
        let sum = b.contacts + b.actuators + b.constraints + b.correction + b.sleep + b.residual;
        assert!(
            (sum - b.total).abs() <= 1e-9 * (1.0 + b.total.abs()),
            "{b:?}"
        );
    }
    let total = simulation.energy_balance();
    let measured = simulation.mechanical_energy().0 - start;
    let scale = 1.0 + start.abs();
    assert!(
        (total.total - measured).abs() <= 1e-9 * scale,
        "cumulé {} contre {measured}",
        total.total
    );
    total
}

/// Chute libre d'un corps qui a une forme de contact : rien ne le touche, et le vol
/// libre est exact sous la pesanteur (Verlet) : toutes les causes sont nulles.
#[test]
fn free_fall_has_no_cause_and_no_residual() {
    let (mut simulation, _) = one(DVec3::new(0.0, 0.0, 100.0), DVec3::X, cube(0.0));
    let b = run(&mut simulation, 240);
    let scale = MASS * G * 100.0;
    for value in [
        b.total,
        b.contacts,
        b.actuators,
        b.constraints,
        b.correction,
        b.sleep,
        b.residual,
    ] {
        assert!(value.abs() <= 1e-9 * scale, "{b:?}");
    }
}

/// Cube lancé à plat sur un sol frottant : toute son énergie cinétique est
/// dissipée par les contacts (frottement), rien ne tombe dans le reste. La distance
/// glissée suit `v² / (2 μ g)` à l'erreur d'ordre 1 du pas près (1,4 % mesuré à
/// `h = 1/120 s`, arrêt en ~73 pas).
#[test]
fn sliding_friction_is_counted_as_contact_dissipation() {
    let (mu, speed) = (0.5, 3.0);
    let (mut simulation, id) = one(DVec3::new(0.0, 0.0, 0.2), DVec3::X * speed, cube(mu));
    simulation
        .add_static(Position(DVec3::ZERO), floor(mu))
        .unwrap();
    let b = run(&mut simulation, 240);
    assert!(simulation.body(id).unwrap().velocity().0.length() <= 1e-9);
    let lost = -0.5 * MASS * speed * speed;
    assert!((b.contacts - lost).abs() <= 1e-9 * lost.abs(), "{b:?}");
    assert!((b.total - lost).abs() <= 1e-9 * lost.abs(), "{b:?}");
    assert!(b.residual.abs() <= 1e-9 * lost.abs(), "{b:?}");
    let slid = simulation.body(id).unwrap().position().0.x;
    let expected = speed * speed / (2.0 * mu * G);
    assert!(
        (slid - expected).abs() <= 0.02 * expected,
        "{slid} m contre {expected} m"
    );
}

/// Cube lâché sans rebond : l'énergie cinétique de l'impact est prise par les
/// contacts ; le reste est nul.
#[test]
fn an_inelastic_impact_is_counted_as_contact_dissipation() {
    let drop = 0.5;
    let (mut simulation, _) = one(DVec3::new(0.0, 0.0, 0.2 + drop), DVec3::ZERO, cube(0.0));
    simulation
        .add_static(Position(DVec3::ZERO), floor(0.0))
        .unwrap();
    let b = run(&mut simulation, 240);
    let lost = -MASS * G * drop;
    assert!((b.total - lost).abs() <= 1e-3 * lost.abs(), "{b:?}");
    assert!(
        (b.contacts + b.constraints + b.correction - lost).abs() <= 1e-3 * lost.abs(),
        "{b:?}"
    );
    assert!(b.residual.abs() <= 1e-6 * lost.abs(), "{b:?}");
}

/// Charnière motorisée, sans pesanteur ni contact : le travail du moteur est le gain
/// d'énergie cinétique.
#[test]
fn a_hinge_motor_is_counted_as_actuator_work() {
    let center = DVec3::new(0.0, 0.0, 1.0);
    let mut simulation =
        Simulation::new(particle(center, DVec3::ZERO), Vec::new(), Time(1e-3)).unwrap();
    let id = simulation.bodies().next().unwrap();
    let ball = Collider::new(Arc::new(Sphere::new(0.1).unwrap()), 0.0).unwrap();
    simulation.set_collider(id, ball).unwrap();
    simulation.hinge_to_world(id, center, DVec3::Z).unwrap();
    simulation.set_hinge_motor(id, 50.0, 0.5).unwrap();
    let b = run(&mut simulation, 1_000);
    let spin = simulation.rotation(id).unwrap().angular_velocity.z;
    let kinetic = 0.5 * (0.4 * MASS * 0.01) * spin * spin;
    assert!(kinetic > 0.0);
    assert!((b.actuators - kinetic).abs() <= 1e-9 * kinetic, "{b:?}");
    assert!((b.total - kinetic).abs() <= 1e-9 * kinetic, "{b:?}");
    assert!(b.contacts == 0.0 && b.correction == 0.0, "{b:?}");
}

/// Traînée quadratique : force sans énergie potentielle, son travail est dans le
/// reste, et c'est toute la perte.
#[test]
fn drag_work_falls_in_the_residual() {
    let drag: Box<dyn ForceModel> =
        Box::new(QuadraticDrag::new(QuadraticDragCoefficient(0.5)).unwrap());
    let mut simulation = Simulation::new(
        particle(DVec3::new(0.0, 0.0, 100.0), DVec3::new(20.0, 0.0, 0.0)),
        vec![drag],
        Time(H),
    )
    .unwrap();
    let id = simulation.bodies().next().unwrap();
    simulation.set_collider(id, cube(0.0)).unwrap();
    let b = run(&mut simulation, 120);
    assert!(b.total < 0.0, "{b:?}");
    assert!(
        (b.residual - b.total).abs() <= 1e-12 * b.total.abs(),
        "{b:?}"
    );
}

/// Sans demande, aucun bilan n'est tenu, et le calcul est le même au bit près.
#[test]
fn the_balance_is_off_by_default_and_changes_nothing() {
    let build = || {
        let (mut simulation, id) = one(DVec3::new(0.0, 0.0, 0.7), DVec3::X, cube(0.5));
        simulation
            .add_static(Position(DVec3::ZERO), floor(0.5))
            .unwrap();
        (simulation, id)
    };
    let (mut plain, id) = build();
    let (mut tracked, _) = build();
    tracked.track_energy();
    for _ in 0..120 {
        plain.advance().unwrap();
        tracked.advance().unwrap();
    }
    assert_eq!(plain.energy_balance(), EnergyBalance::default());
    assert_ne!(tracked.energy_balance(), EnergyBalance::default());
    assert_eq!(plain.body(id), tracked.body(id));
    assert_eq!(plain.rotation(id), tracked.rotation(id));
}

/// Pile de trois cubes qui s'endort : les causes somment toujours au total (vérifié
/// à chaque pas par `run`) ; l'endormissement ne retire presque rien.
#[test]
fn a_stack_falling_asleep_keeps_the_balance() {
    let (mut simulation, _) = one(DVec3::new(0.0, 0.0, 0.2), DVec3::ZERO, cube(0.5));
    simulation
        .add_static(Position(DVec3::ZERO), floor(0.5))
        .unwrap();
    for level in 1..3 {
        let at = DVec3::new(0.0, 0.0, 0.2 + 0.4 * f64::from(level));
        let id = simulation
            .add_body(particle(at, DVec3::ZERO), Vec::new())
            .unwrap();
        simulation.set_collider(id, cube(0.5)).unwrap();
    }
    simulation.use_sleeping();
    let b = run(&mut simulation, 240);
    assert_eq!(simulation.sleeping_bodies(), 3, "la pile ne dort pas");
    assert!(b.sleep <= 0.0 && b.sleep.abs() <= 1e-6, "{b:?}");
    assert!(b.residual.abs() <= 1e-6, "{b:?}");
}

/// Un cube qui remonte en recouvrant encore le sol : l'écarter vers le haut ne crée
/// pas d'énergie, la hauteur gagnée est prise sur sa vitesse.
#[test]
fn pushing_an_overlap_apart_creates_no_energy() {
    let (mut simulation, id) = one(DVec3::new(0.0, 0.0, 0.18), DVec3::Z, cube(0.0));
    simulation
        .add_static(Position(DVec3::ZERO), floor(0.0))
        .unwrap();
    let b = run(&mut simulation, 1);
    let state = simulation.body(id).unwrap();
    assert!((state.position().0.z - 0.2).abs() <= 1e-6, "resté enfoncé");
    // `m g × 1,2 cm` environ, avant la correction : 1,2 J.
    assert!(b.total.abs() <= 1e-9, "{b:?}");
    assert!(state.velocity().0.z > 0.0);
}
