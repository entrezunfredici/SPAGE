//! Aperçu des appuis d'un pas, sans avancer la simulation (`preview_support`).

use std::sync::Arc;

use engine_core::quantities::{Acceleration, Mass, Position, Time, Velocity};
use engine_core::{BodyId, Collider, ContactImpulse, Cuboid, DVec3, Particle, Simulation};
use physics_dynamics::UniformGravity;

const H: f64 = 1.0 / 120.0;
const G: f64 = engine_core::EARTH_GRAVITY;
const SIDE: f64 = 0.4;
const MASS: f64 = 10.0;

fn cube() -> Collider {
    Collider::new(
        Arc::new(Cuboid::new(DVec3::splat(SIDE / 2.0)).unwrap()),
        0.0,
    )
    .unwrap()
}

fn particle(z: f64) -> Particle {
    Particle::new(
        Position(DVec3::new(0.0, 0.0, z)),
        Velocity(DVec3::ZERO),
        Mass(MASS),
    )
    .unwrap()
}

fn gravity() -> Box<dyn engine_core::ForceModel> {
    Box::new(UniformGravity::new(Acceleration(DVec3::new(0.0, 0.0, -G))).unwrap())
}

/// Deux cubes de 10 kg empilés au contact, sans sol : `(simulation, bas, haut)`.
fn stack() -> (Simulation, BodyId, BodyId) {
    let mut simulation = Simulation::new(particle(5.0), Vec::new(), Time(H)).unwrap();
    let low = simulation.bodies().next().unwrap();
    simulation.set_collider(low, cube()).unwrap();
    simulation.add_field(gravity()).unwrap();
    let high = simulation
        .add_body(particle(5.0 + SIDE), Vec::new())
        .unwrap();
    simulation.set_collider(high, cube()).unwrap();
    (simulation, low, high)
}

/// Impulsion verticale reçue par `body` de `other` (appui, hors choc).
fn vertical(impulses: &[ContactImpulse], body: BodyId, other: BodyId) -> f64 {
    impulses
        .iter()
        .filter(|c| c.body == body && c.other.0 == other && !c.impact)
        .map(|c| c.impulse.z)
        .sum()
}

#[test]
fn a_held_body_receives_the_weight_of_the_one_resting_on_it() {
    let (simulation, low, high) = stack();
    let preview = simulation.preview_support(&[low]).unwrap();
    // Le cube du haut s'appuie sur le bas tenu : `m g h` vers le bas sur le bas.
    let on_low = vertical(&preview, low, high);
    assert!(
        (on_low + MASS * G * H).abs() <= 1e-3 * MASS * G * H,
        "{on_low} contre {}",
        -MASS * G * H
    );
    // Sans être tenus, les deux cubes tombent ensemble : aucun appui.
    let free = simulation.preview_support(&[]).unwrap();
    assert!(vertical(&free, low, high).abs() <= 1e-6 * MASS * G * H);
}

#[test]
fn the_preview_equals_the_real_step_when_the_held_body_is_really_fixed() {
    let (simulation, low, high) = stack();
    let preview = vertical(&simulation.preview_support(&[low]).unwrap(), low, high);
    // Même pile, mais le cube du bas est vraiment fixe : un vrai pas, mêmes appuis.
    let mut fixed = Simulation::new(particle(5.0 + SIDE), Vec::new(), Time(H)).unwrap();
    let top = fixed.bodies().next().unwrap();
    fixed.set_collider(top, cube()).unwrap();
    fixed.add_field(gravity()).unwrap();
    let base = fixed
        .add_static(Position(DVec3::new(0.0, 0.0, 5.0)), cube())
        .unwrap();
    fixed.advance().unwrap();
    let real = vertical(fixed.contact_impulses(), base, top);
    assert_eq!(preview.to_bits(), real.to_bits(), "{preview} contre {real}");
}

#[test]
fn the_preview_changes_nothing() {
    let (mut simulation, low, high) = stack();
    simulation.advance().unwrap();
    let state = |s: &Simulation| {
        [low, high].map(|id| {
            let p = s.body(id).unwrap();
            [p.position().0, p.velocity().0].map(|v| v.to_array().map(f64::to_bits))
        })
    };
    let (step, before) = (simulation.step(), state(&simulation));
    let kept = simulation.contact_impulses().len();
    for _ in 0..3 {
        simulation.preview_support(&[low]).unwrap();
    }
    assert_eq!(simulation.step(), step);
    assert_eq!(state(&simulation), before);
    assert_eq!(simulation.contact_impulses().len(), kept);
    // Le vrai pas suivant donne le même résultat qu'avec ou sans aperçu.
    let (mut reference, ..) = stack();
    reference.advance().unwrap();
    reference.advance().unwrap();
    simulation.advance().unwrap();
    assert_eq!(state(&simulation), state(&reference));
}

/// Un corps tenu **et endormi** n'est compté qu'une fois comme obstacle : l'aperçu
/// donne les mêmes appuis, au bit près, que si le corps tenu était éveillé.
#[test]
fn a_held_sleeping_body_is_one_obstacle_only() {
    let scene = |sleeping: bool| {
        let mut simulation = Simulation::new(particle(SIDE / 2.0), Vec::new(), Time(H)).unwrap();
        let low = simulation.bodies().next().unwrap();
        simulation.set_collider(low, cube()).unwrap();
        simulation.add_field(gravity()).unwrap();
        let ground = Collider::new(
            Arc::new(Cuboid::new(DVec3::new(5.0, 5.0, 0.5)).unwrap()),
            0.0,
        )
        .unwrap();
        simulation
            .add_static(Position(DVec3::new(0.0, 0.0, -0.5)), ground)
            .unwrap();
        simulation.use_sleeping();
        for _ in 0..240 {
            simulation.advance().unwrap();
        }
        assert!(simulation.is_asleep(low), "le cube du bas ne dort pas");
        let z = simulation.body(low).unwrap().position().0.z;
        let high = simulation.add_body(particle(z + SIDE), Vec::new()).unwrap();
        simulation.set_collider(high, cube()).unwrap();
        if !sleeping {
            simulation.stop_sleeping();
        }
        let preview = simulation.preview_support(&[low]).unwrap();
        let on_high = vertical(&preview, high, low);
        let count = preview
            .iter()
            .filter(|c| c.body == high && c.other.0 == low)
            .count();
        (on_high.to_bits(), count)
    };
    let (asleep, awake) = (scene(true), scene(false));
    assert_eq!(asleep, awake);
    assert!(
        f64::from_bits(awake.0) > 0.0,
        "le cube du haut ne s'appuie pas"
    );
}

/// Un endormi qu'un vrai pas réveillerait n'est pas un obstacle fixe dans l'aperçu :
/// la boîte `S`, endormie sur le corps tenu `H`, est heurtée par `F` pendant le pas ;
/// elle transmet le choc à `H`, comme dans un vrai pas où `H` serait fixe.
#[test]
fn a_sleeper_that_the_step_would_wake_moves_in_the_preview() {
    let floor = || {
        Collider::new(
            Arc::new(Cuboid::new(DVec3::new(5.0, 5.0, 0.5)).unwrap()),
            0.0,
        )
        .unwrap()
    };
    // Vitesse de `F` : il franchit son écart de 1 mm pendant le pas.
    let hit = Velocity(DVec3::new(0.0, 0.0, -1.0));
    let falling =
        |z: f64| Particle::new(Position(DVec3::new(0.0, 0.0, z)), hit, Mass(MASS)).unwrap();
    // Aperçu : `H` mobile, tenu, endormi avec `S`.
    let mut simulation = Simulation::new(particle(SIDE / 2.0), Vec::new(), Time(H)).unwrap();
    let held = simulation.bodies().next().unwrap();
    simulation.set_collider(held, cube()).unwrap();
    simulation.add_field(gravity()).unwrap();
    simulation
        .add_static(Position(DVec3::new(0.0, 0.0, -0.5)), floor())
        .unwrap();
    let sleeper = simulation
        .add_body(particle(1.5 * SIDE), Vec::new())
        .unwrap();
    simulation.set_collider(sleeper, cube()).unwrap();
    simulation.use_sleeping();
    for _ in 0..240 {
        simulation.advance().unwrap();
    }
    assert!(simulation.is_asleep(held) && simulation.is_asleep(sleeper));
    let top = simulation.body(sleeper).unwrap().position().0.z;
    let base = simulation.body(held).unwrap().position().0.z;
    let striker = simulation
        .add_body(falling(top + SIDE + 1e-3), Vec::new())
        .unwrap();
    simulation.set_collider(striker, cube()).unwrap();
    let preview = simulation.preview_support(&[held]).unwrap();
    let previewed: f64 = preview
        .iter()
        .filter(|c| c.body == held && c.other.0 == sleeper)
        .map(|c| c.impulse.z)
        .sum();
    // Référence : `H` vraiment fixe, même scène.
    let mut fixed = Simulation::new(particle(top), Vec::new(), Time(H)).unwrap();
    let resting = fixed.bodies().next().unwrap();
    fixed.set_collider(resting, cube()).unwrap();
    fixed.add_field(gravity()).unwrap();
    let pillar = fixed
        .add_static(Position(DVec3::new(0.0, 0.0, base)), cube())
        .unwrap();
    fixed.use_sleeping();
    for _ in 0..240 {
        fixed.advance().unwrap();
    }
    assert!(fixed.is_asleep(resting));
    let top = fixed.body(resting).unwrap().position().0.z;
    let other = fixed
        .add_body(falling(top + SIDE + 1e-3), Vec::new())
        .unwrap();
    fixed.set_collider(other, cube()).unwrap();
    fixed.advance().unwrap();
    let real: f64 = fixed
        .contact_impulses()
        .iter()
        .filter(|c| c.body == pillar && c.other.0 == resting)
        .map(|c| c.impulse.z)
        .sum();
    // Le choc de `F` (≈ m v) s'ajoute au poids de `S` (m g h).
    assert!(real < -2.0 * MASS * G * H, "choc non transmis : {real}");
    assert!(
        (previewed - real).abs() <= 1e-6 * real.abs(),
        "{previewed} contre {real} N·s"
    );
}

/// Le départ à chaud de l'aperçu (impulsions du pas précédent) ne change pas son
/// résultat au-delà de la tolérance du solveur : une pile qui reposait sur un sol
/// retiré depuis (mémoire pleine d'appuis devenus faux) donne le même aperçu
/// qu'une pile identique sans mémoire.
#[test]
fn the_warm_start_does_not_change_the_preview() {
    let (mut simulation, low, high) = stack();
    let floor = Collider::new(
        Arc::new(Cuboid::new(DVec3::new(5.0, 5.0, 0.5)).unwrap()),
        0.0,
    )
    .unwrap();
    let ground = simulation
        .add_static(
            Position(DVec3::new(0.0, 0.0, 5.0 - SIDE / 2.0 - 0.5)),
            floor,
        )
        .unwrap();
    for _ in 0..60 {
        simulation.advance().unwrap();
    }
    // Coup vers le bas sur le cube du haut : la mémoire retient un appui bien plus
    // grand que son poids (1,6 fois), et inégal entre les quatre points. Un coup plus
    // fort serait un choc, qui n'entre pas dans la mémoire.
    simulation
        .apply_impulse(high, DVec3::new(0.0, 0.0, -0.5))
        .unwrap();
    simulation.advance().unwrap();
    let remembered = vertical(simulation.contact_impulses(), low, high);
    assert!(
        remembered < -1.5 * MASS * G * H,
        "appui retenu : {remembered}"
    );
    simulation.remove_body(ground);
    let warm = vertical(&simulation.preview_support(&[low]).unwrap(), low, high);
    // Même état, mémoire vide.
    let (mut cold, cold_low, cold_high) = stack();
    for (from, to) in [(low, cold_low), (high, cold_high)] {
        let body = simulation.body(from).unwrap();
        cold.set_position(to, body.position()).unwrap();
        let push = (body.velocity().0 - cold.body(to).unwrap().velocity().0) * MASS;
        cold.apply_impulse(to, push).unwrap();
        let spin = simulation.rotation(from).unwrap();
        cold.set_rotation(to, spin.orientation, spin.angular_velocity)
            .unwrap();
    }
    let cold = vertical(
        &cold.preview_support(&[cold_low]).unwrap(),
        cold_low,
        cold_high,
    );
    assert!(
        (warm - cold).abs() <= 1e-9 * MASS * G * H,
        "{warm} contre {cold} N·s"
    );
}
