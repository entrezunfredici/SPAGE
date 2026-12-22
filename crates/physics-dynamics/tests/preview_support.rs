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
