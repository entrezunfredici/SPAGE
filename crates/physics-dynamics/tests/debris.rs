//! Débris : ils subissent le reste de la scène sans agir sur lui.

use std::sync::Arc;

use engine_core::quantities::{Acceleration, Mass, Position, Time, Velocity};
use engine_core::{BodyId, Collider, Cuboid, DVec3, Particle, Plane, Simulation};
use physics_dynamics::UniformGravity;

const H: f64 = 1.0 / 120.0;
const G: f64 = engine_core::EARTH_GRAVITY;
/// Côté d'un gros cube (500 kg) et d'un éclat (5 kg), en m.
const BIG: f64 = 0.6;
const SMALL: f64 = 0.12;

fn particle(position: DVec3, velocity: DVec3, mass: f64) -> Particle {
    Particle::new(Position(position), Velocity(velocity), Mass(mass)).unwrap()
}

fn cube(side: f64) -> Collider {
    Collider::new(
        Arc::new(Cuboid::new(DVec3::splat(side / 2.0)).unwrap()),
        0.2,
    )
    .unwrap()
    .with_friction(0.5)
    .unwrap()
}

fn add(simulation: &mut Simulation, at: DVec3, velocity: DVec3, big: bool) -> BodyId {
    let (side, mass) = if big { (BIG, 500.0) } else { (SMALL, 5.0) };
    let id = simulation
        .add_body(particle(at, velocity, mass), Vec::new())
        .unwrap();
    simulation.set_collider(id, cube(side)).unwrap();
    id
}

/// Sol, gravité, et un gros cube posé à l'origine.
fn world() -> (Simulation, BodyId) {
    let at = DVec3::new(0.0, 0.0, BIG / 2.0);
    let mut simulation =
        Simulation::new(particle(at, DVec3::ZERO, 500.0), Vec::new(), Time(H)).unwrap();
    simulation.use_interactive_contacts(150);
    let block = simulation.bodies().next().unwrap();
    simulation.set_collider(block, cube(BIG)).unwrap();
    let field = Acceleration(DVec3::new(0.0, 0.0, -G));
    simulation
        .add_field(Box::new(UniformGravity::new(field).unwrap()))
        .unwrap();
    let floor = Collider::new(Arc::new(Plane::new(DVec3::Z).unwrap()), 0.2)
        .unwrap()
        .with_friction(0.5)
        .unwrap();
    simulation.add_static(Position(DVec3::ZERO), floor).unwrap();
    (simulation, block)
}

fn position(simulation: &Simulation, id: BodyId) -> DVec3 {
    simulation.body(id).unwrap().position().0
}

fn speed(simulation: &Simulation, id: BodyId) -> f64 {
    simulation.body(id).unwrap().velocity().0.length()
}

fn bits(simulation: &Simulation, id: BodyId) -> Vec<u64> {
    let body = simulation.body(id).unwrap();
    let turn = simulation.rotation(id).unwrap();
    let mut values = body.position().0.to_array().to_vec();
    values.extend(body.velocity().0.to_array());
    values.extend(turn.orientation.to_array());
    values.extend(turn.angular_velocity.to_array());
    values.into_iter().map(f64::to_bits).collect()
}

/// Un second gros cube percute le premier ; avec des éclats sur leur chemin, leur
/// trajectoire reste la même au bit près.
#[test]
fn the_other_bodies_move_exactly_as_without_debris() {
    let play = |shards: i32| {
        let (mut simulation, block) = world();
        let from = DVec3::new(-2.0, 0.1, BIG / 2.0 + 0.05);
        let ram = add(&mut simulation, from, DVec3::X * 6.0, true);
        for i in 0..shards {
            let at = DVec3::new(-1.0 + 0.3 * f64::from(i), 0.0, 0.8);
            let shard = add(&mut simulation, at, DVec3::ZERO, false);
            simulation.set_debris(shard).unwrap();
        }
        for _ in 0..240 {
            simulation.advance().unwrap();
        }
        (bits(&simulation, block), bits(&simulation, ram))
    };
    assert_eq!(play(0), play(6));
}

/// Un éclat posé sur le sol et un autre sur le gros cube y restent, sans s'enfoncer,
/// puis cessent d'être calculés ; le départ du cube réveille celui qu'il porte.
#[test]
fn debris_come_to_rest_then_wake_when_their_support_leaves() {
    let (mut simulation, block) = world();
    let low = add(
        &mut simulation,
        DVec3::new(1.0, 0.0, 0.5),
        DVec3::ZERO,
        false,
    );
    let high = add(
        &mut simulation,
        DVec3::new(0.0, 0.0, 1.0),
        DVec3::ZERO,
        false,
    );
    for id in [low, high] {
        simulation.set_debris(id).unwrap();
        assert!(simulation.is_debris(id) && !simulation.is_asleep(id));
    }
    simulation.use_sleeping();
    for _ in 0..360 {
        simulation.advance().unwrap();
    }
    for (id, floor) in [(low, 0.0), (high, BIG)] {
        let height = position(&simulation, id).z - SMALL / 2.0 - floor;
        assert!(height.abs() < 1e-3, "{id:?} à {height} m de son appui");
        assert!(simulation.is_asleep(id));
        assert_eq!(speed(&simulation, id), 0.0);
    }
    assert!(simulation.is_asleep(block));
    simulation.remove_body(block);
    for _ in 0..120 {
        simulation.advance().unwrap();
    }
    let height = position(&simulation, high).z;
    assert!((height - SMALL / 2.0).abs() < 1e-3, "resté à {height} m");
}

/// Pris entre le sol et de gros cubes qui tombent en tournant, un éclat n'a pas de
/// place : le pas se termine quand même, l'éclat ne passe pas sous le sol et n'est
/// pas éjecté plus vite que deux fois ce qui le heurte.
#[test]
fn crushed_debris_neither_block_the_step_nor_shoot_out() {
    for draw in 0..12 {
        let (mut simulation, _) = world();
        let shift = 0.05 * f64::from(draw) - 0.3;
        let press = DVec3::new(1.0 + shift, 0.02, 1.2);
        let press = add(&mut simulation, press, DVec3::Z * -8.0, true);
        let at = DVec3::new(1.0, 0.0, SMALL / 2.0);
        let shard = add(&mut simulation, at, DVec3::ZERO, false);
        simulation.set_debris(shard).unwrap();
        let mut fastest = 0.0_f64;
        for _ in 0..240 {
            // Au point le plus rapide du gros cube, rotation comprise.
            let spin = simulation.rotation(press).unwrap().angular_velocity;
            fastest = fastest.max(speed(&simulation, press) + spin.length() * BIG);
            simulation.advance().unwrap();
            let (z, v) = (position(&simulation, shard).z, speed(&simulation, shard));
            assert!(z > 0.0, "départ {draw} : éclat à {z} m");
            assert!(
                v < 2.0 * fastest + 1.0,
                "départ {draw} : {v} m/s pour {fastest}"
            );
        }
    }
}

#[test]
fn a_checkpoint_restores_debris_bit_for_bit() {
    let (mut simulation, _) = world();
    let at = DVec3::new(0.25, 0.0, 1.2);
    let shard = add(&mut simulation, at, DVec3::X, false);
    simulation.set_debris(shard).unwrap();
    let run = |simulation: &mut Simulation| {
        for _ in 0..90 {
            simulation.advance().unwrap();
        }
        bits(simulation, shard)
    };
    run(&mut simulation);
    let saved = simulation.checkpoint();
    let first = run(&mut simulation);
    simulation.restore_checkpoint(&saved).unwrap();
    assert_eq!(first, run(&mut simulation));
}

#[test]
fn only_a_free_moving_body_with_a_shape_can_be_debris() {
    let (mut simulation, block) = world();
    let bare = simulation
        .add_body(particle(DVec3::Z * 5.0, DVec3::ZERO, 1.0), Vec::new())
        .unwrap();
    assert!(simulation.set_debris(bare).is_err());
    simulation.pin_to_world(block, DVec3::Z * 0.3).unwrap();
    assert!(simulation.set_debris(block).is_err());
}
