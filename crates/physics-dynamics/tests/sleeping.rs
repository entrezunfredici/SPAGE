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

/// État observable complet, au bit près : corps, rotations, sommeil, compteur,
/// impulsions et rapport des contacts.
fn fingerprint(simulation: &Simulation, ids: &[BodyId]) -> Vec<u64> {
    let mut bits = vec![simulation.step(), simulation.sleeping_bodies() as u64];
    for &id in ids {
        let body = simulation.body(id).unwrap();
        let spin = simulation.rotation(id).unwrap();
        let vectors = [body.position().0, body.velocity().0, spin.angular_velocity];
        bits.extend(vectors.iter().flat_map(|v| v.to_array().map(f64::to_bits)));
        bits.extend(spin.orientation.to_array().map(f64::to_bits));
        bits.push(u64::from(simulation.is_asleep(id)));
    }
    for contact in simulation.contact_impulses() {
        bits.extend(contact.impulse.to_array().map(f64::to_bits));
    }
    bits.push(simulation.contact_report().unconverged_steps);
    bits
}

/// Sauvegarder, réveiller la pile endormie et avancer, restaurer, puis rejouer :
/// même état au bit près que sans l'écart, sommeil et mémoire des contacts compris.
#[test]
fn a_checkpoint_restores_sleep_and_contact_memory_bit_for_bit() {
    let (mut reference, ids) = world(true, &stack());
    run(&mut reference, 240);
    assert_eq!(reference.sleeping_bodies(), 3, "la pile ne dort pas");
    let (mut simulation, _) = world(true, &stack());
    run(&mut simulation, 240);
    let checkpoint = simulation.checkpoint();
    // Écart : une poussée réveille la pile, qui avance de quelques pas.
    simulation.apply_impulse(ids[2], DVec3::X * 5.0).unwrap();
    run(&mut simulation, 10);
    assert_eq!(simulation.sleeping_bodies(), 0);
    simulation.restore_checkpoint(&checkpoint).unwrap();
    assert_eq!(
        fingerprint(&simulation, &ids),
        fingerprint(&reference, &ids)
    );
    run(&mut reference, 120);
    run(&mut simulation, 120);
    assert_eq!(
        fingerprint(&simulation, &ids),
        fingerprint(&reference, &ids)
    );
    // Après un changement de configuration, la sauvegarde est refusée sans effet.
    let before = fingerprint(&simulation, &ids);
    add(
        &mut simulation,
        DVec3::new(5.0, 0.0, SIDE / 2.0),
        DVec3::ZERO,
    );
    assert!(simulation.restore_checkpoint(&checkpoint).is_err());
    assert_eq!(fingerprint(&simulation, &ids), before);
}

/// Un instantané léger ne garde que le mouvement : la pile réveillée le reste
/// (limite documentée de `restore`, raison d'être du point de sauvegarde).
#[test]
fn a_snapshot_keeps_motion_only() {
    let (mut simulation, ids) = world(true, &stack());
    run(&mut simulation, 240);
    let snapshot = simulation.snapshot(ids.iter().copied());
    simulation.apply_impulse(ids[2], DVec3::X * 5.0).unwrap();
    run(&mut simulation, 10);
    simulation.restore(&snapshot);
    assert_eq!(simulation.sleeping_bodies(), 0);
}

/// Un pas qui échoue après avoir réveillé une pile la rendort telle quelle :
/// sommeil et mémoire des contacts compris, la suite est celle d'un calcul où le
/// pas raté n'a pas eu lieu.
#[test]
fn a_failing_step_puts_back_to_sleep_what_it_woke() {
    let (mut reference, ids) = world(true, &stack());
    run(&mut reference, 240);
    let (mut simulation, _) = world(true, &stack());
    run(&mut simulation, 240);
    assert_eq!(simulation.sleeping_bodies(), 3);
    let before = fingerprint(&simulation, &ids);
    // Corps si rapide que son choc sur la pile donne des valeurs non finies.
    let wild = add(
        &mut simulation,
        DVec3::new(0.0, 0.0, 3.0 * SIDE + 1.0),
        DVec3::new(0.0, 0.0, -1e200),
    );
    assert!(simulation.advance().is_err(), "le pas aurait dû échouer");
    assert_eq!(fingerprint(&simulation, &ids), before);
    simulation.remove_body(wild);
    run(&mut reference, 120);
    run(&mut simulation, 120);
    assert_eq!(
        fingerprint(&simulation, &ids),
        fingerprint(&reference, &ids)
    );
}

/// Cube qui ne peut pas dormir : il porte son propre modèle de force (nul).
fn add_restless(simulation: &mut Simulation, position: DVec3) -> BodyId {
    let none = UniformGravity::new(Acceleration(DVec3::ZERO)).unwrap();
    let id = simulation
        .add_body(particle(position, DVec3::ZERO), vec![Box::new(none)])
        .unwrap();
    simulation.set_collider(id, cube()).unwrap();
    id
}

/// Cubes empilés à ces étages, celui de l'étage `restless` ne pouvant pas
/// dormir. Retourne les cubes du bas vers le haut.
fn pile(mode: Option<bool>, levels: u32, restless: u32) -> (Simulation, Vec<BodyId>) {
    let at = |level: u32| DVec3::new(0.0, 0.0, SIDE * (0.5 + f64::from(level)));
    let calm: Vec<DVec3> = (0..levels).filter(|&l| l != restless).map(at).collect();
    let (mut simulation, calm_ids) = world(false, &calm);
    let other = add_restless(&mut simulation, at(restless));
    match mode {
        Some(true) => simulation.use_partial_sleeping(),
        Some(false) => simulation.use_sleeping(),
        None => {}
    }
    let mut ids = calm_ids;
    ids.insert(restless as usize, other);
    (simulation, ids)
}

#[test]
fn partial_sleep_freezes_the_pile_under_a_body_that_cannot_sleep() {
    let (mut whole, _) = pile(Some(false), 4, 3);
    let (mut partial, ids) = pile(Some(true), 4, 3);
    let (mut awake, others) = pile(None, 4, 3);
    run(&mut whole, 240);
    run(&mut partial, 240);
    run(&mut awake, 240);
    // Sans sommeil partiel, le cube du haut garde tout le tas éveillé.
    assert_eq!(whole.sleeping_bodies(), 0);
    assert_eq!(partial.sleeping_bodies(), 3);
    assert!(!partial.is_asleep(ids[3]));
    let before: Vec<DVec3> = ids.iter().map(|&id| position(&partial, id)).collect();
    run(&mut partial, 600);
    run(&mut awake, 600);
    assert_eq!(partial.sleeping_bodies(), 3, "réveillé sans raison");
    for (k, (&id, &was)) in ids.iter().zip(&before).enumerate() {
        if k < 3 {
            assert_eq!(position(&partial, id), was);
        }
        let reference = position(&awake, others[k]);
        assert!((position(&partial, id) - reference).length() <= 2e-3, "{k}");
    }
    // Le sol porte toujours les quatre cubes, le cube éveillé compris.
    let weight = 40.0 * G * H;
    let on_floor: f64 = partial
        .contact_impulses()
        .iter()
        .filter(|contact| !ids.contains(&contact.body))
        .map(|contact| -contact.impulse.z)
        .sum();
    assert!((on_floor - weight).abs() <= 0.02 * weight, "{on_floor}");
    // Le cube éveillé reste porté par celui du dessous, endormi.
    let net = support(&partial, ids[3]);
    assert!((net - 10.0 * G * H).abs() <= 0.02 * weight, "{net}");
}

#[test]
fn a_heavier_load_wakes_the_frozen_part() {
    let (mut simulation, ids) = pile(Some(true), 4, 3);
    run(&mut simulation, 240);
    assert_eq!(simulation.sleeping_bodies(), 3);
    // Un cube posé doucement, 2 cm au-dessus de celui qui ne dort pas.
    add(
        &mut simulation,
        DVec3::new(0.0, 0.0, SIDE * 4.5 + 0.02),
        DVec3::ZERO,
    );
    let mut woke = false;
    for _ in 0..60 {
        simulation.advance().unwrap();
        woke |= !simulation.is_asleep(ids[0]);
    }
    assert!(woke, "la charge a doublé sans réveil");
}

#[test]
fn removing_the_body_on_top_wakes_the_frozen_part() {
    let (mut simulation, ids) = pile(Some(true), 4, 3);
    run(&mut simulation, 240);
    assert_eq!(simulation.sleeping_bodies(), 3);
    assert!(simulation.remove_body(ids[3]));
    assert_eq!(simulation.sleeping_bodies(), 0);
}

#[test]
fn nothing_freezes_above_a_support_that_cannot_sleep() {
    let (mut simulation, _) = pile(Some(true), 3, 0);
    // Pas même un pas : sans appui endormi, le cube éveillé ne porterait plus
    // rien (le contrôle de charge rattraperait l'erreur au pas suivant).
    for _ in 0..360 {
        simulation.advance().unwrap();
        assert_eq!(simulation.sleeping_bodies(), 0);
    }
}

#[test]
fn without_a_restless_body_partial_sleep_changes_nothing() {
    let (mut whole, ids) = world(true, &stack());
    let (mut partial, _) = world(false, &stack());
    partial.use_partial_sleeping();
    run(&mut whole, 400);
    run(&mut partial, 400);
    assert_eq!(partial.sleeping_bodies(), 3);
    assert_eq!(fingerprint(&whole, &ids), fingerprint(&partial, &ids));
}

/// Cube de `mass` kg posé, poussé de côté par un cube de 10 kg à la force de `push` N.
/// Retourne s'il dort à la fin, et de combien il a bougé.
fn leaned_on(mass: f64, push: f64, light: bool) -> (bool, f64) {
    let start = DVec3::new(0.0, 0.0, SIDE / 2.0);
    let beside = start - DVec3::X * (SIDE + 0.001);
    let (mut simulation, ids) = world(true, &[beside, DVec3::new(9.0, 0.0, SIDE / 2.0)]);
    let heavy = Particle::new(Position(start), Velocity(DVec3::ZERO), Mass(mass)).unwrap();
    let heavy = simulation.add_body(heavy, Vec::new()).unwrap();
    simulation.set_collider(heavy, cube()).unwrap();
    if light {
        simulation.set_light_touch(ids[0], Some(100.0)).unwrap();
    }
    for _ in 0..360 {
        simulation
            .apply_impulse(ids[0], DVec3::X * push * H)
            .unwrap();
        simulation.advance().unwrap();
    }
    let moved = position(&simulation, heavy).x;
    (simulation.is_asleep(heavy), moved)
}

#[test]
fn a_light_touch_lets_only_a_far_heavier_body_sleep() {
    // 2 t : 1 % du poids fait 196 N.
    let (slept, moved) = leaned_on(2000.0, 90.0, true);
    assert!(slept && moved.abs() < 1e-3, "{moved}");
    // Même corps, contact ordinaire : il reste éveillé.
    assert!(!leaned_on(2000.0, 90.0, false).0);
    // 100 kg : éveillé, et poussé pour de bon au-delà du frottement.
    assert!(!leaned_on(100.0, 90.0, true).0);
    let (_, moved) = leaned_on(10.0, 150.0, true);
    assert!(moved > 0.5, "{moved}");
    // Plus fort que déclaré : le corps se réveille.
    assert!(!leaned_on(2000.0, 400.0, true).0);
}

#[test]
fn a_light_touch_still_wakes_what_it_strikes_hard() {
    // 100 kg·m/s sur 5 t : 2 cm/s possibles. À 1 m/s, dix fois moins.
    for (speed, wakes) in [(10.0, true), (1.0, false)] {
        let start = DVec3::new(0.0, 0.0, SIDE / 2.0);
        let (mut simulation, ids) = world(true, &[start - DVec3::X * 4.0]);
        let heavy = Particle::new(Position(start), Velocity(DVec3::ZERO), Mass(5000.0)).unwrap();
        let heavy = simulation.add_body(heavy, Vec::new()).unwrap();
        simulation.set_collider(heavy, cube()).unwrap();
        simulation.set_light_touch(ids[0], Some(100.0)).unwrap();
        run(&mut simulation, 120);
        assert!(simulation.is_asleep(heavy));
        let thrown = start - DVec3::X * (SIDE + 0.02) + DVec3::Z * 0.05;
        simulation.set_position(ids[0], Position(thrown)).unwrap();
        simulation
            .apply_impulse(ids[0], DVec3::X * 10.0 * speed)
            .unwrap();
        let mut woke = false;
        for _ in 0..10 {
            simulation.advance().unwrap();
            woke |= !simulation.is_asleep(heavy);
        }
        assert_eq!(woke, wakes, "{speed} m/s");
    }
}
