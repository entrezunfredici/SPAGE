//! Contacts rapides : moins précis que le calcul par défaut, mais jamais d'énergie
//! créée, et le même comportement d'ensemble.

use std::sync::Arc;

use engine_core::quantities::{Acceleration, Mass, Position, Time, Velocity};
use engine_core::{BodyId, Collider, Cuboid, DQuat, DVec3, Particle, Plane, Simulation, Sphere};
use physics_dynamics::UniformGravity;

const H: f64 = 1.0 / 120.0;
const G: f64 = engine_core::EARTH_GRAVITY;

fn particle(position: DVec3, velocity: DVec3, mass: f64) -> Particle {
    Particle::new(Position(position), Velocity(velocity), Mass(mass)).unwrap()
}

/// Pavé de demi-côtés `half`, rebond `bounce`, frottement 0,5.
fn slab(half: DVec3, bounce: f64) -> Collider {
    Collider::new(Arc::new(Cuboid::new(half).unwrap()), bounce)
        .unwrap()
        .with_friction(0.5)
        .unwrap()
}

/// Un corps par élément de `bodies` (centre, collisionneur, masse), un sol en
/// `z = 0`, et la pesanteur `gravity`.
fn world(bodies: &[(DVec3, Collider, f64)], gravity: DVec3) -> (Simulation, Vec<BodyId>) {
    let (at, _, mass) = &bodies[0];
    let first = particle(*at, DVec3::ZERO, *mass);
    let mut simulation = Simulation::new(first, Vec::new(), Time(H)).unwrap();
    for (at, _, mass) in &bodies[1..] {
        let body = particle(*at, DVec3::ZERO, *mass);
        simulation.add_body(body, Vec::new()).unwrap();
    }
    let ids: Vec<BodyId> = simulation.bodies().collect();
    for (&id, (_, collider, _)) in ids.iter().zip(bodies) {
        simulation.set_collider(id, collider.clone()).unwrap();
    }
    let field = UniformGravity::new(Acceleration(gravity)).unwrap();
    simulation.add_field(Box::new(field)).unwrap();
    let floor = Collider::new(Arc::new(Plane::new(DVec3::Z).unwrap()), 1.0)
        .unwrap()
        .with_friction(0.5)
        .unwrap();
    simulation.add_static(Position(DVec3::ZERO), floor).unwrap();
    simulation.track_energy();
    (simulation, ids)
}

fn position(simulation: &Simulation, id: BodyId) -> DVec3 {
    simulation.body(id).unwrap().position().0
}

const DOWN: DVec3 = DVec3::new(0.0, 0.0, -G);

/// 36 cubes de 50 cm lâchés en couches décalées, de masses allant de 1 à `ratio`.
fn heap(shift: f64, ratio: f64) -> Vec<(DVec3, Collider, f64)> {
    (0..36)
        .map(|k| {
            let (layer, row, column) = (k / 9, k / 3 % 3, k % 3);
            let lean = shift + 0.07 * f64::from(layer);
            let at = DVec3::new(
                0.55 * f64::from(column) + lean,
                0.55 * f64::from(row) - lean,
                0.4 + 0.7 * f64::from(layer),
            );
            let mass = 3.0 * ratio.powf([0.0, 0.67, 1.0, 0.33][(k % 4) as usize]);
            (at, slab(DVec3::splat(0.25), 0.2), mass)
        })
        .collect()
}

/// Hauteur moyenne du tas posé : quatre couches entières.
const SETTLED: f64 = 1.0;

fn mean_height(simulation: &Simulation, ids: &[BodyId]) -> f64 {
    ids.iter()
        .map(|&id| position(simulation, id).z)
        .sum::<f64>()
        / ids.len() as f64
}

#[test]
fn no_step_creates_energy_and_heaps_settle() {
    for draw in 0..3 {
        let bodies = heap(0.01 * f64::from(draw), 30.0);
        let start: f64 = bodies.iter().map(|(at, _, mass)| mass * G * at.z).sum();
        let (mut simulation, ids) = world(&bodies, DOWN);
        simulation.use_fast_contacts(1, 31.0);
        for step in 0..360 {
            simulation.advance().unwrap();
            let gain = simulation.step_energy_balance().total;
            assert!(
                gain <= 1e-9 * start,
                "pas {step} : {gain} J créés sur {start}"
            );
        }
        let height = mean_height(&simulation, &ids);
        assert!(
            (height - SETTLED).abs() <= 2e-3,
            "hauteur moyenne {height} m"
        );
    }
}

/// 8 blocs restent rapides ; à 25, des pas doivent être refaits pour que le poids soit
/// juste.
#[test]
fn a_resting_stack_weighs_its_weight_and_stays() {
    let half = DVec3::new(0.3, 0.3, 0.2);
    for count in [8, 25] {
        let bodies: Vec<_> = (0..count)
            .map(|k| {
                let at = DVec3::Z * (0.2 + 0.4 * f64::from(k));
                (at, slab(half, 0.0), 100.0)
            })
            .collect();
        let (mut simulation, ids) = world(&bodies, DOWN);
        simulation.use_fast_contacts(1, 30.0);
        for step in 0..360 {
            simulation.advance().unwrap();
            if step < 60 {
                continue;
            }
            let impulses = simulation.contact_impulses().iter();
            let carried: f64 = impulses
                .filter(|c| c.body == ids[0] && !ids.contains(&c.other.0))
                .map(|c| c.impulse.z)
                .sum();
            let weight = 100.0 * f64::from(count) * G * H;
            assert!(
                (carried - weight).abs() <= 1e-2 * weight,
                "{count} blocs, pas {step} : {carried} N·s au lieu de {weight}"
            );
        }
        for (&id, (at, _, _)) in ids.iter().zip(&bodies) {
            let moved = (position(&simulation, id) - *at).length();
            assert!(moved <= 1e-2, "{count} blocs : déplacé de {moved} m");
        }
    }
}

#[test]
fn friction_holds_and_slips_at_the_same_slope() {
    // Pente de tangente 0,4 puis 0,6 pour un frottement de 0,5 : la pesanteur penche.
    for (slope, slides) in [(0.4_f64, false), (0.6, true)] {
        let angle = slope.atan();
        let gravity = G * DVec3::new(angle.sin(), 0.0, -angle.cos());
        let block = (DVec3::Z * 0.1, slab(DVec3::new(0.5, 0.5, 0.1), 0.0), 50.0);
        let (mut simulation, ids) = world(&[block], gravity);
        simulation.use_fast_contacts(1, 31.0);
        for _ in 0..120 {
            simulation.advance().unwrap();
        }
        let slid = position(&simulation, ids[0]).x;
        let expected = if slides {
            0.5 * G * (angle.sin() - 0.5 * angle.cos())
        } else {
            0.0
        };
        assert!(
            (slid - expected).abs() <= 0.02 * expected.max(0.05),
            "pente {slope} : {slid} m au lieu de {expected} m"
        );
    }
}

#[test]
fn an_unbalanced_body_still_falls() {
    // Une planche posée sur un plot, centre de masse 10 cm au-delà du bord, et un
    // cube en équilibre instable, penché sur une arête.
    let bodies = [
        (DVec3::Z * 0.5, slab(DVec3::splat(0.5), 0.0), 1000.0),
        (
            DVec3::new(0.6, 0.0, 1.05),
            slab(DVec3::new(0.8, 0.2, 0.05), 0.0),
            20.0,
        ),
        (
            DVec3::new(5.0, 0.0, 0.5_f64.sqrt() + 1e-4),
            slab(DVec3::splat(0.5), 0.0),
            100.0,
        ),
    ];
    let (mut simulation, ids) = world(&bodies, DOWN);
    let lean = DQuat::from_rotation_y(0.02 + std::f64::consts::FRAC_PI_4);
    simulation.set_rotation(ids[2], lean, DVec3::ZERO).unwrap();
    simulation.use_fast_contacts(1, 31.0);
    for _ in 0..360 {
        simulation.advance().unwrap();
        assert!(simulation.step_energy_balance().total <= 1e-6);
    }
    let (plank, cube) = (position(&simulation, ids[1]), position(&simulation, ids[2]));
    assert!(plank.z < 0.9, "la planche tient en l'air : {plank}");
    assert!((cube.z - 0.5).abs() < 0.01, "le cube reste penché : {cube}");
}

#[test]
fn a_ball_bounces_no_higher_and_almost_as_high() {
    // Rebond de 0,8 : la vitesse est multipliée par 0,8, la hauteur par 0,64.
    let ball = Collider::new(Arc::new(Sphere::new(0.1).unwrap()), 0.8).unwrap();
    let (mut simulation, ids) = world(&[(DVec3::Z * 1.1, ball, 2.0)], DOWN);
    simulation.use_fast_contacts(1, 31.0);
    let (mut hit, mut top) = (false, 0.0_f64);
    for _ in 0..110 {
        simulation.advance().unwrap();
        hit |= simulation.contact_impulses().iter().any(|c| c.impact);
        if hit {
            top = top.max(position(&simulation, ids[0]).z - 0.1);
        }
    }
    assert!((0.60..=0.645).contains(&top), "remontée à {top} m");
}

#[test]
fn few_bodies_or_a_stopped_option_change_nothing() {
    let play = |ratio: f64, option: &dyn Fn(&mut Simulation)| {
        let (mut simulation, ids) = world(&heap(0.0, ratio), DOWN);
        simulation.use_interactive_contacts(150);
        option(&mut simulation);
        for _ in 0..60 {
            simulation.advance().unwrap();
        }
        ids.iter()
            .map(|&id| position(&simulation, id))
            .collect::<Vec<_>>()
    };
    let exact = play(30.0, &|_| ());
    assert_eq!(exact, play(30.0, &|s| s.use_fast_contacts(37, 31.0)));
    assert_eq!(
        exact,
        play(30.0, &|s| {
            s.use_fast_contacts(1, 31.0);
            s.stop_fast_contacts();
        })
    );
    assert_ne!(exact, play(30.0, &|s| s.use_fast_contacts(36, 31.0)));
}

/// Un cube de 3 t sur un cube de 3 kg : le calcul rapide seul finit par chasser le
/// petit, et le tas s'écroule.
#[test]
fn a_heap_of_very_uneven_masses_keeps_standing() {
    let (mut simulation, ids) = world(&heap(0.0, 1000.0), DOWN);
    simulation.use_interactive_contacts(150);
    simulation.use_fast_contacts(1, 30.0);
    for _ in 0..180 {
        simulation.advance().unwrap();
    }
    let height = mean_height(&simulation, &ids);
    assert!(
        (height - SETTLED).abs() <= 2e-3,
        "hauteur moyenne {height} m"
    );
}
