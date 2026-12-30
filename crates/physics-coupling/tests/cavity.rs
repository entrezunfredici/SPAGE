//! Volumes fermés : volume, poussées et fentes comparés à la géométrie exacte.

use std::sync::Arc;

use engine_core::{Cuboid, Cylinder, DQuat, DVec3, Shape};
use physics_coupling::{Cavity, Enclosure, Trace, Wall};
use physics_fluids::Panels;

fn wall(shape: &dyn Shape, position: DVec3, orientation: DQuat) -> Wall {
    let panels = Panels::new(shape).unwrap();
    let reach = DVec3::splat(panels.reach());
    Wall {
        panels: Arc::new(panels),
        position,
        orientation,
        low: position - reach,
        high: position + reach,
    }
}

/// Six plaques d'épaisseur `thick` autour d'un vide de dimensions `size` centré en `center`,
/// tournées ensemble de `turn` ; la dernière, le couvercle, est levée de `lift`.
fn chest(size: DVec3, thick: f64, center: DVec3, turn: DQuat, lift: f64) -> Vec<Wall> {
    let half = 0.5 * size;
    let mut walls = Vec::new();
    for axis in 0..3 {
        for sign in [-1.0, 1.0] {
            let mut plate = half + thick;
            plate[axis] = 0.5 * thick;
            let mut at = DVec3::ZERO;
            at[axis] = sign * (half[axis] + 0.5 * thick);
            if axis == 2 && sign > 0.0 {
                at.z += lift;
            }
            // Les murs s'arrêtent au fond et au couvercle.
            if axis < 2 {
                plate.z = half.z;
            }
            walls.push(wall(&Cuboid::new(plate).unwrap(), center + turn * at, turn));
        }
    }
    walls
}

fn closed(walls: &[Wall], side: f64, inside: DVec3) -> Cavity {
    match Enclosure::new(walls, None, side).trace(&[inside]) {
        Trace::Closed(cavity) => cavity,
        other => panic!("{other:?}"),
    }
}

fn push(cavity: &Cavity, rank: usize) -> DVec3 {
    (cavity.faces.iter())
        .filter(|f| f.wall == Some(rank))
        .map(|f| f.area)
        .sum()
}

#[test]
fn an_upright_chest_has_its_exact_volume_and_areas() {
    let size = DVec3::new(0.63, 0.5, 0.41);
    // De la plaque épaisse à la tôle bien plus mince qu'une maille.
    for thick in [0.1, 0.04, 0.01, 0.002] {
        for k in 0..5 {
            let center = DVec3::new(0.013, 0.021, 0.0077) * f64::from(k);
            let walls = chest(size, thick, center, DQuat::IDENTITY, 0.0);
            let cavity = closed(&walls, 0.04, center);
            let error = cavity.volume / size.element_product() - 1.0;
            let lid = push(&cavity, 5);
            let share = lid.z / (size.x * size.y) - 1.0;
            println!("{thick} m, départ {k} : volume {error:.1e}, couvercle {share:.1e}");
            assert!(error.abs() < 0.01 && share.abs() < 0.01);
            assert_eq!(cavity.leak(), 0.0);
            // Un tiers de liquide monte au tiers de la hauteur.
            let [low, high] = cavity.heights();
            let level = cavity.level(cavity.volume / 3.0);
            assert!((level - low - (high - low) / 3.0).abs() < 1e-9);
        }
    }
}

#[test]
fn a_tilted_chest_does_not_push_itself() {
    let size = DVec3::new(0.63, 0.5, 0.41);
    let turn = DQuat::from_rotation_z(0.6) * DQuat::from_rotation_x(0.35);
    for thick in [0.1, 0.01] {
        let walls = chest(size, thick, DVec3::ZERO, turn, 0.0);
        let cavity = closed(&walls, 0.03, DVec3::ZERO);
        let error = cavity.volume / size.element_product() - 1.0;
        let lid = push(&cavity, 5);
        let share = lid.length() / (size.x * size.y) - 1.0;
        println!("{thick} m : volume {error:.1e}, couvercle {share:.1e}");
        assert!(error.abs() < 0.03 && share.abs() < 0.05);
        assert!(lid.normalize().dot(turn * DVec3::Z) > 0.999);
        let total: DVec3 = cavity.faces.iter().map(|f| f.area).sum();
        let turned: DVec3 = cavity.faces.iter().map(|f| f.point.cross(f.area)).sum();
        assert!(total.length() < 1e-12 && turned.length() < 1e-12);
    }
}

#[test]
fn the_push_is_the_slope_of_the_volume() {
    let size = DVec3::new(0.4, 0.4, 0.5);
    let volume = |lift: f64| {
        let walls = chest(size, 0.05, DVec3::ZERO, DQuat::IDENTITY, lift);
        closed(&walls, 0.03, DVec3::ZERO)
    };
    // Un couvercle levé de moins d'une maille reste fermé, avec une fente.
    let (a, b) = (volume(0.004), volume(0.006));
    let slope = (b.volume - a.volume) / 0.002;
    let area = push(&a, 5).z;
    assert!((slope / area - 1.0).abs() < 0.01, "{slope} {area}");
    for (cavity, lift) in [(a, 0.004), (b, 0.006)] {
        let share = cavity.leak() / ((lift - 0.002) * 1.6) - 1.0;
        println!("fente de {lift} m : {share:.1e}");
        assert!(share.abs() < 0.1, "{}", cavity.leak());
    }
}

#[test]
fn a_round_piston_in_a_square_shaft_leaks_by_its_corners() {
    // Un disque ne ferme pas un puits carré : les coins sont plus larges qu'une maille.
    let mut walls = chest(
        DVec3::new(0.4, 0.4, 1.0),
        0.05,
        DVec3::ZERO,
        DQuat::IDENTITY,
        0.0,
    );
    walls.pop();
    let disc = Cylinder::new(0.05, 0.2).unwrap();
    walls.push(wall(&disc, DVec3::ZERO, DQuat::IDENTITY));
    let trace = Enclosure::new(&walls, None, 0.02).trace(&[DVec3::new(0.0, 0.0, -0.3)]);
    assert_eq!(trace, Trace::Open);
    // Un piston carré le ferme, avec 5 mm de jeu tout autour.
    walls.pop();
    let plate = Cuboid::new(DVec3::new(0.195, 0.195, 0.05)).unwrap();
    walls.push(wall(&plate, DVec3::ZERO, DQuat::IDENTITY));
    let cavity = closed(&walls, 0.02, DVec3::new(0.0, 0.0, -0.3));
    println!("volume {} fente {}", cavity.volume, cavity.leak());
    assert!((cavity.volume / (0.16 * 0.45) - 1.0).abs() < 0.02);
    assert!((cavity.leak() / (0.003 * 1.6) - 1.0).abs() < 0.1);
    assert!((push(&cavity, 5).z / 0.16 - 1.0).abs() < 0.03);
}

#[test]
fn openings_and_crushed_volumes_are_told() {
    let size = DVec3::splat(0.5);
    let mut walls = chest(size, 0.05, DVec3::ZERO, DQuat::IDENTITY, 0.0);
    let from = |walls: &[Wall]| {
        let spots: Vec<DVec3> = (walls[0].panels.spots())
            .map(|(x, n)| walls[0].position + x + 0.05 * n)
            .collect();
        Enclosure::new(walls, None, 0.04).search(&spots).len()
    };
    assert_eq!(from(&walls), 1);
    walls[5].position.z += 0.1;
    assert_eq!(from(&walls), 0);
    walls.pop();
    assert_eq!(
        Enclosure::new(&walls, None, 0.04).trace(&[DVec3::ZERO]),
        Trace::Open
    );
    let flat = chest(
        DVec3::new(0.5, 0.5, 0.02),
        0.05,
        DVec3::ZERO,
        DQuat::IDENTITY,
        0.0,
    );
    assert_eq!(
        Enclosure::new(&flat, None, 0.04).trace(&[DVec3::ZERO]),
        Trace::Lost
    );
}

#[test]
fn following_a_volume_gives_the_same_bits_as_a_fresh_measure() {
    let turn = DQuat::from_rotation_z(0.2);
    let size = DVec3::new(0.7, 0.6, 0.5);
    let mut walls = chest(size, 0.05, DVec3::ZERO, turn, 5e-4);
    let block = wall(
        &Cuboid::new(DVec3::splat(0.05)).unwrap(),
        DVec3::new(0.1, 0.05, -0.1),
        DQuat::from_rotation_x(0.4),
    );
    let ball = wall(
        &Cylinder::new(0.06, 0.05).unwrap(),
        DVec3::new(-0.15, 0.1, 0.05),
        DQuat::IDENTITY,
    );
    walls.insert(2, block);
    let mut cavity = closed(&walls, 0.03, DVec3::ZERO);
    let mut changes = 0;
    for step in 0..60_u32 {
        let wave = f64::from(step);
        match step {
            // Une pièce apparaît au milieu de la liste, puis une autre s'en va.
            20 => walls.insert(1, ball.clone()),
            40 => drop(walls.remove(3)),
            _ => {}
        }
        // Un corps glisse, le couvercle se soulève un peu, tout le reste est immobile.
        let slid = walls.len().min(8) - 1;
        let shift = match step % 3 {
            0 => DVec3::Z * 2e-4 * wave.sin(),
            1 => DVec3::ZERO,
            _ => DVec3::X * 1e-3 * wave.cos(),
        };
        for rank in [slid, 2] {
            let wall = &mut walls[rank];
            wall.position += shift;
            wall.low += shift;
            wall.high += shift;
        }
        let around = Enclosure::new(&walls, None, 0.03);
        let fresh = around.trace(&cavity.inside);
        let followed = around.follow(&cavity);
        assert_eq!(fresh, followed, "pas {step}");
        let Trace::Closed(next) = followed else {
            panic!("ouvert au pas {step}");
        };
        changes += u32::from(next.volume.to_bits() != cavity.volume.to_bits());
        cavity = next;
    }
    assert!(changes > 30, "{changes}");
    // Le couvercle ôté, le suivi le voit aussi.
    walls.pop();
    assert_eq!(
        Enclosure::new(&walls, None, 0.03).follow(&cavity),
        Trace::Open
    );
}
