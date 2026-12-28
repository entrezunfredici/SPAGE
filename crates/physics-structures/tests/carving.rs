//! Pièces creuses et percées.

use std::sync::Arc;

use engine_core::quantities::{Acceleration, Mass, Position, Time, Velocity};
use engine_core::{
    Collider, ConvexHull, DQuat, DVec3, EARTH_GRAVITY, Particle, Plane, Shape, Simulation,
};
use physics_dynamics::UniformGravity;
use physics_structures::{Carved, Fixing, Material, PartId, Placed, Structures};

const H: f64 = 1.0 / 120.0;

fn world() -> (Simulation, Structures) {
    let gravity = DVec3::new(0.0, 0.0, -EARTH_GRAVITY);
    let witness = Particle::new(Position(DVec3::Z), Velocity(DVec3::ZERO), Mass(1.0)).unwrap();
    let mut simulation = Simulation::new(witness, Vec::new(), Time(H)).unwrap();
    let first = simulation.bodies().next().unwrap();
    simulation.remove_body(first);
    simulation
        .add_field(Box::new(
            UniformGravity::new(Acceleration(gravity)).unwrap(),
        ))
        .unwrap();
    let floor = Collider::new(Arc::new(Plane::new(DVec3::Z).unwrap()), 0.0)
        .unwrap()
        .with_friction(0.5)
        .unwrap();
    simulation.add_static(Position(DVec3::ZERO), floor).unwrap();
    (simulation, Structures::new(gravity, 0.0, 0.5))
}

fn block(low: DVec3, high: DVec3) -> Vec<DVec3> {
    (0..8)
        .map(|i| {
            let pick = |bit: usize, k: usize| if i & bit == 0 { low[k] } else { high[k] };
            DVec3::new(pick(1, 0), pick(2, 1), pick(4, 2))
        })
        .collect()
}

/// Un pavé donné par ses coins dans le monde.
fn part(low: DVec3, high: DVec3, material: &str) -> Placed {
    let hull = ConvexHull::new(block(low, high)).unwrap();
    let material = Material::named(material).unwrap();
    let center = hull.center_offset();
    Placed {
        position: center,
        orientation: DQuat::IDENTITY,
        velocity: DVec3::ZERO,
        material,
        mass: material.density * hull.volume().unwrap(),
        vertices: block(low - center, high - center),
        shape: Arc::new(hull),
    }
}

fn put(
    simulation: &mut Simulation,
    structures: &mut Structures,
    placed: Placed,
    fixing: Fixing,
) -> PartId {
    let touches = structures.touching(
        simulation,
        placed.shape.as_ref(),
        placed.position,
        placed.orientation,
    );
    structures
        .add(simulation, placed, &touches, fixing)
        .unwrap()
}

fn mass(simulation: &Simulation, structures: &Structures, id: PartId) -> f64 {
    let body = structures.body(id).unwrap();
    simulation.body(body).unwrap().mass().0
}

/// Avance jusqu'à la première rupture ; retourne vrai s'il y en a une.
fn runs(simulation: &mut Simulation, structures: &mut Structures, steps: usize) -> bool {
    (0..steps).any(|_| !structures.step(simulation).unwrap().is_empty())
}

#[test]
fn a_window_in_an_anchored_wall_keeps_it_standing_in_one_piece() {
    let (mut simulation, mut structures) = world();
    let wall = part(
        DVec3::new(-1.5, -0.1, 0.0),
        DVec3::new(1.5, 0.1, 2.5),
        "BETON",
    );
    let wall = put(&mut simulation, &mut structures, wall, Fixing::Anchor);
    // Une porte : elle emporte une partie de l'ancrage.
    let door = block(DVec3::new(-0.4, -0.5, -0.1), DVec3::new(0.4, 0.5, 2.0));
    let Carved::Done(done) = structures.carve(&mut simulation, wall, &[door]).unwrap() else {
        panic!("rien de percé");
    };
    assert_eq!(done.len(), 1);
    let volume: f64 = done[0].1.iter().map(|f| f.volume).sum();
    assert!((volume - (3.0 * 2.5 - 0.8 * 2.0) * 0.2).abs() <= 1e-9);
    let ids: Vec<PartId> = structures.parts().collect();
    assert_eq!(structures.whole(ids[0]), ids);
    assert!(ids.iter().all(|&id| structures.anchored(id)));
    assert!(!runs(&mut simulation, &mut structures, 240));
    assert_eq!(structures.parts().count(), ids.len());
}

#[test]
fn a_pierced_plate_falls_and_rests_like_one_body() {
    let (mut simulation, mut structures) = world();
    let plate = part(
        DVec3::new(-0.5, -0.5, 0.02),
        DVec3::new(0.5, 0.5, 0.12),
        "ACIER",
    );
    let plate = put(&mut simulation, &mut structures, plate, Fixing::Resting);
    let whole = mass(&simulation, &structures, plate);
    let hole = |x: f64| {
        block(
            DVec3::new(x - 0.1, -0.1, 0.0),
            DVec3::new(x + 0.1, 0.1, 0.2),
        )
    };
    // Deux trous à la fois, puis un troisième dans la pièce déjà percée.
    let tools = [hole(-0.25), hole(0.25)];
    structures.carve(&mut simulation, plate, &tools).unwrap();
    let first = structures.parts().next().unwrap();
    let round = block(DVec3::new(-0.05, 0.3, 0.0), DVec3::new(0.05, 0.4, 0.2));
    structures.carve(&mut simulation, first, &[round]).unwrap();
    let ids: Vec<PartId> = structures.parts().collect();
    assert_eq!(structures.whole(ids[0]), ids);
    let left = mass(&simulation, &structures, ids[0]);
    assert!(
        (left / whole - (1.0 - 0.09)).abs() <= 1e-9,
        "{}",
        left / whole
    );
    assert!(!runs(&mut simulation, &mut structures, 240));
    // Un seul corps, posé à plat.
    let bodies: std::collections::BTreeSet<_> =
        ids.iter().filter_map(|&id| structures.body(id)).collect();
    assert_eq!(bodies.len(), 1);
    let body = simulation.body(*bodies.first().unwrap()).unwrap();
    assert!(
        (body.position().0.z - 0.05).abs() <= 1e-4,
        "{:?}",
        body.position().0
    );
}

#[test]
fn cutting_right_through_separates_and_a_miss_changes_nothing() {
    let (mut simulation, mut structures) = world();
    let bar = part(
        DVec3::new(-1.0, -0.1, 0.0),
        DVec3::new(1.0, 0.1, 0.2),
        "PIN",
    );
    let bar = put(&mut simulation, &mut structures, bar, Fixing::Resting);
    let away = block(DVec3::splat(3.0), DVec3::splat(4.0));
    let missed = structures.carve(&mut simulation, bar, &[away]).unwrap();
    assert!(matches!(missed, Carved::Nothing));
    assert_eq!(structures.whole(bar), [bar]);
    let saw = block(DVec3::new(-0.05, -1.0, -1.0), DVec3::new(0.05, 1.0, 1.0));
    structures.carve(&mut simulation, bar, &[saw]).unwrap();
    let ids: Vec<PartId> = structures.parts().collect();
    assert_eq!(ids.len(), 2);
    assert_eq!(structures.whole(ids[0]), [ids[0]]);
    assert_ne!(structures.body(ids[0]), structures.body(ids[1]));
}

/// Une poutre faite de deux moitiés de même matière porte comme une poutre d'un
/// bloc, et un grand trou au milieu la fait céder.
#[test]
fn continuous_matter_carries_like_one_block_and_a_hole_weakens_it() {
    let span = |cut: bool, pierced: bool| {
        let (mut simulation, mut structures) = world();
        for x in [-2.0, 1.8] {
            let post = part(
                DVec3::new(x, -0.1, 0.0),
                DVec3::new(x + 0.2, 0.1, 0.5),
                "ACIER",
            );
            put(&mut simulation, &mut structures, post, Fixing::Anchor);
        }
        let ends = if cut {
            vec![-2.0, 0.0, 2.0]
        } else {
            vec![-2.0, 2.0]
        };
        let parts: Vec<Placed> = ends
            .windows(2)
            .map(|x| {
                let (low, high) = (
                    DVec3::new(x[0], -0.1, 0.5005),
                    DVec3::new(x[1], 0.1, 0.7005),
                );
                part(low, high, "BETON")
            })
            .collect();
        let ids = structures.add_whole(&mut simulation, parts, &[]).unwrap();
        assert_eq!(structures.whole(ids[0]), ids);
        if pierced {
            // Ne laisse que 2 cm en haut et en bas.
            let hole = block(DVec3::new(-0.3, -1.0, 0.5205), DVec3::new(0.3, 1.0, 0.6805));
            structures.carve(&mut simulation, ids[0], &[hole]).unwrap();
        }
        // Charge au milieu : environ 1,6 MPa dans la poutre pleine, pour 2,8 admis.
        let load = part(
            DVec3::new(-0.15, -0.1, 0.701),
            DVec3::new(0.15, 0.1, 0.8),
            "ACIER",
        );
        put(&mut simulation, &mut structures, load, Fixing::Resting);
        runs(&mut simulation, &mut structures, 240)
    };
    assert!(!span(false, false));
    assert!(!span(true, false));
    assert!(span(true, true));
}

/// Un mur posé, percé pendant qu'il se tasse : les trous ne sont pas à la même
/// hauteur, à quelques millimètres près, et laissent des tranches très minces
/// dans la matière. Elles travaillent avec le reste, pas seules.
#[test]
fn thin_slices_left_between_holes_do_not_crack_on_their_own() {
    for drop in [0.0003, 0.003] {
        let (mut simulation, mut structures) = world();
        let wall = part(
            DVec3::new(-2.0, -0.2, 0.0),
            DVec3::new(2.0, 0.2, 2.5),
            "BETON",
        );
        put(&mut simulation, &mut structures, wall, Fixing::Resting);
        for (x, low) in [(-1.2, 0.1 + drop), (0.0, 0.1), (1.2, 0.1 + 2.0 * drop)] {
            let hole = block(
                DVec3::new(x - 0.4, -1.0, low),
                DVec3::new(x + 0.4, 1.0, low + 0.8),
            );
            let first = structures.parts().next().unwrap();
            structures.carve(&mut simulation, first, &[hole]).unwrap();
            let ids: Vec<PartId> = structures.parts().collect();
            assert_eq!(structures.whole(ids[0]), ids);
            assert!(!runs(&mut simulation, &mut structures, 60), "{drop} {x}");
        }
    }
}

/// Un souffle met en mouvement un bloc libre, laisse debout un mur ancré s'il est faible, et
/// l'arrache s'il est fort.
#[test]
fn a_pressure_moves_a_free_block_and_tears_a_bonded_one() {
    for (fixing, force, goes) in [
        (Fixing::Resting, 2e4, true),
        (Fixing::Anchor, 1e3, false),
        (Fixing::Anchor, 4e4, true),
    ] {
        let (mut simulation, mut structures) = world();
        let id = put(
            &mut simulation,
            &mut structures,
            part(
                DVec3::new(-0.2, -0.2, 0.0),
                DVec3::new(0.2, 0.2, 0.4),
                "BETON",
            ),
            fixing,
        );
        assert_eq!(structures.anchored(id), fixing == Fixing::Anchor);
        let center = structures.pose(&simulation, id).unwrap().0;
        structures.press(id, center, DVec3::X * force);
        let report = structures.step(&mut simulation).unwrap();
        assert_eq!(
            report.broken.len(),
            usize::from(goes && fixing == Fixing::Anchor)
        );
        let speed = structures
            .body(id)
            .and_then(|body| simulation.body(body))
            .map_or(0.0, |b| b.velocity().0.x);
        println!("{fixing:?} {force} N : {speed} m/s");
        if goes {
            let mass = 0.4f64.powi(3) * Material::named("BETON").unwrap().density;
            let whole = force * H / mass;
            // Le frottement du sol en reprend une petite part.
            assert!(speed > whole - 0.1 && speed <= whole * (1.0 + 1e-9));
        } else {
            assert_eq!(speed, 0.0);
        }
    }
}
