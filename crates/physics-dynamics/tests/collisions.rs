//! Cas « Contacts » de `.agents/validation/reference-cases.md`.

use std::sync::Arc;

use engine_core::quantities::{Acceleration, Mass, Position, Time, Velocity};
use engine_core::{
    BodyId, Capsule, Collider, Compound, Compute, ContactReport, ConvexHull, Cuboid, Cylinder,
    DVec3, ForceModel, Integrator, Part, Particle, Plane, Shape, Simulation, SimulationError,
    Sphere,
};
use physics_dynamics::{
    Buoyancy, Density, DynamicViscosity, FloatingSphere, Fluid, SphereAddedMass, SphereDrag,
    SurfaceHeight, UniformGravity,
};

const G: f64 = engine_core::EARTH_GRAVITY;

fn particle(position: DVec3, velocity: DVec3, mass: f64) -> Particle {
    Particle::new(Position(position), Velocity(velocity), Mass(mass)).unwrap()
}

fn gravity() -> Box<dyn ForceModel> {
    let field = Acceleration(DVec3::new(0.0, 0.0, -G));
    Box::new(UniformGravity::new(field).unwrap())
}

fn ball(radius: f64, restitution: f64) -> Collider {
    Collider::new(Arc::new(Sphere::new(radius).unwrap()), restitution).unwrap()
}

fn floor(restitution: f64) -> Collider {
    Collider::new(Arc::new(Plane::new(DVec3::Z).unwrap()), restitution).unwrap()
}

/// Deux sphères de rayon 0.5 m, sans force, avec le même rebond.
fn pair(a: Particle, b: Particle, restitution: f64) -> (Simulation, BodyId, BodyId) {
    let mut simulation = Simulation::new(a, Vec::new(), Time(0.001)).unwrap();
    let first = simulation.bodies().next().unwrap();
    let second = simulation.add_body(b, Vec::new()).unwrap();
    for id in [first, second] {
        simulation.set_collider(id, ball(0.5, restitution)).unwrap();
    }
    (simulation, first, second)
}

fn advance(simulation: &mut Simulation, steps: u64) {
    for _ in 0..steps {
        simulation.advance().unwrap();
    }
}

fn velocity(simulation: &Simulation, id: BodyId) -> DVec3 {
    simulation.body(id).unwrap().velocity().0
}

fn position(simulation: &Simulation, id: BodyId) -> DVec3 {
    simulation.body(id).unwrap().position().0
}

#[test]
fn head_on_collision_follows_restitution() {
    // m₁ = 1 kg à 2 m/s contre m₂ = 3 kg au repos.
    // (restitution, v₁ après, v₂ après)
    for (restitution, after_1, after_2) in [(1.0, -1.0, 1.0), (0.5, -0.25, 0.75), (0.0, 0.5, 0.5)] {
        let a = particle(DVec3::new(-1.0, 0.0, 0.0), 2.0 * DVec3::X, 1.0);
        let b = particle(DVec3::new(0.5, 0.0, 0.0), DVec3::ZERO, 3.0);
        let (mut simulation, first, second) = pair(a, b, restitution);
        advance(&mut simulation, 1_000);

        let (v1, v2) = (velocity(&simulation, first), velocity(&simulation, second));
        assert!((v1.x - after_1).abs() <= 1e-12, "e {restitution} : {v1}");
        assert!((v2.x - after_2).abs() <= 1e-12, "e {restitution} : {v2}");
        // Quantité de mouvement conservée.
        assert!((v1.x + 3.0 * v2.x - 2.0).abs() <= 1e-12);
        // Énergie conservée seulement si le choc est élastique.
        let energy = 0.5 * v1.length_squared() + 1.5 * v2.length_squared();
        if restitution == 1.0 {
            assert!((energy - 2.0).abs() <= 1e-12);
        } else {
            assert!(energy < 2.0);
        }
    }
}

#[test]
fn oblique_collision_keeps_momentum_and_energy() {
    let a = particle(DVec3::new(-1.0, 0.3, 0.2), DVec3::new(3.0, 0.0, 0.0), 2.0);
    let b = particle(DVec3::new(0.4, -0.2, 0.0), DVec3::new(-1.0, 0.5, 0.0), 1.0);
    let momentum = 2.0 * a.velocity().0 + b.velocity().0;
    let energy = a.kinetic_energy().0 + b.kinetic_energy().0;

    let (mut simulation, first, second) = pair(a, b, 1.0);
    advance(&mut simulation, 1_000);

    assert_ne!(velocity(&simulation, first), a.velocity().0);
    let after = 2.0 * velocity(&simulation, first) + velocity(&simulation, second);
    assert!((after - momentum).length() <= 1e-12);
    assert!((simulation.mechanical_energy().0 - energy).abs() <= 1e-12);
}

#[test]
fn bounce_on_a_floor() {
    // Balle de rayon 0.1 m lâchée avec 1 m de chute libre, e = 0.8.
    let restitution = 0.8;
    let start = particle(DVec3::new(0.0, 0.0, 1.1), DVec3::ZERO, 1.0);
    let mut simulation = Simulation::new(start, vec![gravity()], Time(1e-4)).unwrap();
    let id = simulation.bodies().next().unwrap();
    simulation.set_collider(id, ball(0.1, restitution)).unwrap();
    simulation
        .add_static(Position(DVec3::ZERO), floor(1.0))
        .unwrap();

    let mut bounced = false;
    let mut apex = 0.0_f64;
    for _ in 0..12_000 {
        simulation.advance().unwrap();
        let state = simulation.particle();
        assert!(state.position().0.z >= 0.1 - 1e-12);
        bounced |= state.velocity().0.z > 0.0;
        if bounced {
            apex = apex.max(state.position().0.z - 0.1);
        }
    }
    // Hauteur de rebond e² × 1 m, à l'erreur de discrétisation près.
    assert!((apex - restitution * restitution).abs() <= 2e-3, "{apex}");
}

/// Hauteur exacte d'une balle de rayon 0.1 m lâchée à 1 m, `e = 0.8`.
fn exact_bounce(mut t: f64) -> f64 {
    let (radius, restitution) = (0.1, 0.8);
    let fall = (2.0 * (1.0 - radius) / G).sqrt();
    if t <= fall {
        return 1.0 - 0.5 * G * t * t;
    }
    t -= fall;
    let mut v = restitution * G * fall;
    while t > 2.0 * v / G {
        t -= 2.0 * v / G;
        v *= restitution;
    }
    radius + v * t - 0.5 * G * t * t
}

#[test]
fn bounces_are_second_order_with_verlet() {
    // Écart maximal à la solution exacte sur 2 s (plusieurs rebonds).
    let error = |time_step: f64| {
        let start = particle(DVec3::new(0.0, 0.0, 1.0), DVec3::ZERO, 1.0);
        let mut simulation = Simulation::new(start, vec![gravity()], Time(time_step))
            .unwrap()
            .with_integrator(Integrator::VelocityVerlet);
        let id = simulation.bodies().next().unwrap();
        simulation.set_collider(id, ball(0.1, 0.8)).unwrap();
        simulation
            .add_static(Position(DVec3::ZERO), floor(0.8))
            .unwrap();
        (1..=(2.0 / time_step).round() as u64)
            .map(|step| {
                simulation.advance().unwrap();
                let z = position(&simulation, id).z;
                (z - exact_bounce(step as f64 * time_step)).abs()
            })
            .fold(0.0, f64::max)
    };
    let (coarse, fine) = (error(0.002), error(0.001));
    assert!(coarse <= 6e-5, "{coarse}");
    assert!(fine <= 2e-5, "{fine}");
    assert!(coarse / fine >= 3.0, "{coarse} {fine}");
}

#[test]
fn resting_ball_stays_on_the_floor() {
    let start = particle(DVec3::new(0.0, 0.0, 0.1), DVec3::ZERO, 1.0);
    let h = 1e-3;
    let mut simulation = Simulation::new(start, vec![gravity()], Time(h)).unwrap();
    let id = simulation.bodies().next().unwrap();
    simulation.set_collider(id, ball(0.1, 0.5)).unwrap();
    simulation
        .add_static(Position(DVec3::ZERO), floor(0.5))
        .unwrap();

    for _ in 0..5_000 {
        simulation.advance().unwrap();
        let state = simulation.particle();
        // Tremblement borné par l'effet d'un pas de gravité.
        assert!((state.position().0.z - 0.1).abs() <= G * h * h);
        assert!(state.velocity().0.z.abs() <= G * h);
    }
}

#[test]
fn a_fast_ball_does_not_cross_another() {
    // 10 m par pas : le contact (x = -1) a lieu à 40 % du premier pas.
    let a = particle(DVec3::new(-5.0, 0.0, 0.0), 10_000.0 * DVec3::X, 1.0);
    let b = particle(DVec3::ZERO, DVec3::ZERO, 1.0);
    let (mut simulation, first, second) = pair(a, b, 1.0);
    advance(&mut simulation, 2);

    assert_eq!(velocity(&simulation, first), DVec3::ZERO);
    assert_eq!(velocity(&simulation, second), 10_000.0 * DVec3::X);
    assert!((position(&simulation, first).x + 1.0).abs() <= 1e-9);
    // B parcourt les 6 m restants du premier pas, puis 10 m.
    assert!((position(&simulation, second).x - 16.0).abs() <= 1e-9);
}

#[test]
fn a_fast_ball_rebounds_from_a_floor_it_would_have_passed() {
    // 10 m par pas vers le bas depuis 1 m : choc à 9 % du pas, puis +500 m/s.
    let start = particle(DVec3::new(0.0, 0.0, 1.0), -1_000.0 * DVec3::Z, 1.0);
    let mut simulation = Simulation::new(start, Vec::new(), Time(0.01)).unwrap();
    let id = simulation.bodies().next().unwrap();
    simulation.set_collider(id, ball(0.1, 0.5)).unwrap();
    simulation
        .add_static(Position(DVec3::ZERO), floor(0.5))
        .unwrap();
    simulation.advance().unwrap();

    assert!((velocity(&simulation, id).z - 500.0).abs() <= 1e-9);
    assert!((position(&simulation, id).z - 4.65).abs() <= 1e-9);
}

#[test]
fn nearest_obstacle_is_hit_first_whatever_the_order() {
    // La cible la plus proche est créée après la plus lointaine.
    let a = particle(DVec3::new(-5.0, 0.0, 0.0), 10_000.0 * DVec3::X, 1.0);
    let far = particle(DVec3::new(3.0, 0.0, 0.0), DVec3::ZERO, 1.0);
    let (mut simulation, first, far) = pair(a, far, 1.0);
    let near = simulation
        .add_body(particle(DVec3::ZERO, DVec3::ZERO, 1.0), Vec::new())
        .unwrap();
    simulation.set_collider(near, ball(0.5, 1.0)).unwrap();
    simulation.advance().unwrap();

    // Choc élastique de masses égales : la vitesse passe de proche en proche.
    assert_eq!(velocity(&simulation, first), DVec3::ZERO);
    assert_eq!(velocity(&simulation, near), DVec3::ZERO);
    assert_eq!(velocity(&simulation, far), 10_000.0 * DVec3::X);
}

/// Sphère de rayon 0.1 m partant de `x = 0.5` entre deux murs en `x = 0` et 1.
fn between_walls(speed: f64) -> Simulation {
    let start = particle(DVec3::new(0.5, 0.0, 0.0), speed * DVec3::X, 1.0);
    let mut simulation = Simulation::new(start, Vec::new(), Time(0.01)).unwrap();
    let id = simulation.bodies().next().unwrap();
    simulation.set_collider(id, ball(0.1, 1.0)).unwrap();
    for (x, normal) in [(0.0, DVec3::X), (1.0, -DVec3::X)] {
        let wall = Collider::new(Arc::new(Plane::new(normal).unwrap()), 1.0).unwrap();
        simulation
            .add_static(Position(DVec3::new(x, 0.0, 0.0)), wall)
            .unwrap();
    }
    simulation
}

#[test]
fn many_rebounds_in_a_single_step_are_followed() {
    // 10.2 m dans un intervalle libre de 0.8 m : 13 rebonds, arrivée en x = 0.7.
    let mut simulation = between_walls(1_020.0);
    simulation.advance().unwrap();
    let state = simulation.particle();
    assert!((state.position().0.x - 0.7).abs() <= 1e-9, "{state:?}");
    assert!((state.velocity().0.x + 1_020.0).abs() <= 1e-9);
    assert_eq!(simulation.contact_report(), ContactReport::default());
}

#[test]
fn too_many_rebounds_never_cross_nor_add_energy() {
    // 12 500 allers-retours demandés par pas : le suivi s'arrête.
    let mut simulation = between_walls(1e6);
    let mut speed = 1e6;
    for _ in 0..10 {
        simulation.advance().unwrap();
        let x = simulation.particle().position().0.x;
        assert!((0.1 - 1e-9..=0.9 + 1e-9).contains(&x), "{x}");
        let now = simulation.particle().velocity().0.length();
        assert!(now <= speed * (1.0 + 1e-12), "{now} > {speed}");
        speed = now;
    }
    assert!(simulation.contact_report().arrested_bodies >= 1);
}

/// Gaz de sphères rapides et élastiques dans une boîte de 4 m.
#[test]
fn a_fast_gas_stays_in_its_box_and_keeps_its_energy() {
    let place = |i: usize| {
        let cell = DVec3::new((i % 3) as f64, (i / 3 % 3) as f64, (i / 9) as f64);
        let speed = DVec3::new(
            ((i * 37 % 19) as f64 - 9.0) * 11.0,
            ((i * 53 % 23) as f64 - 11.0) * 13.0,
            ((i * 29 % 17) as f64 - 8.0) * 7.0,
        );
        particle(cell - DVec3::ONE, speed, 1.0 + (i % 3) as f64)
    };
    let mut simulation = Simulation::new(place(0), Vec::new(), Time(0.005)).unwrap();
    for i in 1..27 {
        simulation.add_body(place(i), Vec::new()).unwrap();
    }
    for id in simulation.bodies() {
        simulation.set_collider(id, ball(0.3, 1.0)).unwrap();
    }
    for axis in [DVec3::X, DVec3::Y, DVec3::Z] {
        for side in [1.0, -1.0] {
            let wall = Collider::new(Arc::new(Plane::new(-axis * side).unwrap()), 1.0).unwrap();
            simulation
                .add_static(Position(axis * side * 2.0), wall)
                .unwrap();
        }
    }
    let energy = simulation.mechanical_energy().0;

    for _ in 0..400 {
        simulation.advance().unwrap();
        let places: Vec<DVec3> = simulation
            .bodies()
            .map(|id| position(&simulation, id))
            .collect();
        for (i, a) in places.iter().enumerate() {
            assert!(a.abs().max_element() <= 1.7 + 1e-6, "{a} sort de la boîte");
            for b in &places[i + 1..] {
                assert!(a.distance(*b) >= 0.6 - 1e-6, "{a} et {b} se recouvrent");
            }
        }
    }
    assert!((simulation.mechanical_energy().0 / energy - 1.0).abs() <= 1e-9);
    assert_eq!(simulation.contact_report(), ContactReport::default());
}

// ---- Empilements ----

fn cube(half: f64, restitution: f64) -> Collider {
    let shape = Cuboid::new(DVec3::splat(half)).unwrap();
    Collider::new(Arc::new(shape), restitution).unwrap()
}

/// Colonne de corps en contact exact sur un sol, du bas vers le haut.
fn column(masses: &[f64], collider: &Collider, half: f64) -> (Simulation, Vec<BodyId>) {
    let place = |index: usize, mass: f64| {
        let height = half * (2 * index + 1) as f64;
        particle(DVec3::new(0.0, 0.0, height), DVec3::ZERO, mass)
    };
    let mut simulation = Simulation::new(place(0, masses[0]), Vec::new(), Time(0.01)).unwrap();
    for (index, &mass) in masses.iter().enumerate().skip(1) {
        simulation.add_body(place(index, mass), Vec::new()).unwrap();
    }
    simulation.add_field(gravity()).unwrap();
    let ids: Vec<BodyId> = simulation.bodies().collect();
    for &id in &ids {
        simulation.set_collider(id, collider.clone()).unwrap();
    }
    simulation
        .add_static(Position(DVec3::ZERO), floor(0.0))
        .unwrap();
    (simulation, ids)
}

fn assert_still(simulation: &mut Simulation, ids: &[BodyId], half: f64, steps: u64) {
    for step in 0..steps {
        simulation.advance().unwrap();
        for (index, &id) in ids.iter().enumerate() {
            let height = half * (2 * index + 1) as f64;
            let z = position(simulation, id).z;
            let v = velocity(simulation, id);
            assert!(
                (z - height).abs() <= 1e-4,
                "pas {step}, corps {index} : z = {z}"
            );
            assert!(v.length() <= 1e-4, "pas {step}, corps {index} : v = {v}");
        }
    }
    let report = simulation.contact_report();
    assert_eq!(report.arrested_bodies, 0);
    // Rapports de masse élevés : quelques pas peuvent ne pas converger.
    assert!(report.unconverged_steps <= steps / 20, "{report:?}");
}

#[test]
fn a_tall_stack_of_boxes_stays_still() {
    let (mut simulation, ids) = column(&[1.0; 20], &cube(0.1, 0.5), 0.1);
    assert_still(&mut simulation, &ids, 0.1, 1_000);
}

#[test]
fn a_stack_of_spheres_stays_still() {
    let (mut simulation, ids) = column(&[1.0; 8], &ball(0.1, 0.8), 0.1);
    assert_still(&mut simulation, &ids, 0.1, 1_000);
}

#[test]
fn a_heavy_box_rests_on_light_ones() {
    let (mut simulation, ids) = column(&[1.0, 1.0, 100.0], &cube(0.1, 0.0), 0.1);
    assert_still(&mut simulation, &ids, 0.1, 1_000);
}

#[test]
fn a_stack_with_friction_stays_still() {
    let rough = cube(0.1, 0.0).with_friction(0.5).unwrap();
    let (mut simulation, ids) = column(&[1.0; 10], &rough, 0.1);
    for _ in 0..500 {
        simulation.advance().unwrap();
    }
    for (index, &id) in ids.iter().enumerate() {
        let expected = DVec3::new(0.0, 0.0, 0.1 + 0.2 * index as f64);
        let x = position(&simulation, id);
        assert!((x - expected).length() <= 1e-4, "{index} : {x}");
    }
}

#[test]
fn dropped_boxes_settle_into_a_stack() {
    // Trois cubes lâchés avec 5 cm d'écart, sans rebond.
    let place = |z: f64| particle(DVec3::new(0.0, 0.0, z), DVec3::ZERO, 1.0);
    let mut simulation = Simulation::new(place(0.15), Vec::new(), Time(0.001)).unwrap();
    for z in [0.4, 0.65] {
        simulation.add_body(place(z), Vec::new()).unwrap();
    }
    simulation.add_field(gravity()).unwrap();
    let ids: Vec<BodyId> = simulation.bodies().collect();
    for &id in &ids {
        let rough = cube(0.1, 0.0).with_friction(0.5).unwrap();
        simulation.set_collider(id, rough).unwrap();
    }
    simulation
        .add_static(Position(DVec3::ZERO), floor(0.0))
        .unwrap();
    for _ in 0..2_000 {
        simulation.advance().unwrap();
    }
    for (index, &id) in ids.iter().enumerate() {
        let z = position(&simulation, id).z;
        assert!(
            (z - (0.1 + 0.2 * index as f64)).abs() <= 1e-5,
            "{index} : {z}"
        );
        assert!(velocity(&simulation, id).length() <= 1e-5);
    }
}

// ---- Formes quelconques ----

fn shapes() -> Vec<(&'static str, Arc<dyn Shape>, f64)> {
    // (nom, forme, hauteur du centre au-dessus de son point le plus bas)
    let tetrahedron = ConvexHull::new(vec![
        DVec3::new(0.3, 0.0, -0.1),
        DVec3::new(-0.15, 0.26, -0.1),
        DVec3::new(-0.15, -0.26, -0.1),
        DVec3::new(0.0, 0.0, 0.3),
    ])
    .unwrap();
    // Table : un plateau sur deux pieds, forme creuse en trois pièces.
    let leg: Arc<dyn Shape> = Arc::new(Cuboid::new(DVec3::new(0.05, 0.2, 0.15)).unwrap());
    let top: Arc<dyn Shape> = Arc::new(Cuboid::new(DVec3::new(0.4, 0.2, 0.05)).unwrap());
    let table = Compound::new(vec![
        Part {
            offset: DVec3::new(-0.3, 0.0, -0.15),
            shape: leg.clone(),
        },
        Part {
            offset: DVec3::new(0.3, 0.0, -0.15),
            shape: leg,
        },
        Part {
            offset: DVec3::new(0.0, 0.0, 0.05),
            shape: top,
        },
    ])
    .unwrap();
    // Hauteur du centre de masse au-dessus des pieds.
    let table_height = 0.3 + table.center_offset().z;
    vec![
        ("sphère", Arc::new(Sphere::new(0.2).unwrap()), 0.2),
        (
            "pavé",
            Arc::new(Cuboid::new(DVec3::new(0.3, 0.2, 0.1)).unwrap()),
            0.1,
        ),
        ("capsule", Arc::new(Capsule::new(0.2, 0.1).unwrap()), 0.3),
        (
            "cylindre",
            Arc::new(Cylinder::new(0.15, 0.2).unwrap()),
            0.15,
        ),
        ("tétraèdre", Arc::new(tetrahedron), 0.1),
        ("table", Arc::new(table), table_height),
    ]
}

#[test]
fn every_shape_comes_to_rest_on_a_floor() {
    for (name, shape, height) in shapes() {
        let start = particle(DVec3::new(0.0, 0.0, height + 0.5), DVec3::ZERO, 2.0);
        let mut simulation = Simulation::new(start, vec![gravity()], Time(0.002)).unwrap();
        let id = simulation.bodies().next().unwrap();
        simulation
            .set_collider(id, Collider::new(shape, 0.3).unwrap())
            .unwrap();
        simulation
            .add_static(Position(DVec3::ZERO), floor(0.3))
            .unwrap();
        for _ in 0..2_000 {
            simulation.advance().unwrap();
            let z = position(&simulation, id).z;
            assert!(z >= height - 1e-6, "{name} traverse le sol : {z}");
        }
        let z = position(&simulation, id).z;
        assert!((z - height).abs() <= 1e-4, "{name} : z = {z}");
        assert!(velocity(&simulation, id).length() <= 0.03, "{name}");
    }
}

#[test]
fn every_pair_of_shapes_collides_without_crossing() {
    // Lancée à 100 m/s (1 m par pas), la première ne doit jamais passer à travers.
    for (name_a, shape_a, _) in shapes() {
        for (name_b, shape_b, _) in shapes() {
            let a = particle(DVec3::new(-3.0, 0.01, 0.02), 100.0 * DVec3::X, 1.0);
            let b = particle(DVec3::ZERO, DVec3::ZERO, 1.0);
            let mut simulation = Simulation::new(a, Vec::new(), Time(0.01)).unwrap();
            let first = simulation.bodies().next().unwrap();
            let second = simulation.add_body(b, Vec::new()).unwrap();
            for (id, shape) in [(first, &shape_a), (second, &shape_b)] {
                let collider = Collider::new(shape.clone(), 1.0).unwrap();
                simulation.set_collider(id, collider).unwrap();
            }
            for _ in 0..10 {
                simulation.advance().unwrap();
                let (xa, xb) = (position(&simulation, first), position(&simulation, second));
                // Sans rotation, `a` reste en arrière de `b` le long de la normale.
                assert!(xa.x < xb.x, "{name_a} traverse {name_b} : {xa} {xb}");
            }
            let (va, vb) = (velocity(&simulation, first), velocity(&simulation, second));
            assert!(vb.length() > 0.0, "{name_a} et {name_b} ne se touchent pas");
            // Quantité de mouvement et énergie d'un choc élastique.
            assert!(
                (va + vb - 100.0 * DVec3::X).length() <= 1e-9,
                "{name_a} {name_b}"
            );
            let energy = simulation.mechanical_energy().0;
            assert!(
                (energy / 5_000.0 - 1.0).abs() <= 1e-4,
                "{name_a} {name_b} : {energy}"
            );
        }
    }
}

#[test]
fn a_ball_passes_inside_a_compound_shape() {
    // Entre les pieds de la table, sous le plateau : pas de faux contact.
    let (_, table, _) = shapes().pop().unwrap();
    // Sous le plateau, à mi-hauteur des pieds (repère centré sur la masse).
    let height = shapes().pop().unwrap().2;
    let start = particle(DVec3::new(0.0, -2.0, 0.15 - height), 5.0 * DVec3::Y, 1.0);
    let mut simulation = Simulation::new(start, Vec::new(), Time(0.01)).unwrap();
    let id = simulation.bodies().next().unwrap();
    simulation.set_collider(id, ball(0.1, 1.0)).unwrap();
    simulation
        .add_static(Position(DVec3::ZERO), Collider::new(table, 1.0).unwrap())
        .unwrap();
    for _ in 0..80 {
        simulation.advance().unwrap();
    }
    assert_eq!(velocity(&simulation, id), 5.0 * DVec3::Y);
}

#[test]
fn bodies_can_be_removed_between_steps() {
    let a = particle(DVec3::ZERO, DVec3::X, 1.0);
    let b = particle(DVec3::new(10.0, 0.0, 0.0), DVec3::ZERO, 1.0);
    let (mut simulation, first, second) = pair(a, b, 1.0);

    assert!(simulation.remove_body(first));
    assert!(!simulation.remove_body(first));
    assert_eq!(simulation.body(first), None);
    assert_eq!(simulation.particle(), b);
    // Le dernier corps mobile peut l'être aussi.
    advance(&mut simulation, 1);
    assert_eq!(simulation.bodies().collect::<Vec<_>>(), [second]);
    assert!(simulation.remove_body(second));
    advance(&mut simulation, 1);
    assert_eq!(simulation.bodies().count(), 0);
}

/// Cases d'une grille de 4 × 4, empilées, avec de petits décalages.
fn heap(count: usize, collider: &Collider, restitution: f64) -> Simulation {
    let place = |i: usize| {
        let x = (i % 4) as f64 * 0.25 - 0.37 + 0.013 * (i % 7) as f64;
        let y = (i / 4 % 4) as f64 * 0.25 - 0.37 + 0.011 * (i % 5) as f64;
        let z = 0.2 + (i / 16) as f64 * 0.25;
        particle(DVec3::new(x, y, z), DVec3::ZERO, 1.0)
    };
    let mut simulation = Simulation::new(place(0), Vec::new(), Time(0.005)).unwrap();
    for i in 1..count {
        simulation.add_body(place(i), Vec::new()).unwrap();
    }
    simulation.add_field(gravity()).unwrap();
    for id in simulation.bodies() {
        simulation.set_collider(id, collider.clone()).unwrap();
    }
    simulation
        .add_static(Position(DVec3::ZERO), floor(restitution))
        .unwrap();
    for axis in [DVec3::X, -DVec3::X, DVec3::Y, -DVec3::Y] {
        let wall = Collider::new(Arc::new(Plane::new(-axis).unwrap()), restitution).unwrap();
        simulation.add_static(Position(axis * 0.6), wall).unwrap();
    }
    simulation
}

#[test]
fn dense_heaps_neither_leak_nor_create_energy() {
    for (collider, restitution) in [(ball(0.1, 0.3), 0.3), (cube(0.1, 0.0), 0.0)] {
        let mut simulation = heap(40, &collider, restitution);
        let start = simulation.mechanical_energy().0;
        for step in 0..400 {
            simulation.advance().unwrap();
            let energy = simulation.mechanical_energy().0;
            assert!(
                energy <= start * (1.0 + 1e-9),
                "pas {step} : {energy} > {start}"
            );
            for id in simulation.bodies() {
                let x = position(&simulation, id);
                assert!(x.z >= 0.1 - 1e-4, "pas {step} : sous le sol, {x}");
                assert!(
                    x.x.abs().max(x.y.abs()) <= 0.5 + 1e-4,
                    "pas {step} : dehors, {x}"
                );
            }
        }
    }
}

/// Cube de 8 kg incliné, lâché vers le sol à 1 m/s depuis 40 hauteurs qui
/// placent le premier contact à tous les instants du pas ; le choc sur un coin
/// le fait tourner. Retourne, pour toutes les chutes, la plus forte hausse
/// d'énergie d'un pas et l'énergie finale la plus haute rapportée au départ.
fn tilted_box_drops(time_step: f64) -> (f64, f64) {
    let (mut worst, mut highest) = (0.0_f64, 0.0_f64);
    for i in 0..40 {
        let start = particle(
            DVec3::new(0.0, 0.0, 0.3 + 2e-4 * f64::from(i)),
            DVec3::new(0.0, 0.0, -1.0),
            8.0,
        );
        let mut simulation = Simulation::new(start, Vec::new(), Time(time_step)).unwrap();
        let id = simulation.bodies().next().unwrap();
        simulation.add_field(gravity()).unwrap();
        simulation.set_collider(id, cube(0.1, 0.0)).unwrap();
        let tilt = engine_core::DQuat::from_euler(engine_core::EulerRot::XYZ, 0.3, 0.2, 0.0);
        simulation.set_rotation(id, tilt, DVec3::ZERO).unwrap();
        simulation
            .add_static(Position(DVec3::ZERO), floor(0.0))
            .unwrap();
        let first = simulation.mechanical_energy().0;
        let mut before = first;
        for _ in 0..(0.5 / time_step).round() as u64 {
            simulation.advance().unwrap();
            let energy = simulation.mechanical_energy().0;
            worst = worst.max(energy - before);
            before = energy;
        }
        highest = highest.max(before / first);
    }
    (worst, highest)
}

/// Trois défauts créaient de l'énergie, que `separate` rendait ensuite en
/// soulevant le cube sans retirer sa vitesse : un choc rapide atteint tard dans
/// le pas, vu ni par le balayage ni par les appuis ; un choc qui ne retenait
/// qu'un coin d'une face presque à plat ; la rotation donnée par un choc, que
/// le balayage ne suivait pas. Mesuré avant correction (16 décembre 2026) :
/// `185 J` créés sur ces 40 chutes, `1,21 J` au pire pas.
#[test]
fn a_box_hitting_the_floor_creates_no_energy() {
    let (worst, highest) = tilted_box_drops(1.0 / 120.0);
    assert!(worst <= 1e-9, "{worst} J");
    assert!(highest < 1.0, "{highest}");
}

/// À pas plus fin, il reste de petites hausses au basculement (`0,032 J` au
/// pire mesuré, moins de `0,2 %` de l'énergie de départ). Une version de la
/// détection avec rotation y lançait le cube (`72 J` pour `28` au départ) :
/// l'énergie finale ne doit jamais dépasser celle du départ.
#[test]
fn a_box_hitting_the_floor_with_a_fine_step_is_not_launched() {
    let (worst, highest) = tilted_box_drops(1.0 / 480.0);
    assert!(worst <= 0.05, "{worst} J");
    assert!(highest < 1.0, "{highest}");
}

#[test]
fn a_tumbling_elastic_column_hardly_gains_energy() {
    // Le bilan d'énergie ne porte que sur les rebonds : appliqué aux appuis, il
    // figeait les corps. La correction des recouvrements peut alors ajouter un
    // peu d'énergie (0,36 % observé au pic à 1 ms).
    for (time_step, floor_ratio) in [(0.01, 0.90), (0.005, 0.90), (0.001, 0.96)] {
        let place = |i: u32| {
            let z = 1.0 + 0.2 * f64::from(i);
            particle(DVec3::new(0.0, 0.0, z), DVec3::ZERO, 1.0)
        };
        let mut simulation = Simulation::new(place(0), Vec::new(), Time(time_step))
            .unwrap()
            .with_integrator(Integrator::VelocityVerlet);
        for i in 1..5 {
            simulation.add_body(place(i), Vec::new()).unwrap();
        }
        simulation.add_field(gravity()).unwrap();
        for id in simulation.bodies() {
            simulation.set_collider(id, cube(0.1, 1.0)).unwrap();
        }
        simulation
            .add_static(Position(DVec3::ZERO), floor(1.0))
            .unwrap();
        let start = simulation.mechanical_energy().0;
        let mut ratio = 1.0;
        for _ in 0..(5.0 / time_step).round() as u64 {
            simulation.advance().unwrap();
            ratio = simulation.mechanical_energy().0 / start;
            assert!(ratio <= 1.01, "h {time_step} : {ratio}");
        }
        println!("h {time_step} : {ratio}");
        assert!(ratio >= floor_ratio, "h {time_step} : {ratio}");
    }
}

#[test]
fn overlapping_bodies_are_pushed_apart_without_speed() {
    let a = particle(DVec3::ZERO, DVec3::ZERO, 1.0);
    let b = particle(DVec3::new(0.6, 0.0, 0.0), DVec3::ZERO, 3.0);
    let (mut simulation, first, second) = pair(a, b, 1.0);
    simulation.advance().unwrap();

    // Recouvrement de 0.4 m, partagé selon les masses inverses (3 pour 1).
    assert!((position(&simulation, first).x + 0.3).abs() <= 1e-9);
    assert!((position(&simulation, second).x - 0.7).abs() <= 1e-9);
    assert_eq!(velocity(&simulation, first), DVec3::ZERO);
    assert_eq!(velocity(&simulation, second), DVec3::ZERO);
}

#[test]
fn added_mass_also_resists_a_collision() {
    // Sphère de 1 m : ρ = 2 / V donne m_a = ½ ρ V = 1 kg, donc 2 kg d'inertie.
    let density = Density(2.0 / (std::f64::consts::PI / 6.0));
    let added: Box<dyn ForceModel> = Box::new(SphereAddedMass::new(density).unwrap());
    let a = particle(DVec3::new(-2.0, 0.0, 0.0), 2.0 * DVec3::X, 1.0);
    let mut simulation = Simulation::new(a, vec![added], Time(0.001)).unwrap();
    let first = simulation.bodies().next().unwrap();
    let b = particle(DVec3::ZERO, DVec3::ZERO, 1.0);
    let second = simulation.add_body(b, Vec::new()).unwrap();
    for id in [first, second] {
        simulation.set_collider(id, ball(0.5, 1.0)).unwrap();
    }
    advance(&mut simulation, 1_000);

    assert!((velocity(&simulation, first).x - 2.0 / 3.0).abs() <= 1e-12);
    assert!((velocity(&simulation, second).x - 8.0 / 3.0).abs() <= 1e-12);
}

#[derive(Debug)]
struct Unknown;
impl Shape for Unknown {}

#[test]
fn impossible_associations_are_refused() {
    let refused = |result: Result<(), SimulationError>| {
        assert!(matches!(result, Err(SimulationError::IncompatibleModel(_))));
    };
    let water = Fluid {
        density: Density(1000.0),
        viscosity: DynamicViscosity(1e-3),
    };
    let field = Acceleration(DVec3::new(0.0, 0.0, -G));
    let start = particle(DVec3::ZERO, DVec3::ZERO, 1.0);

    // Une forme sans contact géré.
    assert!(Collider::new(Arc::new(Unknown), 0.5).is_err());
    assert!(Collider::new(Arc::new(Sphere::new(1.0).unwrap()), 1.5).is_err());

    // Surface libre et immersion totale.
    let floating = || FloatingSphere::new(water.density, SurfaceHeight(0.0), field).unwrap();
    for other in [
        Box::new(SphereAddedMass::new(water.density).unwrap()) as Box<dyn ForceModel>,
        Box::new(SphereDrag::new(water).unwrap()),
        Box::new(Buoyancy::new(water.density, field).unwrap()),
    ] {
        let forces: Vec<Box<dyn ForceModel>> = vec![Box::new(floating()), other];
        refused(Simulation::new(start, forces, Time(0.01)).map(|_| ()));
    }

    // La loi lit ses dimensions dans la forme : il en faut une qui convienne.
    let drag = SphereDrag::new(water).unwrap();
    let mut simulation = Simulation::new(start, vec![Box::new(drag)], Time(0.01)).unwrap();
    let id = simulation.bodies().next().unwrap();
    refused(simulation.advance());
    assert_eq!(simulation.step(), 0);
    refused(simulation.set_collider(id, cube(0.1, 0.5)));
    refused(simulation.set_collider(id, floor(0.5)));
    simulation.set_collider(id, ball(0.1, 0.5)).unwrap();
    simulation.advance().unwrap();

    // Un champ incompatible avec un corps existant.
    refused(simulation.add_field(Box::new(floating())));
}

// ---- Pile stable sur une durée fixée (V0.5) ----

/// Tour de `levels` cubes de 10 cm de côté, `10 kg` chacun, frottement `0.5`,
/// posée avec des décalages horizontaux alternés de `offset`, pas de `1/120 s`.
fn leaning_tower(levels: usize, offset: f64) -> (Simulation, Vec<(BodyId, DVec3)>) {
    leaning_towers(1, levels, offset)
}

/// `count` tours comme [`leaning_tower`], à un mètre les unes des autres.
fn leaning_towers(count: usize, levels: usize, offset: f64) -> (Simulation, Vec<(BodyId, DVec3)>) {
    let place = |rank: usize| {
        let (tower, index) = (rank / levels, rank % levels);
        // Décalage alterné : la tour n'est pas parfaitement alignée.
        let sign = if index.is_multiple_of(2) { 1.0 } else { -1.0 };
        let shift = if index == 0 { 0.0 } else { sign * offset };
        DVec3::new(shift, tower as f64, 0.05 + 0.1 * index as f64)
    };
    let mut simulation = Simulation::new(
        particle(place(0), DVec3::ZERO, 10.0),
        Vec::new(),
        Time(1.0 / 120.0),
    )
    .unwrap();
    for index in 1..count * levels {
        simulation
            .add_body(particle(place(index), DVec3::ZERO, 10.0), Vec::new())
            .unwrap();
    }
    simulation.add_field(gravity()).unwrap();
    let ids: Vec<BodyId> = simulation.bodies().collect();
    let rough = cube(0.05, 0.0).with_friction(0.5).unwrap();
    for &id in &ids {
        simulation.set_collider(id, rough.clone()).unwrap();
    }
    let ground = floor(0.0).with_friction(0.5).unwrap();
    simulation
        .add_static(Position(DVec3::ZERO), ground)
        .unwrap();
    let placed = ids
        .iter()
        .enumerate()
        .map(|(index, &id)| (id, place(index)))
        .collect();
    (simulation, placed)
}

/// Plus grand écart à la pose et plus grande vitesse, sur `seconds` secondes.
fn drift(simulation: &mut Simulation, placed: &[(BodyId, DVec3)], seconds: f64) -> (f64, f64) {
    let steps = (seconds * 120.0).round() as u64;
    let (mut offset, mut speed) = (0.0_f64, 0.0_f64);
    for _ in 0..steps {
        simulation.advance().unwrap();
        for &(id, home) in placed {
            offset = offset.max((position(simulation, id) - home).length());
            speed = speed.max(velocity(simulation, id).length());
        }
    }
    (offset, speed)
}

/// Critère de la V0.5, long : `cargo test --release -p physics-dynamics --test
/// collisions tower -- --ignored`. Vingt cubes : une résolution par Gauss-Seidel
/// seul n'en tenait que huit.
#[test]
#[ignore = "long : à lancer avec --release"]
fn a_twenty_box_tower_stands_for_fifteen_seconds() {
    let (mut simulation, placed) = leaning_tower(20, 0.0);
    let (offset, speed) = drift(&mut simulation, &placed, 15.0);
    assert!(offset <= 1e-5, "écart maximal {offset} m");
    assert!(speed <= 1e-4, "vitesse maximale {speed} m/s");
    let report = simulation.contact_report();
    assert_eq!(report.arrested_bodies, 0);
    assert_eq!(report.unconverged_steps, 0, "{report:?}");
}

#[test]
fn a_ten_box_tower_stands_for_five_seconds() {
    let (mut simulation, placed) = leaning_tower(10, 0.0);
    let (offset, speed) = drift(&mut simulation, &placed, 5.0);
    assert!(offset <= 1e-5, "écart maximal {offset} m");
    assert!(speed <= 1e-4, "vitesse maximale {speed} m/s");
    assert_eq!(simulation.contact_report().unconverged_steps, 0);
}

/// Huit tours de dix : 960 inconnues de contact, plus que la résolution exacte
/// n'en accepte d'un bloc. Chaque tour étant résolue à part, elles tiennent comme
/// une seule ; et le résultat ne dépend pas du nombre de fils.
#[test]
fn many_towers_stand_like_one() {
    let run = |compute: Compute| {
        let (mut simulation, placed) = leaning_towers(8, 10, 0.0);
        simulation.set_compute(compute);
        let (offset, speed) = drift(&mut simulation, &placed, 0.2);
        assert!(offset <= 1e-5, "écart maximal {offset} m");
        assert!(speed <= 1e-4, "vitesse maximale {speed} m/s");
        assert_eq!(simulation.contact_report().unconverged_steps, 0);
        placed
            .iter()
            .flat_map(|&(id, _)| position(&simulation, id).to_array())
            .map(f64::to_bits)
            .collect::<Vec<_>>()
    };
    let serial = run(Compute::serial());
    assert_eq!(serial, run(Compute::with_threads(8).unwrap()));
}

#[test]
fn a_five_box_tower_stands_for_ten_seconds() {
    let (mut simulation, placed) = leaning_tower(5, 0.0);
    let (offset, speed) = drift(&mut simulation, &placed, 10.0);
    assert!(offset <= 1e-4, "écart maximal {offset} m");
    assert!(speed <= 1e-3, "vitesse maximale {speed} m/s");
    assert_eq!(simulation.contact_report().unconverged_steps, 0);
}

#[test]
#[ignore = "long : à lancer avec --release"]
fn an_off_centre_tower_stands_for_thirty_seconds() {
    // Décalages de 1 cm sur des cubes de 10 cm : le centre de masse de tout ce
    // qui est au-dessus reste dans l'appui, la tour est en équilibre.
    let (mut simulation, placed) = leaning_tower(10, 0.01);
    let (offset, speed) = drift(&mut simulation, &placed, 30.0);
    assert!(offset <= 1e-5, "écart maximal {offset} m");
    assert!(speed <= 1e-4, "vitesse maximale {speed} m/s");
    assert_eq!(simulation.contact_report().unconverged_steps, 0);
}

/// Cent vingt-cinq billes qui s'entrechoquent : assez de paires pour répartir le
/// calcul. Le résultat est le même au bit près en série et sur 2, 3 ou 8 fils.
#[test]
fn the_number_of_threads_does_not_change_the_result() {
    let run = |compute: Compute| {
        let place = |i: usize| {
            let cell = DVec3::new((i % 5) as f64, (i / 5 % 5) as f64, (i / 25) as f64);
            let speed = DVec3::new(
                ((i * 37 % 19) as f64 - 9.0) * 3.0,
                ((i * 53 % 23) as f64 - 11.0) * 3.0,
                ((i * 29 % 17) as f64 - 8.0) * 3.0,
            );
            particle(cell * 0.7, speed, 1.0 + (i % 3) as f64)
        };
        let mut simulation = Simulation::new(place(0), Vec::new(), Time(0.005)).unwrap();
        for i in 1..125 {
            simulation.add_body(place(i), Vec::new()).unwrap();
        }
        for id in simulation.bodies() {
            simulation.set_collider(id, ball(0.3, 1.0)).unwrap();
        }
        simulation.set_compute(compute);
        for _ in 0..60 {
            simulation.advance().unwrap();
        }
        simulation
            .bodies()
            .map(|id| position(&simulation, id).to_array().map(f64::to_bits))
            .collect::<Vec<_>>()
    };
    let reference = run(Compute::serial());
    for threads in [2, 3, 8] {
        assert_eq!(run(Compute::with_threads(threads).unwrap()), reference);
    }
    assert_eq!(run(Compute::new()), reference);
}

/// Un cube lancé vers le haut, sous une forte poussée, passe à 1 mm du bord bas d'un mur : rien
/// ne le touche, rien ne le freine. L'écart le plus court, entre les deux arêtes, est de biais
/// et l'arrêtait net.
#[test]
fn a_cube_passes_beside_an_edge_without_slowing_down() {
    let block = |half: DVec3| Collider::new(Arc::new(Cuboid::new(half).unwrap()), 0.0).unwrap();
    let play = |wall: bool, fast: bool, z: f64| {
        let body = particle(DVec3::Z * z, DVec3::Z, 70.0);
        let push = UniformGravity::new(Acceleration(DVec3::Z * 160.0)).unwrap();
        let mut simulation =
            Simulation::new(body, vec![Box::new(push)], Time(1.0 / 120.0)).unwrap();
        let id = simulation.bodies().next().unwrap();
        (simulation.set_collider(id, block(DVec3::splat(0.1)))).unwrap();
        if wall {
            let edge = Position(DVec3::new(0.201, 0.0, 1.75));
            (simulation.add_static(edge, block(DVec3::new(0.1, 0.1, 0.5)))).unwrap();
        }
        if fast {
            simulation.use_fast_contacts(1, 31.0);
        }
        advance(&mut simulation, 6);
        position(&simulation, id)
    };
    for k in 0..80 {
        let (fast, z) = (k % 2 == 1, 1.05 + 0.0025 * f64::from(k / 2));
        let (free, beside) = (play(false, fast, z), play(true, fast, z));
        assert!(
            (free - beside).length() < 1e-9,
            "{fast} {z} : {free} {beside}"
        );
    }
}
