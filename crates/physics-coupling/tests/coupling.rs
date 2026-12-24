//! Cas « Couplage solide déformable et simulation » de
//! `.agents/validation/reference-cases.md`.

use std::sync::Arc;

use engine_core::quantities::{Acceleration, Mass, Position, Time, Velocity};
use engine_core::{
    BodyId, Collider, ConvexHull, Cuboid, DVec3, ForceModel, Integrator, Particle, Primitive,
    Simulation, Sphere,
};
use physics_coupling::{Coupling, CouplingError};
use physics_deformable::{Material, RigidBody, Scheme, Solid, TetMesh};
use physics_dynamics::UniformGravity;

const G: f64 = engine_core::EARTH_GRAVITY;
const H: f64 = 5e-3;

fn solid(size: DVec3, divisions: (usize, usize, usize), young: f64) -> Coupling {
    solid_at(size, divisions, young, H)
}

fn solid_at(size: DVec3, divisions: (usize, usize, usize), young: f64, h: f64) -> Coupling {
    let mesh = TetMesh::block(size, divisions).unwrap();
    let solid = Solid::new(mesh, Material::new(young, 0.3, 1000.0).unwrap());
    let state = solid.rest_state();
    Coupling::new(solid, state, h)
}

fn gravity(g: f64) -> Vec<Box<dyn ForceModel>> {
    let field = Acceleration(DVec3::new(0.0, 0.0, -g));
    vec![Box::new(UniformGravity::new(field).unwrap())]
}

fn simulation(mass: f64, at: DVec3, velocity: DVec3, g: f64) -> (Simulation, BodyId) {
    simulation_at(mass, at, velocity, g, H)
}

fn simulation_at(mass: f64, at: DVec3, velocity: DVec3, g: f64, h: f64) -> (Simulation, BodyId) {
    let particle = Particle::new(Position(at), Velocity(velocity), Mass(mass)).unwrap();
    let simulation = Simulation::new(particle, gravity(g), Time(h))
        .unwrap()
        .with_integrator(Integrator::SemiImplicitEuler);
    let id = simulation.bodies().next().unwrap();
    (simulation, id)
}

#[test]
fn a_box_of_the_simulation_rests_on_a_deformable_column() {
    // Même cas que `rigid.rs` de `physics-deformable`, mais le corps appartient à la
    // simulation, qui lui donne sa gravité et son intégration.
    let mut coupling = solid(DVec3::new(0.2, 0.2, 1.0), (1, 1, 6), 1e9);
    coupling.loads = coupling
        .solid
        .masses()
        .iter()
        .map(|m| DVec3::new(0.0, 0.0, -m * G))
        .collect();
    coupling.fixed = (0..4).map(|i| (i, [true; 3])).collect();
    let mass = 2000.0;
    let (mut simulation, id) = simulation(mass, DVec3::new(0.1, 0.1, 1.1), DVec3::ZERO, G);
    let half = DVec3::new(0.15, 0.15, 0.1);
    simulation
        .set_collider(
            id,
            Collider::new(Arc::new(Cuboid::new(half).unwrap()), 0.0).unwrap(),
        )
        .unwrap();
    coupling.attach(id, DVec3::new(0.0, 0.0, -mass * G));
    for _ in 0..200 {
        coupling.advance(&mut simulation).unwrap();
    }
    let body = simulation.body(id).unwrap();
    let top = body.position().0.z - 0.1;
    let sunk = 1.0 - top;
    let expected = (mass * G + 0.5 * coupling.solid.mass() * G) / (1e9 * 0.04);
    assert!(
        (sunk - expected).abs() <= 0.05 * expected,
        "{sunk} m contre {expected} m"
    );
    assert!(body.velocity().0.z.abs() <= 1e-4, "{}", body.velocity().0);
    // Un pas calme n'est pas subdivisé.
    assert_eq!(coupling.substeps(), 1);
}

#[test]
fn a_ball_of_the_simulation_hitting_a_free_block_conserves_momentum() {
    let mut coupling = solid(DVec3::new(0.2, 0.2, 0.2), (2, 2, 2), 1e6);
    let (mut simulation, id) = simulation(
        5.0,
        DVec3::new(0.05, 0.1, 0.3),
        DVec3::new(0.0, 0.0, -2.0),
        0.0,
    );
    simulation
        .set_collider(
            id,
            Collider::new(Arc::new(Sphere::new(0.1).unwrap()), 0.0).unwrap(),
        )
        .unwrap();
    coupling.attach(id, DVec3::ZERO);
    let total = |coupling: &Coupling, simulation: &Simulation| {
        coupling.solid.momentum(&coupling.state) + 5.0 * simulation.body(id).unwrap().velocity().0
    };
    let p0 = total(&coupling, &simulation);
    for _ in 0..400 {
        coupling.advance(&mut simulation).unwrap();
    }
    let p = total(&coupling, &simulation);
    assert!((p - p0).length() <= 1e-6 * p0.length(), "{p} contre {p0}");
    // La boule a bien été freinée par le bloc.
    assert!(simulation.body(id).unwrap().velocity().0.z > -1.9);
}

/// Colonne encastrée de `E = 1 GPa` et `Coupling` prêt, comme dans le premier cas.
fn column() -> Coupling {
    column_at(H)
}

fn column_at(h: f64) -> Coupling {
    let mut coupling = solid_at(DVec3::new(0.2, 0.2, 1.0), (1, 1, 6), 1e9, h);
    coupling.loads = coupling
        .solid
        .masses()
        .iter()
        .map(|m| DVec3::new(0.0, 0.0, -m * G))
        .collect();
    coupling.fixed = (0..4).map(|i| (i, [true; 3])).collect();
    coupling
}

fn box_collider(half: DVec3) -> Collider {
    Collider::new(Arc::new(Cuboid::new(half).unwrap()), 0.0).unwrap()
}

#[test]
fn a_sleeping_simulation_keeps_the_coupled_body_on_the_solid() {
    let mut coupling = column();
    let mass = 2000.0;
    let (mut simulation, id) = simulation(mass, DVec3::new(0.1, 0.1, 1.1), DVec3::ZERO, G);
    simulation.use_sleeping();
    let half = DVec3::new(0.15, 0.15, 0.1);
    simulation.set_collider(id, box_collider(half)).unwrap();
    coupling.attach(id, DVec3::new(0.0, 0.0, -mass * G));
    for _ in 0..300 {
        coupling.advance(&mut simulation).unwrap();
    }
    let sunk = 1.0 - (simulation.body(id).unwrap().position().0.z - 0.1);
    let expected = (mass * G + 0.5 * coupling.solid.mass() * G) / (1e9 * 0.04);
    assert!(
        (sunk - expected).abs() <= 0.05 * expected,
        "{sunk} m contre {expected} m"
    );
}

#[test]
fn two_boxes_stacked_on_the_column_press_it_by_their_total_weight() {
    // Le corps du haut ne touche pas le solide : il pèse sur le corps du bas, le
    // seul inscrit, dont la charge doit donc compter le poids qu'il porte (sans
    // cela, chaque pas laisse un retard de `M₂ g h²/M₁` : compression doublée).
    let mut coupling = column();
    let (mass, upper) = (1000.0, 1000.0);
    let (mut simulation, low) = simulation(mass, DVec3::new(0.1, 0.1, 1.1), DVec3::ZERO, G);
    let half = DVec3::new(0.15, 0.15, 0.1);
    simulation.set_collider(low, box_collider(half)).unwrap();
    let particle = Particle::new(
        Position(DVec3::new(0.1, 0.1, 1.3)),
        Velocity(DVec3::ZERO),
        Mass(upper),
    )
    .unwrap();
    let high = simulation.add_body(particle, gravity(G)).unwrap();
    simulation.set_collider(high, box_collider(half)).unwrap();
    let carried = DVec3::new(0.0, 0.0, -(mass + upper) * G);
    coupling.attach(low, carried);
    for _ in 0..400 {
        coupling.advance(&mut simulation).unwrap();
    }
    let bottom = simulation.body(low).unwrap().position().0.z - 0.1;
    let expected = ((mass + upper) * G + 0.5 * coupling.solid.mass() * G) / (1e9 * 0.04);
    assert!(
        ((1.0 - bottom) - expected).abs() <= 0.05 * expected,
        "{} m contre {expected} m",
        1.0 - bottom
    );
    let gap = simulation.body(high).unwrap().position().0.z
        - simulation.body(low).unwrap().position().0.z;
    assert!((gap - 0.2).abs() <= 1e-3, "{gap}");
}

#[test]
fn the_carried_weight_is_counted_without_the_caller_adding_it() {
    // Même cas que ci-dessus, mais la charge inscrite est le seul poids du corps du
    // bas : `carry_weight` y ajoute l'appui du corps du haut.
    let mut coupling = column();
    coupling.carry_weight(true);
    let (mass, upper) = (1000.0, 1000.0);
    let (mut simulation, low) = simulation(mass, DVec3::new(0.1, 0.1, 1.1), DVec3::ZERO, G);
    let half = DVec3::new(0.15, 0.15, 0.1);
    simulation.set_collider(low, box_collider(half)).unwrap();
    let particle = Particle::new(
        Position(DVec3::new(0.1, 0.1, 1.3)),
        Velocity(DVec3::ZERO),
        Mass(upper),
    )
    .unwrap();
    let high = simulation.add_body(particle, gravity(G)).unwrap();
    simulation.set_collider(high, box_collider(half)).unwrap();
    coupling.attach(low, DVec3::new(0.0, 0.0, -mass * G));
    for _ in 0..400 {
        coupling.advance(&mut simulation).unwrap();
    }
    let bottom = simulation.body(low).unwrap().position().0.z - 0.1;
    let expected = ((mass + upper) * G + 0.5 * coupling.solid.mass() * G) / (1e9 * 0.04);
    assert!(
        ((1.0 - bottom) - expected).abs() <= 0.05 * expected,
        "{} m contre {expected} m",
        1.0 - bottom
    );
}

#[test]
fn the_carried_weight_is_counted_with_sleeping_enabled() {
    // Même cas que ci-dessus, mais la charge inscrite est le seul poids du corps du
    // bas : `carry_weight` y ajoute l'appui du corps du haut.
    let mut coupling = column();
    coupling.carry_weight(true);
    let (mass, upper) = (1000.0, 1000.0);
    let (mut simulation, low) = simulation(mass, DVec3::new(0.1, 0.1, 1.1), DVec3::ZERO, G);
    simulation.use_sleeping();
    let half = DVec3::new(0.15, 0.15, 0.1);
    simulation.set_collider(low, box_collider(half)).unwrap();
    let particle = Particle::new(
        Position(DVec3::new(0.1, 0.1, 1.3)),
        Velocity(DVec3::ZERO),
        Mass(upper),
    )
    .unwrap();
    let high = simulation.add_body(particle, gravity(G)).unwrap();
    simulation.set_collider(high, box_collider(half)).unwrap();
    coupling.attach(low, DVec3::new(0.0, 0.0, -mass * G));
    for _ in 0..400 {
        coupling.advance(&mut simulation).unwrap();
    }
    let bottom = simulation.body(low).unwrap().position().0.z - 0.1;
    let expected = ((mass + upper) * G + 0.5 * coupling.solid.mass() * G) / (1e9 * 0.04);
    assert!(
        ((1.0 - bottom) - expected).abs() <= 0.05 * expected,
        "{} m contre {expected} m",
        1.0 - bottom
    );
}

#[test]
fn a_cylinder_rests_on_the_column_and_a_wrong_integrator_is_refused() {
    let mut coupling = column();
    let mass = 2000.0;
    let (mut simulation, id) = simulation(mass, DVec3::new(0.1, 0.1, 1.1), DVec3::ZERO, G);
    simulation
        .set_collider(
            id,
            Collider::new(
                Arc::new(engine_core::Cylinder::new(0.1, 0.15).unwrap()),
                0.0,
            )
            .unwrap(),
        )
        .unwrap();
    coupling.attach(id, DVec3::new(0.0, 0.0, -mass * G));
    for _ in 0..200 {
        coupling.advance(&mut simulation).unwrap();
    }
    let sunk = 1.0 - (simulation.body(id).unwrap().position().0.z - 0.1);
    let expected = (mass * G + 0.5 * coupling.solid.mass() * G) / (1e9 * 0.04);
    assert!(
        (sunk - expected).abs() <= 0.05 * expected,
        "{sunk} m contre {expected} m"
    );
    let mut verlet = simulation.with_integrator(Integrator::VelocityVerlet);
    assert_eq!(
        coupling.advance(&mut verlet),
        Err(physics_coupling::CouplingError::Integrator)
    );
}

/// Le couplage et la simulation partagent un seul pas : un pas différent est refusé
/// avant tout calcul, solide et corps inchangés.
#[test]
fn a_coupling_step_different_from_the_simulation_step_is_refused() {
    let mut coupling = column_at(2.0 * H);
    let (mut simulation, id) = simulation(10.0, DVec3::new(0.1, 0.1, 1.2), DVec3::ZERO, G);
    simulation
        .set_collider(id, box_collider(DVec3::splat(0.1)))
        .unwrap();
    coupling.attach(id, DVec3::new(0.0, 0.0, -10.0 * G));
    let (solid, body) = (coupling.state.clone(), simulation.body(id));
    assert_eq!(
        coupling.advance(&mut simulation),
        Err(CouplingError::TimeStep {
            coupling: 2.0 * H,
            simulation: H
        })
    );
    assert_eq!(coupling.state, solid);
    assert_eq!(simulation.body(id), body);
    assert_eq!(simulation.step(), 0);
}

#[test]
fn a_structures_piece_rests_on_a_deformable_column() {
    use physics_structures::{Fixing, Material as Stuff, Placed, Structures};
    // Pavé d'acier de `physics-structures` posé sur la colonne : `Structures::step`
    // avance la simulation, le couplage lui donne avant cela l'impulsion du solide.
    let field = DVec3::new(0.0, 0.0, -G);
    let far = Particle::new(
        Position(DVec3::new(0.0, 0.0, 1e3)),
        Velocity(DVec3::ZERO),
        Mass(1.0),
    )
    .unwrap();
    let mut simulation = Simulation::new(far, Vec::new(), Time(H))
        .unwrap()
        .with_integrator(Integrator::SemiImplicitEuler);
    let witness = simulation.bodies().next().unwrap();
    simulation.remove_body(witness);
    simulation
        .add_field(Box::new(UniformGravity::new(Acceleration(field)).unwrap()))
        .unwrap();
    let mut structures = Structures::new(field, 0.0, 0.0);
    let half = DVec3::new(0.15, 0.15, 0.1);
    let material = Stuff::named("ACIER").unwrap();
    let shape = Arc::new(Cuboid::new(half).unwrap());
    let mass = material.density * 8.0 * half.x * half.y * half.z;
    let part = structures
        .add(
            &mut simulation,
            Placed {
                shape,
                position: DVec3::new(0.1, 0.1, 1.1),
                orientation: engine_core::DQuat::IDENTITY,
                velocity: DVec3::ZERO,
                material,
                mass,
                vertices: Vec::new(),
            },
            &[],
            Fixing::Resting,
        )
        .unwrap();
    let id = structures.body(part).unwrap();

    let mut coupling = solid(DVec3::new(0.2, 0.2, 1.0), (1, 1, 6), 1e9);
    coupling.loads = coupling
        .solid
        .masses()
        .iter()
        .map(|m| DVec3::new(0.0, 0.0, -m * G))
        .collect();
    coupling.fixed = (0..4).map(|i| (i, [true; 3])).collect();
    coupling.attach(id, DVec3::new(0.0, 0.0, -mass * G));
    for _ in 0..200 {
        coupling.couple(&mut simulation).unwrap();
        structures.step(&mut simulation).unwrap();
    }
    let (center, _) = structures.pose(&simulation, part).unwrap();
    let sunk = 1.0 - (center.z - half.z);
    let expected = (mass * G + 0.5 * coupling.solid.mass() * G) / (1e9 * 0.04);
    assert!(
        (sunk - expected).abs() <= 0.05 * expected,
        "{sunk} m contre {expected} m"
    );
}

/// Pavé d'acier de demi-côtés `half`, créé tourné de `angle` autour de z, posé sur la
/// colonne : vérifie la compression.
fn rotated_piece_rests_on_the_column(half: DVec3, angle: f64) {
    use physics_structures::{Fixing, Material as Stuff, Placed, Structures};
    // Pavé d'acier de `physics-structures` posé sur la colonne : `Structures::step`
    // avance la simulation, le couplage lui donne avant cela l'impulsion du solide.
    let field = DVec3::new(0.0, 0.0, -G);
    let far = Particle::new(
        Position(DVec3::new(0.0, 0.0, 1e3)),
        Velocity(DVec3::ZERO),
        Mass(1.0),
    )
    .unwrap();
    let mut simulation = Simulation::new(far, Vec::new(), Time(H))
        .unwrap()
        .with_integrator(Integrator::SemiImplicitEuler);
    let witness = simulation.bodies().next().unwrap();
    simulation.remove_body(witness);
    simulation
        .add_field(Box::new(UniformGravity::new(Acceleration(field)).unwrap()))
        .unwrap();
    let mut structures = Structures::new(field, 0.0, 0.0);
    let material = Stuff::named("ACIER").unwrap();
    let shape = Arc::new(Cuboid::new(half).unwrap());
    let mass = material.density * 8.0 * half.x * half.y * half.z;
    let part = structures
        .add(
            &mut simulation,
            Placed {
                shape,
                position: DVec3::new(0.1, 0.1, 1.1),
                orientation: engine_core::DQuat::from_rotation_z(angle),
                velocity: DVec3::ZERO,
                material,
                mass,
                vertices: Vec::new(),
            },
            &[],
            Fixing::Resting,
        )
        .unwrap();
    let id = structures.body(part).unwrap();

    let mut coupling = solid(DVec3::new(0.2, 0.2, 1.0), (1, 1, 6), 1e9);
    coupling.loads = coupling
        .solid
        .masses()
        .iter()
        .map(|m| DVec3::new(0.0, 0.0, -m * G))
        .collect();
    coupling.fixed = (0..4).map(|i| (i, [true; 3])).collect();
    coupling.attach(id, DVec3::new(0.0, 0.0, -mass * G));
    for _ in 0..200 {
        coupling.couple(&mut simulation).unwrap();
        structures.step(&mut simulation).unwrap();
    }
    let (center, _) = structures.pose(&simulation, part).unwrap();
    let sunk = 1.0 - (center.z - half.z);
    let expected = (mass * G + 0.5 * coupling.solid.mass() * G) / (1e9 * 0.04);
    assert!(
        (sunk - expected).abs() <= 0.05 * expected,
        "{sunk} m contre {expected} m"
    );
}

#[test]
fn a_piece_created_rotated_rests_on_a_deformable_column() {
    // 45° : l'empreinte carrée devient un losange qui couvre les quatre sommets.
    rotated_piece_rests_on_the_column(DVec3::new(0.16, 0.16, 0.1), std::f64::consts::FRAC_PI_4);
    // 90° : empreinte de 24 × 30 cm. Avant l'accélération d'Anderson du point fixe, ce
    // cas (110 kg, colonne raide) ne convergeait pas (`NotConverged`).
    rotated_piece_rests_on_the_column(DVec3::new(0.15, 0.12, 0.1), std::f64::consts::FRAC_PI_2);
}

#[test]
fn an_assembled_body_rests_on_the_column_by_its_total_weight() {
    use engine_core::{Compound, Part};
    // Dalle de `0,3 × 0,3 × 0,05 m` et poteau décentré de `0,1 × 0,1 × 0,2 m` : un
    // corps de deux formes, au centre de masse hors de la dalle. `Compound` le
    // recentre ; le couplage voit les deux formes et l'inertie complète du cœur.
    let slab = Arc::new(Cuboid::new(DVec3::new(0.15, 0.15, 0.025)).unwrap());
    let post = Arc::new(Cuboid::new(DVec3::new(0.05, 0.05, 0.1)).unwrap());
    let compound = Compound::new(vec![
        Part {
            offset: DVec3::ZERO,
            shape: slab,
        },
        Part {
            offset: DVec3::new(-0.05, 0.0, 0.125),
            shape: post,
        },
    ])
    .unwrap();
    let shift = compound.center_offset();
    let mut coupling = column();
    let mass = 800.0;
    // Dessous de la dalle sur la colonne (z = 1), dalle centrée en (0,1 ; 0,1).
    let at = DVec3::new(0.1, 0.1, 1.0 + 0.025) + shift;
    let (mut simulation, id) = simulation(mass, at, DVec3::ZERO, G);
    simulation
        .set_collider(id, Collider::new(Arc::new(compound), 0.0).unwrap())
        .unwrap();
    coupling.attach(id, DVec3::new(0.0, 0.0, -mass * G));
    for _ in 0..300 {
        coupling.advance(&mut simulation).unwrap();
    }
    let body = simulation.body(id).unwrap();
    let bottom = body.position().0.z - (shift.z + 0.025);
    let sunk = 1.0 - bottom;
    let expected = (mass * G + 0.5 * coupling.solid.mass() * G) / (1e9 * 0.04);
    assert!(
        (sunk - expected).abs() <= 0.1 * expected,
        "{sunk} m contre {expected} m"
    );
    // Le centre de masse décentré incline un peu la dalle, sans la renverser.
    let tilt = simulation
        .rotation(id)
        .unwrap()
        .orientation
        .to_scaled_axis();
    assert!(tilt.length() < 0.01, "{tilt}");
}

#[test]
fn a_body_without_a_simple_shape_is_refused() {
    let mut coupling = solid(DVec3::new(0.2, 0.2, 1.0), (1, 1, 2), 1e9);
    coupling.fixed = (0..4).map(|i| (i, [true; 3])).collect();
    // Sans forme : rien à présenter au solide.
    let (mut simulation, id) = simulation(10.0, DVec3::new(0.1, 0.1, 2.0), DVec3::ZERO, G);
    coupling.attach(id, DVec3::ZERO);
    assert!(matches!(
        coupling.couple(&mut simulation),
        Err(CouplingError::Body(_))
    ));
    // Une forme convexe sans description par dimensions : refusée de même.
    let points = vec![
        DVec3::new(-0.1, -0.1, -0.1),
        DVec3::new(0.1, -0.1, -0.1),
        DVec3::new(0.0, 0.1, -0.1),
        DVec3::new(0.0, 0.0, 0.1),
    ];
    simulation
        .set_collider(
            id,
            Collider::new(Arc::new(ConvexHull::new(points).unwrap()), 0.0).unwrap(),
        )
        .unwrap();
    assert!(matches!(
        coupling.couple(&mut simulation),
        Err(CouplingError::Body(_))
    ));
}

/// Boule de 10 kg lancée à 10 m/s sur un bloc mou encastré à sa base.
fn brutal_impact(young: f64, h: f64) -> (Coupling, Simulation, BodyId) {
    let mesh = TetMesh::block(DVec3::new(0.4, 0.4, 0.2), (4, 4, 2)).unwrap();
    let block = Solid::new(mesh, Material::new(young, 0.3, 1000.0).unwrap());
    let state = block.rest_state();
    let mut coupling = Coupling::new(block, state, h);
    coupling.fixed = (0..coupling.state.positions.len())
        .filter(|&i| coupling.state.positions[i].z == 0.0)
        .map(|i| (i, [true; 3]))
        .collect();
    let mass = 10.0;
    let ball = Particle::new(
        Position(DVec3::new(0.21, 0.19, 0.30)),
        Velocity(DVec3::Z * -10.0),
        Mass(mass),
    )
    .unwrap();
    let mut simulation = Simulation::new(ball, gravity(G), Time(h))
        .unwrap()
        .with_integrator(Integrator::SemiImplicitEuler);
    let id = simulation.bodies().next().unwrap();
    let collider = Collider::new(Arc::new(Sphere::new(RADIUS).unwrap()), 0.0).unwrap();
    simulation.set_collider(id, collider).unwrap();
    coupling.attach(id, DVec3::Z * -mass * G);
    (coupling, simulation, id)
}

const RADIUS: f64 = 0.08;

/// Quand le solide subdivise son pas, la simulation n'en fait qu'un : les deux
/// doivent pourtant mettre la boule au même endroit et à la même vitesse. La
/// référence est le solide avancé seul depuis le même état.
#[test]
fn a_subdivided_step_leaves_the_body_where_the_solid_put_it() {
    let h = 1.0 / 120.0;
    let (mut coupling, mut simulation, id) = brutal_impact(1.5e5, h);
    let mut most = 1;
    for step in 0..6 {
        let ball = simulation.body(id).unwrap();
        let shape = Primitive::Sphere { radius: RADIUS };
        let mut alone = RigidBody::new(shape, ball.mass().0, ball.position().0).unwrap();
        alone.velocity = ball.velocity().0;
        alone.angular_velocity = simulation.rotation(id).unwrap().angular_velocity;
        alone.load = DVec3::Z * -ball.mass().0 * G;
        let mut alone = [alone];
        let mut state = coupling.state.clone();
        let report = coupling
            .solid
            .step_with_bodies_report(
                &mut state,
                &coupling.loads,
                &coupling.fixed,
                h,
                coupling.scheme,
                &[],
                &mut alone,
                coupling.friction,
            )
            .unwrap();
        coupling.advance(&mut simulation).unwrap();
        assert_eq!(coupling.substeps(), report.substeps);
        most = most.max(report.substeps);
        let ball = simulation.body(id).unwrap();
        let gap = (ball.position().0 - alone[0].center).length();
        let slip = (ball.velocity().0 - alone[0].velocity).length();
        assert!(gap <= 1e-12, "pas {step} : {gap} m d'écart");
        assert!(slip <= 1e-12, "pas {step} : {slip} m/s d'écart");
    }
    assert!(most > 1, "aucun pas subdivisé : le cas ne teste rien");
}

/// Un pas couplé est tout ou rien : si la simulation échoue après le solide, les
/// deux reprennent leur état au bit près, et la suite est celle d'un calcul où
/// l'échec n'a pas eu lieu.
#[test]
fn a_failing_simulation_step_undoes_the_solid_step() {
    let run = |fail: bool| {
        let (mut coupling, mut simulation, id) = brutal_impact(1e6, 1e-3);
        for step in 0..40 {
            if fail && step == 30 {
                // Corps dont la position dépasse le plus grand nombre fini.
                let lost = Particle::new(
                    Position(DVec3::X * f64::MAX),
                    Velocity(DVec3::X * f64::MAX),
                    Mass(1.0),
                )
                .unwrap();
                let lost = simulation.add_body(lost, Vec::new()).unwrap();
                let solid = coupling.state.clone();
                let body = simulation.body(id);
                assert!(matches!(
                    coupling.advance(&mut simulation),
                    Err(CouplingError::Simulation(_))
                ));
                assert_eq!(coupling.state, solid);
                assert_eq!(simulation.body(id), body);
                // Déjà annulé : il ne reste rien à défaire.
                assert!(!coupling.undo(&mut simulation));
                simulation.remove_body(lost);
            }
            coupling.advance(&mut simulation).unwrap();
        }
        (coupling.state, simulation.body(id), simulation.rotation(id))
    };
    assert_eq!(run(true), run(false));
}

/// Hauteur du corps du bas à chaque pas pour la pile de deux boîtes : `carry` compte le
/// poids porté automatiquement (retard d'un pas), sinon l'appelant donne le poids total
/// d'emblée (exact, sans retard).
fn lower_box_heights(carry: bool, predict: bool, steps: usize, drop: f64) -> Vec<f64> {
    lower_box_heights_at(carry, predict, steps, drop, H)
}

fn lower_box_heights_at(carry: bool, predict: bool, steps: usize, drop: f64, h: f64) -> Vec<f64> {
    lower_box_heights_tol(
        carry,
        predict,
        steps,
        drop,
        h,
        None,
        Scheme::BackwardEuler,
        0.0,
    )
}

/// Comme `lower_box_heights_at`, avec des tolérances de Newton et de gradient conjugué
/// données (`None` : celles par défaut).
#[allow(clippy::too_many_arguments)]
fn lower_box_heights_tol(
    carry: bool,
    predict: bool,
    steps: usize,
    drop: f64,
    h: f64,
    tolerance: Option<(f64, f64)>,
    scheme: Scheme,
    beta: f64,
) -> Vec<f64> {
    let mut coupling = column_at(h);
    coupling.scheme = scheme;
    coupling.solid = coupling.solid.with_damping(0.0, beta).unwrap();
    if let Some((newton, cg)) = tolerance {
        coupling.solid = coupling.solid.with_tolerance(newton, cg).unwrap();
    }
    coupling.carry_weight(carry);
    coupling.carry_weight_predicted(predict);
    let (mass, upper) = (1000.0, 1000.0);
    let (mut simulation, low) = simulation_at(mass, DVec3::new(0.1, 0.1, 1.1), DVec3::ZERO, G, h);
    let half = DVec3::new(0.15, 0.15, 0.1);
    simulation.set_collider(low, box_collider(half)).unwrap();
    let particle = Particle::new(
        Position(DVec3::new(0.1, 0.1, 1.3 + drop)),
        Velocity(DVec3::ZERO),
        Mass(upper),
    )
    .unwrap();
    let high = simulation.add_body(particle, gravity(G)).unwrap();
    simulation.set_collider(high, box_collider(half)).unwrap();
    let load = if carry || predict { mass } else { mass + upper };
    coupling.attach(low, DVec3::new(0.0, 0.0, -load * G));
    (0..steps)
        .map(|_| {
            coupling.advance(&mut simulation).unwrap();
            simulation.body(low).unwrap().position().0.z
        })
        .collect()
}

/// Retard du poids porté, mesuré. Pile de deux boîtes au contact dès le départ : avec
/// `carry_weight`, le premier pas n'a encore aucune mesure d'appui (le corps du haut
/// n'est pas compté), ce qui lance une oscillation de la colonne ; la référence sans
/// retard reçoit le poids total d'emblée. Mesuré à `h = 5 ms` : l'écart culmine à
/// `2,8e-4 m` (38 % du creux maximal de `7,2e-4 m`) au pas 8, oscille avec la période
/// de la colonne (16 pas), puis disparaît : `5,6e-8 m` après 400 pas. Le régime établi est
/// donc exact ; seul le transitoire du départ est faussé (un corps qui se pose plus tard
/// n'est compté qu'avec un pas de retard). Corriger le premier pas demande de connaître
/// les appuis avant d'avancer la simulation, ce que le cœur ne donne pas.
#[test]
fn the_carried_weight_lag_is_a_start_up_transient_and_the_steady_state_is_exact() {
    let carried = lower_box_heights(true, false, 400, 0.0);
    let exact = lower_box_heights(false, false, 400, 0.0);
    let sag = 1.1 - exact.iter().copied().fold(f64::MAX, f64::min);
    let worst = carried
        .iter()
        .zip(&exact)
        .map(|(a, b)| (a - b).abs())
        .fold(0.0, f64::max);
    assert!(
        worst <= 0.5 * sag,
        "écart {worst:e} m pour un creux de {sag:e} m"
    );
    assert!(
        (carried[399] - exact[399]).abs() <= 1e-6,
        "{:e}",
        (carried[399] - exact[399]).abs()
    );
}

/// Avec `carry_weight_predicted`, le poids du corps du haut est connu dès le premier pas
/// (`Simulation::preview_support`). Mesuré à `h = 5 ms` : le premier pas coïncide avec la
/// référence à `1e-14 m` près (le mode en retard s'en écarte de `6e-5 m`), le maximum de
/// l'écart passe de `2,8e-4 m` à `1,8e-4 m` et son énergie baisse nettement. L'écart ne
/// disparaît pas : la référence donne une charge constante, alors que le mode prédit
/// transmet aussi l'inertie réelle du corps du haut, ce qui est un autre transitoire,
/// plus court et plus faible, et non une erreur.
#[test]
fn the_predicted_carried_weight_has_no_start_up_lag() {
    let lagged = lower_box_heights(true, false, 400, 0.0);
    let predicted = lower_box_heights(true, true, 400, 0.0);
    let exact = lower_box_heights(false, false, 400, 0.0);
    let gap = |a: &[f64]| a.iter().zip(&exact).map(|(a, b)| a - b).collect::<Vec<_>>();
    let energy = |g: &[f64]| g.iter().map(|d| d * d).sum::<f64>();
    let (lag, pred) = (gap(&lagged), gap(&predicted));
    eprintln!(
        "énergie de l'écart : retard {:e}, prédit {:e}",
        energy(&lag),
        energy(&pred)
    );
    assert!(pred[0].abs() <= 1e-12, "premier pas : {:e}", pred[0]);
    assert!(
        lag[0].abs() >= 1e-5,
        "le mode en retard doit s'écarter au premier pas"
    );
    assert!(energy(&pred) <= 0.5 * energy(&lag));
    assert!(pred[399].abs() <= 1e-6);
}

/// Mesure (65 s, ignorée) : erreur de chaque mode à `h = 5 ms` contre la même pile à
/// `h/10` en mode prédit. Résultats : énergie de l'erreur 1,2e-6 (retard), 1,8e-6 (prédit),
/// 1,9e-6 (charge constante) ; maximum 3,1e-4, 4,2e-4 et 4,5e-4 m. À `h/10`, les modes
/// diffèrent de 4e-5 m seulement. L'erreur à `5 ms` vient donc surtout du pas de temps,
/// pas du mode de poids porté, et le mode prédit n'est pas plus proche de la référence.
#[test]
#[ignore = "sonde"]
fn probe_fine_reference() {
    let n = 400;
    let fine = lower_box_heights_at(true, true, n * 10, 0.0, H / 10.0);
    let err = |a: &[f64]| {
        (0..n)
            .map(|i| (a[i] - fine[i * 10 + 9]).powi(2))
            .sum::<f64>()
    };
    let mx = |a: &[f64]| {
        (0..n)
            .map(|i| (a[i] - fine[i * 10 + 9]).abs())
            .fold(0.0, f64::max)
    };
    for (name, c, p) in [
        ("retard", true, false),
        ("prédit", true, true),
        ("constant", false, false),
    ] {
        let a = lower_box_heights(c, p, n, 0.0);
        eprintln!("RÉF {name} E={:e} max={:e}", err(&a), mx(&a));
    }
    let fine_lag = lower_box_heights_at(true, false, n * 10, 0.0, H / 10.0);
    let fine_exact = lower_box_heights_at(false, false, n * 10, 0.0, H / 10.0);
    let d = |a: &[f64]| {
        (0..n)
            .map(|i| (a[i * 10 + 9] - fine[i * 10 + 9]).abs())
            .fold(0.0, f64::max)
    };
    eprintln!(
        "fin: retard-vs-prédit {:e}, constant-vs-prédit {:e}",
        d(&fine_lag),
        d(&fine_exact)
    );
}

/// Mesure (ignorée) : ordre de convergence en `h` de la hauteur du corps du bas, pile de
/// deux boîtes, mode en retard, à `t = 0,2 s`, contre `h = 0,125 ms`.
#[test]
#[ignore = "sonde"]
fn probe_step_order() {
    let t_end = 0.2;
    let at = |h: f64| {
        let n = (t_end / h).round() as usize;
        *lower_box_heights_at(true, false, n, 0.0, h).last().unwrap()
    };
    let reference = at(H / 40.0);
    let mut previous = f64::NAN;
    for k in [1.0, 2.0, 4.0, 8.0] {
        let e = (at(H / k) - reference).abs();
        eprintln!(
            "ORDRE h = {:e} : erreur {e:e}, rapport {:.2}",
            H / k,
            previous / e
        );
        previous = e;
    }
}

/// Mesure (ignorée) : ordre en `h` d'une grandeur intégrée en temps, la hauteur moyenne
/// du corps du bas sur `[0, 0,2 s]` (moyenne des échantillons de chaque pas), mode en retard
/// et mode prédit, contre `h = 0,125 ms`.
#[test]
#[ignore = "sonde"]
fn probe_integrated_order() {
    let t_end = 0.2;
    for predict in [false, true] {
        let mean = |h: f64| {
            let n = (t_end / h).round() as usize;
            let v = lower_box_heights_at(true, predict, n, 0.0, h);
            v.iter().sum::<f64>() / n as f64
        };
        let reference = mean(H / 40.0);
        let mut previous = f64::NAN;
        for k in [1.0, 2.0, 4.0, 8.0] {
            let e = (mean(H / k) - reference).abs();
            eprintln!(
                "INTEGRE predit={predict} h = {:e} : erreur {e:e}, rapport {:.2}",
                H / k,
                previous / e
            );
            previous = e;
        }
    }
}

/// Mesure (ignorée) : la référence à `h/40` est-elle convergée ? Hauteur moyenne sur
/// `[0, 0,2 s]`, mode en retard, tolérances serrées (`1e-12`, `1e-28`) ou par défaut,
/// pour `h = H/k`.
#[test]
#[ignore = "sonde"]
fn probe_reference_convergence() {
    let t_end = 0.2;
    let mean = |k: f64, tol: Option<(f64, f64)>| {
        let h = H / k;
        let n = (t_end / h).round() as usize;
        let v = lower_box_heights_tol(true, false, n, 0.0, h, tol, Scheme::BackwardEuler, 0.0);
        v.iter().sum::<f64>() / n as f64
    };
    let tight = Some((1e-12, 1e-28));
    for k in [10.0, 20.0, 40.0, 80.0] {
        eprintln!(
            "REF k={k} défaut {:.9e} serré {:.9e}",
            mean(k, None),
            mean(k, tight)
        );
    }
}

/// Mesure (ignorée) : d'où vient la dérive de la hauteur moyenne quand `h` baisse ?
/// Un seul corps (le second est écarté de 10 m), pile en charge constante, pile en retard,
/// pile prédite.
#[test]
#[ignore = "sonde"]
fn probe_drift_sources() {
    let t_end = 0.2;
    let cases: [(&str, bool, bool, f64); 4] = [
        ("seul", true, false, 10.0),
        ("constant", false, false, 0.0),
        ("retard", true, false, 0.0),
        ("prédit", true, true, 0.0),
    ];
    for (name, carry, predict, drop) in cases {
        let mut previous = f64::NAN;
        for k in [10.0, 20.0, 40.0, 80.0] {
            let h = H / k;
            let n = (t_end / h).round() as usize;
            let v = lower_box_heights_at(carry, predict, n, drop, h);
            let mean = v.iter().sum::<f64>() / n as f64;
            eprintln!(
                "DERIVE {name} k={k} moyenne {mean:.9e} écart {:+.2e}",
                mean - previous
            );
            previous = mean;
        }
    }
}

/// Mesure (ignorée) : la dérive de la moyenne dépend-elle du schéma du solide ? Un seul
/// corps, `BackwardEuler` (celui du couplage par défaut, d'ordre 1 et dissipatif) contre
/// `Trapezoidal` (ordre 2, conservatif), écarts successifs pour `h = H/10 … H/80`.
#[test]
#[ignore = "sonde"]
fn probe_drift_scheme() {
    let t_end = 0.2;
    for (name, scheme) in [
        ("euler", Scheme::BackwardEuler),
        ("trapèzes", Scheme::Trapezoidal),
    ] {
        let mut previous = f64::NAN;
        for k in [10.0, 20.0, 40.0, 80.0] {
            let h = H / k;
            let n = (t_end / h).round() as usize;
            let v = lower_box_heights_tol(true, false, n, 10.0, h, None, scheme, 0.0);
            let mean = v.iter().sum::<f64>() / n as f64;
            eprintln!(
                "SCHEMA {name} k={k} moyenne {mean:.9e} écart {:+.2e}",
                mean - previous
            );
            previous = mean;
        }
    }
}

/// Mesure (ignorée) : avec un solide amorti (`β` en s), la hauteur moyenne converge-t-elle
/// quand `h` baisse ? Sans amortissement la colonne oscille sans s'éteindre et la moyenne
/// sur une fenêtre fixe dépend de la phase. Un corps seul, puis la pile en retard.
#[test]
#[ignore = "sonde"]
fn probe_damped_convergence() {
    let t_end = 0.4;
    for (name, carry, drop) in [
        ("seul", true, 10.0),
        ("pile retard", true, 0.0),
        ("pile constant", false, 0.0),
    ] {
        let mut previous = f64::NAN;
        let mut last = f64::NAN;
        for k in [5.0, 10.0, 20.0, 40.0, 80.0] {
            let h = H / k;
            let n = (t_end / h).round() as usize;
            let v =
                lower_box_heights_tol(carry, false, n, drop, h, None, Scheme::BackwardEuler, 4e-3);
            let mean = v.iter().sum::<f64>() / n as f64;
            eprintln!(
                "AMORTI {name} k={k} moyenne {mean:.9e} écart {:+.2e} final {:.9e} (écart {:+.2e})",
                mean - previous,
                v[n - 1],
                v[n - 1] - last
            );
            previous = mean;
            last = v[n - 1];
        }
    }
}

/// Mesure (ignorée) : ordre en `h` du transitoire, par le premier creux (hauteur minimale
/// sur `[0, 0,1 s]`, solide amorti `β = 4e-3 s`). Écart à `h = H/80` pour `h = H/k`.
#[test]
#[ignore = "sonde"]
fn probe_peak_order() {
    let t_end = 0.1;
    let cases = [
        ("seul", true, false, 10.0),
        ("pile retard", true, false, 0.0),
        ("pile constant", false, false, 0.0),
        ("pile prédit", true, true, 0.0),
    ];
    for (name, carry, predict, drop) in cases {
        let low = |k: f64| {
            let h = H / k;
            let n = (t_end / h).round() as usize;
            lower_box_heights_tol(
                carry,
                predict,
                n,
                drop,
                h,
                None,
                Scheme::BackwardEuler,
                4e-3,
            )
            .into_iter()
            .fold(f64::MAX, f64::min)
        };
        let reference = low(160.0);
        let mut previous = f64::NAN;
        for k in [5.0, 10.0, 20.0, 40.0] {
            let e = (low(k) - reference).abs();
            eprintln!(
                "PIC {name} k={k} creux {:.9e} erreur {e:.3e} rapport {:.2}",
                low(k),
                previous / e
            );
            previous = e;
        }
    }
}

/// Colonne de 0,2 × 0,2 × 1 m en matériau thermique (`k = 50`, `c = 500`, `α` donné),
/// pied tenu, avec un pavé de la simulation posé dessus qui glisse à `v` selon x.
fn column_with_sliding_box(
    alpha: f64,
    young: f64,
    v: f64,
    friction: f64,
) -> (Coupling, Simulation, BodyId) {
    use physics_deformable::Thermal;
    let mesh = TetMesh::block(DVec3::new(0.2, 0.2, 1.0), (1, 1, 6)).unwrap();
    let material = Material::new(young, 0.3, 1000.0)
        .unwrap()
        .with_thermal(Thermal::new(50.0, 500.0, alpha).unwrap());
    let solid = Solid::new(mesh, material);
    let state = solid.rest_state();
    let mut coupling = Coupling::new(solid, state, H);
    coupling.loads = coupling
        .solid
        .masses()
        .iter()
        .map(|m| DVec3::new(0.0, 0.0, -m * G))
        .collect();
    coupling.fixed = (0..4).map(|i| (i, [true; 3])).collect();
    coupling.friction = friction;
    let mass = 2000.0;
    let (mut simulation, id) =
        simulation(mass, DVec3::new(0.1, 0.1, 1.1), DVec3::new(v, 0.0, 0.0), G);
    simulation
        .set_collider(
            id,
            Collider::new(
                Arc::new(Cuboid::new(DVec3::new(0.15, 0.15, 0.1)).unwrap()),
                0.0,
            )
            .unwrap(),
        )
        .unwrap();
    coupling.attach(id, DVec3::new(0.0, 0.0, -mass * G));
    (coupling, simulation, id)
}

/// Chaleur activée sans effet à produire (`α = 0`, ni amortissement, ni frottement) : le
/// solide avance **au bit près** comme sans `enable_thermal`, et les températures ne bougent pas.
#[test]
fn enabling_the_heat_changes_nothing_when_there_is_no_heat_to_make() {
    let (mut plain, mut sim_a, _) = column_with_sliding_box(0.0, 1e9, 0.0, 0.0);
    let (mut hot, mut sim_b, _) = column_with_sliding_box(0.0, 1e9, 0.0, 0.0);
    let n = hot.state.positions.len();
    hot.enable_thermal(vec![300.0; n], 300.0, Vec::new())
        .unwrap();
    for _ in 0..40 {
        plain.advance(&mut sim_a).unwrap();
        hot.advance(&mut sim_b).unwrap();
        assert_eq!(hot.thermal_iterations(), 1);
    }
    assert_eq!(plain.state.positions, hot.state.positions);
    assert_eq!(plain.state.velocities, hot.state.velocities);
    assert!(hot.temperatures().unwrap().iter().all(|t| *t == 300.0));
}

/// Un pavé qui glisse sur la colonne la chauffe de l'énergie que le frottement lui retire :
/// colonne raide (`E = 1e10`), `μ = 0,3`, le pavé perd `½ m (v₀² − v²)` en énergie cinétique
/// horizontale, la colonne n'en garde presque rien en cisaillement, le reste est chaleur
/// (`67,6 J` contre `67,3 J`). Ce test ne vérifie **pas** la force de frottement : le pavé
/// ralentit de `0,17 m/s²` au lieu de `μ g = 2,94 m/s²` (voir `probe_friction_vs_stiffness`).
#[test]
fn a_sliding_box_heats_the_column_by_the_energy_friction_removes() {
    let (mut coupling, mut simulation, id) = column_with_sliding_box(1.2e-5, 1e10, 1.0, 0.3);
    let n = coupling.state.positions.len();
    coupling
        .enable_thermal(vec![300.0; n], 300.0, Vec::new())
        .unwrap();
    for _ in 0..40 {
        coupling.advance(&mut simulation).unwrap();
    }
    let body = simulation.body(id).unwrap();
    let speed = body.velocity().0.x;
    let lost = 0.5 * 2000.0 * (1.0 - speed * speed);
    let heat = coupling
        .solid
        .thermal_energy(coupling.temperatures().unwrap(), 300.0)
        .unwrap();
    eprintln!("GLISSE v = {speed:.4} m/s, énergie perdue {lost:.2} J, chaleur {heat:.2} J");
    assert!(speed > 0.0 && speed < 0.99, "{speed} m/s");
    assert!(
        (heat - lost).abs() <= 0.05 * lost,
        "chaleur {heat} J contre {lost} J perdus par le pavé"
    );
    // `undo` rend les températures d'avant le dernier pas.
    let before = coupling.temperatures().unwrap().to_vec();
    coupling.advance(&mut simulation).unwrap();
    assert_ne!(before, coupling.temperatures().unwrap());
    assert!(coupling.undo(&mut simulation));
    assert_eq!(before, coupling.temperatures().unwrap());
}

/// Mesure (ignorée) : décélération du pavé et chaleur selon la raideur de la colonne.
/// `μ g = 2,94 m/s²` attendu pour un glissement franc.
#[test]
#[ignore = "sonde"]
fn probe_friction_vs_stiffness() {
    for young in [1e6, 1e7, 1e8, 1e9, 1e10] {
        let (mut coupling, mut simulation, id) = column_with_sliding_box(1.2e-5, young, 1.0, 0.3);
        let n = coupling.state.positions.len();
        coupling
            .enable_thermal(vec![300.0; n], 300.0, Vec::new())
            .unwrap();
        for _ in 0..40 {
            coupling.advance(&mut simulation).unwrap();
        }
        let speed = simulation.body(id).unwrap().velocity().0.x;
        let lost = 0.5 * 2000.0 * (1.0 - speed * speed);
        let heat = coupling
            .solid
            .thermal_energy(coupling.temperatures().unwrap(), 300.0)
            .unwrap();
        eprintln!(
            "RAIDEUR E={young:e} : v = {speed:.4} m/s, décélération {:.3} m/s², perdu {lost:.1} J, chaleur {heat:.1} J",
            (1.0 - speed) / (40.0 * H)
        );
    }
}

/// Mesure (ignorée) : décélération du pavé selon la densité de la colonne (`E = 1e10`).
#[test]
#[ignore = "sonde"]
fn probe_friction_vs_density() {
    use physics_deformable::Thermal;
    for density in [1000.0, 10_000.0, 100_000.0] {
        let mesh = TetMesh::block(DVec3::new(0.2, 0.2, 1.0), (1, 1, 6)).unwrap();
        let material = Material::new(1e10, 0.3, density)
            .unwrap()
            .with_thermal(Thermal::new(50.0, 500.0, 1.2e-5).unwrap());
        let solid = Solid::new(mesh, material);
        let state = solid.rest_state();
        let mut coupling = Coupling::new(solid, state, H);
        coupling.loads = coupling
            .solid
            .masses()
            .iter()
            .map(|m| DVec3::new(0.0, 0.0, -m * G))
            .collect();
        coupling.fixed = (0..4).map(|i| (i, [true; 3])).collect();
        coupling.friction = 0.3;
        let (mut simulation, id) = simulation(
            2000.0,
            DVec3::new(0.1, 0.1, 1.1),
            DVec3::new(1.0, 0.0, 0.0),
            G,
        );
        simulation
            .set_collider(
                id,
                Collider::new(
                    Arc::new(Cuboid::new(DVec3::new(0.15, 0.15, 0.1)).unwrap()),
                    0.0,
                )
                .unwrap(),
            )
            .unwrap();
        coupling.attach(id, DVec3::new(0.0, 0.0, -2000.0 * G));
        for step in 1..=20 {
            coupling.advance(&mut simulation).unwrap();
            if [5, 10].contains(&step) {
                let v = simulation.body(id).unwrap().velocity().0.x;
                eprintln!("  DENSITE {density:e} pas {step} : v = {v:.4}");
            }
        }
        let speed = simulation.body(id).unwrap().velocity().0.x;
        eprintln!(
            "DENSITE {density:e} : v = {speed:.4} m/s, décélération {:.3} m/s² (μ g = 2,94)",
            (1.0 - speed) / (20.0 * H)
        );
    }
}

/// Décélération (m/s²) d'un pavé de 2000 kg lancé à 1 m/s sur une colonne raide (`E = 1e10`)
/// et ancrée, de densité `density`, avec un frottement de 0,3. Mesurée sur 20 pas (0,1 m
/// parcouru) : au-delà, le centre du pavé dépasse le bord de la colonne (0,2 m de large).
fn heavy_box_deceleration(density: f64) -> f64 {
    use physics_deformable::Thermal;
    let mesh = TetMesh::block(DVec3::new(0.2, 0.2, 1.0), (1, 1, 6)).unwrap();
    let material = Material::new(1e10, 0.3, density)
        .unwrap()
        .with_thermal(Thermal::new(50.0, 500.0, 1.2e-5).unwrap());
    let solid = Solid::new(mesh, material);
    let state = solid.rest_state();
    let mut coupling = Coupling::new(solid, state, H);
    coupling.loads = coupling
        .solid
        .masses()
        .iter()
        .map(|m| DVec3::new(0.0, 0.0, -m * G))
        .collect();
    coupling.fixed = (0..4).map(|i| (i, [true; 3])).collect();
    coupling.friction = 0.3;
    let (mut simulation, id) = simulation(
        2000.0,
        DVec3::new(0.1, 0.1, 1.1),
        DVec3::new(1.0, 0.0, 0.0),
        G,
    );
    simulation
        .set_collider(
            id,
            Collider::new(
                Arc::new(Cuboid::new(DVec3::new(0.15, 0.15, 0.1)).unwrap()),
                0.0,
            )
            .unwrap(),
        )
        .unwrap();
    coupling.attach(id, DVec3::new(0.0, 0.0, -2000.0 * G));
    for _ in 0..20 {
        coupling.advance(&mut simulation).unwrap();
    }
    let speed = simulation.body(id).unwrap().velocity().0.x;
    (1.0 - speed) / (20.0 * H)
}

/// Cible de l'[ADR 0026](../../../.agents/design/adr/0026-friction-in-the-solve.md) : un
/// pavé lourd sur une colonne raide et ancrée ralentit à `μ g = 2,943 m/s²` (10 %), quelle
/// que soit la densité de la colonne. Avant le frottement dans la résolution : `0,171 / 1,618
/// / 2,474 m/s²` pour `ρ = 1e3 / 1e4 / 1e5`.
#[test]
fn a_heavy_box_on_a_stiff_anchored_column_slides_at_mu_g() {
    let expected = 0.3 * G;
    for density in [1e3, 1e4, 1e5] {
        let deceleration = heavy_box_deceleration(density);
        assert!(
            (deceleration - expected).abs() <= 0.1 * expected,
            "ρ = {density} : {deceleration} m/s² contre {expected} m/s²"
        );
    }
}

/// Mesure (ignorée) : coût et comportement du maillage symétrique sur le bloc de mousse du bac
/// à sable (1 × 1 × 0,3 m, E = 15 kPa, trapèzes, cube de 30 kg lâché de 15 cm).
#[test]
#[ignore = "sonde"]
fn probe_symmetric_mesh_on_the_soft_block() {
    use physics_deformable::{Obstacle, Thermal};
    let h = 1.0 / 120.0;
    let size = DVec3::new(1.0, 1.0, 0.3);
    for (name, symmetric, divisions) in [
        ("kuhn 4x4x2", false, (4usize, 4usize, 2usize)),
        ("symétrique 2x2x1", true, (2, 2, 1)),
        ("symétrique 4x4x2", true, (4, 4, 2)),
    ] {
        let block = if symmetric {
            TetMesh::symmetric_block(size, divisions).unwrap()
        } else {
            TetMesh::block(size, divisions).unwrap()
        };
        let rest: Vec<DVec3> = block
            .rest()
            .iter()
            .map(|p| *p - DVec3::new(0.5, 0.5, 0.0))
            .collect();
        let mesh = TetMesh::new(rest, block.tets().to_vec()).unwrap();
        let foam = Material::new(1.5e4, 0.35, 300.0)
            .unwrap()
            .with_thermal(Thermal::new(0.1, 1500.0, 1.7e-4).unwrap());
        let solid = Solid::new(mesh, foam)
            .with_damping(0.0, 2e-3)
            .and_then(|s| s.with_tolerance(1e-9, 1e-18))
            .unwrap();
        let state = solid.rest_state();
        let nodes = state.positions.len();
        let tets = solid.mesh().tets().len();
        let mut coupling = Coupling::new(solid, state, h);
        coupling.loads = coupling
            .solid
            .masses()
            .iter()
            .map(|m| DVec3::new(0.0, 0.0, -m * G))
            .collect();
        coupling
            .enable_thermal(vec![293.15; nodes], 293.15, Vec::new())
            .unwrap();
        coupling.obstacles = vec![Obstacle::plane(DVec3::ZERO, DVec3::Z).unwrap()];
        coupling.friction = std::env::var("MU")
            .ok()
            .and_then(|v| v.parse().ok())
            .unwrap_or(0.5);
        coupling.scheme = Scheme::Trapezoidal;
        coupling.carry_weight(true);
        let (mut simulation, id) =
            simulation_at(30.0, DVec3::new(0.0, 0.0, 0.75), DVec3::ZERO, G, h);
        simulation
            .set_collider(id, box_collider(DVec3::splat(0.3)))
            .unwrap();
        coupling.attach(id, DVec3::new(0.0, 0.0, -30.0 * G));
        let start = std::time::Instant::now();
        let mut lowest = f64::MAX;
        for _ in 0..480 {
            coupling.advance(&mut simulation).unwrap();
            lowest = lowest.min(simulation.body(id).unwrap().position().0.z);
        }
        let per_step = start.elapsed().as_secs_f64() * 1e3 / 480.0;
        let p = simulation.body(id).unwrap().position().0;
        let top = coupling
            .state
            .positions
            .iter()
            .map(|x| x.z)
            .fold(f64::MIN, f64::max);
        println!(
            "SYMETRIQUE {name} : {nodes} nœuds, {tets} tétraèdres, {per_step:.2} ms/pas, cube z {:.4} (creux {lowest:.4}), dérive ({:.2e}, {:.2e}), dessus du bloc {top:.4}",
            p.z, p.x, p.y
        );
    }
}
