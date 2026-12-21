//! Cas « Couplage solide déformable et simulation » de
//! `.agents/validation/reference-cases.md`.

use std::sync::Arc;

use engine_core::quantities::{Acceleration, Mass, Position, Time, Velocity};
use engine_core::{
    BodyId, Collider, ConvexHull, Cuboid, DVec3, ForceModel, Integrator, Particle, Primitive,
    Simulation, Sphere,
};
use physics_coupling::{Coupling, CouplingError};
use physics_deformable::{Material, RigidBody, Solid, TetMesh};
use physics_dynamics::UniformGravity;

const G: f64 = engine_core::EARTH_GRAVITY;
const H: f64 = 5e-3;

fn solid(size: DVec3, divisions: (usize, usize, usize), young: f64) -> Coupling {
    let mesh = TetMesh::block(size, divisions).unwrap();
    let solid = Solid::new(mesh, Material::new(young, 0.3, 1000.0).unwrap());
    let state = solid.rest_state();
    Coupling::new(solid, state, H)
}

fn gravity(g: f64) -> Vec<Box<dyn ForceModel>> {
    let field = Acceleration(DVec3::new(0.0, 0.0, -g));
    vec![Box::new(UniformGravity::new(field).unwrap())]
}

fn simulation(mass: f64, at: DVec3, velocity: DVec3, g: f64) -> (Simulation, BodyId) {
    let particle = Particle::new(Position(at), Velocity(velocity), Mass(mass)).unwrap();
    let simulation = Simulation::new(particle, gravity(g), Time(H))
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
    let mut coupling = solid(DVec3::new(0.2, 0.2, 1.0), (1, 1, 6), 1e9);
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
fn lower_box_heights(carry: bool, steps: usize, drop: f64) -> Vec<f64> {
    let mut coupling = column();
    coupling.carry_weight(carry);
    let (mass, upper) = (1000.0, 1000.0);
    let (mut simulation, low) = simulation(mass, DVec3::new(0.1, 0.1, 1.1), DVec3::ZERO, G);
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
    let load = if carry { mass } else { mass + upper };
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
    let carried = lower_box_heights(true, 400, 0.0);
    let exact = lower_box_heights(false, 400, 0.0);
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
