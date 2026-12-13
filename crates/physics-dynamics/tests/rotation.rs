//! Cas « Rotation » et « Frottement » de `.agents/validation/reference-cases.md`.

use std::f64::consts::PI;
use std::sync::Arc;

use engine_core::quantities::{Acceleration, Force, Mass, Position, Time, Velocity};
use engine_core::{
    BodyId, BodyState, Collider, Compound, ConvexHull, Cuboid, DMat3, DQuat, DVec3, ForceModel,
    Part, Particle, Plane, Shape, Simulation, Sphere,
};
use physics_dynamics::UniformGravity;

const G: f64 = engine_core::EARTH_GRAVITY;

fn particle(position: DVec3, velocity: DVec3, mass: f64) -> Particle {
    Particle::new(Position(position), Velocity(velocity), Mass(mass)).unwrap()
}

fn gravity() -> Box<dyn ForceModel> {
    let field = Acceleration(DVec3::new(0.0, 0.0, -G));
    Box::new(UniformGravity::new(field).unwrap())
}

fn cuboid(x: f64, y: f64, z: f64) -> Arc<dyn Shape> {
    Arc::new(Cuboid::new(DVec3::new(x, y, z)).unwrap())
}

fn first(simulation: &Simulation) -> BodyId {
    simulation.bodies().next().unwrap()
}

fn advance(simulation: &mut Simulation, steps: u64) {
    for _ in 0..steps {
        simulation.advance().unwrap();
    }
}

/// Corps libre de 2 kg qui tourne, sans force.
fn spinning(shape: Arc<dyn Shape>, angular: DVec3, time_step: f64) -> Simulation {
    let start = particle(DVec3::ZERO, DVec3::ZERO, 2.0);
    let mut simulation = Simulation::new(start, Vec::new(), Time(time_step)).unwrap();
    let id = first(&simulation);
    simulation.set_shape(id, shape).unwrap();
    simulation
        .set_rotation(id, DQuat::IDENTITY, angular)
        .unwrap();
    simulation
}

/// Moment cinétique `R I Rᵀ ω` d'un corps, calculé depuis l'état public.
fn momentum(simulation: &Simulation, id: BodyId, shape: &dyn Shape) -> DVec3 {
    let rotation = simulation.rotation(id).unwrap();
    let mass = simulation.body(id).unwrap().mass().0;
    let inertia = shape.mass_properties().unwrap().inertia * mass;
    let frame = DMat3::from_quat(rotation.orientation);
    frame * inertia * frame.transpose() * rotation.angular_velocity
}

#[test]
fn symmetric_top_precesses_as_euler_predicts() {
    // Barreau 1 × 1 × 2 : I₁ = I₂. Dans le repère du corps, (ω₁, ω₂) tourne à
    // Ω = (I₃ - I₁) / I₁ × ω₃.
    let shape = cuboid(0.5, 0.5, 1.0);
    let inertia = shape.mass_properties().unwrap().inertia;
    let (across, axial) = (inertia.x_axis.x, inertia.z_axis.z);
    let spin = 3.0;
    let rate = (axial - across) / across * spin;
    let error = |time_step: f64| {
        let steps = (2.0 / time_step).round() as u64;
        let mut simulation = spinning(shape.clone(), DVec3::new(1.0, 0.0, spin), time_step);
        advance(&mut simulation, steps);
        let rotation = simulation.rotation(first(&simulation)).unwrap();
        let body = rotation.orientation.inverse() * rotation.angular_velocity;
        let expected = DVec3::new((rate * 2.0).cos(), (rate * 2.0).sin(), spin);
        (body - expected).length()
    };
    let (coarse, fine) = (error(0.01), error(0.005));
    assert!(coarse <= 5e-4, "{coarse}");
    // Ordre 2.
    assert!((3.8..=4.2).contains(&(coarse / fine)), "{coarse} {fine}");
}

#[test]
fn free_rotation_keeps_momentum_and_nearly_keeps_energy() {
    // Trois moments distincts, rotation proche de l'axe intermédiaire (instable).
    let shape = cuboid(0.1, 0.3, 0.6);
    let mut simulation = spinning(shape.clone(), DVec3::new(0.01, 5.0, 0.01), 0.001);
    let id = first(&simulation);
    let momentum_start = momentum(&simulation, id, shape.as_ref());
    let energy_start = simulation.mechanical_energy().0;
    let mut flipped = false;
    for _ in 0..10_000 {
        simulation.advance().unwrap();
        let rotation = simulation.rotation(id).unwrap();
        let body = rotation.orientation.inverse() * rotation.angular_velocity;
        flipped |= body.y < -4.0;
        let drift = simulation.mechanical_energy().0 / energy_start - 1.0;
        assert!(drift.abs() <= 1e-4, "{drift}");
    }
    // Effet de l'axe intermédiaire : l'objet se retourne.
    assert!(flipped);
    let end = momentum(&simulation, id, shape.as_ref());
    assert!((end - momentum_start).length() <= 1e-10 * momentum_start.length());
}

/// Couple constant autour du centre de masse.
#[derive(Debug)]
struct Torque(DVec3);

impl ForceModel for Torque {
    fn force(&self, _body: &BodyState<'_>, _time: Time) -> Force {
        Force(DVec3::ZERO)
    }

    fn torque(&self, _body: &BodyState<'_>, _time: Time) -> DVec3 {
        self.0
    }
}

#[test]
fn constant_torque_gives_a_constant_angular_acceleration() {
    // Sphère de 2 kg et 0.5 m : I = 2/5 m r² = 0.2 kg m².
    let start = particle(DVec3::ZERO, DVec3::ZERO, 2.0);
    let torque = Box::new(Torque(DVec3::new(0.0, 0.0, 0.4)));
    let mut simulation = Simulation::new(start, vec![torque], Time(0.01)).unwrap();
    let id = first(&simulation);
    let sphere = Arc::new(Sphere::new(0.5).unwrap());
    simulation.set_shape(id, sphere).unwrap();
    advance(&mut simulation, 300);
    let rotation = simulation.rotation(id).unwrap();
    assert!((rotation.angular_velocity - DVec3::new(0.0, 0.0, 6.0)).length() <= 1e-10);
    // Orientation : somme semi-implicite h² (τ/I) n (n+1) / 2 = 9.03 rad.
    let expected = DQuat::from_rotation_z(0.01 * 0.01 * 2.0 * 300.0 * 301.0 / 2.0);
    assert!(rotation.orientation.angle_between(expected) <= 1e-6);
}

#[test]
fn mass_properties_match_known_solids() {
    let half = DVec3::new(0.3, 0.2, 0.5);
    let exact = Cuboid::new(half).unwrap().mass_properties().unwrap();
    let close = |a: DMat3, b: DMat3| (a - b).to_cols_array().iter().all(|v| v.abs() <= 1e-12);

    // Les huit coins, décalés : même volume, même inertie, centre retrouvé.
    let shift = DVec3::new(2.0, -1.0, 0.5);
    let corners: Vec<DVec3> = (0..8)
        .map(|i| {
            let sign = |bit: u8| if i & bit == 0 { -1.0 } else { 1.0 };
            shift + half * DVec3::new(sign(1), sign(2), sign(4))
        })
        .collect();
    let hull = ConvexHull::new(corners).unwrap();
    let found = hull.mass_properties().unwrap();
    assert!((found.volume - exact.volume).abs() <= 1e-12);
    assert!(close(found.inertia, exact.inertia), "{found:?} {exact:?}");
    assert!((hull.center_offset() - shift).length() <= 1e-12);

    // Tétraèdre trirectangle d'arête 1 : volume 1/6, centre (1/4, 1/4, 1/4).
    let tetrahedron = ConvexHull::new(vec![DVec3::ZERO, DVec3::X, DVec3::Y, DVec3::Z]).unwrap();
    assert!((tetrahedron.volume().unwrap() - 1.0 / 6.0).abs() <= 1e-12);
    assert!((tetrahedron.center_offset() - DVec3::splat(0.25)).length() <= 1e-12);

    // Deux demi-pavés accolés reforment le pavé.
    let piece = cuboid(0.3, 0.2, 0.25);
    let parts = [-0.25, 0.25]
        .map(|z| Part {
            offset: DVec3::new(0.0, 0.0, z),
            shape: piece.clone(),
        })
        .to_vec();
    let compound = Compound::new(parts).unwrap().mass_properties().unwrap();
    assert!((compound.volume - exact.volume).abs() <= 1e-12);
    assert!(close(compound.inertia, exact.inertia));

    // Polyèdre plat : pas de volume, donc pas de rotation.
    let flat = ConvexHull::new(vec![DVec3::ZERO, DVec3::X, DVec3::Y]).unwrap();
    assert_eq!(flat.volume(), None);
    assert!((Sphere::new(1.0).unwrap().volume().unwrap() - 4.0 * PI / 3.0).abs() <= 1e-12);
}

#[test]
fn off_center_impact_keeps_both_momenta_and_energy() {
    let ball: Arc<dyn Shape> = Arc::new(Sphere::new(0.2).unwrap());
    let block = cuboid(0.3, 0.3, 0.3);
    let start = particle(DVec3::new(-2.0, 0.2, 0.1), 4.0 * DVec3::X, 1.0);
    let mut simulation = Simulation::new(start, Vec::new(), Time(0.001)).unwrap();
    let a = first(&simulation);
    let b = simulation
        .add_body(particle(DVec3::ZERO, DVec3::ZERO, 3.0), Vec::new())
        .unwrap();
    for (id, shape) in [(a, &ball), (b, &block)] {
        let collider = Collider::new(shape.clone(), 1.0).unwrap();
        simulation.set_collider(id, collider).unwrap();
    }
    // Moment cinétique total par rapport à l'origine.
    let angular = |s: &Simulation| {
        [(a, &ball), (b, &block)]
            .into_iter()
            .map(|(id, shape)| {
                let state = s.body(id).unwrap();
                let orbital = state
                    .position()
                    .0
                    .cross(state.velocity().0 * state.mass().0);
                orbital + momentum(s, id, shape.as_ref())
            })
            .sum::<DVec3>()
    };
    let (linear_start, angular_start) = (4.0 * DVec3::X, angular(&simulation));
    let energy_start = simulation.mechanical_energy().0;
    advance(&mut simulation, 800);

    let linear =
        simulation.body(a).unwrap().velocity().0 + 3.0 * simulation.body(b).unwrap().velocity().0;
    assert!((linear - linear_start).length() <= 1e-9);
    assert!((angular(&simulation) - angular_start).length() <= 1e-9);
    assert!((simulation.mechanical_energy().0 / energy_start - 1.0).abs() <= 1e-9);
    // La cible tourne.
    assert!(simulation.rotation(b).unwrap().angular_velocity.length() > 0.5);
}

/// Corps posé sur un plan incliné de `angle` qui descend vers `+x`.
fn on_incline(shape: Arc<dyn Shape>, height: f64, angle: f64, friction: f64) -> Simulation {
    let normal = DVec3::new(angle.sin(), 0.0, angle.cos());
    let start = particle(normal * height, DVec3::ZERO, 2.0);
    let mut simulation = Simulation::new(start, vec![gravity()], Time(0.001)).unwrap();
    let id = first(&simulation);
    let collider = Collider::new(shape, 0.0)
        .unwrap()
        .with_friction(friction)
        .unwrap();
    simulation.set_collider(id, collider).unwrap();
    simulation
        .set_rotation(id, DQuat::from_rotation_y(angle), DVec3::ZERO)
        .unwrap();
    let plane = Collider::new(Arc::new(Plane::new(normal).unwrap()), 0.0)
        .unwrap()
        .with_friction(friction)
        .unwrap();
    simulation.add_static(Position(DVec3::ZERO), plane).unwrap();
    simulation
}

/// Vitesse le long de la pente après 1 s.
fn slope_speed(simulation: &mut Simulation, angle: f64) -> f64 {
    advance(simulation, 1_000);
    let down = DVec3::new(angle.cos(), 0.0, -angle.sin());
    simulation.particle().velocity().0.dot(down)
}

#[test]
fn a_box_sticks_or_slides_as_coulomb_predicts() {
    // Pavé large et bas, pente de 20° : tan = 0.364.
    let angle = 20.0_f64.to_radians();
    for friction in [0.5, 0.2, 0.0] {
        let mut simulation = on_incline(cuboid(0.3, 0.3, 0.1), 0.1, angle, friction);
        let speed = slope_speed(&mut simulation, angle);
        let expected = (G * (angle.sin() - friction * angle.cos())).max(0.0);
        assert!(
            (speed - expected).abs() <= 1e-3,
            "μ {friction} : {speed} au lieu de {expected}"
        );
        // Il glisse sans basculer.
        let orientation = simulation.rotation(first(&simulation)).unwrap().orientation;
        assert!(orientation.angle_between(DQuat::from_rotation_y(angle)) <= 1e-3);
    }
}

#[test]
fn a_ball_rolls_down_at_five_sevenths() {
    let angle = 20.0_f64.to_radians();
    let radius = 0.2;
    let sphere = Arc::new(Sphere::new(radius).unwrap());
    let mut simulation = on_incline(sphere, radius, angle, 0.5);
    let speed = slope_speed(&mut simulation, angle);
    let expected = 5.0 / 7.0 * G * angle.sin();
    assert!((speed - expected).abs() <= 1e-3, "{speed} / {expected}");
    // Roulement sans glissement : ω = v / r.
    let spin = simulation
        .rotation(first(&simulation))
        .unwrap()
        .angular_velocity;
    assert!((spin.y - speed / radius).abs() <= 1e-3 / radius, "{spin}");
}

#[test]
fn a_sliding_ball_ends_up_rolling() {
    // v₀ = 3.5 m/s sans rotation : roulement à 5/7 v₀, après 2 v₀ / (7 μ g).
    let (v0, friction, radius) = (3.5, 0.3, 0.1);
    let start = particle(DVec3::new(0.0, 0.0, radius), v0 * DVec3::X, 1.0);
    let mut simulation = Simulation::new(start, vec![gravity()], Time(1e-4)).unwrap();
    let id = first(&simulation);
    let collider = |shape: Arc<dyn Shape>| {
        Collider::new(shape, 0.0)
            .unwrap()
            .with_friction(friction)
            .unwrap()
    };
    let ball = collider(Arc::new(Sphere::new(radius).unwrap()));
    simulation.set_collider(id, ball).unwrap();
    let floor = collider(Arc::new(Plane::new(DVec3::Z).unwrap()));
    simulation.add_static(Position(DVec3::ZERO), floor).unwrap();

    // À mi-parcours du glissement : v = v₀ - μ g t.
    let slip_time = 2.0 * v0 / (7.0 * friction * G);
    let half = (slip_time / 2.0 / 1e-4).round() as u64;
    advance(&mut simulation, half);
    let expected = v0 - friction * G * half as f64 * 1e-4;
    assert!((simulation.particle().velocity().0.x - expected).abs() <= 1e-3);

    advance(&mut simulation, 20_000);
    let speed = simulation.particle().velocity().0.x;
    assert!((speed - 5.0 / 7.0 * v0).abs() <= 1e-3, "{speed}");
    let spin = simulation.rotation(id).unwrap().angular_velocity;
    assert!((spin.y * radius - speed).abs() <= 1e-3);
}

#[test]
fn a_tumbling_box_loses_energy_and_stays_above_the_floor() {
    let start = particle(DVec3::new(0.0, 0.0, 1.0), DVec3::new(1.0, 0.0, 0.0), 1.0);
    let mut simulation = Simulation::new(start, vec![gravity()], Time(0.001)).unwrap();
    let id = first(&simulation);
    let shape = cuboid(0.2, 0.15, 0.1);
    let collider = |shape: Arc<dyn Shape>| {
        Collider::new(shape, 0.3)
            .unwrap()
            .with_friction(0.5)
            .unwrap()
    };
    simulation
        .set_collider(id, collider(shape.clone()))
        .unwrap();
    simulation
        .set_rotation(
            id,
            DQuat::from_euler(engine_core::EulerRot::XYZ, 0.4, 0.3, 0.2),
            DVec3::new(3.0, -2.0, 1.0),
        )
        .unwrap();
    let floor = collider(Arc::new(Plane::new(DVec3::Z).unwrap()));
    simulation.add_static(Position(DVec3::ZERO), floor).unwrap();

    let start_energy = simulation.mechanical_energy().0;
    for step in 0..4_000 {
        simulation.advance().unwrap();
        let energy = simulation.mechanical_energy().0;
        assert!(energy <= start_energy * 1.001, "pas {step} : {energy}");
        let z = simulation.particle().position().0.z;
        let orientation = simulation.rotation(id).unwrap().orientation;
        let lowest = shape
            .feature(orientation.inverse() * -DVec3::Z)
            .into_iter()
            .map(|corner| z + (orientation * corner).z)
            .fold(f64::INFINITY, f64::min);
        assert!(lowest >= -2e-3, "pas {step} : coin à {lowest}");
    }
    // Il finit immobile, posé sur une face.
    let end = simulation.particle();
    assert!(end.velocity().0.length() <= 0.02, "{end:?}");
    assert!(simulation.rotation(id).unwrap().angular_velocity.length() <= 0.1);
    let z = end.position().0.z;
    assert!(
        [0.2, 0.15, 0.1].iter().any(|h| (z - h).abs() <= 2e-3),
        "{z}"
    );
}
