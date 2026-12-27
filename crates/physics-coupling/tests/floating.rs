//! Corps d'une simulation dans un liquide à surface libre ou dans l'air. Cas « Fluides » de
//! `.agents/validation/reference-cases.md`.

use std::{f64::consts::PI, sync::Arc};

use engine_core::quantities::{Acceleration, Mass, Position, Time, Velocity};
use engine_core::{BodyId, Collider, DVec3, Particle, Plane, Simulation, Sphere};
use physics_coupling::Floating;
use physics_dynamics::UniformGravity;
use physics_fluids::{Body, Boundary, Flow, Fluid, FreeSurfaceFlow, Grid, LiquidHeat};
use physics_thermal::Substance;

const DOWN: DVec3 = DVec3::new(0.0, 0.0, -engine_core::EARTH_GRAVITY);
const LEVEL: f64 = 0.43;
const RADIUS: f64 = 0.15;
const STEP: f64 = 0.005;

/// Cuve de 0,8 m remplie jusqu'à `LEVEL`.
fn water() -> FreeSurfaceFlow {
    let grid = Grid::new([16; 3], [0.05; 3], [Boundary::STILL; 3]).unwrap();
    let water = grid.fractions(|x| LEVEL - x.z);
    FreeSurfaceFlow::new(grid, 1000.0, DOWN, water, |_| DVec3::ZERO).unwrap()
}

/// Boule de densité `density` à la hauteur `z`, dans une simulation avec un fond.
fn scene(density: f64, z: f64, step: f64) -> (Floating, Simulation, BodyId) {
    let mass = 4.0 / 3.0 * PI * RADIUS.powi(3) * 1000.0 * density;
    let at = DVec3::new(0.4, 0.4, z);
    let ball = Particle::new(Position(at), Velocity(DVec3::ZERO), Mass(mass)).unwrap();
    let gravity = UniformGravity::new(Acceleration(DOWN)).unwrap();
    let mut simulation = Simulation::new(ball, vec![Box::new(gravity)], Time(step)).unwrap();
    let id = simulation.bodies().next().unwrap();
    let shape = Arc::new(Sphere::new(RADIUS).unwrap());
    simulation
        .set_collider(id, Collider::new(shape, 0.0).unwrap())
        .unwrap();
    let floor = Collider::new(Arc::new(Plane::new(DVec3::Z).unwrap()), 0.0).unwrap();
    simulation.add_static(Position(DVec3::ZERO), floor).unwrap();
    let mut floating = Floating::new(water()).unwrap();
    floating.attach(&simulation, id).unwrap();
    (floating, simulation, id)
}

#[test]
fn a_ball_of_the_simulation_floats_at_its_level() {
    let (mut floating, mut simulation, id) = scene(0.5, LEVEL, STEP);
    for _ in 0..100 {
        floating.advance(&mut simulation).unwrap();
    }
    let moved = simulation.body(id).unwrap().position().0 - DVec3::new(0.4, 0.4, LEVEL);
    assert!(moved.length() < 2e-3, "{moved} m");
    assert!((floating.flow().time() - simulation.time().0).abs() < 1e-9);
}

/// Plus grand écart, en 0,3 s, entre la boule de la simulation et le même corps
/// avancé par le liquide seul.
fn gap_to_the_flow_alone(step: f64) -> f64 {
    let (mut floating, mut simulation, id) = scene(0.5, LEVEL + 0.05, step);
    let mut alone = water();
    let mass = simulation.body(id).unwrap().mass().0;
    let at = DVec3::new(0.4, 0.4, LEVEL + 0.05);
    alone.add_body(Body::new(&Sphere::new(RADIUS).unwrap(), mass, at).unwrap());
    let mut most: f64 = 0.0;
    for _ in 0..(0.3 / step).round() as usize {
        floating.advance(&mut simulation).unwrap();
        alone.advance(step).unwrap();
        let gap = simulation.body(id).unwrap().position().0 - alone.bodies()[0].position;
        most = most.max(gap.length());
    }
    most
}

#[test]
fn a_dropped_ball_moves_like_the_same_body_of_the_flow() {
    // Sans contact ni autre force, la simulation refait le mouvement du liquide.
    let gap = gap_to_the_flow_alone(STEP);
    assert!(gap < 1e-6, "{gap:e} m");
}

#[test]
fn a_liquid_advanced_every_other_step_gives_nearly_the_same_motion() {
    let run = |stride: usize, density: f64, z: f64| {
        let (floating, mut simulation, id) = scene(density, z, STEP);
        let mut floating = floating.with_stride(stride);
        let mut heights = Vec::new();
        for _ in 0..120 {
            floating.advance(&mut simulation).unwrap();
            heights.push(simulation.body(id).unwrap().position().0.z);
        }
        assert!((floating.flow().time() - simulation.time().0).abs() < 1e-9);
        heights
    };
    // Une boule qui flotte, et une qui tombe au fond.
    for (density, z) in [(0.5, LEVEL + 0.05), (3.0, RADIUS + 0.05)] {
        let (fine, coarse) = (run(1, density, z), run(2, density, z));
        let gap = fine.iter().zip(&coarse).map(|(a, b)| (a - b).abs());
        let gap = gap.fold(0.0, f64::max);
        println!("densité {density} : écart {gap} m");
        assert!(gap < 2e-3, "{gap} m");
    }
}

#[test]
fn a_dense_ball_sinks_and_rests_on_the_floor() {
    let (mut floating, mut simulation, id) = scene(3.0, 0.2, STEP);
    let mut push = 0.0;
    for step in 0..240 {
        floating.advance(&mut simulation).unwrap();
        let total: f64 = simulation
            .contact_impulses()
            .iter()
            .filter(|c| c.body == id)
            .map(|c| c.impulse.z)
            .sum();
        if step >= 160 {
            push += total / (80.0 * STEP);
        }
    }
    let ball = simulation.body(id).unwrap();
    assert!((ball.position().0.z - RADIUS).abs() < 1e-3, "{:?}", ball);
    assert!(ball.velocity().0.length() < 0.02, "{:?}", ball);
    // Le fond porte le poids moins la poussée d'Archimède.
    let expected = ball.mass().0 * engine_core::EARTH_GRAVITY * (1.0 - 1.0 / 3.0);
    assert!(
        (push - expected).abs() < 0.05 * expected,
        "{push} N, {expected} N"
    );
}

#[test]
fn a_failed_step_changes_nothing() {
    let (mut floating, mut simulation, id) = scene(0.5, LEVEL, STEP);
    assert!(floating.attach(&simulation, id).is_err(), "déjà plongé");
    floating.advance(&mut simulation).unwrap();
    let before = (floating.flow().time(), simulation.time().0);
    simulation.remove_body(id);
    assert!(floating.advance(&mut simulation).is_err());
    assert_eq!(before, (floating.flow().time(), simulation.time().0));
}

/// Vitesse de la boule, juste après un pas, dans la simulation et dans le liquide.
fn speeds(floating: &Floating, simulation: &Simulation, id: BodyId) -> [DVec3; 2] {
    [
        simulation.body(id).unwrap().velocity().0,
        floating.flow().bodies()[0].velocity,
    ]
}

#[test]
fn the_liquid_feels_the_floor_within_the_step() {
    // Boule légère posée au fond et tenue par un poids : le liquide doit la voir
    // arrêtée, pas en chute libre.
    let (mut floating, mut simulation, id) = scene(3.0, RADIUS + 0.02, STEP);
    let (mut most, mut passes) = (0.0_f64, 0);
    for _ in 0..80 {
        floating.advance(&mut simulation).unwrap();
        let [body, seen] = speeds(&floating, &simulation, id);
        most = most.max((body - seen).length());
        passes = passes.max(floating.passes());
    }
    // Le choc demande plusieurs passes, l'appui établi une seule.
    assert!(most < 1e-3 * 9.81 * STEP, "désaccord {most:e} m/s");
    assert!((2..12).contains(&passes), "{passes} passes");
    assert_eq!(floating.passes(), 1);
}

#[test]
fn a_light_ball_is_held_under_a_lid() {
    // Dix fois plus légère que l'eau : la masse entraînée dépasse la sienne.
    let (mut floating, mut simulation, id) = scene(0.1, 0.2, STEP);
    let lid = Collider::new(Arc::new(Plane::new(-DVec3::Z).unwrap()), 0.0).unwrap();
    simulation
        .add_static(Position(DVec3::new(0.0, 0.0, 0.37)), lid)
        .unwrap();
    let mut push = 0.0;
    for step in 0..100 {
        floating.advance(&mut simulation).unwrap();
        let [body, seen] = speeds(&floating, &simulation, id);
        assert!((body - seen).length() < 1e-3 * 9.81 * STEP, "pas {step}");
        if step >= 60 {
            let held = simulation.contact_impulses().iter();
            push -= held
                .filter(|c| c.body == id)
                .map(|c| c.impulse.z)
                .sum::<f64>();
        }
    }
    let ball = simulation.body(id).unwrap();
    assert!((ball.position().0.z - 0.22).abs() < 1e-3, "{ball:?}");
    let expected = 9.0 * ball.mass().0 * engine_core::EARTH_GRAVITY * 40.0 * STEP;
    assert!((push / expected - 1.0).abs() < 0.05, "{push}, {expected}");
}

#[test]
fn a_body_can_leave_a_tank_placed_elsewhere() {
    let (floating, mut simulation, id) = scene(0.5, LEVEL, STEP);
    let shift = DVec3::new(-3.0, 2.0, 0.0);
    drop(floating);
    let at = simulation.body(id).unwrap().position().0;
    simulation.set_position(id, Position(at + shift)).unwrap();
    let mut floating = Floating::new(water()).unwrap().at(shift);
    floating.attach(&simulation, id).unwrap();
    for _ in 0..20 {
        floating.advance(&mut simulation).unwrap();
    }
    let moved = simulation.body(id).unwrap().position().0 - at - shift;
    assert!(moved.length() < 2e-3, "{moved} m");
    assert!(floating.detach(id) && !floating.detach(id));
    // Sans le liquide, elle tombe.
    let speed = simulation.body(id).unwrap().velocity().0.z;
    floating.advance(&mut simulation).unwrap();
    let fall = simulation.body(id).unwrap().velocity().0.z - speed;
    assert!((fall + 9.81 * STEP).abs() < 1e-3, "{fall}");
}

/// Boule posée sur le fond, dans une boîte d'air de 0,8 m : déplacement en 0,4 s.
fn ball_in_air(density: f64, wind: f64) -> DVec3 {
    let (_, mut simulation, id) = scene(density / 1000.0, RADIUS, STEP);
    let start = simulation.body(id).unwrap().position().0;
    let grid = Grid::new([16; 3], [0.05; 3], [Boundary::STILL; 3]).unwrap();
    let air = Fluid::new(1.2, 1.8e-5).unwrap();
    let mut flow = Flow::new(grid, air, DOWN, |_| DVec3::ZERO)
        .and_then(|flow| flow.with_volume_error(1e-7))
        .unwrap();
    // Un ventilateur le long d'une paroi : partout, il ne ferait que monter la pression.
    flow.set_force(|x| DVec3::X * if x.x < 0.15 && x.z < 0.4 { wind } else { 0.0 })
        .unwrap();
    let mut floating = Floating::new(flow).unwrap();
    floating.attach(&simulation, id).unwrap();
    for _ in 0..80 {
        floating.advance(&mut simulation).unwrap();
    }
    assert!((floating.flow().time() - simulation.time().0).abs() < 1e-9);
    simulation.body(id).unwrap().position().0 - start
}

#[test]
fn air_lifts_a_balloon_and_blows_a_light_ball_but_not_a_heavy_one() {
    // Sans traînée, un ballon de densité moitié monterait de `½ g t² / 2` : 0,39 m.
    let balloon = ball_in_air(0.6, 0.0);
    println!("ballon {balloon:.3}");
    assert!(balloon.z > 0.1 && balloon.z < 0.4 && balloon.x.abs() < 1e-3);
    let [light, heavy] = [3.0, 3000.0].map(|density| ball_in_air(density, 20.0));
    println!("légère {light:.4}, lourde {heavy:.6}");
    assert!(light.x > 5e-3 && light.z.abs() < 5e-3);
    assert!(heavy.x > 0.0 && heavy.x < 0.01 * light.x);
}

#[test]
fn a_melting_ball_gives_its_mass_to_the_liquid() {
    // Boule de glace dans une eau à 350 K, qui conduit assez pour la fondre en quelques
    // secondes. La simulation la réduit comme le ferait un jeu.
    let ice = Substance::water().melting(101_325.0).unwrap();
    let (_, mut simulation, id) = scene(0.917, LEVEL, STEP);
    let heat = LiquidHeat::new(ice, 1.5e4).unwrap();
    let flow = water().with_heat(heat, |_| 350.0).unwrap();
    let mut floating = Floating::new(flow).unwrap();
    floating
        .attach_as(&simulation, id, |body| body.with_melting(ice, 273.0))
        .unwrap();
    let mass = |floating: &Floating| 1000.0 * floating.flow().volume();
    let start = mass(&floating) + floating.mass(id).unwrap();
    let mut gone = false;
    for _ in 0..500 {
        floating.advance(&mut simulation).unwrap();
        if floating.molten() == [id] {
            assert!(floating.absorb(id));
            simulation.remove_body(id);
            gone = true;
            break;
        }
        let left = floating.mass(id).unwrap() / simulation.body(id).unwrap().mass().0;
        if left < 0.95 {
            let mass = simulation.body(id).unwrap().mass().0 * left;
            let radius = (mass / 917.0 * 0.75 / PI).cbrt();
            let shape = Arc::new(Sphere::new(radius).unwrap());
            let collider = Collider::new(shape, 0.0).unwrap();
            simulation.reshape(id, Mass(mass), collider).unwrap();
        }
        assert!(simulation.body(id).unwrap().velocity().0.length() < 1.0);
    }
    assert!(gone && floating.bodies().is_empty());
    floating.advance(&mut simulation).unwrap();
    let end = mass(&floating);
    println!("{:.2} s, {start} kg, {end} kg", simulation.time().0);
    assert!((end / start - 1.0).abs() < 1e-4);
}
