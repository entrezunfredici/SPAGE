//! Corps rigides dans un liquide : solutions exactes et sphère flottante de
//! Kramer et al. (2021). Tolérances et références :
//! `.agents/validation/reference-cases.md`, « Fluides ».

use std::f64::consts::PI;

use engine_core::{Compute, Cuboid, DQuat, DVec3, Plane, Shape, Sphere};
use physics_dynamics::drag_force;
use physics_fluids::{Body, Boundary, FluidError, FreeSurfaceFlow, Grid};

const G: f64 = 9.81;
const DOWN: DVec3 = DVec3::new(0.0, 0.0, -G);
const WATER: f64 = 1000.0;

fn closed(cells: [usize; 3], h: f64) -> Grid {
    Grid::new(cells, [h; 3], [Boundary::STILL; 3]).unwrap()
}

/// Eau au repos sous le niveau `level`.
fn still(grid: Grid, level: f64) -> FreeSurfaceFlow {
    let water = grid.fractions(|x| level - x.z);
    FreeSurfaceFlow::new(grid, WATER, DOWN, water, |_| DVec3::ZERO).unwrap()
}

fn fastest(flow: &FreeSurfaceFlow) -> f64 {
    (0..3)
        .flat_map(|a| flow.velocity(a))
        .fold(0.0, |m, u| m.max(u.abs()))
}

/// Corps tenu dans une eau immobile de 0,8 m de large : force et moment moyens
/// reçus en 0,2 s.
fn held(shape: &dyn Shape, turn: DQuat, at: DVec3, level: f64, n: usize) -> [DVec3; 2] {
    let mut flow = still(closed([n; 3], 0.8 / n as f64), level);
    let mut body = Body::new(shape, 1.0, at)
        .unwrap()
        .holding([true; 3])
        .without_spin();
    body.orientation = turn;
    flow.add_body(body);
    flow.advance(0.2).unwrap();
    assert!(fastest(&flow) < 1e-8, "{:e} m/s", fastest(&flow));
    assert_eq!(flow.bodies()[0].velocity, DVec3::ZERO);
    flow.bodies()[0].received().map(|p| p / 0.2)
}

#[test]
fn still_water_pushes_a_held_body_like_archimedes() {
    let ball = Sphere::new(0.15).unwrap();
    let whole = 4.0 / 3.0 * PI * 0.15_f64.powi(3) * WATER * G;
    for (depth, expected) in [(0.2, whole), (0.0, 0.5 * whole)] {
        let at = DVec3::new(0.4, 0.4, 0.43 - depth);
        let [force, _] = held(&ball, DQuat::IDENTITY, at, 0.43, 16);
        let error = (force - DVec3::Z * expected).length() / expected;
        assert!(error < 0.01, "profondeur {depth} : {force} N, {expected} N");
    }
}

#[test]
fn still_water_rights_a_tilted_box() {
    // Section de 0,34 m sur 0,2 m qui traverse la cuve, penchée de 0,3 rad, à demi
    // immergée. Par symétrie centrale le liquide en couvre la moitié ; le centre de
    // carène vient de l'intégrale du polygone immergé.
    let shape = Cuboid::new(DVec3::new(0.17, 0.4, 0.1)).unwrap();
    let (tilt, half, tall) = (0.3_f64, 0.17_f64, 0.1);
    let turn = DQuat::from_rotation_y(tilt);
    let at = DVec3::new(0.41, 0.4, 0.43);
    // Niveau dans le repère du corps : z' = x' tan(tilt), coupé dans les flancs.
    let slope = tilt.tan();
    let area = 2.0 * half * tall;
    let x = 2.0 * half.powi(3) * slope / 3.0 / area;
    let z = (half.powi(3) * slope * slope / 3.0 - half * tall * tall) / area;
    let center = turn * DVec3::new(x, 0.0, z);
    let force = DVec3::Z * area * 0.8 * WATER * G;
    let torque = center.cross(force);
    let [push, moment] = held(&shape, turn, at, 0.43, 16);
    assert!((push - force).length() < 0.01 * force.length(), "{push} N");
    assert!(
        (moment - torque).length() < 0.02 * torque.length(),
        "{moment} N·m, {torque} N·m"
    );
}

#[test]
fn a_body_and_the_drop_around_it_fall_together() {
    let grid = closed([20, 20, 30], 0.05);
    let center = DVec3::new(0.5, 0.5, 1.0);
    let water = grid.fractions(|x| 0.3 - (x - center).length());
    let thrown = DVec3::new(0.3, 0.1, 0.4);
    let mut flow = FreeSurfaceFlow::new(grid, WATER, DOWN, water, |_| thrown).unwrap();
    let shape = Cuboid::new(DVec3::new(0.1, 0.07, 0.12)).unwrap();
    let mut body = Body::new(&shape, 2.0, center + DVec3::new(0.12, 0.0, 0.05)).unwrap();
    (body.velocity, body.orientation) = (thrown, DQuat::from_rotation_y(0.4));
    flow.add_body(body);
    flow.advance(0.25).unwrap();
    let body = &flow.bodies()[0];
    let error = (body.velocity - thrown - DOWN * 0.25).length();
    assert!(error < 1e-8, "{error:e} m/s");
    assert!(body.angular_velocity.length() < 1e-8);
}

#[test]
fn a_light_ball_released_under_water_carries_half_its_volume() {
    // Quart de boule dans le coin de la cuve : les parois sont ses plans de
    // symétrie. En milieu illimité, la masse ajoutée est la moitié du liquide
    // déplacé, d'où une accélération g (1 - s)/(s + 1/2) avec s = 0,1.
    let mut flow = still(closed([20, 20, 40], 0.05), 1.8);
    let volume = 4.0 / 3.0 * PI * 0.2_f64.powi(3);
    let ball = Body::new(
        &Sphere::new(0.2).unwrap(),
        0.25 * volume * 0.1 * WATER,
        DVec3::new(0.0, 0.0, 0.8),
    )
    .unwrap()
    .holding([true, true, false])
    .without_spin();
    flow.add_body(ball);
    flow.advance(1e-3).unwrap();
    let ratio = flow.bodies()[0].velocity.z / 1e-3 / (1.5 * G);
    assert!((ratio - 1.0).abs() < 0.03, "{ratio}");
}

/// Boule deux fois moins dense que l'eau, libre, au centre d'une cuve de 0,8 m,
/// `above` mètres au-dessus de son équilibre.
fn floating_ball(above: f64) -> FreeSurfaceFlow {
    let mut flow = still(closed([16; 3], 0.05), 0.43);
    let mass = 2.0 / 3.0 * PI * 0.15_f64.powi(3) * WATER;
    let at = DVec3::new(0.4, 0.4, 0.43 + above);
    flow.add_body(Body::new(&Sphere::new(0.15).unwrap(), mass, at).unwrap());
    flow
}

#[test]
fn a_ball_half_as_dense_as_water_floats_half_immersed() {
    let mut flow = floating_ball(0.0);
    for _ in 0..10 {
        flow.advance(0.1).unwrap();
        let moved = flow.bodies()[0].position - DVec3::new(0.4, 0.4, 0.43);
        // L'enfoncement est juste à 4 % de maille près.
        assert!(moved.length() < 0.04 * 0.05, "{moved} m");
    }
}

#[test]
fn a_dropped_ball_keeps_the_volume_and_the_symmetry_of_the_water() {
    let mut flow = floating_ball(0.1);
    let volume = flow.volume();
    let mut lowest: f64 = 1.0;
    for _ in 0..12 {
        flow.advance(0.05).unwrap();
        assert!(flow.fraction().iter().all(|c| (0.0..=1.0).contains(c)));
        let drift = flow.volume() / volume - 1.0;
        assert!(drift.abs() < 5e-4, "volume : {drift:e}");
        lowest = lowest.min(flow.bodies()[0].position.z);
    }
    // Elle plonge sous son équilibre, sans partir de côté.
    let ball = &flow.bodies()[0];
    assert!(lowest < 0.43 - 0.04, "{lowest} m");
    let aside = (ball.position - DVec3::new(0.4, 0.4, ball.position.z)).length();
    assert!(aside < 1e-6, "{aside:e} m");
}

/// Sphère de 0,3 m et de 7,056 kg lâchée `drop` m au-dessus de son équilibre, dans
/// 0,9 m d'eau : instants (s) et hauteurs, en parts de `drop`, des extrema successifs
/// jusqu'à `end`. Un quart de la sphère, dans le coin d'une cuve de 1,2 m.
fn kramer(cells_per_diameter: usize, drop: f64, end: f64) -> Vec<[f64; 2]> {
    let (diameter, depth, side) = (0.3, 0.9, 1.2);
    let h = diameter / cells_per_diameter as f64;
    let count = |length: f64| (length / h).ceil() as usize;
    let grid = closed([count(side), count(side), count(depth + 0.18)], h);
    let water = grid.fractions(|x| depth - x.z);
    let gravity = DVec3::new(0.0, 0.0, -9.82);
    let mut flow = FreeSurfaceFlow::new(grid, 998.2, gravity, water, |_| DVec3::ZERO).unwrap();
    let ball = Body::new(
        &Sphere::new(0.5 * diameter).unwrap(),
        0.25 * 7.056,
        DVec3::new(0.0, 0.0, depth + drop),
    )
    .unwrap()
    .holding([true, true, false])
    .without_spin();
    flow.add_body(ball);
    let step = 0.01;
    let (mut heights, mut extrema) = (vec![1.0], Vec::new());
    while flow.time() < end {
        flow.advance(step).unwrap();
        heights.push((flow.bodies()[0].position.z - depth) / drop);
        let n = heights.len();
        if n < 4 {
            continue;
        }
        let [a, b, c] = [heights[n - 3], heights[n - 2], heights[n - 1]];
        if (b - a) * (c - b) < 0.0 {
            // Sommet de la parabole passant par les trois points.
            let (slope, bend) = (0.5 * (c - a), c - 2.0 * b + a);
            extrema.push([
                ((n - 2) as f64 - slope / bend) * step,
                b - slope * slope / (2.0 * bend),
            ]);
        }
    }
    extrema
}

/// Compare aux premiers extrema mesurés.
fn assert_like_kramer(found: &[[f64; 2]], measured: &[[f64; 2]], most: [f64; 2]) {
    assert!(found.len() >= measured.len(), "{found:?}");
    for ([t, z], [t0, z0]) in found.iter().zip(measured) {
        assert!((t / t0 - 1.0).abs() < most[0], "{t} s, mesuré {t0} s");
        assert!((z - z0).abs() < most[1], "{z}, mesuré {z0}");
    }
}

#[test]
fn a_dropped_sphere_plunges_as_measured() {
    let found = kramer(8, 0.09, 0.45);
    assert_like_kramer(&found, &[[0.400, -0.848]], [0.02, 0.03]);
}

#[test]
#[ignore = "sphère de Kramer, trois chutes, quelques minutes"]
fn a_dropped_sphere_oscillates_as_measured() {
    // Essai 1 de chaque hauteur : deux creux et le pic qui les sépare.
    let cases = [
        (0.03, [[0.386, -0.854], [0.766, 0.630], [1.150, -0.455]]),
        (0.09, [[0.400, -0.848], [0.784, 0.640], [1.176, -0.457]]),
        (0.15, [[0.420, -0.857], [0.818, 0.669], [1.224, -0.488]]),
    ];
    for (drop, measured) in cases {
        let found = kramer(12, drop, 1.3);
        println!("{drop} m : {found:.4?}");
        assert_like_kramer(&found, &measured, [0.015, 0.07]);
    }
}

#[test]
fn threads_do_not_change_a_floating_body() {
    let run = |threads| {
        let mut flow = floating_ball(0.05).with_compute(Compute::with_threads(threads).unwrap());
        flow.advance(0.1).unwrap();
        let ball = &flow.bodies()[0];
        (ball.position, ball.velocity, flow.fraction().to_vec())
    };
    assert_eq!(run(1), run(7));
}

#[test]
fn impossible_bodies_are_refused() {
    let ball = Sphere::new(0.1).unwrap();
    assert!(Body::new(&ball, 0.0, DVec3::ZERO).is_err());
    assert!(Body::new(&ball, 1.0, DVec3::NAN).is_err());
    let plane = Plane::new(DVec3::Z).unwrap();
    assert!(Body::new(&plane, 1.0, DVec3::ZERO).is_err());
    let mut flow = floating_ball(0.0);
    flow.bodies_mut()[0].load = DVec3::splat(f64::INFINITY);
    assert!(matches!(
        flow.advance(0.1),
        Err(FluidError::InvalidInput(_))
    ));
    assert_eq!(flow.time(), 0.0);
}

/// Vitesses, après 0,8 s, d'une boule de 0,2 m et de densité 1,5 lâchée sous la
/// surface d'un liquide de viscosité 0,1 Pa·s : dans la grille avec et sans traînée,
/// puis par la loi en milieu illimité, masse ajoutée comprise.
fn sinking_ball() -> [f64; 3] {
    let (radius, start, viscosity) = (0.1, 1.7, 0.1);
    let volume = 4.0 / 3.0 * PI * radius * radius * radius;
    let shape = Sphere::new(radius).unwrap();
    let grid = |drag: bool| {
        let flow = still(closed([12, 12, 40], 0.05), start + 0.2);
        let mut flow = if drag {
            flow.with_drag(viscosity).unwrap()
        } else {
            flow
        };
        let at = DVec3::new(0.3, 0.3, start);
        flow.add_body(Body::new(&shape, 1.5 * WATER * volume, at).unwrap());
        flow.advance(0.8).unwrap();
        -flow.bodies()[0].velocity.z
    };
    let fluid = physics_dynamics::Fluid {
        density: physics_dynamics::Density(WATER),
        viscosity: physics_dynamics::DynamicViscosity(viscosity),
    };
    let (pieces, dt) = (shape.primitives().unwrap(), 1e-4);
    let mut speed = 0.0;
    for _ in 0..8000 {
        let drag = drag_force(&fluid, &pieces, DQuat::IDENTITY, DVec3::Z * speed).z;
        speed += dt * (0.5 * WATER * volume * G + drag) / (2.0 * WATER * volume);
    }
    [grid(true), grid(false), speed]
}

#[test]
fn drag_slows_a_sinking_ball() {
    let [with, without, law] = sinking_ball();
    // Quatre mailles par diamètre : la grille freine un peu le corps à elle seule.
    assert!(without > 1.05 * law, "sans traînée {without}, loi {law}");
    let ratio = with / law;
    assert!((0.82..1.0).contains(&ratio), "{with} m/s, loi {law} m/s");
}

#[test]
fn drag_takes_from_the_body_what_it_gives_to_the_liquid() {
    // Boule qui avance dans une goutte immobile, sans pesanteur.
    let momentum = |drag: bool| {
        let grid = closed([24; 3], 0.05);
        let center = DVec3::splat(0.6);
        let water = grid.fractions(|x| 0.4 - (x - center).length());
        let mut flow =
            FreeSurfaceFlow::new(grid, WATER, DVec3::ZERO, water, |_| DVec3::ZERO).unwrap();
        if drag {
            flow = flow.with_drag(50.0).unwrap();
        }
        let mut ball = Body::new(&Sphere::new(0.15).unwrap(), 30.0, center).unwrap();
        ball.velocity = DVec3::X;
        flow.add_body(ball);
        flow.advance(0.1).unwrap();
        let ball = &flow.bodies()[0];
        // Impulsion reçue du liquide, accord initial compris.
        let lost = 30.0 * (ball.velocity.x - 1.0) - ball.received()[0].x;
        assert!(lost.abs() < 1e-9, "{lost} N·s");
        // Faces d'une goutte pleine autour du corps : vitesse moyenne du liquide.
        let (mut sum, mut mass) = (0.0, 0.0);
        for i in 0..flow.grid().len() {
            let x = flow.grid().face_center(0, i);
            let away = (x - ball.position).length();
            if away > 0.2 && (x - center).length() < 0.35 {
                sum += flow.velocity(0)[i];
                mass += 1.0;
            }
        }
        [ball.velocity.x, sum / mass]
    };
    let [free, still] = momentum(false);
    let [slowed, dragged] = momentum(true);
    assert!(slowed < free - 0.05, "{slowed} m/s, {free} m/s");
    assert!(dragged > still + 0.01, "{dragged} m/s, {still} m/s");
}

#[test]
fn a_body_added_later_raises_the_level_and_leaves_no_hole() {
    let mut flow = still(closed([16; 3], 0.05), 0.43);
    flow.advance(0.01).unwrap();
    let volume = flow.volume();
    let ball = Sphere::new(0.15).unwrap();
    let held = Body::new(&ball, 1.0, DVec3::new(0.4, 0.4, 0.2)).unwrap();
    flow.add_body(held.holding([true; 3]));
    flow.advance(0.01).unwrap();
    assert!((flow.volume() / volume - 1.0).abs() < 1e-9);
    let removed = flow.remove_body(0);
    assert_eq!(removed.velocity, DVec3::ZERO);
    flow.advance(0.01).unwrap();
    assert!((flow.volume() / volume - 1.0).abs() < 1e-6);
}

#[test]
fn bodies_that_meet_under_a_breaking_wave_stay_stable() {
    // Une colonne d'eau s'effondre sur trois corps libres qui se croisent sans se
    // heurter (le liquide ignore leurs contacts) : l'eau chassée d'entre eux file
    // par des fentes plus fines que la grille.
    let grid = closed([18, 12, 12], 0.4 / 3.0);
    let water = grid.fractions(|x| (0.5 - x.z).max((0.6 - x.x).min(1.1 - x.z)));
    let flow = FreeSurfaceFlow::new(grid, WATER, DOWN, water, |_| DVec3::ZERO).unwrap();
    let mut flow = flow.with_drag(1e-3).unwrap();
    let volume = flow.volume();
    let cube = Cuboid::new(DVec3::splat(0.2)).unwrap();
    let plank = Cuboid::new(DVec3::new(0.175, 0.35, 0.125)).unwrap();
    let ball = Sphere::new(0.2).unwrap();
    let bodies: [(&dyn Shape, f64, DVec3); 3] = [
        (&cube, 32.0, DVec3::new(1.55, 0.5, 0.75)),
        (&plank, 30.0, DVec3::new(1.9, 0.8, 0.6)),
        (&ball, 16.7, DVec3::new(1.2, 1.0, 0.7)),
    ];
    for (shape, mass, at) in bodies {
        flow.add_body(Body::new(shape, mass, at).unwrap());
    }
    let mut steps = 0;
    for _ in 0..20 {
        steps += flow.advance(0.1).unwrap();
        // Une chute de 1,1 m donne 4,6 m/s ; un jet peut faire un peu plus.
        assert!(fastest(&flow) < 7.0, "{} m/s", fastest(&flow));
    }
    assert!(steps < 400, "{steps} pas");
    // Volume mesuré après l'arrivée des corps, hors du liquide au départ ou presque.
    assert!((flow.volume() / volume - 1.0).abs() < 0.05);
}

#[test]
fn random_crowds_under_a_breaking_wave_never_run_away() {
    // Quatre corps lancés au hasard, qui se traversent : bien pire qu'une vraie
    // scène, dont les contacts les séparent.
    let run = |case: u32| {
        let mut n = 1000 * case + 38;
        let mut next = || {
            n += 1;
            (f64::from(n) * 0.618_033_988_749_895).fract()
        };
        let grid = closed([18, 12, 12], 0.4 / 3.0);
        let water = grid.fractions(|x| (0.5 - x.z).max((0.6 - x.x).min(1.1 - x.z)));
        let flow = FreeSurfaceFlow::new(grid, WATER, DOWN, water, |_| DVec3::ZERO).unwrap();
        let mut flow = flow.with_compute(Compute::serial());
        flow = flow.with_drag(1e-3).unwrap();
        for k in 0..4 {
            let side = 0.12 + 0.1 * next();
            let shape: Box<dyn Shape> = if k % 2 == 0 {
                let half = DVec3::new(side, side * (0.6 + next()), side);
                Box::new(Cuboid::new(half).unwrap())
            } else {
                Box::new(Sphere::new(side).unwrap())
            };
            let mass = shape.volume().unwrap() * (100.0 + 1500.0 * next());
            let at = DVec3::new(0.7 + 1.4 * next(), 0.3 + next(), 0.4 + 0.9 * next());
            let mut body = Body::new(&*shape, mass, at).unwrap();
            body.velocity = DVec3::new(next() - 0.5, next() - 0.5, -4.0 * next());
            flow.add_body(body);
        }
        for _ in 0..12 {
            flow.advance(0.1).unwrap();
            let fastest = fastest(&flow);
            assert!(
                fastest < 15.0,
                "cas {case}, {} s : {fastest} m/s",
                flow.time()
            );
        }
    };
    std::thread::scope(|scope| {
        for case in 0..6 {
            scope.spawn(move || run(case));
        }
    });
}
