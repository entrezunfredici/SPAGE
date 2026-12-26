//! Liquides visqueux à surface libre : solutions exactes. Tolérances et
//! références : `.agents/validation/reference-cases.md`, « Fluides ».

use std::f64::consts::{PI, TAU};

use engine_core::{Compute, Cuboid, DVec3, Shape, Sphere};
use physics_fluids::{Body, Boundary, FluidError, FreeSurfaceFlow, Grid};

const STILL: Boundary = Boundary::STILL;
const LOOP: Boundary = Boundary::Periodic;

/// Film d'épaisseur `depth` qui descend un plan incliné : plus grand écart au
/// profil établi `u = g sin θ (H y − y²/2) / ν`, rapporté à la vitesse de surface.
fn film_error(cells: usize, depth: f64) -> f64 {
    let h = 1.0 / cells as f64;
    let (viscosity, slope, steep) = (0.5, 0.3, 2.0);
    let grid = Grid::new([4, cells + 2, 1], [h, h, 1.0], [LOOP, STILL, LOOP]).unwrap();
    let water = grid.fractions(|x| depth - x.y);
    let gravity = DVec3::new(slope, -steep, 0.0);
    let mut flow = FreeSurfaceFlow::new(grid, 2.0, gravity, water, |_| DVec3::ZERO)
        .unwrap()
        .with_viscosity(2.0 * viscosity)
        .unwrap();
    // Le mode le plus lent s'amortit en 4 H² / (π² ν).
    flow.advance(12.0 * depth * depth / viscosity).unwrap();
    let top = slope * depth * depth / (2.0 * viscosity);
    (0..grid.len())
        .filter(|&i| flow.fraction()[i] > 1.0 - 1e-6)
        .map(|i| {
            let y = grid.face_center(0, i).y;
            let exact = slope * (depth * y - 0.5 * y * y) / viscosity;
            (flow.velocity(0)[i] - exact).abs() / top
        })
        .fold(0.0, f64::max)
}

#[test]
fn a_film_on_a_slope_reaches_the_nusselt_profile() {
    for depth in [0.77, 0.8, 0.83, 0.9] {
        let e = [8, 16, 32].map(|cells| film_error(cells, depth));
        println!("film, H = {depth} : {e:?}");
        assert!(e[2] < 0.01, "{e:?}");
    }
}

/// Disque lancé en rotation d'ensemble : moment cinétique restant après un tour.
fn spin_left(viscosity: Option<f64>) -> f64 {
    let (cells, h) = (40, 0.1);
    let grid = Grid::new([cells, cells, 1], [h, h, 1.0], [STILL, STILL, LOOP]).unwrap();
    let from = |x: DVec3| x - DVec3::new(2.0, 2.0, 0.0);
    let disc = grid.fractions(|x| 1.0 - from(x).truncate().length());
    let mut flow = FreeSurfaceFlow::new(grid, 1.0, DVec3::ZERO, disc, |x| {
        DVec3::new(-from(x).y, from(x).x, 0.0)
    })
    .unwrap();
    if let Some(viscosity) = viscosity {
        flow = flow.with_viscosity(viscosity).unwrap();
    }
    let spin = |flow: &FreeSurfaceFlow| -> f64 {
        let c = flow.fraction();
        let part = |i: usize, back: usize| 0.5 * (c[i] + c[i - back]);
        (0..grid.len())
            .filter(|&i| i % cells > 0 && i >= cells)
            .map(|i| {
                part(i, cells) * from(grid.face_center(1, i)).x * flow.velocity(1)[i]
                    - part(i, 1) * from(grid.face_center(0, i)).y * flow.velocity(0)[i]
            })
            .sum()
    };
    let start = spin(&flow);
    flow.advance(TAU).unwrap();
    spin(&flow) / start
}

#[test]
fn viscosity_does_not_slow_a_rigid_rotation() {
    let left = [None, Some(0.1), Some(10.0)].map(spin_left);
    println!("moment cinétique restant (sans, 0,1, 10 Pa·s) : {left:?}");
    // Sans viscosité ni pression pour le tenir, le bord se disloque : non comparé.
    assert!(left[1..].iter().all(|l| (l - 1.0).abs() < 0.01), "{left:?}");
}

/// Vague stationnaire en eau profonde : taux d'amortissement mesuré, rapporté à
/// `2 ν k²` (Lamb).
fn wave_damping(cells: usize, viscosity: f64) -> f64 {
    let (h, depth, height) = (1.0 / cells as f64, 0.97, 0.004);
    let grid = Grid::new([cells, cells * 5 / 4, 1], [h, h, 1.0], [LOOP, STILL, LOOP]).unwrap();
    let shape = |x: DVec3| (TAU * x.x).cos();
    let water = grid.fractions(|x| depth + height * shape(x) - x.y);
    let gravity = DVec3::new(0.0, -9.81, 0.0);
    let run = |viscosity: Option<f64>| {
        let mut flow =
            FreeSurfaceFlow::new(grid, 1.0, gravity, water.clone(), |_| DVec3::ZERO).unwrap();
        if let Some(viscosity) = viscosity {
            flow = flow.with_viscosity(viscosity).unwrap();
        }
        let period = TAU / (9.81 * TAU).sqrt();
        let mode = |flow: &FreeSurfaceFlow| -> f64 {
            (0..grid.len())
                .map(|i| flow.fraction()[i] * h * h * shape(grid.cell_center(i)) / 0.5)
                .sum()
        };
        // Plus grandes crêtes autour des périodes 1 et 5.
        let mut crest = [0.0f64; 2];
        for sample in 1..=5 * 64 + 16_i32 {
            flow.advance(period / 64.0).unwrap();
            for (k, crest) in [1, 5].into_iter().zip(&mut crest) {
                if (sample - 64 * k).abs() <= 16 {
                    *crest = crest.max(mode(&flow));
                }
            }
        }
        (crest[0] / crest[1]).ln() / (4.0 * period)
    };
    let own = run(None);
    let total = run(Some(viscosity));
    println!("{cells} mailles : amortissement sans viscosité {own:.4}, avec {total:.4} /s");
    total / (2.0 * viscosity * TAU * TAU)
}

#[test]
fn a_viscous_wave_fades_at_the_linear_rate() {
    let rates = [16, 32, 64].map(|cells| wave_damping(cells, 0.003));
    println!("amortissement / (2 ν k²) : {rates:?}");
    // La couche de surface freine un peu moins : terme suivant, 1 − √(ν k² / 2ω).
    let expected = 1.0 - (0.5 * 0.003 * TAU * TAU / (9.81 * TAU).sqrt()).sqrt();
    println!("attendu : {expected}");
    assert!((rates[2] / expected - 1.0).abs() < 0.05, "{rates:?}");
}

/// Boule tenue de rayon 1 au milieu d'une boîte de côté 8, qui avance ou tourne
/// lentement selon z : force et couple établis, rapportés à ceux de Stokes en milieu
/// infini, `6 π μ R U` et `8 π μ R³ Ω`.
fn stokes(cells_per_radius: usize, step: f64, speed: f64, spin: f64) -> [f64; 2] {
    let h = 1.0 / cells_per_radius as f64;
    let grid = Grid::new([8 * cells_per_radius; 3], [h; 3], [STILL; 3]).unwrap();
    let water = grid.fractions(|x| 7.8 - x.z);
    let viscosity = 5.0;
    let mut flow = FreeSurfaceFlow::new(grid, 1.0, DVec3::ZERO, water, |_| DVec3::ZERO)
        .unwrap()
        .with_volume_error(1e-8)
        .unwrap()
        .with_viscosity(viscosity)
        .unwrap();
    let mut ball = Body::new(&Sphere::new(1.0).unwrap(), 1.0, DVec3::splat(4.0))
        .unwrap()
        .holding([true; 3])
        .without_spin();
    (ball.velocity, ball.angular_velocity) = (DVec3::Z * speed, DVec3::Z * spin);
    flow.add_body(ball);
    for _ in 0..(2.0 / step) as usize {
        flow.advance(step).unwrap();
    }
    let [push, turn] = flow.bodies()[0].received();
    [
        -push.z / step / (6.0 * PI * viscosity),
        -turn.z / step / (8.0 * PI * viscosity),
    ]
}

#[test]
fn a_spinning_ball_feels_the_stokes_torque() {
    let torque = [3, 5].map(|cells| stokes(cells, 0.2, 0.0, 0.1)[1] / 0.1);
    println!("couple / Stokes : {torque:?}");
    // Les parois ajoutent un ou deux pour cent.
    assert!(torque.iter().all(|t| (1.0..1.06).contains(t)), "{torque:?}");
}

#[test]
fn a_moving_ball_feels_the_stokes_drag_whatever_the_step() {
    // Le frottement croît quand la boîte rétrécit : il est entre ceux des sphères
    // qui la contiennent et qu'elle contient, solutions exactes.
    let shell = |outer: f64| {
        let l = 1.0 / outer;
        (1.0 - l.powi(5)) / (1.0 - 2.25 * l + 2.5 * l.powi(3) - 2.25 * l.powi(5) + l.powi(6))
    };
    let bounds = [shell(4.0 * 3f64.sqrt()), shell(4.0)];
    let drag = [0.2, 0.05].map(|step| stokes(3, step, 0.01, 0.0)[0] / 0.01);
    println!("force / Stokes, deux pas : {drag:?}, bornes {bounds:?}");
    assert!(drag.iter().all(|d| *d > bounds[0] && *d < bounds[1]));
    assert!((drag[0] / drag[1] - 1.0).abs() < 0.02, "{drag:?}");
}
/// Boule libre lancée dans une goutte épaisse, sans pesanteur : quantité de
/// mouvement totale avant et après, et vitesse relative finale.
#[test]
fn a_ball_and_its_honey_share_their_momentum() {
    let grid = Grid::new([20, 14, 14], [0.1; 3], [STILL; 3]).unwrap();
    let center = DVec3::new(0.83, 0.7, 0.7);
    let honey = grid.fractions(|x| 0.5 - (x - center).length());
    let mut flow = FreeSurfaceFlow::new(grid, 1000.0, DVec3::ZERO, honey, |_| DVec3::ZERO)
        .unwrap()
        .with_viscosity(2000.0)
        .unwrap()
        .with_compute(Compute::with_threads(4).unwrap());
    let mut ball = Body::new(&Sphere::new(0.2).unwrap(), 60.0, center).unwrap();
    ball.velocity = DVec3::X * 0.5;
    flow.add_body(ball);
    flow.advance(0.6).unwrap();
    let ball = &flow.bodies()[0];
    let total = 60.0 + 1000.0 * flow.volume();
    println!(
        "vitesse finale {} pour {} partagée",
        ball.velocity.x,
        30.0 / total
    );
    assert!((ball.velocity.x * total / 30.0 - 1.0).abs() < 0.1);
}

/// Colonne qui s'effondre sur trois corps libres.
fn crowd(viscosity: f64, tension: f64, compute: Compute) -> FreeSurfaceFlow {
    let grid = Grid::new([18, 12, 12], [0.4 / 3.0; 3], [STILL; 3]).unwrap();
    let water = grid.fractions(|x| (0.5 - x.z).max((0.6 - x.x).min(1.1 - x.z)));
    let gravity = DVec3::new(0.0, 0.0, -9.81);
    let mut flow = FreeSurfaceFlow::new(grid, 1000.0, gravity, water, |_| DVec3::ZERO)
        .unwrap()
        .with_viscosity(viscosity)
        .unwrap()
        .with_surface_tension(tension)
        .unwrap()
        .with_volume_error(1e-8)
        .unwrap()
        .with_compute(compute);
    let cube = Cuboid::new(DVec3::splat(0.2)).unwrap();
    let ball = Sphere::new(0.2).unwrap();
    let bodies: [(&dyn Shape, f64, DVec3); 3] = [
        (&cube, 32.0, DVec3::new(1.55, 0.5, 0.75)),
        (&ball, 16.7, DVec3::new(1.2, 1.0, 0.7)),
        (&ball, 90.0, DVec3::new(1.9, 1.0, 0.9)),
    ];
    for (shape, mass, at) in bodies {
        flow.add_body(Body::new(shape, mass, at).unwrap());
    }
    flow
}

#[test]
fn bodies_in_viscous_liquids_never_run_away() {
    // De l'eau à la poix ; une tension forte mêle ses rides aux corps.
    let cases = [
        (1e-3, 0.07),
        (10.0, 0.07),
        (1e3, 0.07),
        (1e5, 0.07),
        (1.0, 50.0),
    ];
    let run = |(viscosity, tension)| {
        let mut flow = crowd(viscosity, tension, Compute::serial());
        // Le volume des corps, hors du liquide au départ ou presque, ne compte pas.
        flow.advance(0.1).unwrap();
        let volume = flow.volume();
        let mut quickest = 0.0f64;
        for _ in 0..14 {
            flow.advance(0.1).unwrap();
            let c = flow.fraction();
            for axis in 0..3 {
                for (u, c) in flow.velocity(axis).iter().zip(c) {
                    if *c > 0.5 {
                        quickest = quickest.max(u.abs());
                    }
                }
            }
        }
        let drift = flow.volume() / volume - 1.0;
        println!("{viscosity} Pa·s, {tension} N/m : au plus {quickest} m/s, volume {drift:e}");
        assert!(quickest < 7.0);
        assert!(drift.abs() < 2e-3);
        quickest
    };
    let quickest: Vec<f64> = std::thread::scope(|scope| {
        let handles = cases.map(|case| scope.spawn(move || run(case)));
        handles.into_iter().map(|h| h.join().unwrap()).collect()
    });
    assert!(quickest[3] < quickest[2] && quickest[2] < quickest[0]);
}

#[test]
fn threads_do_not_change_a_viscous_liquid() {
    let run = |threads| {
        let mut flow = crowd(5.0, 1.0, Compute::with_threads(threads).unwrap());
        flow.advance(0.15).unwrap();
        flow
    };
    let (one, four) = (run(1), run(4));
    assert_eq!(one.fraction(), four.fraction());
    assert!((0..3).all(|axis| one.velocity(axis) == four.velocity(axis)));
}

#[test]
fn impossible_viscosities_are_refused() {
    let grid = Grid::new([4, 4, 1], [1.0; 3], [STILL, STILL, LOOP]).unwrap();
    let water = grid.fractions(|x| 2.0 - x.y);
    let flow = FreeSurfaceFlow::new(grid, 1.0, DVec3::ZERO, water, |_| DVec3::ZERO).unwrap();
    for viscosity in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        let refused = flow.clone().with_viscosity(viscosity);
        assert!(matches!(refused, Err(FluidError::InvalidInput(_))));
    }
}
