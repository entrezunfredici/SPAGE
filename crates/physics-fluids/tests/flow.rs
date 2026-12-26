//! Comparaisons à des solutions exactes et à la cavité de Ghia et al. (1982).
//! Tolérances et références : `.agents/validation/reference-cases.md`,
//! « Fluides ».

use std::f64::consts::PI;

use engine_core::{Compute, DVec3};
use physics_fluids::{Boundary, Flow, Fluid, FluidError, Grid};

const PERIODIC: [Boundary; 3] = [Boundary::Periodic; 3];

/// Avance jusqu'à `end` (s) en `steps` pas égaux.
fn run(flow: &mut Flow, end: f64, steps: usize) {
    for _ in 0..steps {
        flow.step(end / steps as f64).unwrap();
    }
    assert!((flow.time() - end).abs() < 1e-9 * end);
}

/// Écarts quadratiques moyens de la vitesse (m/s) et de la pression (Pa).
fn errors(
    flow: &Flow,
    velocity: impl Fn(DVec3) -> DVec3,
    pressure: impl Fn(DVec3) -> f64,
) -> [f64; 2] {
    let grid = flow.grid();
    let n = grid.len();
    let u: f64 = (0..3)
        .flat_map(|a| {
            flow.velocity(a)
                .iter()
                .enumerate()
                .map(move |(i, u)| (a, i, u))
        })
        .map(|(a, i, u)| (u - velocity(grid.face_center(a, i))[a]).powi(2))
        .sum();
    let exact: Vec<f64> = (0..n).map(|i| pressure(grid.cell_center(i))).collect();
    let mean = exact.iter().sum::<f64>() / n as f64;
    let p: f64 = flow
        .pressure()
        .iter()
        .zip(&exact)
        .map(|(p, e)| (p - (e - mean)).powi(2))
        .sum();
    [(u / n as f64).sqrt(), (p / n as f64).sqrt()]
}

/// Tourbillons de Taylor-Green dans le plan (`a`, `b`), emportés par un courant
/// uniforme : solution exacte par invariance galiléenne. Sans courant,
/// l'advection serait un pur gradient et ne serait pas éprouvée.
fn vortex_errors(cells: usize, a: usize, b: usize) -> [f64; 2] {
    let (density, nu, k) = (2.0, 0.01, 2.0 * PI);
    let mut drift = DVec3::ZERO;
    (drift[a], drift[b]) = (0.7, -0.4);
    let velocity = |x: DVec3, t: f64| {
        let x = (x - drift * t) * k;
        let mut u = drift;
        let decay = (-2.0 * nu * k * k * t).exp();
        u[a] += decay * x[a].sin() * x[b].cos();
        u[b] -= decay * x[a].cos() * x[b].sin();
        u
    };
    let mut size = [1; 3];
    (size[a], size[b]) = (cells, cells);
    let grid = Grid::new(size, [1.0 / cells as f64; 3], PERIODIC).unwrap();
    let fluid = Fluid::new(density, density * nu).unwrap();
    let mut flow = Flow::new(grid, fluid, DVec3::ZERO, |x| velocity(x, 0.0)).unwrap();
    let end = 0.5;
    run(&mut flow, end, 4 * cells);
    assert!(flow.max_divergence() < 1e-11);
    errors(
        &flow,
        |x| velocity(x, end),
        |x| {
            let x = (x - drift * end) * 2.0 * k;
            0.25 * density * (x[a].cos() + x[b].cos()) * (-4.0 * nu * k * k * end).exp()
        },
    )
}

fn assert_second_order(name: &str, coarse: [f64; 2], fine: [f64; 2]) {
    for (what, c, f) in [
        ("vitesse", coarse[0], fine[0]),
        ("pression", coarse[1], fine[1]),
    ] {
        let order = (c / f).log2();
        println!("{name}, {what} : {c:.3e} {f:.3e} ordre {order:.3}");
        assert!(
            (1.8..2.2).contains(&order),
            "{name}, {what} : ordre {order}"
        );
    }
}

#[test]
fn drifting_taylor_green_vortices_converge_at_order_two_in_every_plane() {
    for (a, b) in [(0, 1), (1, 2), (2, 0)] {
        let (coarse, fine) = (vortex_errors(32, a, b), vortex_errors(64, a, b));
        assert_second_order(&format!("plan {a}{b}"), coarse, fine);
        assert!(fine[0] < 0.02);
    }
}

/// Écoulement de Beltrami (Arnold, Beltrami, Childress) emporté par un courant :
/// `rot u = k u`, donc l'advection est le gradient de `|u|²/2` et la vitesse
/// décroît en `exp(−ν k² t)`. Les trois composantes et les neuf flux comptent.
fn beltrami_errors(cells: usize) -> [f64; 2] {
    let (density, nu, k) = (1.0, 0.01, 2.0 * PI);
    let drift = DVec3::new(0.5, -0.3, 0.4);
    let vortices = |x: DVec3, t: f64| {
        let x = (x - drift * t) * k;
        let (a, b, c) = (0.8, 0.5, 0.3);
        DVec3::new(
            a * x.z.sin() + c * x.y.cos(),
            b * x.x.sin() + a * x.z.cos(),
            c * x.y.sin() + b * x.x.cos(),
        ) * (-nu * k * k * t).exp()
    };
    let grid = Grid::new([cells; 3], [1.0 / cells as f64; 3], PERIODIC).unwrap();
    let fluid = Fluid::new(density, density * nu).unwrap();
    let mut flow = Flow::new(grid, fluid, DVec3::ZERO, |x| drift + vortices(x, 0.0)).unwrap();
    let end = 0.25;
    run(&mut flow, end, 2 * cells);
    errors(
        &flow,
        |x| drift + vortices(x, end),
        |x| -0.5 * density * vortices(x, end).length_squared(),
    )
}

#[test]
fn a_drifting_beltrami_flow_converges_at_order_two_in_three_dimensions() {
    assert_second_order("Beltrami", beltrami_errors(16), beltrami_errors(32));
}

/// Champ lisse quelconque, sans symétrie ; rendu incompressible par projection.
fn stirred(x: DVec3) -> DVec3 {
    let x = x * 2.0 * PI;
    DVec3::new(
        (x.y + 0.3).sin() + 0.5 * (2.0 * x.z).cos() + 0.2,
        (x.z + 1.1).cos() * x.x.sin(),
        0.7 * (x.x - 0.4).sin() + 0.4 * x.y.cos(),
    )
}

fn stirred_box(boundaries: [Boundary; 3], viscosity: f64) -> Flow {
    let grid = Grid::new([12, 10, 8], [1.0 / 12.0, 0.1, 0.125], boundaries).unwrap();
    let fluid = Fluid::new(1.5, viscosity).unwrap();
    Flow::new(grid, fluid, DVec3::ZERO, stirred).unwrap()
}

#[test]
fn the_velocity_is_third_order_in_time() {
    // Maillage fixé : l'écart entre pas successifs ne contient que l'erreur en
    // temps. Parois comprises, où une projection à pas fractionné perd un ordre.
    let boundaries = [Boundary::Periodic, Boundary::STILL, Boundary::STILL];
    let at = |steps| {
        let mut flow = stirred_box(boundaries, 0.01);
        run(&mut flow, 0.2, steps);
        flow
    };
    let gap = |p: &Flow, q: &Flow| -> f64 {
        (0..3)
            .flat_map(|a| p.velocity(a).iter().zip(q.velocity(a)))
            .map(|(u, v)| (u - v).powi(2))
            .sum::<f64>()
            .sqrt()
    };
    let flows = [16, 32, 64].map(at);
    let order = (gap(&flows[0], &flows[1]) / gap(&flows[1], &flows[2])).log2();
    println!("ordre en temps : {order:.3}");
    assert!((2.8..3.2).contains(&order), "ordre {order}");
}

#[test]
fn without_viscosity_only_the_time_scheme_changes_the_energy() {
    // En espace, l'advection ne crée ni ne détruit d'énergie : l'écart doit
    // disparaître avec le pas, à l'ordre 3 au moins.
    for boundaries in [PERIODIC, [Boundary::STILL; 3]] {
        let drift = |steps| {
            let mut flow = stirred_box(boundaries, 0.0);
            let start = flow.kinetic_energy();
            run(&mut flow, 0.4, steps);
            assert!(flow.max_divergence() < 1e-12);
            (flow.kinetic_energy() / start - 1.0).abs()
        };
        let (coarse, fine) = (drift(32), drift(64));
        println!("énergie : {coarse:.3e} {fine:.3e}");
        assert!(coarse < 1e-3);
        assert!(coarse / fine > 7.0, "rapport {}", coarse / fine);
    }
}

/// Plus grand écart à la loi de Bernoulli, en part de `ρ U²/2`, dans des
/// tourbillons permanents sans viscosité.
fn bernoulli_error(cells: usize) -> f64 {
    let (density, k) = (1000.0, 2.0 * PI);
    let h = 1.0 / cells as f64;
    let grid = Grid::new([cells, cells, 1], [h; 3], PERIODIC).unwrap();
    let fluid = Fluid::new(density, 0.0).unwrap();
    let vortices = |x: DVec3| {
        let x = x * k;
        DVec3::new(x.x.sin() * x.y.cos(), -x.x.cos() * x.y.sin(), 0.0)
    };
    let mut flow = Flow::new(grid, fluid, DVec3::ZERO, vortices).unwrap();
    run(&mut flow, 0.1, cells);
    let pressure = flow.pressure();
    // `p + ρ u²/2` ne dépend que de la ligne de courant : `ρ (1/2 − ψ²)`, avec
    // `ψ = sin(kx) sin(ky)`, à une constante près.
    let gaps: Vec<f64> = (0..grid.len())
        .map(|i| {
            let [x, y] = [i % cells, i / cells];
            let mean = |axis: usize, j: usize| {
                let u = flow.velocity(axis);
                0.5 * (u[i] + u[j])
            };
            let u = mean(0, (x + 1) % cells + y * cells);
            let v = mean(1, x + (y + 1) % cells * cells);
            let at = grid.cell_center(i) * k;
            let stream = at.x.sin() * at.y.sin();
            let head = pressure[i] / density + 0.5 * (u * u + v * v);
            head - (0.5 - stream * stream)
        })
        .collect();
    let mean = gaps.iter().sum::<f64>() / gaps.len() as f64;
    gaps.iter()
        .map(|g| 2.0 * (g - mean).abs())
        .fold(0.0, f64::max)
}

#[test]
fn a_steady_flow_without_viscosity_obeys_bernoulli() {
    let (coarse, fine) = (bernoulli_error(32), bernoulli_error(64));
    assert!(fine < 0.005, "{fine}");
    assert!(coarse / fine > 3.5, "{coarse}, {fine}");
}

#[test]
fn a_periodic_flow_keeps_its_momentum() {
    let mut flow = stirred_box(PERIODIC, 0.01);
    let total =
        |flow: &Flow| -> [f64; 3] { std::array::from_fn(|a| flow.velocity(a).iter().sum::<f64>()) };
    let start = total(&flow);
    run(&mut flow, 0.4, 40);
    for (p, q) in total(&flow).iter().zip(start) {
        assert!((p - q).abs() < 1e-10, "{p} au lieu de {q}");
    }
}

#[test]
fn a_fluid_at_rest_carries_its_weight() {
    // Boîte fermée : p = ρ g (H/2 − z), exact car linéaire.
    let grid = Grid::new([6, 5, 10], [0.1; 3], [Boundary::STILL; 3]).unwrap();
    let water = Fluid::new(1000.0, 1e-3).unwrap();
    let gravity = DVec3::new(0.0, 0.0, -9.81);
    let mut flow = Flow::new(grid, water, gravity, |_| DVec3::ZERO).unwrap();
    run(&mut flow, 10.0, 10);
    for axis in 0..3 {
        assert!(flow.velocity(axis).iter().all(|u| u.abs() < 1e-12));
    }
    for (i, p) in flow.pressure().iter().enumerate() {
        let expected = 1000.0 * 9.81 * (0.5 - grid.cell_center(i).z);
        assert!((p - expected).abs() < 1e-8, "{p} au lieu de {expected}");
    }
}

/// Conduite plane : l'écoulement va selon `along`, les parois sont en travers de
/// `across`. Hauteur 1 m.
fn channel(along: usize, across: usize, cells: usize, top_speed: f64) -> Grid {
    let mut size = [1; 3];
    (size[along], size[across]) = (3, cells);
    let mut high = DVec3::ZERO;
    high[along] = top_speed;
    let mut boundaries = PERIODIC;
    boundaries[across] = Boundary::Walls {
        low: DVec3::ZERO,
        high,
    };
    Grid::new(size, [1.0 / cells as f64; 3], boundaries).unwrap()
}

#[test]
fn channel_flows_reach_couette_and_poiseuille() {
    // u = U y + G y (1 − y) / (2 ν). Le schéma ajoute exactement G h² / (8 ν) :
    // la paroi est à une demi-maille du premier point.
    let (nu, push, speed) = (0.5, 2.0, 0.3);
    for (along, across) in [(0, 1), (1, 2), (2, 0), (0, 2)] {
        let grid = channel(along, across, 12, speed);
        let mut force = DVec3::ZERO;
        force[along] = push;
        let fluid = Fluid::new(1.0, nu).unwrap();
        let mut flow = Flow::new(grid, fluid, force, |_| DVec3::ZERO).unwrap();
        // Le transitoire le plus lent décroît en exp(−ν π² t).
        run(&mut flow, 8.0, 4000);
        for (i, u) in flow.velocity(along).iter().enumerate() {
            let y = grid.face_center(along, i)[across];
            let exact = speed * y + push * y * (1.0 - y) / (2.0 * nu);
            let expected = exact + push / (144.0 * 8.0 * nu);
            assert!((u - expected).abs() < 1e-10, "{u} au lieu de {expected}");
        }
    }
}

#[test]
fn a_shear_layer_between_walls_decays_at_the_discrete_rate() {
    // sin(π y) reste un mode propre du schéma, de taux 4 ν sin²(π h/2) / h².
    let (cells, nu, steps) = (16, 0.1, 100);
    let grid = channel(0, 1, cells, 0.0);
    let fluid = Fluid::new(1.0, nu).unwrap();
    let shape = |p: DVec3| DVec3::new((PI * p.y).sin(), 0.0, 0.0);
    let mut flow = Flow::new(grid, fluid, DVec3::ZERO, shape).unwrap();
    let dt = 0.5 / steps as f64;
    let h = 1.0 / cells as f64;
    let z = -4.0 * nu * ((PI * h / 2.0).sin() / h).powi(2) * dt;
    let factor = (1.0 + z + z * z / 2.0 + z * z * z / 6.0).powi(steps);
    run(&mut flow, 0.5, steps as usize);
    for (i, u) in flow.velocity(0).iter().enumerate() {
        let expected = factor * shape(grid.face_center(0, i)).x;
        assert!((u - expected).abs() < 1e-12);
    }
    let exact = (-nu * PI * PI * 0.5).exp();
    assert!((factor / exact - 1.0).abs() < 2e-3);
}

/// Vitesse horizontale sur l'axe vertical de la cavité entraînée : `y`, puis
/// `Re = 100` et `Re = 1000`. Ghia, Ghia et Shin 1982, tableau I (transcription).
const GHIA: [[f64; 3]; 15] = [
    [0.9766, 0.84123, 0.65928],
    [0.9688, 0.78871, 0.57492],
    [0.9609, 0.73722, 0.51117],
    [0.9531, 0.68717, 0.46604],
    [0.8516, 0.23151, 0.33304],
    [0.7344, 0.00332, 0.18719],
    [0.6172, -0.13641, 0.05702],
    [0.5000, -0.20581, -0.06080],
    [0.4531, -0.21090, -0.10648],
    [0.2813, -0.15662, -0.27805],
    [0.1719, -0.10150, -0.38289],
    [0.1016, -0.06434, -0.29730],
    [0.0703, -0.04775, -0.22220],
    [0.0625, -0.04192, -0.20196],
    [0.0547, -0.03717, -0.18109],
];

/// Plus grand écart au tableau, une fois l'écoulement établi.
fn cavity_error(cells: usize, reynolds: usize) -> f64 {
    let walls = [
        Boundary::STILL,
        Boundary::Walls {
            low: DVec3::ZERO,
            high: DVec3::X,
        },
        Boundary::Periodic,
    ];
    let h = 1.0 / cells as f64;
    let grid = Grid::new([cells, cells, 1], [h; 3], walls).unwrap();
    let fluid = Fluid::new(1.0, 1.0 / reynolds as f64).unwrap();
    let mut flow = Flow::new(grid, fluid, DVec3::ZERO, |_| DVec3::ZERO).unwrap();
    // Établi quand la vitesse ne change plus de 1e-5 m/s par seconde.
    loop {
        let before = flow.velocity(0).to_vec();
        let start = flow.time();
        while flow.time() < start + 1.0 {
            flow.step(0.9 * flow.max_time_step()).unwrap();
        }
        let change = before
            .iter()
            .zip(flow.velocity(0))
            .map(|(p, q)| (p - q).abs())
            .fold(0.0, f64::max);
        if change < 1e-5 * (flow.time() - start) {
            break;
        }
        assert!(flow.time() < 300.0, "pas d'écoulement établi : {change}");
    }
    // `cells` est pair : la colonne de faces du milieu est exactement en x = 0,5.
    let column: Vec<f64> = (0..cells)
        .map(|j| flow.velocity(0)[grid.index([cells / 2, j, 0]).unwrap()])
        .collect();
    let error = GHIA
        .iter()
        .map(|row| {
            // Interpolation cubique sur quatre centres de mailles.
            let s = row[0] / h - 0.5;
            let first = (s.floor() as usize).saturating_sub(1).min(cells - 4);
            let u: f64 = (first..first + 4)
                .map(|i| {
                    let weight: f64 = (first..first + 4)
                        .filter(|&j| j != i)
                        .map(|j| (s - j as f64) / (i as f64 - j as f64))
                        .product();
                    weight * column[i]
                })
                .sum();
            let expected = row[if reynolds == 100 { 1 } else { 2 }];
            println!("y = {:.4} : {u:.5} (Ghia {expected:.5})", row[0]);
            (u - expected).abs()
        })
        .fold(0.0, f64::max);
    println!(
        "Re {reynolds}, {cells} mailles, t = {:.0} s : {error:.4}",
        flow.time()
    );
    error
}

#[test]
fn the_driven_cavity_matches_ghia_at_reynolds_100() {
    assert!(cavity_error(64, 100) < 0.01);
}

#[test]
fn the_driven_cavity_approaches_ghia_at_reynolds_1000() {
    let (coarse, fine) = (cavity_error(32, 1000), cavity_error(64, 1000));
    assert!(fine < 0.03 && fine < 0.5 * coarse, "{coarse} puis {fine}");
}

#[test]
#[ignore = "long : à lancer avec --release"]
fn the_driven_cavity_matches_ghia_at_reynolds_1000() {
    assert!(cavity_error(128, 1000) < 0.015);
}

#[test]
fn the_number_of_threads_does_not_change_a_bit() {
    let grid = Grid::new(
        [24, 16, 12],
        [0.05; 3],
        [Boundary::Periodic, Boundary::STILL, Boundary::Periodic],
    )
    .unwrap();
    let fluid = Fluid::new(1.0, 0.01).unwrap();
    let results = [1, 2, 8].map(|threads| {
        let mut flow = Flow::new(grid, fluid, DVec3::X, stirred)
            .unwrap()
            .with_compute(Compute::with_threads(threads).unwrap());
        run(&mut flow, 0.05, 5);
        let mut bits: Vec<u64> = flow.pressure().iter().map(|p| p.to_bits()).collect();
        for axis in 0..3 {
            bits.extend(flow.velocity(axis).iter().map(|u| u.to_bits()));
        }
        bits
    });
    assert!(results[0] == results[1] && results[0] == results[2]);
}

#[test]
fn invalid_inputs_are_refused_without_effect() {
    let still = [Boundary::STILL; 3];
    assert!(Grid::new([0, 4, 4], [0.1; 3], still).is_err());
    assert!(Grid::new([usize::MAX, 2, 2], [0.1; 3], still).is_err());
    assert!(Grid::new([4; 3], [0.1, 0.0, 0.1], still).is_err());
    let leaking = Boundary::Walls {
        low: DVec3::X,
        high: DVec3::ZERO,
    };
    assert!(Grid::new([4; 3], [0.1; 3], [leaking; 3]).is_err());
    assert!(Fluid::new(0.0, 1.0).is_err());
    assert!(Fluid::new(1.0, -1.0).is_err());
    assert!(Fluid::new(1.0, f64::NAN).is_err());

    let grid = Grid::new([4; 3], [0.1; 3], still).unwrap();
    let fluid = Fluid::new(1.0, 0.1).unwrap();
    assert!(Flow::new(grid, fluid, DVec3::NAN, stirred).is_err());
    assert!(Flow::new(grid, fluid, DVec3::ZERO, |_| DVec3::NAN).is_err());

    let mut flow = Flow::new(grid, fluid, DVec3::ZERO, stirred).unwrap();
    let before = flow.velocity(0).to_vec();
    let limit = flow.max_time_step();
    assert!(flow.step(0.0).is_err());
    assert!(flow.step(f64::NAN).is_err());
    assert!(matches!(
        flow.step(1.01 * limit),
        Err(FluidError::UnstableTimeStep { .. })
    ));
    assert_eq!(flow.velocity(0), before);
    assert_eq!(flow.time(), 0.0);
    flow.step(limit).unwrap();
}

#[test]
#[ignore = "mesure de performance, à lancer en --release"]
fn probe_step_cost() {
    for (cells, steps) in [
        ([128, 128, 1], 50),
        ([32; 3], 20),
        ([64; 3], 5),
        ([128; 3], 2),
    ] {
        for threads in [1, 8] {
            let spacing = [1.0 / cells[0] as f64; 3];
            let grid = Grid::new(cells, spacing, PERIODIC).unwrap();
            let fluid = Fluid::new(1.0, 1e-3).unwrap();
            let mut flow = Flow::new(grid, fluid, DVec3::ZERO, stirred)
                .unwrap()
                .with_compute(Compute::with_threads(threads).unwrap());
            let start = std::time::Instant::now();
            for _ in 0..steps {
                flow.step(0.5 * flow.max_time_step()).unwrap();
            }
            let cost = start.elapsed().as_secs_f64() * 1e3 / steps as f64;
            println!("{cells:?}, {threads} fils : {cost:.2} ms par pas");
        }
    }
}
