//! Surface libre : solutions exactes et mesures de Martin et Moyce (1952).
//! Tolérances et références : `.agents/validation/reference-cases.md`,
//! « Fluides ».

use std::f64::consts::{PI, TAU};

use engine_core::{Compute, DVec3};
use physics_fluids::{Boundary, FluidError, FreeSurfaceFlow, Grid};

const G: f64 = 9.81;
const DOWN: DVec3 = DVec3::new(0.0, -G, 0.0);

/// Boîte plane fermée de `cells` mailles carrées de côté `h`, verticale selon y.
fn tank(cells: [usize; 2], h: f64) -> Grid {
    Grid::new(
        [cells[0], cells[1], 1],
        [h, h, 1.0],
        [Boundary::STILL, Boundary::STILL, Boundary::Periodic],
    )
    .unwrap()
}

fn assert_bounded(flow: &FreeSurfaceFlow, volume: f64) {
    assert!(flow.fraction().iter().all(|c| (0.0..=1.0).contains(c)));
    let drift = flow.volume() / volume - 1.0;
    assert!(drift.abs() < 1e-9, "volume : {drift:e}");
}

#[test]
fn still_water_stays_still_at_any_level() {
    // Niveaux au milieu d'une maille, contre sa moitié, et sur une face.
    for level in [0.53, 0.5499, 0.5501, 0.55, 0.6, 0.6999] {
        let grid = Grid::new([6, 10, 5], [0.1; 3], [Boundary::STILL; 3]).unwrap();
        let water = grid.fractions(|x| level - x.y);
        let mut flow =
            FreeSurfaceFlow::new(grid, 1000.0, DOWN, water.clone(), |_| DVec3::ZERO).unwrap();
        flow.advance(2.0).unwrap();
        for axis in 0..3 {
            let fastest = flow
                .velocity(axis)
                .iter()
                .fold(0.0, |m: f64, u| m.max(u.abs()));
            // Surface exactement au centre des mailles : les arrondis décident
            // lesquelles sont sous pression, et l'eau frémit sans s'emballer.
            let most = if level == 0.55 { 1e-5 } else { 1e-9 };
            assert!(fastest < most, "niveau {level} : {fastest:e} m/s");
        }
        for (now, before) in flow.fraction().iter().zip(&water) {
            assert!((now - before).abs() < 1e-6);
        }
        for (i, p) in flow.pressure().iter().enumerate() {
            let depth = level - grid.cell_center(i).y;
            // Le centre d'une maille moins qu'à moitié pleine est dans le vide.
            // Surface à moins d'un millième de maille du centre : distance bornée.
            let expected = 1000.0 * G * depth.max(0.0);
            assert!(
                (p - expected).abs() < 1000.0 * G * 0.1 * 1.1e-3 + 1e-6,
                "{p} {expected}"
            );
        }
    }
}

/// Boule d'eau lancée : la vitesse est exacte ; rend l'écart du centre (m).
fn thrown_blob(scale: usize) -> f64 {
    let h = 0.05 / scale as f64;
    let cells = [24, 30, 20].map(|n| n * scale);
    let grid = Grid::new(cells, [h; 3], [Boundary::STILL; 3]).unwrap();
    let (start, thrown) = (DVec3::new(0.4, 0.8, 0.5), DVec3::new(0.9, 1.5, -0.2));
    let water = grid.fractions(|x| 0.2 - (x - start).length());
    let mut flow = FreeSurfaceFlow::new(grid, 1000.0, DOWN, water, |_| thrown).unwrap();
    let volume = flow.volume();
    let end = 0.4;
    flow.advance(end).unwrap();
    assert_bounded(&flow, volume);
    let speed = thrown + DOWN * end;
    let c = flow.fraction();
    let mut center = DVec3::ZERO;
    for (i, c) in c.iter().enumerate() {
        center += grid.cell_center(i) * *c * grid.cell_volume() / volume;
        if *c > 0.5 {
            for axis in 0..3 {
                assert!((flow.velocity(axis)[i] - speed[axis]).abs() < 1e-9);
            }
        }
    }
    (center - (start + thrown * end + DOWN * (0.5 * end * end))).length()
}

#[test]
fn a_thrown_blob_follows_its_free_fall() {
    let errors = [1, 2].map(thrown_blob);
    println!("chute libre, écart du centre : {errors:?} m");
    assert!(
        errors[1] < 1e-3 && errors[0] / errors[1] > 3.0,
        "{errors:?}"
    );
}

#[test]
fn a_drop_across_periodic_boundaries_moves_like_one_in_the_middle() {
    let cells = [12, 10, 11];
    let grid = Grid::new(cells, [0.1; 3], [Boundary::Periodic; 3]).unwrap();
    let size = DVec3::new(1.2, 1.0, 1.1);
    // Goutte qui s'étire en avançant ; vitesse périodique et sans divergence.
    let run = |start: DVec3| {
        let water = grid.fractions(|x| {
            let away = x - start;
            0.31 - (away - (away / size).round() * size).length()
        });
        let drift = DVec3::new(0.8, -0.5, 0.3);
        let mut flow = FreeSurfaceFlow::new(grid, 1000.0, DVec3::ZERO, water, |x| {
            let phase = (x - start) / size * TAU;
            drift + 0.5 * DVec3::new(phase.y.sin(), phase.z.sin(), phase.x.sin())
        })
        .unwrap();
        flow.advance(0.8).unwrap();
        flow
    };
    let shift = [7, 4, 8];
    let middle = DVec3::new(0.61, 0.52, 0.53);
    let moved = DVec3::new(0.7, 0.4, 0.8);
    let (a, b) = (run(middle), run(middle + moved));
    for i in 0..grid.len() {
        let at = [
            i % cells[0],
            i / cells[0] % cells[1],
            i / (cells[0] * cells[1]),
        ];
        let j = grid
            .index(std::array::from_fn(|a| (at[a] + shift[a]) % cells[a]))
            .unwrap();
        // L'ordre des calculs change la solution itérative de la pression, et les
        // choix à seuil amplifient cet écart : environ 2e-6 mesuré.
        assert!((a.fraction()[i] - b.fraction()[j]).abs() < 1e-5);
    }
}

/// Oscillation d'un bassin de longueur 1 m : écart quadratique moyen à la vague
/// linéaire, rapporté à l'amplitude, et amplitude restante. Dans le plan, ou en
/// diagonale d'un bassin carré.
fn sloshing(cells: usize, periods: f64, diagonal: bool) -> [f64; 2] {
    let (h, depth, height) = (1.0 / cells as f64, 0.47, 0.004);
    let (grid, k) = if diagonal {
        let cells = [cells, cells * 5 / 8, cells];
        let grid = Grid::new(cells, [h; 3], [Boundary::STILL; 3]).unwrap();
        (grid, 2f64.sqrt() * PI)
    } else {
        (tank([cells, cells * 5 / 8], h), PI)
    };
    let shape = |x: DVec3| (PI * x.x).cos() * if diagonal { (PI * x.z).cos() } else { 1.0 };
    let water = grid.fractions(|x| depth + height * shape(x) - x.y);
    // ∫ forme² sur la surface au repos.
    let norm = if diagonal { 0.25 } else { 0.5 };
    let mut flow = FreeSurfaceFlow::new(grid, 1000.0, DOWN, water, |_| DVec3::ZERO).unwrap();
    let volume = flow.volume();
    let omega = (G * k * (k * depth).tanh()).sqrt();
    let samples = (periods * 16.0) as usize;
    let (mut sum, mut last) = (0.0, 0.0_f64);
    for sample in 1..=samples {
        flow.advance(periods * TAU / omega / samples as f64)
            .unwrap();
        // Projection de la surface sur la forme de la vague.
        let mode: f64 = (0..grid.len())
            .map(|i| flow.fraction()[i] * grid.cell_volume() * shape(grid.cell_center(i)) / norm)
            .sum();
        let phase = periods * TAU * sample as f64 / samples as f64;
        sum += (mode / height - phase.cos()).powi(2);
        if sample + 16 > samples {
            last = last.max(mode.abs() / height);
        }
    }
    assert_bounded(&flow, volume);
    [(sum / samples as f64).sqrt(), last]
}

#[test]
fn a_small_standing_wave_oscillates_at_the_linear_frequency() {
    let flat = [16, 24, 32, 64].map(|cells| sloshing(cells, 5.0, false));
    println!("vague stationnaire [écart, amplitude finale] : {flat:?}");
    for [error, amplitude] in &flat[1..] {
        assert!(*error < 0.01 && (amplitude - 1.0).abs() < 0.002);
    }
    assert!(flat[0][0] / flat[3][0] > 4.0);
    let diagonal = sloshing(24, 3.0, true);
    println!("vague en diagonale : {diagonal:?}");
    assert!(diagonal[0] < 0.01 && (diagonal[1] - 1.0).abs() < 0.005);
}

/// Goutte plane sans pesanteur, étirée : `u = (ȧ x / a, −ȧ y / a)`. Un cercle de
/// rayon 1 devient une ellipse de demi-axes `a` et `1 / a`, avec
/// `ä = 2 ȧ² / (a (a⁴ + 1))`. Rend l'aire déplacée et l'écart de vitesse.
fn stretching_drop(cells: usize) -> [f64; 2] {
    let h = 4.8 / cells as f64;
    let grid = tank([cells, cells * 5 / 8], h);
    let center = DVec3::new(2.4, 1.5, 0.0);
    let from = |x: DVec3| x - center;
    let level = |a: f64| {
        move |x: DVec3| {
            let (x, y) = (x.x / a, x.y * a);
            // Distance au premier ordre : valeur sur pente.
            let r = f64::hypot(x, y);
            (1.0 - r) * r / f64::hypot(x / a, y * a).max(1e-9)
        }
    };
    let flat = |x: DVec3| DVec3::new(x.x, x.y, 0.0);
    let drop = grid.fractions(|x| level(1.0)(flat(from(x))));
    let mut flow = FreeSurfaceFlow::new(grid, 1.0, DVec3::ZERO, drop, |x| {
        DVec3::new(from(x).x, -from(x).y, 0.0)
    })
    .unwrap();
    let volume = flow.volume();
    let end = 0.8;
    flow.advance(end).unwrap();
    assert_bounded(&flow, volume);
    // Équation de l'ellipse, intégrée bien plus finement.
    let (mut a, mut v, n) = (1.0f64, 1.0f64, 20_000);
    let dt = end / f64::from(n);
    let force = |a: f64, v: f64| 2.0 * v * v / (a * (a.powi(4) + 1.0));
    for _ in 0..n {
        let (am, vm) = (a + 0.5 * dt * v, v + 0.5 * dt * force(a, v));
        (a, v) = (a + dt * vm, v + dt * force(am, vm));
    }
    let exact = grid.fractions(|x| level(a)(flat(from(x))));
    let moved: f64 = (0..grid.len())
        .map(|i| h * h * (flow.fraction()[i] - exact[i]).abs())
        .sum();
    let (mut sum, mut count) = (0.0, 0.0);
    for (i, full) in exact.iter().enumerate() {
        if *full == 1.0 {
            let (x, y) = (from(grid.face_center(0, i)), from(grid.face_center(1, i)));
            sum += (flow.velocity(0)[i] - v / a * x.x).powi(2);
            sum += (flow.velocity(1)[i] + v / a * y.y).powi(2);
            count += 2.0;
        }
    }
    [moved / PI, (sum / count).sqrt()]
}

#[test]
fn a_stretching_drop_follows_the_exact_ellipse() {
    let results = [32, 64, 128].map(stretching_drop);
    println!("goutte étirée [aire déplacée, vitesse] : {results:?}");
    for quantity in 0..2 {
        let e = results.map(|r| r[quantity]);
        assert!(e[2] < 0.01, "{e:?}");
        assert!(e[0] / e[1] > 2.0 && e[1] / e[2] > 2.0, "{e:?}");
    }
}

/// Colonne d'eau de base 1 et de hauteur `ratio` qui s'effondre : temps `T = n t
/// √(g / a)` où le front atteint chaque `Z`, recalé à la valeur mesurée du
/// premier comme dans l'article.
fn collapse(ratio: usize, cells: usize, positions: &[f64], first: f64) -> Vec<f64> {
    let h = 1.0 / cells as f64;
    let length = positions.last().unwrap().ceil() as usize + 1;
    let grid = tank([length * cells, (ratio * cells * 9).div_ceil(8)], h);
    let water = grid.fractions(|x| (1.0 - x.x).min(ratio as f64 - x.y));
    let mut flow = FreeSurfaceFlow::new(grid, 1000.0, DOWN, water, |_| DVec3::ZERO).unwrap();
    let volume = flow.volume();
    let scale = (ratio as f64 * G).sqrt();
    let front = |flow: &FreeSurfaceFlow| {
        let floor = &flow.fraction()[..length * cells];
        let wet = floor.iter().rposition(|c| *c > 0.5).unwrap() + 1;
        (wet as f64 + floor[wet]) * h
    };
    let (mut times, mut before) = (Vec::new(), (0.0, 1.0));
    while times.len() < positions.len() {
        flow.advance(0.02 / scale).unwrap();
        let now = (flow.time() * scale, front(&flow));
        while times.len() < positions.len() && now.1 >= positions[times.len()] {
            let part = (positions[times.len()] - before.1) / (now.1 - before.1);
            times.push(before.0 + part * (now.0 - before.0));
        }
        before = now;
        assert!(now.0 < 10.0, "front arrêté à {}", now.1);
    }
    assert_bounded(&flow, volume);
    println!(
        "rapport {ratio}, {cells} mailles : départ à T = {:.3}",
        times[0]
    );
    let shift = first - times[0];
    times.iter().map(|t| t + shift).collect()
}

/// Plus grands écarts relatifs de temps : jusqu'à `Z = 2,8`, puis au-delà. Le
/// liquide calculé glisse sur le fond ; l'eau réelle y frotte.
fn compare_to_measurements(ratio: usize, cells: usize, data: &[[f64; 2]]) -> [f64; 2] {
    let positions: Vec<f64> = data.iter().map(|d| d[0]).collect();
    let times = collapse(ratio, cells, &positions, data[0][1]);
    let mut worst = [0.0f64; 2];
    for ([z, measured], t) in data.iter().zip(times) {
        println!("Z = {z} : T = {t:.3}, mesuré {measured}");
        let part = &mut worst[usize::from(*z > 2.8)];
        *part = part.max((t / measured - 1.0).abs());
    }
    println!("écarts maximaux {worst:?}");
    worst
}

/// Tableau 1, a = 2¼ in, moyennes.
const SQUARE_COLUMN: [[f64; 2]; 10] = [
    [1.44, 0.80],
    [1.89, 1.14],
    [2.33, 1.45],
    [2.78, 1.76],
    [3.22, 2.07],
    [3.67, 2.40],
    [4.11, 2.71],
    [4.56, 3.04],
    [5.0, 3.32],
    [6.0, 3.90],
];

/// Tableau 2, a = 2¼ in, moyennes.
const TALL_COLUMN: [[f64; 2]; 10] = [
    [1.44, 1.19],
    [1.89, 1.63],
    [2.33, 1.98],
    [2.78, 2.32],
    [3.22, 2.65],
    [3.67, 2.97],
    [4.11, 3.33],
    [5.0, 4.02],
    [5.89, 4.44],
    [7.0, 5.09],
];

#[test]
fn a_collapsing_square_column_matches_the_measurements() {
    let worst = compare_to_measurements(1, 32, &SQUARE_COLUMN);
    assert!(worst[0] < 0.05 && worst[1] < 0.15);
}

#[test]
#[ignore = "convergence de la colonne carrée, environ une minute"]
fn a_finer_square_column_gives_the_same_front() {
    let worst = compare_to_measurements(1, 64, &SQUARE_COLUMN);
    assert!(worst[0] < 0.05 && worst[1] < 0.15);
}

#[test]
fn a_collapsing_tall_column_matches_the_measurements() {
    let worst = compare_to_measurements(2, 32, &TALL_COLUMN);
    assert!(worst[0] < 0.05 && worst[1] < 0.05);
}

/// Bloc d'eau lancé dans le coin d'une boîte où dort une mince couche d'eau.
fn splash(compute: Compute) -> FreeSurfaceFlow {
    let grid = Grid::new([24, 20, 16], [0.05; 3], [Boundary::STILL; 3]).unwrap();
    let water = grid.fractions(|x| {
        let block = (x - DVec3::new(0.4, 0.6, 0.4)).abs() - DVec3::splat(0.21);
        (0.12 - x.y).max(-block.max_element())
    });
    let mut flow = FreeSurfaceFlow::new(grid, 1000.0, DOWN, water, |x| {
        if x.y > 0.3 {
            DVec3::new(2.0, -1.0, 0.7)
        } else {
            DVec3::ZERO
        }
    })
    .unwrap()
    .with_compute(compute);
    let volume = flow.volume();
    let mut steps = 0;
    for _ in 0..6 {
        steps += flow.advance(0.1).unwrap();
        assert_bounded(&flow, volume);
    }
    println!("éclaboussure : {steps} pas pour 0,6 s");
    flow
}

#[test]
fn a_splash_keeps_its_volume_and_does_not_depend_on_the_thread_count() {
    let bits = |flow: FreeSurfaceFlow| {
        let velocity = (0..3).flat_map(|a| flow.velocity(a).to_vec());
        let all: Vec<u64> = velocity
            .chain(flow.fraction().iter().copied())
            .map(f64::to_bits)
            .collect();
        all
    };
    let serial = bits(splash(Compute::serial()));
    assert!(serial == bits(splash(Compute::with_threads(3).unwrap())));
}

#[test]
fn invalid_inputs_are_refused_and_change_nothing() {
    let grid = tank([4, 4], 0.25);
    let half = grid.fractions(|x| 0.5 - x.y);
    let new = |density, water: Vec<f64>| {
        FreeSurfaceFlow::new(grid, density, DOWN, water, |_| DVec3::ZERO)
    };
    for wrong in [
        new(0.0, half.clone()),
        new(1000.0, vec![1.0; 16]),
        new(1000.0, vec![0.5; 15]),
        new(1000.0, vec![f64::NAN; 16]),
    ] {
        assert!(matches!(wrong, Err(FluidError::InvalidInput(_))));
    }
    let lid = Boundary::Walls {
        low: DVec3::ZERO,
        high: DVec3::X,
    };
    let driven = Grid::new(
        [4, 4, 1],
        [0.25; 3],
        [Boundary::STILL, lid, Boundary::Periodic],
    );
    let driven = FreeSurfaceFlow::new(driven.unwrap(), 1.0, DOWN, half.clone(), |_| DVec3::ZERO);
    assert!(matches!(driven, Err(FluidError::InvalidGrid(_))));
    let mut flow = new(1000.0, half.clone()).unwrap();
    for wrong in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        assert!(flow.advance(wrong).is_err());
    }
    assert_eq!((flow.fraction(), flow.time()), (&half[..], 0.0));
}
