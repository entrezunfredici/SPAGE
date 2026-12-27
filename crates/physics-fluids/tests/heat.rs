//! Air chauffé : solutions exactes, seuil de convection et cavité de
//! de Vahl Davis (1983). Tolérances et références :
//! `.agents/validation/reference-cases.md`, « Air et chaleur ».

use std::f64::consts::PI;

use engine_core::{Compute, DVec3};
use physics_fluids::{Boundary, Flow, Fluid, FluidError, Grid, Heat, ThermalWall};

const PERIODIC: [Boundary; 3] = [Boundary::Periodic; 3];
/// Température de référence, en K.
const T0: f64 = 300.0;

fn run(flow: &mut Flow, end: f64, steps: usize) {
    for _ in 0..steps {
        flow.step(end / steps as f64).unwrap();
    }
}

/// Fluide de masse volumique et de chaleur massique 1, de viscosité et de diffusivité
/// thermique données (m²/s).
fn unit(nu: f64, kappa: f64, expansion: f64) -> (Fluid, Heat) {
    (
        Fluid::new(1.0, nu).unwrap(),
        Heat::new(kappa, 1.0, expansion, T0).unwrap(),
    )
}

/// Champ lisse quelconque, sans symétrie.
fn stirred(x: DVec3) -> DVec3 {
    let x = x * 2.0 * PI;
    DVec3::new(
        (x.y + 0.3).sin() + 0.5 * (2.0 * x.z).cos() + 0.2,
        (x.z + 1.1).cos() * x.x.sin(),
        0.7 * (x.x - 0.4).sin() + 0.4 * x.y.cos(),
    )
}

fn warm(x: DVec3) -> f64 {
    T0 + 3.0 * (4.0 * x.x + 1.0).sin() * (3.0 * x.y).cos() + 5.0 * x.z * x.z
}

#[test]
fn a_wall_that_heats_conducts_what_fourier_says() {
    // Air à 27 °C, une paroi tenue à 310 K, l'autre qui reçoit 2 W/m² : profil linéaire.
    let (conductivity, flux, height) = (0.026, 2.0, 0.1);
    for axis in 0..3 {
        let mut cells = [1; 3];
        cells[axis] = 10;
        let mut walls = PERIODIC;
        walls[axis] = Boundary::STILL;
        let grid = Grid::new(cells, [height / 10.0; 3], walls).unwrap();
        let heat = Heat::new(conductivity, 1005.0, 1.0 / T0, T0)
            .unwrap()
            .with_walls(
                axis,
                ThermalWall::Temperature(310.0),
                ThermalWall::Flux(flux),
            )
            .unwrap();
        let fluid = Fluid::new(1.17, 1.85e-5).unwrap();
        let mut flow = Flow::new(grid, fluid, DVec3::ZERO, |_| DVec3::ZERO)
            .unwrap()
            .with_heat(heat, |_| T0)
            .unwrap();
        // Transitoire le plus lent : 4 H² / (π² κ), 183 s.
        while flow.time() < 6000.0 {
            flow.step(0.99 * flow.max_time_step()).unwrap();
        }
        for (i, t) in flow.temperature().unwrap().iter().enumerate() {
            let exact = 310.0 + flux * grid.cell_center(i)[axis] / conductivity;
            assert!((t - exact).abs() < 1e-9, "{t} au lieu de {exact}");
        }
        let [low, high] = flow.wall_heat(axis);
        let area = (height / 10.0).powi(2);
        assert!((high - flux * area).abs() < 1e-15);
        assert!((low + flux * area).abs() < 1e-12);
    }
}

/// Écart quadratique moyen (K) d'une onde de température emportée et étalée.
fn carried_error(cells: usize, bounded: bool) -> f64 {
    let (kappa, k) = (0.01, 2.0 * PI);
    let drift = DVec3::new(0.7, -0.4, 0.3);
    let exact = |x: DVec3, t: f64| {
        let x = (x - drift * t) * k;
        T0 + (x.x + x.y).sin() * x.z.cos() * (-3.0 * kappa * k * k * t).exp()
    };
    let grid = Grid::new([cells; 3], [1.0 / cells as f64; 3], PERIODIC).unwrap();
    let (fluid, mut heat) = unit(0.0, kappa, 0.0);
    if bounded {
        heat = heat.bounded();
    }
    let mut flow = Flow::new(grid, fluid, DVec3::ZERO, |_| drift)
        .unwrap()
        .with_heat(heat, |x| exact(x, 0.0))
        .unwrap();
    let end = 0.25;
    run(&mut flow, end, 2 * cells);
    let sum: f64 = flow
        .temperature()
        .unwrap()
        .iter()
        .enumerate()
        .map(|(i, t)| (t - exact(grid.cell_center(i), end)).powi(2))
        .sum();
    (sum / grid.len() as f64).sqrt()
}

#[test]
fn heat_is_carried_and_spread_at_order_two() {
    for bounded in [false, true] {
        let (coarse, fine) = (carried_error(16, bounded), carried_error(32, bounded));
        let order = (coarse / fine).log2();
        println!("transport borné {bounded} : {coarse:.2e} {fine:.2e} ordre {order:.2}");
        assert!(order > if bounded { 1.6 } else { 1.8 }, "ordre {order}");
        assert!(fine < 0.02);
    }
}

#[test]
fn a_bounded_front_stays_between_its_extremes() {
    // Créneau sans diffusion dans un écoulement quelconque, parois comprises.
    let extremes = |bounded: bool| {
        let walls = [Boundary::Periodic, Boundary::STILL, Boundary::STILL];
        let grid = Grid::new([16; 3], [1.0 / 16.0; 3], walls).unwrap();
        let (fluid, mut heat) = unit(0.0, 0.0, 0.0);
        if bounded {
            heat = heat.bounded();
        }
        let mut flow = Flow::new(grid, fluid, DVec3::ZERO, stirred)
            .unwrap()
            .with_heat(heat, |x| {
                let inside = (x - 0.5).abs().max_element() < 0.25;
                T0 + if inside { 10.0 } else { 0.0 }
            })
            .unwrap();
        let mean = |flow: &Flow| flow.temperature().unwrap().iter().sum::<f64>() / 4096.0;
        let start = mean(&flow);
        while flow.time() < 0.5 {
            flow.step(0.9 * flow.max_time_step()).unwrap();
        }
        assert!((mean(&flow) - start).abs() < 1e-10);
        flow.temperature()
            .unwrap()
            .iter()
            .fold([f64::MAX, f64::MIN], |[l, h], t| [l.min(*t), h.max(*t)])
    };
    let [low, high] = extremes(true);
    assert!(
        low >= T0 - 1e-10 && high <= T0 + 10.0 + 1e-10,
        "{low} {high}"
    );
    let [low, high] = extremes(false);
    assert!(low < T0 - 0.5 && high > T0 + 10.5, "{low} {high}");
}

/// Écart relatif de pulsation d'une onde interne stationnaire : air plus chaud en haut,
/// boîte fermée selon `up`, périodique selon `along`.
fn internal_wave_error(cells: usize, along: usize, up: usize) -> f64 {
    let (gravity, expansion, slope): (f64, f64, f64) = (9.81, 1.0 / T0, 20.0);
    let (k, m) = (2.0 * PI, PI);
    let omega = (gravity * expansion * slope).sqrt() * k / f64::hypot(k, m);
    let mut size = [1; 3];
    (size[along], size[up]) = (cells, cells);
    let mut walls = PERIODIC;
    walls[up] = Boundary::STILL;
    let grid = Grid::new(size, [1.0 / cells as f64; 3], walls).unwrap();
    let (fluid, heat) = unit(0.0, 0.0, expansion);
    let mut force = DVec3::ZERO;
    force[up] = -gravity;
    // Vitesse de départ : courant ψ = sin(k x) sin(m z), petite amplitude.
    let small = 1e-5;
    let start = |x: DVec3| {
        let mut u = DVec3::ZERO;
        u[along] = -small * m / k * (k * x[along]).sin() * (m * x[up]).cos();
        u[up] = small * (k * x[along]).cos() * (m * x[up]).sin();
        u
    };
    let mut flow = Flow::new(grid, fluid, force, start)
        .unwrap()
        .with_heat(heat, |x| T0 + slope * (x[up] - 0.5))
        .unwrap();
    // Après trois quarts de période, la vitesse s'annule en montant.
    let probe = |flow: &Flow| -> f64 {
        flow.velocity(up)
            .iter()
            .enumerate()
            .map(|(i, u)| u * start(grid.face_center(up, i))[up])
            .sum()
    };
    let dt = 2.0 * PI / omega / 400.0;
    let mut before = probe(&flow);
    loop {
        flow.step(dt).unwrap();
        let now = probe(&flow);
        if before < 0.0 && now >= 0.0 {
            let crossing = flow.time() - dt * now / (now - before);
            return (crossing * omega / (1.5 * PI) - 1.0).abs();
        }
        before = now;
        assert!(flow.time() * omega < 7.0, "pas d'oscillation");
    }
}

#[test]
fn warm_air_above_cold_air_oscillates_at_the_buoyancy_frequency() {
    for (along, up) in [(0, 2), (1, 0), (2, 1)] {
        let (coarse, fine) = (
            internal_wave_error(16, along, up),
            internal_wave_error(32, along, up),
        );
        println!("onde interne {along}{up} : {coarse:.2e} {fine:.2e}");
        assert!(fine < 2e-3 && coarse / fine > 3.5);
    }
}

#[test]
fn buoyancy_only_trades_potential_for_kinetic_energy() {
    // Ni viscosité, ni conduction : l'écart ne vient que du temps, à l'ordre 3 au moins.
    let gravity = DVec3::new(1.0, -2.0, -9.81);
    let grid = Grid::new([12, 10, 8], [1.0 / 12.0, 0.1, 0.125], [Boundary::STILL; 3]).unwrap();
    // Dilatation forte, pour un échange du même ordre que l'énergie de départ.
    let expansion = 0.03;
    let drift = |steps| {
        let (fluid, heat) = unit(0.0, 0.0, expansion);
        let mut flow = Flow::new(grid, fluid, gravity, stirred)
            .unwrap()
            .with_heat(heat, |x| T0 + 10.0 * x.x)
            .unwrap();
        let energy = |flow: &Flow| {
            let potential: f64 = flow
                .temperature()
                .unwrap()
                .iter()
                .enumerate()
                .map(|(i, t)| expansion * (t - T0) * gravity.dot(grid.cell_center(i)))
                .sum();
            [flow.kinetic_energy(), potential * grid.cell_volume()]
        };
        let start = energy(&flow);
        let mut exchanged = 0.0f64;
        for _ in 0..steps {
            flow.step(0.4 / steps as f64).unwrap();
            exchanged = exchanged.max((energy(&flow)[1] - start[1]).abs());
        }
        let end = energy(&flow);
        // Part de l'énergie échangée qui se perd.
        (end[0] + end[1] - start[0] - start[1]).abs() / exchanged
    };
    let (coarse, fine) = (drift(32), drift(64));
    println!("énergie : {coarse:.2e} {fine:.2e} de l'échange");
    assert!(coarse < 0.02 && coarse / fine > 7.0);
}

#[test]
fn heat_given_is_heat_stored() {
    let walls = [Boundary::Periodic, Boundary::STILL, Boundary::STILL];
    let grid = Grid::new([10, 8, 6], [0.1; 3], walls).unwrap();
    let (density, capacity) = (1.2, 1005.0);
    let heat = Heat::new(30.0, capacity, 1.0 / T0, T0)
        .unwrap()
        .bounded()
        .with_walls(1, ThermalWall::Flux(300.0), ThermalWall::Insulated)
        .unwrap()
        .with_walls(2, ThermalWall::Insulated, ThermalWall::Flux(-100.0))
        .unwrap();
    let mut flow = Flow::new(
        grid,
        Fluid::new(density, 0.01).unwrap(),
        DVec3::NEG_Z * 9.81,
        stirred,
    )
    .unwrap()
    .with_heat(heat, warm)
    .unwrap()
    .with_subgrid(0.17, 0.5)
    .unwrap();
    let mut power = vec![0.0; grid.len()];
    power[37] = 5e4;
    flow.set_heat_source(&power).unwrap();
    let stored = |flow: &Flow| {
        flow.temperature().unwrap().iter().sum::<f64>() * density * capacity * grid.cell_volume()
    };
    let start = stored(&flow);
    while flow.time() < 0.5 {
        flow.step(0.9 * flow.max_time_step()).unwrap();
    }
    // Parois de 1 × 0,6 m² et 1 × 0,8 m², source de 50 W.
    let given = (300.0 * 0.6 - 100.0 * 0.8 + 50.0) * flow.time();
    let gained = stored(&flow) - start;
    assert!(
        (gained / given - 1.0).abs() < 1e-9,
        "{gained} au lieu de {given}"
    );
}

/// Taux de croissance (en `κ/H²`) de rouleaux entre deux plaques, au nombre d'onde critique.
fn growth(cells: usize, rayleigh: f64) -> f64 {
    let (prandtl, width) = (0.71, 2.0 * PI / 3.117);
    let spacing = [width / (2 * cells) as f64, 1.0, 1.0 / cells as f64];
    let walls = [Boundary::Periodic, Boundary::Periodic, Boundary::STILL];
    let grid = Grid::new([2 * cells, 1, cells], spacing, walls).unwrap();
    // κ = 1, H = 1, ΔT = 1 K, g β = Ra Pr.
    let (fluid, heat) = unit(prandtl, 1.0, 1e-3);
    let heat = heat
        .with_walls(
            2,
            ThermalWall::Temperature(T0 + 0.5),
            ThermalWall::Temperature(T0 - 0.5),
        )
        .unwrap();
    let gravity = DVec3::NEG_Z * rayleigh * prandtl * 1e3;
    let mut flow = Flow::new(grid, fluid, gravity, |_| DVec3::ZERO)
        .unwrap()
        .with_heat(heat, |x| {
            T0 + 0.5 - x.z + 1e-6 * (2.0 * PI * x.x / width).cos() * (PI * x.z).sin()
        })
        .unwrap();
    let mut until = |end: f64| {
        while flow.time() < end {
            let dt = (0.9 * flow.max_time_step()).min(end - flow.time() + 1e-12);
            flow.step(dt).unwrap();
        }
        0.5 * flow.kinetic_energy().ln()
    };
    let start = until(0.5);
    (until(1.0) - start) / 0.5
}

#[test]
fn convection_starts_at_the_critical_rayleigh_number() {
    // Le taux est presque linéaire en `Ra` près du seuil.
    let critical = |cells| {
        let (low, high) = (growth(cells, 1650.0), growth(cells, 1750.0));
        1650.0 - 100.0 * low / (high - low)
    };
    let (coarse, fine) = (critical(12), critical(24));
    println!("Rayleigh critique : {coarse:.1} puis {fine:.1} (1707,76)");
    assert!((fine / 1707.76 - 1.0).abs() < 0.01);
    assert!((coarse - 1707.76).abs() > 3.0 * (fine - 1707.76).abs());
}

/// Maximum d'une série de pas `h`, par la parabole des trois points du sommet.
fn peak(values: &[f64]) -> f64 {
    let top = (1..values.len() - 1)
        .max_by(|&i, &j| values[i].total_cmp(&values[j]))
        .unwrap();
    let [a, b, c] = [values[top - 1], values[top], values[top + 1]];
    b + (a - c).powi(2) / (8.0 * (2.0 * b - a - c))
}

/// Cavité carrée d'air chauffée d'un côté : vitesses maximales sur les axes (en `κ/L`)
/// et nombre de Nusselt moyen.
fn cavity(cells: usize, rayleigh: f64) -> [f64; 3] {
    let prandtl = 0.71;
    let grid = Grid::new(
        [cells, 1, cells],
        [1.0 / cells as f64; 3],
        [Boundary::STILL, Boundary::Periodic, Boundary::STILL],
    )
    .unwrap();
    let (fluid, heat) = unit(prandtl, 1.0, 1e-3);
    let heat = heat
        .with_walls(
            0,
            ThermalWall::Temperature(T0 + 0.5),
            ThermalWall::Temperature(T0 - 0.5),
        )
        .unwrap();
    let gravity = DVec3::NEG_Z * rayleigh * prandtl * 1e3;
    let mut flow = Flow::new(grid, fluid, gravity, |_| DVec3::ZERO)
        .unwrap()
        .with_heat(heat, |x| T0 + 0.5 - x.x)
        .unwrap();
    // Établi quand ce qui entre d'un côté sort de l'autre et que l'énergie ne bouge plus.
    let mut energy = 0.0;
    let mut check = 0.02;
    loop {
        flow.step(0.95 * flow.max_time_step()).unwrap();
        if flow.time() > check {
            let [hot, cold] = flow.wall_heat(0);
            let now = flow.kinetic_energy();
            if (hot + cold).abs() < 1e-5 * hot && (now / energy - 1.0).abs() < 1e-5 {
                break;
            }
            assert!(flow.time() < 3.0, "pas de régime établi");
            energy = now;
            check += 0.02;
        }
    }
    let column: Vec<f64> = (0..cells)
        .map(|k| flow.velocity(0)[grid.index([cells / 2, 0, k]).unwrap()])
        .collect();
    let row: Vec<f64> = (0..cells)
        .map(|i| flow.velocity(2)[grid.index([i, 0, cells / 2]).unwrap()])
        .collect();
    // L'épaisseur de la cavité est d'une maille : `Nu = P / (k ΔT × épaisseur)`.
    let nusselt = flow.wall_heat(0)[0] * cells as f64;
    let found = [peak(&column), peak(&row), nusselt];
    println!("Ra {rayleigh:.0e}, {cells} mailles : {found:.4?}");
    found
}

/// Tableau V de de Vahl Davis : `u_max`, `w_max`, Nusselt moyen, pour `Ra = 10³` à `10⁶`.
const BENCHMARK: [[f64; 3]; 4] = [
    [3.649, 3.697, 1.118],
    [16.178, 19.617, 2.243],
    [34.73, 68.59, 4.519],
    [64.63, 219.36, 8.800],
];

fn cavity_error(cells: usize, power: i32) -> f64 {
    let expected = BENCHMARK[power as usize - 3];
    cavity(cells, 10f64.powi(power))
        .iter()
        .zip(expected)
        .map(|(f, e)| (f / e - 1.0).abs())
        .fold(0.0, f64::max)
}

#[test]
fn a_heated_cavity_matches_de_vahl_davis() {
    for (power, cells, tolerance) in [(3, 32, 0.01), (4, 48, 0.01), (5, 48, 0.02)] {
        let error = cavity_error(cells, power);
        assert!(error < tolerance, "Ra = 1e{power} : {error}");
    }
}

#[test]
#[ignore = "long : à lancer avec --release"]
fn a_strongly_heated_cavity_matches_de_vahl_davis() {
    assert!(cavity_error(96, 6) < 0.02);
}

/// Effet du modèle de sous-maille sur un tourbillon plan, comparé à `∇·(2 ν_t S)` exact.
fn eddy_error(cells: usize, a: usize, b: usize) -> f64 {
    let (constant, k) = (2.0, 2.0 * PI);
    let h = 1.0 / cells as f64;
    let mut size = [1; 3];
    (size[a], size[b]) = (cells, cells);
    let grid = Grid::new(size, [h; 3], PERIODIC).unwrap();
    // Cisaillement u_a = sin(k x_b) : |S| = k |cos|, et la force vaut
    // d/dx_b [(C h)² k² |cos| cos] = −2 (C h)² k³ |cos| sin.
    let flow = |eddies: bool| {
        let (fluid, _) = unit(0.0, 0.0, 0.0);
        let mut flow = Flow::new(grid, fluid, DVec3::ZERO, |x| {
            let mut u = DVec3::ZERO;
            u[a] = (k * x[b]).sin();
            u
        })
        .unwrap();
        if eddies {
            flow = flow.with_subgrid(constant, 0.5).unwrap();
        }
        flow
    };
    let dt = 1e-6;
    let (mut with, mut without) = (flow(true), flow(false));
    with.step(dt).unwrap();
    without.step(dt).unwrap();
    let scale = (constant * h).powi(2) * k.powi(3);
    let sum: f64 = (0..grid.len())
        .map(|i| {
            let force = (with.velocity(a)[i] - without.velocity(a)[i]) / dt / scale;
            let x = k * grid.face_center(a, i)[b];
            (force + 2.0 * x.cos().abs() * x.sin()).powi(2)
        })
        .sum();
    (sum / grid.len() as f64).sqrt()
}

#[test]
fn unresolved_eddies_brake_as_smagorinsky_says() {
    for (a, b) in [(0, 1), (1, 2), (2, 0), (1, 0)] {
        let (coarse, fine) = (eddy_error(32, a, b), eddy_error(64, a, b));
        println!("sous-maille {a}{b} : {coarse:.2e} {fine:.2e}");
        assert!(fine < 0.01 && coarse / fine > 2.5);
    }
}

#[test]
fn unresolved_eddies_only_take_energy_and_ignore_rotation() {
    let grid = Grid::new([12; 3], [1.0 / 12.0; 3], PERIODIC).unwrap();
    let mut flow = Flow::new(grid, Fluid::new(1.0, 0.0).unwrap(), DVec3::ZERO, stirred)
        .unwrap()
        .with_subgrid(0.17, 0.5)
        .unwrap();
    let momentum =
        |flow: &Flow| -> [f64; 3] { std::array::from_fn(|a| flow.velocity(a).iter().sum()) };
    let start = momentum(&flow);
    let mut energy = flow.kinetic_energy();
    for _ in 0..50 {
        flow.step(0.5 * flow.max_time_step()).unwrap();
        assert!(flow.kinetic_energy() < energy);
        energy = flow.kinetic_energy();
    }
    for (p, q) in momentum(&flow).iter().zip(start) {
        assert!((p - q).abs() < 1e-9);
    }
}

#[test]
fn the_velocity_is_read_anywhere_even_against_a_wall() {
    // Couette : linéaire, donc rendu exactement par l'interpolation.
    let walls = [
        Boundary::Periodic,
        Boundary::Walls {
            low: DVec3::X,
            high: DVec3::new(3.0, 0.0, 1.0),
        },
        Boundary::Periodic,
    ];
    let grid = Grid::new([4, 5, 3], [0.25, 0.2, 0.3], walls).unwrap();
    let exact = |x: DVec3| DVec3::new(1.0 + 2.0 * x.y, 0.0, x.y);
    let flow = Flow::new(grid, Fluid::new(1.0, 0.1).unwrap(), DVec3::ZERO, exact).unwrap();
    for x in [
        DVec3::new(0.31, 0.47, 0.2),
        DVec3::new(-3.1, 0.0, 7.9),
        DVec3::new(1.0, 1.0, 0.9),
        DVec3::new(0.99, 0.03, 0.01),
    ] {
        let found = flow.velocity_at(x);
        assert!((found - exact(x)).length() < 1e-12, "{found} en {x}");
    }
    let outside = flow.velocity_at(DVec3::new(0.0, 5.0, 0.0));
    assert!((outside - exact(DVec3::Y)).length() < 1e-12);
}

#[test]
fn the_number_of_threads_does_not_change_a_bit() {
    let walls = [Boundary::Periodic, Boundary::STILL, Boundary::STILL];
    let grid = Grid::new([24, 16, 12], [0.05; 3], walls).unwrap();
    let results = [1, 2, 8].map(|threads| {
        let (fluid, heat) = unit(0.001, 0.001, 1.0 / T0);
        let mut flow = Flow::new(grid, fluid, DVec3::NEG_Z * 9.81, stirred)
            .unwrap()
            .with_heat(heat.bounded(), warm)
            .unwrap()
            .with_subgrid(0.17, 0.5)
            .unwrap()
            .with_compute(Compute::with_threads(threads).unwrap());
        run(&mut flow, 0.02, 5);
        (0..3)
            .flat_map(|a| flow.velocity(a))
            .chain(flow.temperature().unwrap())
            .map(|v| v.to_bits())
            .collect::<Vec<_>>()
    });
    assert!(results[0] == results[1] && results[0] == results[2]);
}

#[test]
fn invalid_heat_is_refused_without_effect() {
    assert!(Heat::new(-1.0, 1.0, 0.0, T0).is_err());
    assert!(Heat::new(1.0, 0.0, 0.0, T0).is_err());
    assert!(Heat::new(1.0, 1.0, f64::NAN, T0).is_err());
    let (fluid, heat) = unit(0.01, 0.01, 1.0 / T0);
    let nowhere = ThermalWall::Temperature(f64::INFINITY);
    assert!(heat.with_walls(0, nowhere, ThermalWall::Insulated).is_err());

    let grid = Grid::new([4; 3], [0.25; 3], [Boundary::STILL; 3]).unwrap();
    let new = || Flow::new(grid, fluid, DVec3::NEG_Z, stirred).unwrap();
    assert!(new().with_heat(heat, |_| f64::NAN).is_err());
    assert!(new().with_subgrid(0.17, 0.0).is_err());
    assert!(new().set_heat_source(&[0.0; 64]).is_err());
    assert!(new().temperature().is_none());

    let mut flow = new().with_heat(heat, warm).unwrap();
    assert!(flow.set_heat_source(&[0.0; 3]).is_err());
    let before = flow.temperature().unwrap().to_vec();
    assert!(matches!(
        flow.step(1.01 * flow.max_time_step()),
        Err(FluidError::UnstableTimeStep { .. })
    ));
    assert_eq!(flow.temperature().unwrap(), before);
    flow.step(flow.max_time_step()).unwrap();
}
