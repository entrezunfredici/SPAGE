//! Liquide qui porte sa chaleur, fond et durcit. Références et tolérances :
//! `.agents/validation/reference-cases.md`, « Fusion et solidification ».

use std::f64::consts::PI;

use engine_core::{Compute, Cuboid, DVec3, Sphere};
use physics_fluids::{Body, Boundary, FluidError, FreeSurfaceFlow, Grid, LiquidHeat, ThermalWall};
use physics_thermal::{Melting, Substance};

const STILL: Boundary = Boundary::STILL;
const LOOP: Boundary = Boundary::Periodic;
const ATMOSPHERE: f64 = 101_325.0;

/// Basalte du lac d'Alae : solidus 980 °C, 90 cal/g, chaleur massique vers 730 °C (Peck,
/// USGS PP 935-B). Le liquidus de 1160 °C donne la moitié de cristaux à 1065 °C.
fn basalt() -> Melting {
    Melting::new([1253.15, 1433.15], [1142.0; 2], 377e3).unwrap()
}

/// Barreau de `cells` mailles et de longueur `length`, plein de liquide au repos.
fn bar(cells: usize, length: f64, density: f64) -> FreeSurfaceFlow {
    let h = length / cells as f64;
    let grid = Grid::new([cells + 2, 1, 1], [h, 1.0, 1.0], [STILL, LOOP, LOOP]).unwrap();
    let liquid = grid.fractions(|x| length - x.x);
    FreeSurfaceFlow::new(grid, density, DVec3::ZERO, liquid, |_| DVec3::ZERO).unwrap()
}

/// `erf(x)`, par la règle de Simpson.
fn erf(x: f64) -> f64 {
    let n = 2000;
    let f = |k: usize| (-(x * k as f64 / n as f64).powi(2)).exp();
    let sum: f64 = (1..n)
        .map(|k| f(k) * if k % 2 == 1 { 4.0 } else { 2.0 })
        .sum();
    (f(0) + sum + f(n)) * x / (3.0 * n as f64) * 2.0 / PI.sqrt()
}

/// Eau à 10 °C contre une paroi à −20 °C : écart entre l'épaisseur de glace et la solution
/// exacte de Neumann, rapporté à cette épaisseur.
fn freezing_error(cells: usize) -> f64 {
    let (density, k, length) = (1000.0, 1.0, 0.1);
    let water = Substance::water().melting(ATMOSPHERE).unwrap();
    let [melting, _] = water.range();
    let (wall, start) = (melting - 20.0, melting + 10.0);
    let heat = LiquidHeat::new(water, k)
        .unwrap()
        .with_walls(0, ThermalWall::Temperature(wall), ThermalWall::Insulated)
        .unwrap();
    let mut flow = bar(cells, length, density)
        .with_heat(heat, |_| start)
        .unwrap();
    // Neumann : front en 2 λ √(a t), a diffusivité de la glace.
    let (solid, liquid) = (k / (density * 2096.7), k / (density * 4200.0));
    let latent = water.energy(melting + 1e-9) - 0.0;
    let unbalance = |l: f64| {
        let ratio = (solid / liquid).sqrt();
        let left = k * 20.0 * (-l * l).exp() / ((PI * solid).sqrt() * erf(l));
        let right = k * 10.0 * (-(l * ratio).powi(2)).exp()
            / ((PI * liquid).sqrt() * (1.0 - erf(l * ratio)));
        left - right - density * latent * l * solid.sqrt()
    };
    let (mut low, mut high) = (1e-3, 2.0);
    for _ in 0..60 {
        let middle = 0.5 * (low + high);
        if unbalance(middle) > 0.0 {
            low = middle;
        } else {
            high = middle;
        }
    }
    let time = 1500.0;
    let exact = 2.0 * low * (solid * time).sqrt();
    let steps = 4 * cells;
    for _ in 0..steps {
        flow.advance(time / steps as f64).unwrap();
    }
    let shares = flow.liquid_share().unwrap();
    let frozen: f64 = (shares.iter().zip(flow.fraction()))
        .map(|(share, wet)| (1.0 - share) * wet)
        .sum::<f64>()
        * length
        / cells as f64;
    println!("{cells} mailles : glace {frozen:.6} m, exact {exact:.6} m");
    (frozen / exact - 1.0).abs()
}

#[test]
fn ice_thickens_as_neumann_says() {
    let e = [25, 50, 100].map(freezing_error);
    assert!(e[2] < 0.01 && e[2] < e[0], "{e:?}");
}

/// Lac de lave d'Alae (1963) : profondeur (m) où il fait 1065 °C, la base de la croûte,
/// après `days` jours.
fn crust(cells: usize, days: &[f64]) -> Vec<f64> {
    let (density, depth) = (2790.0, 15.0);
    let k = density * 1142.0 * 6e-7;
    let heat = LiquidHeat::new(basalt(), k)
        .unwrap()
        .with_air(293.15, 0.9, 10.0)
        .unwrap();
    let mut flow = bar(cells, depth, density)
        .with_heat(heat, |_| 1413.15)
        .unwrap();
    let h = depth / cells as f64;
    let mut found = Vec::new();
    for day in days {
        while flow.time() < 86_400.0 * day - 1.0 {
            let left = 86_400.0 * day - flow.time();
            flow.advance(left.min(7200.0)).unwrap();
        }
        // La surface est au bout du barreau.
        let t = flow.temperature().unwrap();
        let i = (0..cells).rev().find(|&i| t[i] > 1338.15).unwrap();
        let part = (t[i] - 1338.15) / (t[i] - t[i + 1]);
        found.push(depth - (i as f64 + 0.5 + part) * h);
    }
    found
}

#[test]
fn the_crust_of_a_lava_lake_thickens_as_measured() {
    let days = [10.0, 30.0, 60.0, 90.0];
    let found = crust(150, &days);
    let finer = crust(300, &days);
    for ((day, x), y) in days.iter().zip(&found).zip(&finer) {
        let measured = 0.00132 * (86_400.0 * day).sqrt() - 0.18;
        println!("{day} jours : {x:.3} et {y:.3} m, mesuré {measured:.3} m");
        assert!((x / y - 1.0).abs() < 0.02);
    }
    let root = |day: f64| (86_400.0 * day).sqrt();
    let speed = (finer[3] - finer[0]) / (root(90.0) - root(10.0));
    println!("croissance : {speed:.6} m/√s, mesuré 0.00132");
    assert!((speed / 0.00132 - 1.0).abs() < 0.15);
}

/// Eau tiède à gauche et froide à droite, qui s'effondre et se mélange.
fn splash(conductivity: f64) -> FreeSurfaceFlow {
    let grid = Grid::new([20, 12, 16], [0.05; 3], [STILL; 3]).unwrap();
    let water = grid.fractions(|x| (0.2 - x.z).max((0.3 - x.x).min(0.6 - x.z)));
    let heat = LiquidHeat::new(
        Substance::water().melting(ATMOSPHERE).unwrap(),
        conductivity,
    );
    FreeSurfaceFlow::new(grid, 1000.0, DVec3::NEG_Z * 9.81, water, |_| DVec3::ZERO)
        .unwrap()
        .with_heat(heat.unwrap(), |x| if x.x < 0.3 { 330.0 } else { 280.0 })
        .unwrap()
}

#[test]
fn heat_follows_a_splash_without_loss() {
    let mut flow = splash(0.0);
    let start = flow.heat_content().unwrap();
    flow.advance(0.8).unwrap();
    let drift = flow.heat_content().unwrap() / start - 1.0;
    println!("chaleur : {drift:.2e}");
    assert!(drift.abs() < 1e-7);
    let t = flow.temperature().unwrap();
    let inside = (t.iter().zip(flow.fraction()))
        .filter(|(_, wet)| **wet > 1e-3)
        .fold([f64::MAX, 0.0f64], |[low, high], (t, _)| {
            [low.min(*t), high.max(*t)]
        });
    println!("de {:.3} à {:.3} K", inside[0], inside[1]);
    assert!(inside[0] > 279.5 && inside[1] < 330.5);
}

#[test]
fn a_uniform_temperature_stays_uniform() {
    let mut flow = splash(0.6);
    let heat = LiquidHeat::new(Substance::water().melting(ATMOSPHERE).unwrap(), 0.6).unwrap();
    flow = flow.with_heat(heat, |_| 300.0).unwrap();
    flow.advance(0.5).unwrap();
    let t = flow.temperature().unwrap();
    let most = (t.iter().zip(flow.fraction()))
        .filter(|(_, wet)| **wet > 1e-6)
        .fold(0.0, |m: f64, (t, _)| m.max((t - 300.0).abs()));
    assert!(most < 1e-6, "{most} K");
}

/// Boule de métal liquide en apesanteur, qui rayonne : température après `time`.
fn radiating_ball(cells: usize, time: f64) -> f64 {
    let h = 0.1 / cells as f64;
    let grid = Grid::new([cells; 3], [h; 3], [STILL; 3]).unwrap();
    let ball = grid.fractions(|x| 0.03 - (x - DVec3::splat(0.0501)).length());
    let metal = Melting::new([300.0; 2], [800.0; 2], 1e3).unwrap();
    // Conducteur parfait, ou presque : une seule température.
    let heat = LiquidHeat::new(metal, 3e3)
        .unwrap()
        .with_air(300.0, 1.0, 0.0);
    let mut flow = FreeSurfaceFlow::new(grid, 7000.0, DVec3::ZERO, ball, |_| DVec3::ZERO)
        .unwrap()
        .with_heat(heat.unwrap(), |_| 2000.0)
        .unwrap();
    for _ in 0..50 {
        flow.advance(time / 50.0).unwrap();
    }
    flow.temperature().unwrap()[grid.index([cells / 2; 3]).unwrap()]
}

#[test]
fn a_ball_cools_by_radiating_from_its_true_area() {
    let time = 60.0;
    // dT/dt = −3 σ (T⁴ − T_a⁴) / (R ρ c).
    let mut exact: f64 = 2000.0;
    for _ in 0..60_000 {
        let flux = 5.670_374_419e-8 * (exact.powi(4) - 300f64.powi(4));
        exact -= time / 60_000.0 * 3.0 * flux / (0.03 * 7000.0 * 800.0);
    }
    let found = [12, 24].map(|n| radiating_ball(n, time));
    println!("boule : {found:.1?} K, exact {exact:.1} K");
    // Rapporté à la baisse.
    assert!(((found[1] - exact) / (2000.0 - exact)).abs() < 0.03);
}

fn stiffening(_: f64, liquid: f64) -> f64 {
    // De 30 Pa·s fondu à 10⁷ figé.
    30.0 * (1e7f64 / 30.0).powf(1.0 - liquid)
}

/// Étalement d'une colonne de lave à `temperature`, en 1 s : longueur mouillée.
fn spread(temperature: f64) -> f64 {
    let grid = Grid::new([32, 1, 12], [0.05; 3], [STILL, LOOP, STILL]).unwrap();
    let lava = grid.fractions(|x| (0.4 - x.x).min(0.4 - x.z));
    let heat = LiquidHeat::new(basalt(), 1.9).unwrap();
    let mut flow = FreeSurfaceFlow::new(grid, 2700.0, DVec3::NEG_Z * 9.81, lava, |_| DVec3::ZERO)
        .unwrap()
        .with_heat(heat.with_viscosity(stiffening), |_| temperature)
        .unwrap();
    flow.advance(1.0).unwrap();
    (0..32)
        .map(|i| flow.fraction()[grid.index([i, 0, 0]).unwrap()] * 0.05)
        .sum()
}

#[test]
fn molten_lava_spreads_and_frozen_lava_stands() {
    let [molten, frozen] = [1500.0, 1200.0].map(spread);
    println!("fondue {molten:.3} m, figée {frozen:.4} m");
    assert!(molten > 0.8 && (frozen - 0.4).abs() < 0.005);
}

#[test]
fn a_cold_ball_and_the_liquid_end_at_the_same_temperature() {
    let grid = Grid::new([12; 3], [0.05; 3], [STILL; 3]).unwrap();
    let water = grid.fractions(|x| 0.5 - x.z);
    let heat = LiquidHeat::new(Substance::water().melting(ATMOSPHERE).unwrap(), 500.0).unwrap();
    let mut flow = FreeSurfaceFlow::new(grid, 1000.0, DVec3::ZERO, water, |_| DVec3::ZERO)
        .unwrap()
        .with_heat(heat, |_| 350.0)
        .unwrap();
    let ball = Body::new(
        &Sphere::new(0.12).unwrap(),
        50.0,
        DVec3::new(0.31, 0.3, 0.27),
    )
    .unwrap();
    let capacity = 5e4;
    let rank = flow.add_body(ball.with_heat(capacity, 290.0).unwrap());
    let mut last = 0.0;
    for _ in 0..200 {
        flow.advance(20.0).unwrap();
        let ball = &flow.bodies()[rank];
        assert!(ball.temperature >= last && ball.temperature < 350.0);
        last = ball.temperature;
    }
    let taken = capacity * (last - 290.0);
    let given = -flow.heat_received().unwrap();
    println!("boule à {last:.3} K ; reçu {taken:.1} J, donné {given:.1} J");
    assert!((taken / given - 1.0).abs() < 1e-9);
    // Le liquide compte entières les mailles dont le centre est libre.
    let volume = flow.volume();
    let final_guess = (4200.0 * 1000.0 * volume * 350.0 + capacity * 290.0)
        / (4200.0 * 1000.0 * volume + capacity);
    assert!((last - final_guess).abs() < 0.2, "{last} et {final_guess}");
}

#[test]
fn walls_and_air_account_for_all_the_heat() {
    let mut flow = splash(0.6);
    let heat = LiquidHeat::new(Substance::water().melting(ATMOSPHERE).unwrap(), 0.6)
        .and_then(|heat| heat.with_air(250.0, 0.95, 500.0))
        .and_then(|heat| {
            let (hot, cold) = (ThermalWall::Flux(2e4), ThermalWall::Temperature(260.0));
            heat.with_walls(2, hot, ThermalWall::Insulated)?.with_walls(
                0,
                cold,
                ThermalWall::Insulated,
            )
        })
        .and_then(|heat| heat.with_haste(100.0))
        .unwrap();
    flow = flow.with_heat(heat, |_| 275.0).unwrap();
    let start = flow.heat_content().unwrap();
    flow.advance(0.5).unwrap();
    let gained = flow.heat_content().unwrap() - start;
    let received = flow.heat_received().unwrap();
    println!("gagné {gained:.1} J, reçu {received:.1} J");
    assert!(received.abs() > 1e3 && (gained - received).abs() < 1e-6 * start.abs());
    let run = |compute| {
        let mut flow = splash(0.6)
            .with_heat(heat, |x| 270.0 + 10.0 * x.x)
            .unwrap()
            .with_compute(compute);
        flow.advance(0.1).unwrap();
        (flow.temperature(), flow.fraction().to_vec())
    };
    assert!(run(Compute::serial()) == run(Compute::with_threads(3).unwrap()));
}

#[test]
fn impossible_heats_are_refused() {
    let refused = |e: FluidError| matches!(e, FluidError::InvalidInput(_));
    let heat = LiquidHeat::new(basalt(), 1.0).unwrap();
    assert!(refused(LiquidHeat::new(basalt(), -1.0).unwrap_err()));
    assert!(refused(heat.with_air(300.0, 1.5, 0.0).unwrap_err()));
    assert!(refused(heat.with_haste(0.0).unwrap_err()));
    let wall = ThermalWall::Temperature(-5.0);
    assert!(refused(heat.with_walls(0, wall, wall).unwrap_err()));
    let flow = bar(4, 1.0, 1000.0);
    assert!(refused(flow.clone().with_heat(heat, |_| -1.0).unwrap_err()));
    let runny = heat.with_viscosity(|_, _| 0.0);
    assert!(refused(flow.with_heat(runny, |_| 1500.0).unwrap_err()));
}

#[test]
fn a_block_sinks_in_molten_lava_and_is_held_by_frozen_lava() {
    let run = |temperature: f64| {
        let grid = Grid::new([12, 12, 12], [0.05; 3], [STILL; 3]).unwrap();
        let lava = grid.fractions(|x| 0.45 - x.z);
        let heat = LiquidHeat::new(basalt(), 1.9).unwrap();
        let mut flow =
            FreeSurfaceFlow::new(grid, 2700.0, DVec3::NEG_Z * 9.81, lava, |_| DVec3::ZERO)
                .and_then(|f| f.with_heat(heat.with_viscosity(stiffening), |_| temperature))
                .and_then(|f| f.with_volume_error(1e-7))
                .unwrap();
        let steel = Cuboid::new(DVec3::splat(0.08)).unwrap();
        let mass = 7850.0 * 0.16f64.powi(3);
        flow.add_body(Body::new(&steel, mass, DVec3::new(0.3, 0.3, 0.32)).unwrap());
        flow.advance(0.3).unwrap();
        0.32 - flow.bodies()[0].position.z
    };
    let [molten, frozen] = [1500.0, 1200.0].map(run);
    println!("descente : fondue {molten:.4} m, figée {frozen:.6} m");
    assert!(molten > 0.03 && frozen.abs() < 1e-3);
}
