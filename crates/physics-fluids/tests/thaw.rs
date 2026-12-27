//! Corps qui fondent dans leur propre liquide. Références et tolérances :
//! `.agents/validation/reference-cases.md`, « Fonte des pièces ».

use std::f64::consts::PI;

use engine_core::{Cuboid, DVec3, Sphere};
use physics_fluids::{Body, Boundary, FluidError, FreeSurfaceFlow, Grid, LiquidHeat, ThermalWall};
use physics_thermal::{Melting, Substance};

const STILL: Boundary = Boundary::STILL;
const ATMOSPHERE: f64 = 101_325.0;

fn water() -> Melting {
    Substance::water().melting(ATMOSPHERE).unwrap()
}

/// Cuve isolée d'eau à `start` (K) où flotte un glaçon à −20 °C : la cuve une fois tout
/// fondu, la masse de glace et le temps écoulé.
fn iced(cells: usize, start: f64) -> (FreeSurfaceFlow, f64, f64) {
    let h = 0.24 / cells as f64;
    let grid = Grid::new([cells; 3], [h; 3], [STILL; 3]).unwrap();
    let pool = grid.fractions(|x| 0.14 - x.z);
    // Conduit bien mieux que l'eau : le mélange est vite uniforme.
    let heat = LiquidHeat::new(water(), 600.0).unwrap();
    let mut flow = FreeSurfaceFlow::new(grid, 1000.0, DVec3::NEG_Z * 9.81, pool, |_| DVec3::ZERO)
        .and_then(|f| f.with_heat(heat, |_| start))
        .and_then(|f| f.with_drag(1e-3))
        .and_then(|f| f.with_volume_error(1e-8))
        .unwrap();
    let side: f64 = 0.10;
    let ice = 917.0 * side.powi(3);
    let cube = Body::new(
        &Cuboid::new(DVec3::splat(0.5 * side)).unwrap(),
        ice,
        DVec3::new(0.12, 0.12, 0.15),
    )
    .unwrap();
    let below = water().range()[0] - 20.0;
    flow.add_body(cube.with_melting(water(), below).unwrap());
    let before = flow.volume();
    while !flow.bodies().is_empty() {
        assert!(flow.time() < 200.0, "{:?}", flow.bodies()[0].mass());
        flow.advance(0.05).unwrap();
        for rank in flow.molten_bodies().into_iter().rev() {
            flow.absorb_body(rank);
        }
    }
    let melted = flow.time();
    flow.advance(5.0).unwrap();
    println!(
        "eau : {:.6} L puis {:.6} L ; glace {ice:.4} kg, fondue en {melted:.1} s",
        1e3 * before,
        1e3 * flow.volume()
    );
    let gained = 1000.0 * (flow.volume() - before);

    assert!((gained / ice - 1.0).abs() < 1e-6, "{gained}");
    (flow, ice, melted)
}

#[test]
fn melted_ice_cools_the_water_as_the_balance_says() {
    balance(12);
}

#[test]
fn melted_ice_cools_the_water_as_the_balance_says_on_a_finer_grid() {
    balance(18);
}

fn balance(cells: usize) {
    let start = 320.0;
    let (flow, ice, _) = iced(cells, start);
    let pool = 1000.0 * flow.volume() - ice;
    let [melting, _] = water().range();
    let latent = water().molten_energy();
    let (solid, liquid) = (water().solid_capacity(), 4200.0);
    let exact = melting
        + (pool * liquid * (start - melting) - ice * (latent + solid * 20.0))
            / ((pool + ice) * liquid);
    let (t, c) = (flow.temperature().unwrap(), flow.fraction());
    let sum: f64 = c.iter().zip(&t).map(|(c, t)| c * t).sum();
    let found = sum / c.iter().sum::<f64>();
    println!("{cells} mailles : {found:.3} K, bilan {exact:.3} K");
    assert!((found - exact).abs() < 0.02);
}

/// Boule de glace à 0 °C tenue dans une eau immobile plus chaude de `gap` : part de rayon
/// perdue après `time`, et celle de la solution presque stationnaire.
fn shrinking(cells: usize, gap: f64, time: f64) -> [f64; 2] {
    let (radius, side, k) = (0.05, 0.4, 0.6);
    let h = side / cells as f64;
    let grid = Grid::new([cells, cells, cells + 1], [h; 3], [STILL; 3]).unwrap();
    let pool = grid.fractions(|x| side - x.z);
    let [melting, _] = water().range();
    let wall = ThermalWall::Temperature(melting + gap);
    let mut heat = LiquidHeat::new(water(), k).unwrap();
    for axis in 0..3 {
        heat = heat.with_walls(axis, wall, wall).unwrap();
    }
    let mut flow = FreeSurfaceFlow::new(grid, 1000.0, DVec3::ZERO, pool, |_| DVec3::ZERO)
        .and_then(|f| f.with_heat(heat, |_| melting + gap))
        .and_then(|f| f.with_volume_error(1e-7))
        .unwrap();
    // À peine décentrée : la grille ne la voit pas de façon trop régulière.
    let mass = 1000.0 * 4.0 / 3.0 * PI * f64::powi(radius, 3);
    let ball = Body::new(
        &Sphere::new(radius).unwrap(),
        mass,
        DVec3::new(0.2013, 0.1991, 0.2007),
    )
    .unwrap();
    flow.add_body(
        ball.holding([true; 3])
            .without_spin()
            .with_melting(water(), melting)
            .unwrap(),
    );
    for _ in 0..100 {
        flow.advance(time / 100.0).unwrap();
    }
    // ρ L dR/dt = −k ΔT (1/R + 1/√(π a t)) : conduction autour d'une boule presque fixe.
    let diffusivity = k / (1000.0 * 4200.0);
    let rate = k * gap / (1000.0 * water().molten_energy());
    let (mut r, steps) = (radius, 200_000);
    for n in 0..steps {
        let dt = time / steps as f64;
        let t = (n as f64 + 0.5) * dt;
        r -= dt * rate * (1.0 / r + 1.0 / (PI * diffusivity * t).sqrt());
    }
    [flow.bodies()[0].radius(), r].map(|r| 1.0 - r / radius)
}

#[test]
fn an_ice_ball_shrinks_as_conduction_says() {
    for cells in [24, 40] {
        let [found, exact] = shrinking(cells, 4.0, 40_000.0);
        println!("{cells} mailles : rayon perdu {found:.4}, conduction {exact:.4}");
        assert!((found / exact - 1.0).abs() < 0.15);
    }
}

#[test]
fn a_heated_block_ends_up_liquid() {
    let aluminium = Substance::aluminium().melting(ATMOSPHERE).unwrap();
    let [melting, _] = aluminium.range();
    let grid = Grid::new([10, 10, 10], [0.05; 3], [STILL; 3]).unwrap();
    let pool = grid.fractions(|x| 0.08 - x.z);
    let heat = LiquidHeat::new(aluminium, 95.0).unwrap();
    let mut flow = FreeSurfaceFlow::new(grid, 2375.0, DVec3::NEG_Z * 9.81, pool, |_| DVec3::ZERO)
        .and_then(|f| f.with_heat(heat, |_| melting + 20.0))
        .and_then(|f| f.with_volume_error(1e-7))
        .unwrap();
    let half = DVec3::new(0.08, 0.08, 0.1);
    let mass = 2700.0 * 8.0 * half.element_product();
    // Tenu au-dessus du bain, sans le toucher.
    let mut block = Body::new(
        &Cuboid::new(half).unwrap(),
        mass,
        DVec3::new(0.25, 0.25, 0.3),
    )
    .unwrap()
    .holding([true; 3])
    .without_spin()
    .with_melting(aluminium, 300.0)
    .unwrap();
    let need = mass * (aluminium.solid_capacity() * (melting - 300.0) + aluminium.molten_energy());
    let time = 20.0;
    block.heating = need / time;
    flow.add_body(block);
    let volume = flow.volume();
    let mut last = mass;
    while flow.molten_bodies().is_empty() {
        flow.advance(0.1).unwrap();
        let now = flow.bodies()[0].mass();
        assert!(now <= last && flow.time() < 1.1 * time);
        last = now;
    }
    let rank = flow.molten_bodies()[0];
    flow.absorb_body(rank);
    flow.advance(0.1).unwrap();
    let gained = 2375.0 * (flow.volume() - volume);
    println!(
        "bloc de {mass:.3} kg fondu en {:.2} s, prévu {time} s ; bain : {gained:.3} kg de plus",
        flow.time()
    );
    assert!((flow.time() / time - 1.0).abs() < 0.05);
    assert!((gained / mass - 1.0).abs() < 1e-3);
}

#[test]
fn only_a_solid_can_start_melting() {
    let ball = Body::new(&Sphere::new(0.1).unwrap(), 1.0, DVec3::ZERO).unwrap();
    let error = ball.with_melting(water(), 280.0).unwrap_err();
    assert!(matches!(error, FluidError::InvalidInput(_)));
}
