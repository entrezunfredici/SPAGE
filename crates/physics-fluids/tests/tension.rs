//! Tension de surface : solutions exactes. Tolérances et références :
//! `.agents/validation/reference-cases.md`, « Fluides ».

use std::f64::consts::TAU;

use engine_core::DVec3;
use physics_fluids::{Boundary, FluidError, FreeSurfaceFlow, Grid};

const LOOP: Boundary = Boundary::Periodic;

fn fastest(flow: &FreeSurfaceFlow) -> f64 {
    let c = flow.fraction();
    (0..3)
        .flat_map(|a| flow.velocity(a).iter().zip(c))
        .filter(|(_, c)| **c > 0.5)
        .fold(0.0, |m: f64, (u, _)| m.max(u.abs()))
}

/// Goutte de rayon 1 presque ronde, dans le plan ou l'espace : sa forme
/// `r = 1 + a cos 2θ`, ou `1 + a P₂`, oscille.
fn drop(cells_per_radius: usize, flat: bool, amplitude: f64) -> (FreeSurfaceFlow, DVec3) {
    let (h, n) = (1.0 / cells_per_radius as f64, 3 * cells_per_radius);
    let depth = if flat { 1 } else { n };
    let grid = Grid::new([n, n, depth], [h; 3], [LOOP; 3]).unwrap();
    let center = DVec3::new(1.5, 1.5, if flat { 0.5 * h } else { 1.5 });
    let water = grid.fractions(|x| {
        let from = x - center;
        let r = from.length().max(1e-9);
        let c = (from.x / r).powi(2);
        1.0 + amplitude * if flat { 2.0 * c - 1.0 } else { 1.5 * c - 0.5 } - r
    });
    let flow = FreeSurfaceFlow::new(grid, 2.0, DVec3::ZERO, water, |_| DVec3::ZERO)
        .unwrap()
        .with_surface_tension(6.0)
        .unwrap();
    (flow, center)
}

#[test]
fn a_round_drop_holds_the_laplace_pressure() {
    for (flat, exact) in [(true, 6.0), (false, 12.0)] {
        let (mut flow, center) = drop(8, flat, 0.0);
        flow.advance(1.0).unwrap();
        let i = (0..flow.grid().len())
            .min_by(|&i, &j| {
                let far = |i: usize| (flow.grid().cell_center(i) - center).length();
                far(i).total_cmp(&far(j))
            })
            .unwrap();
        let pressure = flow.pressure()[i];
        // Vitesse rapportée à celle d'une ride de la taille de la goutte.
        let stray = fastest(&flow) / 3f64.sqrt();
        println!(
            "goutte ronde, plan : {flat}, pression {pressure} pour {exact}, vitesse parasite {stray:e}"
        );
        assert!((pressure / exact - 1.0).abs() < 0.03 && stray < 0.03);
    }
}

/// Période mesurée d'une goutte, rapportée à celle de Rayleigh, et amplitude après
/// une période.
fn oscillation(cells_per_radius: usize, flat: bool) -> [f64; 2] {
    let (mut flow, center) = drop(cells_per_radius, flat, 0.05);
    let grid = *flow.grid();
    let volume = flow.volume();
    // ω² = n (n² − 1) σ / (ρ R³) dans le plan, n (n − 1) (n + 2) σ / (ρ R³) sinon.
    let omega = (if flat { 6.0 } else { 8.0 } * 3f64).sqrt();
    let stretch = |flow: &FreeSurfaceFlow| -> f64 {
        (0..grid.len())
            .map(|i| {
                let d = grid.cell_center(i) - center;
                let across = if flat {
                    d.y * d.y
                } else {
                    0.5 * (d.y * d.y + d.z * d.z)
                };
                flow.fraction()[i] * (d.x * d.x - across)
            })
            .sum()
    };
    let first = stretch(&flow);
    let samples = 80;
    let (mut before, mut crossings, mut last) = (first, Vec::new(), 0.0f64);
    for sample in 1..=samples {
        flow.advance(1.5 * TAU / omega / f64::from(samples))
            .unwrap();
        let now = stretch(&flow);
        let phase = 1.5 * f64::from(sample) / f64::from(samples);
        if now * before < 0.0 {
            let step = 1.5 / f64::from(samples);
            crossings.push(phase - step * now / (now - before));
        }
        if (0.75..1.25).contains(&phase) {
            last = last.max(now / first);
        }
        before = now;
    }
    assert!((flow.volume() / volume - 1.0).abs() < 1e-9);
    // Deux passages de même sens sont à une période.
    [crossings[2] - crossings[0], last]
}

#[test]
fn a_flat_drop_oscillates_at_the_rayleigh_frequency() {
    let flat = [8, 16].map(|cells| oscillation(cells, true));
    println!("goutte plane [période, amplitude] : {flat:?}");
    assert!((flat[1][0] - 1.0).abs() < 0.03 && flat[1][1] > 0.9);
}

#[test]
fn a_round_drop_oscillates_at_the_rayleigh_frequency() {
    let round = oscillation(8, false);
    println!("goutte ronde [période, amplitude] : {round:?}");
    assert!((round[0] - 1.0).abs() < 0.04 && round[1] > 0.8);
}
/// Période d'une ride, où pesanteur et tension comptent autant, rapportée à
/// `ω² = (g k + σ k³ / ρ) tanh(k H)`.
fn ripple(cells: usize) -> f64 {
    let h = 1.0 / cells as f64;
    let boundaries = [LOOP, Boundary::STILL, LOOP];
    let grid = Grid::new([cells, cells * 3 / 4, 1], [h, h, 1.0], boundaries).unwrap();
    let (depth, height, gravity) = (0.47, 0.004, 9.81);
    let shape = |x: DVec3| (TAU * x.x).cos();
    let water = grid.fractions(|x| depth + height * shape(x) - x.y);
    let tension = gravity / (TAU * TAU);
    let mut flow = FreeSurfaceFlow::new(grid, 1.0, DVec3::NEG_Y * gravity, water, |_| DVec3::ZERO)
        .unwrap()
        .with_surface_tension(tension)
        .unwrap();
    let omega = (2.0 * gravity * TAU * (TAU * depth).tanh()).sqrt();
    let (mut before, mut crossings) = (1.0f64, Vec::new());
    for sample in 1..=320 {
        let step = 2.5 / 320.0;
        flow.advance(step * TAU / omega).unwrap();
        let now: f64 = (0..grid.len())
            .map(|i| flow.fraction()[i] * shape(grid.cell_center(i)))
            .sum();
        if now * before < 0.0 {
            crossings.push(step * f64::from(sample) - step * now / (now - before));
        }
        before = now;
    }
    0.5 * (crossings[4] - crossings[0])
}

#[test]
fn a_ripple_oscillates_at_the_capillary_gravity_frequency() {
    let periods = [16, 32, 64].map(ripple);
    println!("ride, période / théorie : {periods:?}");
    assert!((periods[1] - 1.0).abs() < 0.01 && (periods[2] - 1.0).abs() < 0.005);
}

#[test]
fn impossible_tensions_are_refused() {
    let (flow, _) = drop(4, true, 0.0);
    for tension in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        let refused = flow.clone().with_surface_tension(tension);
        assert!(matches!(refused, Err(FluidError::InvalidInput(_))));
    }
}
