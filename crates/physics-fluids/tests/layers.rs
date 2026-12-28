//! Deux liquides superposés et liquide versé. Références :
//! `.agents/validation/reference-cases.md`, « Fluides ».

use std::f64::consts::PI;

use engine_core::{Cuboid, DVec3};
use physics_fluids::{Body, Boundary, FreeSurfaceFlow, Grid};

const G: f64 = 9.81;
const DOWN: DVec3 = DVec3::new(0.0, 0.0, -G);
const WATER: f64 = 998.2;
const OIL: f64 = 855.0;

fn largest(flow: &FreeSurfaceFlow) -> f64 {
    (0..3)
        .flat_map(|a| flow.velocity(a))
        .fold(0.0, |m, u| m.max(u.abs()))
}

fn oil(flow: &FreeSurfaceFlow) -> f64 {
    let share = flow.light_share().unwrap();
    let cells: f64 = (flow.fraction().iter().zip(share))
        .map(|(c, s)| c * s)
        .sum();
    cells * flow.grid().cell_volume()
}

#[test]
fn oil_at_rest_on_water_stays_and_weighs_less() {
    let grid = Grid::new([6, 5, 10], [0.1; 3], [Boundary::STILL; 3]).unwrap();
    let mut flow = FreeSurfaceFlow::new(grid, WATER, DOWN, grid.fractions(|x| 0.72 - x.z), |_| {
        DVec3::ZERO
    })
    .unwrap()
    .with_light_liquid(OIL, 0.1, |x| f64::from(u8::from(x.z > 0.4)))
    .unwrap();
    let before = oil(&flow);
    flow.advance(2.0).unwrap();
    assert!(largest(&flow) < 1e-6, "{:e}", largest(&flow));
    assert!((oil(&flow) / before - 1.0).abs() < 1e-9);
    // Au milieu de la première maille : 0,32 m de pétrole sur 0,35 m d'eau.
    let expected = G * (OIL * 0.32 + WATER * 0.35);
    // La face entre les deux liquides pèse leur moyenne : c'est exact à plat.
    assert!((flow.pressure()[0] / expected - 1.0).abs() < 1e-3);
}

/// Oscillation de l'interface, le dessus restant presque plat :
/// `ω² = g k (ρ₁ − ρ₂) / (ρ₁ coth k h₁ + ρ₂ coth k h₂)`. Le calcul donne au pétrole l'inertie
/// de l'eau (`ρ₂` remplacé par `ρ₁` en bas) : période 3,8 % plus longue.
#[test]
fn an_internal_wave_has_the_right_period() {
    let ratio = |n: usize| {
        let (length, h) = (1.0, 1.0 / n as f64);
        let grid = Grid::new(
            [n, 1, n + n / 4],
            [h, 1.0, h],
            [Boundary::STILL, Boundary::Periodic, Boundary::STILL],
        )
        .unwrap();
        let k = PI / length;
        let mut flow =
            FreeSurfaceFlow::new(grid, WATER, DOWN, grid.fractions(|x| 1.0 - x.z), |_| {
                DVec3::ZERO
            })
            .unwrap()
            .with_light_liquid(OIL, 0.1, |x| {
                let level = 0.5 + 0.03 * (k * x.x).cos();
                (0.5 + (x.z - level) / h).clamp(0.0, 1.0)
            })
            .unwrap();
        // Quantité d'eau de la première colonne, moins celle de la dernière.
        let tilt = |flow: &FreeSurfaceFlow| -> f64 {
            let share = flow.light_share().unwrap();
            (0..flow.grid().len())
                .map(|i| {
                    let x = flow.grid().cell_center(i).x;
                    (k * x).cos() * flow.fraction()[i] * (1.0 - share[i])
                })
                .sum()
        };
        let coth = 1.0 / (k * 0.5).tanh();
        let omega = (G * k * (WATER - OIL) / ((WATER + OIL) * coth)).sqrt();
        let period = 2.0 * PI / omega;
        let start = tilt(&flow);
        let step = period / 200.0;
        let mut last = start;
        for k in 1..200 {
            flow.advance(step).unwrap();
            let now = tilt(&flow);
            if now < 0.0 {
                // Premier passage à plat : un quart de période.
                let at = (f64::from(k) - now / (now - last)) * step;
                return 4.0 * at / period;
            }
            last = now;
        }
        f64::NAN
    };
    let ratios = [16, 32, 64].map(ratio);
    let expected = (2.0 * WATER / (WATER + OIL)).sqrt();
    println!("période / théorie : {ratios:.4?}, attendu {expected:.4}");
    let gaps = ratios.map(|r| (r / expected - 1.0).abs());
    assert!(
        gaps[1] < 0.7 * gaps[0] && gaps[2] < 0.7 * gaps[1],
        "{gaps:?}"
    );
    assert!(gaps[2] < 0.03, "{gaps:?}");
}

#[test]
fn mixed_oil_rises_and_none_is_lost_around_a_floating_box() {
    let grid = Grid::new([8, 8, 10], [0.1; 3], [Boundary::STILL; 3]).unwrap();
    let mut flow = FreeSurfaceFlow::new(grid, WATER, DOWN, grid.fractions(|x| 0.62 - x.z), |_| {
        DVec3::ZERO
    })
    .unwrap()
    .with_light_liquid(OIL, 0.1, |_| 0.3)
    .unwrap();
    let cube = Cuboid::new(DVec3::splat(0.15)).unwrap();
    let body = Body::new(&cube, 500.0 * 0.027, DVec3::new(0.4, 0.4, 0.75)).unwrap();
    flow.add_body(body.without_spin());
    let before = flow.light_volume();
    flow.advance(12.0).unwrap();
    let share = flow.light_share().unwrap();
    let at = |z: usize| share[flow.grid().index([0, 0, z]).unwrap()];
    println!(
        "part de pétrole, du fond à la surface : {:.3?}",
        [0, 2, 4, 5].map(at)
    );
    assert_eq!(flow.light_volume(), before);
    assert!(at(0) < 0.02 && at(5) > 0.9);
    // Le pétrole porte un peu moins que l'eau.
    println!("cube à {:.3} m", flow.bodies()[0].position.z);
}

/// Une gerbe rapide multiplie le débit entre deux pas : l'eau ne la dépasse que de peu, en
/// éclaboussant et en tombant.
#[test]
fn fast_water_poured_between_two_steps_gains_no_speed() {
    let grid = Grid::new([12, 8, 10], [0.1; 3], [Boundary::STILL; 3]).unwrap();
    let mut flow = FreeSurfaceFlow::new(grid, WATER, DOWN, grid.fractions(|x| 0.5 - x.z), |_| {
        DVec3::ZERO
    })
    .unwrap();
    let start = flow.volume();
    for v in [2.0, 5.0, 10.0, 20.0] {
        for lean in [0.0, 0.5, 2.0] {
            flow.advance(1.0 / 120.0).unwrap();
            let before = flow.volume();
            let v = v * DVec3::new(lean, 0.3 * lean, -1.0).normalize();
            let added = flow
                .add_liquid(DVec3::new(0.45, 0.45, 0.52), 4e-4, v, 293.0)
                .unwrap();
            assert!((flow.volume() - before - added).abs() < 1e-12);
            for k in 1..=12 {
                flow.advance(1.0 / 120.0).unwrap();
                let most = 1.25 * v.length() + G * f64::from(k) / 120.0;
                assert!(largest(&flow) < most, "{v} : {}", largest(&flow));
            }
        }
    }
    assert!((flow.volume() - start - 12.0 * 4e-4).abs() < 1e-9);
}

#[test]
fn poured_water_fills_the_tank_under_the_oil_and_stops_at_the_brim() {
    let grid = Grid::new([8, 6, 10], [0.1; 3], [Boundary::STILL; 3]).unwrap();
    let mut flow = FreeSurfaceFlow::new(grid, WATER, DOWN, grid.fractions(|x| 0.5 - x.z), |_| {
        DVec3::ZERO
    })
    .unwrap()
    .with_light_liquid(OIL, 0.1, |x| f64::from(u8::from(x.z > 0.3)))
    .unwrap();
    let cube = Cuboid::new(DVec3::splat(0.15)).unwrap();
    let body = Body::new(&cube, 500.0 * 0.027, DVec3::new(0.55, 0.3, 0.6)).unwrap();
    flow.add_body(body.without_spin());
    let (start, crude) = (flow.volume(), flow.light_volume());
    let mut added = 0.0;
    for k in 0..240 {
        let x = DVec3::new(
            0.15,
            0.25 + 0.001 * f64::from(k % 7),
            0.55 + 0.0005 * f64::from(k),
        );
        added += (flow.add_liquid(x, 2.5e-4, DVec3::new(1.0, 0.0, -4.0), 293.0)).unwrap();
        flow.advance(1.0 / 60.0).unwrap();
    }
    assert!((added - 0.06).abs() < 1e-12, "{added}");
    flow.advance(3.0).unwrap();
    println!(
        "versé {added:.4} m³ ; volume {:.4} pour {:.4} m³",
        flow.volume(),
        start + added
    );
    assert!((flow.volume() / (start + added) - 1.0).abs() < 1e-3);
    assert_eq!(flow.light_volume(), crude);
    let bottom = flow.light_share().unwrap()[0];
    assert!(bottom < 0.05, "{bottom}");
    // Au bord, la boîte refuse le reste.
    let mut refused = 0.0;
    for _ in 0..200 {
        let x = DVec3::new(0.15, 0.25, 0.95);
        refused += 0.01 - flow.add_liquid(x, 0.01, DVec3::ZERO, 293.0).unwrap();
        flow.advance(1.0 / 60.0).unwrap();
    }
    assert!(refused > 0.5 && flow.volume() < 0.96 * 0.48);
}
