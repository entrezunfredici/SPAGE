//! Ébullition d'un liquide à surface libre. Références et tolérances :
//! `.agents/validation/reference-cases.md`, « Ébullition d'un bassin ».

use engine_core::{DVec3, Sphere};
use physics_fluids::{Body, Boundary, FreeSurfaceFlow, Grid, LiquidHeat, ThermalWall};
use physics_thermal::{Substance, Vaporization};

const ATMOSPHERE: f64 = 101_325.0;
const DENSITY: f64 = 958.4;
const TENSION: f64 = 0.0589;
const GRAVITY: DVec3 = DVec3::new(0.0, 0.0, -9.81);

fn steam() -> Vaporization {
    Substance::water().vaporization(ATMOSPHERE).unwrap()
}

/// Eau qui bout, chauffée par le fond de `flux` (W/m²).
fn heat(flux: f64) -> LiquidHeat {
    mixed(flux, 0.68)
}

/// Comme [`heat`], avec une conductivité (W/(m·K)) choisie.
fn mixed(flux: f64, conductivity: f64) -> LiquidHeat {
    let melting = Substance::water().melting(ATMOSPHERE).unwrap();
    LiquidHeat::new(melting, conductivity)
        .unwrap()
        .with_walls(2, ThermalWall::Flux(flux), ThermalWall::Insulated)
        .unwrap()
        .with_boiling(steam(), TENSION)
        .unwrap()
}

/// Colonne d'eau d'une maille de large, de `depth` m, où rien ne circule.
fn column(cells: usize, h: f64, depth: f64, heat: LiquidHeat, t: f64) -> FreeSurfaceFlow {
    let around = [Boundary::Periodic, Boundary::Periodic, Boundary::STILL];
    let grid = Grid::new([1, 1, cells], [h; 3], around).unwrap();
    let water = grid.fractions(|x| depth - x.z);
    FreeSurfaceFlow::new(grid, DENSITY, GRAVITY, water, |_| DVec3::ZERO)
        .unwrap()
        .with_heat(heat, |_| t)
        .unwrap()
}

/// Bassin de 60 × 40 × 40 cm, rempli sur 26 cm.
fn pool(heat: LiquidHeat, t: f64) -> FreeSurfaceFlow {
    let grid = Grid::new([12, 8, 8], [0.05; 3], [Boundary::STILL; 3]).unwrap();
    let water = grid.fractions(|x| 0.26 - x.z);
    FreeSurfaceFlow::new(grid, DENSITY, GRAVITY, water, |_| DVec3::ZERO)
        .unwrap()
        .with_drag(2.8e-4)
        .unwrap()
        .with_heat(heat, |_| t)
        .unwrap()
}

/// Température d'ébullition à la surface, en K.
fn boiling() -> f64 {
    steam().temperature(ATMOSPHERE)
}

/// Masse et chaleur : ce qui manque est sorti en vapeur, et la chaleur du fond se retrouve.
fn assert_balanced(flow: &FreeSurfaceFlow, start: [f64; 2], given: f64) {
    let mass = DENSITY * flow.volume() + flow.evaporated();
    assert!((mass / start[0] - 1.0).abs() < 1e-9, "{mass}, {start:?}");
    let gained = flow.heat_content().unwrap() - start[1];
    let received = flow.heat_received().unwrap();
    assert!(
        (gained - received).abs() < 1e-6 * given,
        "{gained} {received}"
    );
}

fn content(flow: &FreeSurfaceFlow) -> [f64; 2] {
    [DENSITY * flow.volume(), flow.heat_content().unwrap()]
}

#[test]
fn a_steady_column_holds_the_vapor_of_the_drift_flux_law() {
    let flux = 50e3;
    // Peu profonde, elle bout au fond à peine plus chaud qu'à la surface.
    let mut flow = column(24, 0.01, 0.2, heat(flux), boiling());
    let start = content(&flow);
    flow.advance(30.0).unwrap();
    assert_balanced(&flow, start, flux * 1e-4 * 30.0);
    let before = flow.evaporated();
    flow.advance(10.0).unwrap();
    let rate = (flow.evaporated() - before) / 10.0;
    let expected = flux * 1e-4 / steam().heat();
    println!("débit de vapeur : {:.4} de Q/L", rate / expected);
    assert!((rate / expected - 1.0).abs() < 0.01);
    // α = j / (j + V), avec V = √2 (σ g Δρ / ρ²)^¼.
    let vapor = steam().vapor_density(ATMOSPHERE);
    let j = flux / (steam().heat() * vapor);
    let rise = 2f64.sqrt() * (TENSION * 9.81 * (DENSITY - vapor) / DENSITY.powi(2)).powf(0.25);
    let void = flow.void_fraction().unwrap()[10];
    println!("vapeur : {void:.4}, loi {:.4}", j / (j + rise));
    assert!((void / (j / (j + rise)) - 1.0).abs() < 0.02);
}

#[test]
fn boiling_starts_when_the_water_has_its_heat() {
    // 2 K sous l'ébullition, dans un bassin qui se mélange.
    let flux = 60e3;
    let warm = heat(flux).with_expansion(7.5e-4, 373.0).unwrap();
    let mut flow = pool(warm, boiling() - 2.0);
    let start = content(&flow);
    let area = 0.6 * 0.4;
    let expected = start[0] * 4200.0 * 2.0 / (flux * area);
    flow.advance(0.5 * expected).unwrap();
    assert!(flow.evaporated() < 1e-3 * start[0], "{}", flow.evaporated());
    assert_balanced(&flow, start, flux * area * 0.5 * expected);
    flow.advance(expected).unwrap();
    assert_balanced(&flow, start, flux * area * 1.5 * expected);
    let made = flow.evaporated() * steam().heat() / (flux * area * 0.5 * expected);
    println!("{expected:.1} s, vapeur {made:.3} de la chaleur en trop");
    assert!((0.7..1.05).contains(&made));
}

#[test]
fn vapor_collapses_in_cold_water() {
    let mut flow = column(24, 0.01, 0.2, heat(300e3), 330.0);
    let start = content(&flow);
    flow.advance(10.0).unwrap();
    assert_balanced(&flow, start, 300.0);
    assert_eq!(flow.evaporated(), 0.0);
    let t = flow.temperature().unwrap();
    println!("{:.2} au fond, {:.2} en haut", t[0], t[18]);
    assert!(t[0] > 373.0 && t[18] < 340.0);
}

#[test]
fn deep_water_boils_hotter() {
    let mut flow = column(20, 0.5, 9.0, heat(200e3), boiling() + 20.0);
    flow.advance(5.0).unwrap();
    let t = flow.temperature().unwrap();
    for (k, t) in t.iter().enumerate().take(17) {
        let depth = flow.volume() / 0.25 - (k as f64 + 0.5) * 0.5;
        let p = ATMOSPHERE + DENSITY * 9.81 * depth;
        let exact = Substance::water().boiling_temperature(p).unwrap().unwrap();
        assert!((t - exact).abs() < 0.25, "{depth} m : {t}, {exact}");
    }
}

#[test]
fn a_hot_ball_boils_the_water_around_it() {
    // Conductivité de l'eau brassée par ses bulles, bien plus fine que les mailles.
    let mut flow = pool(mixed(0.0, 50.0), boiling());
    // Boule d'acier de 7,3 cm de rayon, à 600 °C.
    let place = DVec3::new(0.3, 0.2, 0.08);
    let ball = Body::new(&Sphere::new(0.073).unwrap(), 12.8, place)
        .unwrap()
        .holding([true; 3]);
    let capacity = 12.8 * 490.0;
    flow.add_body(ball.with_heat(capacity, 873.0).unwrap());
    flow.advance(0.05).unwrap();
    let start = content(&flow);
    let hot = flow.bodies()[0].temperature;
    flow.advance(5.0).unwrap();
    let given = capacity * (hot - flow.bodies()[0].temperature);
    let mass = DENSITY * flow.volume() + flow.evaporated();
    let lost = flow.evaporated() * steam().heat();
    println!("rendu {given:.0} J, vapeur {lost:.0} J");
    // La vapeur du dernier pas n'est retirée qu'au suivant, autour du corps.
    assert!((mass / start[0] - 1.0).abs() < 1e-5, "{mass} {start:?}");
    assert!(given > 0.0 && lost > 0.8 * given && lost < given);
}
