//! Trempe d'un corps chaud dans l'eau. Références et tolérances :
//! `.agents/validation/reference-cases.md`, « Trempe ».

use engine_core::{DVec3, Sphere};
use physics_fluids::{Body, Boundary, FreeSurfaceFlow, Grid, LiquidHeat, Quench};
use physics_thermal::Substance;

const ATMOSPHERE: f64 = 101_325.0;
const DENSITY: f64 = 958.4;
const GRAVITY: DVec3 = DVec3::new(0.0, 0.0, -9.81);

fn quench() -> Quench {
    Quench::water(ATMOSPHERE, 9.81).unwrap()
}

#[test]
fn film_boiling_matches_the_measured_spheres() {
    // Liu et Theofanous 1996, eau à 100 °C presque immobile : diamètre, puis température de
    // la paroi (°C) et flux, avec et sans rayonnement (kW/m²).
    let runs: [(f64, &[[f64; 3]]); 2] = [
        (
            6.35e-3,
            &[
                [790.0, 190.06, 152.30],
                [672.0, 162.33, 138.92],
                [575.0, 133.30, 118.33],
                [493.0, 109.65, 99.87],
                [426.0, 87.36, 80.78],
                [369.0, 72.60, 68.08],
                [320.0, 61.57, 58.44],
                [278.0, 52.26, 50.06],
            ],
        ),
        (
            9.53e-3,
            &[
                [731.0, 154.77, 124.74],
                [636.0, 128.44, 108.48],
                [554.0, 106.69, 93.18],
                [484.0, 87.99, 78.70],
                [424.0, 75.85, 69.35],
                [372.0, 63.03, 58.41],
                [327.0, 53.55, 50.23],
                [289.0, 46.84, 44.42],
            ],
        ),
    ];
    for (diameter, points) in runs {
        for [wall, total, film] in points {
            let over = wall - 100.0;
            let film = quench().film(over, diameter) / (1e3 * film);
            let total = quench().flux(over, diameter, 0.0) / (1e3 * total);
            println!(
                "{:.2} mm, {wall} °C : film {film:.3}, total {total:.3}",
                1e3 * diameter
            );
            assert!((film - 1.0).abs() < 0.2 && (total - 1.0).abs() < 0.2);
        }
    }
}

#[test]
fn the_curve_peaks_then_falls_to_the_film() {
    let flux = |over: f64| quench().flux(over, 0.05, 0.0);
    let peak = quench().critical_flux();
    println!("10 K : {:.0} W/m², critique {peak:.0} W/m²", flux(10.0));
    assert_eq!(flux(-5.0), 0.0);
    assert!((1.0e6..1.2e6).contains(&peak));
    let curve: Vec<f64> = (1..600).map(|k| flux(f64::from(k))).collect();
    let top = curve.iter().fold(0.0, |a: f64, b| a.max(*b));
    assert!(top <= peak * (1.0 + 1e-12) && top > 0.8 * peak);
    // Continue : aucun saut entre les régimes.
    for pair in curve[5..].windows(2) {
        assert!((pair[1] / pair[0]).ln().abs() < 0.6, "{pair:?}");
    }
    let least = (100..400)
        .map(|k| flux(f64::from(k)))
        .fold(f64::MAX, f64::min);
    assert!(least < 0.1 * peak && flux(700.0) > 1.5 * least);
}

/// Bassin de 30 × 15 × 20 cm, comme celui de Brissot, à `below` K sous l'ébullition.
fn bath(below: f64) -> FreeSurfaceFlow {
    let water = Substance::water();
    let heat = LiquidHeat::new(water.melting(ATMOSPHERE).unwrap(), 0.68)
        .unwrap()
        .with_boiling(water.vaporization(ATMOSPHERE).unwrap(), 0.0589)
        .unwrap()
        .with_expansion(7.5e-4, 373.0)
        .unwrap()
        .with_quench(quench());
    let grid = Grid::new([12, 6, 8], [0.025; 3], [Boundary::STILL; 3]).unwrap();
    let full = grid.fractions(|x| 0.16 - x.z);
    let start = quench().boiling_temperature() - below;
    FreeSurfaceFlow::new(grid, DENSITY, GRAVITY, full, |_| DVec3::ZERO)
        .unwrap()
        .with_drag(2.8e-4)
        .unwrap()
        .with_heat(heat, |_| start)
        .unwrap()
}

/// Boule tenue au milieu du bassin : rayon, kg/m³, J/(kg·K), W/(m·K), température (K).
fn ball(radius: f64, [density, capacity, conductivity]: [f64; 3], t: f64) -> Body {
    let mass = density * 4.0 / 3.0 * std::f64::consts::PI * radius.powi(3);
    let place = DVec3::new(0.15, 0.075, 0.08);
    Body::new(&Sphere::new(radius).unwrap(), mass, place)
        .unwrap()
        .holding([true; 3])
        .with_heat(mass * capacity, t)
        .unwrap()
        .with_conductivity(conductivity)
        .unwrap()
}

#[test]
fn a_nickel_ball_cools_as_fast_as_measured() {
    // Brissot et al. 2025 : bille de 1 cm, de 830 °C à la fin du film, dans une eau à 98 puis
    // 95 °C. Leur loi : (T − T_s)^¼ perd A t / 4.
    for (below, end, rate) in [(2.0, 250.0, 0.1448), (5.0, 285.0, 0.1492)] {
        let mut flow = bath(below);
        flow.add_body(ball(0.005, [8470.0, 444.0, 90.0], 830.0 + 273.15));
        let quarter = |t: f64| (t - 100.0f64).powf(0.25);
        let measured = 4.0 * (quarter(830.0) - quarter(end)) / rate;
        let (mut time, step) = (0.0, 0.5);
        while flow.bodies()[0].temperature > end + 273.15 && time < 100.0 {
            flow.advance(step).unwrap();
            time += step;
        }
        println!(
            "eau à {} °C : {time:.1} s, mesuré {measured:.1} s",
            100.0 - below
        );
        assert!((time / measured - 1.0).abs() < 0.2);
        // Le film tombe : bien plus vite qu'au rythme du film.
        let fallen = time;
        while flow.bodies()[0].temperature > 110.0 + 273.15 && time < 100.0 {
            flow.advance(step).unwrap();
            time += step;
        }
        println!("puis {:.1} s jusqu'à 110 °C", time - fallen);
        assert!(time - fallen < 15.0);
    }
}

#[test]
fn a_quenched_ball_turns_its_heat_into_steam() {
    let mut flow = bath(0.0);
    let steel = [7850.0, 600.0, 30.0];
    let ball = ball(0.03, steel, 1073.0);
    let capacity = ball.mass() * steel[1];
    flow.add_body(ball);
    flow.advance(0.02).unwrap();
    let content = |flow: &FreeSurfaceFlow| {
        [
            DENSITY * flow.volume() + flow.evaporated(),
            flow.heat_content().unwrap() - flow.heat_received().unwrap(),
        ]
    };
    let (start, hot) = (content(&flow), flow.bodies()[0].temperature);
    let vapor = flow.evaporated();
    flow.advance(10.0).unwrap();
    let given = capacity * (hot - flow.bodies()[0].temperature);
    let now = content(&flow);
    let made = (flow.evaporated() - vapor) * 2.2565e6;
    println!(
        "rendu {given:.0} J, vapeur {:.3}, masse {:e}",
        made / given,
        now[0] / start[0] - 1.0
    );
    println!("chaleur {:e}", (now[1] - start[1]) / given);
    assert!((now[0] / start[0] - 1.0).abs() < 1e-3);
    assert!((now[1] - start[1]).abs() < 0.02 * given);
    assert!((0.7..1.05).contains(&(made / given)));
}
