//! États et énergies comparés aux valeurs publiées. Sources et tolérances :
//! `.agents/validation/reference-cases.md`, « États de la matière ».

use physics_thermal::{Melting, State, Substance, ThermalError};

const ATMOSPHERE: f64 = 101_325.0;

fn all() -> [Substance; 5] {
    [
        Substance::water(),
        Substance::carbon_dioxide(),
        Substance::iron(),
        Substance::aluminium(),
        Substance::copper(),
    ]
}

fn assert_near(found: f64, expected: f64, tolerance: f64) {
    let gap = (found / expected - 1.0).abs();
    assert!(gap < tolerance, "{found} au lieu de {expected} : {gap:.2e}");
}

#[test]
fn water_curves_give_the_check_values_of_iapws() {
    let water = Substance::water();
    // R7-97, tableau 35 ; R14-08, tableau 3.
    for (t, p) in [
        (300.0, 0.353_658_941e4),
        (500.0, 0.263_889_776e7),
        (600.0, 0.123_443_146e8),
        (230.0, 8.947_35),
    ] {
        assert_near(water.vapor_pressure(t).unwrap(), p, 1e-6);
    }
    for (t, p) in [
        (260.0, 138.268e6),
        (254.0, 268.685e6),
        (265.0, 479.640e6),
        (320.0, 1356.76e6),
        (550.0, 6308.71e6),
    ] {
        let found = water.melting_temperature(p).unwrap().unwrap();
        assert!((found - t).abs() < 1e-3, "{found} K au lieu de {t} K");
    }
}

#[test]
fn everyday_changes_of_state_happen_where_they_should() {
    let water = Substance::water();
    let boiling = |p| water.boiling_temperature(p).unwrap().unwrap() - 273.15;
    assert!((boiling(ATMOSPHERE) - 99.974).abs() < 1e-3);
    // Au sommet de l'Everest, environ 34 kPa ; dans une cocotte, 2 atm.
    assert!((boiling(33.7e3) - 71.7).abs() < 0.5);
    assert!((boiling(2.0 * ATMOSPHERE) - 120.6).abs() < 0.3);
    // La pression fait fondre la glace ordinaire : la courbe recule.
    let melting = |p| water.melting_temperature(p).unwrap().unwrap() - 273.15;
    assert!((melting(ATMOSPHERE) - 0.0025).abs() < 1e-3);
    assert!(melting(1e7) < -0.7);
    // La neige carbonique se sublime (Span et Wagner, § 3.4) ; elle ne fond pas à l'air.
    let ice = Substance::carbon_dioxide();
    assert_eq!(ice.melting_temperature(ATMOSPHERE), Ok(None));
    assert_eq!(ice.boiling_temperature(ATMOSPHERE), Ok(None));
    assert_eq!(ice.state(194.6, ATMOSPHERE), Ok(State::Solid));
    assert_eq!(ice.state(194.8, ATMOSPHERE), Ok(State::Gas));
    assert_eq!(ice.state(250.0, 5e6), Ok(State::Liquid));
    assert_eq!(ice.state(310.0, 8e6), Ok(State::Supercritical));
}

#[test]
fn the_three_states_meet_at_the_triple_point() {
    for s in all() {
        let [t, p] = s.triple_point();
        let state = |dt: f64, share: f64| s.state(t + dt, p * share).unwrap();
        assert_eq!(state(-0.01, 1.0), State::Solid, "{}", s.name());
        assert_eq!(state(0.01, 1.01), State::Liquid, "{}", s.name());
        assert_eq!(state(0.01, 0.9), State::Gas, "{}", s.name());
        if let Some([t, p]) = s.critical_point() {
            assert_near(s.vapor_pressure(t).unwrap(), p, 1e-5);
            assert_eq!(s.state(t + 1.0, p * 0.99), Ok(State::Gas));
            assert_eq!(s.state(t - 1.0, p * 1.01), Ok(State::Liquid));
        }
    }
}

#[test]
fn metal_vapors_match_the_janaf_tables() {
    // log₁₀ de la pression de vapeur en bar : colonne « log Kf » du gaz.
    let cases = [
        (Substance::iron(), [-13.824, -3.429, -1.505]),
        (Substance::aluminium(), [-10.292, -2.211, -0.644]),
        (Substance::copper(), [-10.807, -2.364, -0.763]),
    ];
    for (metal, logs) in cases {
        for (t, log) in [1000.0, 2000.0, 2500.0].into_iter().zip(logs) {
            let found = (metal.vapor_pressure(t).unwrap() / 1e5).log10();
            println!("{} à {t} K : {found:.3} pour {log}", metal.name());
            // Solide : une capacité moyenne lisse les changements de structure du fer.
            let tolerance = if t < 1100.0 { 0.12 } else { 0.02 };
            assert!((found - log).abs() < tolerance, "{found} pour {log}");
        }
    }
}

#[test]
fn energies_match_published_tables() {
    let water = Substance::water();
    // Chaleurs reçues à partir de l'eau liquide au point triple, où R7-97 vaut zéro.
    let [triple, p] = water.triple_point();
    let origin = water.energy(triple, p * 1.0001).unwrap();
    let h = |t, p| (water.energy(t, p).unwrap() - origin) / 1e3;
    for (t, p, published, tolerance) in [
        (300.0, 3e6, 115.331, 0.03),
        (500.0, 3e6, 975.542, 0.03),
        (300.0, 3500.0, 2549.911, 0.001),
        (700.0, 3500.0, 3335.684, 0.001),
    ] {
        println!("eau {t} K : {:.1} pour {published} kJ/kg", h(t, p));
        assert_near(h(t, p), published, tolerance);
    }
    // Glace (IAPWS R10-06) : fusion sous 1 atm.
    assert_near(water.fusion_heat(273.1525), 333.4e3, 2e-3);
    // Span et Wagner, tableau 34 : h″ − h′.
    let ice = Substance::carbon_dioxide();
    for (t, heat) in [(216.592, 350.376e3), (230.0, 328.03e3), (250.0, 289.33e3)] {
        assert_near(ice.vaporization_heat(t), heat, 2e-3);
    }
}

#[test]
fn heats_and_curves_obey_clausius_clapeyron() {
    // L = T Δv dp/dT, avec une vapeur parfaite, loin du point critique.
    let slope = |s: &Substance, t: f64| {
        (s.vapor_pressure(t + 0.01).unwrap() - s.vapor_pressure(t - 0.01).unwrap()) / 0.02
    };
    for (s, r, t, tolerance) in [
        (Substance::water(), 461.52, 330.0, 0.01),
        (Substance::water(), 461.52, 260.0, 0.01),
        (Substance::carbon_dioxide(), 188.92, 190.0, 0.07),
        (Substance::iron(), 148.88, 2500.0, 1e-3),
        (Substance::iron(), 148.88, 1500.0, 1e-3),
    ] {
        let p = s.vapor_pressure(t).unwrap();
        let heat = r * t * t / p * slope(&s, t);
        let below = s.energy(t - 1e-6, p).unwrap();
        let above = s.energy(t + 1e-6, p).unwrap();
        println!("{} à {t} K : {:.4}", s.name(), (above - below) / heat);
        assert_near(above - below, heat, tolerance);
    }
}

#[test]
fn heating_ice_to_steam_stops_at_each_change_of_state() {
    let water = Substance::water();
    let start = water.energy(253.15, ATMOSPHERE).unwrap();
    let after = |heat: f64| water.equilibrium(start + heat, ATMOSPHERE).unwrap();
    // 1 kg de glace à −20 °C : 42 kJ la réchauffent, puis 333 la fondent.
    let melting = after(200e3);
    assert!((melting.temperature - 273.1525).abs() < 1e-3);
    assert!(melting.solid > 0.5 && melting.solid < 0.55 && melting.gas == 0.0);
    let warm = after(600e3);
    assert!(warm.liquid == 1.0 && warm.temperature > 320.0 && warm.temperature < 335.0);
    let boiling = after(2000e3);
    assert!((boiling.temperature - 373.124).abs() < 1e-2);
    assert!(boiling.gas > 0.5 && boiling.liquid > 0.4 && boiling.solid == 0.0);
    assert_eq!(after(3200e3).gas, 1.0);
}

#[test]
fn energy_and_equilibrium_are_inverse() {
    for s in all() {
        let [triple, start] = s.triple_point();
        for p in [0.01, 0.5, 1.5, 100.0, 3000.0].map(|k| k * start) {
            let mut last = f64::NEG_INFINITY;
            for k in 1..60 {
                let t = triple * (0.5 + 0.04 * f64::from(k));
                let energy = match s.energy(t, p) {
                    Ok(energy) => energy,
                    Err(ThermalError::OutOfRange) => break,
                    Err(error) => panic!("{error}"),
                };
                assert!(energy > last, "{} : énergie décroissante", s.name());
                last = energy;
                let found = s.equilibrium(energy, p).unwrap();
                assert!((found.temperature / t - 1.0).abs() < 1e-9);
                let share = match s.state(t, p).unwrap() {
                    State::Solid => found.solid,
                    State::Liquid => found.liquid,
                    State::Gas | State::Supercritical => found.gas,
                };
                assert_eq!(share, 1.0);
                assert_eq!(found.solid + found.liquid + found.gas, 1.0);
            }
        }
    }
}

#[test]
fn melting_inverts_its_energy_and_balances() {
    let pure = Substance::water().melting(ATMOSPHERE).unwrap();
    let rock = Melting::new([1253.0, 1433.0], [1140.0, 1140.0], 377e3).unwrap();
    for m in [pure, rock] {
        for t in [200.0, 260.0, 280.0, 1200.0, 1300.0, 1400.0, 1500.0] {
            let h = m.energy(t);
            assert!((m.temperature(h) - t).abs() < 1e-9);
            for pull in [0.0, 3.0, 1e5] {
                let total = h + pull * m.temperature(h);
                assert!((m.balance(pull, total) - h).abs() < 1e-6 * total.abs().max(1.0));
            }
        }
        // Et au milieu de la fusion.
        let h = 0.3 * m.energy(m.range()[1] + 1e-9);
        assert!((m.liquid_share(h) - 0.3).abs() < 1e-6);
        assert!((m.balance(50.0, h + 50.0 * m.temperature(h)) - h).abs() < 1e-3);
    }
}

#[test]
fn impossible_conditions_are_refused() {
    let water = Substance::water();
    for (t, p) in [
        (0.0, 1e5),
        (300.0, 0.0),
        (f64::NAN, 1e5),
        (300.0, f64::INFINITY),
    ] {
        let refused = water.state(t, p);
        assert!(matches!(refused, Err(ThermalError::InvalidInput(_))));
    }
    assert_eq!(water.state(300.0, 3e10), Err(ThermalError::OutOfRange));
    assert_eq!(
        Substance::iron().state(300.0, 1e8),
        Err(ThermalError::OutOfRange)
    );
    assert!(water.equilibrium(-1e7, 1e5).is_err());
    assert!(Melting::new([300.0, 200.0], [1.0, 1.0], 1.0).is_err());
    // Sous le point triple, rien à fondre.
    assert!(water.melting(100.0).is_err());
}
