//! Eau enfermée : chauffage, détente et fuite, comparés aux tables de la vapeur.

use physics_thermal::{GasState, HeatedWall, IdealGas, Outside, SteamVessel, Substance};

const AIR: Outside = Outside {
    pressure: 101_325.0,
    temperature: 293.15,
};

fn hot(power: f64) -> HeatedWall {
    // Paroi si chaude que sa puissance ne dépend pas de l'eau.
    HeatedWall {
        exchange: power / 1e7,
        temperature: 1e7,
    }
}

#[test]
fn a_closed_boiler_follows_the_steam_table() {
    // 1 kg d'eau et 0,1 m³, sans air, de 25 à 150 °C : 4,76 bar, titre 0,2527, et 1 009 kJ.
    let vapor = Substance::water().vapor_pressure(298.15).unwrap();
    let mut boiler = SteamVessel::new(1.0, 0.1, vapor, 298.15).unwrap();
    let start = boiler.energy();
    let mut given = 0.0;
    while boiler.temperature() < 423.15 {
        let heats = boiler.advance(0.1, 0.01, &[hot(1e5)], 0.0, AIR).unwrap();
        given += heats[0];
    }
    let [air, steam, liquid] = boiler.masses();
    println!("{} Pa, {steam} kg, {given} J", boiler.pressure());
    assert!(air < 1e-9 && (steam + liquid - 1.0).abs() < 1e-12);
    assert!((boiler.energy() - start - given).abs() < 1e-6 * given);
    assert!((boiler.pressure() / 4.76e5 - 1.0).abs() < 0.01);
    assert!((steam / 0.2527 - 1.0).abs() < 0.05);
    assert!((given / 1.009e6 - 1.0).abs() < 0.02);
}

#[test]
fn a_vented_pot_boils_at_a_hundred_degrees() {
    let mut pot = SteamVessel::new(2.0, 0.01, AIR.pressure, 293.15).unwrap();
    let run = |pot: &mut SteamVessel, time: f64| {
        for _ in 0..(time * 120.0) as usize {
            pot.advance(0.01, 1.0 / 120.0, &[hot(20e3)], 5e-4, AIR)
                .unwrap();
        }
    };
    run(&mut pot, 60.0);
    let [air, _, before] = pot.masses();
    println!("{} K, {} Pa, air {air}", pot.temperature(), pot.pressure());
    assert!((pot.temperature() - 373.15).abs() < 1.0 && pot.boils(AIR.pressure));
    // La vapeur a chassé l'air, puis emporte toute la chaleur.
    assert!(air < 1e-5);
    run(&mut pot, 20.0);
    let gone = before - pot.masses()[2];
    let expected = 20e3 * 20.0 / 2.257e6;
    println!("{gone} kg pour {expected}");
    assert!((gone / expected - 1.0).abs() < 0.02);
}

#[test]
fn steam_pushes_far_more_than_heated_air() {
    // À 150 °C : de l'air seul gagne 45 %, avec de l'eau la pression passe à plus de 6 bar.
    let mut wet = SteamVessel::new(1.0, 0.05, AIR.pressure, 293.15).unwrap();
    while wet.temperature() < 423.15 {
        wet.advance(0.05, 0.01, &[hot(1e5)], 0.0, AIR).unwrap();
    }
    let expected = AIR.pressure * 423.15 / 293.15 + 4.76e5;
    println!("{} {expected}", wet.pressure());
    assert!((wet.pressure() / expected - 1.0).abs() < 0.02);
}

#[test]
fn expansion_cools_the_steam_and_gives_its_work() {
    let mut steam = SteamVessel::new(0.1, 0.05, 3e5, 400.0).unwrap();
    let start = (steam.energy(), steam.temperature(), steam.volume());
    let mut work = 0.0;
    for k in 1..=1000 {
        let before = steam.pressure();
        steam
            .advance(0.05 + 1e-4 * f64::from(k), 1e-3, &[], 0.0, AIR)
            .unwrap();
        work += 0.5e-4 * (before + steam.pressure());
    }
    assert!((start.0 - steam.energy() - work).abs() < 1e-6 * work);
    assert!(steam.temperature() < start.1 - 5.0);
    // Aller et retour lents : rien n'est créé.
    for k in (0..1000).rev() {
        steam
            .advance(0.05 + 1e-4 * f64::from(k), 1e-3, &[], 0.0, AIR)
            .unwrap();
    }
    assert!((steam.temperature() - start.1).abs() < 1e-3 && steam.volume() == start.2);
}

#[test]
fn it_may_dry_out_and_refuses_to_be_crushed() {
    let mut vessel = SteamVessel::new(0.01, 0.05, AIR.pressure, 293.15).unwrap();
    for _ in 0..1000 {
        vessel.advance(0.05, 0.01, &[hot(1e4)], 0.0, AIR).unwrap();
    }
    assert!(vessel.masses()[2] < 1e-12 && vessel.temperature() > 500.0);
    assert!(vessel.advance(1e-6, 0.01, &[], 0.0, AIR).is_err());
    assert!(SteamVessel::new(1.0, 1e-3, AIR.pressure, 293.15).is_err());
}

/// Eau seule à saturation (`t` en K) : travail d'une détente réversible jusqu'à 1 atm, en
/// J/kg, et part vaporisée.
fn burst(t: f64) -> (f64, f64) {
    let water = Substance::water();
    let mut vessel = SteamVessel::new(1.0, 1.0 / 998.0 * 1.001, 1.0, 300.0).unwrap();
    while vessel.temperature() < t {
        vessel
            .advance(vessel.volume(), 0.01, &[hot(1e5)], 0.0, AIR)
            .unwrap();
    }
    assert!((vessel.pressure() / water.vapor_pressure(t).unwrap() - 1.0).abs() < 0.01);
    let (work, end) = vessel.expansion(AIR.pressure).unwrap();
    assert!((end.pressure() / AIR.pressure - 1.0).abs() < 1e-3);
    (work, end.masses()[1])
}

#[test]
fn superheated_water_expands_as_the_steam_table_says() {
    // Travail u1 − u2 à entropie constante, d'après la table (10 et 5 bar, vers 1 atm).
    for (t, u, s) in [(453.02, 761.10e3, 2.1367), (424.99, 639.24e3, 1.8595)] {
        let steam = (s - 1.3060) / 6.0485;
        let expected = u - (418.743e3 + steam * 2087.57e3);
        let (work, found) = burst(t);
        println!("{work} J/kg pour {expected}, titre {found} pour {steam}");
        assert!((work / expected - 1.0).abs() < 0.08);
        assert!((found / steam - 1.0).abs() < 0.05);
    }
}

#[test]
fn only_superheated_water_adds_to_the_blast() {
    let mut vessel = SteamVessel::new(4.0, 0.048, AIR.pressure, 293.15).unwrap();
    assert!(vessel.flash(AIR.pressure).unwrap().0 < 1.0);
    let before = vessel.masses()[2];
    assert!((vessel.tap(1.0).unwrap() - 1.0).abs() < 1e-12);
    assert!((vessel.masses()[2] - before + 1.0).abs() < 1e-3);
    assert!((vessel.temperature() - 293.15).abs() < 0.01);
    while vessel.temperature() < 450.0 {
        vessel.advance(0.048, 0.01, &[hot(1e5)], 0.0, AIR).unwrap();
    }
    let (energy, left) = vessel.flash(AIR.pressure).unwrap();
    println!("{energy} J, {left} kg");
    assert!(energy > 5e4 && left < 0.9 * vessel.masses()[2]);
}

#[test]
fn an_opening_levels_two_vessels_without_losing_anything() {
    // Une chaudière à 130 °C et un cylindre d'air froid.
    let mut boiler = SteamVessel::new(5.0, 0.05, 3e5, 403.15).unwrap();
    let mut cylinder = SteamVessel::new(1e-3, 0.02, 101_325.0, 293.15).unwrap();
    let total = |a: &SteamVessel, b: &SteamVessel| {
        let (x, y) = (a.masses(), b.masses());
        [
            x[0] + y[0],
            x[1] + x[2] + y[1] + y[2],
            a.energy() + b.energy(),
        ]
    };
    let before = total(&boiler, &cylinder);
    let mut last = boiler.pressure() - cylinder.pressure();
    for _ in 0..400 {
        boiler.exchange(&mut cylinder, 1e-3, 1.0 / 120.0).unwrap();
        let gap = boiler.pressure() - cylinder.pressure();
        assert!(
            gap >= -1e-3 * boiler.pressure() && gap <= last + 1.0,
            "{gap} {last}"
        );
        last = gap;
    }
    let after = total(&boiler, &cylinder);
    for (a, b) in before.iter().zip(after) {
        assert!((a - b).abs() < 1e-10 * a, "{a} {b}");
    }
    assert!(last < 1e-3 * boiler.pressure(), "{last}");
    // La vapeur s'est condensée dans le cylindre froid en le chauffant.
    assert!(cylinder.temperature() > 370.0, "{}", cylinder.temperature());
}

#[test]
fn the_flow_between_vessels_is_that_of_an_orifice() {
    // Air à 3 bar vers un grand volume à 1 bar : col sonique, débit de Saint-Venant avec le
    // coefficient 0,61 d'un bord vif.
    let dry = |volume: f64, pressure: f64| {
        let state = GasState::at_pressure(IdealGas::air(), pressure, 300.0, volume).unwrap();
        SteamVessel::around(state).unwrap()
    };
    let (mut one, mut two) = (dry(1.0, 3e5), dry(1000.0, 1e5));
    let before = one.masses()[0];
    one.exchange(&mut two, 1e-4, 0.01).unwrap();
    let moved = before - one.masses()[0];
    let (r, g) = (IdealGas::air().constant(), 1.4_f64);
    let choked = (g / (r * 300.0)).sqrt() * (2.0 / (g + 1.0)).powf(3.0);
    let theory = 0.61 * 1e-4 * 3e5 * choked * 0.01;
    assert!((moved / theory - 1.0).abs() < 1e-2, "{moved} {theory}");
}

#[test]
fn a_split_vessel_joins_back_into_the_same() {
    let whole = SteamVessel::new(3.0, 0.05, 2e5, 380.0).unwrap();
    let [one, two] = whole.split(0.02, 1e-3).unwrap();
    assert!((two.volume() - 0.02).abs() < 1e-12);
    assert!((one.pressure() / whole.pressure() - 1.0).abs() < 1e-3);
    let back = one.join(&two).unwrap();
    assert!((back.energy() / whole.energy() - 1.0).abs() < 1e-9);
    assert!((back.temperature() - whole.temperature()).abs() < 1e-6);
    assert!((back.pressure() / whole.pressure() - 1.0).abs() < 1e-6);
    assert!(whole.split(0.06, 0.0).is_err());
}
