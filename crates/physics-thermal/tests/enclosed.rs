//! Gaz enfermé : compression, chauffage et fuite, comparés aux solutions exactes.

use physics_thermal::{EnclosedGas, GasState, HeatedWall, IdealGas, Outside};

const AIR: Outside = Outside {
    pressure: 1e5,
    temperature: 300.0,
};

fn gas(pressure: f64) -> EnclosedGas {
    EnclosedGas::new(GasState::at_pressure(IdealGas::air(), pressure, 300.0, 0.1).unwrap())
}

#[test]
fn small_moves_add_up_to_an_adiabatic_compression() {
    let mut air = gas(1e5);
    for k in 1..=100 {
        let volume = 0.1 - 0.0005 * f64::from(k);
        air.advance(volume, 0.01, &[], 0.0, AIR).unwrap();
    }
    let expected = 1e5 * 2f64.powf(1.4);
    assert!((air.state().pressure() / expected - 1.0).abs() < 1e-12);
}

#[test]
fn walls_heat_the_gas_and_lose_what_it_gains() {
    let mut air = gas(1e5);
    let walls = [
        HeatedWall {
            exchange: 5.0,
            temperature: 600.0,
        },
        HeatedWall {
            exchange: 15.0,
            temperature: 300.0,
        },
    ];
    let start = air.state().energy();
    let mut given = 0.0;
    for _ in 0..600 {
        given += (air.advance(0.1, 0.1, &walls, 0.0, AIR).unwrap())
            .iter()
            .sum::<f64>();
    }
    let gained = air.state().energy() - start;
    assert!((gained - given).abs() < 1e-9 * gained, "{gained} {given}");
    // Moyenne des parois, pondérée par leurs échanges.
    assert!((air.state().temperature() - 375.0).abs() < 1e-3);
    // Au bout du compte, la chaleur va de la paroi chaude à la froide.
    let last = air.advance(0.1, 1.0, &walls, 0.0, AIR).unwrap();
    assert!((last[0] - 5.0 * 225.0).abs() < 0.1 && (last[1] + last[0]).abs() < 0.1);
}

#[test]
fn a_choked_leak_empties_the_tank_as_the_exact_law() {
    // Tant que le col est à la vitesse du son :
    // `p / p₀ = (1 + (γ−1)/2 · k t)^(−2γ/(γ−1))`, avec `k` le débit de départ sur la masse.
    let mut air = gas(10e5);
    let (g, r): (f64, f64) = (1.4, air.state().gas().constant());
    let area = 1e-4;
    let choked = (2.0 / (g + 1.0)).powf((g + 1.0) / (2.0 * (g - 1.0)));
    let rate = 0.61 * area * 10e5 * (g / (r * 300.0)).sqrt() * choked;
    let k = rate / air.state().mass();
    let time = 1.5;
    for _ in 0..150 {
        air.advance(0.1, time / 150.0, &[], area, AIR).unwrap();
    }
    let expected = 10e5 * (1.0 + 0.2 * k * time).powf(-7.0);
    let found = air.state().pressure();
    println!("vidange : {found:.0} pour {expected:.0} Pa");
    assert!(expected > 2e5 && (found / expected - 1.0).abs() < 0.01);
}

#[test]
fn a_leak_ends_at_the_pressure_outside() {
    for start in [3e5, 0.4e5] {
        let mut air = gas(start);
        for _ in 0..2000 {
            air.advance(0.1, 0.01, &[], 1e-3, AIR).unwrap();
        }
        let p = air.state().pressure();
        assert!((p - 1e5).abs() < 1.0, "{p}");
        // Vidé, le gaz qui reste s'est refroidi ; rempli, il s'est réchauffé.
        assert_eq!(air.state().temperature() < 300.0, start > 1e5);
    }
    assert!(gas(1e5).advance(0.0, 0.1, &[], 0.0, AIR).is_err());
    assert!(gas(1e5).advance(0.1, 0.1, &[], -1.0, AIR).is_err());
}
