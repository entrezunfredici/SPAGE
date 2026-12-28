//! Surface chauffée, comparée à la solution exacte d'un solide épais.

use physics_thermal::{Skin, Surroundings};

const ROOM: f64 = 293.15;

fn lit(absorbed: f64) -> Surroundings {
    Surroundings {
        gas: ROOM,
        exchange: 0.0,
        absorbed,
        room: ROOM,
        emissivity: 0.0,
    }
}

/// Flux constant sur un solide épais : `T = T₀ + 2 q √(t / (π k ρ c))` (Carslaw et Jaeger).
#[test]
fn a_thick_solid_warms_as_the_square_root_of_time() {
    let (k, density, capacity, flux) = (0.15, 500.0, 1500.0, 20e3);
    let mut skin = Skin::new(k, density, capacity, 0.1, ROOM).unwrap();
    let start = skin.heat();
    let dt = 1.0 / 60.0;
    let mut time = 0.0;
    for _ in 0..3600 {
        skin.advance(&lit(flux), dt).unwrap();
        time += dt;
        if [20.0, 40.0, 60.0]
            .iter()
            .any(|t| (t - time).abs() < 0.5 * dt)
        {
            let exact =
                2.0 * flux * (time / (std::f64::consts::PI * k * density * capacity)).sqrt();
            let got = skin.surface() - ROOM;
            println!("{time:.0} s : +{got:.1} K pour {exact:.1}");
            // La première couche, de 0,2 mm, rend sa moyenne et non la surface même.
            assert!((got / exact - 1.0).abs() < 0.05);
        }
    }
    assert!(((skin.heat() - start) / (flux * time) - 1.0).abs() < 1e-9);
}

/// Une surface qui se change en gaz ne chauffe plus, et l'énergie reçue se retrouve dans la
/// chaleur du solide et dans le gaz.
#[test]
fn a_pyrolysing_surface_keeps_its_temperature_and_the_energy() {
    let (limit, heat) = (623.15, 1.8e6);
    let mut skin = Skin::new(0.15, 500.0, 1500.0, 0.05, ROOM)
        .unwrap()
        .with_pyrolysis(limit, heat)
        .unwrap();
    let start = skin.heat();
    let (mut lost, mut time) = (0.0, 0.0);
    for _ in 0..12_000 {
        lost += skin.advance(&lit(40e3), 0.01).unwrap();
        time += 0.01;
    }
    assert_eq!(skin.surface(), limit);
    let stored = skin.heat() - start;
    println!("{lost:.3} kg/m² en {time:.0} s");
    assert!(((stored + lost * heat) / (40e3 * time) - 1.0).abs() < 1e-9);
    assert!(lost > 0.5 * 40e3 * time / heat);
}

/// Sans apport, une surface chaude revient à la température de la pièce.
#[test]
fn a_hot_surface_cools_to_its_surroundings() {
    let mut skin = Skin::new(50.0, 7800.0, 460.0, 0.002, 900.0).unwrap();
    let around = Surroundings {
        gas: ROOM,
        exchange: 10.0,
        absorbed: 0.0,
        room: ROOM,
        emissivity: 0.9,
    };
    let mut before = skin.surface();
    for _ in 0..20_000 {
        skin.advance(&around, 0.5).unwrap();
        assert!(skin.surface() <= before + 1e-9);
        before = skin.surface();
    }
    assert!((before - ROOM).abs() < 0.01);
    assert!(Skin::new(0.0, 1.0, 1.0, 1.0, 1.0).is_err());
}
