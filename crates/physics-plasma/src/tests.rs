use super::*;

fn close(a: f64, b: f64, tolerance: f64) {
    assert!((a / b - 1.0).abs() <= tolerance, "{a} {b}");
}

/// Table 6 du rapport UWFDM-1268 (cm³/s), calculée avec les coefficients complets.
#[test]
fn reactivities_match_the_published_table() {
    use Reaction::*;
    let temperatures = [1.0, 2.0, 5.0, 10.0, 20.0, 50.0, 100.0];
    let table = [
        (
            DeuteriumTritium,
            [
                6.86e-21, 2.98e-19, 1.37e-17, 1.14e-16, 4.33e-16, 8.65e-16, 8.45e-16,
            ],
        ),
        (
            DeuteriumNeutron,
            [
                9.93e-23, 3.11e-21, 9.13e-20, 6.02e-19, 2.60e-18, 1.13e-17, 2.68e-17,
            ],
        ),
        (
            DeuteriumProton,
            [
                1.02e-22, 3.15e-21, 9.02e-20, 5.78e-19, 2.40e-18, 9.84e-18, 2.24e-17,
            ],
        ),
        (
            DeuteriumHelium,
            [
                3.05e-26, 1.40e-23, 6.36e-21, 2.12e-19, 3.48e-18, 5.55e-17, 1.72e-16,
            ],
        ),
    ];
    for (reaction, values) in table {
        for (t, value) in temperatures.iter().zip(values) {
            // Coefficients à trois chiffres : quelques pour cent.
            close(reaction.reactivity(*t), value * 1e-6, 0.03);
        }
    }
    assert_eq!(DeuteriumTritium.reactivity(0.0), 0.0);
}

#[test]
fn the_reaction_energies_come_from_the_masses() {
    close(Reaction::DeuteriumTritium.energy(), 17.589, 1e-3);
    close(Reaction::DeuteriumNeutron.energy(), 3.269, 1e-3);
    close(Reaction::DeuteriumProton.energy(), 4.033, 1e-3);
    close(Reaction::DeuteriumHelium.energy(), 18.353, 1e-3);
    // L'alpha de D-T emporte 3,5 MeV.
    let dt = Reaction::DeuteriumTritium;
    close(dt.energy() * (1.0 - dt.neutron_share()), 3.54, 2e-3);
}

/// Les formules numériques du formulaire NRL (cgs), recalculées à partir des constantes.
#[test]
fn lengths_and_frequencies_match_the_formulary() {
    for (density, temperature) in [(1e18, 2.0), (1e20, 1e4), (1e6, 1.0)] {
        let cm3 = density * 1e-6;
        close(plasma_frequency(density), 8.98e3 * f64::sqrt(cm3), 2e-3);
        close(
            debye_length(density, temperature),
            7.43 * f64::sqrt(temperature / cm3),
            2e-3,
        );
    }
    close(gyrofrequency(CHARGE, ELECTRON_MASS, 1.0), 1.76e11, 1e-2);
    assert!(particles_in_debye_sphere(1e20, 1e4) > 1e6);
}

#[test]
fn hydrogen_is_half_ionized_around_twelve_thousand_kelvins() {
    let share = |kelvin: f64| ionization(Element::HYDROGEN, 1e22, kelvin / KELVIN_PER_EV).shares[1];
    assert!(share(5000.0) < 1e-3);
    assert!(
        (0.3..0.95).contains(&share(12_000.0)),
        "{}",
        share(12_000.0)
    );
    assert!(share(30_000.0) > 0.99);
    // L'équation elle-même, au point trouvé.
    let found = ionization(Element::ARGON, 1e23, 1.5);
    let ratio = found.electrons * found.shares[1] / found.shares[0];
    close(
        ratio,
        6.037e27 * 1.5_f64.powf(1.5) * (-15.760_f64 / 1.5).exp(),
        1e-6,
    );
    let charge = found.shares[1] + 2.0 * found.shares[2];
    close(found.electrons, 1e23 * charge, 1e-6);
}

/// Minimum de Paschen de l'air : environ 327 V, valeur usuelle.
#[test]
fn air_breaks_down_as_paschen_says() {
    let minimum = (1..4000)
        .filter_map(|i| paschen_air(101_325.0, f64::from(i) * 1e-8))
        .fold(f64::INFINITY, f64::min);
    assert!((270.0..360.0).contains(&minimum), "{minimum}");
    // Un millimètre à la pression ambiante : quelques kilovolts.
    let gap = paschen_air(101_325.0, 1e-3).unwrap();
    assert!((3e3..6e3).contains(&gap), "{gap}");
}

/// Valeurs de conception d'ITER : environ 500 MW pour 50 MW injectés, `τ_E` ≈ 3,7 s.
#[test]
fn an_iter_like_machine_gains_about_ten() {
    let machine = Tokamak::ITER;
    close(machine.confinement(87e6), 3.7, 0.1);
    let mut state = machine.advance(1.0, 1.0);
    for _ in 0..100 {
        state = machine.advance(state.temperature, 1.0);
    }
    println!("{state:?}");
    assert_eq!(state.disruption, None);
    let gain = state.fusion / machine.heating;
    assert!((5.0..20.0).contains(&gain), "{gain}");
    assert!((5.0..25.0).contains(&state.temperature));
}

#[test]
fn the_limits_make_the_plasma_disrupt() {
    let dense = Tokamak {
        density: 2e20,
        ..Tokamak::ITER
    };
    assert_eq!(
        dense.advance(5.0, 1.0).disruption,
        Some(Disruption::Density)
    );
    let weak = Tokamak {
        field: 2.0,
        heating: 200e6,
        ..Tokamak::ITER
    };
    let mut state = weak.advance(5.0, 1.0);
    for _ in 0..30 {
        if state.disruption.is_none() {
            state = weak.advance(state.temperature, 1.0);
        }
    }
    assert_eq!(state.disruption, Some(Disruption::Pressure));
}

/// Un plasma froid écarté oscille à la fréquence plasma, 1 en unités réduites.
#[test]
fn a_shaken_cold_plasma_rings_at_the_plasma_frequency() {
    let mut beams = Beams::new(20_000, 64, 1.0, 0.0, 0.002);
    let dt = 0.02;
    // L'énergie du champ s'annule deux fois par période : ses creux donnent ω.
    let mut energy = vec![beams.field_energy()];
    for _ in 0..1000 {
        beams.step(dt);
        energy.push(beams.field_energy());
    }
    let dips: Vec<f64> = (1..energy.len() - 1)
        .filter(|&i| energy[i] < energy[i - 1] && energy[i] <= energy[i + 1])
        .map(|i| i as f64 * dt)
        .collect();
    let half = (dips[dips.len() - 1] - dips[0]) / (dips.len() - 1) as f64;
    let omega = std::f64::consts::PI / half;
    assert!((omega - 1.0).abs() < 0.01, "{omega}");
}

/// Instabilité de deux faisceaux froids : au plus vite, `γ = ω_p / √8` quand
/// `k v = √(3/8) ω_p`, puis les tourbillons la saturent ; l'énergie se conserve.
#[test]
fn two_beams_grow_at_the_analytic_rate() {
    let speed = 1.0;
    let length = std::f64::consts::TAU * speed / 0.375_f64.sqrt();
    let mut beams = Beams::new(20_000, 64, length, speed, 1e-4);
    let total = beams.kinetic_energy() + beams.field_energy();
    let dt = 0.05;
    let mut energy = Vec::new();
    for _ in 0..1200 {
        beams.step(dt);
        energy.push(beams.field_energy());
    }
    // Phase linéaire : l'énergie du champ, en `e^{2γt}`.
    let at = |time: f64| energy[(time / dt) as usize];
    let rate = (at(18.0) / at(10.0)).ln() / 16.0;
    assert!((rate / 0.125_f64.sqrt() - 1.0).abs() < 0.08, "{rate}");
    assert!(energy.iter().copied().fold(0.0, f64::max) > 0.05);
    let after = beams.kinetic_energy() + beams.field_energy();
    assert!((after / total - 1.0).abs() < 0.02, "{total} {after}");
}
