use super::*;

const YEAR: f64 = 3.155_76e7;

fn close(a: f64, b: f64, tolerance: f64) {
    assert!((a / b - 1.0).abs() <= tolerance, "{a} {b}");
}

#[test]
fn half_is_left_after_one_half_life() {
    let mut sample = Sample::pure("CO-60", 1e-3).unwrap();
    let start = sample.atoms("CO-60");
    let half = Nuclide::named("CO-60").unwrap().half_life;
    sample.age(half);
    close(sample.atoms("CO-60"), 0.5 * start, 1e-12);
    close(sample.atoms("NI-60"), 0.5 * start, 1e-12);
    sample.age(half);
    close(sample.atoms("CO-60"), 0.25 * start, 1e-12);
}

/// Solution de Bateman à deux étages, écrite à part : Sr-90 puis Y-90.
#[test]
fn a_daughter_grows_as_bateman_says() {
    let parent = Nuclide::named("SR-90").unwrap().decay_constant();
    let daughter = Nuclide::named("Y-90").unwrap().decay_constant();
    for time in [3600.0, 2.7 * 86400.0, 40.0 * 86400.0, 30.0 * YEAR] {
        let mut sample = Sample::pure("SR-90", 1e-3).unwrap();
        let start = sample.atoms("SR-90");
        sample.age(time);
        let expected = start * parent / (daughter - parent)
            * ((-parent * time).exp() - (-daughter * time).exp());
        close(sample.atoms("Y-90"), expected, 1e-10);
    }
}

#[test]
fn old_uranium_is_in_secular_equilibrium_and_loses_no_nucleus() {
    let mut sample = Sample::element("U", 1.0).unwrap();
    let count = |s: &Sample| Nuclide::all().iter().map(|n| s.atoms(n.name)).sum::<f64>();
    let start = count(&sample);
    sample.age(1e7 * YEAR);
    close(count(&sample), start, 1e-10);
    let uranium = sample.activity_of("U-238");
    // Loin dans la chaîne, malgré des demi-vies de 164 µs à 4,5 milliards d'ans.
    for name in ["TH-234", "RA-226", "PO-214", "PO-210"] {
        close(sample.activity_of(name), uranium, 0.02);
    }
}

#[test]
fn aging_in_one_or_many_steps_gives_the_same() {
    let mut once = Sample::element("Th", 1.0).unwrap();
    let mut often = once.clone();
    once.age(20.0 * YEAR);
    (0..200).for_each(|_| often.age(0.1 * YEAR));
    for name in ["TH-232", "RA-228", "TH-228", "PO-212", "TL-208", "PB-208"] {
        close(often.atoms(name), once.atoms(name), 1e-9);
    }
}

/// La chaleur d'un émetteur alpha, tirée des raies, contre l'écart des masses
/// atomiques (`Q = Δm c²`), qui n'en dépend pas.
#[test]
fn alpha_heat_matches_the_mass_defect() {
    let helium = 4.002_603_254;
    let kev_per_dalton = 931_494.103_72;
    for (parent, daughter) in [
        ("PO-210", "PB-206"),
        ("AM-241", "NP-237"),
        ("PU-239", "U-235"),
    ] {
        let p = Nuclide::named(parent).unwrap();
        let d = Nuclide::named(daughter).unwrap();
        let q = (p.atomic_mass - d.atomic_mass - helium) * kev_per_dalton;
        close(p.alpha + p.electron + p.photon, q, 0.01);
    }
}

/// Puissances massiques usuelles (W/g), rappelées de mémoire : un garde-fou
/// sur les unités, pas une référence relue.
#[test]
fn specific_powers_have_the_usual_size() {
    for (name, watts) in [("PO-210", 141.0), ("PU-239", 1.93e-3), ("AM-241", 0.114)] {
        close(Sample::pure(name, 1e-3).unwrap().heat(), watts, 0.03);
    }
}

/// `Γ` du cobalt 60 et du césium 137 (µGy m²/(MBq h)) : valeurs usuelles
/// rappelées de mémoire, 0,307 et 0,077, non relues dans une source.
#[test]
fn the_kerma_rate_constants_have_the_usual_values() {
    for (name, constant) in [("CO-60", 0.307), ("CS-137", 0.0772)] {
        let parent = Nuclide::named(name).unwrap();
        let photons: Vec<(f64, f64)> = (parent.lines.iter())
            .filter(|(energy, _)| *energy > 20.0)
            .map(|&(energy, share)| (energy, share * 1e6))
            .collect();
        close(
            air_kerma_rate(&photons, 1.0, &[]) * 3600.0 * 1e6,
            constant,
            0.02,
        );
    }
}

#[test]
fn coefficients_are_read_at_their_points_and_shields_multiply() {
    // NIST : plomb à 1 MeV, μ/ρ = 0,07102 cm²/g ; eau, 0,07072.
    close(Matter::Element(82).attenuation(1000.0).0, 7.102e-3, 1e-6);
    close(Matter::Water.attenuation(1000.0).0, 7.072e-3, 1e-6);
    let lead = |thickness| Layer {
        matter: Matter::Element(82),
        density: 11_340.0,
        thickness,
    };
    let line = [(1000.0, 1e9)];
    let bare = direct_kerma_rate(&line, 1.0, &[]);
    let one = direct_kerma_rate(&line, 1.0, &[lead(0.01)]);
    close(one / bare, (-7.102e-3 * 11_340.0 * 0.01_f64).exp(), 1e-9);
    let two = direct_kerma_rate(&line, 1.0, &[lead(0.004), lead(0.006)]);
    close(two, one, 1e-12);
    close(direct_kerma_rate(&line, 2.0, &[]), 0.25 * bare, 1e-12);
}

#[test]
fn paper_like_ranges_of_alpha_and_beta_in_air() {
    // Quelques centimètres pour un alpha, quelques mètres pour un bêta de 2 MeV.
    let alpha = alpha_range_in_air(5300.0);
    assert!((0.03..0.05).contains(&alpha), "{alpha}");
    let beta = beta_range_in_air(2280.0);
    assert!((8.0..12.0).contains(&beta), "{beta}");
    assert_eq!(beta_range_in_air(0.0), 0.0);
}

#[test]
fn wrong_inputs_are_refused_or_ignored() {
    assert!(Sample::pure("XX-1", 1.0).is_none());
    assert!(Sample::pure("CO-60", -1.0).is_none());
    assert!(Sample::element("Fe", 1.0).is_none());
    let mut sample = Sample::pure("CO-60", 1.0).unwrap();
    let before = sample.clone();
    sample.age(f64::NAN);
    sample.age(-1.0);
    assert_eq!(sample, before);
}

#[test]
fn scattered_photons_add_to_the_direct_ones() {
    let water = |thickness| Layer {
        matter: Matter::Water,
        density: 1000.0,
        thickness,
    };
    let line = [(1000.0, 1e9)];
    assert_eq!(scatter_factor(Matter::Water, 1000.0, 0.0), 1.0);
    // Un libre parcours d'eau à 1 MeV : 14,1 cm.
    let ratio = air_kerma_rate(&line, 1.0, &[water(0.1414)])
        / direct_kerma_rate(&line, 1.0, &[water(0.1414)]);
    assert!(
        (ratio - scatter_factor(Matter::Water, 1000.0, 1.0)).abs() < 2e-3,
        "{ratio}"
    );
    // Plus d'eau, moins de dose, mais moins vite que sans diffusé.
    let mut last = f64::INFINITY;
    for thickness in [0.0, 0.1, 0.3, 0.6, 1.2] {
        let dose = air_kerma_rate(&line, 1.0, &[water(thickness)]);
        assert!(dose < last);
        last = dose;
    }
}
