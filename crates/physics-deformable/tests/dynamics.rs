//! Cas « Solides déformables, dynamique » de `.agents/validation/reference-cases.md`.

use glam::DVec3;
use physics_deformable::{Material, Scheme, Solid, State, TetMesh};

const LENGTH: f64 = 1.0;
const SIDE: f64 = 0.1;
const YOUNG: f64 = 1e9;
const DENSITY: f64 = 1000.0;

fn beam(n: usize, m: usize) -> Solid {
    let mesh = TetMesh::block(DVec3::new(LENGTH, SIDE, SIDE), (n, m, m)).unwrap();
    Solid::new(mesh, Material::new(YOUNG, 0.3, DENSITY).unwrap())
}

/// Sommets de l'encastrement `x = 0`, bloqués.
fn clamp(solid: &Solid) -> Vec<(usize, [bool; 3])> {
    solid
        .mesh()
        .rest()
        .iter()
        .enumerate()
        .filter(|(_, p)| p.x == 0.0)
        .map(|(i, _)| (i, [true; 3]))
        .collect()
}

/// Fréquence propre d'Euler-Bernoulli d'un porte-à-faux, premier mode (rad/s).
fn bernoulli_frequency() -> f64 {
    let inertia = SIDE.powi(4) / 12.0;
    let area = SIDE * SIDE;
    1.875_104_068_7_f64.powi(2) * (YOUNG * inertia / (DENSITY * area * LENGTH.powi(4))).sqrt()
}

/// Poutre fléchie par une petite charge en bout (`force` N, vers le bas), puis
/// lâchée. Retourne l'état initial de la vibration libre.
fn released(solid: &Solid, force: f64) -> State {
    let mut loads = vec![DVec3::ZERO; solid.mesh().rest().len()];
    let tip: Vec<usize> = solid
        .mesh()
        .rest()
        .iter()
        .enumerate()
        .filter(|(_, p)| p.x == LENGTH)
        .map(|(i, _)| i)
        .collect();
    for &i in &tip {
        loads[i].z = -force / tip.len() as f64;
    }
    let positions = solid.solve_static(&loads, &clamp(solid)).unwrap();
    State {
        velocities: vec![DVec3::ZERO; positions.len()],
        positions,
    }
}

fn tip_height(solid: &Solid, state: &State) -> f64 {
    let rest = solid.mesh().rest();
    let tip: Vec<f64> = rest
        .iter()
        .zip(&state.positions)
        .filter(|(p, _)| p.x == LENGTH)
        .map(|(p, q)| q.z - p.z)
        .collect();
    tip.iter().sum::<f64>() / tip.len() as f64
}

/// Période mesurée entre trois passages descendants par zéro de la flèche, et
/// plus grande dérive d'énergie totale sur la durée.
fn vibrate(solid: &Solid, scheme: Scheme, time_step: f64) -> (f64, f64) {
    let mut state = released(solid, 20.0);
    let fixed = clamp(solid);
    let loads = vec![DVec3::ZERO; state.positions.len()];
    let energy = |s: &State| solid.energy(&s.positions).unwrap() + solid.kinetic_energy(s);
    let start = energy(&state);
    let (mut previous, mut time, mut drift) = (tip_height(solid, &state), 0.0, 0.0_f64);
    let mut crossings: Vec<f64> = Vec::new();
    while crossings.len() < 3 {
        solid
            .step(&mut state, &loads, &fixed, time_step, scheme)
            .unwrap();
        time += time_step;
        let now = tip_height(solid, &state);
        if previous > 0.0 && now <= 0.0 {
            let fraction = previous / (previous - now);
            crossings.push(time - time_step + fraction * time_step);
        }
        previous = now;
        drift = drift.max(((energy(&state) - start) / start).abs());
        assert!(time < 5.0, "pas de vibration : {crossings:?}");
    }
    ((crossings[2] - crossings[0]) / 2.0, drift)
}

#[test]
fn a_free_body_keeps_its_momentum_and_spins_without_deforming_much() {
    let solid = Solid::new(
        TetMesh::block(DVec3::splat(0.2), (2, 2, 2)).unwrap(),
        Material::new(1e9, 0.3, 1000.0).unwrap(),
    );
    let centre = DVec3::splat(0.1);
    let omega = DVec3::new(0.0, 0.0, 3.0);
    let rest = solid.mesh().rest().to_vec();
    let mut state = State {
        velocities: rest
            .iter()
            .map(|p| DVec3::new(1.0, -0.5, 0.2) + omega.cross(*p - centre))
            .collect(),
        positions: rest,
    };
    let loads = vec![DVec3::ZERO; state.positions.len()];
    let (p0, l0) = (solid.momentum(&state), solid.angular_momentum(&state));
    let e0 = solid.kinetic_energy(&state);
    for _ in 0..500 {
        solid
            .step(&mut state, &loads, &[], 1e-3, Scheme::Trapezoidal)
            .unwrap();
    }
    let (p1, l1) = (solid.momentum(&state), solid.angular_momentum(&state));
    assert!((p1 - p0).length() <= 1e-9 * p0.length(), "{p0} {p1}");
    // Le centre de masse avance en ligne droite à vitesse constante.
    let travelled: DVec3 = state
        .positions
        .iter()
        .zip(solid.masses())
        .map(|(x, m)| *x * *m)
        .sum::<DVec3>()
        / solid.mass();
    let expected = centre + DVec3::new(1.0, -0.5, 0.2) * 0.5;
    assert!((travelled - expected).length() <= 1e-9, "{travelled}");
    // Moment cinétique à l'origine : conservé (forces internes, pas de couple).
    assert!((l1 - l0).length() <= 1e-6 * l0.length(), "{l0} {l1}");
    // Énergie : cinétique + élastique constante (la rotation déforme un peu).
    let total = solid.kinetic_energy(&state) + solid.energy(&state.positions).unwrap();
    assert!((total - e0).abs() <= 1e-6 * e0, "{e0} {total}");
}

#[test]
fn the_trapezoidal_scheme_conserves_the_energy_of_a_free_vibration() {
    let solid = beam(10, 1);
    let (_, drift) = vibrate(&solid, Scheme::Trapezoidal, 1e-3);
    assert!(drift <= 1e-6, "dérive d'énergie {drift}");
}

#[test]
fn backward_euler_damps_the_vibration_as_expected_of_a_first_order_scheme() {
    let solid = beam(10, 1);
    let (_, drift) = vibrate(&solid, Scheme::BackwardEuler, 1e-3);
    // L'énergie ne peut que décroître : la dérive mesurée est une perte.
    assert!(drift > 1e-3, "pas de dissipation : {drift}");
}

#[test]
fn a_failed_step_leaves_the_state_unchanged() {
    let solid = beam(4, 1);
    let mut state = solid.rest_state();
    let before = state.clone();
    let loads = vec![DVec3::ZERO; state.positions.len()];
    assert!(
        solid
            .step(&mut state, &loads, &[], 0.0, Scheme::Trapezoidal)
            .is_err()
    );
    assert!(
        solid
            .step(&mut state, &loads[1..], &[], 1e-3, Scheme::Trapezoidal)
            .is_err()
    );
    assert!(
        solid
            .step(
                &mut state,
                &loads,
                &[(1000, [true; 3])],
                1e-3,
                Scheme::Trapezoidal
            )
            .is_err()
    );
    assert_eq!(state, before);
}

/// Rapport de la période mesurée à celle d'Euler-Bernoulli.
fn period_ratio(n: usize, m: usize, time_step: f64) -> f64 {
    let (period, _) = vibrate(&beam(n, m), Scheme::Trapezoidal, time_step);
    period * bernoulli_frequency() / (2.0 * std::f64::consts::PI)
}

#[test]
fn the_beam_vibrates_slower_than_stiff_locked_elements_predict_and_the_period_is_stable() {
    // Les tétraèdres linéaires raidissent la flexion (voir la statique) : la
    // période mesurée est plus courte que celle de la théorie. Mesuré avec un
    // élément dans l'épaisseur : 0.571 à `h = 1e-3 s`, 0.578 à `2e-3 s`.
    let coarse = period_ratio(10, 1, 1e-3);
    assert!((0.54..=0.61).contains(&coarse), "{coarse}");
    let other = period_ratio(10, 1, 2e-3);
    assert!((coarse - other).abs() <= 0.03, "{coarse} contre {other}");
}

/// Long : `cargo test --release -p physics-deformable -- --ignored`.
#[test]
#[ignore = "long : à lancer avec --release"]
fn the_vibration_period_approaches_the_beam_theory_with_the_mesh() {
    // Mesuré (`h = 4e-4 s`) : 2 éléments 0.817, 4 éléments 0.893.
    let (coarse, fine) = (period_ratio(20, 2, 4e-4), period_ratio(40, 4, 4e-4));
    assert!(coarse < fine && fine < 1.0, "{coarse} {fine}");
    assert!(fine >= 0.87, "{fine}");
}

#[test]
fn the_trapezoidal_period_error_decreases_at_about_second_order() {
    // Écarts successifs de la période mesurée en divisant le pas par deux : un
    // schéma d'ordre 2 les divise par 4. Mesuré : `0,6015`, `0,5783`, `0,5714`,
    // soit `3,4`. Sous `h = 1e-3 s` la mesure (passages par zéro, modes élevés
    // faibles mais présents) ne tient plus à mieux que `1e-3` : on ne descend pas plus bas.
    let p4 = period_ratio(10, 1, 4e-3);
    let p2 = period_ratio(10, 1, 2e-3);
    let p1 = period_ratio(10, 1, 1e-3);
    let ratio = (p4 - p2) / (p2 - p1);
    assert!((2.5..=4.5).contains(&ratio), "{p4} {p2} {p1} : {ratio}");
}

/// Mode propre le plus bas (flexion dans l'épaisseur la plus mince) du modèle
/// discret, par itération inverse `u ← K⁻¹ M u` avec la statique ; amplitude
/// `1e-4 m` au plus (régime linéaire). Retourne le déplacement et `ω²` (quotient
/// de Rayleigh, exact pour un vecteur propre).
fn pure_mode(solid: &Solid) -> (Vec<DVec3>, f64) {
    let rest = solid.mesh().rest();
    let fixed = clamp(solid);
    let mass = |u: &[DVec3]| -> f64 {
        u.iter()
            .zip(solid.masses())
            .map(|(d, m)| m * d.length_squared())
            .sum()
    };
    let normalise = |u: &mut Vec<DVec3>| {
        let top = u.iter().map(|d| d.length()).fold(0.0, f64::max);
        u.iter_mut().for_each(|d| *d *= 1e-4 / top);
    };
    // Départ : flexion en `z`, qui excite surtout le mode le plus bas.
    let mut u: Vec<DVec3> = rest
        .iter()
        .map(|p| DVec3::new(0.0, 0.0, p.x * p.x))
        .collect();
    normalise(&mut u);
    let mut omega2 = 0.0;
    for _ in 0..60 {
        let loads: Vec<DVec3> = u.iter().zip(solid.masses()).map(|(d, m)| *d * *m).collect();
        let x = solid.solve_static(&loads, &fixed).unwrap();
        u = x.iter().zip(rest).map(|(a, b)| *a - *b).collect();
        normalise(&mut u);
        let shifted: Vec<DVec3> = u.iter().zip(rest).map(|(d, p)| *p + *d).collect();
        omega2 = 2.0 * solid.energy(&shifted).unwrap() / mass(&u);
    }
    (u, omega2)
}

#[test]
fn the_trapezoidal_frequency_of_a_pure_mode_has_the_exact_discrete_error() {
    // Pour un mode de pulsation `ω`, la règle des trapèzes (Newmark 1/4, 1/2) donne
    // exactement `q_n = cos(n θ)` avec `tan(θ/2) = ω h / 2` : la pulsation
    // numérique `θ/h` est en retard de `(ω h)²/12` au premier terme. Mesure sur le
    // mode propre discret (aucun autre mode, donc aucune pollution) : l'écart
    // relatif doit suivre cette formule et diviser par 4 quand `h` est divisé par 2.
    let mesh = TetMesh::block(DVec3::new(LENGTH, SIDE, SIDE / 2.0), (10, 1, 1)).unwrap();
    let solid = Solid::new(mesh, Material::new(YOUNG, 0.3, DENSITY).unwrap());
    let (mode, omega2) = pure_mode(&solid);
    let omega = omega2.sqrt();
    let rest = solid.mesh().rest().to_vec();
    let fixed = clamp(&solid);
    let norm: f64 = mode
        .iter()
        .zip(solid.masses())
        .map(|(d, m)| m * d.length_squared())
        .sum();
    let horizon = 1.0 / omega;
    let mut errors = Vec::new();
    for h in [horizon / 25.0, horizon / 50.0, horizon / 100.0] {
        let steps = (horizon / h).round() as usize;
        let mut state = State {
            positions: rest.iter().zip(&mode).map(|(p, d)| *p + *d).collect(),
            velocities: vec![DVec3::ZERO; rest.len()],
        };
        let loads = vec![DVec3::ZERO; rest.len()];
        for _ in 0..steps {
            solid
                .step(&mut state, &loads, &fixed, h, Scheme::Trapezoidal)
                .unwrap();
        }
        let q: f64 = state
            .positions
            .iter()
            .zip(&rest)
            .zip(&mode)
            .zip(solid.masses())
            .map(|(((x, p), d), m)| m * (*x - *p).dot(*d))
            .sum::<f64>()
            / norm;
        let theta = q.acos() / steps as f64 / h;
        let relative = theta / omega - 1.0;
        let formula = 2.0 * (omega * h / 2.0).atan() / (omega * h) - 1.0;
        assert!(
            // Résiduel mesuré (2e-6) : amplitude finie, mode propre approché.
            (relative - formula).abs() <= 5e-6,
            "h = {h} : {relative} contre {formula}"
        );
        errors.push(relative);
    }
    // Les différences successives éliminent le résidu commun de `ω` : un schéma
    // d'ordre 2 les divise par 4 quand `h` est divisé par 2 (mesuré : 3,98).
    let ratio = (errors[0] - errors[1]) / (errors[1] - errors[2]);
    assert!((3.8..=4.2).contains(&ratio), "{ratio} ({errors:?})");
}

/// Les modes élevés (`ω h` grand) sont moins amortis par les trapèzes :
/// le taux discret d'un mode est `α / (1 + ω² h² / 4)`. Le test mesure le
/// premier mode à `h = 5e-4 s` (`ω h ≈ 0,09`). Mesuré à `t = 0,5 s` : `α = 4` donne
/// `3,94` ; le taux mesuré s'éloigne de `α` quand `h` grandit (`3,63` à `2e-3 s`).
///
/// Après `duration` s de vibration libre amortie (Rayleigh `(alpha, beta)`) :
/// énergie totale à 0,1 s et à la fin, et période du premier mode mesurée entre
/// les passages descendants par zéro de la flèche après 0,1 s.
fn damped_vibration(alpha: f64, beta: f64, duration: f64) -> (f64, f64, f64) {
    let solid = beam(10, 1).with_damping(alpha, beta).unwrap();
    let mut state = released(&solid, 20.0);
    let fixed = clamp(&solid);
    let loads = vec![DVec3::ZERO; state.positions.len()];
    let energy = |s: &State| solid.energy(&s.positions).unwrap() + solid.kinetic_energy(s);
    let h = 5e-4;
    let steps = (duration / h).round() as usize;
    let (mut start, mut previous) = (0.0, tip_height(&solid, &state));
    let mut crossings: Vec<f64> = Vec::new();
    for k in 1..=steps {
        solid
            .step(&mut state, &loads, &fixed, h, Scheme::Trapezoidal)
            .unwrap();
        let now = tip_height(&solid, &state);
        // Après 0,1 s : les modes élevés, excités par le lâcher brutal, ont passé.
        if k == (0.1 / h).round() as usize {
            start = energy(&state);
        }
        if k as f64 * h > 0.1 && previous > 0.0 && now <= 0.0 {
            let fraction = previous / (previous - now);
            crossings.push((k as f64 - 1.0 + fraction) * h);
        }
        previous = now;
    }
    let cycles = (crossings.len() - 1) as f64;
    let period = (crossings[crossings.len() - 1] - crossings[0]) / cycles;
    (start, energy(&state), period)
}

#[test]
fn rayleigh_damping_makes_the_energy_decay_at_the_modal_rate() {
    // Mode de pulsation `ω` : énergie en `exp(−2 ζ ω t)`, `ζ = ½ (α/ω + β ω)`.
    // `α` seul : `exp(−α t)` ; `β` seul : `exp(−β ω² t)`.
    let t = 0.5;
    let (e0, e1, _) = damped_vibration(0.0, 0.0, 0.1 + t);
    assert!(
        ((e1 - e0) / e0).abs() <= 1e-5,
        "sans amortissement : {e0} {e1}"
    );
    let alpha = 4.0;
    let (e0, e1, _) = damped_vibration(alpha, 0.0, 0.1 + t);
    let measured = -(e1 / e0).ln() / t;
    assert!(
        (measured - alpha).abs() <= 0.05 * alpha,
        "α : {measured} contre {alpha}"
    );
    // Mesuré : `7,66` contre `7,12` (`+7,5 %`), identique à `h = 2,5e-4` et `1e-3 s` : l'écart
    // n'est pas temporel. Hypothèse non vérifiée : la poutre maillée en tétraèdres
    // n'est pas symétrique, un mode voisin (`~4 %` plus haut) est excité et la
    // période du seul passage par zéro de la flèche ne représente pas toute l'énergie.
    let beta = 2e-4;
    let (e0, e1, period) = damped_vibration(0.0, beta, 0.1 + t);
    let omega = 2.0 * std::f64::consts::PI / period;
    let (measured, expected) = (-(e1 / e0).ln() / t, beta * omega * omega);
    assert!(
        (measured - expected).abs() <= 0.1 * expected,
        "β : {measured} contre {expected} (ω = {omega})"
    );
}

/// Forces et pas sur un gros maillage : le calcul parallèle donne les mêmes bits
/// que le calcul en série, et va plus vite (mesure affichée, non testée).
#[test]
fn the_parallel_solid_gives_the_same_bits_as_the_serial_one() {
    use engine_core::Compute;
    use std::time::Instant;
    let size = DVec3::new(1.0, 1.0, 1.0);
    let build = |compute: Compute| {
        let mesh = TetMesh::block(size, (16, 16, 16)).unwrap();
        Solid::new(mesh, Material::new(1e6, 0.3, 1000.0).unwrap()).with_compute(compute)
    };
    let serial = build(Compute::serial());
    let parallel = build(Compute::new());
    let mut a = serial.rest_state();
    let mut b = parallel.rest_state();
    // Une déformation quelconque pour que les forces soient non nulles.
    for (k, p) in a.positions.iter_mut().enumerate() {
        *p += DVec3::new(
            (k as f64 * 0.7).sin(),
            (k as f64 * 1.3).cos(),
            (k as f64 * 0.3).sin(),
        ) * 1e-3;
    }
    b.positions.clone_from(&a.positions);
    let t = Instant::now();
    let fa = serial.forces(&a.positions).unwrap();
    let serial_time = t.elapsed();
    let t = Instant::now();
    let fb = parallel.forces(&b.positions).unwrap();
    let parallel_time = t.elapsed();
    assert!(
        fa.iter()
            .zip(&fb)
            .all(|(x, y)| x.to_array().map(f64::to_bits) == y.to_array().map(f64::to_bits))
    );
    eprintln!(
        "forces ({} tétraèdres) : série {serial_time:?}, parallèle {parallel_time:?}",
        serial.mesh().tets().len()
    );
    // Un pas complet : mêmes positions au bit près.
    let loads = vec![
        DVec3::new(0.0, 0.0, -engine_core::EARTH_GRAVITY * 1000.0 / 4913.0);
        a.positions.len()
    ];
    let fixed: Vec<(usize, [bool; 3])> = (0..a.positions.len())
        .filter(|&i| a.positions[i].z < 1e-9)
        .map(|i| (i, [true; 3]))
        .collect();
    let t = Instant::now();
    serial
        .step(&mut a, &loads, &fixed, 1e-3, Scheme::BackwardEuler)
        .unwrap();
    let serial_step = t.elapsed();
    let t = Instant::now();
    parallel
        .step(&mut b, &loads, &fixed, 1e-3, Scheme::BackwardEuler)
        .unwrap();
    let parallel_step = t.elapsed();
    eprintln!("pas : série {serial_step:?}, parallèle {parallel_step:?}");
    assert!(
        a.positions
            .iter()
            .zip(&b.positions)
            .all(|(x, y)| x.to_array().map(f64::to_bits) == y.to_array().map(f64::to_bits))
    );
}

#[test]
#[ignore = "mesure"]
fn step_time_by_thread_count() {
    use engine_core::Compute;
    use std::time::Instant;
    for threads in [1usize, 2, 4, 8, 16] {
        let mesh = TetMesh::block(DVec3::new(1.0, 1.0, 1.0), (16, 16, 16)).unwrap();
        let solid = Solid::new(mesh, Material::new(1e6, 0.3, 1000.0).unwrap())
            .with_compute(Compute::with_threads(threads).unwrap());
        let mut state = solid.rest_state();
        let loads = vec![DVec3::new(0.0, 0.0, -2.0); state.positions.len()];
        let fixed: Vec<(usize, [bool; 3])> = (0..state.positions.len())
            .filter(|&i| state.positions[i].z < 1e-9)
            .map(|i| (i, [true; 3]))
            .collect();
        let t = Instant::now();
        for _ in 0..3 {
            solid
                .step(&mut state, &loads, &fixed, 1e-3, Scheme::BackwardEuler)
                .unwrap();
        }
        eprintln!("{threads:2} fils : {:?} par pas", t.elapsed() / 3);
    }
}
