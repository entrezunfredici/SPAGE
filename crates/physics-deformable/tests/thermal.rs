//! Cas « Solides déformables, chaleur » de `.agents/validation/reference-cases.md`.

use glam::DVec3;
use physics_deformable::{Material, Solid, TetMesh, Thermal};

const LENGTH: f64 = 1.0;
const T_REF: f64 = 300.0;

/// Acier : `E = 210 GPa`, `ν = 0,3`, `ρ = 7800`, `k = 50`, `c = 500`, `α = 1,2e-5`.
fn steel() -> Material {
    Material::new(210e9, 0.3, 7800.0)
        .unwrap()
        .with_thermal(Thermal::new(50.0, 500.0, 1.2e-5).unwrap())
}

fn bar(n: usize) -> Solid {
    let mesh = TetMesh::block(DVec3::new(LENGTH, 0.1, 0.1), (n, 1, 1)).unwrap();
    Solid::new(mesh, steel())
}

fn diffusivity() -> f64 {
    50.0 / (7800.0 * 500.0)
}

/// Temps caractéristique du premier mode : `L² / (a π²)`.
fn tau() -> f64 {
    LENGTH * LENGTH / (diffusivity() * std::f64::consts::PI.powi(2))
}

#[test]
fn an_insulated_solid_keeps_its_heat_and_a_source_adds_exactly_its_energy() {
    let solid = bar(10);
    let n = solid.mesh().rest().len();
    let mut t: Vec<f64> = solid
        .mesh()
        .rest()
        .iter()
        .map(|p| T_REF + 40.0 * (3.0 * p.x).sin())
        .collect();
    let before = solid.thermal_energy(&t, T_REF).unwrap();
    for _ in 0..50 {
        solid
            .conduct_heat(&mut t, &vec![0.0; n], &[], tau() / 100.0)
            .unwrap();
    }
    let after = solid.thermal_energy(&t, T_REF).unwrap();
    assert!(
        (after - before).abs() <= 1e-10 * before.abs(),
        "{before} {after}"
    );
    // Un champ uniforme reste uniforme.
    let mut uniform = vec![350.0; n];
    solid
        .conduct_heat(&mut uniform, &vec![0.0; n], &[], 10.0)
        .unwrap();
    assert!(uniform.iter().all(|v| (v - 350.0).abs() <= 1e-9));
    // Une puissance de 100 W en un sommet pendant 10 s ajoute 1000 J.
    let mut heated = vec![T_REF; n];
    let mut power = vec![0.0; n];
    power[3] = 100.0;
    for _ in 0..10 {
        solid.conduct_heat(&mut heated, &power, &[], 1.0).unwrap();
    }
    let added = solid.thermal_energy(&heated, T_REF).unwrap();
    assert!((added - 1000.0).abs() <= 1e-9 * 1000.0, "{added}");
}

#[test]
fn between_two_walls_the_temperature_becomes_linear() {
    let solid = bar(8);
    let n = solid.mesh().rest().len();
    let rest = solid.mesh().rest().to_vec();
    let fixed: Vec<(usize, f64)> = rest
        .iter()
        .enumerate()
        .filter_map(|(i, p)| {
            if p.x == 0.0 {
                Some((i, 300.0))
            } else if p.x == LENGTH {
                Some((i, 400.0))
            } else {
                None
            }
        })
        .collect();
    let mut t = vec![T_REF; n];
    for _ in 0..30 {
        solid
            .conduct_heat(&mut t, &vec![0.0; n], &fixed, 10.0 * tau())
            .unwrap();
    }
    let worst = rest
        .iter()
        .zip(&t)
        .map(|(p, t)| (t - (300.0 + 100.0 * p.x / LENGTH)).abs())
        .fold(0.0, f64::max);
    assert!(worst <= 1e-8, "écart au profil linéaire {worst} K");
}

/// Écart maximal à `T = T_ref + 10 sin(π x / L) exp(−t / τ)` après `τ / 2`.
fn decay_error(n: usize, steps: usize) -> f64 {
    let solid = bar(n);
    let rest = solid.mesh().rest().to_vec();
    let size = rest.len();
    let fixed: Vec<(usize, f64)> = rest
        .iter()
        .enumerate()
        .filter(|(_, p)| p.x == 0.0 || p.x == LENGTH)
        .map(|(i, _)| (i, T_REF))
        .collect();
    let mut t: Vec<f64> = rest
        .iter()
        .map(|p| T_REF + 10.0 * (std::f64::consts::PI * p.x / LENGTH).sin())
        .collect();
    let end = 0.5 * tau();
    for _ in 0..steps {
        solid
            .conduct_heat(&mut t, &vec![0.0; size], &fixed, end / steps as f64)
            .unwrap();
    }
    let decay = (-0.5_f64).exp();
    rest.iter()
        .zip(&t)
        .map(|(p, t)| {
            (t - (T_REF + 10.0 * (std::f64::consts::PI * p.x / LENGTH).sin() * decay)).abs()
        })
        .fold(0.0, f64::max)
}

#[test]
fn a_sine_profile_decays_like_the_heat_equation_says() {
    // Euler implicite : ordre 1 en temps, éléments linéaires : ordre 2 en espace.
    // Le pas de temps est choisi petit pour isoler l'erreur d'espace.
    let coarse = decay_error(10, 4000);
    let fine = decay_error(20, 4000);
    assert!(coarse <= 0.05, "{coarse}");
    let order = (coarse / fine).log2();
    assert!(
        order >= 1.8,
        "ordre en espace {order} ({coarse} puis {fine})"
    );
    // Ordre 1 en temps, à maillage fin fixé.
    let (a, b) = (decay_error(20, 100), decay_error(20, 200));
    assert!(a > b, "{a} {b}");
}

/// Solide chauffé de `rise` K, appuyé juste assez pour ne pas bouger en bloc.
fn heated_bar(rise: f64, clamp_ends: bool) -> (Solid, Vec<DVec3>) {
    let mut solid = bar(6);
    let n = solid.mesh().rest().len();
    solid
        .set_temperatures(&vec![T_REF + rise; n], T_REF)
        .unwrap();
    let rest = solid.mesh().rest().to_vec();
    let mut fixed: Vec<(usize, [bool; 3])> = Vec::new();
    for (i, p) in rest.iter().enumerate() {
        if p.x == 0.0 || (clamp_ends && p.x == LENGTH) {
            let mask = match (p.y == 0.0, p.z == 0.0) {
                (true, true) => [true, true, true],
                (false, true) => [true, false, true],
                (true, false) => [true, true, false],
                (false, false) => [true, false, false],
            };
            fixed.push((i, mask));
        }
    }
    let x = solid.solve_static(&vec![DVec3::ZERO; n], &fixed).unwrap();
    (solid, x)
}

#[test]
fn a_free_bar_expands_by_alpha_delta_t_without_any_stress() {
    let rise = 100.0;
    let (solid, x) = heated_bar(rise, false);
    let s = 1.0 + 1.2e-5 * rise;
    let worst = solid
        .mesh()
        .rest()
        .iter()
        .zip(&x)
        .map(|(p, q)| (*q - *p * s).length())
        .fold(0.0, f64::max);
    assert!(worst <= 1e-12, "écart à la dilatation libre {worst} m");
    assert!(solid.energy(&x).unwrap() <= 1e-9);
}

#[test]
fn a_bar_held_at_both_ends_pushes_with_e_alpha_delta_t_times_its_section() {
    let rise = 10.0;
    let (solid, x) = heated_bar(rise, true);
    let forces = solid.forces(&x).unwrap();
    // Force du solide sur les sommets de l'appui de gauche.
    let on_left: f64 = solid
        .mesh()
        .rest()
        .iter()
        .zip(&forces)
        .filter(|(p, _)| p.x == 0.0)
        .map(|(_, f)| f.x)
        .sum();
    let expected = 210e9 * 1.2e-5 * rise * 0.1 * 0.1;
    // Le solide, comprimé, pousse l'appui de gauche vers `-x` : `f.x < 0`.
    // Écart mesuré : `1,2e-4` (non-linéarité de la dilatation finie).
    assert!(
        (on_left + expected).abs() <= 5e-4 * expected,
        "{on_left} N contre {expected} N"
    );
}

#[test]
fn thermal_inputs_are_checked() {
    let mechanical = Solid::new(
        TetMesh::block(DVec3::ONE, (1, 1, 1)).unwrap(),
        Material::new(1e9, 0.3, 1000.0).unwrap(),
    );
    let n = mechanical.mesh().rest().len();
    let mut t = vec![300.0; n];
    // Sans propriétés thermiques : refus.
    assert!(
        mechanical
            .conduct_heat(&mut t, &vec![0.0; n], &[], 1.0)
            .is_err()
    );
    assert!(Thermal::new(0.0, 500.0, 1e-5).is_err());
    assert!(Thermal::new(50.0, -1.0, 1e-5).is_err());
    assert!(Thermal::new(50.0, 500.0, f64::NAN).is_err());
    let solid = bar(2);
    let n = solid.mesh().rest().len();
    let mut t = vec![300.0; n];
    assert!(solid.conduct_heat(&mut t, &vec![0.0; n], &[], 0.0).is_err());
    assert!(
        solid
            .conduct_heat(&mut t, &vec![0.0; n - 1], &[], 1.0)
            .is_err()
    );
    assert!(
        solid
            .conduct_heat(&mut t, &vec![0.0; n], &[(99, 300.0)], 1.0)
            .is_err()
    );
    let mut cold = vec![-1.0; n];
    assert!(
        solid
            .conduct_heat(&mut cold, &vec![0.0; n], &[], 1.0)
            .is_err()
    );
    // Une dilatation qui annule le volume est refusée.
    let mut absurd = bar(2);
    assert!(absurd.set_temperatures(&vec![300.0; n], 1e9).is_err());
}
