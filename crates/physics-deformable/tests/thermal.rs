//! Cas « Solides déformables, chaleur » de `.agents/validation/reference-cases.md`.

use glam::DVec3;
use physics_deformable::{Curve, Material, Scheme, Solid, TetMesh, Thermal};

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
    heated_bar_of(bar(6), rise, clamp_ends)
}

fn heated_bar_of(mut solid: Solid, rise: f64, clamp_ends: bool) -> (Solid, Vec<DVec3>) {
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

/// Barre d'acier dont les propriétés varient avec la température.
fn varying_bar(n: usize, material: Material) -> Solid {
    let mesh = TetMesh::block(DVec3::new(LENGTH, 0.1, 0.1), (n, 1, 1)).unwrap();
    Solid::new(mesh, material)
}

fn steel_with(thermal: Thermal) -> Material {
    Material::new(210e9, 0.3, 7800.0)
        .unwrap()
        .with_thermal(thermal)
}

fn base_thermal() -> Thermal {
    Thermal::new(50.0, 500.0, 1.2e-5).unwrap()
}

#[test]
fn a_free_bar_expands_by_the_integral_of_the_tangent_coefficient() {
    // `α(T) = 1e-5 + 4e-8 (T − 300)` : `ε = ∫ α dT = 1e-5 ΔT + 2e-8 ΔT²`, soit
    // `1,2e-3` pour 100 K (`1,0e-3` avec le seul `α(300 K)`).
    let curve = Curve::new(vec![(300.0, 1e-5), (800.0, 3e-5)]).unwrap();
    let material = steel_with(base_thermal().with_expansion_curve(curve));
    let (solid, x) = heated_bar_of(varying_bar(6, material), 100.0, false);
    let s = 1.0 + 1.2e-3;
    let worst = solid
        .mesh()
        .rest()
        .iter()
        .zip(&x)
        .map(|(p, q)| (*q - *p * s).length())
        .fold(0.0, f64::max);
    assert!(worst <= 1e-12, "écart à la dilatation libre {worst} m");
}

#[test]
fn a_held_bar_pushes_with_the_modulus_at_its_temperature() {
    // `E(T) = E · f(T)`, `f` de 1 (300 K) à 0,5 (500 K) : à 310 K, `f = 0,975`.
    let factor = Curve::new(vec![(300.0, 1.0), (500.0, 0.5)]).unwrap();
    let material = steel_with(base_thermal())
        .with_young_factor(factor)
        .unwrap();
    let rise = 10.0;
    let (solid, x) = heated_bar_of(varying_bar(6, material), rise, true);
    let forces = solid.forces(&x).unwrap();
    let on_left: f64 = solid
        .mesh()
        .rest()
        .iter()
        .zip(&forces)
        .filter(|(p, _)| p.x == 0.0)
        .map(|(_, f)| f.x)
        .sum();
    let expected = 0.975 * 210e9 * 1.2e-5 * rise * 0.1 * 0.1;
    assert!(
        (on_left + expected).abs() <= 5e-4 * expected,
        "{on_left} N contre {expected} N"
    );
}

/// Écart maximal au profil permanent de `k(T) = 50 + 0,5 (T − 300)` entre `300 K` et
/// `400 K` : `∫ k dT = 50 u + 0,25 u²` (`u = T − 300`) est linéaire en `x`
/// (transformation de Kirchhoff).
fn kirchhoff_error(n: usize) -> f64 {
    let curve = Curve::new(vec![(300.0, 50.0), (400.0, 100.0)]).unwrap();
    let thermal = base_thermal().with_conductivity_curve(curve).unwrap();
    let solid = varying_bar(n, steel_with(thermal));
    let count = solid.mesh().rest().len();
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
    let mut t = vec![T_REF; count];
    for _ in 0..12 {
        solid
            .conduct_heat(&mut t, &vec![0.0; count], &fixed, 10.0 * tau())
            .unwrap();
    }
    rest.iter()
        .zip(&t)
        .map(|(p, t)| {
            let exact = 300.0 + (-50.0 + (2500.0 + 7500.0 * p.x / LENGTH).sqrt()) / 0.5;
            (t - exact).abs()
        })
        .fold(0.0, f64::max)
}

#[test]
fn a_conductivity_that_grows_with_temperature_gives_the_kirchhoff_profile() {
    let (coarse, fine) = (kirchhoff_error(10), kirchhoff_error(20));
    // Le profil n'est pas linéaire (`T(L/2) = 358,1 K` au lieu de 350 K) : on le
    // retrouve. Erreur mesurée `0,022 K` (10 mailles) puis `0,011 K` (20) : ordre 1,
    // parce que `k` d'un tétraèdre est évaluée à la moyenne de ses quatre sommets,
    // qui n'est pas la température au milieu de la maille (trois sommets d'un côté,
    // un de l'autre).
    assert!(fine <= 0.03, "écart {fine} K");
    assert!(
        fine <= coarse / 1.5,
        "{coarse} K puis {fine} K : pas de convergence"
    );
}

#[test]
fn a_specific_heat_that_varies_still_conserves_the_energy_exactly() {
    let curve = Curve::new(vec![(300.0, 400.0), (800.0, 900.0)]).unwrap();
    let thermal = base_thermal().with_specific_heat_curve(curve).unwrap();
    let solid = varying_bar(10, steel_with(thermal));
    let constant = bar(10);
    let n = solid.mesh().rest().len();
    let mut power = vec![0.0; n];
    power[3] = 2e4;
    let (mut t, mut t_constant) = (vec![T_REF; n], vec![T_REF; n]);
    for _ in 0..20 {
        solid.conduct_heat(&mut t, &power, &[], 5.0).unwrap();
        constant
            .conduct_heat(&mut t_constant, &power, &[], 5.0)
            .unwrap();
    }
    // 2e4 W pendant 100 s : 2e6 J, quelle que soit `c(T)`.
    let added = solid.thermal_energy(&t, T_REF).unwrap();
    assert!((added - 2e6).abs() <= 1e-9 * 2e6, "{added} J");
    // Et la température diffère bien de celle d'une chaleur massique constante.
    let hottest = |t: &[f64]| t.iter().cloned().fold(0.0, f64::max);
    assert!((hottest(&t) - hottest(&t_constant)).abs() > 1.0);
}

#[test]
fn constant_curves_give_the_same_result_as_constants() {
    let flat = |v| Curve::constant(v).unwrap();
    let thermal = base_thermal()
        .with_conductivity_curve(flat(50.0))
        .unwrap()
        .with_specific_heat_curve(flat(500.0))
        .unwrap()
        .with_expansion_curve(flat(1.2e-5));
    let (a, b) = (varying_bar(8, steel_with(thermal)), bar(8));
    let n = a.mesh().rest().len();
    let mut power = vec![0.0; n];
    power[2] = 500.0;
    let (mut ta, mut tb) = (vec![T_REF; n], vec![T_REF; n]);
    for _ in 0..10 {
        a.conduct_heat(&mut ta, &power, &[], 3.0).unwrap();
        b.conduct_heat(&mut tb, &power, &[], 3.0).unwrap();
    }
    let worst = ta
        .iter()
        .zip(&tb)
        .map(|(x, y)| (x - y).abs())
        .fold(0.0, f64::max);
    assert!(worst <= 1e-9, "{worst} K");
}

/// Barre entre deux parois à 300 K (encastrée) et 400 K (libre), chauffée par
/// `heat_step` seul : jamais d'appel direct à `set_temperatures`. Entre deux pas
/// thermiques, des pas mécaniques d'Euler implicite à grand pas relaxent la barre
/// vers son équilibre. À l'état stationnaire `T` est linéaire, donc
/// l'allongement libre vaut `α ∫ (T − T_ref) dx = α · 50 K · L`.
#[test]
fn heat_steps_update_the_expansion_seen_by_the_dynamics() {
    let mut solid = bar(8);
    let rest = solid.mesh().rest().to_vec();
    let n = rest.len();
    let walls: Vec<(usize, f64)> = rest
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
    let mut clamp: Vec<(usize, [bool; 3])> = Vec::new();
    for (i, p) in rest.iter().enumerate() {
        if p.x == 0.0 {
            let mask = match (p.y == 0.0, p.z == 0.0) {
                (true, true) => [true, true, true],
                (false, true) => [true, false, true],
                (true, false) => [true, true, false],
                (false, false) => [true, false, false],
            };
            clamp.push((i, mask));
        }
    }
    let mut state = solid.rest_state();
    let loads = vec![DVec3::ZERO; n];
    let mut t = vec![T_REF; n];
    for _ in 0..30 {
        solid
            .heat_step(&mut t, T_REF, &vec![0.0; n], &walls, 10.0 * tau())
            .unwrap();
        for _ in 0..3 {
            solid
                .step(&mut state, &loads, &clamp, 10.0, Scheme::BackwardEuler)
                .unwrap();
        }
    }
    for _ in 0..40 {
        solid
            .step(&mut state, &loads, &clamp, 100.0, Scheme::BackwardEuler)
            .unwrap();
    }
    let tip: Vec<f64> = rest
        .iter()
        .zip(&state.positions)
        .filter(|(p, _)| p.x == LENGTH)
        .map(|(p, q)| q.x - p.x)
        .collect();
    let mean = tip.iter().sum::<f64>() / tip.len() as f64;
    let expected = 1.2e-5 * 50.0 * LENGTH;
    assert!(
        (mean - expected).abs() <= 2e-3 * expected,
        "allongement {mean} m contre {expected} m"
    );
}

#[test]
fn a_failed_heat_step_leaves_the_temperatures_and_the_solid_unchanged() {
    let mut solid = bar(4);
    let n = solid.mesh().rest().len();
    let mut t = vec![T_REF; n];
    let mut heat = vec![0.0; n];
    heat[0] = 1e3;
    let before = t.clone();
    // Référence à 1e6 K : `ε = α (T − T_ref) < −1`, facteur d'étirement négatif. La
    // conduction a pourtant réussi avant : elle doit être annulée.
    assert!(solid.heat_step(&mut t, 1e6, &heat, &[], 1.0).is_err());
    assert_eq!(t, before);
    // Le solide n'a pas bougé : au repos sans charge, aucune énergie.
    let rest = solid.rest_state();
    assert!(solid.energy(&rest.positions).unwrap() <= 1e-9);
}

/// État immobile aux positions données.
fn still(positions: Vec<DVec3>) -> physics_deformable::State {
    let n = positions.len();
    physics_deformable::State {
        positions,
        velocities: vec![DVec3::ZERO; n],
    }
}

/// Positions du bloc déformé par `F` (homogène).
fn deformed(solid: &Solid, f: physics_deformable::DMat3) -> Vec<DVec3> {
    solid.mesh().rest().iter().map(|p| f * *p).collect()
}

/// Effet Kelvin : une traction uniaxiale adiabatique refroidit de
/// `ΔT = −α T σ / (ρ c)` (Lee et Chen 1991, éq. du modèle thermoélastique),
/// soit une chaleur `Q = −α T σ V`.
#[test]
fn a_uniaxial_tension_cools_as_kelvin_predicts() {
    let solid = Solid::new(
        TetMesh::block(DVec3::new(0.4, 0.1, 0.1), (4, 1, 1)).unwrap(),
        steel(),
    );
    let n = solid.mesh().rest().len();
    let t = vec![T_REF; n];
    let strain = 1e-4;
    // Contrainte uniaxiale exacte de l'élasticité linéaire : `σ = E ε`, faces
    // latérales libres (`ε_⊥ = −ν ε`).
    let f = physics_deformable::DMat3::from_diagonal(DVec3::new(
        1.0 + strain,
        1.0 - 0.3 * strain,
        1.0 - 0.3 * strain,
    ));
    let rest = still(solid.mesh().rest().to_vec());
    let pulled = still(deformed(&solid, f));
    let h = 0.01;
    let q = solid
        .mechanical_heat(&rest, &pulled, &t, T_REF, h, Scheme::BackwardEuler)
        .unwrap();
    let heat: f64 = q.iter().sum::<f64>() * h;
    let expected = -1.2e-5 * T_REF * (210e9 * strain) * solid.volume();
    assert!(
        (heat - expected).abs() <= 2e-3 * expected.abs(),
        "{heat} J contre {expected} J"
    );
    // Retour à l'état de départ : la chaleur reprise est rendue.
    let back = solid
        .mechanical_heat(&pulled, &rest, &t, T_REF, h, Scheme::BackwardEuler)
        .unwrap();
    let returned: f64 = back.iter().sum::<f64>() * h;
    assert!((heat + returned).abs() <= 1e-9 * heat.abs(), "{returned}");
    // Une compression uniforme chauffe : `Q = T (3 K α) |tr ε| V`.
    let squeeze = physics_deformable::DMat3::from_diagonal(DVec3::splat(1.0 - strain));
    let q = solid
        .mechanical_heat(
            &rest,
            &still(deformed(&solid, squeeze)),
            &t,
            T_REF,
            h,
            Scheme::BackwardEuler,
        )
        .unwrap();
    let heat: f64 = q.iter().sum::<f64>() * h;
    let bulk = 210e9 / (3.0 * (1.0 - 2.0 * 0.3));
    let expected = T_REF * 3.0 * bulk * 1.2e-5 * 3.0 * strain * solid.volume();
    assert!(
        (heat - expected).abs() <= 2e-3 * expected,
        "{heat} J contre {expected} J"
    );
    // Sans mouvement, rien.
    let none = solid
        .mechanical_heat(&pulled, &pulled, &t, T_REF, h, Scheme::BackwardEuler)
        .unwrap();
    assert!(none.iter().all(|v| *v == 0.0));
}

/// L'amortissement transforme l'énergie mécanique en chaleur : dans une barre
/// isolée, sans dilatation (`α = 0`), mécanique + chaleur se conservent.
#[test]
fn damping_turns_mechanical_energy_into_heat() {
    let material = Material::new(210e9, 0.3, 7800.0)
        .unwrap()
        .with_thermal(Thermal::new(50.0, 500.0, 0.0).unwrap());
    let mesh = TetMesh::block(DVec3::new(1.0, 0.1, 0.1), (10, 1, 1)).unwrap();
    let mut solid = Solid::new(mesh, material).with_damping(60.0, 2e-6).unwrap();
    let n = solid.mesh().rest().len();
    let mut t = vec![T_REF; n];
    solid.set_temperatures(&t, T_REF).unwrap();
    // Vibration longitudinale : vitesses en sinus le long de la barre.
    let mut state = solid.rest_state();
    for (v, p) in state.velocities.iter_mut().zip(solid.mesh().rest()) {
        *v = DVec3::new(2.0 * (std::f64::consts::PI * p.x).sin(), 0.0, 0.0);
    }
    let mechanical = |solid: &Solid, s: &physics_deformable::State| {
        solid.kinetic_energy(s) + solid.energy(&s.positions).unwrap()
    };
    let start = mechanical(&solid, &state) + solid.thermal_energy(&t, T_REF).unwrap();
    let first = mechanical(&solid, &state);
    let h = 2e-5;
    for _ in 0..400 {
        let before = state.clone();
        solid
            .step(
                &mut state,
                &vec![DVec3::ZERO; n],
                &[],
                h,
                Scheme::Trapezoidal,
            )
            .unwrap();
        let heat = solid
            .mechanical_heat(&before, &state, &t, T_REF, h, Scheme::Trapezoidal)
            .unwrap();
        solid.heat_step(&mut t, T_REF, &heat, &[], h).unwrap();
    }
    let lost = first - mechanical(&solid, &state);
    let end = mechanical(&solid, &state) + solid.thermal_energy(&t, T_REF).unwrap();
    assert!(
        lost >= 0.3 * first,
        "amortissement trop faible : {lost} sur {first}"
    );
    assert!(
        (end - start).abs() <= 1e-6 * lost,
        "écart {} J pour {lost} J dissipés",
        end - start
    );
}
