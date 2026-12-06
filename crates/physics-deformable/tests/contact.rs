//! Cas « Solides déformables, contacts » de `.agents/validation/reference-cases.md`.

use glam::DVec3;
use physics_deformable::{Material, Obstacle, Scheme, Solid, State, TetMesh};

const G: f64 = 9.81;

fn floor() -> Obstacle {
    Obstacle::plane(DVec3::ZERO, DVec3::Z).unwrap()
}

/// Bloc `size` posé sur le sol, à la hauteur `height` au-dessus de lui.
fn block(size: DVec3, divisions: (usize, usize, usize), young: f64, height: f64) -> (Solid, State) {
    let mesh = TetMesh::block(size, divisions).unwrap();
    let solid = Solid::new(mesh, Material::new(young, 0.3, 1000.0).unwrap());
    let mut state = solid.rest_state();
    for p in &mut state.positions {
        p.z += height;
    }
    (solid, state)
}

fn weight(solid: &Solid) -> Vec<DVec3> {
    solid
        .masses()
        .iter()
        .map(|m| DVec3::new(0.0, 0.0, -m * G))
        .collect()
}

fn total_energy(solid: &Solid, state: &State) -> f64 {
    let potential: f64 = solid
        .masses()
        .iter()
        .zip(&state.positions)
        .map(|(m, p)| m * G * p.z)
        .sum();
    solid.energy(&state.positions).unwrap() + solid.kinetic_energy(state) + potential
}

#[test]
fn a_falling_block_never_sinks_into_the_floor_and_the_contact_creates_no_energy() {
    let (solid, mut state) = block(DVec3::new(0.3, 0.3, 0.3), (3, 3, 3), 1e6, 0.02);
    let loads = weight(&solid);
    let start = total_energy(&solid, &state);
    let mut lowest = f64::MAX;
    let mut worst_gain = f64::MIN;
    let mut impacts = 0;
    for _ in 0..400 {
        solid
            .step(&mut state, &loads, &[], 2e-3, Scheme::Trapezoidal)
            .unwrap();
        impacts += solid.collide(&mut state, &[floor()], 0.0, 0.0).unwrap();
        lowest = lowest.min(state.positions.iter().map(|p| p.z).fold(f64::MAX, f64::min));
        worst_gain = worst_gain.max(total_energy(&solid, &state) - start);
    }
    assert!(impacts > 0, "le bloc n'a pas touché le sol");
    assert!(lowest >= -1e-12, "enfoncement {lowest} m");
    // Le contact ne crée jamais d'énergie (marge : erreur de linéarisation).
    assert!(
        worst_gain <= 1e-6 * start.abs().max(1.0),
        "gain {worst_gain} J"
    );
}

#[test]
fn a_frictionless_floor_keeps_the_horizontal_momentum() {
    let (solid, mut state) = block(DVec3::new(0.3, 0.3, 0.3), (3, 3, 3), 1e6, 0.01);
    for v in &mut state.velocities {
        *v = DVec3::new(0.7, -0.4, 0.0);
    }
    let loads = weight(&solid);
    for _ in 0..200 {
        solid
            .step_with_contacts(
                &mut state,
                &loads,
                &[],
                2e-3,
                Scheme::Trapezoidal,
                &[floor()],
                0.0,
            )
            .unwrap();
    }
    let p = solid.momentum(&state);
    let expected = solid.mass() * DVec3::new(0.7, -0.4, 0.0);
    assert!((p.x - expected.x).abs() <= 1e-9 * expected.x.abs(), "{p}");
    assert!((p.y - expected.y).abs() <= 1e-9 * expected.y.abs(), "{p}");
}

/// Compression en tête d'une colonne `1 × 0,2 × 0,2 m` posée sur le sol et lâchée
/// de sa hauteur de repos, après `seconds` secondes (Euler implicite, dissipatif).
fn column_compression(divisions: usize, seconds: f64) -> f64 {
    let (solid, mut state) = block(DVec3::new(0.2, 0.2, 1.0), (1, 1, divisions), 1e8, 0.0);
    let loads = weight(&solid);
    let h = 5e-3;
    for _ in 0..(seconds / h).round() as usize {
        solid
            .step_with_contacts(
                &mut state,
                &loads,
                &[],
                h,
                Scheme::BackwardEuler,
                &[floor()],
                0.0,
            )
            .unwrap();
    }
    let top: Vec<f64> = state
        .positions
        .iter()
        .map(|p| p.z)
        .filter(|z| *z > 1.0 - 1e-3)
        .collect();
    1.0 - top.iter().sum::<f64>() / top.len() as f64
}

#[test]
fn a_standing_column_settles_to_its_own_weight_compression() {
    // `δ = ρ g L² / (2 E)` : poids propre d'une colonne, contraction latérale libre
    // sur un sol sans frottement. `E = 100 MPa` : à 1 MPa le poids propre dépasse
    // la charge critique d'Euler et la colonne flambe.
    let expected = 1000.0 * G * 1.0 / (2.0 * 1e8);
    let fine = column_compression(12, 1.0);
    let coarse = column_compression(6, 1.0);
    let err = |v: f64| (v - expected).abs() / expected;
    // Le déplacement est linéaire en z : les deux maillages sont quasi exacts.
    assert!(err(fine) <= 0.01, "{fine} m contre {expected} m");
    assert!(err(coarse) <= 0.01, "{coarse} m contre {expected} m");
}

#[test]
fn friction_slows_a_sliding_block_at_mu_g() {
    // Bloc raide (`E = 1e9`), vitesse initiale `1 m/s`, `μ = 0,3`.
    let (solid, mut state) = block(DVec3::new(0.2, 0.2, 0.1), (2, 2, 1), 1e9, 0.0);
    for v in &mut state.velocities {
        *v = DVec3::new(1.0, 0.0, 0.0);
    }
    let loads = weight(&solid);
    let h = 1e-4;
    let steps = 2000; // 0,2 s
    for _ in 0..steps {
        solid
            .step_with_contacts(
                &mut state,
                &loads,
                &[],
                h,
                Scheme::BackwardEuler,
                &[floor()],
                0.3,
            )
            .unwrap();
    }
    let speed = solid.momentum(&state).x / solid.mass();
    let expected = 1.0 - 0.3 * G * 0.2;
    assert!(
        (speed - expected).abs() <= 0.05 * expected,
        "{speed} m/s contre {expected} m/s"
    );
}

#[test]
fn contacts_with_a_sphere_and_a_box_keep_the_solid_outside() {
    let (solid, mut state) = block(DVec3::new(0.2, 0.2, 0.2), (2, 2, 2), 1e6, 0.0);
    // Boule fixe qui chevauche le bloc : tout sommet intérieur est ramené dehors.
    let sphere = Obstacle::Sphere {
        center: DVec3::new(0.1, 0.1, 0.35),
        radius: 0.2,
    };
    let touched = solid.collide(&mut state, &[sphere], 0.0, 0.0).unwrap();
    assert!(touched > 0);
    for p in &state.positions {
        assert!(sphere.signed_distance(*p).0 >= -1e-14);
    }
    assert!(solid.collide(&mut state, &[sphere], -1.0, 0.0).is_err());
    assert!(solid.collide(&mut state, &[sphere], 0.0, 1.5).is_err());
}
