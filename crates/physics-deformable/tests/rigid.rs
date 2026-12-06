//! Cas « Solides déformables, corps rigides mobiles » de
//! `.agents/validation/reference-cases.md`.

use glam::DVec3;
use physics_deformable::{BodyShape, Material, RigidBody, Scheme, Solid, State, TetMesh};

const G: f64 = 9.81;

fn solid(size: DVec3, divisions: (usize, usize, usize), young: f64) -> (Solid, State) {
    let mesh = TetMesh::block(size, divisions).unwrap();
    let solid = Solid::new(mesh, Material::new(young, 0.3, 1000.0).unwrap());
    let state = solid.rest_state();
    (solid, state)
}

#[test]
fn a_heavy_box_rests_on_a_column_and_compresses_it_by_its_weight() {
    // Colonne `0,2 × 0,2 × 1 m`, `E = 1 GPa` ; boîte de `2000 kg` posée dessus.
    // `δ = (M g + m g / 2) L / (E A)` : poids de la boîte et moitié du poids propre.
    let (column, mut state) = solid(DVec3::new(0.2, 0.2, 1.0), (1, 1, 6), 1e9);
    let weight: Vec<DVec3> = column
        .masses()
        .iter()
        .map(|m| DVec3::new(0.0, 0.0, -m * G))
        .collect();
    // L'encastrement empêche la base de se dilater latéralement : la colonne est
    // un peu plus raide que la théorie (2 % mesurés, tolérance 5 %).
    // Base encastrée : sur un sol sans frottement, la colonne chargée en haut
    // se coucherait (équilibre instable, comme un bâton sur de la glace).
    let base: Vec<(usize, [bool; 3])> = (0..4).map(|i| (i, [true; 3])).collect();
    let mass = 2000.0;
    let mut body = RigidBody::new(
        BodyShape::Box {
            half: DVec3::new(0.15, 0.15, 0.1),
        },
        mass,
        DVec3::new(0.1, 0.1, 1.1),
    )
    .unwrap();
    body.load = DVec3::new(0.0, 0.0, -mass * G);
    let h = 5e-3;
    let mut bodies = [body];
    for _ in 0..200 {
        column
            .step_with_bodies(
                &mut state,
                &weight,
                &base,
                h,
                Scheme::BackwardEuler,
                &[],
                &mut bodies,
                0.0,
            )
            .unwrap();
    }
    let expected = (mass * G + 0.5 * column.mass() * G) * 1.0 / (1e9 * 0.04);
    let top = bodies[0].center.z - 0.1;
    let sunk = 1.0 - top;
    assert!(
        (sunk - expected).abs() <= 0.05 * expected,
        "{sunk} m contre {expected} m"
    );
    // Vertical : au repos. Latéral : le maillage de Kuhn, non symétrique, laisse une
    // dérive d'environ `7e-4 m/s²` (`7e-5` du poids), sans frottement pour la retenir.
    assert!(bodies[0].velocity.z.abs() <= 1e-6, "{}", bodies[0].velocity);
    assert!(
        bodies[0].velocity.truncate().length() <= 5e-3,
        "{}",
        bodies[0].velocity
    );
    // Le sommet de la colonne touche toujours la boîte (légèrement inclinée).
    let highest = state.positions.iter().map(|p| p.z).fold(f64::MIN, f64::max);
    assert!((highest - top).abs() <= 5e-5, "{highest} contre {top}");
}

#[test]
fn a_sphere_hitting_a_block_conserves_momentum_and_angular_momentum() {
    let (block, mut state) = solid(DVec3::new(0.2, 0.2, 0.2), (2, 2, 2), 1e6);
    let no_load = vec![DVec3::ZERO; state.positions.len()];
    let mut ball = RigidBody::new(
        BodyShape::Sphere { radius: 0.1 },
        5.0,
        DVec3::new(0.05, 0.1, 0.3),
    )
    .unwrap();
    ball.velocity = DVec3::new(0.0, 0.0, -2.0);
    let mut bodies = [ball];
    let p0 = block.momentum(&state) + bodies[0].momentum();
    let l0 = block.angular_momentum(&state) + bodies[0].angular_momentum();
    let e0 = block.energy(&state.positions).unwrap()
        + block.kinetic_energy(&state)
        + bodies[0].kinetic_energy();
    let h = 1e-4;
    let mut touched = 0;
    for _ in 0..2000 {
        touched += block
            .step_with_bodies(
                &mut state,
                &no_load,
                &[],
                h,
                Scheme::BackwardEuler,
                &[],
                &mut bodies,
                0.0,
            )
            .unwrap();
    }
    assert!(touched > 0, "la boule n'a jamais touché le bloc");
    let p = block.momentum(&state) + bodies[0].momentum();
    let l = block.angular_momentum(&state) + bodies[0].angular_momentum();
    let e = block.energy(&state.positions).unwrap()
        + block.kinetic_energy(&state)
        + bodies[0].kinetic_energy();
    assert!((p - p0).length() <= 1e-6 * p0.length(), "{p} contre {p0}");
    assert!((l - l0).length() <= 1e-4 * p0.length(), "{l} contre {l0}");
    assert!(e <= e0 * (1.0 + 1e-9), "{e} J contre {e0} J");
    // La boule a été freinée par le bloc.
    assert!(bodies[0].velocity.z > -2.0 + 0.1, "{}", bodies[0].velocity);
}

#[test]
fn invalid_bodies_are_refused() {
    let shape = BodyShape::Sphere { radius: 0.1 };
    assert!(RigidBody::new(shape, 0.0, DVec3::ZERO).is_err());
    assert!(RigidBody::new(BodyShape::Sphere { radius: -1.0 }, 1.0, DVec3::ZERO).is_err());
    assert!(RigidBody::new(shape, 1.0, DVec3::NAN).is_err());
}
