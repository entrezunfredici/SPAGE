//! Cas « Solides déformables, corps rigides mobiles » de
//! `.agents/validation/reference-cases.md`.

use std::sync::Arc;

use engine_core::{Compound, Cuboid, Part, Primitive, Shape};
use glam::{DQuat, DVec3, EulerRot};
use physics_deformable::{Material, Piece, RigidBody, Scheme, Solid, State, TetMesh};

const G: f64 = engine_core::EARTH_GRAVITY;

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
        Primitive::Box {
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
        Primitive::Sphere { radius: 0.1 },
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
    for _ in 0..2000 {
        block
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
    let shape = Primitive::Sphere { radius: 0.1 };
    assert!(RigidBody::new(shape, 0.0, DVec3::ZERO).is_err());
    assert!(RigidBody::new(Primitive::Sphere { radius: -1.0 }, 1.0, DVec3::ZERO).is_err());
    assert!(RigidBody::new(shape, 1.0, DVec3::NAN).is_err());
}

/// Boîte de 5 kg à fond plat posée au milieu d'une face, entre les sommets (son
/// empreinte de 15 cm est plus petite que l'écart de 20 cm : aucun sommet n'est
/// touché) : seuls les points d'échantillonnage des faces la portent. Bloc raide,
/// pour que la boîte ne creuse pas la surface et que les normales restent
/// verticales : le seul effort horizontal est alors le frottement. Retourne le
/// bloc, son état et la boîte au repos sous son poids.
fn box_resting_between_the_vertices(young: f64) -> (Solid, State, RigidBody) {
    let mesh = TetMesh::block(DVec3::new(0.4, 0.4, 0.2), (2, 2, 2)).unwrap();
    let block = Solid::new(mesh, Material::new(young, 0.3, 1000.0).unwrap());
    let mut state = block.rest_state();
    let mut body = RigidBody::new(
        Primitive::Box {
            half: DVec3::new(0.075, 0.075, 0.05),
        },
        5.0,
        DVec3::new(0.1, 0.1, 0.25),
    )
    .unwrap();
    body.load = DVec3::new(0.0, 0.0, -5.0 * G);
    let fixed: Vec<(usize, [bool; 3])> = (0..state.positions.len())
        .filter(|&i| state.positions[i].z < 1e-9)
        .map(|i| (i, [true; 3]))
        .collect();
    let zero = vec![DVec3::ZERO; state.positions.len()];
    let mut bodies = [body];
    for _ in 0..100 {
        block
            .step_with_bodies(
                &mut state,
                &zero,
                &fixed,
                1e-3,
                Scheme::BackwardEuler,
                &[],
                &mut bodies,
                0.0,
            )
            .unwrap();
    }
    (block, state, bodies[0].clone())
}

/// Vitesse horizontale perdue par la boîte lancée à `speed`, sur `steps` pas, avec
/// le frottement `mu`.
fn slide(young: f64, mu: f64, speed: f64, steps: usize) -> (f64, usize) {
    let (block, mut state, body) = box_resting_between_the_vertices(young);
    let mut bodies = [body];
    bodies[0].velocity = DVec3::new(speed, 0.0, 0.0);
    let fixed: Vec<(usize, [bool; 3])> = (0..state.positions.len())
        .filter(|&i| state.positions[i].z < 1e-9)
        .map(|i| (i, [true; 3]))
        .collect();
    let zero = vec![DVec3::ZERO; state.positions.len()];
    let mut touched = 0;
    for _ in 0..steps {
        touched += block
            .step_with_bodies(
                &mut state,
                &zero,
                &fixed,
                1e-3,
                Scheme::BackwardEuler,
                &[],
                &mut bodies,
                mu,
            )
            .unwrap();
    }
    (speed - bodies[0].velocity.x, touched)
}

#[test]
fn a_box_sliding_on_a_face_between_the_vertices_is_slowed_at_mu_g() {
    let (mu, steps) = (0.3, 20);
    // Du bloc mou (1 MPa) au bloc raide (100 MPa) : la raideur de pénalité d'un
    // corps léger est plafonnée, sinon le couplage ne converge pas.
    for young in [1e6, 1e8] {
        let (lost, touched) = slide(young, mu, 0.4, steps);
        assert_eq!(
            touched, 0,
            "un sommet a été touché : le test ne vise pas les faces"
        );
        let expected = mu * G * steps as f64 * 1e-3;
        assert!(
            (lost - expected).abs() <= 0.1 * expected,
            "E = {young} : vitesse perdue {lost} contre {expected} m/s"
        );
        // Sans frottement, la vitesse horizontale est conservée.
        let (lost, _) = slide(young, 0.0, 0.4, steps);
        assert!(lost.abs() <= 1e-3 * 0.4, "E = {young} : {lost}");
    }
}

/// Plan incliné d'angle `theta` : la boîte du test précédent, avec le poids décomposé
/// en composante normale `m g cos θ` et composante tangentielle `m g sin θ`. Retourne
/// l'accélération horizontale mesurée sur les `steps` derniers pas et le nombre de
/// sommets touchés.
fn incline(theta: f64, mu: f64, steps: usize) -> (f64, usize) {
    let (block, mut state, body) = box_resting_between_the_vertices(1e8);
    let mut bodies = [body];
    bodies[0].load = 5.0 * G * DVec3::new(theta.sin(), 0.0, -theta.cos());
    let fixed: Vec<(usize, [bool; 3])> = (0..state.positions.len())
        .filter(|&i| state.positions[i].z < 1e-9)
        .map(|i| (i, [true; 3]))
        .collect();
    let zero = vec![DVec3::ZERO; state.positions.len()];
    let mut touched = 0;
    let mut v0 = 0.0;
    for k in 0..steps + 20 {
        if k == 20 {
            v0 = bodies[0].velocity.x;
        }
        touched += block
            .step_with_bodies(
                &mut state,
                &zero,
                &fixed,
                1e-3,
                Scheme::BackwardEuler,
                &[],
                &mut bodies,
                mu,
            )
            .unwrap();
    }
    ((bodies[0].velocity.x - v0) / (steps as f64 * 1e-3), touched)
}

#[test]
fn a_box_on_an_incline_holds_below_the_friction_angle_and_slides_above_it() {
    let mu = 0.4;
    // tan θ = 0,2 < μ : adhérence, la boîte ne glisse pas.
    let (a, touched) = incline(0.2_f64.atan(), mu, 60);
    assert_eq!(touched, 0, "un sommet a été touché");
    assert!(a.abs() <= 0.02 * G, "la boîte glisse : a = {a} m/s²");
    // tan θ = 0,8 > μ : glissement, a = g (sin θ − μ cos θ).
    let theta = 0.8_f64.atan();
    let (a, touched) = incline(theta, mu, 60);
    assert_eq!(touched, 0, "un sommet a été touché");
    let expected = G * (theta.sin() - mu * theta.cos());
    assert!(
        (a - expected).abs() <= 0.1 * expected,
        "a = {a} contre {expected} m/s²"
    );
}

#[test]
fn a_flat_plate_on_the_whole_face_gives_the_uniform_pressure() {
    // Patch test : plaque rigide couvrant toute la face supérieure d'un bloc
    // `0,4 × 0,4 × 0,2 m`, appuis symétriques (plans x = 0, y = 0 et base glissants).
    // Compression uniaxiale : `δ = (M g / A) L / E`.
    let mesh = TetMesh::block(DVec3::new(0.4, 0.4, 0.2), (2, 2, 2)).unwrap();
    let young = 1e7;
    let block = Solid::new(mesh, Material::new(young, 0.3, 1000.0).unwrap());
    let mut state = block.rest_state();
    let mass = 1600.0;
    let mut plate = RigidBody::new(
        Primitive::Box {
            half: DVec3::new(0.3, 0.3, 0.05),
        },
        mass,
        DVec3::new(0.2, 0.2, 0.25),
    )
    .unwrap();
    plate.load = DVec3::new(0.0, 0.0, -mass * G);
    let fixed: Vec<(usize, [bool; 3])> = (0..state.positions.len())
        .filter_map(|i| {
            let p = state.positions[i];
            let flags = [p.x < 1e-9, p.y < 1e-9, p.z < 1e-9];
            flags.contains(&true).then_some((i, flags))
        })
        .collect();
    let zero = vec![DVec3::ZERO; state.positions.len()];
    let mut bodies = [plate];
    for _ in 0..200 {
        block
            .step_with_bodies(
                &mut state,
                &zero,
                &fixed,
                5e-3,
                Scheme::BackwardEuler,
                &[],
                &mut bodies,
                0.0,
            )
            .unwrap();
    }
    let expected = mass * G / 0.16 * 0.2 / young;
    let top = bodies[0].center.z - 0.05;
    let sunk = 0.2 - top;
    assert!(
        (sunk - expected).abs() <= 0.05 * expected,
        "{sunk} m contre {expected} m"
    );
    // Vertical au repos ; latéral : dérive du maillage de Kuhn, sans frottement.
    assert!(bodies[0].velocity.z.abs() <= 1e-5, "{}", bodies[0].velocity);
    assert!(
        bodies[0].velocity.truncate().length() <= 5e-3,
        "{}",
        bodies[0].velocity
    );
}

/// Corps en L : deux pavés (`0,3 × 0,1 × 0,1` et `0,1 × 0,1 × 0,3` de côtés pleins),
/// recentrés sur leur centre de masse par `Compound` ; tenseur d'inertie complet du
/// cœur (non diagonal dans ce repère).
fn l_shaped(mass: f64, center: DVec3) -> RigidBody {
    let long = Arc::new(Cuboid::new(DVec3::new(0.15, 0.05, 0.05)).unwrap());
    let tall = Arc::new(Cuboid::new(DVec3::new(0.05, 0.05, 0.15)).unwrap());
    let compound = Compound::new(vec![
        Part {
            offset: DVec3::new(0.0, 0.0, 0.0),
            shape: long,
        },
        Part {
            offset: DVec3::new(-0.1, 0.0, 0.2),
            shape: tall,
        },
    ])
    .unwrap();
    let list = compound.primitives().unwrap();
    let pieces = list
        .into_iter()
        .map(|(shape, offset, rotation)| Piece {
            shape,
            offset,
            rotation,
        })
        .collect();
    let properties = compound.mass_properties().unwrap();
    RigidBody::assembly(pieces, properties.inertia, mass, center).unwrap()
}

#[test]
fn an_l_shaped_body_conserves_momentum_and_angular_momentum() {
    let (block, mut state) = solid(DVec3::new(0.4, 0.4, 0.2), (3, 3, 2), 1e6);
    let no_load = vec![DVec3::ZERO; state.positions.len()];
    // Le L tombe de biais sur le bloc : son pied long touche en premier, hors centre.
    let mut body = l_shaped(4.0, DVec3::new(0.12, 0.2, 0.43));
    body.velocity = DVec3::new(0.0, 0.0, -2.0);
    body.orientation = glam::DQuat::from_rotation_y(0.2);
    let mut bodies = [body];
    let p0 = block.momentum(&state) + bodies[0].momentum();
    let l0 = block.angular_momentum(&state) + bodies[0].angular_momentum();
    let e0 = block.energy(&state.positions).unwrap()
        + block.kinetic_energy(&state)
        + bodies[0].kinetic_energy();
    let mut touched = 0;
    for _ in 0..1500 {
        touched += block
            .step_with_bodies(
                &mut state,
                &no_load,
                &[],
                1e-4,
                Scheme::BackwardEuler,
                &[],
                &mut bodies,
                0.0,
            )
            .unwrap();
    }
    let p = block.momentum(&state) + bodies[0].momentum();
    let l = block.angular_momentum(&state) + bodies[0].angular_momentum();
    let e = block.energy(&state.positions).unwrap()
        + block.kinetic_energy(&state)
        + bodies[0].kinetic_energy();
    assert!(touched > 0 || bodies[0].velocity.z > -2.0, "pas de contact");
    assert!((p - p0).length() <= 1e-6 * p0.length(), "{p} contre {p0}");
    assert!((l - l0).length() <= 1e-4 * p0.length(), "{l} contre {l0}");
    assert!(e <= e0 * (1.0 + 1e-9), "{e} J contre {e0} J");
    // Le choc a fait tourner le L (moment hors centre) et l'a freiné.
    assert!(bodies[0].velocity.z > -2.0 + 0.1, "{}", bodies[0].velocity);
    assert!(bodies[0].angular_velocity.length() > 1e-3);
}

#[test]
fn a_piece_rotated_inside_the_body_equals_the_body_rotated_in_the_world() {
    let (block, state0) = solid(DVec3::new(0.4, 0.4, 0.2), (2, 2, 2), 1e6);
    let no_load = vec![DVec3::ZERO; state0.positions.len()];
    let half = DVec3::new(0.12, 0.06, 0.05);
    let turn = glam::DQuat::from_rotation_z(0.6);
    let run = |mut body: RigidBody| {
        let mut state = state0.clone();
        body.velocity = DVec3::new(0.0, 0.0, -1.0);
        let mut bodies = [body];
        for _ in 0..600 {
            block
                .step_with_bodies(
                    &mut state,
                    &no_load,
                    &[],
                    1e-4,
                    Scheme::BackwardEuler,
                    &[],
                    &mut bodies,
                    0.0,
                )
                .unwrap();
        }
        (state, bodies[0].clone())
    };
    // A : forme tournée dans le corps, orientation du corps nulle.
    let properties = Cuboid::new(half).unwrap().mass_properties().unwrap();
    let inertia = {
        let r = glam::DMat3::from_quat(turn);
        r * properties.inertia * r.transpose()
    };
    let a = RigidBody::assembly(
        vec![Piece {
            shape: Primitive::Box { half },
            offset: DVec3::ZERO,
            rotation: turn,
        }],
        inertia,
        3.0,
        DVec3::new(0.2, 0.2, 0.26),
    )
    .unwrap();
    // B : forme droite, corps tourné dans le monde.
    let mut b = RigidBody::new(Primitive::Box { half }, 3.0, DVec3::new(0.2, 0.2, 0.26)).unwrap();
    b.orientation = turn;
    let (state_a, body_a) = run(a);
    let (state_b, body_b) = run(b);
    assert!((body_a.center - body_b.center).length() <= 1e-9);
    assert!((body_a.velocity - body_b.velocity).length() <= 1e-9);
    assert!((body_a.angular_velocity - body_b.angular_velocity).length() <= 1e-9);
    for (p, q) in state_a.positions.iter().zip(&state_b.positions) {
        assert!((*p - *q).length() <= 1e-9);
    }
}

/// Générateur congruentiel déterministe, pour des cas « aléatoires » reproductibles.
fn uniform(seed: &mut u64) -> f64 {
    *seed = seed
        .wrapping_mul(6_364_136_223_846_793_005)
        .wrapping_add(1_442_695_040_888_963_407);
    (*seed >> 11) as f64 / (1u64 << 53) as f64
}

/// Un impact brutal (jusqu'à 10 m/s) sur un bloc mou avec un pas grossier faisait
/// échouer le point fixe (`couplage rigide`) ou Newton (`pas de temps`). Le pas est
/// maintenant refait en demi-pas. Cas tirés d'un balayage de 60 lancers (graine fixe) :
/// à l'origine, 6 de ceux-ci échouaient aux pas 2, 6, 14, 21, 36 et 37.
/// Depuis que le frottement est résolu avec le recul du corps (29 décembre 2026), seul le
/// cas 19 demande encore des demi-pas. Le cas 58 (16,6 kg à 8,8 m/s sur 0,19 MPa) retourne
/// un ou deux éléments pendant quelques pas : avant le 30 décembre 2026, il échouait.
#[test]
fn a_brutal_impact_is_subdivided_instead_of_failing() {
    // (indice du cas dans le balayage, pas jusqu'auquel on simule).
    let wanted = [
        (0, 12),
        (22, 16),
        (42, 24),
        (33, 31),
        (20, 47),
        (19, 19),
        (58, 40),
    ];
    let mut seed = 12345u64;
    let mut subdivided = 0;
    for case in 0..=58 {
        let young = 10f64.powf(5.0 + 3.0 * uniform(&mut seed));
        let mass = 10f64.powf(-1.0 + 2.5 * uniform(&mut seed));
        let speed = 10.0 * uniform(&mut seed);
        let angle = 3.0 * uniform(&mut seed);
        let spin = DVec3::new(
            uniform(&mut seed) - 0.5,
            uniform(&mut seed) - 0.5,
            uniform(&mut seed) - 0.5,
        ) * 20.0;
        let tilt = DQuat::from_euler(
            EulerRot::XYZ,
            uniform(&mut seed),
            uniform(&mut seed),
            uniform(&mut seed),
        );
        let sphere = uniform(&mut seed) < 0.5;
        let h = 10f64.powf(-4.0 + 1.5 * uniform(&mut seed));
        let Some(&(_, steps)) = wanted.iter().find(|(c, _)| *c == case) else {
            continue;
        };
        let (block, mut state) = solid(DVec3::new(0.4, 0.4, 0.2), (4, 4, 2), young);
        let shape = if sphere {
            Primitive::Sphere { radius: 0.08 }
        } else {
            Primitive::Box {
                half: DVec3::new(0.08, 0.06, 0.05),
            }
        };
        let mut body = RigidBody::new(shape, mass, DVec3::new(0.2, 0.2, 0.34)).unwrap();
        body.orientation = tilt;
        body.velocity = DVec3::new(speed * angle.cos() * 0.3, speed * angle.sin() * 0.3, -speed);
        body.angular_velocity = spin;
        let mut bodies = [body];
        let loads = vec![DVec3::ZERO; state.positions.len()];
        let clamp: Vec<(usize, [bool; 3])> = block
            .mesh()
            .rest()
            .iter()
            .enumerate()
            .filter(|(_, p)| p.z == 0.0)
            .map(|(i, _)| (i, [true; 3]))
            .collect();
        let mut most = 1;
        for step in 0..steps {
            bodies[0].load = DVec3::new(0.0, 0.0, -G * mass);
            let report = block
                .step_with_bodies_report(
                    &mut state,
                    &loads,
                    &clamp,
                    h,
                    Scheme::BackwardEuler,
                    &[],
                    &mut bodies,
                    0.4,
                )
                .unwrap_or_else(|e| panic!("cas {case}, pas {step} : {e:?}"));
            most = most.max(report.substeps);
        }
        assert!((1..=16).contains(&most), "cas {case} : {most} sous-pas");
        subdivided += usize::from(most > 1);
        assert!(state.positions.iter().all(|p| p.is_finite()));
        let inverted = block.inverted(&state.positions).unwrap();
        assert!(
            inverted.is_empty(),
            "cas {case} : {inverted:?} retournés à la fin"
        );
    }
    // Sans subdivision, au moins un de ces cas échoue encore (`MAX_SPLITS = 0`).
    assert!(subdivided >= 1, "aucun cas n'a eu besoin de sous-pas");
}

/// Troisième loi de Newton dans les deux schémas, par les sommets et par les faces,
/// avec et sans frottement : sans force extérieure, la quantité de mouvement totale
/// ne change pas pendant le choc. Tolérance : arrondis et arrêt de Newton, très en
/// dessous de l'impulsion échangée (environ 5 N·s).
#[test]
fn an_impact_conserves_momentum_with_both_schemes() {
    for scheme in [Scheme::BackwardEuler, Scheme::Trapezoidal] {
        for (sphere, friction) in [(true, 0.0), (true, 0.4), (false, 0.4)] {
            let (block, mut state) = solid(DVec3::new(0.4, 0.4, 0.2), (4, 4, 2), 1e6);
            let shape = if sphere {
                Primitive::Sphere { radius: 0.08 }
            } else {
                // Entre les sommets (espacés de 0,1 m) : seules les faces la touchent.
                Primitive::Box {
                    half: DVec3::new(0.03, 0.03, 0.08),
                }
            };
            let mut ball = RigidBody::new(shape, 5.0, DVec3::new(0.25, 0.25, 0.2805)).unwrap();
            ball.velocity = DVec3::new(0.2, 0.0, -1.0);
            let before = ball.momentum();
            let mut bodies = [ball];
            let loads = vec![DVec3::ZERO; state.positions.len()];
            let total = block.momentum(&state) + before;
            let energy = |state: &State, body: &RigidBody| {
                block.energy(&state.positions).unwrap()
                    + block.kinetic_energy(state)
                    + body.kinetic_energy()
            };
            let start = energy(&state, &bodies[0]);
            let (mut lost, mut exchanged) = (0.0_f64, 0.0_f64);
            for _ in 0..100 {
                block
                    .step_with_bodies(
                        &mut state,
                        &loads,
                        &[],
                        5e-4,
                        scheme,
                        &[],
                        &mut bodies,
                        friction,
                    )
                    .unwrap();
                let now = block.momentum(&state) + bodies[0].momentum();
                lost = lost.max((now - total).length());
                exchanged = exchanged.max((bodies[0].momentum() - before).length());
                let gained = energy(&state, &bodies[0]) / start - 1.0;
                assert!(gained <= 1e-9, "énergie créée : {gained}, {scheme:?}");
            }
            let case = format!("{scheme:?}, sphère {sphere}, frottement {friction}");
            assert!(exchanged > 1.0, "{case} : choc absent ({exchanged} N·s)");
            assert!(lost <= 1e-6 * exchanged, "{case} : {lost} N·s perdus");
        }
    }
}

/// Une boîte au repos sur une colonne sans poids propre : la base encastrée porte
/// exactement le poids de la boîte, et l'enfoncement est celui d'une barre
/// comprimée, quel que soit le schéma.
#[test]
fn a_resting_box_weighs_the_same_with_both_schemes() {
    let (mass, young, length) = (20.0, 1e6, 0.4);
    let mut sunk = Vec::new();
    for scheme in [Scheme::BackwardEuler, Scheme::Trapezoidal] {
        let (column, mut state) = solid(DVec3::new(0.2, 0.2, length), (2, 2, 4), young);
        let column = column.with_damping(5.0, 5e-3).unwrap();
        let shape = Primitive::Box {
            half: DVec3::new(0.15, 0.15, 0.05),
        };
        let mut body = RigidBody::new(shape, mass, DVec3::new(0.1, 0.1, length + 0.05)).unwrap();
        body.load = DVec3::Z * -G * mass;
        let mut bodies = [body];
        let base: Vec<(usize, [bool; 3])> = (0..state.positions.len())
            .filter(|&i| state.positions[i].z == 0.0)
            .map(|i| (i, [true; 3]))
            .collect();
        let loads = vec![DVec3::ZERO; state.positions.len()];
        for _ in 0..200 {
            column
                .step_with_bodies(
                    &mut state,
                    &loads,
                    &base,
                    4e-3,
                    scheme,
                    &[],
                    &mut bodies,
                    0.5,
                )
                .unwrap();
        }
        let forces = column.forces(&state.positions).unwrap();
        let carried = -base.iter().map(|(i, _)| forces[*i].z).sum::<f64>();
        assert!(
            (carried - mass * G).abs() <= 1e-3 * mass * G,
            "{scheme:?} : {carried} N portés pour {} N",
            mass * G
        );
        sunk.push(length + 0.05 - bodies[0].center.z);
    }
    let expected = mass * G * length / (young * 0.04);
    assert!((sunk[0] - sunk[1]).abs() <= 1e-3 * expected, "{sunk:?} m");
    assert!((sunk[0] - expected).abs() <= 0.1 * expected, "{sunk:?} m");
}

/// Le terme gyroscopique (`ω = I(q')⁻¹ L'`) n'avait été éprouvé qu'en vol libre. Un pavé
/// de proportions quelconques lancé en rotation rapide (`|ω| ≈ 30 rad/s`, soit `0,3°`
/// par pas) frappe un bloc : quantité de mouvement et moment cinétique du système
/// (bloc + corps) se conservent, et l'énergie ne croît pas.
#[test]
fn a_fast_spinning_box_hitting_a_block_conserves_both_momenta() {
    let (block, mut state) = solid(DVec3::new(0.3, 0.3, 0.2), (3, 3, 2), 1e6);
    let no_load = vec![DVec3::ZERO; state.positions.len()];
    let shape = Primitive::Box {
        half: DVec3::new(0.1, 0.06, 0.04),
    };
    let mut body = RigidBody::new(shape, 5.0, DVec3::new(0.15, 0.15, 0.36)).unwrap();
    body.velocity = DVec3::new(0.3, -0.2, -2.0);
    body.angular_velocity = DVec3::new(10.0, 25.0, 15.0);
    let mut bodies = [body];
    let p0 = block.momentum(&state) + bodies[0].momentum();
    let l0 = block.angular_momentum(&state) + bodies[0].angular_momentum();
    let e0 = block.energy(&state.positions).unwrap()
        + block.kinetic_energy(&state)
        + bodies[0].kinetic_energy();
    for _ in 0..2500 {
        block
            .step_with_bodies(
                &mut state,
                &no_load,
                &[],
                1e-4,
                Scheme::BackwardEuler,
                &[],
                &mut bodies,
                0.0,
            )
            .unwrap();
    }
    // Le bloc a reçu de l'impulsion : le pavé l'a bien frappé.
    assert!(
        block.momentum(&state).length() > 0.1 * p0.length(),
        "le pavé n'a pas frappé le bloc"
    );
    let p = block.momentum(&state) + bodies[0].momentum();
    let l = block.angular_momentum(&state) + bodies[0].angular_momentum();
    let e = block.energy(&state.positions).unwrap()
        + block.kinetic_energy(&state)
        + bodies[0].kinetic_energy();
    assert!((p - p0).length() <= 1e-6 * p0.length(), "{p} contre {p0}");
    assert!((l - l0).length() <= 1e-3 * l0.length(), "{l} contre {l0}");
    assert!(e <= e0 * (1.0 + 1e-9), "{e} J contre {e0} J");
}

/// Bloc d'acier de 4 kg lâché sur une barre d'acier encastrée (`E = 210 GPa`) :
/// le couplage d'un contact aussi raide échouait (`NotConverged("couplage
/// rigide")` vers le 60e pas, 1 à 53 s par pas, mesuré le 23 décembre 2026) tant
/// que les systèmes de Newton étaient résolus par gradient conjugué. Avec la
/// factorisation directe, chaque pas aboutit et le bloc se pose. Long (~10 à 20 s).
///
/// Le frottement est résolu avec le recul du bloc (29 décembre 2026) : résolu contre un bloc
/// de vitesse donnée, il faisait échouer le choc, et le bloc posé glissait de plus en plus
/// vite (`9e-3 m/s` au pas 120) malgré `μ = 0,5`.
#[test]
#[ignore = "long : ~8 s en release"]
fn a_steel_block_dropped_on_a_steel_bar_comes_to_rest_on_it() {
    let mesh = TetMesh::block(DVec3::new(2.0, 0.03, 0.03), (20, 2, 2)).unwrap();
    let bar = Solid::new(mesh, Material::new(210e9, 0.3, 7800.0).unwrap());
    let mut state = bar.rest_state();
    let fixed: Vec<(usize, [bool; 3])> = (0..state.positions.len())
        .filter(|&i| state.positions[i].x.abs() < 1e-12)
        .map(|i| (i, [true; 3]))
        .collect();
    let weights: Vec<DVec3> = bar.masses().iter().map(|m| DVec3::Z * (-G * m)).collect();
    let side = 0.08;
    let mass = 7800.0 * side * side * side;
    let start = DVec3::new(1.5, 0.015, 0.03 + side / 2.0 + 0.2);
    let mut block = RigidBody::new(
        Primitive::Box {
            half: DVec3::splat(side / 2.0),
        },
        mass,
        start,
    )
    .unwrap();
    block.load = DVec3::Z * (-G * mass);
    let mut bodies = [block];
    let mut touched = false;
    for _ in 0..120 {
        let report = bar
            .step_with_bodies_report(
                &mut state,
                &weights,
                &fixed,
                1.0 / 120.0,
                Scheme::BackwardEuler,
                &[],
                &mut bodies,
                0.5,
            )
            .unwrap();
        touched |= report.touching > 0;
    }
    assert!(touched);
    let block = &bodies[0];
    // Posé : immobile verticalement, sa face basse sur le dessus de la barre
    // fléchie (sous sa hauteur de repos, de moins d'un centimètre), et il n'a pas glissé.
    assert!(block.velocity.z.abs() <= 1e-3, "{}", block.velocity);
    assert!(block.velocity.length() <= 3e-3, "{}", block.velocity);
    assert!((block.center.x - 1.5).abs() <= 1e-3, "{}", block.center);
    let bottom = block.center.z - side / 2.0;
    let top = state
        .positions
        .iter()
        .filter(|p| (p.x - 1.5).abs() <= 0.05)
        .map(|p| p.z)
        .fold(f64::MIN, f64::max);
    assert!((bottom - top).abs() <= 1e-3, "{bottom} contre {top}");
    assert!(top < 0.03 && top > 0.02, "dessus de la barre {top}");
}

/// Mesure (ignorée) : le poids porté converge-t-il avec le frottement dans la résolution ?
#[test]
#[ignore = "sonde temporaire"]
fn probe_resting_box_settling() {
    let (mass, young, length) = (20.0, 1e6, 0.4);
    for (kind, friction) in [("kuhn", 0.0), ("kuhn", 0.5), ("symétrique", 0.0)] {
        let (column, mut state) = if kind == "kuhn" {
            solid(DVec3::new(0.2, 0.2, length), (2, 2, 4), young)
        } else {
            let mesh = TetMesh::symmetric_block(DVec3::new(0.2, 0.2, length), (2, 2, 4)).unwrap();
            let solid = Solid::new(mesh, Material::new(young, 0.3, 1000.0).unwrap());
            let state = solid.rest_state();
            (solid, state)
        };
        let column = column.with_damping(5.0, 5e-3).unwrap();
        let shape = Primitive::Box {
            half: DVec3::new(0.15, 0.15, 0.05),
        };
        let mut body = RigidBody::new(shape, mass, DVec3::new(0.1, 0.1, length + 0.05)).unwrap();
        body.load = DVec3::Z * -G * mass;
        let mut bodies = [body];
        let base: Vec<(usize, [bool; 3])> = (0..state.positions.len())
            .filter(|&i| state.positions[i].z == 0.0)
            .map(|i| (i, [true; 3]))
            .collect();
        let loads = vec![DVec3::ZERO; state.positions.len()];
        for step in 1..=1000 {
            column
                .step_with_bodies(
                    &mut state,
                    &loads,
                    &base,
                    4e-3,
                    Scheme::BackwardEuler,
                    &[],
                    &mut bodies,
                    friction,
                )
                .unwrap();
            if [50, 100, 200, 400, 600, 800, 1000].contains(&step) {
                let forces = column.forces(&state.positions).unwrap();
                let carried = -base.iter().map(|(i, _)| forces[*i].z).sum::<f64>();
                eprintln!(
                    "REPOS {kind} mu {friction} pas {step} : porté {carried:.3} N, vz {:.2e}, centre ({:.5}, {:.5}), v ({:.2e}, {:.2e})",
                    bodies[0].velocity.z,
                    bodies[0].center.x,
                    bodies[0].center.y,
                    bodies[0].velocity.x,
                    bodies[0].velocity.y
                );
            }
        }
    }
}
