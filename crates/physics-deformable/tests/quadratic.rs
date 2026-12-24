//! Tétraèdres quadratiques : cas « Solides déformables, flexion » de
//! `.agents/validation/reference-cases.md`.

use glam::{DQuat, DVec3};
use physics_deformable::{Material, Scheme, Solid, TetMesh};

/// Poutre d'acier encastrée en `x = 0`, `2 m × 3 cm × 3 cm`.
const LENGTH: f64 = 2.0;
const SIDE: f64 = 0.03;
const YOUNG: f64 = 210e9;
const POISSON: f64 = 0.3;

fn beam(divisions: (usize, usize, usize), quadratic: bool) -> Solid {
    let mesh = TetMesh::block(DVec3::new(LENGTH, SIDE, SIDE), divisions).unwrap();
    let material = Material::new(YOUNG, POISSON, 7800.0).unwrap();
    if quadratic {
        Solid::quadratic(mesh, material).unwrap()
    } else {
        Solid::new(mesh, material)
    }
}

/// Flèche du bout libre sous une charge `force` (N) répartie sur ses nœuds.
fn tip_deflection(solid: &Solid, force: f64) -> f64 {
    let rest = solid.rest();
    let fixed: Vec<(usize, [bool; 3])> = (0..rest.len())
        .filter(|&i| rest[i].x.abs() < 1e-12)
        .map(|i| (i, [true; 3]))
        .collect();
    let tip: Vec<usize> = (0..rest.len())
        .filter(|&i| (rest[i].x - LENGTH).abs() < 1e-12)
        .collect();
    let mut loads = vec![DVec3::ZERO; rest.len()];
    for &i in &tip {
        loads[i].z = -force / tip.len() as f64;
    }
    let x = solid.solve_static(&loads, &fixed).unwrap();
    tip.iter().map(|&i| rest[i].z - x[i].z).sum::<f64>() / tip.len() as f64
}

/// Théorie des poutres (Timoshenko) : `P L³ / (3 E I) + P L / (κ G A)`.
fn beam_theory(force: f64) -> f64 {
    let inertia = SIDE.powi(4) / 12.0;
    let shear = YOUNG / (2.0 * (1.0 + POISSON));
    force * LENGTH.powi(3) / (3.0 * YOUNG * inertia)
        + force * LENGTH / (5.0 / 6.0 * shear * SIDE * SIDE)
}

/// Avec deux éléments dans l'épaisseur, les tétraèdres linéaires sont bien trop
/// raides en flexion ; les quadratiques, sur le même maillage, retrouvent la
/// théorie des poutres. L'encastrement complet gêne la contraction latérale au
/// pied : un peu plus raide que la théorie.
#[test]
fn quadratic_tetrahedra_bend_like_beam_theory() {
    let force = 10.0;
    let expected = beam_theory(force);
    let linear = tip_deflection(&beam((20, 2, 2), false), force);
    let quadratic = tip_deflection(&beam((20, 2, 2), true), force);
    let coarse = tip_deflection(&beam((10, 1, 1), true), force);
    assert!(
        linear < 0.35 * expected,
        "linéaires : {linear} contre {expected}"
    );
    assert!(
        (quadratic - expected).abs() <= 0.03 * expected,
        "quadratiques : {quadratic} contre {expected}"
    );
    assert!(
        (coarse - expected).abs() <= 0.06 * expected,
        "quadratiques, un élément dans l'épaisseur : {coarse} contre {expected}"
    );
}

/// Forces = −gradient de l'énergie (différences finies centrées), sur une
/// déformation quelconque.
#[test]
fn quadratic_forces_are_minus_the_energy_gradient() {
    let mesh = TetMesh::block(DVec3::new(1.0, 0.4, 0.3), (2, 1, 1)).unwrap();
    let solid = Solid::quadratic(mesh, Material::new(1e6, 0.3, 1000.0).unwrap()).unwrap();
    let x: Vec<DVec3> = solid
        .rest()
        .iter()
        .enumerate()
        .map(|(k, p)| {
            *p + DVec3::new(
                (k as f64).sin(),
                (2.0 * k as f64).cos(),
                0.3 * (k as f64).sin(),
            ) * 0.02
        })
        .collect();
    let forces = solid.forces(&x).unwrap();
    let scale = forces.iter().map(|f| f.length()).fold(0.0, f64::max);
    let h = 1e-6;
    for node in [0, 3, solid.rest().len() - 1, solid.rest().len() / 2] {
        for axis in 0..3 {
            let (mut plus, mut minus) = (x.clone(), x.clone());
            plus[node][axis] += h;
            minus[node][axis] -= h;
            let slope = (solid.energy(&plus).unwrap() - solid.energy(&minus).unwrap()) / (2.0 * h);
            assert!(
                (forces[node][axis] + slope).abs() <= 1e-5 * scale,
                "nœud {node}, axe {axis} : {} contre {}",
                forces[node][axis],
                -slope
            );
        }
    }
}

/// Un mouvement rigide (rotation et translation) ne crée ni énergie ni force.
#[test]
fn a_rigid_motion_costs_nothing() {
    let mesh = TetMesh::block(DVec3::new(1.0, 0.4, 0.3), (2, 2, 1)).unwrap();
    let solid = Solid::quadratic(mesh, Material::new(1e6, 0.3, 1000.0).unwrap()).unwrap();
    let turn = DQuat::from_axis_angle(DVec3::new(1.0, 2.0, -0.5).normalize(), 1.1);
    let x: Vec<DVec3> = solid
        .rest()
        .iter()
        .map(|p| turn * *p + DVec3::new(3.0, -1.0, 2.0))
        .collect();
    assert!(solid.energy(&x).unwrap().abs() <= 1e-9);
    let worst = solid
        .forces(&x)
        .unwrap()
        .iter()
        .map(|f| f.length())
        .fold(0.0, f64::max);
    assert!(worst <= 1e-6, "force {worst}");
}

/// Un corps libre garde sa quantité de mouvement et son moment cinétique ;
/// les trapèzes gardent son énergie (vibration élastique).
#[test]
fn a_free_quadratic_body_keeps_its_momentum_and_energy() {
    let mesh = TetMesh::block(DVec3::new(0.6, 0.2, 0.2), (3, 1, 1)).unwrap();
    let solid = Solid::quadratic(mesh, Material::new(1e6, 0.3, 1000.0).unwrap()).unwrap();
    let mut state = solid.rest_state();
    for (v, p) in state.velocities.iter_mut().zip(solid.rest()) {
        *v = DVec3::new(0.1, 0.0, 0.0)
            + DVec3::new(0.0, 0.0, 2.0).cross(*p)
            + DVec3::Z * (3.0 * p.x * p.x);
    }
    let loads = vec![DVec3::ZERO; state.positions.len()];
    let (p0, l0) = (solid.momentum(&state), solid.angular_momentum(&state));
    let e0 = solid.kinetic_energy(&state) + solid.energy(&state.positions).unwrap();
    for _ in 0..100 {
        solid
            .step(&mut state, &loads, &[], 1e-3, Scheme::Trapezoidal)
            .unwrap();
    }
    let (p, l) = (solid.momentum(&state), solid.angular_momentum(&state));
    let e = solid.kinetic_energy(&state) + solid.energy(&state.positions).unwrap();
    assert!(
        (p - p0).length() <= 1e-9 * p0.length().max(1.0),
        "{p} contre {p0}"
    );
    // Les trapèzes ne conservent pas exactement le moment cinétique sous des
    // forces non linéaires : sur ce corps très déformé, dérive de `2,3e-6` en
    // quadratique et `5,1e-6` en linéaire (mesuré le 24 décembre 2026).
    assert!((l - l0).length() <= 1e-5 * l0.length(), "{l} contre {l0}");
    assert!((e - e0).abs() <= 1e-3 * e0, "{e} J contre {e0} J");
}

/// Les contacts passent par la subdivision linéaire, sur les mêmes nœuds : un
/// bloc quadratique lâché sur le sol s'y pose sans le traverser.
#[test]
fn a_quadratic_block_rests_on_the_ground() {
    use physics_deformable::Obstacle;
    let mesh = TetMesh::block(DVec3::splat(0.2), (2, 2, 2)).unwrap();
    let solid = Solid::quadratic(mesh, Material::new(1e7, 0.3, 1000.0).unwrap()).unwrap();
    let mut state = solid.rest_state();
    for p in &mut state.positions {
        p.z += 0.01;
    }
    let weights: Vec<DVec3> = solid
        .masses()
        .iter()
        .map(|m| DVec3::Z * (-9.81 * m))
        .collect();
    let ground = [Obstacle::Plane {
        point: DVec3::ZERO,
        normal: DVec3::Z,
    }];
    for _ in 0..240 {
        solid
            .step_with_contacts(
                &mut state,
                &weights,
                &[],
                1.0 / 240.0,
                Scheme::BackwardEuler,
                &ground,
                0.5,
            )
            .unwrap();
    }
    let lowest = state.positions.iter().map(|p| p.z).fold(f64::MAX, f64::min);
    let fastest = state
        .velocities
        .iter()
        .map(|v| v.length())
        .fold(0.0, f64::max);
    assert!((-1e-6..=1e-4).contains(&lowest), "plus bas {lowest}");
    assert!(fastest <= 1e-3, "vitesse {fastest}");
}

/// Mesure (ignorée) : pourquoi le quadratique est-il bien plus lent ? Coût d'une
/// évaluation des forces (proxy du produit `K δ`), d'un pas d'Euler implicite et d'une
/// résolution statique, linéaire contre quadratique, sur le même maillage.
#[test]
#[ignore = "sonde"]
fn probe_quadratic_cost() {
    use std::time::Instant;
    let div: usize = std::env::var("DIV").map_or(12, |v| v.parse().unwrap());
    for quadratic in [false, true] {
        let mesh = TetMesh::block(DVec3::new(0.12, 0.12, 0.06), (div, div, div / 2)).unwrap();
        let material = Material::new(1e6, 0.3, 1000.0).unwrap();
        let solid = if quadratic {
            Solid::quadratic(mesh, material).unwrap()
        } else {
            Solid::new(mesh, material)
        };
        let n = solid.rest().len();
        let x: Vec<DVec3> = solid
            .rest()
            .iter()
            .enumerate()
            .map(|(k, p)| *p + DVec3::new((k as f64).sin(), 0.0, 0.0) * 1e-4)
            .collect();
        let start = Instant::now();
        for _ in 0..20 {
            solid.forces(&x).unwrap();
        }
        let forces = start.elapsed().as_secs_f64() / 20.0;
        let fixed: Vec<(usize, [bool; 3])> = (0..n)
            .filter(|&i| solid.rest()[i].z < 1e-9)
            .map(|i| (i, [true; 3]))
            .collect();
        let loads: Vec<DVec3> = solid
            .masses()
            .iter()
            .map(|m| DVec3::new(0.0, 0.0, -9.81 * m))
            .collect();
        let start = Instant::now();
        solid.solve_static(&loads, &fixed).unwrap();
        let statics = start.elapsed().as_secs_f64();
        let mut state = solid.rest_state();
        let start = Instant::now();
        solid
            .step(&mut state, &loads, &fixed, 1e-2, Scheme::BackwardEuler)
            .unwrap();
        let step = start.elapsed().as_secs_f64();
        eprintln!(
            "COUT quadratique={quadratic} noeuds={n} forces={:.2e} s  statique={statics:.2e} s  pas={step:.2e} s  (statique/forces = {:.0})",
            forces,
            statics / forces
        );
    }
}
