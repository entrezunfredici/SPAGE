//! Cas « Solides déformables » de `.agents/validation/reference-cases.md`.

use glam::{DQuat, DVec3};
use physics_deformable::{Material, Solid, TetMesh};

/// Déplacement pseudo-aléatoire, reproductible, d'amplitude `amplitude` (m).
fn wobble(index: usize, amplitude: f64) -> DVec3 {
    let h = |seed: u64| {
        let mut v = (index as u64 + 1).wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ seed;
        v ^= v >> 29;
        v = v.wrapping_mul(0xBF58_476D_1CE4_E5B9);
        v ^= v >> 32;
        (v % 2_000_001) as f64 / 1_000_000.0 - 1.0
    };
    amplitude * DVec3::new(h(1), h(2), h(3))
}

fn block() -> Solid {
    let mesh = TetMesh::block(DVec3::new(1.0, 0.5, 0.4), (4, 2, 2)).unwrap();
    Solid::new(mesh, Material::new(1e6, 0.3, 1000.0).unwrap())
}

fn deformed(solid: &Solid, amplitude: f64) -> Vec<DVec3> {
    solid
        .mesh()
        .rest()
        .iter()
        .enumerate()
        .map(|(i, p)| *p + wobble(i, amplitude))
        .collect()
}

#[test]
fn the_mass_and_volume_follow_the_geometry() {
    let solid = block();
    assert!((solid.volume() - 0.2).abs() <= 1e-14);
    assert!((solid.mass() - 200.0).abs() <= 1e-11);
}

#[test]
fn a_rigid_motion_costs_no_energy_and_creates_no_force() {
    let solid = block();
    let turn = DQuat::from_axis_angle(DVec3::new(1.0, -2.0, 0.5).normalize(), 2.1);
    let shift = DVec3::new(3.0, -1.0, 0.7);
    let moved: Vec<DVec3> = solid
        .mesh()
        .rest()
        .iter()
        .map(|p| turn * *p + shift)
        .collect();
    assert!(solid.energy(&moved).unwrap() <= 1e-9);
    // Échelle des forces : E × (arête)².
    let scale = 1e6 * 0.25;
    let worst = solid
        .forces(&moved)
        .unwrap()
        .iter()
        .map(|f| f.length())
        .fold(0.0, f64::max);
    assert!(worst <= 1e-12 * scale, "force parasite {worst} N");
}

#[test]
fn the_energy_does_not_depend_on_the_orientation_and_the_forces_turn_with_it() {
    let solid = block();
    let x = deformed(&solid, 0.03);
    let turn = DQuat::from_axis_angle(DVec3::new(0.3, 1.0, -0.4).normalize(), 1.3);
    let turned: Vec<DVec3> = x.iter().map(|p| turn * *p).collect();
    let (e1, e2) = (solid.energy(&x).unwrap(), solid.energy(&turned).unwrap());
    assert!(e1 > 0.0);
    assert!((e1 - e2).abs() <= 1e-11 * e1, "{e1} contre {e2}");
    let (f1, f2) = (solid.forces(&x).unwrap(), solid.forces(&turned).unwrap());
    let scale = f1.iter().map(|f| f.length()).fold(0.0, f64::max);
    for (a, b) in f1.iter().zip(&f2) {
        assert!((turn * *a - *b).length() <= 1e-10 * scale);
    }
}

#[test]
fn internal_forces_conserve_momentum_and_angular_momentum() {
    let solid = block();
    let x = deformed(&solid, 0.05);
    let forces = solid.forces(&x).unwrap();
    let scale = forces.iter().map(|f| f.length()).fold(0.0, f64::max);
    let total: DVec3 = forces.iter().sum();
    let torque: DVec3 = x.iter().zip(&forces).map(|(p, f)| p.cross(*f)).sum();
    assert!(total.length() <= 1e-12 * scale, "{total}");
    assert!(torque.length() <= 1e-12 * scale, "{torque}");
}

#[test]
fn the_forces_are_minus_the_gradient_of_the_energy() {
    let solid = block();
    let x = deformed(&solid, 0.04);
    let forces = solid.forces(&x).unwrap();
    let scale = forces.iter().map(|f| f.length()).fold(0.0, f64::max);
    let step = 1e-6;
    let mut worst = 0.0_f64;
    for node in [0, 7, 19, 30] {
        for axis in 0..3 {
            let (mut up, mut down) = (x.clone(), x.clone());
            up[node][axis] += step;
            down[node][axis] -= step;
            let slope = (solid.energy(&up).unwrap() - solid.energy(&down).unwrap()) / (2.0 * step);
            worst = worst.max((-slope - forces[node][axis]).abs());
        }
    }
    assert!(worst <= 1e-7 * scale, "écart {worst} N pour {scale} N");
}

/// Charges consistantes d'une traction `sigma` (Pa) sur la face `x = length`.
fn traction(solid: &Solid, length: f64, sigma: f64) -> Vec<DVec3> {
    let rest = solid.mesh().rest();
    let mut loads = vec![DVec3::ZERO; rest.len()];
    for tet in solid.mesh().tets() {
        for skip in 0..4 {
            let face: Vec<usize> = (0..4).filter(|&i| i != skip).map(|i| tet[i]).collect();
            if face.iter().all(|&n| (rest[n].x - length).abs() <= 1e-12) {
                let area = (rest[face[1]] - rest[face[0]])
                    .cross(rest[face[2]] - rest[face[0]])
                    .length()
                    / 2.0;
                for &n in &face {
                    loads[n].x += sigma * area / 3.0;
                }
            }
        }
    }
    loads
}

/// Barre en traction : `u_x = σ L / E` et contraction latérale `−ν σ / E`.
fn tension(young: f64, sigma: f64) -> f64 {
    let size = DVec3::new(1.0, 0.2, 0.2);
    let mesh = TetMesh::block(size, (6, 2, 2)).unwrap();
    let solid = Solid::new(mesh, Material::new(young, 0.3, 7800.0).unwrap());
    let rest = solid.mesh().rest().to_vec();
    let loads = traction(&solid, size.x, sigma);
    // Appui : face `x = 0` bloquée en `x`, plus trois blocages contre les
    // mouvements rigides compatibles avec la solution exacte.
    let mut fixed: Vec<(usize, [bool; 3])> = Vec::new();
    for (i, p) in rest.iter().enumerate() {
        if p.x == 0.0 {
            let (y0, z0) = (p.y == 0.0, p.z == 0.0);
            let mask = match (y0, z0) {
                (true, true) => [true, true, true],
                (false, true) => [true, false, true],
                (true, false) => [true, true, false],
                (false, false) => [true, false, false],
            };
            fixed.push((i, mask));
        }
    }
    let x = solid.solve_static(&loads, &fixed).unwrap();
    let strain = sigma / young;
    let mut worst = 0.0_f64;
    for (p, q) in rest.iter().zip(&x) {
        let exact = DVec3::new(strain * p.x, -0.3 * strain * p.y, -0.3 * strain * p.z);
        worst = worst.max((*q - *p - exact).length());
    }
    worst / (strain * size.x)
}

#[test]
fn a_bar_in_tension_stretches_and_contracts_like_hooke_says() {
    // Petite déformation (5e-6) et grande (10 %) : le champ linéaire est exact
    // pour des tétraèdres linéaires et ce modèle quand les axes principaux sont
    // ceux de la barre.
    assert!(tension(210e9, 1e6) <= 1e-8);
    assert!(tension(1e6, 1e5) <= 1e-8);
}

#[test]
fn invalid_inputs_are_refused() {
    let solid = block();
    let n = solid.mesh().rest().len();
    assert!(solid.energy(&[DVec3::ZERO]).is_err());
    assert!(solid.solve_static(&vec![DVec3::ZERO; n - 1], &[]).is_err());
    assert!(
        solid
            .solve_static(&vec![DVec3::X; n], &[(n, [true; 3])])
            .is_err()
    );
    // Sans blocage, la rigidité est singulière : le calcul échoue, il ne ment pas.
    assert!(solid.solve_static(&vec![DVec3::X; n], &[]).is_err());
}

/// Un sommet qui traverse son élément le retourne : l'énergie reste continue, la force
/// reste l'opposé de son gradient et ramène le sommet du bon côté. Tolérance : différences
/// centrées de pas `1e-6 m`, erreur relative sous `1e-6`.
#[test]
fn an_inverted_element_is_pushed_back() {
    let mesh = TetMesh::new(
        vec![DVec3::ZERO, DVec3::X, DVec3::Y, DVec3::Z],
        vec![[0, 1, 2, 3]],
    )
    .unwrap();
    let solid = Solid::new(mesh, Material::new(1e6, 0.3, 1000.0).unwrap());
    let at = |z: f64| {
        let mut x = solid.mesh().rest().to_vec();
        x[3] = DVec3::new(0.05, -0.03, z);
        x
    };
    let mut before = solid.energy(&at(0.6)).unwrap();
    for k in 1..=90 {
        let z = 0.6 - 0.01 * f64::from(k) - 0.003;
        let x = at(z);
        assert_eq!(solid.inverted(&x).unwrap().len(), usize::from(z < 0.0));
        let energy = solid.energy(&x).unwrap();
        // La force ne dépasse pas 5e5 N : pas de saut en passant par le plat.
        assert!(
            (energy - before).abs() <= 1e4,
            "z = {z} : {before} -> {energy} J"
        );
        before = energy;
        let forces = solid.forces(&x).unwrap();
        assert!(forces[3].z > 0.0, "z = {z} : {:?}", forces[3]);
        for axis in 0..3 {
            let moved = |step: f64| {
                let mut x = x.clone();
                x[3][axis] += step;
                solid.energy(&x).unwrap()
            };
            let slope = (moved(1e-6) - moved(-1e-6)) / 2e-6;
            let error = (forces[3][axis] + slope).abs() / forces[3].length();
            assert!(error <= 1e-6, "z = {z}, axe {axis} : {error:e}");
        }
    }
}

/// Charge consistante `total` (N) répartie sur la face `x = length`, selon `-z`.
fn tip_load(solid: &Solid, length: f64, total: f64) -> Vec<DVec3> {
    let unit = traction(solid, length, 1.0);
    let sum: f64 = unit.iter().map(|f| f.x).sum();
    unit.iter()
        .map(|f| DVec3::new(0.0, 0.0, -total * f.x / sum))
        .collect()
}

/// Flèche en bout (m, positive vers le bas) d'une poutre `L × b × b` encastrée en
/// `x = 0`, maillée `(n, m, m)`, et la valeur d'Euler-Bernoulli.
fn cantilever(n: usize, m: usize) -> (f64, f64, f64) {
    let (length, side, young, nu, force) = (1.0, 0.1, 1e9, 0.3, 100.0);
    let mesh = TetMesh::block(DVec3::new(length, side, side), (n, m, m)).unwrap();
    let solid = Solid::new(mesh, Material::new(young, nu, 1000.0).unwrap());
    let rest = solid.mesh().rest().to_vec();
    let fixed: Vec<(usize, [bool; 3])> = rest
        .iter()
        .enumerate()
        .filter(|(_, p)| p.x == 0.0)
        .map(|(i, _)| (i, [true; 3]))
        .collect();
    let loads = tip_load(&solid, length, force);
    let x = solid.solve_static(&loads, &fixed).unwrap();
    // Flèche moyenne des sommets de la face chargée.
    let tip: Vec<f64> = rest
        .iter()
        .zip(&x)
        .filter(|(p, _)| p.x == length)
        .map(|(p, q)| p.z - q.z)
        .collect();
    let deflection = tip.iter().sum::<f64>() / tip.len() as f64;
    let inertia = side.powi(4) / 12.0;
    let bernoulli = force * length.powi(3) / (3.0 * young * inertia);
    let shear = force * length / ((5.0 / 6.0) * young / (2.0 * (1.0 + nu)) * side * side);
    (deflection, bernoulli, bernoulli + shear)
}

/// Flèche relative à Timoshenko (cisaillement compris, `κ = 5/6`).
fn ratio(n: usize, m: usize) -> f64 {
    let (deflection, _, timoshenko) = cantilever(n, m);
    deflection / timoshenko
}

#[test]
fn the_cantilever_deflection_converges_from_below_to_the_beam_theory() {
    // Les tétraèdres linéaires raidissent la flexion (verrouillage) : la flèche
    // approche la théorie par le bas quand on affine. Mesuré : 0.219, 0.504, 0.684.
    let ratios: Vec<f64> = [(10, 1), (20, 2), (30, 3)]
        .iter()
        .map(|&(n, m)| ratio(n, m))
        .collect();
    assert!(ratios.windows(2).all(|w| w[0] < w[1]), "{ratios:?}");
    assert!(ratios.iter().all(|&r| r < 1.0), "{ratios:?}");
    assert!(ratios[2] >= 0.65, "{ratios:?}");
}

/// Long : `cargo test --release -p physics-deformable -- --ignored`.
#[test]
#[ignore = "long : à lancer avec --release"]
fn the_cantilever_converges_at_better_than_first_order() {
    // Mesuré (flèche / Timoshenko) : m = 4 → 0.787, 6 → 0.887, 8 → 0.930, 12 → 0.963.
    let (coarse, fine) = (1.0 - ratio(40, 4), 1.0 - ratio(80, 8));
    let order = (coarse / fine).log2();
    assert!(order >= 1.4, "ordre mesuré {order}");
    assert!(ratio(80, 8) >= 0.92);
}

/// Mesure (ignorée) : un bloc posé sur un sol sans frottement (base libre en `x` et `y`,
/// bloquée en `z` seulement ; un point bloqué en `x` et `y` contre les mouvements rigides)
/// et chargé uniformément par le haut dérive-t-il sur le côté ? Par symétrie du bloc et de la
/// charge, le centre de la face du haut ne doit pas bouger en `x` et `y`.
#[test]
#[ignore = "sonde"]
fn probe_lateral_drift() {
    for (kind, divisions) in [2usize, 4, 6, 8]
        .into_iter()
        .flat_map(|d| [("kuhn", d), ("symétrique", d)])
    {
        let size = DVec3::new(0.2, 0.2, 0.1);
        let cells = (divisions, divisions, divisions / 2);
        let mesh = if kind == "kuhn" {
            TetMesh::block(size, cells).unwrap()
        } else {
            TetMesh::symmetric_block(size, cells).unwrap()
        };
        let solid = Solid::new(mesh, Material::new(1e6, 0.3, 1000.0).unwrap());
        let rest = solid.rest().to_vec();
        let mut fixed: Vec<(usize, [bool; 3])> = (0..rest.len())
            .filter(|&i| rest[i].z < 1e-12)
            .map(|i| (i, [false, false, true]))
            .collect();
        // Contre le mouvement rigide horizontal : le sommet central de la base est
        // aussi bloqué en x et y (position symétrique, aucun effet par symétrie).
        let centre = (0..rest.len())
            .filter(|&i| rest[i].z < 1e-12)
            .min_by(|&a, &b| {
                let d = |i: usize| (rest[i].x - 0.1).hypot(rest[i].y - 0.1);
                d(a).total_cmp(&d(b))
            })
            .unwrap();
        // Rotation autour de la verticale : un sommet de l'axe `y = 0,1` au bord `x = 0,2`
        // est bloqué en `y` (par symétrie son déplacement en `y` est nul).
        let edge = (0..rest.len())
            .find(|&i| {
                rest[i].z < 1e-12
                    && (rest[i].x - 0.2).abs() < 1e-12
                    && (rest[i].y - 0.1).abs() < 1e-12
            })
            .unwrap();
        for entry in &mut fixed {
            if entry.0 == centre {
                entry.1 = [true, true, true];
            }
            if entry.0 == edge {
                entry.1 = [false, true, true];
            }
        }
        let top: Vec<usize> = (0..rest.len())
            .filter(|&i| (rest[i].z - 0.1).abs() < 1e-12)
            .collect();
        let mut loads = vec![DVec3::ZERO; rest.len()];
        for &i in &top {
            loads[i].z = -100.0 / top.len() as f64;
        }
        let x = solid.solve_static(&loads, &fixed).unwrap();
        let mean =
            |f: &dyn Fn(usize) -> f64| top.iter().map(|&i| f(i)).sum::<f64>() / top.len() as f64;
        let (dx, dy) = (mean(&|i| x[i].x - rest[i].x), mean(&|i| x[i].y - rest[i].y));
        let dz = mean(&|i| x[i].z - rest[i].z);
        eprintln!(
            "LATERAL {kind} div={divisions} dx={dx:.3e} dy={dy:.3e} dz={dz:.3e} rapport {:.2e}",
            dx.hypot(dy) / dz.abs()
        );
    }
}

/// Un bloc chargé de façon symétrique (pression uniforme sur la face du haut, appui sans
/// frottement) ne dérive pas latéralement sur un maillage de symétrie cubique, alors que le
/// découpage de Kuhn dérive de `2,5e-3` de l'enfoncement (`probe_lateral_drift`).
#[test]
fn a_symmetric_block_does_not_drift_sideways_under_a_symmetric_load() {
    let size = DVec3::new(0.2, 0.2, 0.1);
    let mesh = TetMesh::symmetric_block(size, (4, 4, 2)).unwrap();
    let solid = Solid::new(mesh, Material::new(1e6, 0.3, 1000.0).unwrap());
    let rest = solid.rest().to_vec();
    let base = |i: usize| rest[i].z < 1e-12;
    let mut fixed: Vec<(usize, [bool; 3])> = (0..rest.len())
        .filter(|&i| base(i))
        .map(|i| (i, [false, false, true]))
        .collect();
    let near =
        |i: usize, x: f64, y: f64| (rest[i].x - x).abs() < 1e-12 && (rest[i].y - y).abs() < 1e-12;
    for entry in &mut fixed {
        if near(entry.0, 0.1, 0.1) {
            entry.1 = [true, true, true];
        }
        if near(entry.0, 0.2, 0.1) {
            entry.1 = [false, true, true];
        }
    }
    let top: Vec<usize> = (0..rest.len())
        .filter(|&i| (rest[i].z - 0.1).abs() < 1e-12)
        .collect();
    let mut loads = vec![DVec3::ZERO; rest.len()];
    for &i in &top {
        loads[i].z = -100.0 / top.len() as f64;
    }
    let x = solid.solve_static(&loads, &fixed).unwrap();
    let mean = |f: &dyn Fn(usize) -> f64| top.iter().map(|&i| f(i)).sum::<f64>() / top.len() as f64;
    let sink = mean(&|i| x[i].z - rest[i].z).abs();
    let (dx, dy) = (mean(&|i| x[i].x - rest[i].x), mean(&|i| x[i].y - rest[i].y));
    assert!(sink > 1e-4, "enfoncement absent : {sink}");
    assert!(
        dx.hypot(dy) <= 1e-9 * sink,
        "dérive {dx:e}, {dy:e} pour {sink:e}"
    );
}
