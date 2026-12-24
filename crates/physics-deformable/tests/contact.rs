//! Cas « Solides déformables, contacts » de `.agents/validation/reference-cases.md`.

use glam::DVec3;
use physics_deformable::{Material, Obstacle, Scheme, Solid, State, TetMesh};

const G: f64 = engine_core::EARTH_GRAVITY;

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

/// Un contact par les seuls sommets laissait une boule s'enfoncer au milieu d'une
/// face, entre quatre sommets. Les points d'échantillonnage des faces (pénalité)
/// la retiennent.
#[test]
fn a_sphere_between_the_vertices_of_a_face_pushes_the_solid() {
    let (solid, mut state) = block(DVec3::new(0.4, 0.4, 0.2), (2, 2, 2), 1e6, 0.0);
    // Rayon 0,15 m enfoncé de 3 cm : empreinte de rayon ~9,5 cm, alors que les
    // sommets sont à 14 cm du centre de la face : aucun n'est touché.
    let sphere = Obstacle::Sphere {
        center: DVec3::new(0.1, 0.1, 0.32),
        radius: 0.15,
    };
    let fixed: Vec<(usize, [bool; 3])> = (0..state.positions.len())
        .filter(|&i| state.positions[i].z < 1e-9)
        .map(|i| (i, [true; 3]))
        .collect();
    let zero = vec![DVec3::ZERO; state.positions.len()];
    for _ in 0..200 {
        solid
            .step_with_contacts(
                &mut state,
                &zero,
                &fixed,
                1e-3,
                Scheme::BackwardEuler,
                &[sphere],
                0.0,
            )
            .unwrap();
    }
    let lowest_top = state
        .positions
        .iter()
        .filter(|p| p.z > 0.1)
        .map(|p| p.z)
        .fold(f64::MAX, f64::min);
    assert!(lowest_top < 0.2 - 1e-4, "face intacte : z = {lowest_top}");
}

/// Une boule plus petite que l'écart entre points d'échantillonnage (ici ~7,5 cm du
/// centre de la face) passait entre eux : les faces proches d'un petit objet sont
/// maintenant raffinées. Boule de 2 cm au milieu d'une maille de 20 cm, enfoncée de
/// 5 mm : le solide doit la retenir.
#[test]
fn a_small_sphere_does_not_pass_between_the_sampling_points() {
    let (solid, mut state) = block(DVec3::new(0.4, 0.4, 0.2), (2, 2, 2), 1e6, 0.0);
    let sphere = Obstacle::Sphere {
        center: DVec3::new(0.1, 0.1, 0.2 + 0.02 - 0.005),
        radius: 0.02,
    };
    let fixed: Vec<(usize, [bool; 3])> = (0..state.positions.len())
        .filter(|&i| state.positions[i].z < 1e-9)
        .map(|i| (i, [true; 3]))
        .collect();
    let zero = vec![DVec3::ZERO; state.positions.len()];
    for _ in 0..100 {
        solid
            .step_with_contacts(
                &mut state,
                &zero,
                &fixed,
                1e-3,
                Scheme::BackwardEuler,
                &[sphere],
                0.0,
            )
            .unwrap();
    }
    // La surface sous la boule est repoussée vers le bas (sommets voisins).
    let lowest_top = state
        .positions
        .iter()
        .filter(|p| p.z > 0.1)
        .map(|p| p.z)
        .fold(f64::MAX, f64::min);
    assert!(lowest_top < 0.2 - 1e-5, "face intacte : z = {lowest_top}");
}

/// Plus bas des sommets du dessus d'un bloc `0,4 × 0,4 × 0,2` (mailles de 20 cm) après
/// 100 pas sous une boule de rayon `radius` enfoncée de `depth` au milieu d'une face.
fn lowest_top_under_a_small_sphere(radius: f64, depth: f64) -> f64 {
    let (solid, mut state) = block(DVec3::new(0.4, 0.4, 0.2), (2, 2, 2), 1e6, 0.0);
    let sphere = Obstacle::Sphere {
        center: DVec3::new(0.1, 0.1, 0.2 + radius - depth),
        radius,
    };
    let fixed: Vec<(usize, [bool; 3])> = (0..state.positions.len())
        .filter(|&i| state.positions[i].z < 1e-9)
        .map(|i| (i, [true; 3]))
        .collect();
    let zero = vec![DVec3::ZERO; state.positions.len()];
    for _ in 0..100 {
        solid
            .step_with_contacts(
                &mut state,
                &zero,
                &fixed,
                1e-3,
                Scheme::BackwardEuler,
                &[sphere],
                0.0,
            )
            .unwrap();
    }
    state
        .positions
        .iter()
        .filter(|p| p.z > 0.1)
        .map(|p| p.z)
        .fold(f64::MAX, f64::min)
}

/// Avant le raffinement en arbre, une boule de rayon inférieur à environ `arête / 40`
/// passait entre les points d'échantillonnage (creux nul sous une boule de 2 mm sur une
/// maille de 20 cm). La force de pénalité d'une calotte enfoncée de `δ = r / 2`,
/// `κ π r δ²`, fixe le creux du bloc : le rapport creux / force doit rester le même de
/// 6 mm à 1 mm de rayon (mesuré : `3,4e-6 m/N` à 10 % près, était `0` sous 3 mm).
#[test]
fn a_sphere_a_hundred_times_smaller_than_the_mesh_still_presses_the_solid() {
    let ratio = |radius: f64| {
        let low = lowest_top_under_a_small_sphere(radius, radius / 2.0);
        let force = 5e7 * std::f64::consts::PI * radius * (radius / 2.0).powi(2);
        (0.2 - low) / force
    };
    let reference = ratio(0.006);
    assert!(reference > 1e-6, "{reference}");
    for radius in [0.004, 0.002, 0.001] {
        let r = ratio(radius);
        assert!(
            (r / reference - 1.0).abs() <= 0.1,
            "rayon {radius} : {r:e} contre {reference:e}"
        );
    }
}

/// Force (N) que la boule rigide de rayon 0,1 m, enfoncée de `depth`, exerce sur un
/// bloc `side × side × thickness` posé (bas bloqué), sans gravité ni frottement ;
/// `divisions` mailles sur le côté.
fn indentation_force(side: f64, thickness: f64, divisions: usize, depth: f64) -> f64 {
    let layers = ((divisions as f64 * thickness / side).round() as usize).max(1);
    let mesh = TetMesh::block(
        DVec3::new(side, side, thickness),
        (divisions, divisions, layers),
    )
    .unwrap();
    indentation_force_on(mesh, side, thickness, depth)
}

/// Même cas sur un maillage donné (bloc `side × side × thickness`, boule posée au
/// milieu de la face du haut).
fn indentation_force_on(mesh: TetMesh, side: f64, thickness: f64, depth: f64) -> f64 {
    indentation_force_with(mesh, false, side, thickness, depth)
}

/// Comme `indentation_force_on`, en tétraèdres linéaires ou quadratiques.
fn indentation_force_with(
    mesh: TetMesh,
    quadratic: bool,
    side: f64,
    thickness: f64,
    depth: f64,
) -> f64 {
    let radius = 0.1;
    let material = Material::new(1e6, 0.3, 1000.0).unwrap();
    let solid = if quadratic {
        Solid::quadratic(mesh, material).unwrap()
    } else {
        Solid::new(mesh, material)
    }
    .with_damping(100.0, 0.0)
    .unwrap();
    let mut state = solid.rest_state();
    let fixed: Vec<(usize, [bool; 3])> = (0..state.positions.len())
        .filter(|&i| state.positions[i].z < 1e-9)
        .map(|i| (i, [true; 3]))
        .collect();
    let sphere = Obstacle::Sphere {
        center: DVec3::new(side / 2.0, side / 2.0, thickness + radius - depth),
        radius,
    };
    let zero = vec![DVec3::ZERO; state.positions.len()];
    for _ in 0..40 {
        solid
            .step_with_contacts(
                &mut state,
                &zero,
                &fixed,
                1e-2,
                Scheme::BackwardEuler,
                &[sphere],
                0.0,
            )
            .unwrap();
    }
    let forces = solid.forces(&state.positions).unwrap();
    -fixed.iter().map(|(i, _)| forces[*i].z).sum::<f64>()
}

/// Contact de Hertz (Johnson, *Contact Mechanics*, 1985) : bloc élastique pressé
/// par une boule rigide, `F = (4/3) E* √R δ^{3/2}` avec `E* = E / (1 − ν²)`.
///
/// Vérifié : l'**exposant** de `F(δ)`. Mesuré (côté 0,12 m, 12 mailles) : rapport
/// des forces à `δ = 4 mm` et `2 mm` de 2,90, soit un exposant de 1,54 (Hertz : 1,5).
/// **Non atteint** : la valeur absolue. La force mesurée dépasse Hertz de 30 à 46 %
/// selon le maillage et la taille du bloc (voir `current-state.md`) ; le test ne
/// l'exige donc pas. Lent (une minute) : à lancer à la main.
#[test]
#[ignore = "lent (environ une minute) : à lancer à la main"]
fn hertz_force_grows_as_depth_to_the_three_halves() {
    let small = indentation_force(0.12, 0.06, 12, 2e-3);
    let large = indentation_force(0.12, 0.06, 12, 4e-3);
    let exponent = (large / small).log2();
    assert!((1.4..=1.6).contains(&exponent), "exposant {exponent}");
}

/// Plans de sommets d'un axe de longueur `length` : cellules de `fine` dans la zone
/// `[center − core, center + core]`, puis cellules qui grossissent de `growth` par
/// cellule jusqu'aux bords (la dernière est ajustée pour tomber juste).
fn graded_axis(length: f64, center: f64, core: f64, fine: f64, growth: f64) -> Vec<f64> {
    let mut coordinates = vec![center - core];
    let cells = (2.0 * core / fine).round() as usize;
    for i in 1..=cells {
        coordinates.push(center - core + 2.0 * core * i as f64 / cells as f64);
    }
    for sign in [-1.0, 1.0] {
        let edge = if sign < 0.0 { 0.0 } else { length };
        let start = center + sign * core;
        let mut size = fine * growth;
        let mut at = start;
        loop {
            let remaining = (edge - at).abs();
            if remaining <= 1.5 * size {
                coordinates.push(edge);
                break;
            }
            at += sign * size;
            coordinates.push(at);
            size *= growth;
        }
    }
    coordinates.sort_by(f64::total_cmp);
    coordinates.dedup();
    coordinates
}

/// Hertz sur un maillage gradué : fin sous l'indenteur, grossier loin de lui.
///
/// Mesuré (bloc `0,2 × 0,2 × 0,1 m`, `δ = 2 mm`, 38 000 tétraèdres, mailles de 5 mm
/// sous la boule, 6 minutes) : force `48,7 N` contre `41,4 N` (Hertz), rapport
/// `1,175`. Le même bloc en mailles uniformes de 10 mm donnait `1,30` : l'excès
/// baisse avec le maillage. Mailles graduées de 10, 7,5 et 5 mm sous la boule :
/// rapports `1,293`, `1,209`, `1,175`, soit des ordres apparents de `1,2` puis `0,4` : la
/// décroissance ralentit, l'extrapolation à `h → 0` n'est donc pas fiable et un autre
/// écart subsiste : le bloc fini en explique environ la moitié (mailles de 10 mm, blocs de
/// 0,2, 0,3 et 0,4 m : `1,293`, `1,229`, `1,195` ; variables `SIDE` et `THICK`). Le critère de 5 % n'est **pas
/// atteint** ; le test fixe seulement que l'écart ne se dégrade pas. Variable `QUAD` :
/// tétraèdres quadratiques. Mesuré sur le même maillage gradué (bloc de 0,2 m, mailles de
/// 15 mm sous la boule) : rapport `1,477` en linéaire (6 s) contre `1,189` en quadratique
/// (17 min), soit le niveau des mailles linéaires de 5 mm.
#[test]
#[ignore = "lent (6 minutes) : à lancer à la main"]
fn hertz_force_on_a_graded_mesh() {
    let size =
        |name: &str, default: f64| std::env::var(name).map_or(default, |v| v.parse().unwrap());
    let (side, thickness, depth) = (size("SIDE", 0.2), size("THICK", 0.1), 2e-3);
    let fine: f64 = std::env::var("FINE").map_or(0.004, |v| v.parse().unwrap());
    let xs = graded_axis(side, side / 2.0, 8.0 * fine, fine, 1.5);
    // En z : fin près de la surface (en haut), grossier vers la base fixe.
    let zs: Vec<f64> = {
        let mut z = vec![thickness];
        let mut size = fine;
        let mut at = thickness;
        while at > 0.0 {
            let next = at - size;
            if next < 1.5 * size - 1e-12 && next < size * 1.5 {
                z.push(0.0);
                break;
            }
            at = next;
            z.push(at);
            size *= if thickness - at > 8.0 * fine {
                1.5
            } else {
                1.0
            };
        }
        z.sort_by(f64::total_cmp);
        z.dedup();
        z
    };
    let mesh = TetMesh::graded(&xs, &xs, &zs).unwrap();
    let quadratic = std::env::var("QUAD").is_ok();
    let force = indentation_force_with(mesh, quadratic, side, thickness, depth);
    let hertz = 4.0 / 3.0 * (1e6 / (1.0 - 0.09)) * 0.1_f64.sqrt() * depth.powf(1.5);
    let ratio = force / hertz;
    eprintln!("FINE {fine} quadratique={quadratic} : rapport {ratio}");
    assert!((1.0..=1.25).contains(&ratio), "rapport {ratio}");
}

/// Mesure (ignorée) : Hertz, tétraèdres linéaires contre quadratiques sur le même
/// maillage uniforme (bloc `0,12 × 0,12 × 0,06 m`, `δ = 2 mm`), pour `DIV` divisions.
#[test]
#[ignore = "sonde"]
fn probe_hertz_quadratic() {
    let div: usize = std::env::var("DIV").map_or(6, |v| v.parse().unwrap());
    let (side, thickness, depth): (f64, f64, f64) = (0.12, 0.06, 2e-3);
    let hertz = 4.0 / 3.0 * (1e6 / (1.0 - 0.09)) * 0.1_f64.sqrt() * depth.powf(1.5);
    for quadratic in [false, true] {
        let mesh = TetMesh::block(
            DVec3::new(side, side, thickness),
            (div, div, (div / 2).max(1)),
        )
        .unwrap();
        let start = std::time::Instant::now();
        let force = indentation_force_with(mesh, quadratic, side, thickness, depth);
        eprintln!(
            "HERTZQ div={div} quadratique={quadratic} rapport {:.4} ({:.1} s)",
            force / hertz,
            start.elapsed().as_secs_f64()
        );
    }
}

/// Chaleur du frottement : un bloc qui glisse sur le sol (`μ = 0,3`) dissipe le travail
/// du frottement `μ m g d` sur la distance glissée `d`, et le rapport du pas
/// (`StepReport::friction_heat`) le compte au sommet près, sans rien d'autre qu'un
/// coefficient de Coulomb.
#[test]
fn the_friction_heat_equals_the_work_of_the_friction_force() {
    let (solid, mut state) = block(DVec3::new(0.2, 0.2, 0.1), (2, 2, 1), 1e9, 0.0);
    for v in &mut state.velocities {
        *v = DVec3::new(1.0, 0.0, 0.0);
    }
    let loads = weight(&solid);
    let masses = solid.masses().to_vec();
    let mass: f64 = masses.iter().sum();
    let center = |s: &State| {
        s.positions
            .iter()
            .zip(&masses)
            .map(|(p, m)| *p * *m)
            .sum::<DVec3>()
            / mass
    };
    let start = center(&state);
    let (h, steps) = (1e-4, 2000);
    let mut heat = 0.0;
    for _ in 0..steps {
        let report = solid
            .step_with_bodies_report(
                &mut state,
                &loads,
                &[],
                h,
                Scheme::Trapezoidal,
                &[floor()],
                &mut [],
                0.3,
            )
            .unwrap();
        assert!(report.friction_heat.iter().all(|q| *q >= 0.0));
        heat += report.friction_heat.iter().sum::<f64>();
    }
    let slid = (center(&state) - start).x;
    let expected = 0.3 * mass * G * slid;
    eprintln!("FROTTEMENT {heat:.5e} J contre {expected:.5e} J (d = {slid:.4} m)");
    assert!(
        (heat - expected).abs() <= 0.05 * expected,
        "{heat} J contre {expected} J"
    );
    // Sans frottement, rien.
    let (solid, mut state) = block(DVec3::new(0.2, 0.2, 0.1), (2, 2, 1), 1e9, 0.0);
    for v in &mut state.velocities {
        *v = DVec3::new(1.0, 0.0, 0.0);
    }
    let report = solid
        .step_with_bodies_report(
            &mut state,
            &weight(&solid),
            &[],
            h,
            Scheme::Trapezoidal,
            &[floor()],
            &mut [],
            0.0,
        )
        .unwrap();
    assert!(report.friction_heat.iter().all(|q| *q == 0.0));
}
