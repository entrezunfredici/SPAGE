//! Aimants, fer et courants face à des résultats connus.
//! Tolérances : `.agents/validation/reference-cases.md`.

use std::f64::consts::PI;

use engine_core::{DQuat, DVec3};
use physics_electromagnetism::{Couplings, MU_0, Magnetism, Slab, current_field, magnetize, pull};

const M: f64 = 1.3 / MU_0;

fn near(got: f64, wanted: f64, gap: f64) {
    assert!((got - wanted).abs() <= gap, "{got} au lieu de {wanted}");
}

fn magnet(center: DVec3, half: DVec3, m: DVec3) -> Slab {
    Slab {
        center,
        turn: DQuat::IDENTITY,
        half,
        magnetization: m,
        soft: None,
        coercivity: 0.0,
    }
}

/// Un bloc de fer coupé en `n` mailles par côté.
fn iron(center: DVec3, half: DVec3, n: [usize; 3]) -> Vec<Slab> {
    let small = half / DVec3::from_array(n.map(|k| k as f64));
    let mut slabs = Vec::new();
    for k in 0..n[0] * n[1] * n[2] {
        let at = [k % n[0], k / n[0] % n[1], k / n[0] / n[1]].map(|i| 2.0 * i as f64 + 1.0);
        slabs.push(Slab {
            soft: Some(2.15 / MU_0),
            ..magnet(
                center - half + small * DVec3::from_array(at),
                small,
                DVec3::ZERO,
            )
        });
    }
    slabs
}

/// Sur l'axe d'un aimant droit, la formule des fabricants.
#[test]
fn field_on_the_axis_of_a_block() {
    let [l, w, d] = [0.04, 0.03, 0.01];
    let block = magnet(DVec3::ZERO, 0.5 * DVec3::new(l, w, d), DVec3::Z * M);
    for z in [0.001, 0.01, 0.05, 0.2] {
        let angle = |z: f64| (l * w / (2.0 * z * (4.0 * z * z + l * l + w * w).sqrt())).atan();
        let wanted = 1.3 / PI * (angle(z) - angle(z + d));
        let got = block.induction(DVec3::Z * (0.5 * d + z));
        near(got.z / wanted, 1.0, 1e-3);
        near(got.x.hypot(got.y), 0.0, 1e-9);
    }
}

/// Champ propre au centre : les trois facteurs font −1, −1/3 chacun pour un cube.
#[test]
fn field_inside_a_block() {
    let cube = magnet(DVec3::ZERO, DVec3::splat(0.1), DVec3::Z);
    near(cube.field(DVec3::ZERO).z, -1.0 / 3.0, 1e-12);
    let half = DVec3::new(0.1, 0.03, 0.01);
    let sum: f64 = [DVec3::X, DVec3::Y, DVec3::Z]
        .into_iter()
        .map(|m| magnet(DVec3::ZERO, half, m).field(DVec3::ZERO).dot(m))
        .sum();
    near(sum, -1.0, 1e-12);
}

/// Ni source ni tourbillon hors de la matière, et un dipôle au loin.
#[test]
fn field_obeys_maxwell() {
    let m = DVec3::new(0.3, -0.5, 0.8);
    let block = Slab {
        turn: DQuat::from_rotation_x(0.7) * DQuat::from_rotation_z(0.4),
        ..magnet(DVec3::new(0.1, 0.2, 0.0), DVec3::new(0.03, 0.02, 0.05), m)
    };
    for x in [DVec3::new(0.18, 0.25, 0.04), DVec3::new(0.02, 0.2, -0.09)] {
        let e = 1e-5;
        let slope = |a: DVec3| (block.field(x + a * e) - block.field(x - a * e)) / (2.0 * e);
        let [dx, dy, dz] = [DVec3::X, DVec3::Y, DVec3::Z].map(slope);
        let scale = dx.length() + dy.length() + dz.length();
        near((dx.x + dy.y + dz.z) / scale, 0.0, 1e-6);
        let turning = DVec3::new(dy.z - dz.y, dz.x - dx.z, dx.y - dy.x);
        near(turning.length() / scale, 0.0, 1e-6);
    }
    // De part et d'autre du passage à la formule du dipôle.
    let far = |r: f64| {
        let n = DVec3::new(0.6, 0.0, 0.8);
        let m = block.moment();
        let wanted = (3.0 * n * n.dot(m) - m) / (4.0 * PI * r.powi(3));
        (block.field(block.center + n * r) - wanted).length() / wanted.length()
    };
    assert!(
        far(0.60) < 0.01 && far(0.65) < 1e-12,
        "{} {}",
        far(0.60),
        far(0.65)
    );
}

/// Deux aimants éloignés : la force de deux dipôles, `3 µ₀ m² / (2 π d⁴)`. De près, elle est la
/// variation de l'énergie.
#[test]
fn force_between_magnets() {
    let half = DVec3::splat(0.01);
    let a = magnet(DVec3::ZERO, half, DVec3::Z * M);
    let moment = a.moment().z;
    let force = |d: f64, m: f64| pull(&[a], &[magnet(DVec3::Z * d, half, DVec3::Z * m)])[0].z;
    let wanted = 3.0 * MU_0 * moment * moment / (2.0 * PI * 0.15f64.powi(4));
    near(force(0.15, M) / wanted, 1.0, 0.02);
    near(force(0.15, -M) / wanted, -1.0, 0.02);
    // `F = −dW/dd`, avec `W = −∫ µ₀ M·H dV`, somme sur des points fins.
    let energy = |d: f64| {
        let n = 24;
        let mut sum = 0.0;
        for k in 0..n * n * n {
            let at = [k % n, k / n % n, k / n / n].map(|i| (2.0 * i as f64 + 1.0) / n as f64 - 1.0);
            sum += a.field(DVec3::Z * d + half * DVec3::from_array(at)).z;
        }
        -MU_0 * M * sum * 8e-6 / (n * n * n) as f64
    };
    let d = 0.022;
    let wanted = (energy(d + 1e-4) - energy(d - 1e-4)) / 2e-4;
    near(force(d, M) / wanted, 1.0, 0.01);
}

/// Action et réaction, force et moment, dans une position quelconque.
#[test]
fn forces_are_opposite() {
    let a = magnet(DVec3::ZERO, DVec3::new(0.02, 0.01, 0.03), DVec3::Z * M);
    let b = Slab {
        turn: DQuat::from_rotation_y(0.8),
        ..magnet(
            DVec3::new(0.05, 0.02, 0.03),
            DVec3::splat(0.015),
            DVec3::X * M,
        )
    };
    let [f, m] = pull(&[a], &[b]);
    let [g, n] = pull(&[b], &[a]);
    assert!(f.length() > 1.0);
    near((f + g).length() / f.length(), 0.0, 1e-12);
    near((m + n).length() / m.length(), 0.0, 1e-12);
}

/// Un cube de fer dans un champ faible : le facteur de forme, mesuré à 2,6 fois le champ divisé
/// par sa longueur… et la saturation dans un champ fort.
#[test]
fn iron_takes_the_field_and_saturates() {
    // Une sphère donnerait M = 3 H ; un cube, un peu plus.
    let mut cube = iron(DVec3::ZERO, DVec3::splat(0.1), [5; 3]);
    let applied = vec![DVec3::Z * 100.0; cube.len()];
    let change = magnetize(&mut cube, &applied, 300, &mut Couplings::default());
    let mean = cube.iter().map(|s| s.magnetization.z).sum::<f64>() / cube.len() as f64;
    println!("cube : M/H = {} (reste {change:e})", mean / 100.0);
    near(mean / 100.0, 3.5, 0.4);
    let applied = vec![DVec3::Z * 1e8; cube.len()];
    magnetize(&mut cube, &applied, 50, &mut Couplings::default());
    near(cube[62].magnetization.z * MU_0, 2.15, 1e-3);
}

/// Une fois le champ parti, un barreau garde `M = Hc / (N + 1/χ)`, `N` étant son facteur de forme :
/// beaucoup s'il est long, presque rien s'il est ramassé. Il faut un champ inverse pour l'effacer.
#[test]
fn iron_remembers_a_little() {
    let hc = 400.0;
    for (half, least) in [
        (DVec3::new(0.005, 0.005, 0.1), 0.02),
        (DVec3::splat(0.02), 0.0),
    ] {
        let mut bar = iron(DVec3::ZERO, half, [1; 3]);
        bar[0].coercivity = hc;
        let mut known = Couplings::default();
        // `H = −N M` au centre.
        let shape = -magnet(DVec3::ZERO, half, DVec3::Z).field(DVec3::ZERO).z;
        let mut run = |h: f64| {
            magnetize(&mut bar, &[DVec3::Z * h], 60, &mut known);
            bar[0].magnetization.z
        };
        run(1e7);
        let left = run(0.0);
        println!("reste {} T, forme {shape}", left * MU_0);
        near(left / (hc / (shape + 1e-3)), 1.0, 1e-9);
        assert!(left * MU_0 > least);
        // Rappelé dans son sens, il ne change pas ; en sens inverse, il s'efface à `Hc`.
        near(run(0.5 * hc) / left, 1.0, 1e-12);
        near(run(-0.5 * hc) / left, 0.5, 1e-9);
        near(run(-hc) / left, 0.0, 1e-9);
        near(run(-2.0 * hc) / left, -1.0, 1e-9);
    }
}

/// Un aimant devant une grande plaque épaisse de fer : attiré par son image, un aimant
/// identique de l'autre côté de la surface.
#[test]
fn iron_mirrors_a_magnet() {
    let half = DVec3::new(0.02, 0.02, 0.01);
    for gap in [0.002, 0.01, 0.03] {
        let a = magnet(DVec3::Z * (0.01 + gap), half, DVec3::Z * M);
        let image = magnet(DVec3::Z * -(0.01 + gap), half, DVec3::Z * M);
        let wanted = pull(&[a], &[image])[0].z;
        let mut slabs = vec![a];
        // Mailles de 1 cm sous l'aimant.
        slabs.extend(iron(
            DVec3::Z * -0.02,
            DVec3::new(0.06, 0.06, 0.02),
            [12, 12, 4],
        ));
        let applied = vec![DVec3::ZERO; slabs.len()];
        magnetize(&mut slabs, &applied, 300, &mut Couplings::default());
        let got = pull(&slabs[..1], &slabs[1..])[0].z;
        println!("{gap} m : {got} N, image {wanted} N");
        near(got / wanted, 1.0, 0.15);
    }
}

/// Collés, un aimant et du fer (ou un autre aimant) se recouvrent d'un rien : la force reste celle
/// du contact, et ne change surtout pas de sens.
#[test]
fn a_slight_overlap_changes_nothing() {
    let half = DVec3::new(0.01, 0.025, 0.025);
    let force = |gap: f64, soft: bool| {
        let one = magnet(DVec3::X * -(0.01 + gap), half, DVec3::X * M);
        let mut all = vec![one];
        if soft {
            let big = DVec3::splat(0.075);
            all.extend(iron(DVec3::X * 0.075, big, [4, 5, 5]));
        } else {
            all.push(magnet(DVec3::X * 0.01, half, DVec3::X * M));
        }
        let none = vec![DVec3::ZERO; all.len()];
        magnetize(&mut all, &none, 300, &mut Couplings::default());
        pull(&all[..1], &all[1..])[0].x
    };
    for soft in [true, false] {
        let touching = force(1e-6, soft);
        assert!(touching > 50.0, "{touching} N");
        for overlap in [1e-5, 5e-5, 5e-4] {
            near(force(-overlap, soft) / touching, 1.0, 0.1);
        }
    }
}

/// Un fil très long, une boucle carrée, et l'intérieur d'un fil.
#[test]
fn field_of_currents() {
    let field = |x| current_field(DVec3::X * -100.0, DVec3::X * 100.0, 10.0, x, 0.01);
    near(field(DVec3::Y * 0.05).z, 4e-5, 1e-10);
    near(field(DVec3::Y * 0.005).z, 1e-4, 1e-9);
    assert_eq!(field(DVec3::ZERO), DVec3::ZERO);
    // Centre d'un carré de côté `a` : 2√2 µ₀ I / (π a).
    let corners = [[-0.5, -0.5], [0.5, -0.5], [0.5, 0.5], [-0.5, 0.5]];
    let sum: DVec3 = (0..4)
        .map(|k| {
            let [a, b] = [corners[k], corners[(k + 1) % 4]].map(|c| DVec3::new(c[0], c[1], 0.0));
            current_field(a, b, 7.0, DVec3::ZERO, 0.001)
        })
        .sum();
    near(sum.z, 2.0 * 2f64.sqrt() * MU_0 * 7.0 / PI, 1e-15);
}

#[test]
fn magnetic_materials() {
    assert!(matches!(
        Magnetism::of("ACIER"),
        Some(Magnetism::Soft { .. })
    ));
    assert!(matches!(
        Magnetism::of("AIMANT FERRITE"),
        Some(Magnetism::Hard { .. })
    ));
    // L'inox 304, le cuivre et l'aluminium ne sont pas attirés.
    for name in ["ACIER INOX", "CUIVRE", "ALUMINIUM", "PIN"] {
        assert!(Magnetism::of(name).is_none(), "{name}");
    }
    assert_eq!(Magnetism::of("FER").unwrap().curie(), 1043.0);
}
