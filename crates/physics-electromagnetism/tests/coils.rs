//! Self, induction et courants de Foucault face à des résultats connus.
//! Tolérances : `.agents/validation/reference-cases.md`.

use std::f64::consts::PI;

use engine_core::{DQuat, DVec3};
use physics_electromagnetism::{
    Bit, Block, Branch, Couplings, Inertia, MU_0, Port, Response, Slab, bits, entering, field_of,
    inductances, linkage, solve, solve_slowly, swept,
};

fn near(got: f64, wanted: f64, gap: f64) {
    assert!((got - wanted).abs() <= gap, "{got} au lieu de {wanted}");
}

/// Un ampère de `from` à `to`, dans une barre carrée de côté `side`.
fn bar(from: DVec3, to: DVec3, side: f64) -> Vec<Bit> {
    let way = to - from;
    let n = (way.length() / side).round();
    (0..n as usize)
        .map(|k| Bit {
            center: from + way * ((k as f64 + 0.5) / n),
            flow: way / n,
            side,
        })
        .collect()
}

/// Un carré de côté `a`, de barres de côté `side`.
fn square(a: f64, side: f64, z: f64) -> Vec<Bit> {
    let h = 0.5 * a;
    let corners = [(-h, -h), (h, -h), (h, h), (-h, h)].map(|(x, y)| DVec3::new(x, y, z));
    (0..4)
        .flat_map(|k| bar(corners[k], corners[(k + 1) % 4], side))
        .collect()
}

/// Barre droite de section carrée : `µ₀ l/2π [ln(2l/2w) + 1/2 + 0,2235·2w/l]` (Ruehli, 1972).
#[test]
fn inductance_of_a_straight_bar() {
    for l in [0.2, 0.5, 1.0] {
        let w = 0.02;
        let got = inductances(&[bar(DVec3::ZERO, DVec3::X * l, w)])[0];
        let wanted = MU_0 * l / (2.0 * PI) * ((l / w).ln() + 0.5 + 0.2235 * 2.0 * w / l);
        near(got / wanted, 1.0, 0.03);
    }
}

/// Deux boucles éloignées : `M = µ₀ m₁·m₂ / 2πd³`, celle de deux dipôles.
#[test]
fn two_far_loops_are_dipoles() {
    let paths = [square(0.1, 0.01, 0.0), square(0.1, 0.01, 1.0)];
    let got = inductances(&paths)[1];
    near(got / (MU_0 * 1e-4 / (2.0 * PI)), 1.0, 0.02);
}

fn branch(ends: [usize; 2], resistance: f64, emf: f64) -> Branch {
    Branch {
        ends,
        resistance,
        emf,
    }
}

/// Une boucle : `I = E/R (1 − e^(−t/τ))`, avec `τ = L/R`. Puis la source s'arrête.
#[test]
fn a_current_takes_time() {
    let [r, l] = [2e-3, 3e-6];
    let [mut flux, mut time] = [0.0, 0.0];
    let step = |emf: f64, flux: f64, duration: f64| {
        let branches = [branch([0, 1], r, emf), branch([1, 0], 1e-9, 0.0)];
        let (flow, _) = solve_slowly(
            2,
            &branches,
            &[0.0; 2],
            Inertia {
                inner: &[true, false],
                matrix: &[l, 0.0, 0.0, 0.0],
                before: &[flux, 0.0],
                duration,
            },
        )
        .unwrap();
        flow.currents[0]
    };
    let dt = 0.002 * l / r;
    for _ in 0..1000 {
        let current = step(12.0, flux, dt);
        flux = l * current;
        time += dt;
        let wanted = 12.0 / r * (1.0 - (-time * r / l).exp());
        near(current, wanted, 0.002 * 12.0 / r);
    }
    // Un pas cent fois trop long mène tout de suite au courant établi, sans osciller.
    near(step(12.0, flux, 100.0 * l / r), 12.0 / r, 0.01 * 12.0 / r);
    let left = step(0.0, l * 6000.0, 100.0 * l / r);
    assert!((0.0..100.0).contains(&left), "{left} A");
}

/// Deux boucles couplées : quand la première s'ouvre, l'autre prend le relais du flux.
#[test]
fn an_opened_loop_hands_over_its_flux() {
    // Nœuds 0 et 1 : la boucle coupée ; 2 et 3 : l'autre.
    let [l1, l2, m] = [2e-6, 3e-6, 2e-6];
    let mut matrix = vec![0.0; 16];
    (matrix[0], matrix[10]) = (l1, l2);
    (matrix[2], matrix[8]) = (m, m);
    let branches = [
        branch([0, 1], 1e-3, 12.0),
        branch([2, 3], 1e-3, 0.0),
        branch([3, 2], 1e-9, 0.0),
    ];
    let before = [l1 * 1000.0, 0.0, m * 1000.0, 0.0];
    let inertia = Inertia {
        inner: &[true, true, false],
        matrix: &matrix,
        before: &before,
        duration: 1e-6,
    };
    let (flow, _) = solve_slowly(4, &branches, &[0.0; 4], inertia).unwrap();
    near(flow.currents[0], 0.0, 1e-6);
    near(flow.currents[1], m / l2 * 1000.0, 1.0);
}

/// Un réseau quelconque : le pas implicite vérifie `U = R I + (Φ − Φ₀)/Δt` et Kirchhoff.
#[test]
fn slow_currents_obey_both_laws() {
    let n = 6;
    let paths: Vec<Vec<Bit>> = (0..n)
        .map(|k| {
            let x = k as f64;
            bar(
                DVec3::new(0.0, 0.05 * x, 0.0),
                DVec3::new(0.3, 0.05 * x, 0.02 * x),
                0.02,
            )
        })
        .collect();
    // Les nœuds pairs sont les références de leur pièce.
    let small = inductances(&paths);
    let nodes = 2 * n;
    let mut matrix = vec![0.0; nodes * nodes];
    for p in 0..n {
        for q in 0..n {
            matrix[(2 * p + 1) * nodes + 2 * q + 1] = small[p * n + q];
        }
    }
    let mut branches: Vec<Branch> = (0..n)
        .map(|k| {
            branch(
                [2 * k, 2 * k + 1],
                1e-3 * (1.0 + k as f64),
                if k == 0 { 12.0 } else { 0.0 },
            )
        })
        .collect();
    let mut inner = vec![true; n];
    for (a, b) in [
        (1, 2),
        (3, 0),
        (3, 4),
        (5, 6),
        (7, 0),
        (7, 8),
        (9, 0),
        (1, 10),
        (11, 8),
    ] {
        branches.push(branch([a, b], 1e-4, 0.0));
        inner.push(false);
    }
    let before: Vec<f64> = (0..nodes)
        .map(|k| 1e-4 * (k % 2) as f64 * (k as f64).sin())
        .collect();
    let duration = 1e-4;
    let inertia = Inertia {
        inner: &inner,
        matrix: &matrix,
        before: &before,
        duration,
    };
    let (flow, _) = solve_slowly(nodes, &branches, &vec![0.0; nodes], inertia).unwrap();
    let into = entering(nodes, &branches, &inner, &flow);
    for k in 0..n {
        let flux: f64 = (0..nodes)
            .map(|q| matrix[(2 * k + 1) * nodes + q] * into[q])
            .sum();
        let lead = -(flux - before[2 * k + 1]) / duration;
        let [a, b] = [flow.potentials[2 * k], flow.potentials[2 * k + 1]];
        // Le chemin entre par le nœud impair : son flux pousse vers lui.
        let wanted = (a - b + branches[k].emf - lead) / branches[k].resistance;
        near(flow.currents[k], wanted, 1e-6 * flow.currents[0].abs());
    }
}

/// Une plaque carrée dans un champ qui varie en travers : `P = σ Ḃ² e J / 4`, avec
/// `J = 0,1406 a⁴`, comme la torsion d'un barreau carré (analogie de Prandtl).
#[test]
fn eddy_currents_in_a_plate() {
    let size = DVec3::new(0.3, 0.3, 0.02);
    let block = Block::new(size, None, &[]).unwrap();
    // `B` le long de `z`, qui croît de 1 T/s, à un gradient près : `E = −(−y, x, 0)`.
    let fields: Vec<DVec3> = (block.centers().iter())
        .map(|x| DVec3::new(0.0, -x.x, 0.0))
        .collect();
    let sigma = 5e7;
    let (flows, sent) = block.swirl(&fields, sigma);
    assert!(sent.is_empty());
    let power: f64 = flows.iter().zip(&fields).map(|(j, e)| j.dot(*e)).sum();
    let wanted = sigma * size.z * 0.1406 * size.x.powi(4) / 4.0;
    println!("{power} pour {wanted}");
    near(power / wanted, 1.0, 0.1);
    let total: DVec3 = flows.iter().sum();
    near(
        total.length() / flows.iter().map(|j| j.length()).sum::<f64>(),
        0.0,
        1e-9,
    );
}

/// Un aimant de moment `m` vertical file à `v`, à la hauteur `h` d'une plaque mince : soulevé de
/// `3 µ₀ m² / (32 π h⁴) · (1 − w/√(v² + w²))` et freiné de `w/v` fois cela, `w = 2 / (µ₀ σ e)`
/// (Reitz, 1970). À `3w`, l'écart de 24 % tombe à 3 % avec des mailles deux fois plus fines.
#[test]
fn a_fast_magnet_is_lifted() {
    let (size, sigma, h) = (DVec3::new(0.28, 0.28, 0.002), 5.8e7, 0.03);
    let block = Block::fine(size, None, &[], 0.01).unwrap();
    let w = 2.0 / (MU_0 * sigma * size.z);
    let magnet = Slab {
        center: DVec3::Z * h,
        turn: DQuat::IDENTITY,
        half: DVec3::splat(0.002),
        magnetization: DVec3::Z * 1e6,
        soft: None,
        coercivity: 0.0,
    };
    let m = magnet.moment().z;
    let field: Vec<DVec3> = block
        .centers()
        .iter()
        .map(|x| magnet.induction(*x))
        .collect();
    let trail = |flows: &[DVec3]| -> Vec<Bit> {
        (block.centers().iter().zip(block.sizes()).zip(flows))
            .map(|((center, size), flow)| Bit {
                center: *center,
                flow: *flow,
                side: size.element_product().cbrt(),
            })
            .collect()
    };
    // À grande vitesse, le sillage est plus fin que les mailles : freinage un peu trop fort.
    for (ratio, most) in [(0.1, 0.2), (1.0, 0.1), (3.0, 0.25)] {
        let v = ratio * w;
        let speeds = vec![-DVec3::X * v; field.len()];
        let given: Vec<DVec3> = speeds
            .iter()
            .zip(&field)
            .map(|(v, b)| v.cross(*b))
            .collect();
        let own = |fields: &[DVec3]| {
            let flows = block.swirl(fields, sigma).0;
            let bits = trail(&flows);
            Ok((block.centers().iter().zip(block.twist(&flows)))
                .map(|(x, twist)| MU_0 * (field_of(&bits, *x) + twist))
                .collect())
        };
        let fields = swept(&given, &speeds, 1e-3, own).unwrap();
        let flows = block.swirl(&fields, sigma).0;
        let force: DVec3 = flows.iter().zip(&field).map(|(j, b)| -j.cross(*b)).sum();
        let whole = 3.0 * MU_0 * m * m / (32.0 * PI * h.powi(4));
        let lift = whole * (1.0 - 1.0 / 1f64.hypot(ratio));
        println!(
            "{v:.1} m/s : {force} N, attendu {} et {lift}",
            -lift / ratio
        );
        near(force.x / (-lift / ratio), 1.0, most);
        near((force.z - lift) / whole, 0.0, 0.1);
        // La chaleur est le travail du freinage.
        let heat: f64 = flows.iter().zip(&fields).map(|(j, e)| j.dot(*e)).sum();
        println!("chaleur {heat} W, travail {} W", -force.x * v);
        near(heat / (-force.x * v), 1.0, 0.02);
    }
}

/// Un cylindre entre ses bouts : `S / l`, avec `S = π r²`. Un anneau percé conduit moins.
#[test]
fn round_shapes_are_not_boxes() {
    let [r, h] = [0.05, 0.1];
    let ends = [-1.0, 1.0].map(|s| Port {
        normal: DVec3::Z * s,
        low: DVec3::new(-r, -r, s * h),
        high: DVec3::new(r, r, s * h),
        area: PI * r * r,
    });
    let size = DVec3::new(2.0 * r, 2.0 * r, 2.0 * h);
    let disc = |x: DVec3| x.x.hypot(x.y) < r;
    let full = Block::new(size, Some(&disc), &ends).unwrap().link(0, 1);
    near(full / (PI * r * r / (2.0 * h)), 1.0, 0.1);
    let ring = |x: DVec3| (0.03..r).contains(&x.x.hypot(x.y));
    let holed = Block::new(size, Some(&ring), &ends).unwrap().link(0, 1);
    near(holed / full, 1.0 - 0.36, 0.1);
}

/// Un barreau de fer dans une boucle y ajoute du flux, sans jamais dépasser `χ` fois plus.
#[test]
fn iron_answers_a_small_field() {
    let slabs: Vec<Slab> = (0..5)
        .map(|k| Slab {
            center: DVec3::Z * 0.04 * (k as f64 - 2.0),
            turn: DQuat::IDENTITY,
            half: DVec3::splat(0.02),
            magnetization: DVec3::ZERO,
            soft: Some(1.7e6),
            coercivity: 0.0,
        })
        .collect();
    let path = square(0.1, 0.01, 0.0);
    let applied: Vec<DVec3> = slabs.iter().map(|s| field_of(&path, s.center)).collect();
    // Au centre d'une boucle carrée : `H = 2√2 I / πa`.
    near(applied[2].z / (2.0 * 2f64.sqrt() / (PI * 0.1)), 1.0, 0.01);
    let answer = Response::new(&slabs).of(&applied);
    let mut magnetized = slabs.clone();
    let strong: Vec<DVec3> = applied.iter().map(|h| *h * 1e4).collect();
    physics_electromagnetism::magnetize(&mut magnetized, &strong, 500, &mut Couplings::default());
    for slab in &mut magnetized {
        slab.magnetization *= 1e-4;
    }
    for (m, slab) in answer.iter().zip(&magnetized) {
        near(
            (*m - slab.magnetization).length() / slab.magnetization.length(),
            0.0,
            1e-2,
        );
    }
    let own = linkage(&path, |x| {
        physics_electromagnetism::vector_potential(&path, x)
    });
    let more = linkage(&path, |x| magnetized.iter().map(|s| s.potential(x)).sum());
    println!("{own:e} H, et {more:e} H du fer");
    assert!(more > 0.2 * own && more < 5.0 * own);
}

/// Les bouts d'une maille couvrent son volume.
#[test]
fn bits_fill_a_cell() {
    let (mut whole, mut sum, mut middle) = (0.0, 0.0, DVec3::ZERO);
    bits(DVec3::X, DVec3::new(0.3, 0.1, 0.05), |x, side, share| {
        whole += side.powi(3);
        sum += share;
        middle += share * x;
    });
    near(whole, 0.3 * 0.1 * 0.05, 1e-15);
    near(sum, 1.0, 1e-12);
    near((middle - DVec3::X).length(), 0.0, 1e-12);
}

/// Sans inertie, le même courant que le réseau ordinaire.
#[test]
fn no_inductance_changes_nothing() {
    let branches = [branch([0, 1], 1.0, 5.0), branch([1, 0], 2.0, 0.0)];
    let plain = solve(2, &branches, &[0.0; 2]).unwrap();
    let inertia = Inertia {
        inner: &[true, true],
        matrix: &[0.0; 4],
        before: &[0.0; 2],
        duration: 1.0,
    };
    let (slow, _) = solve_slowly(2, &branches, &[0.0; 2], inertia).unwrap();
    near(slow.currents[0], plain.currents[0], 1e-12);
}
