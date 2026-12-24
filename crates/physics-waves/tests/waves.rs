//! Comparaisons à des solutions analytiques. Tolérances et références :
//! `.agents/validation/reference-cases.md`, « Ondes ».

use std::f64::consts::PI;

use engine_core::{Compute, DVec3};
use physics_waves::{Domain, Edge, Grid, Medium, Source, WaveError, WaveField};

const FREE: [[Edge; 2]; 3] = [[Edge::Free; 2]; 3];
const FIXED: [[Edge; 2]; 3] = [[Edge::Fixed; 2]; 3];
const ABSORBING: [[Edge; 2]; 3] = [[Edge::Absorbing; 2]; 3];

fn still(_: DVec3) -> f64 {
    0.0
}

fn line(cells: usize, length: f64) -> Grid {
    Grid::new([cells + 1, 1, 1], length / cells as f64).unwrap()
}

/// Impulsion lisse de largeur `width` centrée en 0.
fn pulse(x: f64, width: f64) -> f64 {
    (-(x / width).powi(2)).exp()
}

/// Sa dérivée.
fn pulse_slope(x: f64, width: f64) -> f64 {
    -2.0 * x / (width * width) * pulse(x, width)
}

fn largest(values: impl IntoIterator<Item = f64>) -> f64 {
    values.into_iter().fold(0.0, |m, x| f64::max(m, x.abs()))
}

/// Erreur maximale d'une corde attachée, mode 1, à `t = 0,3 s`.
fn string_error(cells: usize, damping: f64) -> f64 {
    let string = Medium::new(0.01, 0.04).unwrap(); // c = 2 m/s
    let domain = Domain::new(line(cells, 1.0), |_| string, FIXED, damping).unwrap();
    let steps = 6 * cells / 5; // dt = dx / (2 c) → 0,3 s
    let dt = 0.3 / steps as f64;
    let omega = (4.0 * PI * PI - damping * damping / 4.0).sqrt();
    let amplitude = |t: f64| {
        (-damping * t / 2.0).exp()
            * ((omega * t).cos() + damping / (2.0 * omega) * (omega * t).sin())
    };
    let mut wave = WaveField::new(domain, dt, |p| (PI * p.x).sin(), still).unwrap();
    for _ in 0..steps {
        wave.step(&[]).unwrap();
    }
    assert!((wave.time() - 0.3).abs() < 1e-12);
    let grid = *wave.domain().grid();
    largest(
        wave.values()
            .iter()
            .enumerate()
            .map(|(i, u)| u - (PI * grid.position(i).x).sin() * amplitude(0.3)),
    )
}

#[test]
fn a_vibrating_string_converges_at_order_two() {
    for damping in [0.0, 3.0] {
        let (coarse, fine) = (string_error(40, damping), string_error(80, damping));
        let order = (coarse / fine).log2();
        println!("amortissement {damping} : {coarse:.3e} {fine:.3e} ordre {order:.3}");
        assert!(fine < 1e-3);
        assert!((1.9..2.1).contains(&order), "ordre {order}");
    }
}

#[test]
fn a_mode_of_a_box_follows_the_numerical_dispersion_relation() {
    // Mode (1, 2, 1) d'une boîte à parois rigides : le schéma le garde exactement,
    // à la pulsation donnée par sin²(ω dt/2) = Σ C² sin²(k dx/2).
    let cells = 16;
    let grid = Grid::new([cells + 1; 3], 1.0 / cells as f64).unwrap();
    let air = Medium::acoustic(1.2, 340.0).unwrap();
    let domain = Domain::new(grid, |_| air, FREE, 0.0).unwrap();
    let limit = grid.spacing() / (340.0 * 3f64.sqrt());
    assert!((domain.max_time_step() / limit - 1.0).abs() < 1e-12);
    let dt = 0.9 * limit;
    let k = [PI, 2.0 * PI, PI];
    let shape = |p: DVec3| (k[0] * p.x).cos() * (k[1] * p.y).cos() * (k[2] * p.z).cos();
    let courant = 340.0 * dt / grid.spacing();
    let sum: f64 = k
        .iter()
        .map(|k| (courant * (k * grid.spacing() / 2.0).sin()).powi(2))
        .sum();
    let omega = 2.0 / dt * sum.sqrt().asin();
    let mut wave = WaveField::new(domain, dt, shape, still).unwrap();
    for _ in 0..200 {
        wave.step(&[]).unwrap();
    }
    let expected = (omega * wave.time()).cos();
    let error = largest(
        wave.values()
            .iter()
            .enumerate()
            .map(|(i, u)| u - expected * shape(grid.position(i))),
    );
    println!("écart au mode discret : {error:.3e}");
    assert!(error < 1e-10);
}

#[test]
fn a_pulse_travels_without_distortion_at_the_limit_step() {
    // En 1D au pas limite, le schéma redonne la solution de d'Alembert :
    // l'impulsion lâchée au repos se partage en deux moitiés.
    let string = Medium::new(1.0, 4.0).unwrap();
    let domain = Domain::new(line(400, 4.0), |_| string, FREE, 0.0).unwrap();
    let dt = domain.max_time_step();
    let mut wave = WaveField::new(domain, dt, |p| pulse(p.x - 2.0, 0.1), still).unwrap();
    for _ in 0..100 {
        wave.step(&[]).unwrap();
    }
    let grid = *wave.domain().grid();
    let shift = 2.0 * wave.time();
    let error = largest(wave.values().iter().enumerate().map(|(i, u)| {
        let x = grid.position(i).x - 2.0;
        u - 0.5 * (pulse(x - shift, 0.1) + pulse(x + shift, 0.1))
    }));
    println!("écart à d'Alembert : {error:.3e}");
    assert!(error < 1e-11);
}

#[test]
fn the_invariant_is_kept_in_a_mixed_medium_and_falls_with_losses() {
    let media = [
        Medium::acoustic(1.2, 340.0).unwrap(),
        Medium::acoustic(1000.0, 1480.0).unwrap(),
    ];
    let run = |edges, damping| {
        let grid = Grid::new([21, 17, 13], 0.05).unwrap();
        let medium = |p: DVec3| media[usize::from(p.x + 0.5 * p.y > 0.7)];
        let domain = Domain::new(grid, medium, edges, damping).unwrap();
        let dt = domain.max_time_step();
        let start = |p: DVec3| pulse((p - DVec3::new(0.3, 0.3, 0.3)).length(), 0.12);
        let mut wave = WaveField::new(domain, dt, start, still).unwrap();
        let mut history = vec![wave.invariant()];
        for _ in 0..500 {
            wave.step(&[]).unwrap();
            history.push(wave.invariant());
        }
        history
    };
    for edges in [FREE, FIXED] {
        let history = run(edges, 0.0);
        let drift = largest(history.iter().map(|e| e / history[0] - 1.0));
        println!("dérive de l'invariant : {drift:.3e}");
        assert!(drift < 1e-11);
    }
    for (edges, damping) in [(FREE, 50.0), (ABSORBING, 0.0)] {
        let history = run(edges, damping);
        assert!(history.windows(2).all(|e| e[1] <= e[0] * (1.0 + 1e-12)));
        assert!(history[500] < 0.9 * history[0]);
    }
}

/// Impulsion de pression allant vers `+x`, de `ρ c = 1` vers `ρ c = 3`, avec des
/// vitesses de 1 et 1,5 m/s. Rend les amplitudes réfléchie et transmise.
fn interface(cells: usize) -> (f64, f64) {
    let left = Medium::acoustic(1.0, 1.0).unwrap();
    let right = Medium::acoustic(2.0, 1.5).unwrap();
    let medium = |p: DVec3| if p.x < 2.0 { left } else { right };
    let domain = Domain::new(line(cells, 4.0), medium, ABSORBING, 0.0).unwrap();
    let dt = 0.9 * domain.max_time_step();
    let width = 0.15;
    let mut wave = WaveField::new(
        domain,
        dt,
        |p| pulse(p.x - 1.0, width),
        |p| -pulse_slope(p.x - 1.0, width),
    )
    .unwrap();
    while wave.time() < 1.6 {
        wave.step(&[]).unwrap();
    }
    let peak = |values: &[f64]| {
        values
            .iter()
            .fold(0.0, |m: f64, &x| if x.abs() > m.abs() { x } else { m })
    };
    let (before, after) = wave.values().split_at(cells / 2);
    (peak(before), peak(after))
}

#[test]
fn an_impedance_jump_reflects_and_transmits_the_known_parts() {
    // R = (Z₂ − Z₁)/(Z₂ + Z₁) = ½ et T = 2 Z₂/(Z₂ + Z₁) = 3/2 (pression).
    let (reflected, transmitted) = interface(800);
    println!("réfléchi {reflected:.4}, transmis {transmitted:.4}");
    assert!((reflected - 0.5).abs() < 0.01);
    assert!((transmitted - 1.5).abs() < 0.03);
}

/// Plus grande valeur restante après la sortie de l'impulsion.
fn echo(cells: usize) -> f64 {
    let string = Medium::new(1.0, 1.0).unwrap();
    let domain = Domain::new(line(cells, 2.0), |_| string, ABSORBING, 0.0).unwrap();
    let dt = 0.5 * domain.max_time_step();
    let mut wave = WaveField::new(domain, dt, |p| pulse(p.x - 1.0, 0.1), still).unwrap();
    while wave.time() < 2.0 {
        wave.step(&[]).unwrap();
    }
    largest(wave.values().iter().copied())
}

#[test]
fn an_absorbing_edge_lets_a_normal_wave_out() {
    let (coarse, fine) = (echo(200), echo(400));
    println!("écho : {coarse:.3e} puis {fine:.3e} (onde sortante : 0,5)");
    assert!(fine < 1e-3);
    assert!(coarse / fine > 3.5, "l'écho doit décroître en dx²");
}

#[test]
fn free_and_fixed_ends_reflect_with_opposite_signs() {
    for (edge, sign) in [(Edge::Free, 1.0), (Edge::Fixed, -1.0)] {
        let string = Medium::new(1.0, 1.0).unwrap();
        let domain = Domain::new(line(200, 2.0), |_| string, [[edge; 2]; 3], 0.0).unwrap();
        let dt = domain.max_time_step();
        let mut wave = WaveField::new(
            domain,
            dt,
            |p| pulse(p.x - 1.0, 0.1),
            |p| -pulse_slope(p.x - 1.0, 0.1),
        )
        .unwrap();
        // Aller-retour de 2 m : l'impulsion revient au centre, en sens inverse.
        for _ in 0..200 {
            wave.step(&[]).unwrap();
        }
        assert!((wave.values()[100] - sign).abs() < 1e-3);
    }
}

#[test]
fn a_point_source_radiates_the_spherical_wave() {
    // u = S(t − r/c) / (4 π b r), comparé avant tout retour des bords.
    let (cells, dx) = (60, 0.05);
    let grid = Grid::new([cells + 1; 3], dx).unwrap();
    let medium = Medium::new(0.5, 2.0).unwrap(); // c = 2 m/s
    let domain = Domain::new(grid, |_| medium, FREE, 0.0).unwrap();
    let dt = 0.9 * domain.max_time_step();
    let strength = |t: f64| pulse(t - 0.45, 0.15);
    let half = cells / 2;
    let node = grid.index([half; 3]).unwrap();
    let probes = [
        (grid.index([half + 10, half, half]).unwrap(), 10.0 * dx),
        (
            grid.index([half + 8, half + 8, half + 8]).unwrap(),
            8.0 * 3f64.sqrt() * dx,
        ),
    ];
    let mut wave = WaveField::new(domain, dt, still, still).unwrap();
    let mut errors = [0.0f64; 2];
    // Premier retour possible au point le plus éloigné : (3 − 0,7) m / c > 1,1 s.
    while wave.time() < 1.1 {
        let source = Source {
            node,
            strength: strength(wave.time()),
        };
        wave.step(&[source]).unwrap();
        for (error, (probe, r)) in errors.iter_mut().zip(probes) {
            let exact = strength(wave.time() - r / 2.0) / (4.0 * PI * 2.0 * r);
            let peak = 1.0 / (4.0 * PI * 2.0 * r);
            *error = error.max((wave.values()[probe] - exact).abs() / peak);
        }
    }
    println!("écart relatif au pic : {errors:.4?}");
    assert!(errors.iter().all(|e| *e < 0.03));
}

#[test]
fn the_number_of_threads_does_not_change_the_result() {
    let run = |compute: Compute| {
        let grid = Grid::new([31, 31, 31], 0.1).unwrap();
        let medium = |p: DVec3| Medium::new(1.0 + p.x, 2.0 + p.y).unwrap();
        let domain = Domain::new(grid, medium, ABSORBING, 0.1).unwrap();
        let dt = domain.max_time_step();
        let start = |p: DVec3| pulse((p - DVec3::splat(1.3)).length(), 0.4);
        let mut wave = WaveField::new(domain, dt, start, still)
            .unwrap()
            .with_compute(compute);
        for _ in 0..30 {
            wave.step(&[]).unwrap();
        }
        let bits: Vec<u64> = wave.values().iter().map(|u| u.to_bits()).collect();
        (bits, wave.invariant().to_bits())
    };
    let reference = run(Compute::serial());
    for threads in [2, 8] {
        assert!(run(Compute::with_threads(threads).unwrap()) == reference);
    }
}

#[test]
fn invalid_inputs_are_refused_and_leave_the_wave_unchanged() {
    assert!(Grid::new([0, 5, 5], 1.0).is_err());
    assert!(Grid::new([2, 1, 1], 1.0).is_err());
    assert!(Grid::new([1, 1, 1], 1.0).is_err());
    assert!(Grid::new([5, 1, 1], 0.0).is_err());
    assert!(Grid::new([usize::MAX, 3, 3], 1.0).is_err());
    let unit = Medium::new(1.0, 1.0).unwrap();
    let grid = line(10, 1.0);
    assert!(Domain::new(grid, |_| unit, FREE, -1.0).is_err());
    let domain = Domain::new(grid, |_| unit, FIXED, 0.0).unwrap();
    let limit = domain.max_time_step();
    assert!(matches!(
        WaveField::new(domain.clone(), 1.01 * limit, still, still),
        Err(WaveError::UnstableTimeStep { .. })
    ));
    assert!(WaveField::new(domain.clone(), 0.0, still, still).is_err());
    assert!(WaveField::new(domain.clone(), limit, |_| f64::NAN, still).is_err());
    let mut wave = WaveField::new(domain, limit, |p| (PI * p.x).sin(), still).unwrap();
    let before = wave.values().to_vec();
    for (node, strength) in [(0, 1.0), (11, 1.0), (5, f64::INFINITY)] {
        assert!(wave.step(&[Source { node, strength }]).is_err());
    }
    assert_eq!(wave.values(), before);
    assert_eq!(wave.time(), 0.0);
}

/// Débit du solveur ; `cargo test --release -p physics-waves -- --ignored --nocapture`.
#[test]
#[ignore = "mesure de performance"]
fn probe_throughput() {
    for compute in [Compute::serial(), Compute::new()] {
        let threads = compute.threads();
        let grid = Grid::new([128; 3], 0.01).unwrap();
        let air = Medium::acoustic(1.2, 340.0).unwrap();
        let domain = Domain::new(grid, |_| air, ABSORBING, 0.0).unwrap();
        let dt = domain.max_time_step();
        let start = |p: DVec3| pulse((p - DVec3::splat(0.64)).length(), 0.05);
        let mut wave = WaveField::new(domain, dt, start, still)
            .unwrap()
            .with_compute(compute);
        let clock = std::time::Instant::now();
        for _ in 0..50 {
            wave.step(&[]).unwrap();
        }
        let per_step = clock.elapsed().as_secs_f64() / 50.0;
        println!(
            "{threads} fils : {:.2} ms par pas (128³ nœuds)",
            per_step * 1e3
        );
    }
}
