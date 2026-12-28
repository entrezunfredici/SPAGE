//! Nappe d'eau comparée à des solutions exactes (Delestre et al., SWASHES, 2013) et à la
//! statique. Tolérances : `.agents/validation/reference-cases.md`.

use std::f64::consts::PI;

use physics_fluids::Shallow;

const G: f64 = 9.81;

/// Écart moyen de l'épaisseur à `exact`, rapporté à `scale`.
fn error(water: &Shallow, scale: f64, exact: impl Fn([f64; 2]) -> f64) -> f64 {
    let sum: f64 = (0..water.len())
        .map(|i| (water.depth(i) - exact(water.center(i))).abs())
        .sum();
    sum / water.len() as f64 / scale
}

/// Barrage rompu en `x = 5 m`, eau de 0,5 m en amont et `low` en aval.
fn dam(cells: usize, low: f64, time: f64) -> Shallow {
    let side = 10.0 / cells as f64;
    let mut water = Shallow::new([cells, 1], side, G)
        .unwrap()
        .with_water(|x| (if x[0] < 5.0 { 0.5 } else { low }, [0.0; 2]))
        .unwrap();
    water.advance(time).unwrap();
    water
}

#[test]
fn a_dam_breaks_on_dry_ground_as_ritter() {
    let (high, time) = (0.5f64, 0.8);
    let c = (G * high).sqrt();
    let exact = |x: [f64; 2]| {
        let s = (x[0] - 5.0) / time;
        if s < -c {
            high
        } else if s < 2.0 * c {
            4.0 / (9.0 * G) * (c - 0.5 * s).powi(2)
        } else {
            0.0
        }
    };
    let [coarse, fine] = [100, 400].map(|n| error(&dam(n, 0.0, time), high, exact));
    println!("Ritter : {coarse:.5} puis {fine:.5}");
    assert!(coarse < 0.006 && fine < 0.4 * coarse);
}

#[test]
fn a_dam_breaks_on_water_as_stoker() {
    let (high, low, time) = (0.5f64, 0.1f64, 1.0);
    let c = (G * high).sqrt();
    // Célérité au milieu, par dichotomie sur la relation de Stoker.
    let gap = |m: f64| {
        let square = m * m;
        -8.0 * G * low * square * (c - m).powi(2) + (square - G * low).powi(2) * (square + G * low)
    };
    let (mut a, mut b) = ((G * low).sqrt(), c);
    for _ in 0..100 {
        let m = 0.5 * (a + b);
        if gap(m) > 0.0 {
            b = m;
        } else {
            a = m;
        }
    }
    let shock = 2.0 * a * a * (c - a) / (a * a - G * low);
    let exact = |x: [f64; 2]| {
        let s = (x[0] - 5.0) / time;
        if s < -c {
            high
        } else if s < 2.0 * c - 3.0 * a {
            4.0 / (9.0 * G) * (c - 0.5 * s).powi(2)
        } else if s < shock {
            a * a / G
        } else {
            low
        }
    };
    let [coarse, fine] = [100, 400].map(|n| error(&dam(n, low, time), high, exact));
    println!("Stoker : {coarse:.5} puis {fine:.5}");
    assert!(coarse < 0.01 && fine < 0.4 * coarse);
}

/// Thacker : une nappe plane tourne dans une cuvette, son bord mouille et sèche sans cesse.
#[test]
fn water_swirls_in_a_bowl_as_thacker() {
    let (a, h0, eta, wide) = (1.0f64, 0.1, 0.5, 4.0);
    let omega = (2.0 * G * h0).sqrt() / a;
    let bed = |x: [f64; 2]| {
        let r2 = (x[0] - 0.5 * wide).powi(2) + (x[1] - 0.5 * wide).powi(2);
        -h0 * (1.0 - r2 / (a * a))
    };
    let depth = |x: [f64; 2], t: f64| {
        let [x0, y0] = x.map(|v| v - 0.5 * wide);
        let level = eta * h0 / (a * a)
            * (2.0 * x0 * (omega * t).cos() + 2.0 * y0 * (omega * t).sin() - eta);
        (level - bed(x)).max(0.0)
    };
    let turn = 2.0 * PI / omega;
    let run = |n: usize| {
        let mut water = Shallow::new([n, n], wide / n as f64, G)
            .unwrap()
            .with_bed(bed)
            .unwrap()
            .with_water(|x| (depth(x, 0.0), [0.0, eta * omega]))
            .unwrap();
        let before = water.volume();
        water.advance(turn).unwrap();
        assert!((water.volume() / before - 1.0).abs() < 1e-12);
        error(&water, h0, |x| depth(x, turn))
    };
    let [coarse, fine] = [40, 80].map(run);
    println!("Thacker, un tour : {coarse:.4} puis {fine:.4}");
    assert!(coarse < 0.02 && fine < 0.6 * coarse);
}

/// Un lac au repos autour d'une île et contre un mur ne bouge pas.
#[test]
fn a_lake_stays_still_around_an_island_and_a_wall() {
    let mut water = Shallow::new([40, 30], 0.1, G)
        .unwrap()
        .with_bed(|[x, y]| {
            let island: f64 = 0.6 - 0.5 * ((x - 2.0).powi(2) + (y - 1.5).powi(2));
            island.max(0.0) + if x > 3.5 { 2.0 } else { 0.0 }
        })
        .unwrap();
    let level: f64 = 0.4;
    let beds: Vec<f64> = (0..water.len()).map(|i| water.bed(i)).collect();
    water = water
        .with_water(|x| {
            let i = (x[0] / 0.1) as usize + 40 * (x[1] / 0.1) as usize;
            ((level - beds[i]).max(0.0), [0.0; 2])
        })
        .unwrap();
    water.advance(5.0).unwrap();
    for (i, bed) in beds.iter().enumerate() {
        let [u, v] = water.velocity(i);
        assert!(u.abs().max(v.abs()) < 1e-10);
        assert!((water.depth(i) - (level - bed).max(0.0)).abs() < 1e-12);
    }
}

/// Film mince sur une pente : la pesanteur équilibre la viscosité, `u = g sin h² / 3ν`.
#[test]
fn a_viscous_film_runs_down_a_slope_as_nusselt() {
    let (slope, thick, viscosity) = (0.02, 0.002, 1e-4);
    let mut water = Shallow::new([400, 1], 0.05, G)
        .unwrap()
        .with_bed(|x| -slope * x[0])
        .unwrap()
        .with_water(|_| (thick, [0.0; 2]))
        .unwrap()
        .with_friction(viscosity, 0.0)
        .unwrap();
    water.advance(0.5).unwrap();
    let exact = G * slope * thick * thick / (3.0 * viscosity);
    let ratio = water.velocity(200)[0] / exact;
    println!("film : {ratio:.6}");
    assert!((ratio - 1.0).abs() < 1e-3);
}

/// Une flaque s'arrête à l'épaisseur que la tension de surface tient.
#[test]
fn a_puddle_stops_spreading_and_keeps_its_volume() {
    let film = 0.003;
    let mut water = Shallow::new([80, 80], 0.05, G)
        .unwrap()
        .with_friction(1e-6, 0.003)
        .unwrap()
        .with_film(film)
        .unwrap();
    // Un robinet : 10 L en 20 s sur 20 cm de côté.
    for _ in 0..200 {
        for k in 0..16 {
            let at = [k % 4, k / 4].map(|c| 1.925 + 0.05 * f64::from(c));
            water
                .pour(water.cell_at(at).unwrap(), 0.01 / 3200.0, [0.0; 2])
                .unwrap();
        }
        water.advance(0.1).unwrap();
    }
    let area = |w: &Shallow| (0..w.len()).filter(|&i| w.depth(i) > 1e-5).count() as f64 * 0.0025;
    water.advance(20.0).unwrap();
    let early = area(&water);
    water.advance(40.0).unwrap();
    let late = area(&water);
    println!(
        "flaque de 10 L : {early:.2} puis {late:.2} m², {:.2} mm",
        10.0 / late
    );
    assert!((water.volume() / 0.01 - 1.0).abs() < 1e-9);
    assert!(late / early < 1.02);
    assert!((0.6..1.5).contains(&(0.01 / late / film)));
}

/// Un bloc posé dans l'eau la chasse sur les côtés ; retiré, elle revient. Un mur la tient.
#[test]
fn moving_ground_keeps_every_drop() {
    let mut water = Shallow::new([30, 30], 0.1, G)
        .unwrap()
        .with_water(|_| (0.1, [0.0; 2]))
        .unwrap();
    let before = water.volume();
    let block = |height: f64| -> Vec<f64> {
        (0..900)
            .map(|i| {
                let inside = [i % 30, i / 30].iter().all(|k| (12..18).contains(k));
                if inside { height } else { 0.0 }
            })
            .collect()
    };
    water.set_bed(&block(1.0)).unwrap();
    assert_eq!(water.depth(15 + 30 * 15), 0.0);
    water.advance(1.0).unwrap();
    assert!((water.volume() / before - 1.0).abs() < 1e-12);
    assert_eq!(water.depth(15 + 30 * 15), 0.0);
    water.set_bed(&block(0.0)).unwrap();
    water.advance(1.0).unwrap();
    assert!(water.depth(15 + 30 * 15) > 0.05);
    assert!((water.volume() / before - 1.0).abs() < 1e-12);
}

/// Bords ouverts : ce qui manque sur la grille est compté.
#[test]
fn open_edges_count_what_leaves() {
    let mut water = Shallow::new([20, 20], 0.1, G)
        .unwrap()
        .with_water(|_| (0.2, [0.0; 2]))
        .unwrap()
        .with_open_edges();
    let before = water.volume();
    water.advance(3.0).unwrap();
    assert!(water.volume() < 0.3 * before);
    assert!(((water.volume() + water.drained()) / before - 1.0).abs() < 1e-9);
}

/// Hauteurs, débits et sols tirés au hasard : ni épaisseur négative, ni valeur infinie, ni
/// eau perdue.
#[test]
fn random_floods_stay_finite_and_keep_their_water() {
    let mut seed = 1u64;
    let mut next = move || {
        seed = seed
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        (seed >> 33) as f64 / (1u64 << 31) as f64
    };
    for _ in 0..40 {
        let beds: Vec<f64> = (0..24 * 24)
            .map(|_| if next() < 0.3 { 3.0 * next() } else { 0.0 })
            .collect();
        let mut water = Shallow::new([24, 24], 0.1, G)
            .unwrap()
            .with_friction(1e-6, 0.003)
            .unwrap()
            .with_film(0.003)
            .unwrap();
        water.set_bed(&beds).unwrap();
        let mut poured = 0.0;
        for _ in 0..30 {
            let i = (next() * 575.0) as usize;
            let volume = 0.05 * next();
            let push = [40.0 * (next() - 0.5), 40.0 * (next() - 0.5)];
            water.pour(i, volume, push).unwrap();
            poured += volume;
            water.advance(1.0 / 60.0).unwrap();
            assert!((0..water.len()).all(|i| water.depth(i) >= 0.0));
        }
        assert!((water.volume() / poured - 1.0).abs() < 1e-9);
    }
}

#[test]
#[ignore = "mesure de vitesse"]
fn probe_cost() {
    for n in [64, 128, 256, 512] {
        for threads in [1, 6] {
            let mut water = Shallow::new([n, n], 0.1, G)
                .unwrap()
                .with_water(|x| (0.1 + 0.05 * f64::sin(3.0 * x[0]), [0.0; 2]))
                .unwrap()
                .with_friction(1e-6, 0.003)
                .unwrap()
                .with_compute(engine_core::Compute::with_threads(threads).unwrap());
            let clock = std::time::Instant::now();
            let steps = water.advance(20.0 / 120.0).unwrap();
            println!(
                "{n}² mailles, {threads} fils : {:.2} ms par pas de scène, {steps} pas internes",
                clock.elapsed().as_secs_f64() * 1e3 / 20.0
            );
        }
    }
}
