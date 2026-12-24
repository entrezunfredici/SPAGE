//! Comparaisons à des solutions analytiques. Références et tolérances :
//! `.agents/validation/reference-cases.md`, « Lumière ». Les tirages sont fixés
//! par une graine ; les parts de puissance sont comparées à 5 écarts types.

use std::f64::consts::PI;
use std::sync::Arc;

use engine_core::{
    Capsule, Compound, Compute, ConvexHull, Cuboid, Cylinder, DQuat, DVec3, Part, Plane, Shape,
    Sphere,
};
use physics_optics::{
    Emitter, OpticsError, Outcome, Report, Scene, Source, Spectral, Spectrum, Surface,
    blackbody_exitance, blackbody_radiance,
};

const GREEN: f64 = 550e-9;
const PACKETS: usize = 200_000;
const UPRIGHT: DQuat = DQuat::IDENTITY;

fn glass(index: f64, absorption: f64) -> Surface {
    Surface::Transparent {
        index: Spectral::constant(index),
        absorption: Spectral::constant(absorption),
    }
}

fn matte(albedo: f64) -> Surface {
    Surface::Matte {
        albedo: Spectral::constant(albedo),
    }
}

fn sphere(radius: f64) -> Sphere {
    Sphere::new(radius).unwrap()
}

fn block(x: f64, y: f64, z: f64) -> Cuboid {
    Cuboid::new(DVec3::new(x, y, z)).unwrap()
}

fn space() -> Scene {
    Scene::new(1.0).unwrap()
}

fn beam(origin: DVec3, direction: DVec3) -> Source {
    let emitter = Emitter::Beam {
        origin,
        direction,
        radius: 0.0,
    };
    Source::new(emitter, 1.0, Spectrum::Monochromatic(GREEN)).unwrap()
}

fn light(scene: &Scene, source: &Source) -> Report {
    let report = scene
        .illuminate(source, PACKETS, 7, &Compute::new())
        .unwrap();
    let total = report.absorbed.iter().sum::<f64>() + report.escaped + report.trapped;
    assert!(
        (total / source.power() - 1.0).abs() < 1e-12,
        "bilan {total}"
    );
    report
}

#[track_caller]
fn same_share(name: &str, measured: f64, expected: f64) {
    let sigma = (expected.max(0.0) * (1.0 - expected) / PACKETS as f64).sqrt();
    println!("{name} : {measured:.5} (théorie {expected:.5}, σ {sigma:.1e})");
    assert!((measured - expected).abs() <= 5.0 * sigma + 1e-12);
}

#[test]
fn a_prism_bends_each_colour_by_its_minimum_deviation() {
    // Prisme équilatéral en N-BK7, au minimum de déviation :
    // D = 2 asin(n sin 30°) − 60°.
    let side = |x: f64, z: f64| [DVec3::new(x, -1.0, z), DVec3::new(x, 1.0, z)];
    let height = 3f64.sqrt() / 2.0;
    let points = [side(-0.5, 0.0), side(0.5, 0.0), side(0.0, height)].concat();
    let prism = ConvexHull::new(points).unwrap();
    let mut scene = space();
    let surface = Surface::Transparent {
        index: Spectral::bk7_index(),
        absorption: Spectral::constant(0.0),
    };
    scene
        .add(&prism, prism.center_offset(), UPRIGHT, surface)
        .unwrap();
    let mut deviations = Vec::new();
    for wavelength in [450e-9, 550e-9, 650e-9] {
        let n = Spectral::bk7_index().at(wavelength);
        let expected = 2.0 * (n * 0.5).asin() - PI / 3.0;
        // Rayon montant de D/2, horizontal dans le verre, visant la face gauche.
        let start = DVec3::new((expected / 2.0).cos(), 0.0, (expected / 2.0).sin());
        let target = DVec3::new(-0.25, 0.0, height / 2.0);
        let (mut origin, mut direction) = (target - start, start);
        for _ in 0..2 {
            let crossing = scene.crossing(origin, direction).unwrap();
            direction = scene
                .split(&crossing, direction, wavelength)
                .unwrap()
                .1
                .unwrap();
            origin = crossing.point;
        }
        let deviation = start.angle_between(direction);
        assert!((deviation - expected).abs() < 1e-9);
        assert!(direction.z < 0.0);
        deviations.push(deviation);
    }
    println!("déviations (rad) : {deviations:?}");
    assert!(
        deviations.windows(2).all(|d| d[0] > d[1]),
        "bleu le plus dévié"
    );
}

#[test]
fn a_water_drop_gives_the_rainbow_angle() {
    // Une réflexion interne : déviation minimale π + 2i − 4r, cos² i = (n² − 1)/3.
    let n = Spectral::water_index().at(GREEN);
    let mut scene = space();
    scene
        .add(&sphere(1.0), DVec3::ZERO, UPRIGHT, glass(n, 0.0))
        .unwrap();
    let deviation = |height: f64| {
        let start = DVec3::X;
        let (mut origin, mut direction) = (DVec3::new(-5.0, 0.0, height), start);
        for event in 0..3 {
            let crossing = scene.crossing(origin, direction).unwrap();
            let (reflected, refracted) = scene.split(&crossing, direction, GREEN).unwrap();
            direction = if event == 1 {
                reflected
            } else {
                refracted.unwrap()
            };
            origin = crossing.point;
        }
        // Angle entre le rayon sortant et la direction opposée au soleil.
        direction.angle_between(-start)
    };
    let largest = (1..10_000)
        .map(|i| deviation(i as f64 / 10_000.0))
        .fold(0.0, f64::max);
    let i = ((n * n - 1.0) / 3.0).sqrt().acos();
    let expected = 4.0 * (i.sin() / n).asin() - 2.0 * i;
    println!("arc-en-ciel : {:.3}°", largest.to_degrees());
    assert!((largest - expected).abs() < 1e-6);
    assert!((expected.to_degrees() - 42.0).abs() < 1.0);
}

#[test]
fn a_ball_lens_focuses_at_its_focal_length() {
    // Distance focale depuis le centre : n R / (2 (n − 1)), près de l'axe.
    let mut scene = space();
    scene
        .add(&sphere(1.0), DVec3::ZERO, UPRIGHT, glass(1.5, 0.0))
        .unwrap();
    let (mut origin, mut direction) = (DVec3::new(1e-3, 0.0, -5.0), DVec3::Z);
    for _ in 0..2 {
        let crossing = scene.crossing(origin, direction).unwrap();
        direction = scene.split(&crossing, direction, GREEN).unwrap().1.unwrap();
        origin = crossing.point;
    }
    let focus = origin.z - origin.x * direction.z / direction.x;
    assert!((focus - 1.5).abs() < 1e-5, "foyer à {focus}");
}

#[test]
fn a_slab_transmits_the_sum_of_all_its_internal_echoes() {
    // R = 0,04 par face ; a = e^(−α d) : T = (1 − R)² a / (1 − R² a²).
    let (r, thickness) = (0.04f64, 0.2f64);
    for absorption in [0.0, 3.0] {
        let a = (-absorption * thickness).exp();
        let transmitted = (1.0 - r).powi(2) * a / (1.0 - r * r * a * a);
        let reflected = r + r * a * transmitted;
        let mut scene = space();
        scene
            .add(
                &block(1.0, 1.0, thickness / 2.0),
                DVec3::ZERO,
                UPRIGHT,
                glass(1.5, absorption),
            )
            .unwrap();
        let screen = scene
            .add(
                &Plane::new(DVec3::Z).unwrap(),
                -DVec3::Z,
                UPRIGHT,
                matte(0.0),
            )
            .unwrap();
        let report = light(&scene, &beam(DVec3::Z, -DVec3::Z));
        same_share("transmis", report.absorbed[screen], transmitted);
        same_share("réfléchi", report.escaped, reflected);
        same_share("absorbé", report.absorbed[0], 1.0 - transmitted - reflected);
    }
}

#[test]
fn a_point_source_lights_a_ball_by_its_solid_angle() {
    // Part reçue : (1 − √(1 − (a/d)²)) / 2, quelle que soit la forme du reste.
    let source = Source::new(
        Emitter::Point(DVec3::ZERO),
        100.0,
        Spectrum::Blackbody(3000.0),
    )
    .unwrap();
    for distance in [2.0, 4.0] {
        let mut scene = space();
        let at = DVec3::new(0.6, 0.0, 0.8) * distance;
        scene.add(&sphere(1.0), at, UPRIGHT, matte(0.0)).unwrap();
        let expected = 0.5 * (1.0 - (1.0 - 1.0 / (distance * distance)).sqrt());
        same_share(
            "angle solide",
            light(&scene, &source).absorbed[0] / 100.0,
            expected,
        );
    }
}

#[test]
fn a_hot_ball_radiates_and_heats_a_surrounding_plane_by_half() {
    // Une sphère lambertienne au-dessus d'un plan infini noir : la moitié y tombe.
    let source = Source::hot_sphere(2.0 * DVec3::Z, 0.5, 1000.0, 0.8).unwrap();
    let expected = 0.8 * 5.670374419e-8 * 1e12 * PI;
    assert!((source.power() / expected - 1.0).abs() < 1e-9);
    assert_eq!(blackbody_exitance(0.0), 0.0);
    let mut scene = space();
    let ground = Plane::new(DVec3::Z).unwrap();
    scene
        .add(&ground, DVec3::ZERO, UPRIGHT, matte(0.0))
        .unwrap();
    let report = light(&scene, &source);
    same_share("moitié", report.absorbed[0] / source.power(), 0.5);
}

#[test]
fn a_matte_plane_scatters_by_the_cosine_law() {
    let mut scene = space();
    let ground = Plane::new(DVec3::Z).unwrap();
    scene
        .add(&ground, DVec3::ZERO, UPRIGHT, matte(0.3))
        .unwrap();
    let (mut count, mut cosines) = (0, 0.0);
    for seed in 0..PACKETS as u64 {
        let down = DVec3::new(0.5, 0.0, -1.0);
        let (_, outcome) = scene.path(DVec3::Z, down, GREEN, seed).unwrap();
        if let Outcome::Escaped(direction) = outcome {
            count += 1;
            cosines += direction.z;
        }
    }
    same_share("renvoyé", count as f64 / PACKETS as f64, 0.3);
    // ⟨cos θ⟩ = 2/3, d'écart type 1/√18 par rayon.
    let mean = cosines / count as f64;
    assert!((mean - 2.0 / 3.0).abs() < 5.0 / (18.0 * count as f64).sqrt());
}

#[test]
fn a_metal_mirror_reflects_and_heats_by_fresnel() {
    // Argent vers 0,55 µm (Johnson et Christy 1972) : n = 0,06, k = 3,586.
    let silver = Surface::Metal {
        index: Spectral::constant(0.06),
        extinction: Spectral::constant(3.586),
    };
    let mut scene = space();
    scene
        .add(&block(1.0, 1.0, 0.1), DVec3::ZERO, UPRIGHT, silver)
        .unwrap();
    let expected = 4.0 * 0.06 / (1.06f64.powi(2) + 3.586f64.powi(2));
    let report = light(&scene, &beam(DVec3::Z, -DVec3::Z));
    same_share("absorbé par l'argent", report.absorbed[0], expected);
}

#[test]
fn light_shut_in_a_lossless_block_stays_there() {
    // Indice 2, angle limite 30° : un rayon loin des trois axes frappe chaque face
    // au-delà et n'en sort jamais. Départ sans rapport simple avec les côtés : un
    // rayon qui tombe exactement sur une arête est perdu (limite de la fiche).
    let mut scene = space();
    scene
        .add(&block(1.0, 0.7, 0.4), DVec3::ZERO, UPRIGHT, glass(2.0, 0.0))
        .unwrap();
    let ray = DVec3::new(1.0, 1.1, 0.9);
    let start = DVec3::new(0.1234567, -0.0765432, 0.0192837) * 2f64.sqrt();
    let (_, outcome) = scene.path(start, ray, GREEN, 1).unwrap();
    assert_eq!(outcome, Outcome::Trapped);
    // Le même bloc laisse sortir un rayon proche d'un axe.
    let (_, outcome) = scene.path(start, DVec3::X, GREEN, 1).unwrap();
    assert!(matches!(outcome, Outcome::Escaped(_)));
}

#[test]
fn touching_and_overlapping_pieces_of_glass_act_as_one_block() {
    let through = |parts: Vec<(f64, f64)>, joined: bool| {
        let mut scene = space();
        if joined {
            let parts = parts
                .iter()
                .map(|&(z, half)| Part {
                    offset: DVec3::Z * z,
                    shape: Arc::new(block(1.0, 1.0, half)) as Arc<dyn Shape>,
                })
                .collect();
            let shape = Compound::new(parts).unwrap();
            let center = shape.center_offset();
            scene.add(&shape, center, UPRIGHT, glass(1.5, 2.0)).unwrap();
        } else {
            for (z, half) in parts {
                scene
                    .add(
                        &block(1.0, 1.0, half),
                        DVec3::Z * z,
                        UPRIGHT,
                        glass(1.5, 2.0),
                    )
                    .unwrap();
            }
        }
        let report = light(&scene, &beam(DVec3::Z, DVec3::new(0.3, 0.0, -1.0)));
        (report.absorbed.iter().sum::<f64>(), report.escaped)
    };
    let whole = through(vec![(0.0, 0.2)], false);
    for (parts, joined) in [
        (vec![(-0.1, 0.1), (0.1, 0.1)], false),
        (vec![(-0.05, 0.15), (0.05, 0.15)], false),
        (vec![(-0.1, 0.1), (0.1, 0.1)], true),
    ] {
        let split = through(parts, joined);
        // Les tirages diffèrent d'un cas à l'autre : √2 fois l'écart type.
        let sigma = (whole.0 * whole.1 * 2.0 / PACKETS as f64).sqrt();
        assert!(
            (split.0 - whole.0).abs() < 5.0 * sigma,
            "{split:?} {whole:?}"
        );
    }
}

#[test]
fn every_shape_of_the_engine_has_the_shadow_of_its_outline() {
    // Faisceau de rayon 1 sur un corps noir : part arrêtée = section / π.
    let hull = ConvexHull::new(
        (0..8)
            .map(|i| {
                let sign = |bit: i32| if i & bit == 0 { -1.0 } else { 1.0 };
                DVec3::new(0.3 * sign(1), 0.4 * sign(2), 0.2 * sign(4))
            })
            .collect(),
    )
    .unwrap();
    let cases: [(&dyn Shape, f64); 5] = [
        (&sphere(0.5), PI * 0.25),
        (&Cylinder::new(0.4, 0.3).unwrap(), 0.8 * 0.6),
        (&Capsule::new(0.4, 0.3).unwrap(), 0.8 * 0.6 + PI * 0.3 * 0.3),
        (&block(0.3, 0.4, 0.2), 0.8 * 0.4),
        (&hull, 0.8 * 0.4),
    ];
    let position = DVec3::new(3.0, -2.0, 1.0);
    let turn = DQuat::from_rotation_z(0.7);
    let source = |direction: DVec3| {
        let emitter = Emitter::Beam {
            origin: position - 5.0 * direction,
            direction,
            radius: 1.0,
        };
        Source::new(emitter, 1.0, Spectrum::Monochromatic(GREEN)).unwrap()
    };
    for (shape, section) in cases {
        let mut scene = space();
        scene.add(shape, position, turn, matte(0.0)).unwrap();
        let report = light(&scene, &source(turn * DVec3::X));
        same_share("ombre", report.absorbed[0], section / PI);
    }
}

#[test]
fn everything_at_the_same_temperature_looks_the_same() {
    // Équilibre thermique : verre, métal, mat et ciel à T rayonnent tous B(λ, T).
    let temperature = 1500.0;
    let mut scene = space();
    let metal = Surface::Metal {
        index: Spectral::constant(2.0),
        extinction: Spectral::constant(3.0),
    };
    for (i, surface) in [glass(1.5, 2.0), metal, matte(0.6)].into_iter().enumerate() {
        let body = scene
            .add(&sphere(1.0), DVec3::X * 2.5 * i as f64, UPRIGHT, surface)
            .unwrap();
        scene.set_temperature(body, temperature).unwrap();
    }
    let expected = blackbody_radiance(GREEN, temperature);
    for x in [0.0, 0.7, 2.5, 3.3, 5.0] {
        let sky = |_, wavelength| blackbody_radiance(wavelength, temperature);
        let origin = DVec3::new(x, 0.0, 5.0);
        let seen = scene
            .radiance(origin, DVec3::new(0.01, 0.0, -1.0), GREEN, 500, 3, sky)
            .unwrap();
        assert!((seen / expected - 1.0).abs() < 1e-12);
    }
}

#[test]
fn a_lamp_seen_on_a_matte_ground_has_the_known_brightness() {
    // Sous une sphère de rayon R à la hauteur d : E = π B (R/d)², luminance ρ E / π.
    let (radius, height, albedo, temperature) = (0.5, 1.0, 0.5, 2000.0);
    let mut scene = space();
    let ground = Plane::new(DVec3::Z).unwrap();
    scene
        .add(&ground, DVec3::ZERO, UPRIGHT, matte(albedo))
        .unwrap();
    let lamp = scene
        .add(&sphere(radius), height * DVec3::Z, UPRIGHT, matte(0.0))
        .unwrap();
    scene.set_temperature(lamp, temperature).unwrap();
    let origin = DVec3::new(4.0, 0.0, 1.0);
    let seen = scene
        .radiance(origin, -origin, GREEN, PACKETS, 5, |_, _| 0.0)
        .unwrap();
    same_share(
        "lampe sur sol mat",
        seen / blackbody_radiance(GREEN, temperature),
        albedo * (radius / height).powi(2),
    );
}

#[test]
fn the_number_of_threads_does_not_change_the_result() {
    let mut scene = space();
    scene
        .add(&sphere(1.0), DVec3::ZERO, UPRIGHT, glass(1.5, 0.5))
        .unwrap();
    scene
        .add(&sphere(1.0), DVec3::X * 3.0, UPRIGHT, matte(0.5))
        .unwrap();
    let source = Source::hot_sphere(DVec3::Z * 3.0, 0.2, 3000.0, 1.0).unwrap();
    let run = |compute| scene.illuminate(&source, 50_000, 11, &compute).unwrap();
    let reference = run(Compute::serial());
    for threads in [2, 8] {
        assert_eq!(run(Compute::with_threads(threads).unwrap()), reference);
    }
}

#[test]
fn invalid_inputs_are_refused() {
    assert!(Scene::new(0.0).is_err());
    let mut scene = space();
    let ball = sphere(1.0);
    for surface in [
        glass(0.0, 0.0),
        glass(1.5, -1.0),
        matte(1.1),
        matte(f64::NAN),
    ] {
        assert!(matches!(
            scene.add(&ball, DVec3::ZERO, UPRIGHT, surface),
            Err(OpticsError::InvalidProperty(_))
        ));
    }
    assert!(scene.add(&ball, DVec3::NAN, UPRIGHT, matte(0.5)).is_err());
    let flat = ConvexHull::new(vec![DVec3::ZERO, DVec3::X, DVec3::Y]).unwrap();
    assert!(scene.add(&flat, DVec3::ZERO, UPRIGHT, matte(0.5)).is_err());
    assert!(
        scene.set_temperature(0, 300.0).is_err(),
        "aucun corps ajouté"
    );
    let green = Spectrum::Monochromatic(GREEN);
    let point = Emitter::Point(DVec3::ZERO);
    assert!(Source::new(point, 0.0, green).is_err());
    assert!(Source::new(point, 1.0, Spectrum::Blackbody(-1.0)).is_err());
    let still = Emitter::Beam {
        origin: DVec3::ZERO,
        direction: DVec3::ZERO,
        radius: 0.0,
    };
    assert!(Source::new(still, 1.0, green).is_err());
    assert!(Source::hot_sphere(DVec3::ZERO, 1.0, 300.0, 1.5).is_err());
    let source = Source::new(point, 1.0, green).unwrap();
    assert!(scene.illuminate(&source, 0, 1, &Compute::serial()).is_err());
    assert!(scene.path(DVec3::ZERO, DVec3::ZERO, GREEN, 1).is_err());
}
