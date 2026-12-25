//! Vibrations et sons comparés à des solutions exactes. Voir la fiche « Son des chocs ».

use std::f64::consts::PI;

use engine_core::DVec3;
use physics_acoustics::{
    AIR_DENSITY, Elastic, Modes, SOUND_SPEED, contact_time, radiation_efficiency,
};

/// Pavé de demi-côtés `half`.
fn block(half: DVec3) -> Vec<[DVec3; 3]> {
    let mut out = Vec::new();
    for axis in 0..3 {
        for sign in [-1.0, 1.0] {
            let mut unit = [DVec3::ZERO; 3];
            for (i, u) in unit.iter_mut().enumerate() {
                u[(axis + i) % 3] = 1.0;
            }
            let [n, u, v] = unit;
            let corner = |a: f64, b: f64| half * (sign * n + a * u + b * v);
            let (a, b, c, d) = (
                corner(-1.0, -1.0),
                corner(1.0, -1.0),
                corner(1.0, 1.0),
                corner(-1.0, 1.0),
            );
            if sign > 0.0 {
                out.extend([[a, b, c], [a, c, d]]);
            } else {
                out.extend([[a, c, b], [a, d, c]]);
            }
        }
    }
    out
}

/// Boule : cube découpé puis gonflé.
fn ball(radius: f64, cuts: usize) -> Vec<[DVec3; 3]> {
    let mut faces = block(DVec3::ONE);
    for _ in 0..cuts {
        faces = faces
            .into_iter()
            .flat_map(|[a, b, c]| {
                let (d, e, f) = (0.5 * (a + b), 0.5 * (b + c), 0.5 * (c + a));
                [[a, d, f], [d, b, e], [f, e, c], [d, e, f]]
            })
            .collect();
    }
    // Rayon corrigé pour garder le volume exact.
    let round: Vec<[DVec3; 3]> = faces.into_iter().map(|t| t.map(DVec3::normalize)).collect();
    let volume: f64 = round.iter().map(|[a, b, c]| a.dot(b.cross(*c)) / 6.0).sum();
    let scale = radius * (4.0 * PI / 3.0 / volume).cbrt();
    round.into_iter().map(|t| t.map(|p| scale * p)).collect()
}

fn steel(loss: f64) -> Elastic {
    Elastic::new(7800.0, 2e11, 0.3, loss).unwrap()
}

fn close(found: f64, expected: f64, tolerance: f64) {
    assert!(
        (found / expected - 1.0).abs() <= tolerance,
        "{found} au lieu de {expected}"
    );
}

#[test]
fn a_ball_rings_at_the_exact_frequencies_of_an_elastic_sphere() {
    // Lamb (1882). Torsion d'ordre 2, cinq fois : premier zéro de
    // j₂(x) − x j₃(x), x = ω a / c_t. Respiration : tan y / y = 1 / (1 − y² / 4 q²),
    // y = ω a / c_l, q = c_t / c_l.
    let zero = |f: &dyn Fn(f64) -> f64, mut a: f64, mut b: f64| {
        for _ in 0..80 {
            let middle = 0.5 * (a + b);
            if f(a) * f(middle) <= 0.0 {
                b = middle;
            } else {
                a = middle;
            }
        }
        a
    };
    let j1 = |x: f64| x.sin() / (x * x) - x.cos() / x;
    let j2 = |x: f64| 3.0 / x * j1(x) - x.sin() / x;
    let j3 = |x: f64| 5.0 / x * j2(x) - j1(x);
    let twist = zero(&|x| j2(x) - x * j3(x), 2.0, 3.0);
    let radius = 0.1;
    let material = steel(0.0);
    let modes = Modes::new(&ball(radius, 4), material, 6, 60e3).unwrap();
    let scaled: Vec<f64> = modes
        .modes
        .iter()
        .map(|m| m.pulsation * radius / material.shear_speed())
        .collect();
    let twists = scaled.iter().filter(|x| (*x / twist - 1.0).abs() < 2e-3);
    assert_eq!(twists.count(), 5, "{twist} dans {scaled:?}");
    let q2: f64 = (1.0 - 2.0 * 0.3) / (2.0 * (1.0 - 0.3));
    let breath = zero(
        &|y| y.sin() * (1.0 - y * y / (4.0 * q2)) - y * y.cos(),
        1.8,
        3.0,
    ) / q2.sqrt();
    assert!(
        scaled.iter().any(|x| (x / breath - 1.0).abs() < 2e-3),
        "{breath} dans {scaled:?}"
    );
}

#[test]
fn a_long_bar_follows_the_theory_of_beams() {
    // Longueur 1 m, côté 2 cm. Flexion libre-libre d'Euler-Bernoulli : β L = 4,7300 ;
    // traction-compression : c / 2 L. L'épaisseur abaisse la flexion d'environ
    // (h / L)² × 2, négligeable ici.
    let (length, side) = (1.0, 0.02);
    let half = DVec3::new(length, side, side) / 2.0;
    let modes = Modes::new(&block(half), steel(0.0), 8, 3000.0).unwrap();
    let speed = (2e11_f64 / 7800.0).sqrt();
    let bending = 4.730_04_f64.powi(2) / (2.0 * PI) * speed * side / 12.0_f64.sqrt();
    // Deux flexions égales, dans les deux sens de la section carrée.
    close(modes.modes[0].frequency(), bending, 5e-3);
    close(modes.modes[1].frequency(), bending, 5e-3);
    let stretching = speed / (2.0 * length);
    assert!(
        modes
            .modes
            .iter()
            .any(|m| (m.frequency() / stretching - 1.0).abs() < 2e-3)
    );
}

#[test]
fn degree_and_size_change_frequencies_as_expected() {
    let shape = block(DVec3::new(0.2, 0.15, 0.1));
    let first = |degree, shape: &[[DVec3; 3]]| {
        let modes = Modes::new(shape, steel(0.0), degree, 50e3).unwrap();
        modes.modes[0].pulsation
    };
    // Par excès, et de plus en plus précis.
    let found = [3, 4, 5, 6, 7].map(|degree| first(degree, &shape));
    assert!(found.is_sorted_by(|a, b| *a >= *b * (1.0 - 1e-9)));
    close(found[1], found[4], 0.02);
    // Deux fois plus grand, une octave plus bas.
    let double: Vec<_> = shape.iter().map(|t| t.map(|p| 2.0 * p)).collect();
    close(first(5, &double), 0.5 * found[2], 1e-9);
}

#[test]
fn a_hollow_ball_has_the_volume_of_its_wall_and_a_lower_voice() {
    let outside = ball(0.15, 3);
    let hollow: Vec<[DVec3; 3]> = outside
        .iter()
        .copied()
        .chain(
            outside
                .iter()
                .map(|[a, b, c]| [0.9 * *a, 0.9 * *c, 0.9 * *b]),
        )
        .collect();
    let full = Modes::new(&outside, steel(0.0), 5, 30e3).unwrap();
    let shell = Modes::new(&hollow, steel(0.0), 5, 30e3).unwrap();
    close(
        shell.volume(),
        (1.0 - 0.9_f64.powi(3)) * full.volume(),
        1e-9,
    );
    assert!(shell.modes[0].pulsation < 0.6 * full.modes[0].pulsation);
}

#[test]
fn an_impulse_shares_its_energy_between_motion_and_vibration() {
    // Vitesse modale φ·J ; l'énergie d'un corps libre frappé au centre d'une face
    // reste positive et bornée, et un mode n'est pas excité par un choc sur son nœud.
    let half = DVec3::new(0.5, 0.01, 0.01);
    let modes = Modes::new(&block(half), steel(0.0), 8, 600.0).unwrap();
    // Nœuds de la première flexion : à 0,2242 L des bouts.
    let node = DVec3::new(0.5 - 0.2242, 0.0, 0.0);
    let size = |point| {
        let shapes = modes.displacements(point);
        (shapes[0].length_squared() + shapes[1].length_squared()).sqrt()
    };
    assert!(size(node) < 0.01 * size(DVec3::new(0.5, 0.0, 0.0)));
    // Au bout, le mode normé d'une barre vaut 2 / √m.
    let mass: f64 = 7800.0 * 1.0 * 0.02 * 0.02;
    close(
        modes.displacements(DVec3::new(0.5, 0.0, 0.0))[0]
            .length()
            .hypot(modes.displacements(DVec3::new(0.5, 0.0, 0.0))[1].length()),
        (8.0 / mass).sqrt(),
        0.01,
    );
}

#[test]
fn radiation_matches_the_known_spheres() {
    for x in [0.01, 0.3, 1.0, 4.0, 50.0_f64] {
        close(radiation_efficiency(0, x), x * x / (1.0 + x * x), 1e-9);
        close(
            radiation_efficiency(1, x),
            x.powi(4) / (4.0 + x.powi(4)),
            1e-9,
        );
        // Moins efficace à basse fréquence, égale à un plan à haute fréquence.
        assert!(radiation_efficiency(2, x) < 1.2);
    }
    assert!(radiation_efficiency(2, 0.1) < radiation_efficiency(1, 0.1) / 100.0);
    close(radiation_efficiency(2, 200.0), 1.0, 1e-3);
    assert_eq!(radiation_efficiency(2, 0.0), 0.0);
}

#[test]
fn hertz_contact_time_of_two_steel_balls() {
    // Valeur recalculée à la main : deux boules de 1 cm de rayon à 1 m/s.
    let mass = 7800.0 * 4.0 / 3.0 * PI * 1e-6;
    let time = contact_time(mass / 2.0, 0.005, steel(0.0), steel(0.0), 1.0);
    let modulus = 2e11 / 0.91 / 2.0;
    let expected = 2.87 * ((mass / 2.0).powi(2) / (0.005 * modulus * modulus)).powf(0.2);
    close(time, expected, 1e-12);
    assert!((4e-5..8e-5).contains(&time), "{time}");
}

/// Pression à 1 m d'un corps frappé.
fn heard(modes: &Modes, duration: f64, mass: f64, rate: f64, count: usize) -> Vec<f32> {
    let sound = modes
        .strike(&[(DVec3::new(0.0, 0.0, 0.1), DVec3::Z)], duration, mass)
        .unwrap();
    let mut samples = vec![0.0; count];
    sound.add_to(&mut samples, rate, 0.0);
    samples
}

#[test]
fn a_pushed_rigid_ball_sends_the_pulse_of_a_dipole() {
    // Poussée longue devant a / c : p = ρ a³ / (2 c r) · da/dt, ici en moyenne sur les
    // directions (1 / √3).
    let (radius, mass, duration) = (0.1, 32.0, 0.02);
    let modes = Modes::new(&ball(radius, 3), steel(0.0), 2, 1.0).unwrap();
    assert!(modes.modes.is_empty());
    let rate = 1e5;
    let samples = heard(&modes, duration, mass, rate, 1900);
    let slope = |t: f64| {
        let w = PI / duration;
        w * w / 2.0 * (w * t).cos() / mass
    };
    let factor = AIR_DENSITY * radius.powi(3) / (2.0 * SOUND_SPEED) / 3.0_f64.sqrt();
    for i in [300, 600, 1500] {
        // Le rayon retenu vient de la boîte du maillage, un peu plus grande.
        let gap = f64::from(samples[i]) - factor * slope(i as f64 / rate);
        assert!(gap.abs() < 0.05 * factor * slope(0.0), "{i} : {gap}");
    }
}

#[test]
fn the_sound_is_the_sum_over_the_push_and_then_rings_and_dies() {
    let material = steel(2e-3);
    let modes = Modes::new(&ball(0.1, 3), material, 4, 20e3).unwrap();
    let (duration, rate) = (1e-4, 4e6);
    let sound = modes
        .strike(
            &[(DVec3::new(0.0, 0.0, 0.1), DVec3::Z)],
            duration,
            f64::INFINITY,
        )
        .unwrap();
    let mut long = vec![0.0; 12000];
    sound.add_to(&mut long, rate, 0.0);
    // Une poussée est une suite de poussées bien plus courtes.
    let mut sum = vec![0.0_f64; 12000];
    let short = modes
        .strike(
            &[(DVec3::new(0.0, 0.0, 0.1), DVec3::Z)],
            1e-9,
            f64::INFINITY,
        )
        .unwrap();
    let mut one = vec![0.0; 12000];
    // Pris juste après la poussée ; règle des trapèzes : moitié au premier instant.
    short.add_to(&mut one, rate, 1e-9);
    one[0] *= 0.5;
    for i in 0..400 {
        let weight = PI / 800.0 * (PI * i as f64 / 400.0).sin();
        for (total, value) in sum[i..].iter_mut().zip(&one) {
            *total += weight * f64::from(*value);
        }
    }
    let top = long.iter().fold(0.0_f32, |m, x| m.max(x.abs()));
    let gap = long
        .iter()
        .zip(&sum)
        .map(|(a, b)| (f64::from(*a) - b).abs())
        .fold(0.0, f64::max);
    assert!(gap < 0.01 * f64::from(top), "{gap} sur {top}");
    assert!(f64::from(top) <= sound.strength());
    // Reprendre plus tard donne la même suite.
    let mut later = vec![0.0; 4000];
    sound.add_to(&mut later, rate, 2e-3);
    for (a, b) in later.iter().zip(&long[8000..]) {
        assert!((a - b).abs() < 1e-3 * top);
    }
    // Éteint à la fin annoncée.
    let mut end = vec![0.0; 100];
    sound.add_to(&mut end, 48e3, sound.length());
    let left = 1.01e-3 * sound.strength();
    assert!(end.iter().all(|x| f64::from(x.abs()) < left));
}

#[test]
fn the_energy_radiated_equals_the_energy_lost_to_the_air() {
    // Sans perte dans la matière, tout part en son : ∫ 4π r² p² / (ρ c) dt = énergie
    // de vibration reçue, ½ Σ (φ·J)².
    let material = Elastic::new(2000.0, 1e9, 0.3, 0.0).unwrap();
    let modes = Modes::new(&block(DVec3::new(0.1, 0.08, 0.055)), material, 4, 4000.0).unwrap();
    let point = DVec3::new(0.03, 0.05, 0.055);
    let impulse = DVec3::new(0.0, 0.0, 1e-3);
    let sound = modes
        .strike(&[(point, impulse)], 1e-7, f64::INFINITY)
        .unwrap();
    let rate = 1e5;
    let mut samples = vec![0.0; (sound.length() * rate) as usize];
    sound.add_to(&mut samples, rate, 0.0);
    let sent: f64 = samples.iter().map(|p| f64::from(*p).powi(2)).sum::<f64>() * 4.0 * PI
        / (AIR_DENSITY * SOUND_SPEED * rate);
    let given: f64 = modes
        .displacements(point)
        .iter()
        .map(|shape| 0.5 * shape.dot(impulse).powi(2))
        .sum();
    // Matière lourde : des notes plus fines que leurs écarts, dont les puissances
    // s'ajoutent.
    close(sent, given, 0.1);
}

#[test]
fn impossible_data_is_refused() {
    assert!(Elastic::new(0.0, 1e9, 0.3, 0.0).is_err());
    assert!(Elastic::new(1e3, f64::NAN, 0.3, 0.0).is_err());
    assert!(Elastic::new(1e3, 1e9, 0.5, 0.0).is_err());
    assert!(Elastic::new(1e3, 1e9, 0.3, 1.0).is_err());
    let cube = block(DVec3::splat(0.1));
    let inverted: Vec<_> = cube.iter().map(|[a, b, c]| [*a, *c, *b]).collect();
    assert!(Modes::new(&inverted, steel(0.0), 4, 1e4).is_err());
    assert!(Modes::new(&cube[..2], steel(0.0), 4, 1e4).is_err());
    assert!(Modes::new(&[], steel(0.0), 4, 1e4).is_err());
    let modes = Modes::new(&cube, steel(0.0), 3, 2e4).unwrap();
    assert!(
        modes
            .strike(&[(DVec3::ZERO, DVec3::NAN)], 1e-3, 1.0)
            .is_err()
    );
    assert!(modes.strike(&[(DVec3::ZERO, DVec3::Z)], 0.0, 1.0).is_err());
}
