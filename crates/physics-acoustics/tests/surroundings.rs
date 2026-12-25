//! Appuis, forces qui durent et échos. Voir la fiche « Son des chocs ».

use std::f64::consts::PI;

use engine_core::{DQuat, DVec3};
use physics_acoustics::{AIR_DENSITY, Echo, Elastic, Modes, Passage, Room, SOUND_SPEED, Support};

fn cuboid(half: DVec3) -> [(DVec3, f64); 6] {
    [
        (DVec3::X, half.x),
        (-DVec3::X, half.x),
        (DVec3::Y, half.y),
        (-DVec3::Y, half.y),
        (DVec3::Z, half.z),
        (-DVec3::Z, half.z),
    ]
}

/// Triangles d'un pavé.
fn block(half: DVec3) -> Vec<[DVec3; 3]> {
    let mut out = Vec::new();
    for (normal, _) in cuboid(DVec3::ONE) {
        let u = DVec3::new(normal.z, normal.x, normal.y);
        let v = normal.cross(u);
        let corner = |a: f64, b: f64| half * (normal + a * u + b * v);
        let (a, b, c, d) = (
            corner(-1.0, -1.0),
            corner(1.0, -1.0),
            corner(1.0, 1.0),
            corner(-1.0, 1.0),
        );
        out.extend([[a, b, c], [a, c, d]]);
    }
    out
}

fn steel() -> Elastic {
    Elastic::new(7800.0, 2e11, 0.3, 6e-4).unwrap()
}

fn concrete() -> Elastic {
    Elastic::new(2400.0, 17e9, 0.15, 0.01).unwrap()
}

#[test]
fn supports_damp_more_when_loaded_and_never_at_a_node() {
    let half = DVec3::new(0.5, 0.01, 0.01);
    let bar = Modes::new(&block(half), steel(), 8, 3000.0).unwrap();
    let under = |x: f64, load: f64| Support {
        point: DVec3::new(x, 0.0, -0.01),
        normal: DVec3::Z,
        load,
        radius: 0.05,
        other: concrete(),
        loss: 0.0,
    };
    // Les deux premières flexions, l'une verticale et l'autre horizontale : somme.
    let extra = |supports: &[Support]| -> f64 {
        let held = bar.resting_on(supports);
        (0..2)
            .map(|i| held.modes[i].decay - bar.modes[i].decay)
            .sum()
    };
    let end = extra(&[under(0.5, 15.0)]);
    let node = extra(&[under(0.5 - 0.2242, 15.0)]);
    assert!(end > 0.0 && node < 1e-3 * end, "{end} {node}");
    // Contact souple : la perte suit le carré de la raideur, donc charge^(2/3).
    let light = extra(&[under(0.5, 1e-6)]);
    let double = extra(&[under(0.5, 8e-6)]);
    assert!((double / light - 4.0).abs() < 0.01, "{}", double / light);
    assert!((extra(&[under(0.5, 15.0); 2]) / end - 2.0).abs() < 1e-9);
    assert_eq!(extra(&[under(0.5, 0.0)]), 0.0);
    // Un contact qui dissipe lui-même étouffe plus : η k φ² / 2ω de plus s'il est souple.
    let mut lossy = under(0.5, 8e-6);
    lossy.loss = 0.1;
    let modulus = 1.0 / (1.0 / steel().plane_modulus() + 1.0 / concrete().plane_modulus());
    let stiffness = (6.0 * modulus * modulus * 0.05 * 8e-6).cbrt();
    let expected: f64 = (0..2)
        .map(|i| {
            let shape = bar.displacements(lossy.point)[i].z;
            0.1 * stiffness * shape * shape / (2.0 * bar.modes[i].pulsation)
        })
        .sum();
    let found = extra(&[lossy]) - double;
    assert!((found / expected - 1.0).abs() < 0.02, "{found} {expected}");
}

#[test]
fn a_varying_force_shaped_like_a_blow_sounds_like_the_blow() {
    let material = steel();
    let modes = Modes::new(&block(DVec3::new(0.1, 0.08, 0.06)), material, 4, 12e3).unwrap();
    let (rate, duration) = (1e6, 2e-4);
    let push = [(DVec3::new(0.1, 0.05, 0.06), DVec3::Z)];
    let mut blow = vec![0.0_f32; 4000];
    modes
        .strike(&push, duration, 30.0)
        .unwrap()
        .add_to(&mut blow, rate, 0.0);
    let force: Vec<f64> = (0..200)
        .map(|i| PI / (2.0 * duration) * (PI * f64::from(i) / 200.0).sin())
        .collect();
    let long = modes.respond(&push, &force, rate, 30.0, 0.01).unwrap();
    let top = blow.iter().fold(0.0_f32, |m, x| m.max(x.abs()));
    for (a, b) in blow.iter().zip(&long) {
        assert!((a - b).abs() < 0.02 * top, "{a} {b} {top}");
    }
}

#[test]
fn a_wall_and_the_ground_send_back_the_image_sources() {
    let mut room = Room::new(Some((0.0, 0.19)));
    // Mur de 20 × 10 m dont la face est en x = 5.
    room.add(
        7,
        &cuboid(DVec3::new(0.5, 10.0, 5.0)),
        12.0,
        (DVec3::new(5.5, 0.0, 5.0), DQuat::IDENTITY),
        (0.36, 1900.0),
    );
    let (ear, source) = (DVec3::new(0.0, 0.0, 1.5), DVec3::new(2.0, 1.0, 0.5));
    let paths = room.paths(&room.routes(ear), ear, source, None);
    assert_eq!(paths.len(), 4, "{paths:?}");
    assert_eq!(paths[0].bounces, 0);
    let ground = DVec3::new(2.0, 1.0, -0.5);
    let wall = DVec3::new(8.0, 1.0, 0.5);
    let both = DVec3::new(8.0, 1.0, -0.5);
    for (image, kept) in [(ground, 0.9), (wall, 0.8), (both, 0.72)] {
        let distance = (image - ear).length();
        let echo = paths[1..]
            .iter()
            .find(|e| (e.distance - distance).abs() < 1e-9)
            .unwrap();
        assert!((echo.kept - kept).abs() < 1e-12, "{echo:?}");
        assert!((echo.from - (image - ear).normalize()).length() < 1e-9);
    }
    // Loi du panneau fini : f = c a* / (2 S cos θ), sur 200 m².
    let echo = paths.iter().find(|e| (e.kept - 0.8).abs() < 1e-9).unwrap();
    let cosine = 8.0 / echo.distance;
    let first = 5.0 / cosine;
    let span = 2.0 * first * (echo.distance - first) / echo.distance;
    let expected = SOUND_SPEED * span / (2.0 * 200.0 * cosine);
    assert!(
        (echo.lowest / expected - 1.0).abs() < 1e-6,
        "{echo:?} {expected}"
    );
    // Un écran entre le mur et la source coupe l'écho ; la source elle-même, non.
    room.add(
        8,
        &cuboid(DVec3::new(0.05, 0.5, 5.0)),
        6.0,
        (DVec3::new(3.0, 1.0, 5.0), DQuat::IDENTITY),
        (0.0, 1900.0),
    );
    let count = |own| {
        let echoes = room.paths(&room.routes(ear), ear, source, own);
        let wall = (wall - ear).length();
        echoes
            .iter()
            .filter(|e| (e.distance - wall).abs() < 1e-9)
            .count()
    };
    assert_eq!((count(None), count(Some(8))), (0, 1));
}

#[test]
fn a_wall_of_blocks_is_one_face_and_parallel_walls_flutter() {
    let half = DVec3::new(0.25, 0.5, 0.5);
    let mut blocks = Room::new(None);
    for row in 0..4 {
        for column in 0..4 {
            let center = DVec3::new(3.25, f64::from(column) - 1.5, f64::from(row) - 1.5);
            blocks.add(
                10 * row as u64 + column as u64,
                &cuboid(half),
                half.length(),
                (center, DQuat::IDENTITY),
                (0.0, 1900.0),
            );
        }
    }
    let ear = DVec3::ZERO;
    let source = DVec3::new(1.0, 0.1, 0.2);
    let paths = blocks.paths(&blocks.routes(ear), ear, source, None);
    assert_eq!(paths.len(), 2, "{paths:?}");
    // 16 m² ensemble : la même limite qu'un mur d'un bloc.
    let mut whole = Room::new(None);
    let size = DVec3::new(0.25, 2.0, 2.0);
    let at = (DVec3::new(3.25, 0.0, 0.0), DQuat::IDENTITY);
    whole.add(1, &cuboid(size), size.length(), at, (0.0, 1900.0));
    let same = whole.paths(&whole.routes(ear), ear, source, None);
    assert!((same[1].lowest / paths[1].lowest - 1.0).abs() < 1e-9);

    // Deux murs parallèles : l'écho flotte entre eux, un chemin par suite de rebonds.
    let wide = DVec3::new(0.5, 50.0, 50.0);
    let mut canyon = Room::new(None);
    for (id, x) in [(1, -3.5), (2, 3.5)] {
        let at = (DVec3::new(x, 0.0, 0.0), DQuat::IDENTITY);
        canyon.add(id, &cuboid(wide), wide.length(), at, (0.0, 1900.0));
    }
    let paths = canyon.paths(&canyon.routes(ear), ear, source, None);
    // Deux suites (premier mur à gauche ou à droite) par nombre de rebonds, de 1 à 6.
    assert_eq!(paths.len(), 13, "{}", paths.len());
}

/// Amplitude d'une note après ce chemin.
fn heard(echo: &Echo, frequency: f64) -> f64 {
    let rate = 48e3;
    let note: Vec<f32> = (0..24_000)
        .map(|i| (2.0 * PI * frequency * f64::from(i) / rate).sin() as f32)
        .collect();
    let out = echo.filter(&note, rate);
    // Régime établi : la dernière moitié de la note.
    let power: f64 = out[12_000..24_000]
        .iter()
        .map(|&p| f64::from(p).powi(2))
        .sum();
    (power / 6000.0).sqrt()
}

/// Mur mince posé en travers de l'axe `x`, de demi-largeur et hauteur données.
fn screen(ground: Option<(f64, f64)>, half_width: f64, low: f64, high: f64) -> Room {
    let mut room = Room::new(ground);
    let half = DVec3::new(0.001, half_width, 0.5 * (high - low));
    let at = (DVec3::new(0.0, 0.0, 0.5 * (low + high)), DQuat::IDENTITY);
    room.add(1, &cuboid(half), half.length(), at, (0.0, 1900.0));
    room
}

fn direct(room: &Room, ear: DVec3, source: DVec3) -> Vec<Echo> {
    let routes = room.routes(ear);
    let mut paths = room.paths(&routes, ear, source, None);
    paths.retain(|path| path.bounces == 0);
    paths
}

#[test]
fn a_long_wall_muffles_like_the_edge_of_a_half_plane() {
    // Écran très large dont le dessus dépasse l'axe de 1 m. La formule suppose des
    // points éloignés : à 4 m, elle ne vaut plus dans les graves.
    for (away, lowest) in [(20.0, 0.0), (4.0, 500.0)] {
        let room = screen(None, 2000.0, -2000.0, 1.0);
        let (ear, source) = (-away * DVec3::X, away * DVec3::X);
        let paths = direct(&room, ear, source);
        assert_eq!(paths.len(), 2);
        let around = &paths[1];
        let detour = 2.0 * (away * away + 1.0_f64).sqrt() - 2.0 * away;
        assert!((around.distance - 2.0 * away - detour).abs() < 2e-3);
        let top = DVec3::new(away, 0.0, 1.0).normalize();
        assert!((around.from - top).length() < 1e-3);
        // Fresnel : (1/2π) |∫ exp(i k δ sec² φ) dφ| sur le demi-tour ouvert.
        for frequency in [60.0, 250.0, 1000.0, 4000.0] {
            let phase = 2.0 * PI * frequency * detour / SOUND_SPEED;
            let steps = 400_000;
            let (mut re, mut im) = (0.0, 0.0);
            for i in 0..steps {
                let angle = PI * ((f64::from(i) + 0.5) / f64::from(steps) - 0.5);
                let turn = phase * angle.tan().powi(2);
                // Les oscillations les plus rapides ont une moyenne nulle.
                if turn < 1e4 {
                    re += turn.cos();
                    im += turn.sin();
                }
            }
            let theory = -20.0 * (0.5 * f64::hypot(re, im) / f64::from(steps)).log10();
            let found = -20.0 * heard(around, frequency).log10();
            let empirical = 10.0 * (3.0 + 40.0 * frequency * detour / SOUND_SPEED).log10();
            println!(
                "{away} m, {frequency} Hz : {found:.1} dB, Fresnel {theory:.1}, Maekawa {empirical:.1}"
            );
            assert!(frequency < lowest || (found - theory).abs() < 1.0);
        }
    }
}

#[test]
fn a_heavy_wall_lets_little_through() {
    let room = screen(None, 500.0, -500.0, 500.0);
    let (ear, source) = (DVec3::new(-4.0, 0.0, 0.0), DVec3::new(4.0, 0.0, 0.0));
    let paths = direct(&room, ear, source);
    let Passage::Through(mass) = paths[0].passage else {
        panic!("{paths:?}")
    };
    // 2 mm, grossis de 1 mm de chaque côté.
    assert!((mass - 7.6).abs() < 1e-9);
    for frequency in [100.0, 1000.0] {
        let ratio = PI * frequency * mass / (AIR_DENSITY * SOUND_SPEED);
        let gap = heard(&paths[0], frequency) * (1.0 + ratio * ratio).sqrt();
        assert!((gap - 1.0).abs() < 0.01, "{frequency} {gap}");
    }
}

#[test]
fn a_small_obstacle_hides_nothing_and_the_ground_closes_the_way_under() {
    let (ear, source) = (DVec3::new(-2.0, 0.0, 0.5), DVec3::new(2.0, 0.0, 0.5));
    // Petite plaque : les graves passent en entier, par tous les côtés.
    let small = direct(&screen(None, 0.1, 0.4, 0.6), ear, source);
    let low = heard(&small[1], 100.0);
    assert!((low - 1.0).abs() < 0.02, "{low}");
    // Mur posé au sol : rien ne passe dessous.
    let wall = direct(&screen(Some((0.0, 0.0)), 3.0, 0.0, 2.0), ear, source);
    assert!(wall[1].from.z > 0.0);
    // Le dessus et les côtés interfèrent : une note seule peut tomber dans un creux.
    let band = |center: f64| {
        let power: f64 = (0..32)
            .map(|i| heard(&wall[1], center * 2f64.powf(f64::from(i) / 32.0 - 0.5)).powi(2))
            .sum();
        (power / 32.0).sqrt()
    };
    let (low, high) = (band(125.0), band(4000.0));
    println!("octaves de 125 et 4000 Hz : {low:.3} {high:.3}");
    assert!(low < 0.6 && high < 0.5 * low, "{low} {high}");
    // Un trou de souris n'existe pas dans un mur sans fin ni une boîte fermée.
    let mut closed = Room::new(Some((0.0, 0.0)));
    for (id, center, half) in [
        (1, DVec3::new(1.0, 0.0, 1.0), DVec3::new(0.1, 1.1, 1.0)),
        (2, DVec3::new(3.0, 0.0, 1.0), DVec3::new(0.1, 1.1, 1.0)),
        (3, DVec3::new(2.0, 1.0, 1.0), DVec3::new(1.1, 0.1, 1.0)),
        (4, DVec3::new(2.0, -1.0, 1.0), DVec3::new(1.1, 0.1, 1.0)),
        (5, DVec3::new(2.0, 0.0, 2.1), DVec3::new(1.1, 1.1, 0.1)),
    ] {
        let at = (center, DQuat::IDENTITY);
        closed.add(id, &cuboid(half), half.length(), at, (0.0, 1900.0));
    }
    let boxed = direct(&closed, ear, source);
    assert_eq!(boxed.len(), 1, "{boxed:?}");
}

#[test]
fn a_wall_of_blocks_hides_like_one_wall() {
    let (ear, source) = (DVec3::new(-3.0, 0.2, 1.0), DVec3::new(3.0, 0.1, 0.5));
    let half = DVec3::new(0.1, 0.25, 0.125);
    let mut blocks = Room::new(Some((0.0, 0.0)));
    for i in 0..200_u32 {
        let (row, column) = (i / 10, i % 10);
        let center = DVec3::new(
            0.0,
            0.5 * f64::from(column) - 2.25,
            0.125 + 0.25 * f64::from(row),
        );
        let at = (center, DQuat::IDENTITY);
        blocks.add(i.into(), &cuboid(half), half.length(), at, (0.0, 1900.0));
    }
    let size = DVec3::new(0.1, 2.5, 2.5);
    let mut whole = Room::new(Some((0.0, 0.0)));
    let at = (DVec3::new(0.0, 0.0, 2.5), DQuat::IDENTITY);
    whole.add(1, &cuboid(size), size.length(), at, (0.0, 1900.0));
    let (many, one) = (direct(&blocks, ear, source), direct(&whole, ear, source));
    assert_eq!((many.len(), one.len()), (2, 2));
    assert!((many[1].distance - one[1].distance).abs() < 5e-3);
    let gap = heard(&many[1], 500.0) / heard(&one[1], 500.0);
    assert!((gap - 1.0).abs() < 0.03, "{gap}");
}
