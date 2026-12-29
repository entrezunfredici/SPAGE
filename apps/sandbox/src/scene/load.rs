//! Ce que le jeu doit simuler sans ralentir : mesure de scènes représentatives.
//!
//! ```sh
//! cargo test --release -p sandbox game_load -- --ignored --nocapture
//! JEU=eboulis cargo test --release -p sandbox game_load -- --ignored --nocapture
//! ECO=1 cargo test --release -p sandbox game_load -- --ignored --nocapture
//! ```
//!
//! `ECO=1` joue en mode éco. Les débris n'agissent pas sur le reste : l'énergie et
//! les recouvrements sont alors ceux des autres pièces.
//!
//! Chaque scène à chocs est jouée sur plusieurs départs décalés de quelques
//! millimètres : une trajectoire seule ne juge rien, son coût varie d'un facteur
//! cent. La **vitesse au pire quart de seconde** est ce que le joueur ressent ;
//! une moyenne la cacherait. Les durées dépendent de la machine : elles sont
//! affichées, comparées à l'objectif, mais ne font pas échouer le test. La
//! physique, si.

use std::hash::{DefaultHasher, Hash, Hasher};
use std::time::Instant;

use super::*;

/// Départs différents par scène à chocs.
const DRAWS: u32 = 5;
/// Pas d'un quart de seconde de jeu.
const QUARTER: usize = 30;
/// Vitesse voulue au pire quart de seconde, en % du temps réel.
const GOAL: f64 = 90.0;
/// Recouvrement toléré entre deux pièces, en m.
const OVERLAP: f64 = 1e-3;
/// Énergie qu'un pas peut créer, relative à la plus grande énergie cinétique vue.
const GAIN: f64 = 1e-6;

/// Une scène de charge : nom, départs, pas mesurés, construction.
type Load = (&'static str, u32, usize, fn(f64) -> Scene);

const LOADS: [Load; 9] = [
    ("mur-libre-48", DRAWS, 240, |shift| loose_wall(8, 6, shift)),
    ("eboulis-50", DRAWS, 360, |shift| heap(50, shift)),
    ("eboulis-100", DRAWS, 240, |shift| heap(100, shift)),
    ("macon-60-repos", 1, 60, |_| masonry(10, 6)),
    ("macon-100-repos", 1, 60, |_| masonry(10, 10)),
    ("macon-60-choc", DRAWS, 120, |shift| {
        let mut scene = masonry(10, 6);
        balls(&mut scene, 1.0, 0.6, shift);
        scene
    }),
    ("bloc-brise", DRAWS, 360, spiked_block),
    ("murs-beton-verre", DRAWS, 240, stacked_walls),
    ("decor-3000", 1, 120, |_| sleeping_town(3000)),
];

fn empty() -> Scene {
    let mut scene = Scene::new(Kind::Site).unwrap();
    scene.set_eco(std::env::var("ECO").is_ok_and(|eco| eco == "1"));
    scene
}

/// Vrai pour un morceau simplifié par le mode éco.
fn is_debris(scene: &Scene, id: PartId) -> bool {
    let body = scene.structures.body(id);
    body.is_some_and(|body| scene.simulation.is_debris(body))
}

fn run(scene: &mut Scene, steps: u32) {
    for _ in 0..steps {
        scene.step().unwrap();
    }
}

/// Trois boules de 20 kg à 12 m/s, à travers un mur placé en `y = 3`.
fn balls(scene: &mut Scene, spacing: f64, height: f64, shift: f64) {
    for i in -1..=1 {
        let from = DVec3::new(f64::from(i) * spacing + shift, 1.5, height);
        scene.ball(from, DVec3::Y * 12.0).unwrap();
    }
}

/// Mur de cubes simplement posés, percuté.
fn loose_wall(columns: i32, rows: i32, shift: f64) -> Scene {
    let mut scene = empty();
    for row in 0..rows {
        for column in 0..columns {
            let x = (f64::from(column) - f64::from(columns - 1) / 2.0) * 0.42;
            let at = DVec3::new(x, 3.0, 0.2 + 0.4 * f64::from(row));
            scene.add(cube(at, 0.4, BRICK).unwrap(), &[]).unwrap();
        }
    }
    run(&mut scene, 60);
    balls(&mut scene, 0.8, 0.2 * f64::from(rows), shift);
    scene
}

/// Cubes, boules et cylindres versés en couches de 25.
fn heap(count: i32, shift: f64) -> Scene {
    let mut scene = empty();
    for i in 0..count {
        let (column, row, layer) = (i % 5, i / 5 % 5, i / 25);
        let at = DVec3::new(
            f64::from(column) * 0.5 - 5.0 + (0.1 + shift) * f64::from(layer % 3),
            f64::from(row) * 0.5 + (0.07 + shift) * f64::from(layer % 2),
            0.4 + 0.6 * f64::from(layer),
        );
        let spawn = match i % 3 {
            0 => cube(at, 0.36, BRICK),
            1 => decor(at, Form::Sphere, DVec3::splat(0.4), BLUE),
            _ => decor(at, Form::Cylinder, DVec3::new(0.36, 0.36, 0.4), GREEN),
        };
        scene.add(spawn.unwrap(), &[]).unwrap();
    }
    scene
}

/// Mur de briques de 40 × 20 × 20 cm en quinconce, au mortier.
fn masonry(columns: i32, rows: i32) -> Scene {
    let mut scene = empty();
    let brush = Brush {
        material: material("BRIQUE"),
        size: DVec3::new(0.4, 0.2, 0.2),
        snap: false,
        ..Brush::default()
    };
    for row in 0..rows {
        for column in 0..columns {
            let x = (f64::from(column) - f64::from(columns - 1) / 2.0) * 0.4005
                + 0.2 * f64::from(row % 2);
            let at = DVec3::new(x, 3.0, 0.1005 + 0.2005 * f64::from(row));
            let mut pending = scene.pending(brush, brush.model().unwrap(), at);
            pending.prefer(Fixing::Mortar);
            scene.confirm(pending).unwrap();
        }
    }
    assert!(scene.structures.joints() as i32 >= columns * (rows - 1));
    run(&mut scene, 10);
    scene
}

/// Bloc de béton de 80 cm lâché de 5 m sur une pyramide.
fn spiked_block(shift: f64) -> Scene {
    let mut scene = empty();
    let concrete = material("BETON");
    let spike = Brush {
        form: Form::Pyramid,
        sides: 4,
        size: DVec3::new(0.4, 0.4, 0.6),
        material: concrete,
        snap: false,
        ..Brush::default()
    };
    let at = DVec3::new(-2.0, 0.0, 0.301);
    let pending = scene.pending(spike, spike.model().unwrap(), at);
    scene.confirm(pending).unwrap();
    run(&mut scene, 60);
    let model = model(Form::Block, DVec3::splat(0.8), 6).unwrap();
    let block = Spawn {
        position: DVec3::new(-2.0 + shift, 0.0, 5.0),
        orientation: DQuat::IDENTITY,
        velocity: DVec3::ZERO,
        mass: concrete.density * model.volume,
        model,
        color: concrete.color,
        material: concrete,
        brush: None,
    };
    scene.add(block, &[]).unwrap();
    scene
}

/// Six murs de béton de 3 m posés les uns sur les autres, percutés par une
/// boule de verre de 1 m (1,3 t) à 15 m/s, la vitesse d'une descente de 11 m.
fn stacked_walls(shift: f64) -> Scene {
    let mut scene = empty();
    let mut place = |name: &str, form: Form, size: DVec3, at: DVec3, velocity: DVec3| {
        let material = material(name);
        let model = model(form, size, 6).unwrap();
        let spawn = Spawn {
            position: at,
            orientation: DQuat::IDENTITY,
            velocity,
            mass: material.density * model.volume,
            model,
            color: material.color,
            material,
            brush: None,
        };
        scene.add(spawn, &[]).unwrap();
    };
    for row in 0..6 {
        let at = DVec3::new(0.0, 3.0, 0.5 + f64::from(row));
        place(
            "BETON",
            Form::Block,
            DVec3::new(3.0, 0.3, 1.0),
            at,
            DVec3::ZERO,
        );
    }
    let from = DVec3::new(0.3 + shift, 1.5, 1.2);
    place("VERRE", Form::Sphere, DVec3::ONE, from, DVec3::Y * 15.0);
    scene
}

/// Grand décor immobile, puis une boule.
fn sleeping_town(count: i32) -> Scene {
    let mut scene = empty();
    let side = f64::from(count).sqrt().ceil() as i32;
    for i in 0..count {
        let (column, row) = (f64::from(i % side), f64::from(i / side));
        let at = DVec3::new(column * 0.8 - 30.0, row * 0.8 + 3.0, 0.2);
        scene.add(cube(at, 0.4, SAND).unwrap(), &[]).unwrap();
    }
    run(&mut scene, 180);
    assert_eq!(scene.view().asleep(), scene.len());
    let from = DVec3::new(-30.0, 1.5, 0.3);
    scene.ball(from, DVec3::Y * 12.0).unwrap();
    scene
}

/// Énergies cinétique et mécanique, en J, débris exclus.
fn energy(scene: &Scene) -> (f64, f64) {
    let simulation = &scene.simulation;
    let (mut kinetic, mut potential) = (0.0, 0.0);
    for id in simulation.bodies() {
        let Some(body) = simulation.body(id).filter(|_| !simulation.is_debris(id)) else {
            continue;
        };
        let mass = body.mass().0;
        kinetic += 0.5 * mass * body.velocity().0.length_squared();
        potential -= mass * GRAVITY.dot(body.position().0);
        if let (Some(rotation), Some(properties)) = (
            simulation.rotation(id),
            simulation.shape(id).and_then(|s| s.mass_properties()),
        ) {
            let spin = rotation.orientation.inverse() * rotation.angular_velocity;
            kinetic += 0.5 * mass * spin.dot(properties.inertia * spin);
        }
    }
    (kinetic, kinetic + potential)
}

/// Plus grand recouvrement entre deux pièces de corps différents, en m, débris
/// exclus.
fn overlap(scene: &Scene) -> f64 {
    let mut placed: Vec<_> = scene
        .objects
        .iter()
        .filter(|&(&id, _)| !is_debris(scene, id))
        .filter_map(|(&id, object)| {
            let (at, turn) = scene.placed(id)?;
            let (low, high) = bounds(object.shape.as_ref(), at, turn);
            Some((
                scene.structures.body(id),
                &object.shape,
                at,
                turn,
                low,
                high,
            ))
        })
        .collect();
    placed.sort_by(|a, b| a.4.x.total_cmp(&b.4.x));
    let mut worst = 0.0_f64;
    for (i, (body, shape, at, turn, low, high)) in placed.iter().enumerate() {
        for (other, b, p, q, min, max) in &placed[i + 1..] {
            if min.x > high.x {
                break;
            }
            let apart = min.y > high.y || max.y < low.y || min.z > high.z || max.z < low.z;
            if apart || body == other {
                continue;
            }
            if let Some((gap, _)) = shape_gap((shape.as_ref(), *at, *turn), (b.as_ref(), *p, *q)) {
                worst = worst.max(-gap);
            }
        }
    }
    worst
}

/// Ce qu'un départ a donné.
struct Played {
    /// Durée de chaque pas, en ms.
    times: Vec<f64>,
    /// Vitesse du pire quart de seconde, en % du temps réel.
    pace: f64,
    overlap: f64,
    /// Plus grande énergie créée en un pas, et plus grande énergie cinétique.
    gain: f64,
    kinetic: f64,
    pieces: usize,
}

fn play(mut scene: Scene, steps: usize, hash: &mut DefaultHasher) -> Played {
    let mut times = Vec::with_capacity(steps);
    let (mut deepest, mut gain) = (0.0_f64, 0.0_f64);
    let (mut fastest, mut last) = energy(&scene);
    for step in 0..steps {
        let start = Instant::now();
        scene.step().unwrap();
        times.push(1e3 * start.elapsed().as_secs_f64());
        let (kinetic, total) = energy(&scene);
        gain = gain.max(total - last);
        (fastest, last) = (fastest.max(kinetic), total);
        // Hors chronométrage, et de temps en temps : c'est long.
        if step % 10 == 9 {
            deepest = deepest.max(overlap(&scene));
        }
    }
    for body in scene.view().drawn(false) {
        let (p, q) = (body.position, body.orientation);
        assert!(p.is_finite() && p.z > -0.01, "pièce sous le sol : {p}");
        for value in [p.x, p.y, p.z, q.x, q.y, q.z, q.w] {
            value.to_bits().hash(hash);
        }
    }
    let slowest = times
        .windows(QUARTER)
        .map(|quarter| quarter.iter().sum::<f64>())
        .fold(0.0, f64::max);
    let real = 1e3 * TIME_STEP * QUARTER as f64;
    Played {
        times,
        pace: (100.0 * real / slowest).min(100.0),
        overlap: deepest,
        gain,
        kinetic: fastest,
        pieces: scene.len(),
    }
}

#[test]
#[ignore = "mesure de performance, à lancer seule et en --release"]
fn game_load() {
    let wanted = std::env::var("JEU").unwrap_or_default();
    println!(
        "| Scène | Pièces | Médiane (ms) | p95 | Pire pas | Vitesse au pire quart de s : pire départ | départ médian | Objectif | Recouvrement (m) | Énergie créée (J) | Empreinte |"
    );
    println!("|---|---|---|---|---|---|---|---|---|---|---|");
    let mut faults = Vec::new();
    for (name, draws, steps, build) in LOADS {
        if !name.contains(&wanted) {
            continue;
        }
        let mut hash = DefaultHasher::new();
        let played: Vec<Played> = (0..draws)
            .map(|draw| {
                let shift = 4e-3 * (f64::from(draw) - f64::from(draws / 2));
                play(build(shift), steps, &mut hash)
            })
            .collect();
        let sorted = |values: &mut dyn Iterator<Item = f64>| {
            let mut values: Vec<f64> = values.collect();
            values.sort_by(f64::total_cmp);
            values
        };
        let times = sorted(&mut played.iter().flat_map(|p| p.times.iter().copied()));
        let paces = sorted(&mut played.iter().map(|p| p.pace));
        let deepest = played.iter().map(|p| p.overlap).fold(0.0, f64::max);
        let gain = played.iter().map(|p| p.gain).fold(0.0, f64::max);
        println!(
            "| {name} | {} | {:.2} | {:.1} | {:.0} | {:.0} % | {:.0} % | {} | {deepest:.1e} | {gain:.1e} | `{:016x}` |",
            played.iter().map(|p| p.pieces).max().unwrap_or(0),
            times[times.len() / 2],
            times[times.len() * 95 / 100],
            times[times.len() - 1],
            paces[0],
            paces[paces.len() / 2],
            if paces[0] >= GOAL {
                "atteint"
            } else {
                "manqué"
            },
            hash.finish(),
        );
        if deepest > OVERLAP {
            faults.push(format!("{name} : recouvrement de {deepest} m"));
        }
        for p in &played {
            if p.gain > GAIN * p.kinetic.max(1.0) {
                faults.push(format!("{name} : {} J créés sur {}", p.gain, p.kinetic));
            }
        }
    }
    assert!(faults.is_empty(), "{faults:#?}");
}

/// Immeuble de deux travées de 3 m : poteaux et dalles en béton scellés,
/// façades en brique au mortier.
fn building(storeys: i32) -> Scene {
    const STOREY: f64 = 2.8;
    const SLAB: f64 = 0.25;
    let mut scene = empty();
    let mut place = |name: &str, size: DVec3, at: DVec3, fixing: Fixing| {
        let brush = Brush {
            material: material(name),
            // Un joint d'un demi-millimètre, comme pour les murs maçonnés.
            size: size - DVec3::splat(5e-4),
            snap: false,
            ..Brush::default()
        };
        let mut pending = scene.pending(brush, brush.model().unwrap(), at);
        pending.prefer(fixing);
        // Fondations.
        for contact in &mut pending.contacts {
            if contact.lead == Support::Ground {
                contact.set(Fixing::Anchor);
            }
        }
        scene.confirm(pending).unwrap();
    };
    for storey in 0..storeys {
        let floor = f64::from(storey) * STOREY;
        let height = STOREY - SLAB;
        let middle = floor + 0.5 * height;
        for side in [-1.5, 1.5] {
            for column in -1..=1 {
                let at = DVec3::new(3.0 * f64::from(column), side, middle);
                place("BETON", DVec3::new(0.4, 0.4, height), at, Fixing::Cement);
            }
            for bay in [-1.5, 1.5] {
                let at = DVec3::new(bay, side, middle);
                place("BRIQUE", DVec3::new(2.6, 0.2, height), at, Fixing::Mortar);
            }
        }
        for bay in [-1.6, 1.6] {
            let at = DVec3::new(bay, 0.0, floor + STOREY - 0.5 * SLAB);
            place("BETON", DVec3::new(3.2, 3.4, SLAB), at, Fixing::Cement);
        }
    }
    scene
}

/// Écart dû au mode éco sur les chocs groupés ([`Simulation::set_elastic_effort`]),
/// seul : éboulis de 100 pièces qui rebondissent, avec et sans la borne.
#[test]
#[ignore = "long : 8 éboulis, à lancer en --release"]
fn a_bounded_elastic_effort_keeps_heaps_alike() {
    let play = |shift: f64, bounded: bool| {
        let mut scene = heap(100, shift);
        // Cette borne n'agit que dans le calcul ordinaire.
        scene.simulation.stop_fast_contacts();
        scene.simulation.stop_elastic_effort();
        if bounded {
            scene.simulation.set_elastic_effort(ELASTIC_ECO);
        }
        let (mut last, mut gain, mut deepest) = (f64::INFINITY, 0.0_f64, 0.0_f64);
        for step in 0..240 {
            scene.step().unwrap();
            let (_, total) = energy(&scene);
            gain = gain.max(total - last);
            last = total;
            if step % 10 == 0 {
                deepest = deepest.max(overlap(&scene));
            }
        }
        let heights: Vec<f64> = scene.view().drawn(false).map(|d| d.position.z).collect();
        let mean = heights.iter().sum::<f64>() / heights.len() as f64;
        (mean, last, gain, deepest)
    };
    let mut touched = false;
    let mut drift = 0.0;
    for draw in 0..4 {
        let shift = 4e-3 * f64::from(draw);
        let (exact, bounded) = (play(shift, false), play(shift, true));
        touched |= exact != bounded;
        drift += (bounded.0 - exact.0) / 4.0;
        println!(
            "départ {draw} : sans {exact:?}, avec {bounded:?} (hauteur, énergie, gain, creux)"
        );
        assert!(bounded.2 <= 0.1, "{} J créés en un pas", bounded.2);
        assert!(bounded.3 <= 1e-5, "recouvrement de {} m", bounded.3);
    }
    assert!(touched, "la borne n'a jamais servi");
    assert!(drift.abs() <= 0.02, "hauteur moyenne changée de {drift} m");
}

/// Effondrement d'un immeuble dont on retire, d'un côté, les poteaux et les
/// façades du rez-de-chaussée. `ETAGES=<n>` (3 par défaut), `DEMIS=<n>` : durée en
/// demi-secondes (4 par défaut).
///
/// ```sh
/// cargo test --release -p sandbox building_collapse -- --ignored --nocapture
/// ```
#[test]
#[ignore = "mesure de performance, à lancer seule et en --release"]
fn building_collapse() {
    let storeys = std::env::var("ETAGES").map_or(3, |n| n.parse().unwrap());
    let mut scene = building(storeys);
    if std::env::var("ECO").is_ok() {
        scene.set_eco(true);
    }
    // Du côté démoli : l'autre moitié, ancrée, peut rester debout.
    let top = |scene: &Scene| {
        let view = scene.view();
        let places = view.drawn(false).map(|d| d.position);
        places
            .filter(|p| p.x < -1.0)
            .map(|p| p.z)
            .fold(0.0, f64::max)
    };
    let (whole, height) = (scene.len(), top(&scene));
    run(&mut scene, 120);
    assert_eq!(scene.len(), whole, "l'immeuble intact s'est cassé");
    assert!(
        (top(&scene) - height).abs() < 0.01,
        "il ne tient pas debout"
    );

    let supports: Vec<PartId> = scene
        .objects
        .keys()
        .copied()
        .filter(|&id| {
            scene
                .placed(id)
                .is_some_and(|(at, _)| at.z < 1.5 && at.x < -1.0)
        })
        .collect();
    assert_eq!(supports.len(), 4);
    for id in supports {
        scene.remove_part(id).unwrap();
    }
    println!(
        "| Temps (s) | Pièces | Côté démoli, sommet (m) | Pas moyen (ms) | Pire pas | Vitesse | Énergie créée (J) | Recouvrement (m) |"
    );
    println!("|---|---|---|---|---|---|---|---|");
    // Toutes les pièces comptent, ancrées ou non : [`energy`] ne voit que les
    // corps mobiles, et prendrait un morceau qui se détache pour de l'énergie.
    let energies = |scene: &Scene| {
        let potential: f64 = scene
            .objects
            .iter()
            .filter(|&(&id, _)| !is_debris(scene, id))
            .filter_map(|(&id, object)| Some((object.mass, scene.placed(id)?.0)))
            .map(|(mass, at)| -mass * GRAVITY.dot(at))
            .sum();
        let kinetic = energy(scene).0;
        (kinetic, kinetic + potential)
    };
    let (_, start) = energies(&scene);
    let (mut last, mut fastest) = (start, 0.0_f64);
    let (mut created, mut deepest, mut spent) = (0.0_f64, 0.0_f64, 0.0);
    let real = 1e3 * TIME_STEP;
    let duration = std::env::var("DEMIS").map_or(4, |n| n.parse().unwrap());
    for half in 1..=duration {
        let (mut total, mut worst, mut gain) = (0.0, 0.0_f64, 0.0_f64);
        for _ in 0..60 {
            let clock = Instant::now();
            scene.step().unwrap();
            let time = 1e3 * clock.elapsed().as_secs_f64();
            (total, worst) = (total + time, worst.max(time));
            let (kinetic, now) = energies(&scene);
            fastest = fastest.max(kinetic);
            gain = gain.max(now - last);
            last = now;
        }
        let over = overlap(&scene);
        println!(
            "| {:.1} | {} | {:.2} | {:.1} | {worst:.0} | {:.0} % | {gain:.1} | {over:.1e} |",
            0.5 * f64::from(half),
            scene.len(),
            top(&scene),
            total / 60.0,
            (6e3 * real / total).min(100.0),
        );
        (created, deepest, spent) = (created.max(gain), deepest.max(over), spent + total);
    }
    println!(
        "{:.1} s d'effondrement calculées en {:.1} s ; énergie dissipée : {:.0} kJ, cinétique au plus : {:.0} kJ",
        0.5 * f64::from(duration),
        1e-3 * spent,
        1e-3 * (start - last),
        1e-3 * fastest
    );
    // En masse : un bout de toit peut rester posé sur la moitié debout, ou en
    // glisser au moment de la mesure.
    let (mut up, mut all) = (0.0, 0.0);
    for (&id, object) in &scene.objects {
        if let Some((at, _)) = scene.placed(id).filter(|(at, _)| at.x < -1.0) {
            all += object.mass;
            up += if at.z > height - 1.0 {
                object.mass
            } else {
                0.0
            };
        }
    }
    println!("resté en haut du côté démoli : {:.1} %", 100.0 * up / all);
    assert!(up < 0.05 * all, "rien ne s'est effondré");
    assert!(created <= GAIN * fastest, "{created} J créés en un pas");
    assert!(deepest <= OVERLAP, "recouvrement de {deepest} m");
}

/// Cube de tungstène de côté `side` lâché de `drop` sur une pointe, au pied d'un
/// pilier de 100 m ancré au sol : partie jouée par le responsable le 26 décembre
/// 2026, matières supposées (`stone` : le pilier et la pointe).
fn pillar(stone: &str, drop: f64, side: f64, precision: u8) -> Scene {
    let mut scene = empty();
    scene.set_precision(Precision::new(precision));
    let mut place = |form: Form, size: DVec3, at: DVec3| {
        let brush = Brush {
            form,
            sides: 4,
            material: material(stone),
            size,
            snap: false,
            ..Brush::default()
        };
        let mut pending = scene.pending(brush, brush.model().unwrap(), at);
        for contact in &mut pending.contacts {
            if contact.lead == Support::Ground {
                contact.set(Fixing::Anchor);
            }
        }
        scene.confirm(pending).unwrap();
    };
    place(
        Form::Cylinder,
        DVec3::new(1.2, 1.2, 100.0),
        DVec3::new(0.0, 6.0, 50.0005),
    );
    place(
        Form::Pyramid,
        DVec3::new(1.0, 1.0, 1.5),
        DVec3::new(0.0, 4.0, 0.7505),
    );
    run(&mut scene, 120);
    assert_eq!(
        scene.objects.values().filter(|o| o.brush.is_some()).count(),
        2,
        "le pilier intact s'est cassé"
    );
    let heavy = material("TUNGSTENE");
    let model = model(Form::Block, DVec3::splat(side), 6).unwrap();
    let spawn = Spawn {
        position: DVec3::new(0.0, 4.0, 1.6 + drop + 0.5 * side),
        orientation: DQuat::IDENTITY,
        velocity: DVec3::ZERO,
        mass: heavy.density * model.volume,
        model,
        color: heavy.color,
        material: heavy,
        brush: None,
    };
    scene.add(spawn, &[]).unwrap();
    scene
}

#[test]
fn the_slices_of_a_broken_pillar_stop_breaking() {
    // Les tranches restent empilées. Le solveur ne garde que quelques points
    // d'appui par face : sans la règle des pièces serrées, il tordait des
    // plaques immobiles, qui se débitaient sans fin (plus de 100 pièces ici).
    let mut scene = pillar("BETON", 10.0, 1.8, 3);
    for _ in 0..42 {
        run(&mut scene, 10);
        assert!(scene.len() <= 40, "{} pièces", scene.len());
    }
    assert!(scene.len() > 3, "le pilier n'a pas été touché");
    // Immobile, la pile s'endort malgré le reste de vitesse que laissent les
    // appuis d'une colonne de 100 m, pris à chaque pas pour un choc.
    run(&mut scene, 360);
    let (asleep, all) = (
        scene.simulation.sleeping_bodies(),
        scene.simulation.bodies().count(),
    );
    assert!(2 * asleep > all, "{asleep} endormis sur {all}");
}

/// Coût de la chute du cube au pied du pilier, voir [`pillar`].
/// `MATIERE=<nom>` (pilier et pointe, `BETON` par défaut), `HAUT=<m>` (chute, 10
/// par défaut), `CUBE=<m>` (1,8 par défaut), `CRAN=<n>` (précision, 3 par défaut),
/// `CALCUL=<s>` : durée de calcul au bout de laquelle la mesure s'arrête (45).
///
/// ```sh
/// cargo test --release -p sandbox pillar_cost -- --ignored --nocapture
/// ```
#[test]
#[ignore = "mesure de performance, à lancer seule et en --release"]
fn pillar_cost() {
    let read = |name: &str, default: f64| -> f64 {
        std::env::var(name).map_or(default, |value| value.parse().unwrap())
    };
    let stone = std::env::var("MATIERE").unwrap_or_else(|_| "BETON".into());
    let precision = read("CRAN", 3.0) as u8;
    let mut scene = pillar(&stone, read("HAUT", 10.0), read("CUBE", 1.8), precision);
    println!(
        "| Temps (s) | Pièces | Pas moyen (ms) | Pire pas | Recouvrement (m) | Énergie créée (J) |"
    );
    println!("|---|---|---|---|---|---|");
    scene.simulation.track_energy();
    let (begun, allowed) = (Instant::now(), read("CALCUL", 45.0));
    for quarter in 1..=32 {
        if begun.elapsed().as_secs_f64() > allowed {
            break;
        }
        let (mut total, mut worst, mut gain) = (0.0, 0.0_f64, 0.0_f64);
        for _ in 0..QUARTER {
            let clock = Instant::now();
            scene.step().unwrap();
            let time = 1e3 * clock.elapsed().as_secs_f64();
            (total, worst) = (total + time, worst.max(time));
            gain = gain.max(scene.simulation.step_energy_balance().total);
        }
        println!(
            "| {:.2} | {} | {:.2} | {worst:.0} | {:.1e} | {gain:.1e} | {}",
            0.25 * f64::from(quarter),
            scene.len(),
            total / QUARTER as f64,
            overlap(&scene),
            scene.take_broken().unwrap_or_default(),
        );
    }
}
