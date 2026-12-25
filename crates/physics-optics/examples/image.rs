//! Image calculée par la lumière du moteur : boule de verre, miroir d'argent,
//! boule mate et lampe chaude, sous un ciel uniforme.
//!
//! `cargo run --release -p physics-optics --example image -- sortie.ppm [parcours]`
//!
//! Trois longueurs d'onde tiennent lieu de rouge, vert et bleu : une image de
//! contrôle, pas de la colorimétrie.

use std::{error::Error, fs, time::Instant};

use engine_core::{Compute, Cuboid, DQuat, DVec3, Plane, Sphere};
use physics_optics::{Scene, Sky, Spectral, Surface, blackbody_radiance};

const SIZE: (usize, usize) = (640, 400);
const COLOURS: [f64; 3] = [610e-9, 550e-9, 450e-9];

fn main() -> Result<(), Box<dyn Error>> {
    let mut args = std::env::args().skip(1);
    let output = args.next().ok_or("chemin de l'image attendu")?;
    let samples: usize = args.next().map_or(Ok(64), |n| n.parse())?;

    // (bleu, vert, rouge), aux longueurs d'onde croissantes.
    let paint = |b: f64, g: f64, r: f64| -> Result<Surface, Box<dyn Error>> {
        let albedo = Spectral::table(vec![(450e-9, b), (550e-9, g), (610e-9, r)])?;
        Ok(Surface::Matte { albedo })
    };
    let still = DQuat::IDENTITY;
    let mut scene = Scene::new(1.0)?;
    let ground = Plane::new(DVec3::Z)?;
    scene.add(&ground, DVec3::ZERO, still, paint(0.35, 0.4, 0.45)?)?;
    let ball = Sphere::new(1.0)?;
    let glass = Surface::Transparent {
        index: Spectral::bk7_index(),
        absorption: Spectral::constant(0.0),
    };
    scene.add(&ball, DVec3::new(0.0, -1.0, 1.0), still, glass)?;
    // Johnson et Christy (1972).
    let silver = Surface::Metal {
        index: Spectral::constant(0.05),
        extinction: Spectral::table(vec![
            (450.9e-9, 2.657),
            (548.6e-9, 3.586),
            (616.8e-9, 4.152),
        ])?,
        finish: physics_optics::Finish::POLISHED,
    };
    scene.add(&ball, DVec3::new(-1.5, 1.4, 1.0), still, silver)?;
    let red = paint(0.05, 0.08, 0.7)?;
    let small = Sphere::new(0.6)?;
    scene.add(&small, DVec3::new(1.6, 1.0, 0.6), still, red)?;
    let blue = paint(0.6, 0.25, 0.08)?;
    let block = Cuboid::new(DVec3::new(0.5, 0.5, 0.9))?;
    let turn = DQuat::from_rotation_z(0.5);
    scene.add(&block, DVec3::new(-3.0, -1.8, 0.9), turn, blue)?;
    let lamp = paint(0.0, 0.0, 0.0)?;
    let lamp = scene.add(&Sphere::new(0.8)?, DVec3::new(1.0, -4.0, 4.5), still, lamp)?;
    scene.set_temperature(lamp, 3200.0)?;

    // Blanc de référence : celui d'un corps noir à 4500 K ; le ciel en est une part.
    let white = |l: f64| 0.08 * blackbody_radiance(l, 4500.0);
    let sky = Sky {
        glow: |d: DVec3, l: f64| white(l) * (0.25 + 0.2 * d.z.max(0.0)),
        sun: None,
    };

    let eye = DVec3::new(6.5, -1.5, 2.6);
    let forward = (DVec3::new(-0.5, -0.2, 0.9) - eye).normalize();
    let right = forward.cross(DVec3::Z).normalize();
    let up = right.cross(forward);
    let (width, height) = SIZE;
    let clock = Instant::now();
    let pixels = Compute::new().map_from(2, width * height, |i| {
        // Sous-pixels réguliers : `side²` points, plusieurs parcours chacun.
        let side = (samples as f64).sqrt().ceil() as usize;
        COLOURS.map(|wavelength| {
            let sum: f64 = (0..side * side)
                .map(|s| {
                    let x = (i % width) as f64 + ((s % side) as f64 + 0.5) / side as f64;
                    let y = (i / width) as f64 + ((s / side) as f64 + 0.5) / side as f64;
                    let half = 0.42 / (width as f64 / 2.0);
                    let direction = forward
                        + right * (x - width as f64 / 2.0) * half
                        + up * (height as f64 / 2.0 - y) * half;
                    let seed = (i * side * side + s) as u64;
                    scene
                        .radiance(eye, direction, wavelength, 1, seed, &sky)
                        .expect("rayon valide")
                })
                .sum();
            let level = sum / (side * side) as f64 / white(wavelength);
            // Compression des hautes lumières, puis gamma 2,2.
            ((level / (1.0 + level) * 1.25).min(1.0).powf(1.0 / 2.2) * 255.0) as u8
        })
    });
    println!(
        "{width} × {height}, {samples} parcours par pixel et couleur : {:.2} s",
        clock.elapsed().as_secs_f64()
    );
    let mut file = format!("P6\n{width} {height}\n255\n").into_bytes();
    file.extend(pixels.iter().flatten());
    fs::write(output, file)?;
    Ok(())
}
