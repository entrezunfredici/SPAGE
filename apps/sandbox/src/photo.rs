//! Photo : la scène figée, éclairée par la lumière du moteur (`physics-optics`).
//! L'image se précise passe après passe, sur son propre fil : par la carte graphique
//! (`tracer.rs`), ou à défaut par le processeur.
//!
//! Métaux, verres et cristaux ont leurs propriétés optiques **mesurées**, quand elles
//! existent. Le reste est déduit de l'apparence : bois, pierres et décor mats, métaux
//! sans mesure, teinte des pierres colorées.

use std::collections::BTreeMap;
use std::fs::File;
use std::path::Path;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard, OnceLock, PoisonError};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use engine_core::{Compute, DQuat, DVec3, Plane, Sphere};
use physics_optics::{Finish, OpticsError, Scene, Sky, Spectral, Sun, Surface};
use physics_structures::Family;

use crate::build::Mesh;
use crate::camera::{Camera, FIELD_OF_VIEW};
use crate::mesh::{self, Vertex};
use crate::scene::flood::FLOOD_MESH;
use crate::scene::water::WATER_MESH;
use crate::scene::{Drawn, View, Visual, compute};
use crate::screenshot::{SIZE, write_png};
use crate::sun;
use crate::tracer::Tracer;

/// Longueurs d'onde qui tiennent lieu de rouge, vert et bleu.
pub const COLOURS: [f64; 3] = [610e-9, 550e-9, 450e-9];
/// Sol uni : le damier de l'affichage ordinaire n'est qu'un repère.
const GROUND: [f32; 3] = [0.42, 0.47, 0.36];
/// Plus sombre que le ciel de l'affichage ordinaire, car il éclaire aussi la scène.
const SKY: [f32; 3] = [0.45, 0.62, 0.82];
/// Éclat d'une surface blanche face au soleil, par couleur, le blanc de l'écran
/// valant 1. Un peu chaud : avec le bleu du ciel, le blanc reste blanc.
const SUNLIGHT: [f64; 3] = [0.75, 0.62, 0.42];
/// Indice d'un corps transparent de matière inconnue : celui d'un verre ordinaire.
const GLASS_INDEX: f64 = 1.5;
/// Épaisseur de verre (m) après laquelle la lumière a pris la couleur du corps.
const TINT_DEPTH: f64 = 0.3;
/// Épaisseur (m) de liquide qui donne sa couleur affichée, et indice de l'eau : le premier
/// est un choix de présentation.
const POOL_DEPTH: f64 = 2.0;
const WATER_INDEX: f64 = 1.33;
/// Passes après lesquelles l'image ne change plus de façon visible.
const PASSES: u32 = 4096;
/// Durée visée d'un lot de passes sur la carte graphique.
const BATCH: Duration = Duration::from_millis(40);

/// Couleurs affichées (sRVB) et intensités, comme dans l'ombrage ordinaire.
fn linear(color: [f32; 3]) -> [f64; 3] {
    color.map(|c| f64::from(c.clamp(0.0, 1.0)).powf(2.2))
}

/// Grandeur donnée pour chacune des trois couleurs.
fn spectral([r, g, b]: [f64; 3]) -> Result<Spectral, OpticsError> {
    Spectral::table(vec![(COLOURS[2], b), (COLOURS[1], g), (COLOURS[0], r)])
}

fn matte(color: [f32; 3]) -> Result<Surface, OpticsError> {
    Ok(Surface::Matte {
        albedo: spectral(linear(color))?,
    })
}

/// Matière du catalogue optique qui tient lieu de ce matériau. Aciers et fonte :
/// fer ; alliages d'aluminium et de titane : leur métal de base.
fn substance(name: &str) -> Option<&'static str> {
    Some(match name {
        "LITHIUM" => "Li",
        "BERYLLIUM" => "Be",
        "SODIUM" => "Na",
        "MAGNESIUM" => "Mg",
        "ALUMINIUM" | "ALU 6061" | "ALU 2014" => "Al",
        "POTASSIUM" => "K",
        "CALCIUM" => "Ca",
        "SCANDIUM" => "Sc",
        "TITANE" | "ALLIAGE TITANE" => "Ti",
        "VANADIUM" => "V",
        "CHROME" => "Cr",
        "MANGANESE" => "Mn",
        "FER" | "ACIER" | "ACIER CR-MO" | "FONTE" => "Fe",
        "ACIER INOX" => "inox",
        "COBALT" | "COBALT 60" => "Co",
        "NICKEL" => "Ni",
        "CUIVRE" => "Cu",
        "LAITON" => "CuZn30",
        "ZINC" => "Zn",
        "RUBIDIUM" => "Rb",
        "YTTRIUM" => "Y",
        "ZIRCONIUM" => "Zr",
        "NIOBIUM" => "Nb",
        "MOLYBDENE" => "Mo",
        "RUTHENIUM" => "Ru",
        "RHODIUM" => "Rh",
        "PALLADIUM" => "Pd",
        "ARGENT" => "Ag",
        "INDIUM" => "In",
        "CESIUM" | "CESIUM 137" => "Cs",
        "LANTHANE" => "La",
        "PRASEODYME" => "Pr",
        "NEODYME" => "Nd",
        "SAMARIUM" => "Sm",
        "EUROPIUM" => "Eu",
        "GADOLINIUM" => "Gd",
        "TERBIUM" => "Tb",
        "DYSPROSIUM" => "Dy",
        "HOLMIUM" => "Ho",
        "ERBIUM" => "Er",
        "THULIUM" => "Tm",
        "YTTERBIUM" => "Yb",
        "LUTECIUM" => "Lu",
        "HAFNIUM" => "Hf",
        "TANTALE" => "Ta",
        "TUNGSTENE" => "W",
        "RHENIUM" => "Re",
        "OSMIUM" => "Os",
        "IRIDIUM" => "Ir",
        "PLATINE" => "Pt",
        "OR" => "Au",
        "PLOMB" => "Pb",
        "BISMUTH" => "Bi",
        "THORIUM" => "Th",
        "URANIUM" | "URANIUM ENRICHI" => "U",
        "AMERICIUM" => "Am",
        // Le verre à vitres du catalogue (`"verre"`) contient du fer : sur un bloc d'un
        // mètre il est presque noir. Un bloc se montre en verre clair.
        "VERRE" | "VERRE TREMPE" | "BOROSILICATE" => "borosilicate",
        "SILICE FONDUE" => "silice",
        "QUARTZ" | "AMETHYSTE" => "quartz",
        "RUBIS" | "SAPHIR" => "corindon",
        "DIAMANT" => "diamant",
        "FLUORITE" => "fluorite",
        "CALCITE" => "calcite",
        "SEL GEMME" => "sel",
        _ => return None,
    })
}

/// Milieu des intervalles d'une table gemmologique (International Gem Society) pour
/// les matières sans mesure de dispersion. Grenat : almandin.
fn gem_index(name: &str) -> f64 {
    match name {
        "EMERAUDE" => 1.58,
        "TOPAZE" => 1.63,
        "GRENAT" => 1.80,
        "OBSIDIENNE" => 1.50,
        _ => GLASS_INDEX,
    }
}

/// État de surface habituel d'une pièce de ce métal : un choix de présentation. Les
/// métaux purs et le laiton sont polis.
fn finish(name: &str) -> Result<Finish, OpticsError> {
    match name {
        "ACIER INOX" => Finish::brushed(0.05, 0.25),
        "ACIER" => Finish::brushed(0.1, 0.3),
        "ACIER CR-MO" | "CUPRONICKEL" | "BRONZE" => Finish::satin(0.2),
        "ALU 6061" | "ALU 2014" => Finish::satin(0.25),
        "ALLIAGE TITANE" | "ZINC" => Finish::satin(0.3),
        "PLOMB" => Finish::satin(0.4),
        "FONTE" => Finish::satin(0.5),
        _ => Ok(Finish::POLISHED),
    }
}

fn surface(look: &Visual) -> Result<Surface, OpticsError> {
    let name = look.material.map_or("", |material| material.name);
    let metallic = look.material.is_some_and(|m| m.family.metallic());
    let measured = substance(name).and_then(Surface::measured);
    if metallic {
        if let Some(metal) = measured {
            return Ok(metal.finished(finish(name)?));
        }
        // Sans mesure : la part réfléchie de face est la couleur affichée.
        let extinction = linear(look.color).map(physics_optics::normal_extinction);
        return Ok(Surface::Metal {
            index: Spectral::constant(1.0),
            extinction: spectral(extinction)?,
            finish: finish(name)?,
        });
    }
    if look.opacity >= 1.0 {
        return matte(look.color);
    }
    // Plus le corps est dessiné opaque, plus vite il teinte la lumière.
    let tint = linear(look.color).map(|c| -c.max(1e-3).ln() * f64::from(look.opacity) / TINT_DEPTH);
    let glass = look.material.is_some_and(|m| m.family == Family::Glass);
    Ok(match measured {
        // Verres et cristaux incolores : absorption mesurée, ou nulle.
        Some(clear) if glass || matches!(name, "QUARTZ" | "DIAMANT") => clear,
        // Les impuretés qui colorent les autres cristaux ne sont pas mesurées.
        Some(Surface::Transparent { index, .. }) => Surface::Transparent {
            index,
            absorption: spectral(tint)?,
        },
        _ => Surface::Transparent {
            index: Spectral::constant(gem_index(name)),
            absorption: spectral(tint)?,
        },
    })
}

/// Liquide transparent d'un bassin : indice de l'eau, et la couleur affichée une fois
/// traversé [`POOL_DEPTH`]. Avec la teinte des pièces, un bassin serait noir.
fn pool(look: &Visual) -> Result<Surface, OpticsError> {
    let tint = linear(look.color).map(|c| -c.max(1e-3).ln() * f64::from(look.opacity) / POOL_DEPTH);
    Ok(Surface::Transparent {
        index: Spectral::constant(WATER_INDEX),
        absorption: spectral(tint)?,
    })
}

/// Triangles d'un maillage d'affichage, à l'échelle du corps.
pub fn triangles(vertices: &[Vertex], scale: DVec3) -> Vec<[DVec3; 3]> {
    let point = |v: &Vertex| scale * DVec3::new(v[0].into(), v[1].into(), v[2].into());
    vertices
        .as_chunks::<3>()
        .0
        .iter()
        .map(|t| [point(&t[0]), point(&t[1]), point(&t[2])])
        .collect()
}

/// Le sol puis les corps affichés, avec leurs propriétés optiques. Rend aussi la place
/// dans `bodies` de chaque corps retenu.
pub fn optics(
    bodies: &[Drawn],
    fragments: &BTreeMap<u64, Arc<[Vertex]>>,
) -> Result<(Scene, Vec<usize>), Box<dyn std::error::Error>> {
    let mut placed = Vec::new();
    let mut scene = Scene::new(1.0)?;
    let ground = Plane::new(DVec3::Z)?;
    scene.add(&ground, DVec3::ZERO, DQuat::IDENTITY, matte(GROUND)?)?;
    for (index, body) in bodies.iter().enumerate() {
        let look = body.visual;
        let (at, turn, scale) = (body.position, body.orientation, look.scale);
        let surface = match look.mesh {
            Mesh::Fragment(WATER_MESH | FLOOD_MESH) if look.opacity < 1.0 => pool(&look)?,
            _ => surface(&look)?,
        };
        // Un solide posé ne colle pas à son support ; liquides et flammes, sans
        // matière, restent en contact.
        let dry = look.material.is_some() && matches!(surface, Surface::Transparent { .. });

        let vertices: Arc<[Vertex]> = match look.mesh {
            Mesh::Sphere | Mesh::Puff => {
                let added = scene.add(&Sphere::new(scale.x)?, at, turn, surface)?;
                if dry {
                    scene.set_air_film(added)?;
                }
                placed.push(index);
                continue;
            }
            Mesh::Cylinder => {
                let shape = engine_core::Cylinder::new(scale.z, scale.x)?;
                let added = scene.add(&shape, at, turn, surface)?;
                if dry {
                    scene.set_air_film(added)?;
                }
                placed.push(index);
                continue;
            }
            Mesh::Cube => mesh::cube().into(),
            Mesh::Prism(sides) => mesh::prism(sides).into(),
            Mesh::Pyramid(sides) => mesh::pyramid(sides).into(),
            Mesh::Custom(outline) => mesh::custom(&outline).into(),
            Mesh::Fragment(number) => match fragments.get(&number) {
                Some(vertices) => vertices.clone(),
                None => continue,
            },
        };
        // Un éclat réduit à une surface ne se voit pas, il n'arrête pas la photo.
        match scene.add_mesh(&triangles(&vertices, scale), at, turn, surface) {
            Ok(added) => {
                if dry {
                    scene.set_air_film(added)?;
                }
                placed.push(index);
            }
            Err(error) => eprintln!("corps absent de la photo : {error}"),
        }
    }
    Ok((scene, placed))
}

/// Point de vue figé.
#[derive(Clone, Copy, PartialEq)]
pub struct Lens {
    pub eye: DVec3,
    pub forward: DVec3,
    /// Vecteurs d'un demi-écran vers la droite et vers le haut.
    pub right: DVec3,
    pub up: DVec3,
}

/// Éclairage, par couleur.
pub struct Light {
    pub sky: [f64; 3],
    /// Luminance du soleil.
    pub sun: [f64; 3],
    pub direction: DVec3,
    pub half_angle: f64,
}

impl Light {
    pub fn new() -> Self {
        Self {
            sky: linear(SKY),
            // Éclairement π × SUNLIGHT, réparti sur le disque.
            sun: SUNLIGHT.map(|light| light / sun::HALF_ANGLE.sin().powi(2)),
            direction: sun::direction(),
            half_angle: sun::HALF_ANGLE,
        }
    }
}

/// Qui calcule.
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Engine {
    /// La carte graphique, ou le processeur si elle ne peut pas.
    Card,
    Processor,
}

impl Lens {
    pub fn new(camera: &Camera, (width, height): (u32, u32)) -> Self {
        let forward = camera.forward();
        let half = (f64::from(FIELD_OF_VIEW) / 2.0).tan();
        let right = forward.cross(DVec3::Z).normalize();
        Self {
            eye: camera.eye,
            forward,
            right: right * half * f64::from(width) / f64::from(height),
            up: right.cross(forward) * half,
        }
    }

    /// Direction vue au point `(x, y)` de l'écran, de -1 à 1, `y` vers le haut.
    fn ray(&self, x: f64, y: f64) -> DVec3 {
        self.forward + x * self.right + y * self.up
    }
}

/// Somme des passes finies.
struct Sum {
    pixels: Vec<[f32; 3]>,
    passes: u32,
}

struct Shared {
    stop: AtomicBool,
    sum: Mutex<Sum>,
    /// Carte utilisée, une fois prête.
    card: OnceLock<String>,
}

impl Shared {
    fn sum(&self) -> MutexGuard<'_, Sum> {
        self.sum.lock().unwrap_or_else(PoisonError::into_inner)
    }

    fn stopped(&self) -> bool {
        self.stop.load(Ordering::Relaxed)
    }

    /// Calcule sur la carte jusqu'à la fin ou l'arrêt.
    fn on_card(&self, tracer: &Tracer) -> Result<(), Box<dyn std::error::Error>> {
        let (mut done, mut batch) = (0, 1);
        while done < PASSES && !self.stopped() {
            let start = Instant::now();
            let count = batch.min(PASSES - done);
            tracer.expose(done, count)?;
            done += count;
            // Des lots assez courts pour que l'image et l'affichage restent fluides.
            let time = start.elapsed();
            if time < BATCH / 2 {
                batch *= 2;
            } else if time > BATCH {
                batch = (batch / 2).max(1);
            }
            let pixels = tracer.read()?;
            let mut sum = self.sum();
            sum.pixels = pixels;
            sum.passes = done;
        }
        Ok(())
    }
}

/// Photo en cours de calcul ; l'abandonner arrête le fil.
pub struct Photo {
    size: (u32, u32),
    shared: Arc<Shared>,
    worker: Option<JoinHandle<()>>,
    /// Passes de la dernière image rendue par [`Self::take`].
    shown: u32,
    /// Réponse à la dernière demande d'enregistrement.
    pub note: String,
}

impl Photo {
    /// Commence la photo de ces corps, vus par `camera`, en `size` pixels.
    pub fn new(
        bodies: &[Drawn],
        fragments: &BTreeMap<u64, Arc<[Vertex]>>,
        camera: &Camera,
        size: (u32, u32),
        engine: Engine,
        compute: Compute,
    ) -> Result<Self, Box<dyn std::error::Error>> {
        let size = (size.0.max(1), size.1.max(1));
        let (scene, _) = optics(bodies, fragments)?;
        let lens = Lens::new(camera, size);
        let light = Light::new();
        let sun = Sun::new(light.direction, light.half_angle, spectral(light.sun)?)?;
        let glow = spectral(light.sky)?;
        let shared = Arc::new(Shared {
            stop: AtomicBool::new(false),
            sum: Mutex::new(Sum {
                pixels: vec![[0.0; 3]; size.0 as usize * size.1 as usize],
                passes: 0,
            }),
            card: OnceLock::new(),
        });
        let theirs = shared.clone();
        let worker = std::thread::Builder::new()
            .name("photo".into())
            .spawn(move || {
                if engine == Engine::Card {
                    let on_card = Tracer::new(&scene, &lens, &light, size).and_then(|tracer| {
                        let _ = theirs.card.set(tracer.name.clone());
                        theirs.on_card(&tracer)
                    });
                    match on_card {
                        Ok(()) => return,
                        Err(error) => eprintln!("photo sur le processeur : {error}"),
                    }
                    // Repartir de zéro : les deux calculs ne se mélangent pas.
                    let mut sum = theirs.sum();
                    sum.pixels.fill([0.0; 3]);
                    sum.passes = 0;
                }
                let sky = Sky {
                    glow: |_, wavelength| glow.at(wavelength),
                    sun: Some(sun),
                };
                for pass in 0..PASSES {
                    let Some(rows) =
                        expose(&scene, &lens, size, pass, &sky, &theirs.stop, &compute)
                    else {
                        return;
                    };
                    let mut sum = theirs.sum();
                    for (total, new) in sum.pixels.iter_mut().zip(rows.iter().flatten()) {
                        for (t, n) in total.iter_mut().zip(new) {
                            *t += n;
                        }
                    }
                    sum.passes += 1;
                }
            })?;
        Ok(Self {
            size,
            shared,
            worker: Some(worker),
            shown: 0,
            note: String::new(),
        })
    }

    pub fn size(&self) -> (u32, u32) {
        self.size
    }

    /// Le fil a fini, ou s'est arrêté sur une erreur.
    fn is_over(&self) -> bool {
        self.worker.as_ref().is_none_or(JoinHandle::is_finished)
    }

    /// Image actuelle, en octets RVBA (sRVB), et nombre de passes.
    pub fn image(&self) -> (Vec<u8>, u32) {
        let sum = self.shared.sum();
        let share = 1.0 / sum.passes.max(1) as f32;
        let byte = |value: f32| {
            let v = (value * share).clamp(0.0, 1.0);
            let encoded = if v <= 0.003_130_8 {
                12.92 * v
            } else {
                1.055 * v.powf(1.0 / 2.4) - 0.055
            };
            (encoded * 255.0).round() as u8
        };
        let bytes = sum
            .pixels
            .iter()
            .flat_map(|&[r, g, b]| [byte(r), byte(g), byte(b), 255])
            .collect();
        (bytes, sum.passes)
    }

    /// Image à afficher, si une passe a fini depuis la dernière fois.
    pub fn take(&mut self) -> Option<Vec<u8>> {
        let passes = self.passes();
        if passes == self.shown {
            return None;
        }
        let (bytes, passes) = self.image();
        self.shown = passes;
        Some(bytes)
    }

    pub fn passes(&self) -> u32 {
        self.shared.sum().passes
    }

    /// Attend `passes` passes, ou la fin du calcul.
    pub fn wait(&self, passes: u32) {
        while self.passes() < passes && !self.is_over() {
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
    }

    /// Texte à l'écran, dans les seuls caractères de la police.
    pub fn lines(&self) -> Vec<String> {
        let passes = self.passes();
        let state = match (passes, self.is_over()) {
            (PASSES.., _) => "   TERMINEE",
            (_, true) => "   CALCUL ARRETE",
            _ => "",
        };
        vec![
            format!("PHOTO   {passes} PASSES{state}"),
            "ENTREE: ENREGISTRER   I OU ECHAP: FERMER".into(),
            self.note.clone(),
        ]
    }
}

impl Drop for Photo {
    fn drop(&mut self) {
        self.shared.stop.store(true, Ordering::Relaxed);
        if let Some(worker) = self.worker.take() {
            // Une panique du fil a déjà été affichée ; la photo est abandonnée.
            let _ = worker.join();
        }
    }
}

/// Photo sans fenêtre, après `passes` passes, dans un fichier PNG.
pub fn save(
    view: &View,
    camera: &Camera,
    passes: u32,
    engine: Engine,
    path: &Path,
) -> Result<(), Box<dyn std::error::Error>> {
    let bodies: Vec<Drawn> = view.drawn(false).collect();
    let start = std::time::Instant::now();
    let photo = Photo::new(&bodies, view.fragments(), camera, SIZE, engine, compute())?;
    photo.wait(passes.min(PASSES));
    let (pixels, done) = photo.image();
    println!(
        "{} corps, {done} passes en {:.2} s ({})",
        bodies.len(),
        start.elapsed().as_secs_f64(),
        photo.shared.card.get().map_or("processeur", String::as_str)
    );
    write_png(File::create(path)?, &pixels, SIZE)
}

/// Une passe : un parcours de lumière par pixel et par couleur. `None` si l'arrêt
/// est demandé.
fn expose(
    scene: &Scene,
    lens: &Lens,
    (width, height): (u32, u32),
    pass: u32,
    sky: &Sky<impl Fn(DVec3, f64) -> f64 + Sync>,
    stop: &AtomicBool,
    compute: &Compute,
) -> Option<Vec<Vec<[f32; 3]>>> {
    // Points répartis dans le pixel au fil des passes (suite R2), pour lisser les
    // contours.
    let shift = |ratio: f64| (0.5 + ratio * f64::from(pass)).fract();
    let (dx, dy) = (shift(0.754_877_666_246_693), shift(0.569_840_290_998_053));
    let rows = compute.map_from(2, height as usize, |row| {
        if stop.load(Ordering::Relaxed) {
            return Vec::new();
        }
        (0..width)
            .map(|column| {
                let x = 2.0 * (f64::from(column) + dx) / f64::from(width) - 1.0;
                let y = 1.0 - 2.0 * (row as f64 + dy) / f64::from(height);
                let direction = lens.ray(x, y);
                let pixel = row as u64 * u64::from(width) + u64::from(column);
                let seed = (u64::from(pass) << 40) | pixel;
                COLOURS.map(|wavelength| {
                    scene
                        .radiance(lens.eye, direction, wavelength, 1, seed, sky)
                        .unwrap_or(0.0) as f32
                })
            })
            .collect()
    });
    (!stop.load(Ordering::Relaxed)).then_some(rows)
}

#[cfg(test)]
pub mod tests {
    use super::*;
    use crate::scene::{Kind, Scene as Site};
    use physics_structures::{MATERIALS, Material};

    fn photo(kind: Kind, size: (u32, u32), camera: &Camera) -> Photo {
        let view = Site::new(kind).unwrap().view();
        let bodies: Vec<Drawn> = view.drawn(false).collect();
        Photo::new(
            &bodies,
            view.fragments(),
            camera,
            size,
            Engine::Processor,
            Compute::new(),
        )
        .unwrap()
    }

    #[test]
    fn a_photo_shows_the_same_view_as_the_ordinary_camera() {
        let camera = Camera::new();
        let size = (160, 90);
        let lens = Lens::new(&camera, size);
        let project = camera.view_projection(160.0 / 90.0);
        for (x, y) in [(0.0, 0.0), (0.7, -0.4), (-1.0, 1.0)] {
            let point = camera.eye + 5.0 * lens.ray(x, y);
            let clip = project * point.as_vec3().extend(1.0);
            assert!((f64::from(clip.x / clip.w) - x).abs() < 1e-5);
            assert!((f64::from(clip.y / clip.w) - y).abs() < 1e-5);
        }
    }

    #[test]
    fn every_scene_can_be_photographed() {
        for kind in Kind::ALL {
            let mut photo = photo(kind, (48, 27), &Camera::new());
            photo.wait(2);
            assert!(photo.passes() >= 2);
            let image = photo.take().unwrap();
            assert_eq!(image.len(), 48 * 27 * 4);
            // Le ciel, en haut à gauche, a exactement sa couleur : rien n'y est tiré.
            for (byte, expected) in image.iter().zip(SKY) {
                assert!((f32::from(*byte) / 255.0 - expected).abs() < 0.02);
            }
            // Le bas de l'image n'est pas noir.
            let bottom = &image[image.len() - 48 * 4..];
            assert!(bottom.iter().any(|&b| b > 60 && b < 255));
        }
    }

    #[test]
    fn the_photographed_sun_is_where_the_screen_draws_it() {
        let camera = toward_the_sun();
        let size = (120, 90);
        let photo = Photo::new(
            &[],
            &BTreeMap::new(),
            &camera,
            size,
            Engine::Processor,
            Compute::new(),
        )
        .unwrap();
        photo.wait(1);
        let (image, _) = photo.image();
        let (center, radius) = sun::ball(camera.eye);
        assert!((radius / (center - camera.eye).length() - sun::HALF_ANGLE.sin()).abs() < 1e-12);
        let clip = camera.view_projection(120.0 / 90.0) * center.as_vec3().extend(1.0);
        let x = ((clip.x / clip.w + 1.0) * 60.0) as usize;
        let y = ((1.0 - clip.y / clip.w) * 45.0) as usize;
        assert!(
            clip.w > 0.0 && x < 120 && y < 90,
            "le soleil est dans l'image"
        );
        let pixel = |x: usize, y: usize| &image[(y * 120 + x) * 4..][..3];
        assert_eq!(pixel(x, y), [255; 3]);
        // Le disque fait environ 7 pixels de large : plus rien à 10 pixels.
        assert!(pixel(x + 10, y).iter().any(|&b| b < 255));
    }

    #[test]
    fn closing_a_photo_stops_its_thread_quickly() {
        let photo = photo(Kind::Site, (1280, 720), &Camera::new());
        let shared = photo.shared.clone();
        let start = std::time::Instant::now();
        drop(photo);
        assert!(start.elapsed().as_secs_f64() < 2.0);
        // Le fil a rendu sa part : il ne reste que la nôtre.
        assert_eq!(Arc::strong_count(&shared), 1);
    }

    /// Du point de départ, tourné vers la gauche et un peu levé : le soleil est
    /// près du centre.
    fn toward_the_sun() -> Camera {
        let mut camera = Camera::new();
        camera.look(-700.0, -200.0);
        camera
    }

    /// Une vitre teintée devant un cube rouge, un éclat de verre et une bille.
    fn glazing() -> (Vec<Drawn>, BTreeMap<u64, Arc<[Vertex]>>) {
        let body = |mesh, at: [f64; 3], scale: [f64; 3], color, opacity| Drawn {
            position: at.into(),
            orientation: DQuat::from_rotation_z(0.2),
            visual: Visual {
                mesh,
                scale: scale.into(),
                color,
                opacity,
                material: None,
            },
        };
        let clear = [0.75, 0.9, 0.85];
        let bodies = vec![
            body(Mesh::Cube, [0.0, 1.0, 0.5], [0.5; 3], [0.8, 0.15, 0.1], 1.0),
            body(Mesh::Cube, [0.0, -0.5, 0.6], [0.8, 0.03, 0.6], clear, 0.35),
            body(Mesh::Sphere, [1.4, -0.6, 0.4], [0.4; 3], clear, 0.35),
            body(Mesh::Fragment(3), [-1.4, -0.6, 0.3], [0.3; 3], clear, 0.35),
        ];
        let fragments = [(3, mesh::pyramid(5).into())].into_iter().collect();
        (bodies, fragments)
    }

    #[test]
    fn a_window_pane_shows_what_is_behind_it() {
        let (bodies, fragments) = glazing();
        // Au centre du cube, à travers la vitre.
        let center = |bodies: &[Drawn]| {
            let photo = Photo::new(
                bodies,
                &fragments,
                &Camera::new(),
                (9, 9),
                Engine::Processor,
                Compute::serial(),
            )
            .unwrap();
            photo.wait(200);
            let (image, _) = photo.image();
            let pixel = (4 * 9 + 4) * 4;
            [0, 1, 2].map(|i| i32::from(image[pixel + i]))
        };
        let [red, green, blue] = center(&bodies);
        assert!(red > 2 * green && red > 2 * blue, "{red} {green} {blue}");
        // Une vitre opaque le cache.
        let mut hidden = bodies.clone();
        hidden[1].visual.opacity = 1.0;
        let [red, green, _] = center(&hidden);
        assert!(green > red, "{red} {green}");
    }

    #[test]
    #[ignore = "demande une carte graphique ; écrit une image si PHOTO est défini"]
    fn a_photo_reaches_the_screen_unchanged() {
        let (bodies, fragments) = glazing();
        let camera = Camera::new();
        let size = crate::screenshot::SIZE;
        let photo = Photo::new(
            &bodies,
            &fragments,
            &camera,
            size,
            Engine::Processor,
            compute(),
        )
        .unwrap();
        photo.wait(8);
        let (sent, _) = photo.image();
        let frame = crate::render::Frame {
            view_projection: camera.view_projection(1.0),
            eye: camera.eye,
            bodies: &bodies,
            ghosts: &[],
            quads: &[],
            photo: true,
            live: None,
            size,
        };
        let shown = crate::screenshot::render(&fragments, &frame, Some(&sent)).unwrap();
        let gap = |(a, b): (&u8, &u8)| a.abs_diff(*b);
        assert_eq!(sent.len(), shown.len());
        // Un cran d'arrondi : l'image est décodée puis codée de nouveau en sRVB.
        assert!(sent.iter().zip(&shown).map(gap).max() <= Some(1));
        if let Some(path) = std::env::var_os("PHOTO") {
            write_png(File::create(path).unwrap(), &shown, size).unwrap();
        }
    }

    #[test]
    #[ignore = "demande une carte graphique ; écrit une image si SOLEIL est défini"]
    fn the_ordinary_display_shows_the_sun() {
        let camera = toward_the_sun();
        let size = crate::screenshot::SIZE;
        let (width, height) = (size.0 as f32, size.1 as f32);
        let frame = crate::render::Frame {
            view_projection: camera.view_projection(width / height),
            eye: camera.eye,
            bodies: &[],
            ghosts: &[],
            quads: &[],
            photo: false,
            live: None,
            size,
        };
        let shown = crate::screenshot::render(&BTreeMap::new(), &frame, None).unwrap();
        let (center, _) = sun::ball(camera.eye);
        let clip = frame.view_projection * center.as_vec3().extend(1.0);
        let x = ((clip.x / clip.w + 1.0) * width / 2.0) as usize;
        let y = ((1.0 - clip.y / clip.w) * height / 2.0) as usize;
        let pixel = &shown[(y * size.0 as usize + x) * 4..][..3];
        assert!(
            pixel[0] == 255 && pixel[2] > 200 && pixel[2] < 250,
            "{pixel:?}"
        );
        if let Some(path) = std::env::var_os("SOLEIL") {
            write_png(File::create(path).unwrap(), &shown, size).unwrap();
        }
    }

    #[test]
    fn matte_and_clear_bodies_get_their_surface() {
        let look = |opacity| Visual {
            mesh: Mesh::Cube,
            scale: DVec3::ONE,
            color: [0.8, 0.5, 0.2],
            opacity,
            material: None,
        };
        assert!(matches!(surface(&look(1.0)), Ok(Surface::Matte { .. })));
        let Ok(Surface::Transparent { absorption, .. }) = surface(&look(0.5)) else {
            panic!("un corps transparent doit l'être aussi sur la photo");
        };
        // Verre orangé : le bleu est le plus absorbé.
        assert!(absorption.at(COLOURS[2]) > absorption.at(COLOURS[0]));
    }
    /// Apparence d'un matériau de la table, comme la donne la scène.
    fn look(name: &str, mesh: Mesh, scale: DVec3) -> Visual {
        let material = Material::named(name).unwrap();
        Visual {
            mesh,
            scale,
            color: material.color,
            opacity: material.opacity(),
            material: Some(material),
        }
    }

    #[test]
    fn every_material_gets_the_surface_of_its_family() {
        let mut measured = 0;
        for material in MATERIALS {
            let name = material.name;
            let found = surface(&look(name, Mesh::Cube, DVec3::ONE)).unwrap();
            let expected = match material.family {
                Family::Wood | Family::Stone | Family::Plastic => {
                    matches!(found, Surface::Matte { .. })
                }
                Family::Alloy | Family::Metal => matches!(found, Surface::Metal { .. }),
                // Les cristaux opaques, les semi-conducteurs, sont mats.
                Family::Mineral if material.opacity() >= 1.0 => {
                    matches!(found, Surface::Matte { .. })
                }
                Family::Glass | Family::Mineral => matches!(found, Surface::Transparent { .. }),
            };
            assert!(expected, "{name} : {found:?}");
            if let Some(substance) = substance(name) {
                assert!(Surface::measured(substance).is_some(), "{name}");
                measured += 1;
            }
        }
        // Aucune faute de frappe dans les noms de `substance`.
        assert_eq!(measured, 77);
    }

    #[test]
    fn a_metal_without_measurement_reflects_its_displayed_colour() {
        let tin = look("ETAIN", Mesh::Cube, DVec3::ONE);
        let Ok(Surface::Metal {
            index, extinction, ..
        }) = surface(&tin)
        else {
            panic!("l'étain est un métal");
        };
        for (l, expected) in COLOURS.into_iter().zip(linear(tin.color)) {
            let found = physics_optics::reflectance(1.0, 1.0, index.at(l), extinction.at(l)).0;
            assert!((found - expected).abs() < 1e-12, "{found} / {expected}");
        }
    }

    /// Boules de métal, puis de verre et de pierre, posées sur le sol.
    pub fn gallery() -> Vec<Drawn> {
        let rows = [
            [
                "OR", "CUIVRE", "ARGENT", "LAITON", "ACIER", "CESIUM", "CHROME",
            ],
            [
                "VERRE", "QUARTZ", "DIAMANT", "RUBIS", "SAPHIR", "EMERAUDE", "TOPAZE",
            ],
        ];
        let mut bodies = Vec::new();
        for (row, names) in rows.iter().enumerate() {
            for (column, name) in names.iter().enumerate() {
                let radius = 0.4 - 0.12 * row as f64;
                let x = (column as f64 - 3.0) * (1.0 - 0.25 * row as f64);
                bodies.push(Drawn {
                    position: DVec3::new(x, -1.6 * row as f64, radius),
                    orientation: DQuat::IDENTITY,
                    visual: look(name, Mesh::Sphere, DVec3::splat(radius)),
                });
            }
        }
        bodies
    }

    /// Moyennes par carreau et par couleur de `BATCHES` lots de passes successifs.
    fn batches(photo: &Photo, size: (u32, u32), tile: u32) -> Vec<Vec<f64>> {
        const BATCHES: u32 = 8;
        let across = size.0 / tile;
        let tiles = (across * (size.1 / tile) * 3) as usize;
        let (mut before, mut passes) = (vec![0.0; tiles], 0);
        (0..BATCHES)
            .map(|_| {
                photo.wait(passes + 384);
                let sum = photo.shared.sum();
                let mut now = vec![0.0; tiles];
                for (i, pixel) in sum.pixels.iter().enumerate() {
                    let (x, y) = (i as u32 % size.0, i as u32 / size.0);
                    let slot = (y / tile * across + x / tile) as usize * 3;
                    for (total, &light) in now[slot..].iter_mut().zip(pixel) {
                        *total += f64::from(light) / f64::from(tile * tile);
                    }
                }
                let count = f64::from(sum.passes - passes);
                let batch = now.iter().zip(&before).map(|(a, b)| (a - b) / count);
                let batch = batch.collect();
                (before, passes) = (now, sum.passes);
                batch
            })
            .collect()
    }

    /// Le processeur, en `f64`, est la référence. Tolérances fixées d'avance : 1 % sur
    /// l'image, et par carreau 3 % plus cinq fois l'écart-type du tirage.
    #[test]
    #[ignore = "demande une carte graphique ; long sans --release"]
    fn the_graphics_card_agrees_with_the_processor() {
        let view = Site::new(Kind::Shapes).unwrap().view();
        // Un creux entre deux pyramides : un maillage non convexe, en verre puis mat,
        // et une bille de métal à moitié dans la vitre.
        let mut hollow = glazing();
        let mut pair = mesh::pyramid(5);
        pair.extend(mesh::pyramid(5).into_iter().map(|mut vertex| {
            vertex[0] += 2.5;
            vertex
        }));
        hollow.1.insert(4, pair.into());
        let mut glass = hollow.0[3];
        glass.visual.mesh = Mesh::Fragment(4);
        glass.position.y = -1.6;
        let mut matte = glass;
        matte.visual.opacity = 1.0;
        matte.position = DVec3::new(0.6, -1.6, 0.3);
        let ball = look("OR", Mesh::Sphere, DVec3::splat(0.2));
        let ball = Drawn {
            position: DVec3::new(0.0, -0.5, 0.9),
            orientation: DQuat::IDENTITY,
            visual: ball,
        };
        hollow.0.extend([glass, matte, ball]);
        let scenes = [
            ("matières", gallery(), BTreeMap::new()),
            (
                "formes",
                view.drawn(false).collect(),
                view.fragments().clone(),
            ),
        ];
        let scenes = scenes
            .into_iter()
            .chain([("maillages", hollow.0, hollow.1)]);
        let size = (160, 90);
        for (name, bodies, fragments) in scenes {
            let [card, processor] = [Engine::Card, Engine::Processor].map(|engine| {
                let camera = Camera::new();
                let photo =
                    Photo::new(&bodies, &fragments, &camera, size, engine, compute()).unwrap();
                let found = batches(&photo, size, 10);
                assert_eq!(photo.shared.card.get().is_some(), engine == Engine::Card);
                found
            });
            // Moyenne d'un carreau et variance de cette moyenne.
            let estimate = |batches: &[Vec<f64>], i: usize| {
                let n = batches.len() as f64;
                let mean = batches.iter().map(|b| b[i]).sum::<f64>() / n;
                let spread = batches.iter().map(|b| (b[i] - mean).powi(2)).sum::<f64>();
                (mean, spread / (n * (n - 1.0)))
            };
            let (mut sums, mut worst, mut failed) = ([0.0; 2], 0.0_f64, 0);
            for i in 0..card[0].len() {
                let (found, a) = estimate(&card, i);
                let (expected, b) = estimate(&processor, i);
                let gap = (found - expected).abs();
                let allowed = 0.03 * expected + 5.0 * (a + b).sqrt();
                worst = worst.max(gap / expected);
                if gap > allowed {
                    failed += 1;
                    let (x, y) = (i / 3 % 16, i / 48);
                    println!("{name} ({x}, {y}) {} : {found:.4} / {expected:.4}", i % 3);
                }
                sums[0] += found;
                sums[1] += expected;
            }
            let whole = sums[0] / sums[1] - 1.0;
            println!("{name} : image {whole:+.2e}, pire carreau {worst:.2e}");
            assert!(whole.abs() < 0.01 && failed == 0, "{failed} carreaux");
        }
    }

    #[test]
    #[ignore = "long ; écrit une image si MATIERES est défini"]
    fn a_gallery_of_materials() {
        let bodies = gallery();
        let passes = std::env::var("PASSES").map_or(16, |n| n.parse().unwrap());
        let photo = Photo::new(
            &bodies,
            &BTreeMap::new(),
            &Camera::new(),
            SIZE,
            Engine::Card,
            compute(),
        )
        .unwrap();
        photo.wait(passes);
        if let Some(path) = std::env::var_os("MATIERES") {
            write_png(File::create(path).unwrap(), &photo.image().0, SIZE).unwrap();
        }
    }
}
