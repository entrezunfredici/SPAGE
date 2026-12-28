//! Le son des chocs, des glissements et des cassures : chaque pièce vibre selon sa forme et sa matière.
//!
//! La scène note ce qui a tapé ([`Noise`]) ; un fil à part en calcule le son et l'envoie
//! à la carte son, sans retarder ni la physique ni l'affichage.
//! Modèle et limites : `.agents/knowledge/physics/waves/impact-sound.md`.

use std::collections::HashMap;
use std::collections::hash_map::DefaultHasher;
use std::error::Error;
use std::f64::consts::PI;
use std::hash::{Hash, Hasher};
use std::path::Path;
use std::sync::Arc;
use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::mpsc::{self, Receiver, Sender};
use std::thread;
use std::time::{Duration, Instant};

use cpal::traits::{DeviceTrait, HostTrait, StreamTrait};
use cpal::{FromSample, SampleFormat, SizedSample};
use engine_core::{DQuat, DVec3};
use physics_acoustics::{
    AcousticsError, Echo, Elastic, Modes, Room, Routes, SOUND_SPEED, Support, contact_time,
};
use physics_structures::{Family, Material};

use crate::build::Mesh;
use crate::camera::Camera;
use crate::mesh::{self, Vertex};
use crate::photo;
use crate::ray::Hitbox;
use crate::scene::{Scene, TIME_STEP};

/// Degré des polynômes : à 5, le premier mode d'un pavé est juste à 2 % près.
const DEGREE: usize = 5;
/// Au-delà, presque rien ne s'entend, en Hz.
const HIGHEST: f64 = 16e3;
/// Un son est fondu puis coupé à cette durée, en s : les appuis, non modélisés,
/// étoufferaient une pièce posée.
const LONGEST: f64 = 2.0;
/// Chocs et cassures gardés au plus par lot de pas, les plus forts d'abord.
const LOUDEST: usize = 8;
/// Glissements gardés au plus.
const SLIDING: usize = 4;
/// Un bruit de glissement commence tous les `GRAIN_STEPS` pas et dure deux fois plus :
/// chacun se fond dans le suivant.
pub const GRAIN_STEPS: u32 = 4;
/// Force irrégulière d'un glissement : `GRIT · √(charge × vitesse)`, en N pour des N et
/// des m/s. Choix d'écoute, sans mesure.
const GRIT: f64 = 3.0;
/// Taille des aspérités, en m : au-dessus de `vitesse / BUMP`, en Hz, le bruit baisse.
/// Choix d'écoute, sans mesure.
const BUMP: f64 = 5e-4;
/// Facteur de perte d'un contact entre deux pièces posées. Estimé, sans source : c'est lui
/// qui étouffe le plus.
const CONTACT_LOSS: f64 = 0.1;
/// Échos gardés au plus pour un bruit.
const ECHOES: usize = 32;
/// Un écho plus faible que cette part du son direct est ignoré.
const FAINT: f64 = 0.01;
/// Part de l'énergie que le sol absorbe : béton.
const GROUND_ABSORPTION: f64 = 0.02;
/// Un bruit calculé plus tard que cela, en s, n'irait plus avec l'image.
const LATE: Duration = Duration::from_millis(300);
/// Pression à 1 m, en Pa, du plein volume au niveau moyen.
const FULL_SCALE: f64 = 20.0;
/// Au plus près, on entend comme à cette distance, en m.
const NEAREST: f64 = 0.3;
/// Formes dont les vibrations restent en mémoire.
const REMEMBERED: usize = 512;

/// Point touché et impulsion reçue (N·s), ou force (N).
pub type Blow = (DVec3, DVec3);
/// Pression aux deux oreilles, en Pa.
type Track = Vec<[f32; 2]>;

/// Ce qui touche durablement une pièce, dans son repère.
#[derive(Debug, Clone)]
pub struct Hold {
    pub point: DVec3,
    /// En N.
    pub force: DVec3,
    /// Matière et masse de la pièce d'en face ; `None` : le sol.
    pub other: Option<(&'static Material, f64)>,
}

/// Une pièce qui peut renvoyer le son.
#[derive(Debug, Clone)]
pub struct Obstacle {
    pub id: u64,
    pub hitbox: Arc<Hitbox>,
    /// Boule qui contient la pièce.
    pub radius: f64,
    pub position: DVec3,
    pub orientation: DQuat,
    pub material: &'static Material,
}

/// Un corps qui a sonné.
#[derive(Debug, Clone)]
pub struct Noise {
    /// Pièce qui sonne, parmi les [`Obstacle`].
    pub part: u64,
    /// Ce qui l'étouffe.
    pub holds: Vec<Hold>,
    pub material: &'static Material,
    pub mesh: Mesh,
    pub scale: DVec3,
    /// Maillage d'une pièce sur mesure ou d'un morceau.
    pub fragment: Option<Arc<[Vertex]>>,
    /// Masse de la pièce, en kg : plus légère que son volume plein, elle est creuse.
    pub mass: f64,
    /// Position de la pièce.
    pub position: DVec3,
    pub cause: Cause,
    /// Instant depuis le début du lot, en s.
    pub time: f64,
}

#[derive(Debug, Clone)]
pub enum Cause {
    /// Chocs reçus d'un même corps.
    Strike {
        /// Dans le repère de la pièce.
        blows: Vec<Blow>,
        /// Vitesse d'approche, en m/s.
        speed: f64,
        /// Masse du corps entier, infinie s'il est fixé au sol.
        body: f64,
        /// Matière et masse de l'autre ; `None` : le sol.
        other: Option<(&'static Material, f64)>,
    },
    /// Glissement contre un autre corps.
    Slide {
        /// Points et forces d'appui (N), dans le repère de la pièce.
        pushes: Vec<Blow>,
        /// Vitesse de glissement, en m/s.
        speed: f64,
        /// Masse du corps entier, infinie s'il est fixé au sol.
        body: f64,
    },
    /// Cassure : point de la fissure et force relâchée (N), dans le repère de la pièce.
    Snap { point: DVec3, force: DVec3 },
}

impl Noise {
    /// Classement grossier, avant de calculer le son.
    fn weight(&self) -> f64 {
        match &self.cause {
            Cause::Slide { pushes, speed, .. } => speed * load(pushes),
            Cause::Strike { blows, .. } => blows.iter().map(|(_, j)| *j).sum::<DVec3>().length(),
            // Durée de l'ordre de 0,1 ms.
            Cause::Snap { force, .. } => 1e-4 * force.length(),
        }
    }
}

/// Charge totale, en N.
fn load(pushes: &[Blow]) -> f64 {
    pushes.iter().map(|(_, force)| force.length()).sum()
}

/// Ne garde que les bruits les plus forts.
pub fn loudest(noises: &mut Vec<Noise>) {
    noises.sort_by(|a, b| b.weight().total_cmp(&a.weight()));
    let (mut struck, mut sliding) = (0, 0);
    noises.retain(|noise| {
        let (count, most) = match noise.cause {
            Cause::Slide { .. } => (&mut sliding, SLIDING),
            _ => (&mut struck, LOUDEST),
        };
        *count += 1;
        *count <= most
    });
}

/// Part de l'énergie sonore absorbée à chaque rebond, vers 1 kHz.
fn absorption(material: &Material) -> f64 {
    match material.family {
        Family::Wood => 0.07,
        Family::Stone if material.name == "BRIQUE" => 0.04,
        Family::Stone => 0.02,
        Family::Glass => 0.03,
        // Pas de valeur trouvée : comme une pierre polie.
        Family::Alloy | Family::Metal | Family::Mineral | Family::Plastic => 0.01,
    }
}

/// Lieu où résonnent les bruits, et par où le son peut venir à l'oreille.
struct Place {
    room: Room,
    routes: Routes,
    ear: Ear,
}

impl Place {
    fn new(obstacles: &[Obstacle], ear: Ear) -> Self {
        let mut room = Room::new(Some((0.0, GROUND_ABSORPTION)));
        for obstacle in obstacles {
            // Une boule disperse le son : son écho est négligé.
            if let Hitbox::Convex(faces) = obstacle.hitbox.as_ref() {
                room.add(
                    obstacle.id,
                    faces,
                    obstacle.radius,
                    (obstacle.position, obstacle.orientation),
                    (absorption(obstacle.material), obstacle.material.density),
                );
            }
        }
        let routes = room.routes(ear.at);
        Self { room, routes, ear }
    }
}

fn elastic(material: &Material) -> Result<Elastic, AcousticsError> {
    let e = material.elasticity();
    Elastic::new(material.density, e.young, e.poisson, e.loss)
}

/// Rayon de la boule pleine de cette masse.
fn ball(mass: f64, density: f64) -> f64 {
    (0.75 * mass / (PI * density)).cbrt()
}

/// Où l'on écoute.
#[derive(Debug, Clone, Copy)]
pub struct Ear {
    pub at: DVec3,
    /// Direction de la droite.
    pub right: DVec3,
}

impl Ear {
    pub fn new(camera: &Camera) -> Self {
        let right = camera.forward().cross(DVec3::Z).normalize_or_zero();
        Self {
            at: camera.eye,
            right,
        }
    }
}

/// Un son prêt à jouer.
struct Voice {
    samples: Track,
    /// Pression la plus forte à 1 m de la source, en Pa.
    peak: f32,
    /// Valeurs à attendre avant de commencer.
    delay: usize,
    next: usize,
}

impl Voice {
    /// Rapproche les bruits faibles des bruits forts, comme au cinéma : d'un choc à un
    /// frottement, la pression varie de 1 à 1000, trop pour des haut-parleurs. L'écart en
    /// décibels est divisé par deux ; l'effet de la distance reste entier.
    fn balance(&mut self) {
        let gain = (FULL_SCALE as f32 / self.peak.max(1e-4)).sqrt();
        for sample in &mut self.samples {
            *sample = sample.map(|p| gain * p);
        }
    }
}

/// Calcule les sons, en gardant les vibrations des formes déjà vues.
struct Studio {
    rate: f64,
    /// Graine du bruit des glissements.
    seed: u64,
    known: HashMap<u64, Option<Arc<Modes>>>,
}

impl Studio {
    fn new(rate: f64) -> Self {
        Self {
            rate,
            seed: 1,
            known: HashMap::new(),
        }
    }

    /// Vibrations de la pièce ; aucune si sa forme ne s'y prête pas (éclat plat).
    fn modes(&mut self, noise: &Noise) -> Option<Arc<Modes>> {
        let vertices: Arc<[Vertex]> = match noise.mesh {
            Mesh::Fragment(_) => noise.fragment.clone()?,
            Mesh::Cube => mesh::cube().into(),
            Mesh::Sphere | Mesh::Puff => mesh::sphere().into(),
            Mesh::Cylinder => mesh::cylinder().into(),
            Mesh::Prism(sides) => mesh::prism(sides).into(),
            Mesh::Pyramid(sides) => mesh::pyramid(sides).into(),
            Mesh::Custom(outline) => mesh::custom(&outline).into(),
        };
        let mut key = DefaultHasher::new();
        noise.material.name.hash(&mut key);
        noise.scale.to_array().map(f64::to_bits).hash(&mut key);
        noise.mass.to_bits().hash(&mut key);
        bytemuck::cast_slice::<Vertex, u8>(&vertices).hash(&mut key);
        if self.known.len() >= REMEMBERED {
            self.known.clear();
        }
        self.known
            .entry(key.finish())
            .or_insert_with(|| {
                let mut triangles = photo::triangles(&vertices, noise.scale);
                let volume: f64 = triangles
                    .iter()
                    .map(|[a, b, c]| a.dot(b.cross(*c)) / 6.0)
                    .sum();
                let filled = noise.mass / (noise.material.density * volume);
                if filled < 0.99 {
                    // Trop légère pour être pleine : une cavité de même forme.
                    let hole = (1.0 - filled).cbrt();
                    let inside: Vec<_> = triangles
                        .iter()
                        .map(|&[a, b, c]| [hole * a, hole * c, hole * b])
                        .collect();
                    triangles.extend(inside);
                }
                Modes::new(&triangles, elastic(noise.material).ok()?, DEGREE, HIGHEST)
                    .ok()
                    .map(Arc::new)
            })
            .clone()
    }

    /// Bruit d'un glissement, de valeur efficace 1, plus sourd s'il est lent.
    fn grit(&mut self, speed: f64) -> Vec<f64> {
        let count = (f64::from(2 * GRAIN_STEPS) * TIME_STEP * self.rate) as usize;
        let keep = (-2.0 * PI * speed / (BUMP * self.rate)).exp();
        // Hasard uniforme sur [−1, 1] : variance 1/3.
        let level = (3.0 * (1.0 + keep) / (1.0 - keep)).sqrt() * (1.0 - keep);
        let mut slow = 0.0;
        (0..count)
            .map(|index| {
                self.seed ^= self.seed << 13;
                self.seed ^= self.seed >> 7;
                self.seed ^= self.seed << 17;
                let white = (self.seed >> 11) as f64 / (1_u64 << 52) as f64 - 1.0;
                slow = keep * slow + level * white;
                // Deux grains qui se suivent gardent une puissance constante.
                slow * (PI * (index as f64 + 0.5) / count as f64).sin()
            })
            .collect()
    }

    /// Pression à 1 m, en Pa.
    fn sound(&mut self, noise: &Noise) -> Option<Vec<f32>> {
        let own = elastic(noise.material).ok()?;
        let concrete = Material::named("BETON")?;
        let round = |mass: f64, material: &Material| 1.0 / ball(mass, material.density);
        let curvature = round(noise.mass, noise.material);
        let supports: Vec<Support> = noise
            .holds
            .iter()
            .filter_map(|hold| {
                let (material, other) = hold
                    .other
                    .map_or((concrete, 0.0), |(m, mass)| (m, round(mass, m)));
                Some(Support {
                    point: hold.point,
                    normal: hold.force.try_normalize()?,
                    load: hold.force.length(),
                    radius: 1.0 / (curvature + other),
                    other: elastic(material).ok()?,
                    loss: CONTACT_LOSS,
                })
            })
            .collect();
        let modes = self.modes(noise)?.resting_on(&supports);
        // Les contacts dépassent un peu du maillage : hors du corps, les polynômes
        // n'ont plus de sens.
        let inside = |blows: &[Blow], share: f64| -> Vec<Blow> {
            blows
                .iter()
                .map(|&(p, f)| (modes.clamp(p), share * f))
                .collect()
        };
        let sound = match &noise.cause {
            Cause::Strike {
                blows,
                speed,
                body,
                other,
            } => {
                let mut inverse_mass = 1.0 / body;
                let mut curvature = curvature;
                let facing = match other {
                    Some((material, mass)) => {
                        inverse_mass += 1.0 / mass;
                        if mass.is_finite() {
                            curvature += round(*mass, material);
                        }
                        material
                    }
                    None => concrete,
                };
                let duration = contact_time(
                    1.0 / inverse_mass,
                    1.0 / curvature,
                    own,
                    elastic(facing).ok()?,
                    *speed,
                );
                modes.strike(&inside(blows, 1.0), duration, *body).ok()?
            }
            Cause::Slide {
                pushes,
                speed,
                body,
            } => {
                let force = self.grit(*speed);
                let total = load(pushes);
                let share = GRIT * (total * speed).sqrt() / total;
                let pushes = inside(pushes, share);
                let ringing = 0.5;
                let mut mono = modes
                    .respond(&pushes, &force, self.rate, *body, ringing)
                    .ok()?;
                let rest = mono.len() - force.len();
                if rest == (ringing * self.rate) as usize {
                    fade(&mut mono, rest / 2);
                }
                return Some(mono);
            }
            Cause::Snap { point, force } => {
                // La fissure traverse la pièce à la vitesse des ondes de cisaillement.
                let duration = 2.0 * modes.radius() / own.shear_speed();
                modes.snap(modes.clamp(*point), *force, duration).ok()?
            }
        };
        let length = sound.length();
        let count = (length.min(LONGEST) * self.rate) as usize;
        let mut mono = vec![0.0_f32; count];
        sound.add_to(&mut mono, self.rate, 0.0);
        if length > LONGEST {
            fade(&mut mono, count / 4);
        }
        Some(mono)
    }

    /// Le son tel qu'il arrive aux deux oreilles, échos compris, en Pa.
    fn voice(&mut self, noise: &Noise, place: &Place) -> Option<Voice> {
        let mono = self.sound(noise)?;
        let ear = place.ear;
        let paths = place
            .room
            .paths(&place.routes, ear.at, noise.position, Some(noise.part));
        let level = |path: &Echo| path.kept / path.distance.max(NEAREST);
        // Au premier rang, le son direct, même caché : les échos se comparent à lui.
        let loud = FAINT * level(&paths[0]);
        let paths: Vec<_> = paths
            .into_iter()
            .take(2 + ECHOES)
            .filter(|path| level(path) >= loud)
            .collect();
        let late = |path: &Echo| (path.distance.max(NEAREST) / SOUND_SPEED * self.rate) as usize;
        let first = paths.iter().map(late).min()?;
        let last = paths.iter().map(late).max()?;
        // Le son contourné s'étale un peu.
        let tail = (0.02 * self.rate) as usize;
        let mut samples = vec![[0.0_f32; 2]; mono.len() + last - first + tail];
        for path in &paths {
            // Équilibre gauche-droite à puissance constante.
            let side = 0.8 * path.from.dot(ear.right);
            let [left, right] =
                [1.0 - side, 1.0 + side].map(|part| (level(path) * part.sqrt()) as f32);
            let sound = path.filter(&mono, self.rate);
            for (out, high) in samples[late(path) - first..].iter_mut().zip(sound) {
                out[0] += left * high;
                out[1] += right * high;
            }
        }
        Some(Voice {
            samples,
            peak: mono.iter().fold(0.0, |m, p| m.max(p.abs())),
            delay: (noise.time * self.rate) as usize + first,
            next: 0,
        })
    }
}

/// Éteint les `count` dernières valeurs.
fn fade(sound: &mut [f32], count: usize) {
    for (left, sample) in sound.iter_mut().rev().take(count).enumerate() {
        *sample *= left as f32 / count as f32;
    }
}

/// Somme des sons en cours, en Pa ; retire ceux qui sont finis.
fn mix(voices: &mut Vec<Voice>) -> [f32; 2] {
    let mut sum = [0.0; 2];
    voices.retain_mut(|voice| {
        if voice.delay > 0 {
            voice.delay -= 1;
            return true;
        }
        let Some([left, right]) = voice.samples.get(voice.next) else {
            return false;
        };
        sum[0] += left;
        sum[1] += right;
        voice.next += 1;
        true
    });
    sum
}

/// Ramène la pression dans ce que la carte son accepte, sans claquement.
fn soften(pressure: f32, gain: f32) -> f32 {
    (pressure * gain).tanh()
}

/// Gain d'un niveau du menu : 8 dB par cran, 0 coupe.
fn gain(level: u8) -> f32 {
    if level == 0 {
        0.0
    } else {
        (10.0_f64.powf(0.4 * (f64::from(level) - 3.0)) / FULL_SCALE) as f32
    }
}

type Batch = (Instant, Ear, Vec<Noise>, Vec<Obstacle>);

/// La sortie son et le fil qui la nourrit.
pub struct Speaker {
    _stream: cpal::Stream,
    noises: Sender<Batch>,
    gain: Arc<AtomicU32>,
}

fn stream<T: SizedSample + FromSample<f32>>(
    device: &cpal::Device,
    config: cpal::StreamConfig,
    ready: Receiver<Voice>,
    gain: Arc<AtomicU32>,
) -> Result<cpal::Stream, cpal::Error> {
    let channels = usize::from(config.channels).max(1);
    let mut voices = Vec::with_capacity(256);
    device.build_output_stream(
        config,
        move |data: &mut [T], _: &cpal::OutputCallbackInfo| {
            voices.extend(ready.try_iter());
            let gain = f32::from_bits(gain.load(Ordering::Relaxed));
            for frame in data.chunks_mut(channels) {
                let [left, right] = mix(&mut voices).map(|p| soften(p, gain));
                for (channel, out) in frame.iter_mut().enumerate() {
                    *out = T::from_sample(match channel {
                        0 if channels == 1 => 0.5 * (left + right),
                        0 => left,
                        1 => right,
                        _ => 0.0,
                    });
                }
            }
        },
        |error| eprintln!("son : {error}"),
        None,
    )
}

impl Speaker {
    /// Ouvre la sortie son habituelle de l'ordinateur.
    pub fn open(level: u8) -> Result<Self, Box<dyn Error>> {
        let device = cpal::default_host()
            .default_output_device()
            .ok_or("aucune sortie son")?;
        let config = device.default_output_config()?;
        let rate = f64::from(config.sample_rate());
        let (play, ready) = mpsc::channel();
        let gain = Arc::new(AtomicU32::new(gain(level).to_bits()));
        let shared = gain.clone();
        let stream = match config.sample_format() {
            SampleFormat::F32 => stream::<f32>(&device, config.into(), ready, shared)?,
            SampleFormat::I16 => stream::<i16>(&device, config.into(), ready, shared)?,
            SampleFormat::I32 => stream::<i32>(&device, config.into(), ready, shared)?,
            SampleFormat::U16 => stream::<u16>(&device, config.into(), ready, shared)?,
            other => return Err(format!("format de son {other} non géré").into()),
        };
        stream.play()?;
        let (noises, received) = mpsc::channel::<Batch>();
        // Le fil se termine quand `noises` est abandonné.
        thread::Builder::new().name("son".into()).spawn(move || {
            let mut studio = Studio::new(rate);
            for (asked, ear, batch, obstacles) in received {
                let place = Place::new(&obstacles, ear);
                for noise in batch {
                    if asked.elapsed() > LATE {
                        // Garde quand même les vibrations, pour la prochaine fois.
                        studio.modes(&noise);
                        continue;
                    }
                    if let Some(mut voice) = studio.voice(&noise, &place) {
                        voice.balance();
                        if play.send(voice).is_err() {
                            return;
                        }
                    }
                }
            }
        })?;
        Ok(Self {
            _stream: stream,
            noises,
            gain,
        })
    }

    /// Règle le volume, de 0 (coupé) à 5.
    pub fn set_level(&self, level: u8) {
        self.gain.store(gain(level).to_bits(), Ordering::Relaxed);
    }

    /// Fait entendre ces bruits, parmi ces pièces.
    pub fn play(&self, noises: Vec<Noise>, around: Vec<Obstacle>, ear: Ear) {
        if !noises.is_empty() && f32::from_bits(self.gain.load(Ordering::Relaxed)) > 0.0 {
            // Un fil arrêté rend muet, sans arrêter le jeu.
            let _ = self.noises.send((Instant::now(), ear, noises, around));
        }
    }
}

/// Bande son de la scène pendant `seconds`, en Pa, et nombre de bruits.
fn record(
    scene: &mut Scene,
    ear: Ear,
    seconds: f64,
    rate: u32,
) -> Result<(Track, usize, f32), Box<dyn Error>> {
    let mut studio = Studio::new(f64::from(rate));
    let mut track = vec![[0.0_f32; 2]; (seconds * f64::from(rate)) as usize];
    let (mut count, mut top) = (0, 0.0_f32);
    for step in 0..(seconds / TIME_STEP).round() as u64 {
        scene.step()?;
        let start = (step as f64 * TIME_STEP * f64::from(rate)) as usize;
        let mut noises = scene.take_noises();
        if noises.is_empty() {
            continue;
        }
        loudest(&mut noises);
        let place = Place::new(&scene.obstacles(), ear);
        for noise in noises {
            let Some(mut voice) = studio.voice(&noise, &place) else {
                continue;
            };
            top = top.max(voice.peak);
            voice.balance();
            count += 1;
            let place = track.iter_mut().skip(start + voice.delay);
            for (out, sample) in place.zip(&voice.samples) {
                out[0] += sample[0];
                out[1] += sample[1];
            }
        }
    }
    Ok((track, count, top))
}

/// Enregistre le son de la scène, entendu de la caméra, dans un fichier WAV.
pub fn save(
    scene: &mut Scene,
    camera: &Camera,
    seconds: f64,
    path: &Path,
) -> Result<(), Box<dyn Error>> {
    const RATE: u32 = 48_000;
    let (track, count, top) = record(scene, Ear::new(camera), seconds, RATE)?;
    let bytes = (track.len() * 4) as u32;
    let mut file = Vec::with_capacity(44 + bytes as usize);
    file.extend(b"RIFF");
    file.extend((36 + bytes).to_le_bytes());
    file.extend(b"WAVEfmt ");
    file.extend(16_u32.to_le_bytes());
    // PCM, deux voies.
    file.extend([1_u16, 2].map(u16::to_le_bytes).concat());
    file.extend([RATE, RATE * 4].map(u32::to_le_bytes).concat());
    file.extend([4_u16, 16].map(u16::to_le_bytes).concat());
    file.extend(b"data");
    file.extend(bytes.to_le_bytes());
    let gain = gain(3);
    for pressure in track.iter().flatten() {
        file.extend(((soften(*pressure, gain) * 32767.0) as i16).to_le_bytes());
    }
    if let Some(folder) = path.parent() {
        std::fs::create_dir_all(folder)?;
    }
    std::fs::write(path, file)?;
    println!(
        "{} : {count} bruits, pression la plus forte {top:.2} Pa à 1 m",
        path.display()
    );
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scene::Kind;

    fn struck(name: &str, mesh: Mesh, half: f64, hollow: f64) -> Noise {
        let material = Material::named(name).unwrap();
        let volume = match mesh {
            Mesh::Sphere => 4.0 / 3.0 * PI * half.powi(3),
            _ => 8.0 * half.powi(3),
        };
        let mass = hollow * material.density * volume;
        Noise {
            part: 0,
            holds: Vec::new(),
            material,
            mesh,
            scale: DVec3::splat(half),
            fragment: None,
            mass,
            position: DVec3::new(0.0, 1.0, 0.0),
            cause: Cause::Strike {
                blows: vec![(half * DVec3::new(0.3, 0.2, -1.0), DVec3::Z)],
                speed: 1.0,
                body: mass,
                other: None,
            },
            time: 0.0,
        }
    }

    const EAR: Ear = Ear {
        at: DVec3::ZERO,
        right: DVec3::X,
    };

    /// Plein air, sans sol.
    fn open() -> Place {
        let room = Room::new(None);
        let routes = room.routes(EAR.at);
        Place {
            room,
            routes,
            ear: EAR,
        }
    }

    #[test]
    fn every_unit_mesh_can_ring_and_a_light_ball_is_hollow() {
        let mut studio = Studio::new(48e3);
        for mesh in [
            Mesh::Cube,
            Mesh::Sphere,
            Mesh::Cylinder,
            Mesh::Prism(5),
            Mesh::Pyramid(4),
        ] {
            let modes = studio.modes(&struck("ACIER", mesh, 0.15, 1.0));
            assert!(modes.is_some_and(|m| m.modes.len() > 3), "{mesh:?}");
        }
        let mut lowest = |hollow| {
            let noise = struck("ACIER", Mesh::Sphere, 0.15, hollow);
            let modes = studio.modes(&noise).unwrap();
            let mass = modes.volume() * noise.material.density;
            // Le maillage à facettes est un peu plus petit que la boule.
            assert!((mass / noise.mass - 1.0).abs() < 0.03, "{mass}");
            modes.modes[0].frequency()
        };
        let (full, shell) = (lowest(1.0), lowest(0.18));
        assert!(shell < 0.6 * full, "{shell} {full}");
    }

    #[test]
    fn steel_rings_longer_and_higher_than_wood() {
        let mut studio = Studio::new(48e3);
        let mut sound = |name| {
            let noise = struck(name, Mesh::Cube, 0.1, 1.0);
            let first = studio.modes(&noise).unwrap().modes[0].frequency();
            (studio.sound(&noise).unwrap().len(), first)
        };
        let (steel, wood) = (sound("ACIER"), sound("PIN"));
        assert!(steel.0 > 5 * wood.0, "{steel:?} {wood:?}");
        assert!(steel.1 > wood.1);
    }

    #[test]
    fn a_noise_on_the_right_is_louder_there_later_and_weaker_when_far() {
        let mut studio = Studio::new(48e3);
        let mut heard = |position| {
            let noise = Noise {
                position,
                ..struck("ACIER", Mesh::Cube, 0.1, 1.0)
            };
            let voice = studio.voice(&noise, &open()).unwrap();
            let energy = |side: usize| {
                let squares = voice.samples.iter().map(|s| f64::from(s[side]).powi(2));
                squares.sum::<f64>()
            };
            (energy(0), energy(1), voice.delay)
        };
        let near = heard(DVec3::X);
        let far = heard(4.0 * DVec3::X);
        assert!(near.1 > 5.0 * near.0);
        assert!((near.1 / far.1 / 16.0 - 1.0).abs() < 1e-3);
        assert_eq!(near.2, (48e3 / SOUND_SPEED) as usize);
        assert_eq!(far.2, (4.0 * 48e3 / SOUND_SPEED) as usize);
    }

    #[test]
    fn a_held_block_rings_shorter_and_a_faster_slide_is_louder() {
        let mut studio = Studio::new(48e3);
        let energy = |sound: &[f32]| sound.iter().map(|p| f64::from(*p).powi(2)).sum::<f64>();
        // Énergie restante après 0,1 s, posé sur le sol par `corners`, sur ce qu'elle
        // serait en l'air.
        let mut left = |free: Noise, corners: &[DVec3]| {
            let load = free.mass * 9.81 / corners.len() as f64;
            let hold = |&point: &DVec3| Hold {
                point,
                force: load * DVec3::Z,
                other: None,
            };
            let held = Noise {
                holds: corners.iter().map(hold).collect(),
                ..free.clone()
            };
            let mut late = |noise| energy(studio.sound(noise).unwrap().get(4800..).unwrap_or(&[]));
            late(&held) / late(&free)
        };
        let corners = |half: DVec3| {
            [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]
                .map(|(x, y)| half * DVec3::new(x, y, -1.0))
        };
        let cube = left(
            struck("ACIER", Mesh::Cube, 0.1, 1.0),
            &corners(DVec3::splat(0.1)),
        );
        let ball = left(
            struck("ACIER", Mesh::Sphere, 0.15, 0.18),
            &[DVec3::new(0.0, 0.0, -0.15)],
        );
        let half = DVec3::new(0.3, 0.2, 0.01);
        let mut plate = struck("ACIER", Mesh::Cube, 1.0, 1.0);
        plate.scale = half;
        plate.mass = plate.material.density * 8.0 * half.x * half.y * half.z;
        if let Cause::Strike { blows, body, .. } = &mut plate.cause {
            blows[0].0 = DVec3::new(0.1, 0.05, 0.01);
            *body = plate.mass;
        }
        let plate = left(plate, &corners(half));
        println!("énergie après 0,1 s, posé / en l'air : cube {cube}, boule {ball}, tôle {plate}");
        assert!(cube < 1.0 && ball < 0.7 && plate < 0.7);

        let mut slide = |speed| {
            let noise = Noise {
                cause: Cause::Slide {
                    pushes: vec![(DVec3::new(0.0, 0.0, -0.1), 600.0 * DVec3::Z)],
                    speed,
                    body: 62.0,
                },
                ..struck("ACIER", Mesh::Cube, 0.1, 1.0)
            };
            let sound = studio.sound(&noise).unwrap();
            println!(
                "glissement à {speed} m/s : {:.4} Pa",
                (energy(&sound[..3200]) / 3200.0).sqrt()
            );
            energy(&sound)
        };
        let (slow, fast) = (slide(0.2), slide(2.0));
        assert!(fast > 5.0 * slow, "{slow} {fast}");
        let grit: Vec<f32> = studio.grit(1.0).iter().map(|&x| x as f32).collect();
        // Une fenêtre en sinus garde la moitié de la puissance.
        let power = energy(&grit) / grit.len() as f64;
        assert!((power - 0.5).abs() < 0.15, "{power}");
    }

    #[test]
    fn a_wall_adds_a_later_and_weaker_copy() {
        let mut studio = Studio::new(48e3);
        let noise = struck("PIN", Mesh::Cube, 0.1, 1.0);
        let mut place = open();
        let alone = studio.voice(&noise, &place).unwrap();
        let half = DVec3::new(20.0, 0.5, 20.0);
        let Hitbox::Convex(faces) = Hitbox::block(half) else {
            unreachable!()
        };
        let pose = (DVec3::new(0.0, 9.0, 0.0), DQuat::IDENTITY);
        place.room.add(
            1,
            &faces,
            half.length(),
            pose,
            (absorption(noise.material), noise.material.density),
        );
        place.routes = place.room.routes(EAR.at);
        let both = studio.voice(&noise, &place).unwrap();
        // Source à 1 m, mur à 8,5 m : l'écho parcourt 16 m, soit 15 de plus.
        let late = (15.0 / SOUND_SPEED * 48e3) as usize;
        assert_eq!(both.delay, alone.delay);
        assert!((both.samples.len() - alone.samples.len()).abs_diff(late) <= 1);
        let top = |s: &[[f32; 2]]| s.iter().fold(0.0_f32, |m, p| m.max(p[0].abs()));
        let ratio = top(&both.samples[late - 2..]) / top(&alone.samples);
        let expected = 0.93_f32.sqrt() / 16.0;
        assert!((ratio / expected - 1.0).abs() < 0.2, "{ratio} {expected}");
    }

    #[test]
    fn a_wall_in_between_muffles_mostly_the_high_notes() {
        let mut studio = Studio::new(48e3);
        let noise = Noise {
            position: DVec3::new(0.0, 6.0, 0.0),
            ..struck("ACIER", Mesh::Cube, 0.1, 1.0)
        };
        let mut place = open();
        let alone = studio.voice(&noise, &place).unwrap();
        // Mur de brique dont le bord droit dépasse l'axe de 0,5 m.
        let half = DVec3::new(20.0, 0.1, 20.0);
        let Hitbox::Convex(faces) = Hitbox::block(half) else {
            unreachable!()
        };
        let brick = Material::named("BRIQUE").unwrap();
        let pose = (DVec3::new(-19.5, 3.0, 0.0), DQuat::IDENTITY);
        let surface = (absorption(brick), brick.density);
        place.room.add(1, &faces, half.length(), pose, surface);
        place.routes = place.room.routes(EAR.at);
        let hidden = studio.voice(&noise, &place).unwrap();
        // Énergie autour de ces fréquences, dans une oreille.
        let band = |voice: &Voice, ear: usize, center: f64| -> f64 {
            (0..24)
                .map(|i| {
                    let pace = 2.0 * PI * center * (0.8 + 0.4 * f64::from(i) / 24.0) / 48e3;
                    let (mut re, mut im) = (0.0, 0.0);
                    for (n, sample) in voice.samples.iter().take(4800).enumerate() {
                        let (sin, cos) = (pace * n as f64).sin_cos();
                        re += cos * f64::from(sample[ear]);
                        im += sin * f64::from(sample[ear]);
                    }
                    re * re + im * im
                })
                .sum()
        };
        let lost = |f| 10.0 * (band(&alone, 1, f) / band(&hidden, 1, f)).log10();
        let (low, high) = (lost(200.0), lost(8000.0));
        println!("perdu : {low:.1} dB à 200 Hz, {high:.1} dB à 8 kHz");
        assert!(low > 3.0 && high > low + 6.0, "{low} {high}");
        // Il semble venir du bord, à droite.
        assert!(band(&hidden, 1, 1000.0) > band(&hidden, 0, 1000.0));
    }

    #[test]
    fn the_mix_adds_waits_and_forgets() {
        let voice = |delay| Voice {
            samples: vec![[1.0, 2.0]; 2],
            peak: 2.0,
            delay,
            next: 0,
        };
        let mut voices = vec![voice(0), voice(1)];
        let heard: Vec<_> = (0..4).map(|_| mix(&mut voices)).collect();
        assert_eq!(heard, [[1.0, 2.0], [2.0, 4.0], [1.0, 2.0], [0.0, 0.0]]);
        assert!(voices.is_empty());
        // Un bruit 100 fois plus faible à 1 m n'est plus que 10 fois plus faible.
        let level = |peak: f32| {
            let mut voice = Voice {
                samples: vec![[peak, 0.0]],
                peak,
                delay: 0,
                next: 0,
            };
            voice.balance();
            voice.samples[0][0]
        };
        assert!((level(1.0) / level(0.01) - 10.0).abs() < 1e-3);
        assert_eq!(gain(0), 0.0);
        assert!(gain(5) > gain(4) && soften(1e9, gain(5)) <= 1.0);
    }

    #[test]
    fn falling_shapes_are_heard_and_resting_ones_are_silent() {
        let mut scene = Scene::new(Kind::Shapes).unwrap();
        let (track, count, top) = record(&mut scene, EAR, 1.0, 8000).unwrap();
        assert!(count > 5, "{count}");
        assert!(track.iter().flatten().all(|p| p.is_finite()));
        assert!(track.iter().flatten().any(|p| p.abs() > 0.01));
        assert!(top > 0.1, "{top}");
        // Un mur posé ne fait pas de bruit.
        let mut wall = Scene::new(Kind::Wall).unwrap();
        for _ in 0..30 {
            wall.step().unwrap();
        }
        wall.take_noises();
        let (_, count, _) = record(&mut wall, EAR, 0.5, 8000).unwrap();
        assert_eq!(count, 0);
    }

    /// À lancer avec `--release` : c'est la durée qui compte.
    #[test]
    #[ignore = "mesure : cargo test --release -p sandbox -- --ignored --nocapture computing_a_noise"]
    fn computing_a_noise_is_fast_enough() {
        for (name, mesh, hollow) in [
            ("PIN", Mesh::Cube, 1.0),
            ("ACIER", Mesh::Sphere, 0.18),
            ("ACIER", Mesh::Cylinder, 1.0),
        ] {
            let mut studio = Studio::new(48e3);
            let noise = struck(name, mesh, 0.2, hollow);
            let start = Instant::now();
            let modes = studio.modes(&noise).unwrap();
            let first = start.elapsed();
            let voice = studio.voice(&noise, &open()).unwrap();
            let second = start.elapsed() - first;
            let top = voice
                .samples
                .iter()
                .flatten()
                .fold(0.0_f32, |m, p| m.max(p.abs()));
            println!(
                "{name} {mesh:?} : {} modes dès {:.0} Hz en {first:.1?}, son de {:.2} s en {second:.1?}, {top:.2} Pa",
                modes.modes.len(),
                modes.modes[0].frequency(),
                voice.samples.len() as f64 / 48e3,
            );
            assert!(first < Duration::from_millis(100) && second < Duration::from_millis(50));
        }
        // Le lieu : quatre murs de briques, 200 en tout.
        let half = DVec3::new(0.25, 0.1, 0.125);
        let brick = Arc::new(Hitbox::block(half));
        let bricks: Vec<Obstacle> = (0..200_u32)
            .map(|i| {
                let (side, along, row) = (i % 4, (i / 4) % 10, i / 40);
                let turn = DQuat::from_rotation_z(f64::from(side) * PI / 2.0);
                let along = f64::from(along) * 0.5 - 2.25;
                let at = DVec3::new(along, 2.6, 0.125 + f64::from(row) * 0.25);
                Obstacle {
                    id: i.into(),
                    hitbox: brick.clone(),
                    radius: half.length(),
                    position: turn * at,
                    orientation: turn,
                    material: Material::named("BRIQUE").unwrap(),
                }
            })
            .collect();
        let ear = Ear {
            at: DVec3::new(0.3, 0.2, 0.6),
            ..EAR
        };
        let start = Instant::now();
        let place = Place::new(&bricks, ear);
        let built = start.elapsed();
        let mut studio = Studio::new(48e3);
        let noise = Noise {
            part: 999,
            position: DVec3::new(-1.0, 1.0, 0.4),
            ..struck("ACIER", Mesh::Cube, 0.1, 1.0)
        };
        studio.modes(&noise);
        let start = Instant::now();
        let paths = place
            .room
            .paths(&place.routes, ear.at, noise.position, None);
        let found = start.elapsed();
        let start = Instant::now();
        studio.voice(&noise, &place).unwrap();
        let whole = start.elapsed();
        println!(
            "200 briques : lieu en {built:.1?}, {} chemins en {found:.1?}, bruit en {whole:.1?}",
            paths.len()
        );
        assert!(built < Duration::from_millis(50) && whole < Duration::from_millis(80));
        // Le même bruit, caché derrière un des murs.
        let noise = Noise {
            position: DVec3::new(0.5, 6.0, 0.4),
            ..noise
        };
        let start = Instant::now();
        let paths = place
            .room
            .paths(&place.routes, ear.at, noise.position, None);
        let found = start.elapsed();
        let start = Instant::now();
        studio.voice(&noise, &place).unwrap();
        let whole = start.elapsed();
        println!(
            "caché : {} chemins en {found:.1?}, bruit en {whole:.1?}",
            paths.len()
        );
        assert!(whole < Duration::from_millis(80));
    }
}
