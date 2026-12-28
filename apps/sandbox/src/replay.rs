//! Enregistrement d'une simulation et relecture : le calcul peut prendre le
//! temps qu'il faut, il se revoit ensuite à vitesse réelle.
//!
//! La scène produit des images ([`Chunk`]) que l'application met bout à bout.
//! Le calcul continue pendant la relecture. [`Recording::write`] les garde sur
//! le disque.

use std::collections::BTreeMap;
use std::io::{self, Read, Write};
use std::sync::Arc;

use engine_core::{DQuat, DVec3};
use physics_structures::{Material, PartId};

use crate::build::Mesh;
use crate::mesh::Vertex;
use crate::scene::{Drawn, TIME_STEP, Visual};

/// Pas de calcul entre deux images : 60 images par seconde simulée.
pub const STEPS_PER_IMAGE: u32 = 2;
/// Images par seconde simulée.
const RATE: f64 = 1.0 / (TIME_STEP * STEPS_PER_IMAGE as f64);

/// Où est une pièce dans une image, en simple précision : c'est pour l'affichage.
#[derive(Debug, Clone, Copy)]
pub struct Pose {
    pub part: PartId,
    pub position: [f32; 3],
    pub orientation: [f32; 4],
}

impl Pose {
    pub fn new(part: PartId, position: DVec3, orientation: DQuat) -> Self {
        Self {
            part,
            position: position.as_vec3().to_array(),
            orientation: orientation.as_quat().to_array(),
        }
    }
}

/// Images calculées depuis la dernière remise.
#[derive(Debug, Default)]
pub struct Chunk {
    pub images: Vec<Vec<Pose>>,
    /// Apparence des pièces vues pour la première fois.
    pub looks: Vec<(PartId, Visual)>,
    /// Maillages des morceaux vus pour la première fois.
    pub meshes: Vec<(u64, Arc<[Vertex]>)>,
}

/// Tout ce qui a été calculé depuis le chargement de la scène.
#[derive(Debug, Default)]
pub struct Recording {
    images: Vec<Vec<Pose>>,
    looks: BTreeMap<PartId, Visual>,
    meshes: BTreeMap<u64, Arc<[Vertex]>>,
}

impl Recording {
    pub fn append(&mut self, chunk: Chunk) {
        self.images.extend(chunk.images);
        self.looks.extend(chunk.looks);
        self.meshes.extend(chunk.meshes);
    }

    pub fn is_empty(&self) -> bool {
        self.images.is_empty()
    }

    /// Durée simulée enregistrée, en secondes.
    pub fn seconds(&self) -> f64 {
        self.images.len().saturating_sub(1) as f64 / RATE
    }

    /// Mémoire occupée par les poses, en octets.
    pub fn bytes(&self) -> usize {
        self.images.iter().map(Vec::len).sum::<usize>() * size_of::<Pose>()
    }

    pub fn meshes(&self) -> &BTreeMap<u64, Arc<[Vertex]>> {
        &self.meshes
    }

    /// Ce qui se voit à cet instant, en secondes depuis le début.
    pub fn at(&self, time: f64) -> Vec<Drawn> {
        let last = self.images.len().saturating_sub(1);
        let index = ((time * RATE).round().max(0.0) as usize).min(last);
        let Some(image) = self.images.get(index) else {
            return Vec::new();
        };
        image
            .iter()
            .filter_map(|pose| {
                let [x, y, z] = pose.position.map(f64::from);
                let [i, j, k, w] = pose.orientation.map(f64::from);
                Some(Drawn {
                    position: DVec3::new(x, y, z),
                    orientation: DQuat::from_xyzw(i, j, k, w).normalize(),
                    visual: *self.looks.get(&pose.part)?,
                })
            })
            .collect()
    }
}

/// En-tête d'un fichier de relecture, version comprise.
const MAGIC: &[u8] = b"SPAGE REPLAY 3\n";
/// Version 2 : sans matière, encore lisible.
const UNNAMED: &[u8; MAGIC.len()] = b"SPAGE REPLAY 2\n";
/// Version 1 : sans matière ni opacité, encore lisible.
const OPAQUE: &[u8; MAGIC.len()] = b"SPAGE REPLAY 1\n";

fn put_u64(out: &mut impl Write, value: u64) -> io::Result<()> {
    out.write_all(&value.to_le_bytes())
}

fn put_floats(out: &mut impl Write, values: &[f32]) -> io::Result<()> {
    values
        .iter()
        .try_for_each(|v| out.write_all(&v.to_le_bytes()))
}

fn get_u64(input: &mut impl Read) -> io::Result<u64> {
    let mut bytes = [0; 8];
    input.read_exact(&mut bytes)?;
    Ok(u64::from_le_bytes(bytes))
}

fn get_floats<const N: usize>(input: &mut impl Read) -> io::Result<[f32; N]> {
    let mut values = [0.0; N];
    for value in &mut values {
        let mut bytes = [0; 4];
        input.read_exact(&mut bytes)?;
        *value = f32::from_le_bytes(bytes);
    }
    Ok(values)
}

/// Matière nommée ; aucune si le nom est vide ou absent de la table.
fn get_material(input: &mut impl Read) -> io::Result<Option<&'static Material>> {
    let mut name = Vec::new();
    let length = get_u64(input)?;
    // Une longueur aberrante lit au plus ce que contient le fichier.
    if input.take(length).read_to_end(&mut name)? as u64 != length {
        return Err(unknown());
    }
    Ok(Material::named(
        std::str::from_utf8(&name).map_err(|_| unknown())?,
    ))
}

fn unknown() -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, "relecture illisible")
}

/// Genre et numéro d'un maillage.
fn mesh_code(mesh: Mesh) -> (u64, u64) {
    match mesh {
        Mesh::Cube => (0, 0),
        Mesh::Sphere => (1, 0),
        Mesh::Cylinder => (2, 0),
        Mesh::Prism(sides) => (3, u64::from(sides)),
        Mesh::Pyramid(sides) => (4, u64::from(sides)),
        Mesh::Fragment(number) => (5, number),
        Mesh::Puff => (6, 0),
        // Seul l'aperçu en a, et il n'est pas enregistré.
        Mesh::Custom(_) => (0, 0),
    }
}

fn mesh_of(code: (u64, u64)) -> io::Result<Mesh> {
    let sides = || {
        u32::try_from(code.1)
            .ok()
            .filter(|n| (crate::build::MIN_SIDES..=crate::build::MAX_SIDES).contains(n))
            .ok_or_else(unknown)
    };
    Ok(match code.0 {
        0 => Mesh::Cube,
        1 => Mesh::Sphere,
        2 => Mesh::Cylinder,
        3 => Mesh::Prism(sides()?),
        4 => Mesh::Pyramid(sides()?),
        5 => Mesh::Fragment(code.1),
        6 => Mesh::Puff,
        _ => return Err(unknown()),
    })
}

impl Recording {
    pub fn write(&self, out: &mut impl Write) -> io::Result<()> {
        out.write_all(MAGIC)?;
        put_u64(out, self.looks.len() as u64)?;
        for (part, visual) in &self.looks {
            let (kind, number) = mesh_code(visual.mesh);
            for value in [part.index(), kind, number] {
                put_u64(out, value)?;
            }
            put_floats(out, &visual.scale.as_vec3().to_array())?;
            put_floats(out, &visual.color)?;
            put_floats(out, &[visual.opacity])?;
            let name = visual.material.map_or("", |material| material.name);
            put_u64(out, name.len() as u64)?;
            out.write_all(name.as_bytes())?;
        }
        put_u64(out, self.meshes.len() as u64)?;
        for (&number, mesh) in &self.meshes {
            put_u64(out, number)?;
            put_u64(out, mesh.len() as u64)?;
            mesh.iter().try_for_each(|vertex| put_floats(out, vertex))?;
        }
        put_u64(out, self.images.len() as u64)?;
        for image in &self.images {
            put_u64(out, image.len() as u64)?;
            for pose in image {
                put_u64(out, pose.part.index())?;
                put_floats(out, &pose.position)?;
                put_floats(out, &pose.orientation)?;
            }
        }
        Ok(())
    }

    /// Relit ce que [`Recording::write`] a écrit. Les tailles annoncées ne
    /// servent pas à réserver la mémoire : un fichier abîmé échoue en lisant.
    pub fn read(input: &mut impl Read) -> io::Result<Self> {
        let mut magic = [0; MAGIC.len()];
        input.read_exact(&mut magic)?;
        let opaque = magic == *OPAQUE;
        let unnamed = opaque || magic == *UNNAMED;
        if magic != MAGIC && !unnamed {
            return Err(unknown());
        }
        let mut recording = Self::default();
        for _ in 0..get_u64(input)? {
            let part = PartId::from_index(get_u64(input)?);
            let mesh = mesh_of((get_u64(input)?, get_u64(input)?))?;
            let [x, y, z] = get_floats::<3>(input)?.map(f64::from);
            let color = get_floats(input)?;
            let [opacity] = if opaque { [1.0] } else { get_floats(input)? };
            let material = if unnamed { None } else { get_material(input)? };
            let scale = DVec3::new(x, y, z);
            let visual = Visual {
                mesh,
                scale,
                color,
                opacity,
                material,
            };
            recording.looks.insert(part, visual);
        }
        for _ in 0..get_u64(input)? {
            let number = get_u64(input)?;
            let mut mesh: Vec<Vertex> = Vec::new();
            for _ in 0..get_u64(input)? {
                mesh.push(get_floats(input)?);
            }
            recording.meshes.insert(number, mesh.into());
        }
        for _ in 0..get_u64(input)? {
            let mut image = Vec::new();
            for _ in 0..get_u64(input)? {
                image.push(Pose {
                    part: PartId::from_index(get_u64(input)?),
                    position: get_floats(input)?,
                    orientation: get_floats(input)?,
                });
            }
            recording.images.push(image);
        }
        Ok(recording)
    }
}

/// Vitesses de relecture proposées.
const SPEEDS: [f64; 6] = [0.1, 0.25, 0.5, 1.0, 2.0, 4.0];

/// Où en est la relecture.
#[derive(Debug, Clone, Copy)]
pub struct Playback {
    /// Instant affiché, en secondes simulées.
    pub time: f64,
    pub playing: bool,
    speed: usize,
}

impl Default for Playback {
    fn default() -> Self {
        Self {
            time: 0.0,
            playing: true,
            speed: 3,
        }
    }
}

impl Playback {
    pub fn speed(&self) -> f64 {
        SPEEDS[self.speed]
    }

    pub fn faster(&mut self, notches: i32) {
        let last = SPEEDS.len() as i32 - 1;
        self.speed = (self.speed as i32 + notches).clamp(0, last) as usize;
    }

    /// Avance de `elapsed` secondes réelles ; `scrub` vaut -1 ou 1 pendant
    /// qu'on cherche en arrière ou en avant, à deux fois la vitesse.
    pub fn advance(&mut self, elapsed: f64, scrub: f64, length: f64) {
        let rate = if scrub != 0.0 {
            2.0 * scrub * self.speed().max(1.0)
        } else if self.playing {
            self.speed()
        } else {
            0.0
        };
        self.time = (self.time + rate * elapsed).clamp(0.0, length);
    }

    /// Avance ou recule d'une image, en pause.
    pub fn nudge(&mut self, images: i32, length: f64) {
        self.playing = false;
        self.time = (self.time + f64::from(images) / RATE).clamp(0.0, length);
    }

    /// Texte à l'écran, dans les seuls caractères de la police.
    pub fn lines(&self, recording: &Recording, computing: bool) -> Vec<String> {
        let length = recording.seconds();
        const WIDTH: usize = 40;
        let done = if length > 0.0 {
            (self.time / length * WIDTH as f64).round() as usize
        } else {
            0
        };
        let bar: String = (0..WIDTH)
            .map(|i| if i < done { '=' } else { '-' })
            .collect();
        vec![
            format!(
                "REPLAY   {:.2} S SUR {length:.2} S CALCULEES   VITESSE X{}{}",
                self.time,
                self.speed(),
                if self.playing { "" } else { "   EN PAUSE" }
            ),
            format!("[{bar}]"),
            format!(
                "CALCUL: {}   MEMOIRE {:.0} MO",
                if computing { "EN COURS" } else { "EN PAUSE" },
                recording.bytes() as f64 / 1e6
            ),
            String::new(),
            "P: LECTURE OU PAUSE   FLECHES GAUCHE DROITE: CHERCHER".into(),
            "FLECHES HAUT BAS: VITESSE   , ET ;: UNE IMAGE".into(),
            "0: DEBUT   C: LANCER OU ARRETER LE CALCUL   R: REVENIR".into(),
        ]
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scene::{Kind, Scene};

    #[test]
    fn a_recording_replays_what_was_computed() {
        let mut scene = Scene::new(Kind::Wall).unwrap();
        scene
            .throw_ball(DVec3::new(0.0, -3.0, 0.8), DVec3::Y)
            .unwrap();
        let mut recording = Recording::default();
        scene.record();
        let start: Vec<DVec3> = scene.view().drawn(false).map(|b| b.position).collect();
        let mut end = Vec::new();
        for step in 1..=120 {
            scene.step().unwrap();
            // Remis par morceaux, comme depuis le fil de calcul.
            if step % 7 == 0 || step == 120 {
                recording.append(scene.take_chunk());
            }
            if step == 120 {
                end = scene.view().drawn(false).map(|b| b.position).collect();
            }
        }
        assert!((recording.seconds() - 1.0).abs() < 1e-9);
        for (time, expected) in [(0.0, &start), (1.0, &end), (99.0, &end)] {
            let seen = recording.at(time);
            assert_eq!(seen.len(), expected.len());
            for (drawn, expected) in seen.iter().zip(expected) {
                assert!((drawn.position - *expected).length() < 1e-5, "t = {time}");
            }
        }
        // La boule a bougé entre le début et la fin.
        assert!(start.iter().zip(&end).any(|(a, b)| a.distance(*b) > 0.5));
    }

    #[test]
    fn looks_are_kept_and_older_files_are_still_read() {
        let mut recording = Recording::default();
        let look = Visual {
            mesh: Mesh::Cube,
            scale: DVec3::ONE,
            color: [0.1, 0.2, 0.3],
            opacity: 0.35,
            material: Material::named("DIAMANT"),
        };
        recording.looks.insert(PartId::from_index(7), look);
        let mut bytes = Vec::new();
        recording.write(&mut bytes).unwrap();
        let read = |bytes: &[u8]| {
            let recording = Recording::read(&mut &bytes[..]).unwrap();
            recording.looks[&PartId::from_index(7)]
        };
        let name = |look: Visual| look.material.map(|m| m.name);
        assert_eq!(read(&bytes).opacity, 0.35);
        assert_eq!(name(read(&bytes)), Some("DIAMANT"));
        // Le même en version 2 : le nom suit en-tête, nombre, trois entiers, échelle,
        // couleur et opacité.
        bytes[..MAGIC.len()].copy_from_slice(UNNAMED);
        let at = MAGIC.len() + 8 + 3 * 8 + 7 * 4;
        bytes.drain(at..at + 8 + "DIAMANT".len());
        assert_eq!((read(&bytes).opacity, name(read(&bytes))), (0.35, None));
        // Et en version 1, sans l'opacité.
        bytes[..MAGIC.len()].copy_from_slice(OPAQUE);
        let at = MAGIC.len() + 8 + 3 * 8 + 6 * 4;
        bytes.drain(at..at + 4);
        let old = read(&bytes);
        assert_eq!((old.opacity, old.color), (1.0, look.color));
    }

    #[test]
    fn playback_stays_inside_what_exists() {
        let mut playback = Playback::default();
        playback.advance(10.0, 0.0, 2.0);
        assert_eq!(playback.time, 2.0);
        playback.advance(10.0, -1.0, 2.0);
        assert_eq!(playback.time, 0.0);
        playback.nudge(3, 2.0);
        assert!(!playback.playing && (playback.time - 0.05).abs() < 1e-12);
        playback.faster(-99);
        assert_eq!(playback.speed(), 0.1);
        playback.faster(99);
        assert_eq!(playback.speed(), 4.0);
    }
}
