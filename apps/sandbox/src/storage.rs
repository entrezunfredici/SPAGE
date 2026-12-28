//! Sauvegardes sur disque : scénarios de départ et relectures.
//!
//! Un **scénario** est la liste de ce qui a été fait sur une scène neuve avant
//! le premier pas : le refaire donne la même scène. C'est un fichier texte, aux
//! champs séparés par des tabulations. Une **relecture** est un fichier binaire
//! ([`Recording::write`]).

use std::fs::{self, File};
use std::io::{self, BufReader, BufWriter, Write};
use std::path::{Path, PathBuf};

use engine_core::{DQuat, DVec3};
use physics_structures::{Fixing, Material};

use crate::build::{Brush, FORMS, Form, MAX_SIDES, MIN_SIDES};
use crate::outline::Outline;
use crate::replay::Recording;
use crate::scene::Kind;
use crate::screenshot;
use crate::settings::Precision;

/// Dossier des sauvegardes, relatif au dossier de lancement.
pub const FOLDER: &str = "sauvegardes";

const SCENARIO: &str = "SPAGE SCENARIO 1";

/// Fixations d'une pose : la même partout, sauf pour les appuis cités.
#[derive(Debug, Clone, PartialEq)]
pub struct Fixings {
    pub common: Fixing,
    /// Rang de la pièce d'appui dans l'ordre de pose (`None` : le sol).
    pub others: Vec<(Option<usize>, Fixing)>,
}

impl Fixings {
    /// `COLLE`, ou `COLLE;SOL=ANCRAGE EN FONDATION;3=MORTIER`.
    fn text(&self) -> String {
        let mut text = self.common.name().to_string();
        for (support, fixing) in &self.others {
            let support = support.map_or_else(|| "SOL".into(), |rank| rank.to_string());
            text += &format!(";{support}={}", fixing.name());
        }
        text
    }

    fn parse(text: &str) -> Option<Self> {
        let named = |name: &str| Fixing::ALL.into_iter().find(|f| f.name() == name);
        let mut parts = text.split(';');
        let common = named(parts.next()?)?;
        let others = parts
            .map(|part| {
                let (support, fixing) = part.split_once('=')?;
                let support = match support {
                    "SOL" => None,
                    rank => Some(rank.parse().ok()?),
                };
                Some((support, named(fixing)?))
            })
            .collect::<Option<_>>()?;
        Some(Self { common, others })
    }
}

/// Une action de construction, rejouable.
#[derive(Debug, Clone)]
pub enum Op {
    Place {
        brush: Brush,
        position: DVec3,
        fixings: Fixings,
    },
    /// Retrait de la pièce de ce rang, dans l'ordre de pose.
    Remove(usize),
    /// Trou de la forme du pinceau, percé dans la pièce de ce rang.
    Drill {
        brush: Brush,
        rank: usize,
        position: DVec3,
        turn: DQuat,
    },
    /// Boule lancée.
    Ball { position: DVec3, velocity: DVec3 },
    /// Pièce chauffée au chalumeau, par son rang.
    Torch(usize),
    /// Nuage qui explose.
    Burst(DVec3),
}

#[derive(Debug, Clone)]
pub struct Scenario {
    pub kind: Kind,
    pub precision: Precision,
    pub ops: Vec<Op>,
}

fn numbers(values: &[f64]) -> String {
    // `{:?}` se relit au bit près.
    values
        .iter()
        .map(|v| format!("{v:?}"))
        .collect::<Vec<_>>()
        .join("\t")
}

/// `PAVE`, ou `SUR MESURE=0,0;8,0;6,4;2,4`.
fn form_text(brush: &Brush) -> String {
    let name = brush.form.name();
    match brush.form {
        Form::Custom => format!("{name}={}", brush.outline.text()),
        _ => name.into(),
    }
}

/// Nombre de côtés permis.
fn sides(text: &str) -> Option<u32> {
    let count = text.parse().ok()?;
    (MIN_SIDES..=MAX_SIDES).contains(&count).then_some(count)
}

fn form_of(text: &str) -> Option<(Form, Outline)> {
    let (name, outline) = match text.split_once('=') {
        Some((name, outline)) => (name, Some(Outline::parse(outline)?)),
        None => (text, None),
    };
    let form = FORMS.into_iter().find(|f| f.name() == name)?;
    // Un contour pour la forme sur mesure, et pour elle seule.
    ((form == Form::Custom) == outline.is_some()).then(|| (form, outline.unwrap_or_default()))
}

impl Scenario {
    pub fn text(&self) -> String {
        let mut text = format!(
            "{SCENARIO}\nscene\t{}\nprecision\t{}\n",
            self.kind.name(),
            self.precision.level()
        );
        for op in &self.ops {
            text += &match op {
                Op::Place {
                    brush,
                    position,
                    fixings,
                } => format!(
                    "pose\t{}\t{}\t{}\t{}\t{}\n",
                    form_text(brush),
                    brush.material.name,
                    fixings.text(),
                    brush.sides,
                    numbers(&[
                        position.x,
                        position.y,
                        position.z,
                        brush.size.x,
                        brush.size.y,
                        brush.size.z,
                        brush.angles.x,
                        brush.angles.y,
                        brush.angles.z,
                    ]),
                ),
                Op::Remove(rank) => format!("retrait\t{rank}\n"),
                Op::Drill {
                    brush,
                    rank,
                    position: at,
                    turn: q,
                } => format!(
                    "trou\t{}\t{}\t{rank}\t{}\n",
                    form_text(brush),
                    brush.sides,
                    numbers(&[
                        at.x,
                        at.y,
                        at.z,
                        q.x,
                        q.y,
                        q.z,
                        q.w,
                        brush.size.x,
                        brush.size.y,
                        brush.size.z,
                    ]),
                ),
                Op::Torch(rank) => format!("chalumeau\t{rank}\n"),
                Op::Burst(center) => {
                    format!("explosion\t{}\n", numbers(&[center.x, center.y, center.z]))
                }
                Op::Ball { position, velocity } => format!(
                    "boule\t{}\n",
                    numbers(&[
                        position.x, position.y, position.z, velocity.x, velocity.y, velocity.z
                    ])
                ),
            };
        }
        text
    }

    pub fn parse(text: &str) -> Result<Self, String> {
        let mut lines = text.lines();
        if lines.next() != Some(SCENARIO) {
            return Err("ce n'est pas un scénario SPAGE".into());
        }
        let mut found = Self {
            kind: Kind::Site,
            precision: Precision::new(Precision::LEVELS),
            ops: Vec::new(),
        };
        for line in lines.filter(|line| !line.is_empty()) {
            let fields: Vec<&str> = line.split('\t').collect();
            let bad = || format!("ligne illisible : {line}");
            let values = |from: usize, count: usize| -> Result<Vec<f64>, String> {
                let part = fields.get(from..).filter(|part| part.len() == count);
                part.ok_or_else(bad)?
                    .iter()
                    .map(|f| f.parse::<f64>().ok().filter(|v| v.is_finite()))
                    .collect::<Option<_>>()
                    .ok_or_else(bad)
            };
            let word = |index: usize| fields.get(index).copied().ok_or_else(bad);
            match fields[0] {
                "scene" => {
                    found.kind = Kind::ALL
                        .into_iter()
                        .find(|k| Ok(k.name()) == word(1))
                        .ok_or_else(bad)?;
                }
                "precision" => {
                    found.precision = Precision::new(word(1)?.parse().map_err(|_| bad())?);
                }
                "pose" => {
                    let v = values(5, 9)?;
                    let (form, outline) = form_of(word(1)?).ok_or_else(bad)?;
                    let brush = Brush {
                        form,
                        outline,
                        material: Material::named(word(2)?).ok_or_else(bad)?,
                        sides: sides(word(4)?).ok_or_else(bad)?,
                        size: DVec3::new(v[3], v[4], v[5]),
                        angles: DVec3::new(v[6], v[7], v[8]),
                        snap: false,
                        magnet: false,
                    };
                    found.ops.push(Op::Place {
                        brush,
                        position: DVec3::new(v[0], v[1], v[2]),
                        fixings: Fixings::parse(word(3)?).ok_or_else(bad)?,
                    });
                }
                "trou" => {
                    let v = values(4, 10)?;
                    let (form, outline) = form_of(word(1)?).ok_or_else(bad)?;
                    let turn = DQuat::from_xyzw(v[3], v[4], v[5], v[6]);
                    if !turn.is_normalized() {
                        return Err(bad());
                    }
                    found.ops.push(Op::Drill {
                        brush: Brush {
                            form,
                            outline,
                            sides: sides(word(2)?).ok_or_else(bad)?,
                            size: DVec3::new(v[7], v[8], v[9]),
                            ..Brush::default()
                        },
                        rank: word(3)?.parse().map_err(|_| bad())?,
                        position: DVec3::new(v[0], v[1], v[2]),
                        turn,
                    });
                }
                "retrait" => {
                    let rank = word(1)?.parse().map_err(|_| bad())?;
                    found.ops.push(Op::Remove(rank));
                }
                "chalumeau" => {
                    let rank = word(1)?.parse().map_err(|_| bad())?;
                    found.ops.push(Op::Torch(rank));
                }
                "explosion" => {
                    let v = values(1, 3)?;
                    found.ops.push(Op::Burst(DVec3::new(v[0], v[1], v[2])));
                }
                "boule" => {
                    let v = values(1, 6)?;
                    found.ops.push(Op::Ball {
                        position: DVec3::new(v[0], v[1], v[2]),
                        velocity: DVec3::new(v[3], v[4], v[5]),
                    });
                }
                _ => return Err(bad()),
            }
        }
        Ok(found)
    }
}

/// Genre de sauvegarde, reconnu à son extension.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Saved {
    Scenario,
    Replay,
}

impl Saved {
    fn name(self) -> (&'static str, &'static str) {
        match self {
            Self::Scenario => ("scenario", "spg"),
            Self::Replay => ("replay", "spr"),
        }
    }

    pub fn of(file: &str) -> Option<Self> {
        [Self::Scenario, Self::Replay].into_iter().find(|saved| {
            Path::new(file)
                .extension()
                .is_some_and(|e| e == saved.name().1)
        })
    }
}

/// Sauvegardes du dossier, la plus récente d'abord.
pub fn list(folder: &Path) -> Vec<String> {
    let mut found: Vec<(std::time::SystemTime, String)> = fs::read_dir(folder)
        .into_iter()
        .flatten()
        .filter_map(|entry| {
            let entry = entry.ok()?;
            let name = entry.file_name().into_string().ok()?;
            Saved::of(&name)?;
            Some((entry.metadata().ok()?.modified().ok()?, name))
        })
        .collect();
    found.sort_by(|a, b| b.cmp(a));
    found.into_iter().map(|(_, name)| name).collect()
}

/// Crée un fichier neuf au premier numéro libre, sans rien écraser.
fn create(folder: &Path, (stem, extension): (&str, &str)) -> io::Result<(File, PathBuf)> {
    fs::create_dir_all(folder)?;
    for number in 1..10_000 {
        let path = folder.join(format!("{stem}-{number:02}.{extension}"));
        match File::create_new(&path) {
            Ok(file) => return Ok((file, path)),
            Err(error) if error.kind() == io::ErrorKind::AlreadyExists => {}
            Err(error) => return Err(error),
        }
    }
    Err(io::Error::other("trop de sauvegardes"))
}

fn file_name(path: &Path) -> String {
    path.file_name()
        .map_or_else(String::new, |n| n.to_string_lossy().into_owned())
}

/// Écrit le scénario ; retourne le nom du fichier.
pub fn save_scenario(folder: &Path, scenario: &Scenario) -> io::Result<String> {
    let (mut file, path) = create(folder, Saved::Scenario.name())?;
    file.write_all(scenario.text().as_bytes())?;
    Ok(file_name(&path))
}

/// Écrit la relecture ; retourne le nom du fichier.
pub fn save_replay(folder: &Path, recording: &Recording) -> io::Result<String> {
    let (file, path) = create(folder, Saved::Replay.name())?;
    let mut out = BufWriter::new(file);
    recording.write(&mut out)?;
    out.flush()?;
    Ok(file_name(&path))
}

/// Enregistre une photo RVBA au format PNG.
pub fn save_photo(
    folder: &Path,
    pixels: &[u8],
    size: (u32, u32),
) -> Result<String, Box<dyn std::error::Error>> {
    let (file, path) = create(folder, ("photo", "png"))?;
    screenshot::write_png(file, pixels, size)?;
    Ok(file_name(&path))
}

pub fn load_scenario(folder: &Path, file: &str) -> Result<Scenario, String> {
    let text = fs::read_to_string(folder.join(file)).map_err(|e| e.to_string())?;
    Scenario::parse(&text)
}

pub fn load_replay(folder: &Path, file: &str) -> io::Result<Recording> {
    Recording::read(&mut BufReader::new(File::open(folder.join(file))?))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scene::Scene;

    /// Dossier vide propre à ce test.
    fn scratch(name: &str) -> PathBuf {
        let folder = std::env::temp_dir().join(format!("spage-{name}-{}", std::process::id()));
        let _ = fs::remove_dir_all(&folder);
        folder
    }

    fn bits(scene: &Scene) -> Vec<u64> {
        scene
            .view()
            .drawn(false)
            .flat_map(|body| {
                let (p, q) = (body.position, body.orientation);
                [p.x, p.y, p.z, q.x, q.y, q.z, q.w].map(f64::to_bits)
            })
            .collect()
    }

    /// Scène construite avant tout pas : une poutre, un bloc, un retrait et une
    /// boule.
    fn built() -> Scene {
        let mut scene = Scene::new(Kind::Wall).unwrap();
        let brush = Brush {
            material: Material::named("ACIER CR-MO").unwrap(),
            size: DVec3::new(0.3, 0.5, 0.2),
            angles: DVec3::new(0.0, 0.0, 0.5),
            snap: false,
            ..Brush::default()
        };
        let drawn = Brush {
            form: Form::Custom,
            outline: Outline::new(&[(0, 0), (9, 1), (3, 7)]).unwrap(),
            ..brush
        };
        for (brush, x, fixing) in [(drawn, -2.0, Fixing::Anchor), (brush, 2.0, Fixing::Resting)] {
            let eye = DVec3::new(x, -2.0, 2.0);
            let direction = (DVec3::new(x, 0.0, 0.0) - eye).normalize();
            let mut pending = scene.prepare(&brush, eye, direction).unwrap().unwrap();
            pending.prefer(fixing);
            scene.confirm(pending).unwrap();
        }
        let eye = DVec3::new(2.0, -2.0, 2.0);
        let direction = (DVec3::new(2.0, 0.0, 0.2) - eye).normalize();
        assert!(scene.remove(eye, direction).unwrap());
        scene
            .throw_ball(DVec3::new(0.0, -3.0, 0.8), DVec3::Y)
            .unwrap();
        scene
    }

    #[test]
    fn a_saved_scenario_gives_the_same_simulation() {
        let folder = scratch("scenario");
        let mut original = built();
        let precision = Precision::default();
        let scenario = original.scenario(precision);
        assert_eq!(scenario.ops.len(), 4);
        let file = save_scenario(&folder, &scenario).unwrap();
        assert_eq!(file, "scenario-01.spg");
        // Une seconde sauvegarde n'écrase pas la première.
        assert_eq!(
            save_scenario(&folder, &scenario).unwrap(),
            "scenario-02.spg"
        );
        assert_eq!(list(&folder).len(), 2);

        let read = load_scenario(&folder, &file).unwrap();
        assert_eq!(read.text(), scenario.text());
        let mut copy = Scene::from_scenario(&read).unwrap();
        assert_eq!(bits(&copy), bits(&original));
        for _ in 0..120 {
            original.step().unwrap();
            copy.step().unwrap();
        }
        assert_eq!(bits(&copy), bits(&original));
        // Ce qui est fait après le premier pas n'entre pas dans le scénario.
        original
            .throw_ball(DVec3::new(0.0, -3.0, 0.8), DVec3::Y)
            .unwrap();
        assert_eq!(original.scenario(precision).text(), scenario.text());
        fs::remove_dir_all(folder).unwrap();
    }

    #[test]
    fn fixings_read_back_and_the_old_single_name_still_works() {
        let old = Fixings::parse("COLLE").unwrap();
        assert_eq!((old.common, old.others.len()), (Fixing::Glue, 0));
        assert_eq!(old.text(), "COLLE");
        let mixed = Fixings {
            common: Fixing::Cement,
            others: vec![(None, Fixing::Anchor), (Some(3), Fixing::Resting)],
        };
        assert_eq!(Fixings::parse(&mixed.text()), Some(mixed));
        for bad in ["", "COLLE;", "COLLE;3", "COLLE;x=COLLE", "COLLE;3=RIEN"] {
            assert!(Fixings::parse(bad).is_none(), "{bad}");
        }
    }

    #[test]
    fn a_drawn_shape_reads_back_and_needs_its_outline() {
        let brush = Brush {
            form: Form::Custom,
            outline: Outline::new(&[(0, 0), (9, 1), (3, 7)]).unwrap(),
            ..Brush::default()
        };
        let read = form_of(&form_text(&brush));
        assert_eq!(read, Some((Form::Custom, brush.outline)));
        assert_eq!(form_of("PAVE"), Some((Form::Block, Outline::default())));
        for bad in ["SUR MESURE", "SUR MESURE=0,0;1,1", "PAVE=0,0;9,1;3,7"] {
            assert!(form_of(bad).is_none(), "{bad}");
        }
    }

    #[test]
    fn unreadable_files_are_refused() {
        assert!(Scenario::parse("autre chose").is_err());
        for line in [
            "pose\tPAVE",
            "boule\t1\t2",
            "boule\t1\t2\t3\t4\t5\tNaN",
            "scene\tlune",
            "trou\tPAVE\t6\t0\t0\t0\t0\t0\t0\t0\t0\t1\t1\t1",
            "inconnu",
        ] {
            let text = format!("{SCENARIO}\n{line}\n");
            assert!(Scenario::parse(&text).is_err(), "{line}");
        }
        assert!(Recording::read(&mut &b"rien"[..]).is_err());
    }

    #[test]
    fn a_saved_replay_reads_back_identical() {
        let folder = scratch("replay");
        let mut scene = built();
        scene.record();
        for _ in 0..240 {
            scene.step().unwrap();
        }
        let mut recording = Recording::default();
        recording.append(scene.take_chunk());
        let file = save_replay(&folder, &recording).unwrap();
        let read = load_replay(&folder, &file).unwrap();
        assert_eq!(read.seconds(), recording.seconds());
        let (mut a, mut b) = (Vec::new(), Vec::new());
        recording.write(&mut a).unwrap();
        read.write(&mut b).unwrap();
        assert_eq!(a, b);
        // Un fichier coupé est refusé, pas lu à moitié.
        assert!(Recording::read(&mut &a[..a.len() - 3]).is_err());
        fs::remove_dir_all(folder).unwrap();
    }
}
