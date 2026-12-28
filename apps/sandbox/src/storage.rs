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
use crate::objects::Gadget;
use crate::outline::Outline;
use crate::replay::Recording;
use crate::scene::Kind;
use crate::screenshot;
use crate::settings::Precision;

/// Dossier des sauvegardes, relatif au dossier de lancement.
pub const FOLDER: &str = "sauvegardes";

/// Dossier des objets du joueur, relatif au dossier de lancement.
pub const OBJECTS: &str = "objets";
/// Extension de leurs fichiers.
const OBJECT: &str = "spo";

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
    /// Pièce chauffée au chalumeau, par son rang, et l'endroit visé : point et normale.
    Torch(usize, Option<(DVec3, DVec3)>),
    /// Nuage qui explose.
    Burst(DVec3),
    /// Moteur posé, inversé ou retiré sur la pièce de ce rang.
    Motor(usize),
    /// Contenu du volume fermé autour de ce point : eau (m³), surpression (Pa) et
    /// température (K).
    Fill(DVec3, [f64; 3]),
    /// Brûleur sous la première pièce, et démarreur sur la seconde.
    Engine(usize, usize),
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

fn unreadable(line: &str) -> String {
    format!("ligne illisible : {line}")
}

impl Op {
    /// Une ligne, fin comprise.
    pub fn line(&self) -> String {
        match self {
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
            Op::Torch(rank, None) => format!("chalumeau\t{rank}\n"),
            Op::Torch(rank, Some((x, n))) => format!(
                "chalumeau\t{rank}\t{}\n",
                numbers(&[x.x, x.y, x.z, n.x, n.y, n.z])
            ),
            Op::Motor(rank) => format!("moteur\t{rank}\n"),
            Op::Burst(center) => {
                format!("explosion\t{}\n", numbers(&[center.x, center.y, center.z]))
            }
            Op::Ball { position, velocity } => format!(
                "boule\t{}\n",
                numbers(&[
                    position.x, position.y, position.z, velocity.x, velocity.y, velocity.z
                ])
            ),
            Op::Fill(at, [water, over, warm]) => format!(
                "contenu\t{}\n",
                numbers(&[at.x, at.y, at.z, *water, *over, *warm])
            ),
            Op::Engine(floor, shaft) => format!("machine\t{floor}\t{shaft}\n"),
        }
    }

    pub fn parse(line: &str) -> Result<Self, String> {
        let fields: Vec<&str> = line.split('\t').collect();
        let bad = || unreadable(line);
        let values = |from: usize, count: usize| -> Result<Vec<f64>, String> {
            let part = fields.get(from..).filter(|part| part.len() == count);
            part.ok_or_else(bad)?
                .iter()
                .map(|f| f.parse::<f64>().ok().filter(|v| v.is_finite()))
                .collect::<Option<_>>()
                .ok_or_else(bad)
        };
        let word = |index: usize| fields.get(index).copied().ok_or_else(bad);
        Ok(match fields[0] {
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
                Op::Place {
                    brush,
                    position: DVec3::new(v[0], v[1], v[2]),
                    fixings: Fixings::parse(word(3)?).ok_or_else(bad)?,
                }
            }
            "trou" => {
                let v = values(4, 10)?;
                let (form, outline) = form_of(word(1)?).ok_or_else(bad)?;
                let turn = DQuat::from_xyzw(v[3], v[4], v[5], v[6]);
                if !turn.is_normalized() {
                    return Err(bad());
                }
                Op::Drill {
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
                }
            }
            "retrait" => {
                let rank = word(1)?.parse().map_err(|_| bad())?;
                Op::Remove(rank)
            }
            "chalumeau" => {
                let rank = word(1)?.parse().map_err(|_| bad())?;
                // Les anciens fichiers ne disent pas où.
                let spot = if word(2).is_ok() {
                    let v = values(2, 6)?;
                    Some((DVec3::new(v[0], v[1], v[2]), DVec3::new(v[3], v[4], v[5])))
                } else {
                    None
                };
                Op::Torch(rank, spot)
            }
            "moteur" => {
                let rank = word(1)?.parse().map_err(|_| bad())?;
                Op::Motor(rank)
            }
            "explosion" => {
                let v = values(1, 3)?;
                Op::Burst(DVec3::new(v[0], v[1], v[2]))
            }
            "boule" => {
                let v = values(1, 6)?;
                Op::Ball {
                    position: DVec3::new(v[0], v[1], v[2]),
                    velocity: DVec3::new(v[3], v[4], v[5]),
                }
            }
            "contenu" => {
                let v = values(1, 6)?;
                let positive = v[3] >= 0.0 && v[5] >= 0.0;
                if !positive {
                    return Err(bad());
                }
                Op::Fill(DVec3::new(v[0], v[1], v[2]), [v[3], v[4], v[5]])
            }
            "machine" => {
                let rank = |index| word(index)?.parse().map_err(|_| bad());
                Op::Engine(rank(1)?, rank(2)?)
            }
            _ => return Err(bad()),
        })
    }
}

impl Scenario {
    pub fn text(&self) -> String {
        let mut text = format!(
            "{SCENARIO}\nscene\t{}\nprecision\t{}\n",
            self.kind.name(),
            self.precision.level()
        );
        for op in &self.ops {
            text += &op.line();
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
            let (field, value) = line.split_once('\t').unwrap_or((line, ""));
            let bad = || unreadable(line);
            match field {
                "scene" => {
                    found.kind = Kind::ALL
                        .into_iter()
                        .find(|k| k.name() == value)
                        .ok_or_else(bad)?;
                }
                "precision" => {
                    found.precision = Precision::new(value.parse().map_err(|_| bad())?);
                }
                _ => found.ops.push(Op::parse(line)?),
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

/// Écrit un objet du joueur ; retourne le nom du fichier.
pub fn save_object(folder: &Path, gadget: &Gadget) -> io::Result<String> {
    let stem = gadget.name.trim().to_lowercase().replace(' ', "-");
    let (mut file, path) = create(folder, (&stem, OBJECT))?;
    file.write_all(gadget.text().as_bytes())?;
    Ok(file_name(&path))
}

/// Les objets du joueur et leurs fichiers, par nom. Un fichier illisible est sauté.
pub fn objects(folder: &Path) -> Vec<(String, Gadget)> {
    let mut found: Vec<(String, Gadget)> = fs::read_dir(folder)
        .into_iter()
        .flatten()
        .filter_map(|entry| {
            let file = entry.ok()?.file_name().into_string().ok()?;
            let path = folder.join(&file);
            if path.extension()? != OBJECT {
                return None;
            }
            match Gadget::parse(&fs::read_to_string(path).ok()?) {
                Ok(gadget) => Some((file, gadget)),
                Err(error) => {
                    eprintln!("{file} : {error}");
                    None
                }
            }
        })
        .collect();
    found.sort_by(|a, b| (&a.1.name, &a.0).cmp(&(&b.1.name, &b.0)));
    found
}

/// Efface le fichier d'un objet du joueur.
pub fn remove_object(folder: &Path, file: &str) -> io::Result<()> {
    fs::remove_file(folder.join(file))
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

    #[test]
    fn the_objects_of_the_player_are_kept_in_files() {
        let folder = scratch("objets");
        assert!(objects(&folder).is_empty());
        let mut gadget = crate::objects::boiler().0;
        gadget.name = crate::objects::clean("Ma chaudière n°1/../x");
        assert_eq!(gadget.name, "MA CHAUDIERE N1X");
        let first = save_object(&folder, &gadget).unwrap();
        // Le même nom ne remplace rien.
        let second = save_object(&folder, &gadget).unwrap();
        assert_ne!(first, second);
        fs::write(folder.join("abime.spo"), "nom\tX\nposer").unwrap();
        let found = objects(&folder);
        assert_eq!(found.len(), 2);
        assert!(found.iter().all(|(_, read)| read.text() == gadget.text()));
        remove_object(&folder, &first).unwrap();
        assert_eq!(objects(&folder)[0].0, second);
        fs::remove_dir_all(&folder).unwrap();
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
