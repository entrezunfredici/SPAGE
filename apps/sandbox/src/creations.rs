//! Les matières créées dans la scène `molecule` : inscrites au catalogue, gardées dans le
//! dossier `materiaux/`. Un fichier ne retient que la molécule (atomes et liaisons) ; les
//! propriétés sont recalculées à la lecture par `physics-molecular`.

use std::collections::HashMap;
use std::fmt::Write as _;
use std::fs;
use std::path::Path;
use std::sync::{LazyLock, Mutex, MutexGuard};

use engine_core::DVec3;
use physics_molecular::{
    ANGSTROM, Class, Element, Matter, Molecule, State, Verdict, matter, relax,
};
use physics_structures::{Family, Material, Strength};

pub const FOLDER: &str = "materiaux";

/// Température la plus haute d'allumage d'une matière créée, K.
const HOTTEST_START: f64 = 700.0;
/// Chaleur que coûte la décomposition avant la flamme, J/kg : celle du bois.
const DECOMPOSING: f64 = 1.8e6;

/// Texte de chaque molécule inscrite et ce que la chaleur fait à sa matière.
struct Entry {
    text: String,
    fate: Fate,
}

/// Ce que la chaleur fait à une matière créée.
#[derive(Debug, Clone, Copy, Default)]
pub struct Fate {
    /// Si elle brûle : température d'allumage (K), chaleur de décomposition et chaleur
    /// rendue par ses gaz (J/kg).
    pub burns: Option<[f64; 3]>,
    /// Fusion (K) et chaleur latente (J/kg).
    pub melts: Option<[f64; 2]>,
    /// Si elle est explosive : température de détonation (K) et énergie (J/kg).
    pub blast: Option<[f64; 2]>,
}

/// Un liquide créé, que la lance peut verser.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Poured {
    /// En kg/m³.
    pub density: f64,
    /// C'est de l'eau : elle mouille, éteint et fait réagir comme celle de la lance.
    pub water: bool,
}

impl Poured {
    pub const WATER: Self = Self {
        density: 998.2,
        water: true,
    };
}

/// Ce que donne une molécule : une matière à poser ou un liquide à verser.
#[derive(Debug, Clone, Copy)]
pub enum Created {
    Solid(&'static Material),
    Liquid(Poured),
}

fn registry() -> MutexGuard<'static, HashMap<String, Entry>> {
    static MAP: LazyLock<Mutex<HashMap<String, Entry>>> = LazyLock::new(Mutex::default);
    MAP.lock().unwrap_or_else(|e| e.into_inner())
}

/// Ce que la chaleur fait à la matière de ce nom ; rien si elle n'a pas été créée.
pub fn fate(name: &str) -> Fate {
    registry()
        .get(name)
        .map_or_else(Fate::default, |entry| entry.fate)
}

/// Une ligne par atome puis par liaison : les liaisons et les charges, sans les positions.
fn shape(molecule: &Molecule) -> String {
    let mut text = String::new();
    for atom in molecule.atoms() {
        let _ = writeln!(text, "atom {} {}", atom.element.symbol, atom.charge);
    }
    for bond in molecule.bonds() {
        let _ = writeln!(text, "bond {} {} {}", bond.a, bond.b, bond.order);
    }
    text
}

fn write(molecule: &Molecule) -> String {
    let mut text = shape(molecule);
    for atom in molecule.atoms() {
        let at = atom.position / ANGSTROM;
        let _ = writeln!(text, "at {} {} {}", at.x, at.y, at.z);
    }
    text
}

fn read(text: &str) -> Option<Molecule> {
    let mut atoms = Vec::new();
    let mut bonds = Vec::new();
    let mut places = Vec::new();
    for line in text.lines() {
        let words: Vec<&str> = line.split_whitespace().collect();
        match words.as_slice() {
            ["atom", symbol, charge] => {
                atoms.push((Element::find(symbol)?, charge.parse().ok()?));
            }
            ["bond", a, b, order] => {
                bonds.push((a.parse().ok()?, b.parse().ok()?, order.parse().ok()?))
            }
            ["at", x, y, z] => places.push(DVec3::new(
                x.parse().ok()?,
                y.parse().ok()?,
                z.parse().ok()?,
            )),
            [] => {}
            _ => return None,
        }
    }
    let mut molecule = Molecule::new();
    for (i, &(element, charge)) in atoms.iter().enumerate() {
        let at = places.get(i).copied().unwrap_or(DVec3::X * i as f64);
        molecule.insert(element, charge, at * ANGSTROM).ok()?;
    }
    for (a, b, order) in bonds {
        molecule.bond(a, b, order).ok()?;
    }
    Some(molecule)
}

fn look(sheet: &Matter) -> (Family, [f32; 3]) {
    match sheet.class {
        Class::Metallic => (Family::Alloy, [0.68, 0.70, 0.74]),
        Class::Ionic => (Family::Mineral, [0.88, 0.90, 0.92]),
        Class::Molecular => (Family::Plastic, [0.80, 0.72, 0.55]),
    }
}

/// Le nom d'une molécule : `X-` et sa formule, numéroté si une autre le porte déjà.
fn name_of(molecule: &Molecule) -> String {
    let base = format!("X-{}", molecule.formula().to_uppercase());
    let text = shape(molecule);
    let registry = registry();
    (1..)
        .map(|n| match n {
            1 => base.clone(),
            n => format!("{base}-{n}"),
        })
        .find(|name| registry.get(name).is_none_or(|e| e.text == text))
        .expect("un nom libre")
}

/// Inscrit le corps fait de cette molécule. Le refus dit pourquoi.
fn admit(molecule: &Molecule) -> Result<Created, String> {
    let sheet = matter(molecule).ok_or("AUCUN ATOME")?;
    let refusal = match (sheet.stability.verdict, sheet.state) {
        (Verdict::Radical, _) => Some("MOLECULE RADICALE: ELLE REAGIT AUSSITOT"),
        (Verdict::Unstable, _) => Some("MOLECULE INSTABLE: AUCUN CORPS"),
        (_, State::Gas) => Some("GAZ A 20 C: PAS DE PIECE SOLIDE"),
        _ => None,
    };
    if let Some(refusal) = refusal {
        return Err(refusal.into());
    }
    if sheet.state == State::Liquid {
        let water = molecule.formula() == "H2O";
        return Ok(Created::Liquid(if water {
            Poured::WATER
        } else {
            Poured {
                density: sheet.density,
                water,
            }
        }));
    }
    let [tension, compression, shear] = sheet.strength.ok_or("PAS DE RESISTANCE ESTIMEE")?;
    let name = name_of(molecule);
    let (family, color) = look(&sheet);
    let strength = Strength {
        tension,
        compression,
        shear,
    };
    let material = Material::register(&name, family, sheet.density, strength, color);
    let burns = sheet.combustion.map(|heat| {
        let start = sheet.stability.holds_until.unwrap_or(HOTTEST_START);
        [start.min(HOTTEST_START), DECOMPOSING, heat]
    });
    let blast = (sheet.stability.verdict == Verdict::Explosive)
        .then_some(sheet.stability.holds_until)
        .flatten()
        .map(|at| [at.min(HOTTEST_START), sheet.stability.release]);
    let fate = Fate {
        // Un explosif détone au lieu de brûler.
        burns: burns.filter(|_| blast.is_none()),
        // Un explosif détone avant qu'on le voie fondre.
        melts: (blast.is_none() && sheet.latent > 0.0).then_some([sheet.melting, sheet.latent]),
        blast,
    };
    let text = shape(molecule);
    registry().insert(name, Entry { text, fate });
    Ok(Created::Solid(material))
}

/// Inscrit la matière et l'écrit dans `folder`. Un liquide n'est pas gardé : il reste dans
/// la lance jusqu'à la fin du programme.
pub fn create(folder: &Path, molecule: &Molecule) -> Result<Created, String> {
    let created = admit(molecule)?;
    if let Created::Solid(material) = created {
        let file = folder.join(format!("{}.mol", material.name));
        fs::create_dir_all(folder)
            .and_then(|()| fs::write(file, write(molecule)))
            .map_err(|error| format!("ENREGISTREMENT IMPOSSIBLE: {error}"))?;
    }
    Ok(created)
}

/// Inscrit les matières gardées dans `folder`. Un fichier illisible est signalé et passé.
pub fn load(folder: &Path) {
    let Ok(entries) = fs::read_dir(folder) else {
        return;
    };
    let mut files: Vec<_> = entries
        .flatten()
        .map(|e| e.path())
        .filter(|p| p.extension().is_some_and(|e| e == "mol"))
        .collect();
    files.sort();
    for file in files {
        let admitted = fs::read_to_string(&file)
            .ok()
            .and_then(|text| read(&text))
            .is_some_and(|mut molecule| {
                relax(&mut molecule);
                admit(&molecule).is_ok()
            });
        if !admitted {
            eprintln!("matière ignorée : {}", file.display());
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn solid(folder: &Path, molecule: &Molecule) -> &'static Material {
        match create(folder, molecule) {
            Ok(Created::Solid(material)) => material,
            other => panic!("un solide était attendu : {other:?}"),
        }
    }

    fn salt() -> Molecule {
        let mut salt = Molecule::new();
        for (symbol, charge) in [("K", 1), ("I", -1)] {
            let element = Element::find(symbol).expect("élément");
            let i = salt.add(element).expect("place libre");
            salt.set_charge(i, charge).expect("ion");
        }
        relax(&mut salt);
        salt
    }

    #[test]
    fn a_created_body_is_named_kept_and_read_back() {
        let folder = std::env::temp_dir().join(format!("spage-mat-{}", std::process::id()));
        let material = solid(&folder, &salt());
        assert_eq!(material.name, "X-IK");
        assert_eq!(material.family, Family::Mineral);
        assert_eq!(Material::named("X-IK"), Some(material));
        // Relu, il garde son nom au lieu d'en prendre un second.
        load(&folder);
        let same = solid(&folder, &salt());
        assert!(std::ptr::eq(same, material));
        assert!(fate("X-IK").burns.is_none());
        assert!(
            fate("X-IK")
                .melts
                .is_some_and(|[t, latent]| t > 500.0 && latent > 0.0)
        );
        let text = fs::read_to_string(folder.join("X-IK.mol")).expect("fichier écrit");
        assert_eq!(shape(&read(&text).expect("relisible")), shape(&salt()));
        let _ = fs::remove_dir_all(folder);
    }
}
