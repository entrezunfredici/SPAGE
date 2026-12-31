//! La scène `molecule` : construire une molécule atome par atome et la voir vibrer.
//! Le calcul est dans `physics-molecular`, dans le référentiel de la molécule ; rien ici
//! n'agit sur les pièces du monde. Les longueurs sont agrandies et le temps très ralenti.

use std::path::Path;

use engine_core::{DMat3, DQuat, DVec3};
use physics_molecular::{
    ANGSTROM, Class, DALTON, Dynamics, ELEMENTS, Element, Error, FEMTOSECOND, Matter, Method,
    Molecule, State, Verdict, charges, frequencies, matter, relax,
};

use super::{Drawn, Mesh, Visual};
use crate::creations::{self, Created};

const CENTER: DVec3 = DVec3::new(0.0, 0.0, 1.3);
/// Femtosecondes de la molécule par seconde de jeu : au ralenti pour voir vibrer, plus
/// vite pour que des réactions aient le temps d'arriver.
const PACE: f64 = 20.0;
const REACTING_PACE: f64 = 500.0;
/// Pas de calcul le plus long, s.
const LONGEST: f64 = 0.26e-15;
/// Mètres à l'écran par ångström, au plus, et plus grande demi-largeur dessinée (m).
const SCALE: f64 = 0.55;
const ROOM: f64 = 0.95;
const TEMPERATURES: [f64; 6] = [0.0, 100.0, 300.0, 1000.0, 3000.0, 5000.0];
const HYDROGEN: u32 = 1;

/// Ce que les touches de la scène demandent ; les flèches passent par `adjust`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MoleculeEdit {
    Next,
    Clear,
    Add,
    AddFree,
    Remove,
    Mark,
    Link,
    Order,
    Heat,
    /// Charge de l'atome choisi : 0, +1, −1, +2, −2.
    Charge,
    /// Hydrogènes ajoutés d'office ou non (sans eux : des radicaux).
    Hydrogens,
    /// Liaisons qui cassent et se forment.
    React,
    /// Fait une matière de la molécule.
    Create,
}

/// Une molécule toute faite : un premier atome, puis des atomes accrochés
/// (élément, numéro du voisin, ordre) et des liaisons qui ferment un cycle.
struct Model {
    first: &'static str,
    chain: &'static [(&'static str, usize, u32)],
    ring: &'static [(usize, usize, u32)],
}

const fn model(first: &'static str, chain: &'static [(&'static str, usize, u32)]) -> Model {
    Model {
        first,
        chain,
        ring: &[],
    }
}

const MODELS: [(&str, Model); 8] = [
    ("EAU", model("O", &[])),
    ("METHANE", model("C", &[])),
    ("AMMONIAC", model("N", &[])),
    (
        "DIOXYDE DE CARBONE",
        model("C", &[("O", 0, 2), ("O", 0, 2)]),
    ),
    ("ETHANOL", model("C", &[("C", 0, 1), ("O", 1, 1)])),
    (
        "ACIDE ACETIQUE",
        model("C", &[("C", 0, 1), ("O", 1, 2), ("O", 1, 1)]),
    ),
    (
        "BENZENE",
        Model {
            first: "C",
            chain: &[
                ("C", 0, 2),
                ("C", 1, 1),
                ("C", 2, 2),
                ("C", 3, 1),
                ("C", 4, 2),
            ],
            ring: &[(5, 0, 1)],
        },
    ),
    (
        "GLYCINE (ACIDE AMINE)",
        model("N", &[("C", 0, 1), ("C", 1, 1), ("O", 2, 2), ("O", 2, 1)]),
    ),
];

fn build(model: &Model) -> Result<Molecule, Error> {
    let element = |symbol| Element::find(symbol).expect("élément proposé");
    let mut molecule = Molecule::new();
    molecule.add(element(model.first))?;
    for &(symbol, at, order) in model.chain {
        molecule.attach(at, element(symbol), order)?;
    }
    for &(a, b, order) in model.ring {
        molecule.bond(a, b, order)?;
    }
    molecule.fill_hydrogens()?;
    Ok(molecule)
}

/// Rotation qui couche la plus grande longueur de gauche à droite et la suivante de
/// haut en bas, la caméra regardant selon `y`.
fn face(molecule: &Molecule) -> DQuat {
    let at: Vec<DVec3> = molecule.atoms().iter().map(|a| a.position).collect();
    let longest = |vectors: &mut dyn Iterator<Item = DVec3>| {
        vectors
            .max_by(|a, b| a.length_squared().total_cmp(&b.length_squared()))
            .and_then(DVec3::try_normalize)
    };
    let mut pairs = at.iter().flat_map(|&a| at.iter().map(move |&b| b - a));
    let Some(across) = longest(&mut pairs) else {
        return DQuat::IDENTITY;
    };
    let mut aside = at.iter().map(|&p| p - across * p.dot(across));
    let up = longest(&mut aside).unwrap_or_else(|| across.any_orthonormal_vector());
    let up = (up - across * up.dot(across)).normalize();
    let shown = DMat3::from_cols(DVec3::X, DVec3::Y, DVec3::Z);
    let own = DMat3::from_cols(across, up.cross(across), up);
    DQuat::from_mat3(&(shown * own.transpose()))
}

/// Formule d'un morceau.
fn part(molecule: &Molecule, atoms: &[usize]) -> String {
    let mut piece = Molecule::new();
    for &i in atoms {
        if piece.add(molecule.atoms()[i].element).is_err() {
            break;
        }
    }
    piece.formula().to_uppercase()
}

/// La fiche du corps, en lignes à montrer.
fn report(sheet: &Matter) -> Vec<String> {
    let celsius = |k: f64| k - 273.15;
    let stability = &sheet.stability;
    let mut first = format!(
        "STABILITE: {}",
        match stability.verdict {
            Verdict::Stable => "STABLE",
            Verdict::Fragile => "FRAGILE A CHAUD",
            Verdict::Explosive => "EXPLOSIVE",
            Verdict::Radical => "RADICAL, REAGIT AUSSITOT",
            Verdict::Unstable => "INSTABLE",
        }
    );
    if sheet.class == Class::Molecular {
        if let Some(formation) = stability.formation {
            first += &format!("   FORMATION {:.0} KJ/MOL", formation / 1e3);
        }
        if stability.release > 1e6 {
            first += &format!("   LIBERE {:.1} MJ/KG", stability.release / 1e6);
        }
        if let Some(limit) = stability.holds_until {
            first += &format!("   LIAISONS JUSQU A {:.0} C", celsius(limit));
        }
    }
    let class = match sheet.class {
        Class::Molecular => "MOLECULAIRE",
        Class::Ionic => "SEL",
        Class::Metallic => "ALLIAGE",
    };
    let state = match sheet.state {
        State::Solid => "SOLIDE",
        State::Liquid => "LIQUIDE",
        State::Gas => "GAZ",
    };
    let method = match sheet.method {
        Method::Measured => "MESURE",
        Method::Joback => "JOBACK",
        Method::Rough => "ORDRE DE GRANDEUR",
    };
    let mut second = format!(
        "CORPS: {class}, {state} A 20 C   FUSION {:.0} C",
        celsius(sheet.melting)
    );
    if let Some(boiling) = sheet.boiling {
        second += &format!("   EBULLITION {:.0} C", celsius(boiling));
    }
    second += &format!("   ({method})");
    let mut third = format!("DENSITE {:.0} KG/M3", sheet.density);
    if let Some([tension, compression, _]) = sheet.strength {
        third += &format!(
            "   TRACTION {:.1} MPA   COMPRESSION {:.0} MPA",
            tension / 1e6,
            compression / 1e6
        );
    }
    if sheet.soluble {
        third += "   SOLUBLE";
    }
    if let Some(heat) = sheet.combustion {
        third += &format!("   BRULE {:.0} MJ/KG", heat / 1e6);
    }
    vec![first, second, third]
}

/// Retire des hydrogènes de `index` tant qu'il lui manque de la valence pour `need`
/// liaisons de plus. Les numéros des atomes suivis sont tenus à jour.
fn make_room(molecule: &mut Molecule, need: u32, tracked: &mut [usize]) {
    let index = tracked[0];
    let most = |m: &Molecule, i: usize| m.atoms()[i].element.valences.last().copied();
    let mut index = index;
    while most(molecule, index).is_some_and(|most| molecule.used_valence(index) + need > most) {
        let hydrogen = (molecule.neighbours(index))
            .map(|n| n.0)
            .find(|&n| molecule.atoms()[n].element.number == HYDROGEN && !tracked.contains(&n));
        let Some(hydrogen) = hydrogen else { break };
        molecule.remove(hydrogen).expect("atome présent");
        for atom in tracked.iter_mut() {
            *atom -= usize::from(*atom > hydrogen);
        }
        index = tracked[0];
    }
}

pub struct Molecules {
    molecule: Molecule,
    /// Numéro du modèle chargé ; aucun après une construction.
    model: Option<usize>,
    selected: usize,
    marked: Option<usize>,
    element: usize,
    order: u32,
    heat: usize,
    dynamics: Option<Dynamics>,
    waves: Vec<f64>,
    /// Charges partielles et fiche du corps, au repos.
    partial: Vec<f64>,
    sheet: Option<Matter>,
    hydrogens: bool,
    reacting: bool,
    scale: f64,
    /// Tourne le dessin pour montrer la molécule de face.
    facing: DQuat,
    settled: bool,
}

impl Molecules {
    pub fn new() -> Self {
        let mut scene = Self {
            molecule: Molecule::new(),
            model: None,
            selected: 0,
            marked: None,
            element: ELEMENTS.iter().position(|e| e.symbol == "C").unwrap_or(0),
            order: 1,
            heat: 2,
            dynamics: None,
            waves: Vec::new(),
            partial: Vec::new(),
            sheet: None,
            hydrogens: true,
            reacting: false,
            scale: SCALE,
            facing: DQuat::IDENTITY,
            settled: true,
        };
        scene.load(0);
        scene
    }

    fn load(&mut self, rank: usize) {
        self.molecule = build(&MODELS[rank].1).expect("modèle valide");
        self.model = Some(rank);
        (self.selected, self.marked) = (0, None);
        self.rest();
    }

    /// Nouvelle forme au repos, vibrations et mouvement.
    fn rest(&mut self) {
        self.settled = relax(&mut self.molecule);
        self.waves = frequencies(&self.molecule);
        self.partial = charges(&self.molecule);
        self.sheet = matter(&self.molecule);
        let extent = (self.molecule.atoms().iter())
            .map(|a| a.position.length() / ANGSTROM + 0.6)
            .fold(1.0, f64::max);
        self.scale = (ROOM / extent).min(SCALE);
        self.facing = face(&self.molecule);
        self.selected = self
            .selected
            .min(self.molecule.atoms().len().saturating_sub(1));
        self.warm();
    }

    fn warm(&mut self) {
        let temperature = TEMPERATURES[self.heat];
        self.dynamics = (temperature > 0.0 && self.molecule.atoms().len() > 1).then(|| {
            if self.reacting {
                Dynamics::reactive(&self.molecule, temperature)
            } else {
                Dynamics::new(&self.molecule, temperature)
            }
        });
    }

    /// Flèches : atome choisi (gauche, droite) et élément à ajouter (haut, bas).
    pub fn adjust(&mut self, next: i32, element: i32) {
        let turn = |at: usize, by: i32, count: usize| {
            (at as i32 + by).rem_euclid(count.max(1) as i32) as usize
        };
        self.selected = turn(self.selected, next, self.molecule.atoms().len());
        self.element = turn(self.element, element, ELEMENTS.len());
    }

    /// Fait ce que la touche demande ; rend le message à montrer.
    pub fn edit(&mut self, edit: MoleculeEdit) -> String {
        match edit {
            MoleculeEdit::Next => {
                let rank = self.model.map_or(0, |r| (r + 1) % MODELS.len());
                self.load(rank);
                return MODELS[rank].0.into();
            }
            MoleculeEdit::Clear => {
                (self.molecule, self.model) = (Molecule::new(), None);
                (self.selected, self.marked) = (0, None);
                self.rest();
                return "VIDE: N POSE LE PREMIER ATOME".into();
            }
            MoleculeEdit::Order => {
                self.order = self.order % 3 + 1;
                return String::new();
            }
            MoleculeEdit::Heat => {
                self.heat = (self.heat + 1) % TEMPERATURES.len();
                self.warm();
                return String::new();
            }
            MoleculeEdit::React => {
                self.reacting = !self.reacting;
                self.warm();
                return if self.reacting {
                    "REACTIONS: OUI (T: CHAUFFER)".into()
                } else {
                    "REACTIONS: NON".into()
                };
            }
            MoleculeEdit::Hydrogens => {
                self.hydrogens = !self.hydrogens;
                let state = if self.hydrogens { "OUI" } else { "NON" };
                return format!("HYDROGENES D OFFICE: {state}");
            }
            MoleculeEdit::Create => return self.create(Path::new(creations::FOLDER)).0,
            MoleculeEdit::Mark => {
                self.marked = (!self.molecule.atoms().is_empty()).then_some(self.selected);
                return "ATOME MARQUE: CHOISIR L AUTRE PUIS L POUR LES LIER".into();
            }
            _ => {}
        }
        let mut molecule = self.molecule.clone();
        let done = match edit {
            MoleculeEdit::Add | MoleculeEdit::AddFree => {
                self.add(&mut molecule, edit == MoleculeEdit::AddFree)
            }
            MoleculeEdit::Link => self.link(&mut molecule),
            MoleculeEdit::Charge => self.ionise(&mut molecule),
            _ => self.remove(&mut molecule),
        };
        let fill = self.hydrogens;
        match done.and_then(|selected| {
            if fill {
                molecule.fill_hydrogens()?;
            }
            Ok(selected)
        }) {
            Ok(selected) => {
                (self.molecule, self.model) = (molecule, None);
                (self.selected, self.marked) = (selected, None);
                self.rest();
                String::new()
            }
            Err(error) => error.to_string().to_uppercase(),
        }
    }

    /// Fait une matière de la molécule ; rend le message et, si elle est solide, la
    /// matière, pour la poser.
    pub fn create(&self, folder: &Path) -> (String, Option<Created>) {
        match creations::create(folder, &self.molecule) {
            Ok(created @ Created::Solid(material)) => (
                format!("{} CREE: CLIC DROIT POUR LE POSER", material.name),
                Some(created),
            ),
            Ok(created @ Created::Liquid(liquid)) => (
                if liquid.water {
                    "LA LANCE (J) VERSE DE L'EAU".to_string()
                } else {
                    format!(
                        "LA LANCE (J) VERSE {}",
                        self.molecule.formula().to_uppercase()
                    )
                },
                Some(created),
            ),
            Err(refusal) => (refusal, None),
        }
    }

    /// Passe à la charge suivante que les liaisons permettent.
    fn ionise(&self, molecule: &mut Molecule) -> Result<usize, Error> {
        let mut at = self.selected;
        let atom = *molecule.atoms().get(at).ok_or(Error::NoAtom)?;
        // Ses hydrogènes repartent : leur nombre dépend de la charge.
        if self.hydrogens && atom.element.number != HYDROGEN {
            let mut tracked = [at];
            make_room(molecule, 8, &mut tracked);
            at = tracked[0];
        }
        const CYCLE: [i32; 5] = [0, 1, -1, 2, -2];
        let rank = CYCLE.iter().position(|&q| q == atom.charge).unwrap_or(0);
        for step in 1..=CYCLE.len() {
            if molecule
                .set_charge(at, CYCLE[(rank + step) % CYCLE.len()])
                .is_ok()
            {
                break;
            }
        }
        Ok(at)
    }

    fn add(&self, molecule: &mut Molecule, free: bool) -> Result<usize, Error> {
        let element = &ELEMENTS[self.element];
        if free || molecule.atoms().is_empty() {
            return molecule.add(element);
        }
        let mut at = self.selected;
        // Sur un hydrogène lié, le nouvel atome prend sa place.
        let is_hydrogen = |m: &Molecule, i: usize| m.atoms()[i].element.number == HYDROGEN;
        let bonded = molecule.neighbours(at).next().map(|n| n.0);
        if is_hydrogen(molecule, at)
            && let Some(other) = bonded
            && !is_hydrogen(molecule, other)
        {
            molecule.remove(at)?;
            at = other - usize::from(other > at);
        }
        let mut tracked = [at];
        make_room(molecule, self.order, &mut tracked);
        molecule.attach(tracked[0], element, self.order)
    }

    fn link(&self, molecule: &mut Molecule) -> Result<usize, Error> {
        let marked = self.marked.ok_or(Error::NoAtom)?;
        if marked == self.selected {
            return Err(Error::NoAtom);
        }
        let old = (molecule.neighbours(marked))
            .find(|n| n.0 == self.selected)
            .map_or(0, |n| n.1);
        let need = self.order.saturating_sub(old);
        let mut tracked = [marked, self.selected];
        make_room(molecule, need, &mut tracked);
        tracked.reverse();
        make_room(molecule, need, &mut tracked);
        molecule.bond(tracked[0], tracked[1], self.order)?;
        Ok(tracked[0])
    }

    fn remove(&self, molecule: &mut Molecule) -> Result<usize, Error> {
        let at = self.selected;
        let atom = molecule.atoms().get(at).ok_or(Error::NoAtom)?;
        if self.hydrogens
            && atom.element.number == HYDROGEN
            && (molecule.neighbours(at))
                .any(|(n, _)| molecule.atoms()[n].element.number != HYDROGEN)
        {
            // Il reviendrait aussitôt : il se remplace avec N.
            return Err(Error::Valence);
        }
        // Ses hydrogènes partent avec lui.
        let mut hydrogens: Vec<usize> = (molecule.neighbours(at))
            .map(|n| n.0)
            .filter(|&n| self.hydrogens && molecule.atoms()[n].element.number == HYDROGEN)
            .chain([at])
            .collect();
        hydrogens.sort_unstable_by(|a, b| b.cmp(a));
        for index in hydrogens {
            molecule.remove(index)?;
        }
        Ok(0)
    }

    pub fn step(&mut self, time: f64) {
        if let Some(dynamics) = &mut self.dynamics {
            let pace = if self.reacting { REACTING_PACE } else { PACE };
            let span = time * pace * FEMTOSECOND;
            let parts = (span / LONGEST).ceil().max(1.0);
            (0..parts as u32).for_each(|_| dynamics.step(span / parts));
        }
    }

    pub fn lines(&self) -> Vec<String> {
        let atoms = self.molecule.atoms();
        let name = self.model.map_or("A VOUS", |r| MODELS[r].0);
        let mut lines = vec![format!(
            "MOLECULE: {name}   {}   MASSE {:.2} U",
            self.molecule.formula().to_uppercase(),
            self.molecule.mass() / DALTON
        )];
        if let Some(atom) = atoms.get(self.selected) {
            let element = atom.element;
            let shells: Vec<String> = (element.configuration().iter())
                .map(|(shell, letter, count)| format!("{shell}{letter}{count}"))
                .collect();
            lines.push(format!(
                "ATOME {}/{}: {} (Z={})   ELECTRONS {}",
                self.selected + 1,
                atoms.len(),
                element.name,
                element.number,
                shells.join(" ")
            ));
            lines.push(format!(
                "LIAISONS {}   DOUBLETS {}   CHARGE {:+}   PARTIELLE {:+.2}",
                self.molecule.used_valence(self.selected),
                self.molecule.lone_pairs(self.selected),
                atom.charge,
                self.partial.get(self.selected).copied().unwrap_or(0.0)
            ));
        }
        let element = &ELEMENTS[self.element];
        let bond = ["SIMPLE", "DOUBLE", "TRIPLE"][self.order as usize - 1];
        lines.push(format!("A AJOUTER: {}, LIAISON {bond}", element.name));
        lines.push(match &self.dynamics {
            Some(run) => format!(
                "TEMPERATURE: {:.0} K, A CET INSTANT {:.0} K   (1 S = {:.0} FS)",
                TEMPERATURES[self.heat],
                run.temperature(),
                if self.reacting { REACTING_PACE } else { PACE }
            ),
            None => "AU REPOS (T: CHAUFFER)".into(),
        });
        if let Some(now) = self.dynamics.as_ref().and_then(Dynamics::molecule) {
            let (broken, formed) = self.dynamics.as_ref().map_or((0, 0), Dynamics::reactions);
            let pieces: Vec<String> = (now.fragments().iter())
                .take(8)
                .map(|f| part(now, f))
                .collect();
            lines.push(format!(
                "REACTIONS: {broken} LIAISONS CASSEES, {formed} FORMEES: {}",
                pieces.join(" + ")
            ));
        }
        if let Some(sheet) = &self.sheet {
            lines.extend(report(sheet));
        }
        if !self.waves.is_empty() {
            // Les plus hautes : celles des liaisons.
            let shown: Vec<String> = (self.waves.iter().rev().take(6))
                .map(|w| format!("{w:.0}"))
                .collect();
            lines.push(format!("VIBRATIONS (CM-1): {}", shown.join(" ")));
        }
        if !self.settled {
            lines.push("FORME AU REPOS NON ATTEINTE".into());
        }
        lines.push("GAUCHE DROITE: ATOME   HAUT BAS: ELEMENT   B: LIAISON   U: CHARGE".into());
        lines.push("N: ACCROCHER   F: LIBRE   X: RETIRER   V PUIS L: LIER   E: H D OFFICE".into());
        lines.push("T: TEMPERATURE   R: REACTIONS   G: MODELE   C: VIDER   ENTREE: CREER".into());
        lines
    }

    pub fn drawn(&self) -> Vec<Drawn> {
        let atoms = self.molecule.atoms();
        let place = |i: usize| {
            let at = self
                .dynamics
                .as_ref()
                .map_or(atoms[i].position, |d| d.positions()[i]);
            let scale = if self.reacting && self.dynamics.is_some() {
                self.scale.min(ROOM / 6.0)
            } else {
                self.scale
            };
            CENTER + self.facing * at / ANGSTROM * scale
        };
        let shape = |position, orientation, mesh, scale, color, opacity| Drawn {
            position,
            orientation,
            visual: Visual {
                mesh,
                scale,
                color,
                opacity,
                material: None,
            },
        };
        let ball = |position, radius: f64, color, opacity| {
            let size = DVec3::splat(radius);
            shape(
                position,
                DQuat::IDENTITY,
                Mesh::Sphere,
                size,
                color,
                opacity,
            )
        };
        let radius = |e: &Element| match e.number {
            1 => 0.25,
            2..=10 => 0.4,
            _ => 0.52,
        } * self.scale;
        let mut drawn = Vec::new();
        for (i, atom) in atoms.iter().enumerate() {
            drawn.push(ball(
                place(i),
                radius(atom.element),
                color(atom.element),
                1.0,
            ));
        }
        let now = (self.dynamics.as_ref().and_then(Dynamics::molecule)).unwrap_or(&self.molecule);
        for bond in now.bonds() {
            let (a, b) = (place(bond.a), place(bond.b));
            let along = b - a;
            let length = along.length();
            if length < 1e-6 {
                continue;
            }
            let axis = along / length;
            let aside = axis.any_orthonormal_vector() * 0.17 * self.scale;
            let turn = DQuat::from_rotation_arc(DVec3::Z, axis);
            let thick = 0.07 * self.scale;
            for k in 0..bond.order {
                let offset = aside * (f64::from(k) - 0.5 * f64::from(bond.order - 1));
                drawn.push(shape(
                    0.5 * (a + b) + offset,
                    turn,
                    Mesh::Cylinder,
                    DVec3::new(thick, thick, 0.5 * length),
                    [0.75, 0.76, 0.78],
                    1.0,
                ));
            }
        }
        for (index, color) in [
            (Some(self.selected), [1.0, 1.0, 1.0]),
            (self.marked, [0.1, 0.9, 0.9]),
        ] {
            if let Some(i) = index.filter(|&i| i < atoms.len()) {
                drawn.push(ball(place(i), 1.45 * radius(atoms[i].element), color, 0.2));
            }
        }
        drawn
    }
}

/// Couleurs d'usage en chimie (CPK).
fn color(element: &Element) -> [f32; 3] {
    match element.symbol {
        "H" => [0.92, 0.92, 0.92],
        "C" => [0.2, 0.2, 0.22],
        "N" => [0.15, 0.25, 0.85],
        "O" => [0.85, 0.1, 0.08],
        "F" | "Cl" => [0.2, 0.75, 0.2],
        "Br" => [0.55, 0.15, 0.1],
        "I" => [0.45, 0.1, 0.6],
        "S" => [0.95, 0.8, 0.15],
        "P" => [0.95, 0.5, 0.1],
        "B" => [0.95, 0.65, 0.55],
        "Si" => [0.75, 0.6, 0.45],
        "He" | "Ne" | "Ar" | "Kr" | "Xe" => [0.45, 0.85, 0.9],
        "Li" | "Na" | "K" => [0.55, 0.3, 0.85],
        _ => [0.35, 0.6, 0.35],
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn formula(scene: &Molecules) -> String {
        scene.molecule.formula()
    }

    fn select(scene: &mut Molecules, symbol: &str) {
        let found = (scene.molecule.atoms().iter()).position(|a| a.element.symbol == symbol);
        scene.selected = found.expect("atome présent");
    }

    fn pick(scene: &mut Molecules, symbol: &str) {
        let found = ELEMENTS.iter().position(|e| e.symbol == symbol);
        scene.element = found.expect("élément proposé");
    }

    #[test]
    fn every_model_builds_settles_and_moves() {
        let mut scene = Molecules::new();
        let mut seen = Vec::new();
        for _ in MODELS {
            assert!(scene.settled, "{}", formula(&scene));
            assert!(scene.waves.iter().all(|&w| w > 0.0), "{:?}", scene.waves);
            seen.push(formula(&scene));
            (0..600).for_each(|_| scene.step(1.0 / 120.0));
            assert!(
                scene
                    .drawn()
                    .iter()
                    .all(|d| d.position.distance(CENTER) < 3.0)
            );
            assert!(scene.lines().len() >= 11);
            scene.edit(MoleculeEdit::Next);
        }
        assert_eq!(
            seen,
            [
                "H2O", "CH4", "H3N", "CO2", "C2H6O", "C2H4O2", "C6H6", "C2H5NO2"
            ]
        );
    }

    #[test]
    fn a_molecule_is_built_from_nothing() {
        let mut scene = Molecules::new();
        scene.edit(MoleculeEdit::Clear);
        pick(&mut scene, "C");
        scene.edit(MoleculeEdit::Add);
        assert_eq!(formula(&scene), "CH4");
        // Sur un hydrogène : un second carbone, soit l'éthane.
        select(&mut scene, "H");
        scene.edit(MoleculeEdit::Add);
        assert_eq!(formula(&scene), "C2H6");
        // Les deux carbones liés en double : l'éthylène.
        let carbons: Vec<usize> = (0..scene.molecule.atoms().len())
            .filter(|&i| scene.molecule.atoms()[i].element.symbol == "C")
            .collect();
        scene.selected = carbons[0];
        scene.edit(MoleculeEdit::Mark);
        scene.selected = carbons[1];
        scene.edit(MoleculeEdit::Order);
        scene.edit(MoleculeEdit::Link);
        assert_eq!(formula(&scene), "C2H4");
        // Un oxygène en double ne peut pas aller sur un hydrogène seul.
        scene.edit(MoleculeEdit::Order);
        scene.edit(MoleculeEdit::Order);
        pick(&mut scene, "O");
        select(&mut scene, "C");
        scene.edit(MoleculeEdit::Add);
        assert_eq!(formula(&scene), "C2H4O");
        scene.edit(MoleculeEdit::AddFree);
        assert_eq!(formula(&scene), "C2H6O2");
        select(&mut scene, "O");
        scene.edit(MoleculeEdit::Remove);
        assert!(scene.settled);
        let refused = {
            pick(&mut scene, "He");
            select(&mut scene, "C");
            scene.edit(MoleculeEdit::Add)
        };
        assert!(!refused.is_empty());
    }

    #[test]
    fn ions_radicals_reactions_and_creation() {
        let mut scene = Molecules::new();
        scene.edit(MoleculeEdit::Clear);
        // Un oxygène, sans hydrogènes d'office : un radical.
        scene.edit(MoleculeEdit::Hydrogens);
        pick(&mut scene, "O");
        scene.edit(MoleculeEdit::Add);
        assert_eq!(formula(&scene), "O");
        assert!(scene.lines().iter().any(|l| l.contains("RADICAL")));
        scene.edit(MoleculeEdit::Hydrogens);
        // Charge : ion hydronium.
        scene.edit(MoleculeEdit::Charge);
        assert_eq!(formula(&scene), "H3O");
        assert_eq!(scene.molecule.net_charge(), 1);
        // Réactions à haute température.
        scene.load(0);
        scene.heat = TEMPERATURES.len() - 1;
        scene.edit(MoleculeEdit::React);
        (0..240).for_each(|_| scene.step(1.0 / 120.0));
        assert!(scene.lines().iter().any(|l| l.starts_with("REACTIONS:")));
        assert!(
            scene
                .drawn()
                .iter()
                .all(|d| d.position.distance(CENTER) < 4.0)
        );
        // L'eau est liquide : elle va dans la lance. La glycine est solide : une matière.
        let folder = std::env::temp_dir().join(format!("spage-mol-{}", std::process::id()));
        assert!(matches!(
            scene.create(&folder).1,
            Some(Created::Liquid(l)) if l.water
        ));
        scene.load(MODELS.len() - 1);
        let (message, material) = scene.create(&folder);
        assert!(message.contains("X-C2H5NO2"), "{message}");
        let Some(Created::Solid(material)) = material else {
            panic!("solide attendu");
        };
        assert!(creations::fate(material.name).burns.is_some());
        let _ = std::fs::remove_dir_all(folder);
    }
}
