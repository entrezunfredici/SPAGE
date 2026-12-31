//! L'écran de l'atelier : modéliser une pièce, puis assembler des pièces. Aucun code de
//! fenêtre : les entrées arrivent une à une, et [`Atelier::picture`] dit quoi montrer.

use std::collections::{BTreeMap, HashSet};
use std::f64::consts::{FRAC_PI_2, TAU};
use std::path::PathBuf;
use std::sync::Arc;

use engine_core::DVec3;
use physics_structures::{Fixing, PartId};
use winit::event::MouseButton;
use winit::keyboard::KeyCode;

use super::design::{Design, Part, across, part_gadget, part_of};
use crate::build::{Brush, Form, Mesh, Mode, metres};
use crate::camera::{Camera, FIELD_OF_VIEW};
use crate::hud;
use crate::mesh::Vertex;
use crate::objects::{self, Gadget};
use crate::outline::{Lathe, MOST_SECTIONS, Outline};
use crate::scene::{Drawn, MockUp, Visual, mock_up};
use crate::sizes::{Answer, Sizes};
use crate::sketch::Drawing;
use crate::storage;

/// Hauteur à laquelle le modèle est montré : il peut descendre sans passer sous le sol.
const LIFT: f64 = 0.5;
/// Cran de rotation d'une pièce : 15 degrés.
const NOTCH: f64 = TAU / 24.0;
/// Pièces de la bibliothèque montrées à la fois.
const LISTED: usize = 8;
/// Au-delà de cette abscisse, en pixels, un clic ne vise plus le texte.
const TEXT_WIDTH: f64 = 340.0;
/// Fixations proposées d'abord à deux faces plaquées.
const SOLID: [Fixing; 5] = [
    Fixing::Weld,
    Fixing::Bolts,
    Fixing::Cement,
    Fixing::Mortar,
    Fixing::Glue,
];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Stage {
    Part,
    Assembly,
}

/// Ce que l'application doit faire après une entrée.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Exit {
    Stay,
    Leave,
}

/// La contrainte en cours, et le premier point visé.
#[derive(Debug, Clone, Copy)]
enum Pick {
    Faces(Option<(usize, DVec3, DVec3)>),
    Axes(Option<(usize, DVec3, DVec3)>),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Naming {
    Part,
    Object,
}

/// La pièce de la bibliothèque et son fichier.
struct Shelved {
    file: String,
    name: String,
    part: Part,
}

/// La caméra tourne autour d'un point.
struct Orbit {
    target: DVec3,
    yaw: f64,
    pitch: f64,
    distance: f64,
}

impl Orbit {
    fn camera(&self) -> Camera {
        let flat = self.pitch.cos();
        let ahead = DVec3::new(
            self.yaw.cos() * flat,
            self.yaw.sin() * flat,
            self.pitch.sin(),
        );
        // Le modèle est montré en bas à droite : le texte occupe le haut et la gauche.
        let right = ahead.cross(DVec3::Z).normalize();
        let aside = (right.cross(ahead) * 0.14 - right * 0.2) * self.distance;
        Camera::facing(
            self.target + aside - ahead * self.distance,
            self.target + aside,
        )
    }
}

/// Ce qu'il faut pour dessiner une image de l'atelier.
pub struct Picture {
    pub bodies: Vec<Drawn>,
    pub ghosts: Vec<Drawn>,
    pub fragments: BTreeMap<u64, Arc<[Vertex]>>,
    pub lines: Vec<String>,
    pub camera: Camera,
}

pub struct Atelier {
    stage: Stage,
    /// La pièce en cours de modelage.
    part: Part,
    part_name: String,
    /// Forme de ce qui perce.
    tool: Brush,
    drilling: bool,
    /// Champ réglé du tour ; `None` : le tour est fermé.
    lathe: Option<usize>,
    mode: Mode,
    pub drawing: Option<Drawing>,
    sizes: Option<Sizes>,
    design: Design,
    past: Vec<Design>,
    selected: Option<usize>,
    /// Les deux dernières pièces mises en rapport, dont `L` change la liaison.
    pair: Option<(usize, usize)>,
    pick: Option<Pick>,
    naming: Option<(Naming, String)>,
    library: Vec<Shelved>,
    /// Objets de l'inventaire à rouvrir, montrés à la place de la bibliothèque.
    reopening: Option<Vec<(String, Gadget)>>,
    /// Nom de l'objet rouvert ou enregistré : le réenregistrer le remplace.
    object_name: String,
    /// Nom déjà pris, qu'une seconde validation remplace.
    replacing: Option<String>,
    scroll: usize,
    /// Pièce de la bibliothèque à effacer si on le demande encore.
    doomed: Option<usize>,
    folders: (PathBuf, PathBuf),
    orbit: Orbit,
    /// Position de la souris, et vrai si le clic droit tourne la vue.
    cursor: (f64, f64),
    size: (f32, f32),
    turning: bool,
    /// Maquette de ce qui est montré ; refaite après chaque changement.
    mock: Option<MockUp>,
    note: String,
    /// Dernier objet enregistré, à prendre en main en sortant.
    saved: Option<Gadget>,
}

impl Atelier {
    /// `pieces` : dossier de la bibliothèque ; `objects` : celui de l'inventaire.
    pub fn new(pieces: PathBuf, objects: PathBuf) -> Self {
        let mut atelier = Self {
            stage: Stage::Part,
            part: Part::new(Brush::default()),
            part_name: String::new(),
            tool: Brush {
                form: Form::Cylinder,
                size: DVec3::new(0.1, 0.1, 0.2),
                snap: false,
                ..Brush::default()
            },
            drilling: false,
            lathe: None,
            mode: Mode::Form,
            drawing: None,
            sizes: None,
            design: Design::default(),
            past: Vec::new(),
            selected: None,
            pair: None,
            pick: None,
            naming: None,
            library: Vec::new(),
            reopening: None,
            object_name: String::new(),
            replacing: None,
            scroll: 0,
            doomed: None,
            folders: (pieces, objects),
            orbit: Orbit {
                target: DVec3::Z * LIFT,
                yaw: FRAC_PI_2,
                pitch: -0.5,
                distance: 1.6,
            },
            cursor: (0.0, 0.0),
            size: (1280.0, 720.0),
            turning: false,
            mock: None,
            note: String::new(),
            saved: None,
        };
        atelier.read_library();
        atelier.frame();
        atelier
    }

    /// L'objet enregistré depuis le dernier appel.
    pub fn take_saved(&mut self) -> Option<Gadget> {
        self.saved.take()
    }

    fn read_library(&mut self) {
        self.library = (storage::objects(&self.folders.0).into_iter())
            .filter_map(|(file, gadget)| {
                let part = part_of(&gadget)?;
                Some(Shelved {
                    file,
                    name: gadget.name,
                    part,
                })
            })
            .collect();
        self.scroll = self.scroll.min(self.library.len().saturating_sub(LISTED));
    }

    /// Ce qui est montré : la pièce seule, posée à plat, ou l'assemblage.
    fn shown(&self) -> Design {
        if self.stage == Stage::Assembly {
            return self.design.clone();
        }
        let mut part = self.part.clone();
        part.position = DVec3::ZERO;
        part.position.z = -part.bounds().0.z;
        Design {
            parts: vec![part],
            ..Design::default()
        }
    }

    /// Cadre la caméra sur ce qui est montré.
    fn frame(&mut self) {
        let (low, high) = (self.shown().bounds()).unwrap_or((DVec3::ZERO, DVec3::ZERO));
        self.orbit.target = 0.5 * (low + high) + DVec3::Z * LIFT;
        self.orbit.distance = (2.2 * (high - low).length()).clamp(0.6, 9.0);
    }

    fn dirty(&mut self) {
        self.mock = None;
    }

    fn mock(&mut self) -> Option<&MockUp> {
        if self.mock.is_none() {
            match mock_up(&self.shown().drawing(), DVec3::Z * LIFT) {
                Ok(mock) => {
                    if let Some(refusal) = mock.refused {
                        self.note = refusal.message().into();
                    }
                    self.mock = Some(mock);
                }
                Err(error) => self.note = format!("FORME IMPOSSIBLE: {error}").to_uppercase(),
            }
        }
        self.mock.as_ref()
    }

    /// La demi-droite sous la souris.
    fn ray(&self) -> (DVec3, DVec3) {
        let camera = self.orbit.camera();
        let forward = camera.forward();
        let right = forward.cross(DVec3::Z).normalize();
        let up = right.cross(forward);
        let (width, height) = (f64::from(self.size.0), f64::from(self.size.1));
        let half = f64::from((0.5 * FIELD_OF_VIEW).tan());
        let x = (2.0 * self.cursor.0 / width - 1.0) * half * width / height;
        let y = (1.0 - 2.0 * self.cursor.1 / height) * half;
        (camera.eye, (forward + right * x + up * y).normalize())
    }

    /// Pièce sous la souris, par son rang, avec le point et la normale dans le repère de
    /// l'assemblage.
    fn aimed(&mut self) -> Option<(usize, DVec3, DVec3)> {
        let (eye, direction) = self.ray();
        let mock = self.mock()?;
        let (id, point, normal): (PartId, _, _) = mock.view.hit(eye, direction)?;
        Some((*mock.ranks.get(&id)?, point - DVec3::Z * LIFT, normal))
    }

    /// Note l'assemblage avant de le changer, pour revenir en arrière.
    fn keep(&mut self) {
        self.past.push(self.design.clone());
        if self.past.len() > 100 {
            self.past.remove(0);
        }
    }

    /// Le pinceau que règlent la molette, les dimensions et le dessin.
    fn active(&mut self) -> &mut Brush {
        if self.drilling {
            &mut self.tool
        } else {
            &mut self.part.brush
        }
    }

    /// Une touche : au nom, au tableau ou aux dimensions s'ils sont ouverts, sinon à l'atelier.
    pub fn key(&mut self, key: KeyCode, text: Option<&str>, held: &HashSet<KeyCode>) -> Exit {
        if self.naming.is_some() {
            self.naming_key(key, text);
            return Exit::Stay;
        }
        if let Some(drawing) = &mut self.drawing {
            match drawing.key(key) {
                Answer::Stay => {}
                Answer::Finish => self.finish_drawing(),
                Answer::Cancel => self.drawing = None,
            }
            return Exit::Stay;
        }
        if let Some(mut sizes) = self.sizes.take() {
            match sizes.key(key, self.active()) {
                Answer::Stay => self.sizes = Some(sizes),
                Answer::Finish if sizes.check() => self.note.clear(),
                Answer::Finish => {
                    self.note = "DIMENSION A CORRIGER".into();
                    self.sizes = Some(sizes);
                }
                Answer::Cancel => *self.active() = sizes.before(),
            }
            self.dirty();
            return Exit::Stay;
        }
        self.note.clear();
        if key != KeyCode::Delete {
            self.doomed = None;
        }
        match key {
            KeyCode::Digit1 | KeyCode::Numpad1 => self.enter(Stage::Part),
            KeyCode::Digit2 | KeyCode::Numpad2 => self.enter(Stage::Assembly),
            KeyCode::KeyV => self.frame(),
            KeyCode::KeyI => self.insert(self.part.clone()),
            _ if self.stage == Stage::Part => return self.part_key(key, held),
            _ => return self.assembly_key(key, held),
        }
        Exit::Stay
    }

    fn enter(&mut self, stage: Stage) {
        if self.stage != stage {
            self.stage = stage;
            self.reopening = None;
            self.scroll = 0;
            self.drilling = false;
            self.lathe = None;
            self.pick = None;
            self.dirty();
            self.frame();
        }
    }

    /// Ajoute une copie de cette pièce à l'assemblage.
    fn insert(&mut self, mut part: Part) {
        part.position = DVec3::ZERO;
        part.position.z = -part.bounds().0.z;
        self.keep();
        match self.design.add(part) {
            Ok(rank) => {
                self.selected = Some(rank);
                self.note = format!("PIECE {} AJOUTEE", rank + 1);
            }
            Err(error) => {
                self.past.pop();
                self.note = error.into();
            }
        }
        if self.stage == Stage::Assembly {
            self.dirty();
            self.frame();
        } else {
            self.enter(Stage::Assembly);
        }
    }

    fn part_key(&mut self, key: KeyCode, held: &HashSet<KeyCode>) -> Exit {
        if let Some(field) = self.lathe
            && self.lathe_key(field, key, held)
        {
            return Exit::Stay;
        }
        match key {
            KeyCode::KeyT => {
                if self.active().is_fixed() {
                    self.note = if is_turned(self.active()) {
                        "UNE PIECE TOURNEE SE REGLE AU TOUR (P)".into()
                    } else {
                        "CETTE FORME A SA TAILLE DESSINEE (C)".into()
                    };
                } else {
                    let brush = *self.active();
                    self.sizes = Some(Sizes::new(&brush));
                    self.lathe = None;
                }
            }
            KeyCode::KeyC => {
                let brush = *self.active();
                self.drawing = Some(Drawing::new(&brush));
                self.lathe = None;
            }
            KeyCode::KeyP => self.toggle_lathe(),
            KeyCode::KeyB => {
                self.drilling = !self.drilling;
                self.lathe = None;
            }
            KeyCode::Backspace => {
                if self.part.holes.pop().is_some() {
                    self.dirty();
                    self.note = "DERNIER TROU REBOUCHE".into();
                }
            }
            KeyCode::KeyN => {
                self.part = Part::new(Brush {
                    material: self.part.brush.material,
                    ..Brush::default()
                });
                self.part_name.clear();
                self.drilling = false;
                self.lathe = None;
                self.dirty();
                self.frame();
            }
            KeyCode::Enter | KeyCode::NumpadEnter => {
                self.naming = Some((Naming::Part, self.part_name.clone()));
            }
            KeyCode::Escape if self.drilling || self.lathe.is_some() => {
                self.drilling = false;
                self.lathe = None;
            }
            KeyCode::Escape => return Exit::Leave,
            KeyCode::Delete => self.discard(),
            _ => {}
        }
        Exit::Stay
    }

    /// Efface la pièce de la bibliothèque sous la souris : demandé deux fois.
    fn discard(&mut self) {
        if self.reopening.is_some() {
            return;
        }
        let Some(rank) = self.library_line() else {
            return;
        };
        if self.doomed != Some(rank) {
            self.doomed = Some(rank);
            self.note = "SUPPR ENCORE POUR EFFACER CETTE PIECE POUR TOUJOURS".into();
            return;
        }
        self.doomed = None;
        if let Err(error) = storage::remove_object(&self.folders.0, &self.library[rank].file) {
            eprintln!("pièce non effacée : {error}");
            self.note = "ECHEC DE L EFFACEMENT".into();
        }
        self.read_library();
    }

    /// Ouvre ou ferme le tour ; l'ouvrir fait de la pièce une pièce tournée.
    fn toggle_lathe(&mut self) {
        if self.lathe.take().is_some() {
            return;
        }
        self.drilling = false;
        let turned = self.part.brush.form == Form::Custom && self.turned().is_some();
        if !turned {
            self.turn_part(Lathe::default());
            self.frame();
        }
        self.lathe = Some(0);
    }

    fn turned(&self) -> Option<&'static Lathe> {
        self.part.brush.outline.lathe()
    }

    /// Donne ces tronçons à la pièce, s'ils sont valables.
    fn turn_part(&mut self, lathe: Lathe) -> bool {
        match Outline::turned(lathe) {
            Ok(outline) => {
                self.part.brush.form = Form::Custom;
                self.part.brush.size = outline.size();
                self.part.brush.outline = outline;
                self.dirty();
                true
            }
            Err(error) => {
                self.note = error.into();
                false
            }
        }
    }

    /// Une touche du tour ; faux si elle n'est pas pour lui.
    fn lathe_key(&mut self, field: usize, key: KeyCode, held: &HashSet<KeyCode>) -> bool {
        let Some(mut lathe) = self.turned().cloned() else {
            return false;
        };
        let fields = 3 * lathe.sections.len() + 1;
        let step: i64 = if held.contains(&KeyCode::ControlLeft) {
            1
        } else if held.contains(&KeyCode::ShiftLeft) {
            100
        } else {
            10
        };
        let mut next = field;
        match key {
            KeyCode::ArrowUp => next = (field + fields - 1) % fields,
            KeyCode::ArrowDown => next = (field + 1) % fields,
            KeyCode::ArrowLeft | KeyCode::ArrowRight => {
                let sign = if key == KeyCode::ArrowLeft { -1 } else { 1 };
                let value = match lathe.sections.get_mut(field / 3) {
                    Some(section) => &mut section[field % 3],
                    None => &mut lathe.bore,
                };
                *value = (i64::from(*value) + sign * step).max(0) as u32;
            }
            KeyCode::Insert | KeyCode::KeyN => {
                if lathe.sections.len() >= MOST_SECTIONS {
                    self.note = "TROP DE TRONCONS".into();
                    return true;
                }
                let at = (field / 3).min(lathe.sections.len() - 1);
                let copy = lathe.sections[at];
                lathe.sections.insert(at + 1, copy);
                next = 3 * (at + 1);
            }
            KeyCode::Delete => {
                if lathe.sections.len() > 1 && field / 3 < lathe.sections.len() {
                    lathe.sections.remove(field / 3);
                    next = field.min(3 * lathe.sections.len() - 1);
                }
            }
            _ => return false,
        }
        if Some(&lathe) == self.turned() || self.turn_part(lathe) {
            self.lathe = Some(next);
        }
        true
    }

    fn assembly_key(&mut self, key: KeyCode, held: &HashSet<KeyCode>) -> Exit {
        let fine = held.contains(&KeyCode::ControlLeft);
        match key {
            KeyCode::KeyO => self.toggle_reopening(),
            KeyCode::Escape if self.reopening.is_some() => self.toggle_reopening(),
            KeyCode::KeyU => {
                if let Some(rank) = self.selected {
                    self.keep();
                    if self.design.free(rank) == 0 {
                        self.past.pop();
                        self.note = "CETTE PIECE NE SUIT AUCUNE AUTRE".into();
                    } else {
                        self.note = format!("PIECE {} LIBEREE", rank + 1);
                    }
                }
            }
            KeyCode::KeyF => {
                self.pick = Some(Pick::Faces(None));
            }
            KeyCode::KeyX => self.pick = Some(Pick::Axes(None)),
            KeyCode::KeyL => self.cycle_link(),
            KeyCode::KeyD => {
                if let Some(rank) = self.selected {
                    let part = self.design.parts[rank].clone();
                    self.keep();
                    match self.design.add(part) {
                        Ok(rank) => self.selected = Some(rank),
                        Err(error) => self.note = error.into(),
                    }
                    self.dirty();
                }
            }
            KeyCode::Delete => {
                if let Some(rank) = self.selected.take() {
                    self.keep();
                    self.design.remove(rank);
                    self.pair = None;
                    self.pick = None;
                    self.dirty();
                }
            }
            KeyCode::KeyG => {
                if let Some(rank) = self.selected {
                    self.keep();
                    let part = &mut self.design.parts[rank];
                    part.grounded = !part.grounded;
                }
            }
            KeyCode::ArrowLeft
            | KeyCode::ArrowRight
            | KeyCode::ArrowUp
            | KeyCode::ArrowDown
            | KeyCode::Space
            | KeyCode::ShiftLeft => {
                if let Some(rank) = self.selected {
                    // Les flèches suivent la vue, au quart de tour près.
                    let quarter = (self.orbit.yaw / FRAC_PI_2).round() * FRAC_PI_2;
                    let ahead = DVec3::new(quarter.cos().round(), quarter.sin().round(), 0.0);
                    let right = ahead.cross(DVec3::Z);
                    let way = match key {
                        KeyCode::ArrowLeft => -right,
                        KeyCode::ArrowRight => right,
                        KeyCode::ArrowUp => ahead,
                        KeyCode::ArrowDown => -ahead,
                        KeyCode::Space => DVec3::Z,
                        _ => -DVec3::Z,
                    };
                    self.keep();
                    let step = if fine { 0.001 } else { 0.01 };
                    let broken = self.design.shift(rank, way * step);
                    self.released(broken);
                }
            }
            KeyCode::KeyR | KeyCode::KeyT | KeyCode::KeyY => {
                if let Some(rank) = self.selected {
                    let axis = match key {
                        KeyCode::KeyR => DVec3::Z,
                        KeyCode::KeyT => DVec3::X,
                        _ => DVec3::Y,
                    };
                    let angle = if fine { NOTCH / 15.0 } else { NOTCH };
                    self.keep();
                    let broken = self.design.turn(rank, axis, angle);
                    self.released(broken);
                }
            }
            KeyCode::Backspace => match self.past.pop() {
                Some(design) => {
                    self.design = design;
                    self.selected = None;
                    self.pair = None;
                    self.pick = None;
                    self.dirty();
                    self.note = "ANNULE".into();
                }
                None => self.note = "RIEN A ANNULER".into(),
            },
            KeyCode::Enter | KeyCode::NumpadEnter => {
                if self.design.parts.is_empty() {
                    self.note = "AJOUTER D ABORD DES PIECES (I)".into();
                } else {
                    self.reopening = None;
                    self.replacing = None;
                    self.naming = Some((Naming::Object, self.object_name.clone()));
                }
            }
            KeyCode::Escape if self.pick.is_some() => self.pick = None,
            KeyCode::Escape if self.selected.is_some() => {
                self.selected = None;
                self.pair = None;
            }
            KeyCode::Escape => return Exit::Leave,
            _ => {}
        }
        Exit::Stay
    }

    fn released(&mut self, broken: usize) {
        if broken > 0 {
            self.note = "CONTRAINTE ROMPUE   (RETOUR: ANNULER)".into();
        }
        self.dirty();
    }

    /// Montre les objets de l'inventaire à la place de la bibliothèque, ou l'inverse.
    fn toggle_reopening(&mut self) {
        self.scroll = 0;
        if self.reopening.take().is_some() {
            return;
        }
        let found = storage::objects(&self.folders.1);
        if found.is_empty() {
            self.note = "AUCUN OBJET ENREGISTRE".into();
        } else {
            self.reopening = Some(found);
        }
    }

    /// Remplace l'assemblage par l'objet de ce rang ; `RETOUR` revient à l'ancien.
    fn reopen(&mut self, rank: usize) {
        let Some(found) = self.reopening.take() else {
            return;
        };
        let gadget = &found[rank].1;
        self.keep();
        self.design = Design::open(gadget);
        self.object_name = gadget.name.clone();
        self.note = format!("OBJET ROUVERT: {}", gadget.name);
        self.scroll = 0;
        self.selected = None;
        self.pair = None;
        self.pick = None;
        self.dirty();
        self.frame();
    }

    /// Les noms de la liste montrée.
    fn listed(&self) -> Vec<&str> {
        match &self.reopening {
            Some(found) => found.iter().map(|(_, g)| g.name.as_str()).collect(),
            None => self.library.iter().map(|s| s.name.as_str()).collect(),
        }
    }

    fn cycle_link(&mut self) {
        let Some((a, b)) = self.pair else {
            self.note = "CLIQUER DEUX PIECES, PUIS L".into();
            return;
        };
        self.keep();
        let fixing = self.design.cycle_link(a, b);
        self.note = format!("LIAISON {} - {}: {}", a + 1, b + 1, fixing.name());
        self.dirty();
    }

    fn naming_key(&mut self, key: KeyCode, text: Option<&str>) {
        let Some((what, name)) = &mut self.naming else {
            return;
        };
        match key {
            KeyCode::Escape => self.naming = None,
            KeyCode::Backspace => {
                name.pop();
            }
            KeyCode::Enter | KeyCode::NumpadEnter if name.trim().is_empty() => {
                self.note = "UN NOM, D ABORD".into();
            }
            KeyCode::Enter | KeyCode::NumpadEnter => {
                let (what, name) = (*what, name.trim().to_string());
                self.naming = None;
                self.save(what, &name);
            }
            _ => *name = objects::clean(&(name.clone() + text.unwrap_or(""))),
        }
    }

    fn save(&mut self, what: Naming, name: &str) {
        let (folder, gadget) = match what {
            Naming::Part => (&self.folders.0, part_gadget(&self.part, name)),
            Naming::Object => (&self.folders.1, self.design.gadget(name)),
        };
        let old: Vec<String> = (storage::objects(folder).into_iter())
            .filter(|(_, gadget)| gadget.name == name)
            .map(|(file, _)| file)
            .collect();
        // Un autre objet de ce nom n'est remplacé que si on le redemande.
        if what == Naming::Object
            && !old.is_empty()
            && name != self.object_name
            && self.replacing.as_deref() != Some(name)
        {
            self.replacing = Some(name.into());
            self.naming = Some((what, name.into()));
            self.note = "CE NOM EXISTE: ENTREE ENCORE POUR REMPLACER".into();
            return;
        }
        self.replacing = None;
        if let Err(error) = storage::save_object(folder, &gadget) {
            eprintln!("enregistrement : {error}");
            self.note = "ECHEC DE L ENREGISTREMENT".into();
            return;
        }
        // Les anciens ne sont effacés qu'une fois le nouveau écrit.
        for file in old {
            if let Err(error) = storage::remove_object(folder, &file) {
                eprintln!("ancien fichier non effacé : {error}");
            }
        }
        match what {
            Naming::Part => {
                self.part_name = name.into();
                self.note = format!("PIECE GARDEE: {name}");
            }
            Naming::Object => {
                self.object_name = name.into();
                self.saved = Some(gadget);
                self.note = format!("OBJET ENREGISTRE: {name}   (ECHAP: LE POSER)");
            }
        }
        self.read_library();
    }

    fn finish_drawing(&mut self) {
        let Some(mut drawing) = self.drawing.take() else {
            return;
        };
        if drawing.finish(self.active()) {
            self.dirty();
            self.frame();
        } else {
            self.drawing = Some(drawing);
        }
    }

    /// Molette : la vue avec Ctrl ou à l'assemblage, sinon le réglage de la pièce.
    pub fn wheel(&mut self, notches: i32, held: &HashSet<KeyCode>) {
        if let Some(drawing) = &mut self.drawing {
            drawing.turn(-notches);
            return;
        }
        let over_list = self.library_line().is_some();
        if over_list {
            let most = self.listed().len().saturating_sub(LISTED);
            self.scroll = self
                .scroll
                .saturating_add_signed(-notches as isize)
                .min(most);
        } else if self.stage == Stage::Assembly || held.contains(&KeyCode::ControlLeft) {
            self.orbit.distance = (self.orbit.distance * 0.88_f64.powi(notches)).clamp(0.3, 10.0);
        } else if held.contains(&KeyCode::Tab) {
            self.mode = self.mode.step(-notches);
        } else if let Some(mut sizes) = self.sizes.take() {
            sizes.turn(notches, self.active());
            self.sizes = Some(sizes);
            self.dirty();
        } else {
            let mode = self.mode;
            self.active().adjust(mode, notches);
            self.dirty();
        }
    }

    /// La souris bouge ; `size` : la fenêtre, en pixels.
    pub fn point(&mut self, cursor: (f64, f64), size: (f32, f32)) {
        let (dx, dy) = (cursor.0 - self.cursor.0, cursor.1 - self.cursor.1);
        self.cursor = cursor;
        self.size = size;
        if let Some(drawing) = &mut self.drawing {
            drawing.point(cursor, size);
        } else if self.turning {
            self.orbit.yaw -= dx * 0.008;
            self.orbit.pitch = (self.orbit.pitch - dy * 0.008).clamp(-1.45, 1.45);
        }
    }

    pub fn release(&mut self, button: MouseButton) {
        match (button, &mut self.drawing) {
            (MouseButton::Left, Some(drawing)) => drawing.release(),
            (MouseButton::Right, _) => self.turning = false,
            _ => {}
        }
    }

    /// Rang, dans la bibliothèque, de la pièce écrite sous la souris.
    fn library_line(&self) -> Option<usize> {
        if self.drawing.is_some() || self.cursor.0 > TEXT_WIDTH {
            return None;
        }
        let (_, start) = self.lines();
        let line = hud::line_at(self.cursor.1 as f32);
        let shown = self.listed().len().saturating_sub(self.scroll).min(LISTED);
        (line.checked_sub(start?).filter(|&row| row < shown)).map(|row| row + self.scroll)
    }

    pub fn press(&mut self, button: MouseButton) {
        if self.naming.is_some() {
            return;
        }
        if let Some(drawing) = &mut self.drawing {
            match button {
                MouseButton::Left => drawing.press(),
                MouseButton::Right => self.finish_drawing(),
                _ => {}
            }
            return;
        }
        if button == MouseButton::Right {
            self.turning = true;
            return;
        }
        if button != MouseButton::Left {
            return;
        }
        if let Some(rank) = self.library_line() {
            self.take(rank);
        } else if self.stage == Stage::Part {
            if self.drilling {
                self.drill();
            }
        } else {
            self.choose();
        }
    }

    /// Une pièce de la bibliothèque : à modeler, ou à ajouter à l'assemblage.
    fn take(&mut self, rank: usize) {
        if self.reopening.is_some() {
            self.reopen(rank);
            return;
        }
        let Shelved { name, part, .. } = &self.library[rank];
        let (name, part) = (name.clone(), part.clone());
        if self.stage == Stage::Assembly {
            self.insert(part);
        } else {
            self.part = part;
            self.part_name = name;
            self.drilling = false;
            self.lathe = None;
            self.sizes = None;
            self.dirty();
            self.frame();
        }
    }

    /// La pièce percée là où la souris la vise.
    fn drilled(&mut self) -> Option<Result<Part, &'static str>> {
        let (_, point, normal) = self.aimed()?;
        let mut design = self.shown();
        Some(
            design
                .drill(0, &self.tool, point, normal)
                .map(|()| design.parts.swap_remove(0)),
        )
    }

    fn drill(&mut self) {
        let shown = self.shown().parts[0].position;
        match self.drilled() {
            Some(Ok(mut drilled)) => {
                let before = self.part.clone();
                drilled.position -= shown;
                self.part.holes = drilled.holes;
                self.dirty();
                // Refusé par la scène : rien n'est gardé.
                if let Some(refusal) = self.mock().and_then(|mock| mock.refused) {
                    self.part = before;
                    self.dirty();
                    self.note = refusal.message().into();
                }
            }
            Some(Err(error)) => self.note = error.into(),
            None => {}
        }
    }

    /// Un clic à l'assemblage : sélectionner, ou donner un point à la contrainte en cours.
    fn choose(&mut self) {
        let Some((rank, point, normal)) = self.aimed() else {
            return;
        };
        let here = Some((rank, point, normal));
        match self.pick {
            Some(Pick::Faces(None)) => self.pick = Some(Pick::Faces(here)),
            Some(Pick::Axes(None)) => self.pick = Some(Pick::Axes(here)),
            Some(Pick::Faces(Some(first))) => {
                self.keep();
                let done = self.design.mate_faces(first, (rank, point, normal));
                self.mated(done, first.0, rank, true);
            }
            Some(Pick::Axes(Some(first))) => {
                self.keep();
                let done = (self.design).mate_axes((first.0, first.1), (rank, point));
                self.mated(done, first.0, rank, false);
            }
            None => {
                if let Some(before) = self.selected
                    && before != rank
                {
                    self.pair = Some((before, rank));
                }
                self.selected = Some(rank);
            }
        }
    }

    fn mated(&mut self, done: Result<(), &'static str>, moving: usize, still: usize, faces: bool) {
        self.pick = None;
        if let Err(error) = done {
            self.past.pop();
            self.note = error.into();
            return;
        }
        self.selected = Some(moving);
        self.pair = Some((moving, still));
        // Deux faces plaquées tiennent ensemble ; un axe dans un trou reste libre.
        if faces && self.design.link(moving, still).is_none() {
            let [a, b] = [moving, still].map(|k| self.design.parts[k].brush.material);
            if let Some(fixing) = SOLID.into_iter().find(|f| f.joins(a, Some(b))) {
                self.design.set_link(moving, still, fixing);
            }
        }
        let fixing = self.design.link(moving, still).unwrap_or(Fixing::Resting);
        self.note = format!(
            "CONTRAINTE FAITE, LIAISON: {}   (L: CHANGER)",
            fixing.name()
        );
        self.dirty();
    }

    /// Les lignes de texte, et la première de la bibliothèque.
    pub fn lines(&self) -> (Vec<String>, Option<usize>) {
        if let Some(drawing) = &self.drawing {
            return (drawing.lines(), None);
        }
        let tab = |stage, text: &str| {
            if self.stage == stage {
                format!("> {text} <")
            } else {
                format!("  {text}  ")
            }
        };
        let mut lines = vec![format!(
            "ATELIER   1:{} 2:{}",
            tab(Stage::Part, "PIECE"),
            tab(Stage::Assembly, "ASSEMBLAGE")
        )];
        match self.stage {
            Stage::Part => self.part_lines(&mut lines),
            Stage::Assembly => self.assembly_lines(&mut lines),
        }
        if let Some((what, name)) = &self.naming {
            let what = match what {
                Naming::Part => "NOM DE LA PIECE",
                Naming::Object => "NOM DE L OBJET",
            };
            lines.push(format!(
                "{what}: {name}_   (ENTREE: ENREGISTRER, ECHAP: ANNULER)"
            ));
        }
        lines.push(self.note.clone());
        let mut start = None;
        let listed = self.listed();
        if !listed.is_empty() {
            lines.push(match self.stage {
                _ if self.reopening.is_some() => {
                    "MES OBJETS (CLIC: ROUVRIR, O: REVENIR)".to_string()
                }
                Stage::Part => "BIBLIOTHEQUE (CLIC: REPRENDRE)".to_string(),
                Stage::Assembly => "BIBLIOTHEQUE (CLIC: AJOUTER)".to_string(),
            });
            start = Some(lines.len());
            for name in listed.into_iter().skip(self.scroll).take(LISTED) {
                lines.push(format!("  {name}"));
            }
        }
        (lines, start)
    }

    fn part_lines(&self, lines: &mut Vec<String>) {
        let brush = if self.drilling {
            &self.tool
        } else {
            &self.part.brush
        };
        let size = brush.size;
        let names: &[(&str, usize)] = if is_turned(brush) {
            &[("PLUS GRAND DIAMETRE", 0), ("LONGUEUR", 2)]
        } else {
            brush.form.dimensions()
        };
        let dimensions: Vec<String> = (names.iter())
            .map(|&(name, axis)| format!("{name} {}", metres(size[axis])))
            .collect();
        let form = form_name(brush);
        let what = if self.drilling { "TROU" } else { "FORME" };
        lines.push(format!("{what}: {form}   {}", dimensions.join("  ")));
        if !self.drilling {
            let volume = brush.model().map_or(0.0, |m| m.volume);
            lines.push(format!(
                "MATIERE: {}   {:.2} KG   {} TROU(S)",
                brush.material.name,
                brush.mass(volume),
                self.part.holes.len()
            ));
        }
        if let Some(sizes) = &self.sizes {
            lines.extend(sizes.lines());
            return;
        }
        if let (Some(field), Some(lathe)) = (self.lathe, self.turned()) {
            let shown = |k: usize, value: u32| {
                if k == field {
                    format!("<{value}>")
                } else {
                    format!(" {value} ")
                }
            };
            lines.push("TOUR, EN MM, DE BAS EN HAUT:".into());
            for (row, section) in lathe.sections.iter().enumerate() {
                lines.push(format!(
                    "  {}: BAS {} HAUT {} LONGUEUR {}",
                    row + 1,
                    shown(3 * row, section[0]),
                    shown(3 * row + 1, section[1]),
                    shown(3 * row + 2, section[2]),
                ));
            }
            let bore = shown(3 * lathe.sections.len(), lathe.bore);
            lines.push(format!("  ALESAGE {bore}"));
            lines.push("FLECHES: CHOISIR ET REGLER (CTRL: 1, MAJ: 100)".into());
            lines.push("N: TRONCON DE PLUS   SUPPR: L ENLEVER   P: FERMER".into());
            return;
        }
        if self.drilling {
            lines.push("CLIC: PERCER   B OU ECHAP: FINIR".into());
        } else {
            lines.push(format!(
                "MOLETTE: {}   (TAB: AUTRE REGLAGE)",
                self.mode.name()
            ));
            lines.push("T: DIMENSIONS   C: DESSINER   P: TOUR   B: PERCER".into());
            lines.push("RETOUR: REBOUCHER   N: PIECE NEUVE".into());
            lines.push("ENTREE: GARDER LA PIECE   I: L AJOUTER A L ASSEMBLAGE".into());
            lines.push("SUPPR SUR UN NOM DE LA BIBLIOTHEQUE: L EFFACER".into());
        }
        lines.push("CLIC DROIT: TOURNER LA VUE   CTRL+MOLETTE: ZOOM".into());
        lines.push("ECHAP: QUITTER L ATELIER".into());
    }

    fn assembly_lines(&self, lines: &mut Vec<String>) {
        lines.push(format!("{} PIECE(S)", self.design.parts.len()));
        if let Some(rank) = self.selected {
            let part = &self.design.parts[rank];
            let at = part.position;
            let grounded = if part.grounded {
                "   SCELLEE AU SOL"
            } else {
                ""
            };
            lines.push(format!(
                "PIECE {}: {} {}   X {:.3} Y {:.3} Z {:.3}{grounded}",
                rank + 1,
                form_name(&part.brush),
                part.brush.material.name,
                at.x,
                at.y,
                at.z
            ));
        }
        for mate in &self.design.mates {
            if self.selected == Some(mate.child) {
                let how = if mate.axis { "SON AXE" } else { "SA FACE" };
                lines.push(format!("  SUIT LA PIECE {} PAR {how}", mate.parent + 1));
            }
        }
        let touching = |a: usize, b: usize| {
            (self.mock.as_ref()).is_none_or(|m| m.touching.contains(&(a.min(b), a.max(b))))
        };
        for (&(a, b), fixing) in &self.design.links {
            if self.selected.is_some_and(|s| s == a || s == b) && *fixing != Fixing::Resting {
                let apart = if touching(a, b) {
                    ""
                } else {
                    "   (ELLES NE SE TOUCHENT PAS)"
                };
                lines.push(format!("  {} - {}: {}{apart}", a + 1, b + 1, fixing.name()));
            }
        }
        if let Some(mock) = &self.mock
            && let Some(&(a, b)) = mock.overlaps.first()
        {
            lines.push(format!(
                "ATTENTION: LES PIECES {} ET {} SE CHEVAUCHENT",
                a + 1,
                b + 1
            ));
        }
        lines.push(match self.pick {
            Some(Pick::Faces(None)) => "FACES: CLIQUER LA FACE A DEPLACER".into(),
            Some(Pick::Faces(Some(_))) => "FACES: CLIQUER LA FACE OU LA PLAQUER".into(),
            Some(Pick::Axes(None)) => "AXES: CLIQUER PRES DE L AXE A DEPLACER".into(),
            Some(Pick::Axes(Some(_))) => "AXES: CLIQUER PRES DE L AXE OU LE METTRE".into(),
            None => "CLIC: CHOISIR   F: PLAQUER DEUX FACES   X: ALIGNER DEUX AXES".into(),
        });
        lines.push("L: LIAISON   G: SCELLER AU SOL   D: DOUBLER   SUPPR: OTER".into());
        lines.push("FLECHES, ESPACE, MAJ: DEPLACER (CTRL: 1 MM)".into());
        lines.push("U: LIBERER DE SES CONTRAINTES   O: ROUVRIR UN OBJET".into());
        lines.push("R T Y: TOURNER DE 15 DEGRES   RETOUR: ANNULER".into());
        lines.push("ENTREE: ENREGISTRER L OBJET   I: AJOUTER LA PIECE MODELEE".into());
        lines.push("CLIC DROIT: TOURNER LA VUE   MOLETTE: ZOOM   V: RECADRER".into());
        lines.push("ECHAP: QUITTER L ATELIER".into());
    }

    /// Ce qu'il faut montrer.
    pub fn picture(&mut self) -> Picture {
        let ghost = if self.drilling && self.sizes.is_none() && self.drawing.is_none() {
            let base = self.shown().parts[0].clone();
            self.drilled()
                .and_then(Result::ok)
                .and_then(|drilled| drilled.holes.last().copied())
                .and_then(|hole| {
                    let model = hole.tool.model().ok()?;
                    let turn = base.orientation();
                    Some(Drawn {
                        position: base.position + DVec3::Z * LIFT + turn * hole.position,
                        orientation: turn * hole.turn,
                        visual: marker(model.mesh, model.scale, [0.9, 0.1, 0.05]),
                    })
                })
        } else {
            None
        };
        let mut ghosts = Vec::from_iter(ghost);
        if let Some(Pick::Faces(Some((_, point, normal))) | Pick::Axes(Some((_, point, normal)))) =
            self.pick
        {
            ghosts.push(Drawn {
                position: point + DVec3::Z * LIFT,
                orientation: across(normal),
                visual: marker(Mesh::Sphere, DVec3::splat(0.012), [0.9, 0.1, 0.05]),
            });
        }
        let selected = self.selected.filter(|_| self.stage == Stage::Assembly);
        let (bodies, fragments) = match self.mock() {
            Some(mock) => {
                let bodies = (mock.view.bodies())
                    .map(|(id, mut drawn)| {
                        if selected.is_some() && mock.ranks.get(&id).copied() == selected {
                            drawn.visual.color = [1.0, 0.6, 0.1];
                            drawn.visual.opacity = 1.0;
                            drawn.visual.material = None;
                        }
                        drawn
                    })
                    .collect();
                (bodies, mock.view.fragments().clone())
            }
            None => (Vec::new(), BTreeMap::new()),
        };
        Picture {
            bodies,
            ghosts,
            fragments,
            lines: self.lines().0,
            camera: self.orbit.camera(),
        }
    }
}

fn is_turned(brush: &Brush) -> bool {
    brush.form == Form::Custom && brush.outline.lathe().is_some()
}

fn form_name(brush: &Brush) -> &'static str {
    if is_turned(brush) {
        "TOUR"
    } else {
        brush.form.name()
    }
}

/// Apparence d'un repère ou d'un outil, hors de toute matière.
fn marker(mesh: Mesh, scale: DVec3, color: [f32; 3]) -> Visual {
    Visual {
        mesh,
        scale,
        color,
        opacity: 1.0,
        material: None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn folders(name: &str) -> (PathBuf, PathBuf) {
        let root =
            std::env::temp_dir().join(format!("spage-atelier-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        (root.join("pieces"), root.join("objets"))
    }

    fn press(atelier: &mut Atelier, keys: &[KeyCode]) {
        for &key in keys {
            atelier.key(key, None, &HashSet::new());
        }
    }

    fn name(atelier: &mut Atelier, text: &str) {
        press(atelier, &[KeyCode::Enter]);
        atelier.key(KeyCode::KeyA, Some(text), &HashSet::new());
        press(atelier, &[KeyCode::Enter]);
    }

    /// Amène la souris sur le point de la scène, vu par la caméra.
    fn over(atelier: &mut Atelier, point: DVec3) {
        let camera = atelier.orbit.camera();
        let (width, height) = atelier.size;
        let projected = camera
            .view_projection(width / height)
            .project_point3(point.as_vec3());
        let cursor = (
            f64::from(0.5 * (projected.x + 1.0) * width),
            f64::from(0.5 * (1.0 - projected.y) * height),
        );
        atelier.point(cursor, (width, height));
    }

    #[test]
    fn a_part_is_modeled_drilled_kept_and_assembled_into_an_object() {
        let (pieces, objects) = folders("tout");
        let mut atelier = Atelier::new(pieces.clone(), objects.clone());
        // Un pavé aplati, percé par le dessus avec la souris.
        atelier.part.brush.size = DVec3::new(0.4, 0.4, 0.1);
        atelier.dirty();
        atelier.frame();
        press(&mut atelier, &[KeyCode::KeyB]);
        over(&mut atelier, DVec3::new(0.0, 0.0, LIFT + 0.1));
        atelier.press(MouseButton::Left);
        assert_eq!(atelier.part.holes.len(), 1, "{}", atelier.note);
        press(&mut atelier, &[KeyCode::KeyB]);
        name(&mut atelier, "platine");
        assert_eq!(atelier.library.len(), 1, "{}", atelier.note);
        // Garder sous le même nom remplace.
        name(&mut atelier, "");
        assert_eq!(atelier.library.len(), 1);
        // Effacer demande deux fois.
        let spare = (atelier.folders.0).clone();
        storage::save_object(&spare, &part_gadget(&atelier.part, "Z")).unwrap();
        atelier.read_library();
        let (_, start) = atelier.lines();
        let y = f64::from(line_height(start.unwrap() + 1));
        atelier.point((50.0, y), atelier.size);
        press(&mut atelier, &[KeyCode::Delete]);
        assert_eq!(atelier.library.len(), 2);
        press(&mut atelier, &[KeyCode::Delete]);
        assert_eq!(atelier.library.len(), 1);
        // Un axe tourné, puis les deux pièces à l'assemblage.
        press(&mut atelier, &[KeyCode::KeyN, KeyCode::KeyP]);
        assert_eq!(atelier.turned(), Some(&Lathe::default()));
        press(&mut atelier, &[KeyCode::KeyP, KeyCode::KeyI]);
        assert_eq!(atelier.stage, Stage::Assembly);
        let (_, start) = atelier.lines();
        atelier.point((50.0, f64::from(line_height(start.unwrap()))), atelier.size);
        atelier.press(MouseButton::Left);
        assert_eq!(atelier.design.parts.len(), 2);
        // Annuler retire la dernière.
        press(&mut atelier, &[KeyCode::Backspace]);
        assert_eq!(atelier.design.parts.len(), 1);
        name(&mut atelier, "essai");
        let saved = atelier.take_saved().expect("objet enregistré");
        assert_eq!((saved.name.as_str(), saved.len()), ("ESSAI", 1));
        assert_eq!(storage::objects(&objects).len(), 1);
        let _ = std::fs::remove_dir_all(pieces.parent().unwrap());
    }

    /// Ordonnée, en pixels, du milieu d'une ligne de texte.
    fn line_height(line: usize) -> f32 {
        (0..2000_u16)
            .map(f32::from)
            .filter(|&y| hud::line_at(y) == line)
            .nth(5)
            .expect("ligne à l'écran")
    }

    #[test]
    fn a_saved_object_is_reopened_and_a_taken_name_is_confirmed() {
        let (pieces, objects) = folders("rouvrir");
        let mut atelier = Atelier::new(pieces.clone(), objects.clone());
        press(&mut atelier, &[KeyCode::KeyI, KeyCode::KeyD]);
        name(&mut atelier, "paire");
        let mut atelier = Atelier::new(pieces.clone(), objects.clone());
        press(&mut atelier, &[KeyCode::Digit2, KeyCode::KeyO]);
        let (_, start) = atelier.lines();
        atelier.point((50.0, f64::from(line_height(start.unwrap()))), atelier.size);
        atelier.press(MouseButton::Left);
        assert_eq!(atelier.design.parts.len(), 2, "{}", atelier.note);
        // Rouvert, il se réenregistre sous son nom sans rien demander.
        press(&mut atelier, &[KeyCode::Enter, KeyCode::Enter]);
        assert!(atelier.take_saved().is_some());
        assert_eq!(storage::objects(&objects).len(), 1);
        // Un autre assemblage du même nom ne le remplace qu'à la seconde demande.
        let mut atelier = Atelier::new(pieces.clone(), objects.clone());
        press(&mut atelier, &[KeyCode::KeyI]);
        name(&mut atelier, "paire");
        assert!(atelier.take_saved().is_none());
        press(&mut atelier, &[KeyCode::Enter]);
        assert_eq!(atelier.take_saved().expect("remplacé").len(), 1);
        assert_eq!(storage::objects(&objects).len(), 1);
        let _ = std::fs::remove_dir_all(pieces.parent().unwrap());
    }

    #[test]
    fn the_lathe_refuses_what_cannot_be_turned() {
        let (pieces, objects) = folders("tour");
        let mut atelier = Atelier::new(pieces, objects);
        press(&mut atelier, &[KeyCode::KeyP]);
        // Jusqu'au champ de l'alésage, le dernier : bien trop grand, il est refusé.
        press(&mut atelier, &[KeyCode::ArrowUp]);
        let wide = HashSet::from([KeyCode::ShiftLeft]);
        atelier.key(KeyCode::ArrowRight, None, &wide);
        assert_eq!(atelier.turned().unwrap().bore, 0);
        assert!(!atelier.note.is_empty());
        press(&mut atelier, &[KeyCode::ArrowRight]);
        assert_eq!(atelier.turned().unwrap().bore, 10);
        assert!(atelier.picture().bodies.len() > 1);
    }

    #[test]
    fn the_wheel_and_the_keys_move_only_what_is_selected() {
        let (pieces, objects) = folders("gestes");
        let mut atelier = Atelier::new(pieces, objects);
        press(&mut atelier, &[KeyCode::KeyI, KeyCode::KeyD]);
        let before: Vec<DVec3> = atelier.design.parts.iter().map(|p| p.position).collect();
        press(&mut atelier, &[KeyCode::Space]);
        let after: Vec<DVec3> = atelier.design.parts.iter().map(|p| p.position).collect();
        assert_eq!(after[0], before[0]);
        assert!((after[1] - before[1] - DVec3::Z * 0.01).length() <= 1e-12);
        assert_eq!(
            atelier.key(KeyCode::Escape, None, &HashSet::new()),
            Exit::Stay
        );
        assert_eq!(
            atelier.key(KeyCode::Escape, None, &HashSet::new()),
            Exit::Leave
        );
    }
}
