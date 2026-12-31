//! L'inventaire d'objets : ce qu'on pose d'un bloc, d'une table à une machine à vapeur.
//!
//! Un objet n'est qu'une liste de poses, de trous, de moteurs et de remplissages, dans le
//! format des scénarios ([`Op`]). Rien n'y dit ce qu'il fait : cela vient des lois du moteur,
//! une fois ses pièces posées. Les objets fournis et ceux du joueur suivent le même chemin.

mod electric;

#[cfg(test)]
pub(crate) use electric::faraday;
pub use electric::{coil, tube, wheel};

use std::f64::consts::{FRAC_PI_2, TAU};
use std::sync::Arc;

use engine_core::{DQuat, DVec3};
use physics_structures::{Fixing, Material};

use crate::build::{Brush, Form};
use crate::scene::{Drawn, Visual};
use crate::storage::{Fixings, Op};

const HEADER: &str = "SPAGE OBJET 1";
/// Pièces au plus dans un objet.
pub const MOST: usize = 200;
/// Longueur d'un nom, en caractères.
pub const LONGEST: usize = 24;

/// Un objet. Dans ses actions, un « rang » est le numéro de la pièce dans l'objet, et les
/// places sont données depuis le milieu de sa base.
#[derive(Debug, Clone)]
pub struct Gadget {
    pub name: String,
    pub ops: Vec<Op>,
    /// Contraintes de l'atelier : elles ne servent qu'à le rouvrir.
    pub mates: Vec<Mate>,
    /// Il ne peut rien enfermer : inutile de chercher des volumes clos autour de ses pièces.
    pub open: bool,
}

/// Une contrainte entre deux pièces : la première suit la seconde.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Mate {
    pub child: usize,
    pub parent: usize,
    /// Deux axes alignés ; sinon deux faces plaquées.
    pub axis: bool,
    /// Un point de la face ou de l'axe, et sa direction.
    pub point: DVec3,
    pub way: DVec3,
}

const MATE: &str = "contrainte\t";

impl Mate {
    fn text(&self) -> String {
        let kind = if self.axis { "axe" } else { "face" };
        let [p, w] = [self.point, self.way];
        format!(
            "{MATE}{}\t{}\t{kind}\t{:?}\t{:?}\t{:?}\t{:?}\t{:?}\t{:?}",
            self.child, self.parent, p.x, p.y, p.z, w.x, w.y, w.z
        )
    }

    fn parse(text: &str) -> Option<Self> {
        let mut fields = text.split('\t');
        let child = fields.next()?.parse().ok()?;
        let parent = fields.next()?.parse().ok()?;
        let axis = match fields.next()? {
            "axe" => true,
            "face" => false,
            _ => return None,
        };
        let mut values = [0.0_f64; 6];
        for value in &mut values {
            *value = fields
                .next()?
                .parse()
                .ok()
                .filter(|v: &f64| v.is_finite())?;
        }
        let [px, py, pz, wx, wy, wz] = values;
        fields.next().is_none().then_some(Self {
            child,
            parent,
            axis,
            point: DVec3::new(px, py, pz),
            way: DVec3::new(wx, wy, wz),
        })
    }
}

/// Le texte réduit à ce que la police sait écrire dans un nom.
pub fn clean(text: &str) -> String {
    text.to_uppercase()
        .chars()
        .map(|c| match c {
            'À' | 'Â' | 'Ä' => 'A',
            'É' | 'È' | 'Ê' | 'Ë' => 'E',
            'Î' | 'Ï' => 'I',
            'Ô' | 'Ö' => 'O',
            'Ù' | 'Û' | 'Ü' => 'U',
            'Ç' => 'C',
            '_' | '\'' => ' ',
            c => c,
        })
        .filter(|c| c.is_ascii_uppercase() || c.is_ascii_digit() || " -".contains(*c))
        .take(LONGEST)
        .collect()
}

impl Gadget {
    /// Nombre de pièces.
    pub fn len(&self) -> usize {
        (self.ops.iter())
            .filter(|op| matches!(op, Op::Place { .. }))
            .count()
    }

    pub fn text(&self) -> String {
        let mut text = format!("{HEADER}\nnom\t{}\n", self.name);
        for op in &self.ops {
            text += &op.line();
        }
        for mate in &self.mates {
            text += &mate.text();
            text.push('\n');
        }
        text
    }

    pub fn parse(text: &str) -> Result<Self, String> {
        let mut lines = text.lines().filter(|line| !line.is_empty());
        if lines.next() != Some(HEADER) {
            return Err("ce n'est pas un objet SPAGE".into());
        }
        let name = lines.next().and_then(|line| line.strip_prefix("nom\t"));
        let name = clean(name.ok_or("objet sans nom")?);
        let mut ops = Vec::new();
        let mut count = 0;
        let mut mates = Vec::new();
        for line in lines {
            if let Some(mate) = line.strip_prefix(MATE) {
                let mate = Mate::parse(mate)
                    .filter(|m| m.child < count && m.parent < count && m.child != m.parent);
                mates.push(mate.ok_or_else(|| format!("contrainte illisible : {line}"))?);
                continue;
            }
            let op = Op::parse(line)?;
            // Une action ne peut citer que des pièces déjà posées.
            let known = |rank: &usize| *rank < count;
            let fine = match &op {
                Op::Place { fixings, .. } => (fixings.others.iter())
                    .filter_map(|(support, _)| support.as_ref())
                    .all(known),
                Op::Drill { rank, .. } | Op::Motor(rank) => known(rank),
                Op::Engine(floor, shaft) => known(floor) && known(shaft),
                Op::Fill(..) => true,
                Op::Remove(_) | Op::Ball { .. } | Op::Torch(..) | Op::Burst(_) => false,
            };
            count += usize::from(matches!(op, Op::Place { .. }));
            if !fine || count > MOST {
                return Err(format!("ligne interdite dans un objet : {line}"));
            }
            ops.push(op);
        }
        if name.trim().is_empty() || count == 0 {
            return Err("objet vide ou sans nom".into());
        }
        Ok(Self {
            name,
            ops,
            mates,
            open: false,
        })
    }

    /// Ses pièces là où elles seraient posées, sans leurs trous.
    pub fn drawn(&self, at: DVec3, yaw: f64) -> Vec<Drawn> {
        let turn = DQuat::from_rotation_z(yaw);
        (self.ops.iter())
            .filter_map(|op| {
                let Op::Place {
                    brush, position, ..
                } = op
                else {
                    return None;
                };
                let model = brush.model().ok()?;
                Some(Drawn {
                    position: at + turn * *position,
                    orientation: turn * brush.orientation(),
                    visual: Visual {
                        mesh: model.mesh,
                        scale: model.scale,
                        color: brush.material.color,
                        opacity: 1.0,
                        material: Some(brush.material),
                    },
                })
            })
            .collect()
    }
}

/// Un objet fourni.
pub struct Entry {
    pub family: &'static str,
    pub about: &'static str,
    pub gadget: Arc<Gadget>,
}

/// Les objets fournis, du plus simple au plus complexe.
pub fn catalog() -> Vec<Entry> {
    let entry = |family, about, gadget| Entry {
        family,
        about,
        gadget: Arc::new(gadget),
    };
    vec![
        entry("MOBILIER", "UN PLATEAU ET QUATRE PIEDS BOULONNES", table()),
        entry("MOBILIER", "UNE ASSISE ET UN DOSSIER EN PIN", chair()),
        entry("MOBILIER", "CINQ PLANCHES ENTRE DEUX MONTANTS", shelf()),
        entry("BATIMENT", "SIX MARCHES DE BETON", stairs()),
        entry("BATIMENT", "ELLE TOURNE SUR DEUX PIVOTS: POUSSE LA", door()),
        entry("MECANISMES", "QUATRE ROUES SUR DEUX ESSIEUX LIBRES", cart()),
        entry(
            "MECANISMES",
            "UN VOLANT SUR DEUX PALIERS   (U: MOTEUR)",
            flywheel(),
        ),
        entry("MECANISMES", "12 DENTS EN ENTRAINENT 24", gears().0),
        entry("MECANISMES", "LE POUSSOIR MONTE ET DESCEND", cam().0),
        entry("MECANISMES", "UN PETIT POIDS EN LEVE UN GROS", lever().0),
        entry(
            "ELECTRICITE",
            "RETIRE LA BARRE POSEE DESSUS: ETINCELLE",
            coil().0,
        ),
        entry(
            "ELECTRICITE",
            "RETIRE LA LATTE: LE CUIVRE FREINE L AIMANT",
            tube().0,
        ),
        entry(
            "ELECTRICITE",
            "LE COURANT FAIT TOURNER LE DISQUE",
            wheel().0,
        ),
        entry(
            "MACHINES",
            "CHAUFFE LE FOND AVEC K: L AIR LEVE LE PISTON",
            piston(0.0),
        ),
        entry(
            "MACHINES",
            "CHAUFFE LE FOND AVEC K: UN POIDS LIMITE LA PRESSION",
            boiler().0,
        ),
        entry(
            "MACHINES",
            "BRULEUR ET DEMARREUR COMPRIS   (FLECHES: BRULEUR)",
            engine(),
        ),
        entry(
            "MACHINES",
            "CHAUDIERE, CLAPETS ET CAMES: ATTENDS LA PRESSION",
            valve_engine(),
        ),
    ]
}

/// Comment tient une pièce.
#[derive(Clone, Copy)]
enum Hold<'a> {
    Free,
    /// Scellée au sol, ou fixée à ce qui porte l'objet.
    Ground,
    /// Fixée à ces pièces seulement, au plus solide ; libre contre les autres.
    To(&'a [usize]),
}

/// Forme, matière, centre, dimensions et angles.
type Made<'a> = (Form, &'a str, [f64; 3], [f64; 3], DVec3);

/// Axe le long de `y`.
const ACROSS: DVec3 = DVec3::new(FRAC_PI_2, 0.0, 0.0);
const FLAT: DVec3 = DVec3::ZERO;
const STEEL: &str = "ACIER";
const BRONZE: &str = "BRONZE HUILE";
const PINE: &str = "PIN";

/// Ce qui assemble un objet, pièce par pièce.
#[derive(Default)]
struct Kit {
    ops: Vec<Op>,
    count: usize,
}

impl Kit {
    fn fit(&mut self, made: Made<'_>, hold: Hold<'_>) -> usize {
        let (form, name, center, size, angles) = made;
        let others = match hold {
            Hold::Free => Vec::new(),
            Hold::Ground => vec![(None, Fixing::Anchor)],
            Hold::To(parts) => (parts.iter())
                .map(|&part| (Some(part), Fixing::Weld))
                .collect(),
        };
        self.ops.push(Op::Place {
            brush: Brush {
                form,
                size: DVec3::from_array(size),
                material: Material::named(name).expect("matériau de la table"),
                angles,
                snap: false,
                ..Brush::default()
            },
            position: DVec3::from_array(center),
            fixings: Fixings {
                common: Fixing::Resting,
                others,
            },
        });
        self.count += 1;
        self.count - 1
    }

    fn block(&mut self, name: &str, center: [f64; 3], size: [f64; 3], hold: Hold<'_>) -> usize {
        self.fit((Form::Block, name, center, size, FLAT), hold)
    }

    /// Cylindre d'axe `y`.
    fn rod(&mut self, name: &str, center: [f64; 3], [wide, long]: [f64; 2], hold: Hold) -> usize {
        self.fit(
            (Form::Cylinder, name, center, [wide, wide, long], ACROSS),
            hold,
        )
    }

    /// Perce un trou d'axe `y`, ou vertical.
    fn ream(&mut self, part: usize, center: [f64; 3], [wide, deep]: [f64; 2], upright: bool) {
        self.ops.push(Op::Drill {
            brush: Brush {
                form: Form::Cylinder,
                size: DVec3::new(wide, wide, deep),
                snap: false,
                ..Brush::default()
            },
            rank: part,
            position: DVec3::from_array(center),
            turn: if upright {
                DQuat::IDENTITY
            } else {
                DQuat::from_rotation_x(FRAC_PI_2)
            },
        });
    }

    /// Un axe fixé à un panneau dont la face est en `y = 0`, et son écrou.
    fn stub(&mut self, panel: usize, [x, z]: [f64; 2], wide: f64, long: f64) {
        let bar = [x, -0.5 * long, z];
        let bar = self.rod(BRONZE, bar, [wide, long], Hold::To(&[panel]));
        let cap = [x, -long - 0.01, z];
        self.rod(STEEL, cap, [wide + 0.05, 0.02], Hold::To(&[bar]));
    }

    /// Un panneau debout sur son socle, sa face en `y = 0` ; rend le socle et le panneau.
    fn panel(&mut self, wide: f64, high: f64) -> [usize; 2] {
        let foot = self.block(STEEL, [0.0, 0.05, 0.025], [wide, 1.0, 0.05], Hold::Ground);
        let center = [0.0, 0.05, 0.05 + 0.5 * high];
        let panel = self.block(STEEL, center, [wide, 0.1, high], Hold::To(&[foot]));
        [foot, panel]
    }

    fn done(self, name: &str, open: bool) -> Gadget {
        Gadget {
            name: name.into(),
            ops: self.ops,
            mates: Vec::new(),
            open,
        }
    }
}

fn table() -> Gadget {
    let mut kit = Kit::default();
    let mut legs = Vec::new();
    for x in [-0.54, 0.54] {
        for y in [-0.29, 0.29] {
            legs.push(kit.block(PINE, [x, y, 0.35], [0.08, 0.08, 0.7], Hold::Free));
        }
    }
    kit.block(PINE, [0.0, 0.0, 0.725], [1.2, 0.7, 0.05], Hold::To(&legs));
    kit.done("TABLE", true)
}

fn chair() -> Gadget {
    let mut kit = Kit::default();
    let mut legs = Vec::new();
    for x in [-0.19, 0.19] {
        for y in [-0.19, 0.19] {
            legs.push(kit.block(PINE, [x, y, 0.215], [0.05, 0.05, 0.43], Hold::Free));
        }
    }
    let seat = kit.block(PINE, [0.0, 0.0, 0.45], [0.44, 0.44, 0.04], Hold::To(&legs));
    let mut posts = Vec::new();
    for x in [-0.19, 0.19] {
        posts.push(kit.block(
            PINE,
            [x, 0.195, 0.695],
            [0.05, 0.05, 0.45],
            Hold::To(&[seat]),
        ));
    }
    kit.block(
        PINE,
        [0.0, 0.155, 0.82],
        [0.44, 0.03, 0.2],
        Hold::To(&posts),
    );
    kit.done("CHAISE", true)
}

fn shelf() -> Gadget {
    let mut kit = Kit::default();
    let sides =
        [-0.465, 0.465].map(|x| kit.block(PINE, [x, 0.0, 0.9], [0.03, 0.3, 1.8], Hold::Free));
    let mut all = sides.to_vec();
    for k in 0..5 {
        let z = 0.115 + 0.4 * f64::from(k);
        all.push(kit.block(PINE, [0.0, 0.0, z], [0.9, 0.3, 0.03], Hold::To(&sides)));
    }
    kit.block(PINE, [0.0, 0.16, 0.9], [0.96, 0.02, 1.8], Hold::To(&all));
    kit.done("ETAGERE", true)
}

fn stairs() -> Gadget {
    let mut kit = Kit::default();
    let mut last = Vec::new();
    for k in 0..6 {
        let high = 0.18 * f64::from(k + 1);
        let center = [0.0, 0.28 * (f64::from(k) - 2.5), 0.5 * high];
        last = vec![kit.block("BETON", center, [1.0, 0.28, high], Hold::To(&last))];
    }
    kit.done("ESCALIER", true)
}

/// La porte tourne sur deux tourillons de bronze, l'un dans le seuil, l'autre dans le linteau.
fn door() -> Gadget {
    use Hold::{Free, Ground, To};
    const HINGE: f64 = -0.45;
    const SILL: f64 = 0.1;
    let mut kit = Kit::default();
    let sill = [0.0, 0.0, 0.5 * SILL];
    let sill = kit.block("CHENE", sill, [1.48, 0.6, SILL], Ground);
    kit.ream(sill, [HINGE, 0.0, SILL - 0.025], [0.052, 0.05], true);
    let posts =
        [-0.66, 0.66].map(|x| kit.block("CHENE", [x, 0.0, 1.1], [0.16, 0.16, 2.0], To(&[sill])));
    let lintel = [0.0, 0.0, 2.18];
    let lintel = kit.block("CHENE", lintel, [1.48, 0.24, 0.16], To(&posts));
    kit.ream(lintel, [HINGE, 0.0, 2.12], [0.052, 0.06], true);
    let bar = [HINGE, 0.0, 1.08];
    let bar = kit.block("ALUMINIUM", bar, [0.06, 0.06, 1.92], Free);
    for (z, high) in [(0.085, 0.07), (2.085, 0.09)] {
        let pin = [HINGE, 0.0, z];
        let pin = (Form::Cylinder, BRONZE, pin, [0.05, 0.05, high], FLAT);
        kit.fit(pin, To(&[bar]));
    }
    let leaf = kit.block(PINE, [0.055, 0.0, 1.08], [0.95, 0.05, 1.9], To(&[bar]));
    for y in [-0.04, 0.04] {
        kit.block(STEEL, [0.45, y, 1.0], [0.12, 0.03, 0.03], To(&[leaf]));
    }
    kit.done("PORTE", true)
}

fn cart() -> Gadget {
    use Hold::{Free, To};
    let mut kit = Kit::default();
    let deck = kit.block(PINE, [0.0, 0.0, 0.33], [1.3, 0.56, 0.06], Free);
    for x in [-0.45, 0.45] {
        for y in [-0.2, 0.2] {
            let bearing = kit.block(BRONZE, [x, y, 0.21], [0.18, 0.12, 0.18], To(&[deck]));
            kit.ream(bearing, [x, y, 0.2], [0.0605, 0.3], false);
        }
        let axle = kit.rod(STEEL, [x, 0.0, 0.2], [0.06, 0.53], Free);
        for y in [-0.295, 0.295] {
            kit.rod("CHENE", [x, y, 0.2], [0.4, 0.06], To(&[axle]));
        }
    }
    kit.done("CHARIOT", true)
}

fn flywheel() -> Gadget {
    use Hold::{Free, Ground, To};
    let mut kit = Kit::default();
    let foot = kit.block(STEEL, [0.0, 0.0, 0.025], [0.6, 0.7, 0.05], Ground);
    for y in [-0.2, 0.2] {
        let post = kit.block(STEEL, [0.0, y, 0.275], [0.2, 0.12, 0.45], To(&[foot]));
        let bearing = kit.block(BRONZE, [0.0, y, 0.6], [0.2, 0.12, 0.2], To(&[post]));
        kit.ream(bearing, [0.0, y, 0.6], [0.0805, 0.3], false);
    }
    let wheel = kit.rod(STEEL, [0.0, 0.0, 0.6], [0.8, 0.06], Free);
    for y in [-0.18, 0.18] {
        kit.rod(STEEL, [0.0, y, 0.6], [0.08, 0.3], To(&[wheel]));
    }
    for x in [-0.27, 0.27] {
        kit.block(BRONZE, [x, -0.04, 0.6], [0.16, 0.02, 0.05], To(&[wheel]));
    }
    kit.done("VOLANT", true)
}

/// Un engrenage, son moteur sur la petite roue ; rend aussi les deux roues.
pub fn gears() -> (Gadget, [usize; 2]) {
    const PITCH: f64 = 0.0125;
    const HIGH: f64 = 0.55;
    let mut kit = Kit::default();
    let [_, panel] = kit.panel(1.1, 1.0);
    let wheels = [(-0.3, 12_u32, 0.0), (0.15, 24, 0.5)].map(|(x, teeth, shift)| {
        let radius = PITCH * f64::from(teeth);
        let center = [x, -0.045, HIGH];
        let wheel = kit.rod(STEEL, center, [2.0 * radius - 0.06, 0.04], Hold::Free);
        kit.ream(wheel, center, [0.081, 0.1], false);
        for tooth in 0..teeth {
            let angle = TAU * (f64::from(tooth) + shift) / f64::from(teeth);
            let at = radius - 0.0275;
            let center = [x + at * angle.cos(), -0.085, HIGH + at * angle.sin()];
            let turn = DVec3::new(0.0, -angle, 0.0);
            let tooth = (Form::Block, BRONZE, center, [0.095, 0.04, 0.03], turn);
            kit.fit(tooth, Hold::To(&[wheel]));
        }
        kit.stub(panel, [x, HIGH], 0.08, 0.11);
        wheel
    });
    kit.ops.push(Op::Motor(wheels[0]));
    (kit.done("ENGRENAGE", true), wheels)
}

/// Un disque percé hors de son centre soulève un poussoir ; rend aussi ces deux pièces.
pub fn cam() -> (Gadget, [usize; 2]) {
    use Hold::{Free, To};
    /// Écart du trou au centre.
    const OFF: f64 = 0.06;
    let z = 0.4;
    let mut kit = Kit::default();
    let [_, panel] = kit.panel(0.7, 1.3);
    let cam = kit.rod(BRONZE, [OFF, -0.045, z], [0.36, 0.05], Free);
    kit.ream(cam, [0.0, -0.045, z], [0.081, 0.1], false);
    kit.stub(panel, [0.0, z], 0.08, 0.075);
    // Plus large que l'écart de la came : le dessous du poussoir touche toujours son
    // sommet, et suit donc un sinus.
    let lift = 0.18 + 1e-3;
    let push = [0.0, -0.045, z + lift + 0.3];
    let push = kit.block(STEEL, push, [0.14, 0.05, 0.6], Free);
    for side in [-1.0, 1.0] {
        let rail = [0.0955 * side, -0.036, z + 0.6];
        let rail = kit.block(BRONZE, rail, [0.05, 0.072, 0.4], To(&[panel]));
        let lip = [0.085 * side, -0.082, z + 0.6];
        kit.block(BRONZE, lip, [0.07, 0.02, 0.4], To(&[rail]));
    }
    kit.ops.push(Op::Motor(cam));
    (kit.done("CAME", true), [cam, push])
}

/// Un levier trois fois plus long du côté du petit poids ; rend aussi le levier et sa charge.
pub fn lever() -> (Gadget, [usize; 2]) {
    use Hold::{Free, To};
    let (x, z) = (-0.3, 0.6);
    let mut kit = Kit::default();
    let [foot, panel] = kit.panel(1.5, 0.9);
    let beam = [x + 0.3, -0.18, z];
    let beam = kit.block("ALUMINIUM", beam, [1.3, 0.2, 0.05], Free);
    let pivot = [x, -0.18, z - 0.095];
    let lug = kit.block(BRONZE, pivot, [0.16, 0.2, 0.14], To(&[beam]));
    kit.ream(lug, pivot, [0.081, 0.4], false);
    // Un axe d'acier, qui se soude : il porte cent kilos à 18 cm du panneau.
    kit.rod(STEEL, [x, -0.15, z - 0.095], [0.08, 0.3], To(&[panel]));
    // Deux butées : le levier ne penche que de 8 degrés.
    for (x, high) in [(x + 0.9, z - 0.157), (x - 0.33, z - 0.072)] {
        let stop = [x, -0.18, 0.5 * (0.05 + high)];
        kit.block(STEEL, stop, [0.06, 0.2, high - 0.05], To(&[foot]));
    }
    let mut load = beam;
    for (x, side) in [(x + 0.85, 0.12), (x - 0.22, 0.19)] {
        let center = [x, -0.18, z + 0.0255 + 0.5 * side];
        load = kit.block(STEEL, center, [side; 3], Free);
    }
    (kit.done("LEVIER", true), [beam, load])
}

/// Un puits d'acier à devanture de verre, `water` (m³) d'eau au fond, et un piston de PTFE de
/// 40 cm de côté, avec 0,5 mm de jeu. La pièce 0 est le fond, la 5 le piston.
pub fn piston(water: f64) -> Gadget {
    use Hold::{Free, Ground, To};
    const WIDE: f64 = 0.4;
    const THICK: f64 = 0.05;
    const HIGH: f64 = 1.4;
    const TALL: f64 = 0.2;
    let around = 0.5 * (WIDE + THICK);
    let outer = WIDE + 2.0 * THICK;
    let middle = 0.5 * HIGH + THICK;
    let slider = WIDE - 1e-3;
    let mut kit = Kit::default();
    kit.block(
        STEEL,
        [0.0, 0.0, 0.5 * THICK],
        [outer, outer, THICK],
        Ground,
    );
    kit.block(STEEL, [0.0, around, middle], [outer, THICK, HIGH], To(&[0]));
    for side in [-around, around] {
        kit.block(STEEL, [side, 0.0, middle], [THICK, WIDE, HIGH], To(&[0, 1]));
    }
    kit.block(
        "VERRE",
        [0.0, -around, middle],
        [outer, THICK, HIGH],
        To(&[0, 2, 3]),
    );
    let ptfe = kit.block("PTFE", [0.0, 0.0, 0.5], [slider, slider, TALL], Free);
    debug_assert_eq!(ptfe, 5);
    // La pression porte déjà le piston : il ne tombe pas au départ.
    let density = Material::named("PTFE").map_or(0.0, |m| m.density);
    let over = density * 9.81 * TALL * (slider / WIDE).powi(2);
    let inside = DVec3::new(0.0, 0.0, 0.25);
    kit.ops.push(Op::Fill(inside, [water, over, 293.15]));
    kit.done("CYLINDRE ET PISTON", false)
}

/// Surpression (Pa) à laquelle la soupape de la chaudière s'ouvre.
pub const OPENS: f64 = 30e3;

/// Une chaudière et sa soupape : un poids sur un trou, guidé par quatre cornières. Rend aussi
/// le fond et le poids.
pub fn boiler() -> (Gadget, [usize; 2]) {
    use Hold::{Free, Ground, To};
    /// Côté du poids, et diamètre du trou.
    const LID: f64 = 0.2;
    const HOLE: f64 = 0.12;
    const ROOF: f64 = 0.55;
    let mut kit = Kit::default();
    let floor = kit.block(STEEL, [0.0, 0.0, 0.025], [0.6, 0.6, 0.05], Ground);
    let mut walls = vec![floor];
    for (name, center, size) in [
        (STEEL, [0.0, 0.275, 0.3], [0.6, 0.05, 0.5]),
        (STEEL, [-0.275, 0.0, 0.3], [0.05, 0.5, 0.5]),
        (STEEL, [0.275, 0.0, 0.3], [0.05, 0.5, 0.5]),
        ("VERRE", [0.0, -0.275, 0.3], [0.6, 0.05, 0.5]),
    ] {
        walls.push(kit.block(name, center, size, To(&walls)));
    }
    let roof = [0.0, 0.0, ROOF + 0.025];
    let roof = kit.block(STEEL, roof, [0.6, 0.6, 0.05], To(&walls));
    kit.ream(roof, [0.0, 0.0, ROOF + 0.025], [HOLE, 0.1], true);
    // Le trou est un polygone à 16 côtés autour du cercle.
    let hole = 16.0 * (HOLE * 0.5).powi(2) * (TAU / 32.0).tan();
    let steel = Material::named(STEEL).map_or(1.0, |m| m.density);
    let tall = OPENS * hole / (9.81 * steel * LID * LID);
    let top = ROOF + 0.05;
    let lid = [0.0, 0.0, top + 0.5 * tall];
    let lid = kit.block(STEEL, lid, [LID, LID, tall], Free);
    // À 4 mm du poids : plus près, ils le toucheraient ; il ne doit pas s'y fixer.
    let away = 0.5 * LID + 0.004 + 0.02;
    for [x, y] in [[1.0, 0.0], [-1.0, 0.0], [0.0, 1.0], [0.0, -1.0]] {
        let size = if x == 0.0 {
            [0.1, 0.04, tall + 0.1]
        } else {
            [0.04, 0.1, tall + 0.1]
        };
        let post = [x * away, y * away, top + 0.5 * size[2]];
        kit.block(STEEL, post, size, To(&[roof]));
    }
    let inside = DVec3::new(0.0, 0.0, 0.4);
    // Déjà chaude : il ne faut pas attendre des minutes.
    kit.ops.push(Op::Fill(inside, [0.01, 15e3, 368.15]));
    (kit.done("CHAUDIERE A SOUPAPE", false), [floor, lid])
}

/// La machine à vapeur : un cylindre dont l'eau bout au fond, un piston, une bielle, un
/// vilebrequin et deux volants. La devanture s'arrête à la lumière d'échappement, que le
/// piston découvre en haut de sa course.
pub fn engine() -> Gadget {
    use Hold::{Free, Ground, To};
    /// Hauteur du vilebrequin, longueur de la bielle et rayon de la manivelle.
    const SHAFT: f64 = 1.8;
    const ROD: f64 = 1.03;
    const CRANK: f64 = 0.15;
    /// Bas de la lumière d'échappement et haut du cylindre.
    const PORT: f64 = 0.52;
    const TOP: f64 = 1.45;
    let mut kit = Kit::default();
    let floor = kit.block(STEEL, [0.0, 0.0, 0.025], [0.5, 0.5, 0.05], Ground);
    let mut walls = vec![floor];
    let long = PORT - 0.05;
    for (center, size) in [
        ([-0.225, 0.0, 0.75], [0.05, 0.4, 1.4]),
        ([0.225, 0.0, 0.75], [0.05, 0.4, 1.4]),
        ([0.0, 0.225, 0.75], [0.5, 0.05, 1.4]),
        ([0.0, -0.225, 0.05 + 0.5 * long], [0.5, 0.05, long]),
        // En retrait de 1 cm : la vapeur sort par les côtés.
        ([0.0, -0.235, 0.5 * (TOP + PORT)], [0.5, 0.05, TOP - PORT]),
    ] {
        walls.push(kit.block(STEEL, center, size, To(&walls)));
    }
    for side in [-1.0, 1.0] {
        let y = 0.45 * side;
        let foot = kit.block(STEEL, [0.0, 1.2 * y, 0.025], [1.4, 0.5, 0.05], Ground);
        let post = kit.block(STEEL, [0.0, y, 0.825], [0.4, 0.3, 1.55], To(&[foot]));
        let bearing = kit.block(BRONZE, [0.0, y, SHAFT], [0.4, 0.3, 0.4], To(&[post]));
        kit.ream(bearing, [0.0, y, SHAFT], [0.1005, 0.4], false);
    }
    let top = SHAFT + CRANK;
    let low = top - ROD;
    let slider = kit.block("PTFE", [0.0, 0.0, low - 0.21], [0.399, 0.399, 0.2], Free);
    let cheeks = [-0.075, 0.075].map(|y| {
        let center = [0.0, y, low - 0.03];
        kit.block(STEEL, center, [0.1, 0.05, 0.16], To(&[slider]))
    });
    let middle = [0.0, 0.0, 0.5 * (top + low)];
    let rod = kit.block(BRONZE, middle, [0.18, 0.09, ROD + 0.18], Free);
    kit.ream(rod, [0.0, 0.0, top], [0.0805, 0.2], false);
    kit.ream(rod, [0.0, 0.0, low], [0.0805, 0.2], false);
    let mut discs = Vec::new();
    let mut shaft = floor;
    for side in [-1.0, 1.0] {
        let disc = kit.rod(STEEL, [0.0, 0.075 * side, SHAFT], [0.44, 0.05], Free);
        discs.push(disc);
        shaft = kit.rod(STEEL, [0.0, 0.38 * side, SHAFT], [0.1, 0.56], To(&[disc]));
        let wheel = kit.rod(STEEL, [0.0, 0.68 * side, SHAFT], [0.9, 0.04], To(&[shaft]));
        // Deux repères opposés, pour voir le volant tourner sans le déséquilibrer.
        for way in [-1.0, 1.0] {
            let mark = [0.3 * way, 0.71 * side, SHAFT];
            kit.block(BRONZE, mark, [0.2, 0.02, 0.06], To(&[wheel]));
        }
    }
    kit.rod(STEEL, [0.0, 0.0, top], [0.08, 0.1], To(&discs));
    kit.rod(STEEL, [0.0, 0.0, low], [0.08, 0.1], To(&cheeks));
    let inside = DVec3::new(0.0, 0.0, 0.2);
    kit.ops.push(Op::Fill(inside, [0.004, 4000.0, 372.0]));
    kit.ops.push(Op::Engine(floor, shaft));
    kit.done("MACHINE A VAPEUR", false)
}

/// La machine à soupapes : la chaudière à part, au-dessus d'un cylindre ouvert vers le bas.
/// Deux cames de l'arbre soulèvent chacune un clapet par une tige : l'admission pendant la
/// descente du piston, l'échappement pendant sa remontée.
pub fn valve_engine() -> Gadget {
    use Hold::{Free, Ground, To};
    /// Hauteur du vilebrequin, longueur de la bielle et rayon de la manivelle.
    const SHAFT: f64 = 0.5;
    const ROD: f64 = 0.7;
    const CRANK: f64 = 0.15;
    /// Dessus du piston en haut de sa course, plafond et bas du cylindre, haut de la lumière.
    const HEAD: f64 = SHAFT + CRANK + ROD + 0.31;
    const ROOF: f64 = HEAD + 0.08;
    const PORT: f64 = HEAD - 0.25;
    const LOW: f64 = HEAD - 0.52;
    /// Le conduit d'admission dépasse de l'eau de la chaudière.
    const PIPE: f64 = 0.15;
    const HOLE: f64 = 0.09;
    /// Rayon des cames, et distance de leur centre à l'axe.
    const CAM: f64 = 0.13;
    const OFF: f64 = 0.07;
    /// Distance des cames et de leurs tiges au milieu.
    const SIDE: f64 = 0.3;
    /// Isolant : l'acier froid condenserait la vapeur.
    const OAK: &str = "CHENE";
    /// Autolubrifiant : à sec, la bielle et les cames mangeraient tout le travail.
    const OILED: &str = "BRONZE HUILE";
    let mut kit = Kit::default();
    let mut walls = Vec::new();
    let mut columns = Vec::new();
    for side in [-1.0, 1.0] {
        let foot = [0.34 * side, 0.0, 0.025];
        let foot = kit.block(STEEL, foot, [0.55, 0.55, 0.05], Ground);
        let column = [0.33 * side, 0.0, 0.5 * (ROOF + 0.05)];
        let column = kit.block(STEEL, column, [0.1, 0.4, ROOF - 0.05], To(&[foot]));
        columns.push(column);
        let wall = [0.24 * side, 0.0, 0.5 * (ROOF + LOW)];
        walls.push(kit.block(OAK, wall, [0.08, 0.4, ROOF - LOW], To(&[column])));
    }
    let back = [0.0, 0.225, 0.5 * (ROOF + LOW)];
    let back = kit.block(OAK, back, [0.5, 0.05, ROOF - LOW], To(&walls));
    let front = [0.0, -0.225, 0.5 * (ROOF + PORT)];
    let front = kit.block(OAK, front, [0.5, 0.05, ROOF - PORT], To(&walls));
    // Une fente entre deux rails : la vapeur et l'eau sortent, le piston reste guidé.
    for side in [-1.0, 1.0] {
        let rail = [0.15 * side, -0.225, 0.5 * (PORT + LOW)];
        kit.block(OAK, rail, [0.2, 0.05, PORT - LOW], To(&[front]));
    }
    walls.extend([back, front]);
    // Le plafond du cylindre est le fond de la chaudière.
    let base = ROOF + 0.05;
    let floor = [0.0, -0.125, ROOF + 0.025];
    let floor = kit.block(
        STEEL,
        floor,
        [0.9, 0.75, 0.05],
        To(&[walls.clone(), columns].concat()),
    );
    let pipe = [0.0, -0.1375, base + 0.5 * PIPE];
    let pipe = kit.block(OAK, pipe, [0.24, 0.225, PIPE], To(&[floor]));
    let tube = [0.0, -SIDE, base + 0.5 * PIPE - 0.01];
    let tube = kit.block(BRONZE, tube, [0.1, 0.1, PIPE - 0.02], To(&[floor]));
    for (part, y, wide) in [
        (floor, -0.15, HOLE),
        (floor, 0.155, HOLE),
        (floor, -SIDE, 0.06),
        (pipe, -0.15, HOLE),
        (tube, -SIDE, 0.042),
    ] {
        kit.ream(part, [0.0, y, base], [wide, 0.5], true);
    }
    let mut boiler = vec![floor];
    for (name, center, size) in [
        (OAK, [0.0, 0.0], [0.9, 0.05]),
        (OAK, [-0.425, -0.2375], [0.05, 0.425]),
        (OAK, [0.425, -0.2375], [0.05, 0.425]),
        ("VERRE", [0.0, -0.475], [0.9, 0.05]),
    ] {
        let center = [center[0], center[1], base + 0.2];
        boiler.push(kit.block(name, center, [size[0], size[1], 0.4], To(&boiler)));
    }
    // Des entretoises tiennent le toit : la colle de la vitre n'y suffirait pas.
    for side in [-1.0, 1.0] {
        let stay = [0.3 * side, -0.38, base + 0.2];
        boiler.push(kit.block(OAK, stay, [0.1, 0.1, 0.4], To(&[floor])));
    }
    // Les clapets : une plaque sur le trou, une languette que la tige soulève, des butées.
    let valve = |kit: &mut Kit, on: usize, way: f64, z: f64, thick: f64, near: f64| {
        let y = |far: f64| way * (near + far);
        let plate = [0.0, y(0.0775), z + 0.5 * thick];
        let plate = kit.block(STEEL, plate, [0.16, 0.155, thick], Free);
        let reach = 0.33 - near - 0.155;
        let tongue = [
            0.0,
            way * (0.33 - 0.5 * reach),
            z + 0.02 + 0.5 * (thick - 0.02),
        ];
        kit.block(STEEL, tongue, [0.06, reach, thick - 0.02], To(&[plate]));
        for side in [-1.0, 1.0] {
            let guard = [0.102 * side, y(0.03), z + 0.04];
            kit.block(STEEL, guard, [0.036, 0.04, 0.08], To(&[on]));
            let stop = [0.05 * side, way * 0.22, z + 0.04];
            kit.block(STEEL, stop, [0.03, 0.03, 0.08], To(&[on]));
        }
        (plate, z + 0.02)
    };
    let seat = base + PIPE;
    let (_, inlet) = valve(&mut kit, pipe, -1.0, seat, 0.05, 0.04);
    let (lid, outlet) = valve(&mut kit, floor, 1.0, base, 0.05, 0.045);
    // Son poids le tient fermé contre la pression du cylindre, à l'avant : il doit basculer.
    kit.block(
        STEEL,
        [0.0, 0.155, base + 0.1],
        [0.16, 0.09, 0.1],
        To(&[lid]),
    );
    let top = [0.0, -0.2375, base + 0.425];
    let top = kit.block(OAK, top, [0.9, 0.525, 0.05], To(&boiler));
    // La soupape de sûreté : un poids que la vapeur soulève vers 0,75 bar.
    kit.ream(top, [-0.2, -0.2, base + 0.425], [0.08, 0.2], true);
    let weight = [-0.2, -0.2, base + 0.45 + 0.085];
    kit.block(STEEL, weight, [0.17, 0.17, 0.17], Free);
    for (x, y) in [(-0.105, 0.0), (0.105, 0.0), (0.0, -0.105), (0.0, 0.105)] {
        let guard = [x - 0.2, y - 0.2, base + 0.45 + 0.06];
        kit.block(STEEL, guard, [0.03, 0.03, 0.12], To(&[top]));
    }
    // Le piston, la bielle et le vilebrequin, en bas de course : les deux clapets sont fermés.
    let low = SHAFT - CRANK;
    let high = low + ROD;
    let slider = kit.block("PTFE", [0.0, 0.0, high + 0.21], [0.398, 0.398, 0.2], Free);
    let cheeks = [-0.075, 0.075].map(|y| {
        kit.block(
            STEEL,
            [0.0, y, high + 0.03],
            [0.1, 0.05, 0.16],
            To(&[slider]),
        )
    });
    let rod = kit.block(
        OILED,
        [0.0, 0.0, 0.5 * (high + low)],
        [0.18, 0.09, ROD + 0.18],
        Free,
    );
    for z in [low, high] {
        kit.ream(rod, [0.0, 0.0, z], [0.081, 0.2], false);
    }
    let mut discs = Vec::new();
    let mut shaft = floor;
    for side in [-1.0, 1.0] {
        let y = 0.55 * side;
        let foot = kit.block(STEEL, [0.0, 1.25 * y, 0.025], [1.4, 0.6, 0.05], Ground);
        let post = [0.0, y, 0.5 * (SHAFT - 0.15)];
        let post = kit.block(STEEL, post, [0.4, 0.3, SHAFT - 0.25], To(&[foot]));
        let bearing = kit.block("PTFE", [0.0, y, SHAFT], [0.4, 0.3, 0.4], To(&[post]));
        kit.ream(bearing, [0.0, y, SHAFT], [0.101, 0.4], false);
        let disc = kit.rod(STEEL, [0.0, 0.075 * side, SHAFT], [0.44, 0.05], Free);
        discs.push(disc);
        let inner = kit.rod(STEEL, [0.0, 0.19 * side, SHAFT], [0.1, 0.18], To(&[disc]));
        // Milieu de la levée et moitié de sa durée, en degrés depuis le bas de la course.
        let (middle, half, lifted) = if side > 0.0 {
            (80.0_f64, 75.0_f64, outlet)
        } else {
            (246.0, 69.0, inlet)
        };
        let (sin, cos) = middle.to_radians().sin_cos();
        let cam = [OFF * sin, SIDE * side, SHAFT + OFF * cos];
        let cam = kit.rod(STEEL, cam, [2.0 * CAM, 0.04], To(&[inner]));
        shaft = kit.rod(STEEL, [0.0, 0.525 * side, SHAFT], [0.1, 0.41], To(&[cam]));
        let wheel = kit.rod(STEEL, [0.0, 0.75 * side, SHAFT], [0.88, 0.04], To(&[shaft]));
        // Contrepoids du piston et de la bielle, à l'opposé du maneton.
        let weight = [0.0, 0.825 * side, SHAFT + 0.33];
        kit.block(BRONZE, weight, [0.32, 0.11, 0.14], To(&[wheel]));
        // Le poussoir : un pied plat sur la came, et sa tige dans ses guides. Il tourne sur
        // lui-même : seul un pied rond ne vient jamais accrocher le palier.
        let under = SHAFT + OFF * cos + CAM;
        let sole = [0.0, SIDE * side, under + 0.015];
        let sole = kit.fit(
            (Form::Cylinder, OILED, sole, [0.17, 0.17, 0.03], FLAT),
            Free,
        );
        let long = lifted - OFF * (half.to_radians().cos() - cos) - under - 0.03;
        let stem = [0.0, SIDE * side, under + 0.03 + 0.5 * long];
        kit.fit(
            (Form::Cylinder, OILED, stem, [0.04, 0.04, long], FLAT),
            To(&[sole]),
        );
        let (wall, heights) = if side > 0.0 {
            (back, vec![LOW + 0.05, ROOF - 0.05])
        } else {
            (front, vec![PORT + 0.05])
        };
        for z in heights {
            let guide = kit.block(BRONZE, [0.0, SIDE * side, z], [0.1, 0.1, 0.08], To(&[wall]));
            kit.ream(guide, [0.0, SIDE * side, z], [0.042, 0.2], true);
        }
    }
    kit.rod(STEEL, [0.0, 0.0, low], [0.08, 0.1], To(&discs));
    kit.rod(STEEL, [0.0, 0.0, high], [0.08, 0.1], To(&cheeks));
    let inside = DVec3::new(0.2, -0.4, base + 0.3);
    kit.ops.push(Op::Fill(inside, [0.01, 0.0, 371.0]));
    kit.ops.push(Op::Engine(floor, shaft));
    kit.done("MACHINE A SOUPAPES", false)
}
