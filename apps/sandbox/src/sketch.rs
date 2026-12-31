//! L'atelier de dessin : un tableau par face de la forme sur mesure, et les
//! outils pour y tracer des contours et des trous.

use std::f64::consts::{PI, TAU};

use engine_core::{DVec2, DVec3};
use winit::keyboard::KeyCode;

use crate::build::{Brush, Form, metres};
use crate::hud::Quad;
use crate::outline::{
    CASE, CELL, CELLS, Cut, Face, MOST, MOST_CUTS, Node, Outline, Plan, SPAN, away, extent, simple,
    tidy,
};
use crate::sizes::{Answer, typed};

/// Pas de la souris avec le pas fin, en unités du dessin.
const FINE: u16 = CASE / 10;
/// Écart toléré entre un trait au stylo et les segments qui le remplacent.
const PEN: f64 = 12.0;
/// Angle entre deux segments d'une courbe. Dans un trou, chaque segment ajoute un
/// morceau à l'objet, dont le nombre est limité.
const ROUND: f64 = TAU / 16.0;
const ROUND_HOLE: f64 = TAU / 8.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Tool {
    Points,
    Arc,
    Pen,
    Circle,
    Rectangle,
}

impl Tool {
    pub const ALL: [Self; 5] = [
        Self::Points,
        Self::Arc,
        Self::Pen,
        Self::Circle,
        Self::Rectangle,
    ];

    fn name(self) -> &'static str {
        match self {
            Self::Points => "POINTS",
            Self::Arc => "ARC",
            Self::Pen => "STYLO",
            Self::Circle => "CERCLE",
            Self::Rectangle => "RECTANGLE",
        }
    }

    fn hint(self) -> &'static str {
        match self {
            Self::Points => "CLIC: AJOUTER OU RETIRER UN POINT, GLISSER: LE DEPLACER",
            Self::Arc => "GLISSER UN COTE POUR LE COURBER",
            Self::Pen => "GARDER LE CLIC ET DESSINER, LE TRAIT SE FERME SEUL",
            Self::Circle => "GLISSER DU CENTRE VERS LE BORD",
            Self::Rectangle => "GLISSER D UN COIN A L AUTRE",
        }
    }
}

/// Ce que l'on dessine sur la face.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Target {
    /// Le tour de la face.
    Edge,
    /// Un trou, par son rang dans [`Plan::cuts`].
    Hole(usize),
    /// Un trou qui n'est pas encore fermé.
    NewHole,
}

/// Geste en cours, bouton enfoncé.
#[derive(Debug, Clone)]
enum Drag {
    /// Point tenu, et s'il a bougé.
    Point(usize, bool),
    /// Côté que l'on courbe.
    Side(usize),
    Pen(Vec<Node>),
    /// Centre d'un cercle ou coin d'un rectangle.
    From(Node),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Field {
    Width,
    Height,
    Left,
    Bottom,
    Depth,
    Thickness,
    Cell,
}

impl Field {
    fn name(self) -> &'static str {
        match self {
            Self::Width => "LARGEUR DU DESSIN",
            Self::Height => "HAUTEUR DU DESSIN",
            Self::Left => "DISTANCE A GAUCHE",
            Self::Bottom => "DISTANCE EN BAS",
            Self::Depth => "PROFONDEUR (0: TRAVERSE)",
            Self::Thickness => "EPAISSEUR DE L OBJET",
            Self::Cell => "COTE D UNE CASE",
        }
    }
}

/// Dimension en cours d'écriture.
struct Entry {
    field: Field,
    text: String,
    /// La prochaine frappe remplace tout.
    fresh: bool,
}

/// Ce que « annuler » rétablit.
#[derive(Clone)]
struct Step {
    plan: Plan,
    draft: Vec<Node>,
    face: usize,
    target: Target,
}

pub struct Drawing {
    now: Step,
    past: Vec<Step>,
    /// Morceaux du solide, ou ce qui l'empêche d'exister.
    solid: Result<Vec<Vec<DVec3>>, &'static str>,
    tool: Tool,
    fine: bool,
    /// Souris sur le tableau : calée sur la grille, puis au plus juste.
    hover: Option<(Node, Node)>,
    drag: Option<Drag>,
    entry: Option<Entry>,
    note: &'static str,
}

/// Place du tableau à l'écran : coin bas gauche en pixels, et pixels par unité.
#[derive(Clone, Copy)]
struct Board {
    left: f32,
    bottom: f32,
    scale: f32,
}

/// Haut du dessin, sous les lignes de texte.
const TOP: f32 = 138.0;
/// Part de la largeur donnée au tableau ; le reste montre l'objet entier.
const SHARE: f32 = 0.62;

impl Board {
    fn new(face: &Face, (width, height): (f32, f32)) -> Self {
        let room = (width * SHARE).min(height - TOP - 10.0).max(60.0) - 24.0;
        let size = face.size.as_vec2();
        let scale = room / size.max_element().max(1.0);
        Self {
            left: 24.0 + (room - size.x * scale) / 2.0,
            bottom: TOP + 12.0 + (room + size.y * scale) / 2.0,
            scale,
        }
    }

    fn pixel(&self, at: DVec2) -> (f32, f32) {
        (
            self.left + at.x as f32 * self.scale,
            self.bottom - at.y as f32 * self.scale,
        )
    }
}

fn flat(n: Node) -> DVec2 {
    DVec2::new(n.0.into(), n.1.into())
}

/// Point du tableau le plus proche.
fn node(at: DVec2, limit: Node) -> Node {
    let round = |v: f64, most: u16| v.round().clamp(0.0, most.into()) as u16;
    (round(at.x, limit.0), round(at.y, limit.1))
}

/// Arc de `a` à `b` passant près de `through`, sans son premier point.
fn arc(a: DVec2, b: DVec2, through: DVec2, step: f64) -> Vec<DVec2> {
    let chord = b - a;
    let side = chord.perp().normalize();
    // Flèche de l'arc ; au plus un demi-cercle, qui ne repasse pas sur le côté.
    let half = chord.length() / 2.0;
    let rise = (through - a).dot(side).clamp(-half, half);
    if rise.abs() < 1.0 {
        return vec![b];
    }
    // Demi-angle au centre : tan(angle / 2) = flèche / demi-corde.
    let angle = 2.0 * (rise.abs() / half).atan();
    let radius = half / angle.sin();
    let center = a + chord / 2.0 + side * (rise - radius * rise.signum());
    // Un nombre pair : le sommet de l'arc reste sous la souris.
    let count = 2 * (angle / step - 1e-9).ceil().max(1.0) as u32;
    let sweep = -2.0 * angle * rise.signum();
    (1..=count)
        .map(|i| {
            if i == count {
                return b;
            }
            let turn = DVec2::from_angle(sweep * f64::from(i) / f64::from(count));
            center + turn.rotate(a - center)
        })
        .collect()
}

/// Trait réduit à ses points utiles (Ramer 1972, Douglas et Peucker 1973, cités de
/// mémoire).
fn lighter(line: &[Node], tolerance: f64) -> Vec<Node> {
    let [first, .., last] = line else {
        return line.to_vec();
    };
    let far = (1..line.len() - 1)
        .map(|i| (i, away(line[i], *first, *last)))
        .max_by(|a, b| a.1.total_cmp(&b.1));
    match far {
        Some((i, distance)) if distance > tolerance => {
            let mut kept = lighter(&line[..=i], tolerance);
            kept.pop();
            kept.extend(lighter(&line[i..], tolerance));
            kept
        }
        _ => vec![*first, *last],
    }
}

/// Contour fermé d'un trait à main levée, avec au plus [`MOST`] points.
fn closed(line: &[Node], hole: bool) -> Vec<Node> {
    let Some(&start) = line.first() else {
        return Vec::new();
    };
    // Coupé au point le plus loin du départ : un trait fermé n'a pas de corde.
    let far = (0..line.len())
        .max_by(|&a, &b| {
            let from = |i: usize| flat(line[i]).distance(flat(start));
            from(a).total_cmp(&from(b))
        })
        .unwrap_or(0);
    let back = [&line[far..], &[start]].concat();
    let most = if hole { MOST / 2 } else { MOST };
    let mut tolerance = PEN;
    loop {
        let mut kept = lighter(&line[..=far], tolerance);
        kept.pop();
        kept.extend(lighter(&back, tolerance));
        kept.pop();
        kept.dedup();
        if kept.len() <= most {
            return kept;
        }
        tolerance *= 1.3;
    }
}

impl Drawing {
    /// Une touche du tableau : terminer et abandonner reviennent à l'appelant.
    pub fn key(&mut self, key: KeyCode) -> Answer {
        match key {
            KeyCode::Enter | KeyCode::NumpadEnter if self.is_typing() => {
                self.close_entry();
            }
            KeyCode::Enter | KeyCode::NumpadEnter => return Answer::Finish,
            KeyCode::Escape if self.is_typing() => self.cancel_entry(),
            KeyCode::Backspace => self.erase(),
            KeyCode::Tab => self.tab(),
            KeyCode::KeyT => self.sizes(),
            _ if self.is_typing() => {
                if let Some(c) = typed(key) {
                    self.write(c);
                }
            }
            KeyCode::KeyN => self.command('N'),
            KeyCode::KeyU => self.command('U'),
            KeyCode::KeyG => self.command('G'),
            KeyCode::KeyF => self.command('F'),
            KeyCode::Escape => return Answer::Cancel,
            _ => {
                let digit = typed(key).and_then(|c| c.to_digit(10));
                let rank = digit.and_then(|d| (d as usize).checked_sub(1));
                if let Some(&tool) = rank.and_then(|rank| Tool::ALL.get(rank)) {
                    self.choose(tool);
                }
            }
        }
        Answer::Stay
    }

    /// Reprend la forme du pinceau si elle est déjà sur mesure.
    pub fn new(brush: &Brush) -> Self {
        let plan = match brush.form {
            // Une pièce tournée se règle au tour, pas au tableau.
            Form::Custom if brush.outline.lathe().is_none() => brush.outline.plan().clone(),
            _ => Plan {
                base: Vec::new(),
                height: ((brush.size.z * 1e3).round() as u16).clamp(1, SPAN),
                cuts: Vec::new(),
                fixed: false,
                cell: CELL,
            },
        };
        let mut drawing = Self {
            solid: plan.pieces(),
            now: Step {
                draft: plan.base.clone(),
                plan,
                face: 0,
                target: Target::Edge,
            },
            past: Vec::new(),
            tool: Tool::Points,
            fine: false,
            hover: None,
            drag: None,
            entry: None,
            note: "",
        };
        if drawing.now.draft.is_empty() {
            drawing.solid = Err("");
        }
        drawing
    }

    fn faces(&self) -> Vec<Face> {
        Face::all(&self.now.plan.base, self.now.plan.height)
    }

    fn face(&self) -> Face {
        self.faces()[self.now.face]
    }

    /// Mètres par unité du dessin.
    fn unit(&self) -> f64 {
        f64::from(self.now.plan.cell) * 1e-3 / f64::from(CASE)
    }

    fn hole(&self) -> bool {
        self.now.target != Target::Edge
    }

    /// Le dessin du tour d'une face, s'il n'est pas celui d'origine.
    fn edge(&self) -> Option<usize> {
        let mut cuts = self.now.plan.cuts.iter();
        cuts.position(|c| c.face == self.now.face && !c.hole)
    }

    fn cut(&self) -> Option<usize> {
        match self.now.target {
            Target::Edge => self.edge(),
            Target::Hole(index) => Some(index),
            Target::NewHole => None,
        }
    }

    /// Choisit ce que l'on dessine et en charge les points.
    fn aim(&mut self, target: Target) {
        self.now.target = target;
        self.now.draft = match (self.cut(), target) {
            (Some(index), _) => self.now.plan.cuts[index].nodes.clone(),
            (None, Target::NewHole) => Vec::new(),
            (None, _) if self.now.face == 0 => self.now.plan.base.clone(),
            (None, _) if self.now.face == 1 => Vec::new(),
            (None, _) => self.face().whole(),
        };
    }

    /// Face suivante ou précédente.
    pub fn turn(&mut self, notches: i32) {
        self.drag = None;
        self.entry = None;
        self.note = "";
        if self.now.plan.base.is_empty() {
            self.note = "DESSINER D ABORD LE DESSUS";
            return;
        }
        let count = self.faces().len() as i32;
        self.now.face = (self.now.face as i32 + notches).rem_euclid(count) as usize;
        self.hover = None;
        // Le dessous a le même tour que le dessus : il n'y a que des trous.
        self.aim(if self.now.face == 1 {
            Target::NewHole
        } else {
            Target::Edge
        });
    }

    /// Dessin suivant de la face : son tour, puis chaque trou.
    fn next(&mut self) {
        let face = self.now.face;
        let holes: Vec<usize> = (0..self.now.plan.cuts.len())
            .filter(|&i| self.now.plan.cuts[i].face == face && self.now.plan.cuts[i].hole)
            .collect();
        let after = match self.now.target {
            Target::Hole(index) => holes.iter().position(|&i| i == index).map_or(0, |p| p + 1),
            _ => 0,
        };
        self.aim(match holes.get(after) {
            Some(&index) => Target::Hole(index),
            None if face == 1 => Target::NewHole,
            None => Target::Edge,
        });
    }

    fn remember(&mut self) {
        const MOST_STEPS: usize = 200;
        if self.past.len() == MOST_STEPS {
            self.past.remove(0);
        }
        self.past.push(self.now.clone());
    }

    fn undo(&mut self) {
        self.drag = None;
        if let Some(step) = self.past.pop() {
            self.now = step;
            self.refresh();
        }
    }

    fn refresh(&mut self) {
        self.solid = if self.now.plan.base.is_empty() {
            Err("")
        } else {
            self.now.plan.pieces()
        };
    }

    /// Remplace les points du dessin en cours et refait l'objet. Un contour pas
    /// encore fermé reste une ébauche.
    fn commit(&mut self, draft: Vec<Node>) {
        let shape = tidy(&draft);
        if draft.len() > 2 && shape.is_none() {
            self.note = "LE CONTOUR SE CROISERAIT, EST PLAT OU A PLUS DE 24 POINTS";
            return;
        }
        let new = matches!(self.now.target, Target::NewHole);
        if new && shape.is_some() && self.now.plan.cuts.len() >= MOST_CUTS {
            self.note = "24 DECOUPES ET TROUS AU PLUS";
            return;
        }
        self.remember();
        self.now.draft = draft;
        let (face, hole) = (self.now.face, self.hole());
        match (shape, self.cut()) {
            (Some(nodes), None) if face == 0 && !hole => self.rebase(nodes),
            // Le tour complet de la face n'est pas une découpe.
            (Some(nodes), index)
                if !hole && tidy(&self.face().whole()).as_ref() == Some(&nodes) =>
            {
                if let Some(index) = index {
                    self.now.plan.cuts.remove(index);
                }
            }
            (Some(nodes), Some(index)) => self.now.plan.cuts[index].nodes = nodes,
            (Some(nodes), None) => {
                self.now.plan.cuts.push(Cut {
                    face,
                    hole,
                    depth: 0,
                    nodes,
                });
                if hole {
                    self.now.target = Target::Hole(self.now.plan.cuts.len() - 1);
                }
            }
            (None, Some(index)) => {
                self.now.plan.cuts.remove(index);
                if hole {
                    self.now.target = Target::NewHole;
                }
            }
            (None, None) if face == 0 && !hole => {
                // Sans contour, il n'y a plus de faces où dessiner.
                self.now.plan.base.clear();
                self.now.plan.cuts.clear();
            }
            (None, None) => {}
        }
        self.refresh();
    }

    /// Change le contour du dessus. Les dessins des côtés suivent leur face, en
    /// largeur aussi ; ceux d'une face disparue partent avec elle.
    fn rebase(&mut self, nodes: Vec<Node>) {
        let before = self.faces();
        self.now.plan.base = nodes;
        let after = self.faces();
        let place = |old: usize| {
            if old < 2 || before.len() == after.len() {
                return Some(old);
            }
            let close = |a: DVec3, b: DVec3| a.distance(b) < 0.5;
            let end = |f: &Face| f.at(DVec2::new(f.size.x, 0.0), 0.0);
            (2..after.len()).find(|&new| {
                close(before[old].origin, after[new].origin)
                    && close(end(&before[old]), end(&after[new]))
            })
        };
        let count = self.now.plan.cuts.len();
        self.now.plan.cuts.retain_mut(|cut| {
            let Some(new) = place(cut.face) else {
                return false;
            };
            let factor = after[new].size.x / before[cut.face].size.x;
            let limit = after[new].limit();
            cut.face = new;
            for n in &mut cut.nodes {
                *n = node(flat(*n) * DVec2::new(factor, 1.0), limit);
            }
            tidy(&cut.nodes).is_some()
        });
        if self.now.plan.cuts.len() < count {
            self.note = "FACE SUPPRIMEE AVEC SON DESSIN   (U: ANNULER)";
        }
    }

    /// Côté du dessin le plus proche de ce point.
    fn side(&self, at: Node) -> Option<usize> {
        let nodes = &self.now.draft;
        let far = |i: usize| away(at, nodes[i], nodes[(i + 1) % nodes.len()]);
        (0..nodes.len())
            .filter(|_| nodes.len() >= 3)
            .min_by(|&a, &b| far(a).total_cmp(&far(b)))
    }

    /// Points du dessin tel qu'il serait si l'on relâchait maintenant.
    fn result(&self) -> Vec<Node> {
        let nodes = self.now.draft.clone();
        let (Some(drag), Some((at, exact))) = (&self.drag, self.hover) else {
            return nodes;
        };
        let limit = self.face().limit();
        let step = if self.hole() { ROUND_HOLE } else { ROUND };
        let mut found = match drag {
            Drag::Point(index, moved) => {
                let mut nodes = nodes;
                if *moved {
                    nodes[*index] = at;
                }
                return nodes;
            }
            Drag::Side(index) => {
                let (a, b) = (nodes[*index], nodes[(index + 1) % nodes.len()]);
                let bent = arc(flat(a), flat(b), flat(exact), step);
                let mut all = nodes[..=*index].to_vec();
                // L'arrivée est déjà dans le contour.
                all.extend(bent[..bent.len() - 1].iter().map(|&p| node(p, limit)));
                all.extend(&nodes[index + 1..]);
                all
            }
            Drag::Pen(line) => closed(line, self.hole()),
            Drag::From(center) if self.tool == Tool::Circle => {
                let radius = flat(*center).distance(flat(at));
                // Un trou laisse passer une tige de son diamètre.
                let (radius, first) = if self.hole() {
                    (radius / (step / 2.0).cos(), step / 2.0)
                } else {
                    (radius, 0.0)
                };
                let count = (TAU / step).round() as u32;
                (0..count)
                    .map(|i| {
                        let angle = first + step * f64::from(i);
                        node(flat(*center) + DVec2::from_angle(angle) * radius, limit)
                    })
                    .collect()
            }
            Drag::From(corner) => vec![*corner, (at.0, corner.1), at, (corner.0, at.1)],
        };
        found.dedup();
        found
    }

    /// La souris est à ce pixel.
    pub fn point(&mut self, (x, y): (f64, f64), size: (f32, f32)) {
        let face = self.face();
        let board = Board::new(&face, size);
        let at = DVec2::new(
            f64::from((x as f32 - board.left) / board.scale),
            f64::from((board.bottom - y as f32) / board.scale),
        );
        // Un geste commencé continue au bord du tableau.
        let near = f64::from(20.0 / board.scale);
        let out = at.min(face.size - at).min_element() < -near;
        if out && self.drag.is_none() {
            self.hover = None;
            return;
        }
        let limit = face.limit();
        let exact = node(at, limit);
        let step = if self.fine { FINE } else { CASE };
        let snap = |v: u16, most: u16| {
            let grid = ((v + step / 2) / step * step).min(most);
            // Le bord compte même s'il tombe entre deux traits.
            if most - v < v.abs_diff(grid) {
                most
            } else {
                grid
            }
        };
        let mut found = (snap(exact.0, limit.0), snap(exact.1, limit.1));
        if self.drag.is_none() {
            let reach = f64::from(8.0 / board.scale);
            let far = |n: &Node| flat(*n).distance(at);
            let nodes = self.now.draft.iter().filter(|n| far(n) <= reach);
            if let Some(&known) = nodes.min_by(|a, b| far(a).total_cmp(&far(b))) {
                found = known;
            }
        }
        self.hover = Some((found, exact));
        match &mut self.drag {
            Some(Drag::Point(index, moved)) => *moved |= self.now.draft[*index] != found,
            Some(Drag::Pen(line)) if line.last() != Some(&exact) => line.push(exact),
            _ => {}
        }
    }

    pub fn press(&mut self) {
        self.note = "";
        if self.entry.is_some() {
            self.close_entry();
        }
        let Some((at, exact)) = self.hover else {
            return;
        };
        match self.tool {
            Tool::Points => match self.now.draft.iter().position(|&n| n == at) {
                Some(index) => self.drag = Some(Drag::Point(index, false)),
                None => self.insert(at),
            },
            Tool::Arc => match self.side(exact) {
                Some(index) => self.drag = Some(Drag::Side(index)),
                None => self.note = "IL FAUT D ABORD UN CONTOUR FERME",
            },
            Tool::Pen => self.drag = Some(Drag::Pen(vec![exact])),
            Tool::Circle | Tool::Rectangle => self.drag = Some(Drag::From(at)),
        }
    }

    pub fn release(&mut self) {
        let result = self.result();
        match self.drag.take() {
            None => {}
            Some(Drag::Point(index, false)) => {
                let mut nodes = self.now.draft.clone();
                nodes.remove(index);
                self.commit(nodes);
            }
            Some(Drag::Point(..) | Drag::Side(_)) => self.commit(result),
            // Un simple clic ne remplace pas le dessin.
            Some(_) if result.len() < 3 => self.note = "TROP PETIT",
            Some(_) => self.commit(result),
        }
    }

    /// Ajoute un point : le côté le plus proche s'étire jusqu'à lui. Vers
    /// l'extérieur, le contour grandit ; vers l'intérieur, il se creuse.
    fn insert(&mut self, at: Node) {
        let nodes = &self.now.draft;
        let count = nodes.len();
        if count >= MOST {
            self.note = "24 POINTS AU PLUS";
            return;
        }
        let far = |i: usize| away(at, nodes[i], nodes[(i + 1) % count]);
        let mut edges: Vec<usize> = (0..count).collect();
        edges.sort_by(|&a, &b| far(a).total_cmp(&far(b)));
        let with = |edge: usize| {
            let mut nodes = nodes.clone();
            nodes.insert(edge + 1, at);
            nodes
        };
        let found = if count < 3 {
            // Trop tôt pour se croiser.
            Some([&nodes[..], &[at]].concat())
        } else {
            edges.into_iter().map(with).find(|nodes| simple(nodes))
        };
        match found {
            Some(nodes) => self.commit(nodes),
            None => self.note = "LE CONTOUR SE CROISERAIT",
        }
    }

    /// Nouveau trou dans la face.
    pub fn pierce(&mut self) {
        self.note = "";
        if self.now.plan.base.is_empty() {
            self.note = "DESSINER D ABORD LE DESSUS";
        } else {
            self.aim(Target::NewHole);
        }
    }

    pub fn choose(&mut self, tool: Tool) {
        self.drag = None;
        self.note = "";
        self.tool = tool;
    }

    /// Une touche de l'atelier, par son caractère.
    pub fn command(&mut self, c: char) {
        self.drag = None;
        self.note = "";
        match c {
            'N' => self.pierce(),
            'U' => self.undo(),
            'G' => self.fine = !self.fine,
            'F' => {
                self.remember();
                self.now.plan.fixed = !self.now.plan.fixed;
            }
            _ => {}
        }
    }

    /// Tab : dessin suivant de la face, ou dimension suivante.
    pub fn tab(&mut self) {
        self.drag = None;
        self.note = "";
        let Some(entry) = &self.entry else {
            self.next();
            return;
        };
        let field = entry.field;
        if self.close_entry() {
            let fields = self.fields();
            let index = fields.iter().position(|&f| f == field).unwrap_or(0);
            self.open(fields[(index + 1) % fields.len()]);
        }
    }

    /// Efface le dessin en cours, ou le dernier chiffre écrit.
    pub fn erase(&mut self) {
        if let Some(entry) = &mut self.entry {
            entry.fresh = false;
            entry.text.pop();
            return;
        }
        self.drag = None;
        self.note = "";
        self.commit(Vec::new());
        if self.now.target == Target::Edge {
            // Un côté retrouve son tour complet.
            self.aim(Target::Edge);
        }
    }

    // Dimensions écrites au clavier.

    pub fn is_typing(&self) -> bool {
        self.entry.is_some()
    }

    fn fields(&self) -> Vec<Field> {
        let mut fields = Vec::new();
        if tidy(&self.now.draft).is_some() {
            fields.extend([Field::Width, Field::Height, Field::Left, Field::Bottom]);
        }
        if self.cut().is_some() {
            fields.push(Field::Depth);
        }
        fields.extend([Field::Thickness, Field::Cell]);
        fields
    }

    /// Valeur en unités du dessin.
    fn measure(&self, field: Field) -> u16 {
        let ((x, y), (width, height)) = extent(&self.now.draft);
        match field {
            Field::Width => width,
            Field::Height => height,
            Field::Left => x,
            Field::Bottom => y,
            Field::Depth => self.cut().map_or(0, |i| self.now.plan.cuts[i].depth),
            Field::Thickness => self.now.plan.height,
            Field::Cell => CASE,
        }
    }

    fn open(&mut self, field: Field) {
        self.entry = Some(Entry {
            field,
            text: metres(f64::from(self.measure(field)) * self.unit()),
            fresh: true,
        });
    }

    /// Ouvre la saisie, ou la valide.
    pub fn sizes(&mut self) {
        self.note = "";
        if self.entry.is_some() {
            self.close_entry();
        } else {
            self.open(self.fields()[0]);
        }
    }

    pub fn write(&mut self, c: char) {
        if let Some(entry) = &mut self.entry {
            if std::mem::take(&mut entry.fresh) {
                entry.text.clear();
            }
            if entry.text.len() < 7 && !(c == '.' && entry.text.contains('.')) {
                entry.text.push(c);
            }
        }
    }

    pub fn cancel_entry(&mut self) {
        self.entry = None;
    }

    /// Applique la dimension écrite ; `false` si elle est à corriger.
    pub fn close_entry(&mut self) -> bool {
        let Some(entry) = &self.entry else {
            return true;
        };
        let (field, fresh) = (entry.field, entry.fresh);
        let value: Option<f64> = entry.text.parse().ok();
        let done = fresh || value.is_some_and(|value| self.set(field, value));
        if done {
            self.entry = None;
        } else if self.note.is_empty() {
            self.note = "DIMENSION IMPOSSIBLE ICI";
        }
        done
    }

    fn set(&mut self, field: Field, value: f64) -> bool {
        if field == Field::Cell {
            let cell = (value * 1e3).round();
            let allowed = f64::from(*CELLS.start())..=f64::from(*CELLS.end());
            if !allowed.contains(&cell) {
                self.note = "CASE DE 0.005 A 5 M";
                return false;
            }
            self.remember();
            self.now.plan.cell = cell as u32;
            return true;
        }
        let units = (value / self.unit()).round();
        if !(0.0..=2.0 * f64::from(SPAN)).contains(&units) {
            return false;
        }
        let units = units as u16;
        match field {
            Field::Depth => {
                let Some(index) = self.cut() else {
                    return false;
                };
                self.remember();
                self.now.plan.cuts[index].depth = units;
                self.refresh();
                return true;
            }
            Field::Thickness => {
                if !(1..=SPAN).contains(&units) {
                    return false;
                }
                self.remember();
                let factor = f64::from(units) / f64::from(self.now.plan.height);
                self.now.plan.height = units;
                let faces = self.faces();
                // Les dessins des côtés s'étirent avec eux.
                self.now.plan.cuts.retain_mut(|cut| {
                    if cut.face >= 2 {
                        for n in &mut cut.nodes {
                            let scaled = flat(*n) * DVec2::new(1.0, factor);
                            *n = node(scaled, faces[cut.face].limit());
                        }
                    }
                    tidy(&cut.nodes).is_some()
                });
                if self.now.face >= 2 {
                    self.aim(Target::Edge);
                }
                self.refresh();
                return true;
            }
            _ => {}
        }
        let ((x, y), (width, height)) = extent(&self.now.draft);
        let (mut low, mut size) = ((x, y), (width, height));
        match field {
            Field::Width => size.0 = units,
            Field::Height => size.1 = units,
            Field::Left => low.0 = units,
            _ => low.1 = units,
        }
        let limit = self.face().limit();
        let past = |low: u16, size: u16, limit: u16| size == 0 || low + size > limit;
        if past(low.0, size.0, limit.0) || past(low.1, size.1, limit.1) {
            self.note = "LE DESSIN SORTIRAIT DE LA FACE";
            return false;
        }
        let factor = DVec2::new(
            f64::from(size.0) / f64::from(width),
            f64::from(size.1) / f64::from(height),
        );
        let draft = self.now.draft.iter();
        let nodes: Vec<Node> = draft
            .map(|&n| node(flat(low) + (flat(n) - flat((x, y))) * factor, limit))
            .collect();
        if tidy(&nodes).is_none() {
            return false;
        }
        self.commit(nodes);
        true
    }

    /// Donne la forme au pinceau ; `false` si elle n'est pas possible. Une forme
    /// changée prend les dimensions du dessin.
    pub fn finish(&mut self, brush: &mut Brush) -> bool {
        if !self.close_entry() {
            return false;
        }
        match Outline::made(self.now.plan.clone()) {
            Ok(outline) => {
                if brush.form != Form::Custom || brush.outline != outline || outline.plan().fixed {
                    brush.size = outline.plan().size();
                }
                brush.form = Form::Custom;
                brush.outline = outline;
                true
            }
            Err(why) => {
                self.note = why;
                false
            }
        }
    }

    pub fn lines(&self) -> Vec<String> {
        let plan = &self.now.plan;
        let count = self.faces().len();
        let face = match self.now.face {
            0 => "DESSUS".to_string(),
            1 => "DESSOUS".to_string(),
            side => format!("COTE {}", side - 1),
        };
        let holes = |until: usize| {
            let cuts = plan.cuts.iter().take(until);
            cuts.filter(|c| c.face == self.now.face && c.hole).count()
        };
        let target = match self.now.target {
            Target::Edge => "CONTOUR".to_string(),
            Target::Hole(index) => {
                format!("TROU {}/{}", holes(index) + 1, holes(plan.cuts.len()))
            }
            Target::NewHole => "NOUVEAU TROU".to_string(),
        };
        let shown = |field| metres(f64::from(self.measure(field)) * self.unit());
        let mut sizes = String::new();
        if tidy(&self.now.draft).is_some() {
            sizes = format!("   {} X {} M", shown(Field::Width), shown(Field::Height));
        }
        if self.cut().is_some() {
            sizes += &match self.measure(Field::Depth) {
                0 => "   TRAVERSE".to_string(),
                _ => format!("   PROFOND DE {} M", shown(Field::Depth)),
            };
        }
        let tools = Tool::ALL.iter().enumerate().map(|(i, tool)| {
            let mark = if *tool == self.tool { ">" } else { " " };
            format!("{mark}{} {}", i + 1, tool.name())
        });
        let kind = if plan.fixed { "FIXE" } else { "MODIFIABLE" };
        let state = match (&self.entry, &self.solid) {
            (Some(entry), _) => format!("{} : [{}] M", entry.field.name(), entry.text),
            (None, _) if !self.note.is_empty() => self.note.to_string(),
            (None, Err(why)) => why.to_string(),
            (None, Ok(pieces)) => format!("MORCEAUX: {} SUR 64", pieces.len()),
        };
        vec![
            format!(
                "{}/{count} {face} - {target}{sizes}   MOLETTE: FACE   TAB: DESSIN",
                self.now.face + 1
            ),
            format!(
                "{}   G: PAS {}",
                tools.collect::<Vec<_>>().join(" "),
                if self.fine { "FIN" } else { "D UNE CASE" }
            ),
            self.tool.hint().into(),
            "N: NOUVEAU TROU   T: DIMENSIONS   RETOUR ARRIERE: EFFACER   U: ANNULER".into(),
            format!(
                "F: TAILLE {kind}   EPAISSEUR {} M   ENTREE OU CLIC DROIT: VALIDER   ECHAP",
                shown(Field::Thickness)
            ),
            state,
        ]
    }

    /// Le tableau de la face à gauche, l'objet entier à droite.
    pub fn quads(&self, width: f32, height: f32) -> Vec<Quad> {
        let face = self.face();
        let board = Board::new(&face, (width, height));
        let mut quads = Vec::new();
        let mut block = |x: f32, y: f32, width: f32, height: f32, color| {
            quads.push(Quad {
                x,
                y,
                width,
                height,
                color,
            });
        };
        let (left, top) = board.pixel(DVec2::new(0.0, face.size.y));
        let (right, bottom) = board.pixel(DVec2::new(face.size.x, 0.0));
        let split = width * SHARE + 6.0;
        block(6.0, TOP, split - 12.0, height - TOP - 6.0, PANEL);
        block(split, TOP, width - split - 6.0, height - TOP - 6.0, PANEL);

        // Matière de la face, par bandes horizontales coupées à leur mi-hauteur.
        const BAND: f32 = 2.0;
        let shapes = self.matter(&face);
        for band in 0..((bottom - top) / BAND) as usize {
            let y = top + band as f32 * BAND;
            let level = f64::from((bottom - y - BAND / 2.0) / board.scale);
            let mut spans: Vec<(f64, f64)> =
                shapes.iter().filter_map(|s| crossed(s, level)).collect();
            spans.sort_by(|a, b| a.0.total_cmp(&b.0));
            let mut joined: Vec<(f64, f64)> = Vec::new();
            for (low, high) in spans {
                match joined.last_mut() {
                    Some(last) if low <= last.1 + 1.0 => last.1 = last.1.max(high),
                    _ => joined.push((low, high)),
                }
            }
            for (low, high) in joined {
                let x = left + low as f32 * board.scale;
                let wide = (high - low) as f32 * board.scale;
                block(x, y, wide, BAND, MATTER);
            }
        }
        for (most, across) in [(face.size.x, true), (face.size.y, false)] {
            for line in 0..=(most / f64::from(CASE)) as u16 {
                let at = f32::from(line * CASE) * board.scale;
                // Un trait plus clair toutes les cinq cases.
                let shade = [if line % 5 == 0 { 0.45 } else { 0.24 }; 3];
                if across {
                    block(left + at, top, 1.0, bottom - top, shade);
                } else {
                    block(left, bottom - at, right - left, 1.0, shade);
                }
            }
        }
        // Dessins de la face, puis celui en cours.
        let mut line = |a: (f32, f32), b: (f32, f32), thick: f32, color| {
            let (dx, dy) = (b.0 - a.0, b.1 - a.1);
            // Un trait droit ne prend qu'un rectangle.
            if dx.abs() < 0.5 || dy.abs() < 0.5 {
                let (x, y) = (a.0.min(b.0), a.1.min(b.1));
                block(
                    x - thick / 2.0,
                    y - thick / 2.0,
                    dx.abs() + thick,
                    dy.abs() + thick,
                    color,
                );
                return;
            }
            let steps = (dx.abs().max(dy.abs()) / thick).ceil().max(1.0) as u32;
            for i in 0..=steps {
                let part = i as f32 / steps as f32;
                block(
                    a.0 + dx * part - thick / 2.0,
                    a.1 + dy * part - thick / 2.0,
                    thick,
                    thick,
                    color,
                );
            }
        };
        let pixel = |n: Node| board.pixel(flat(n));
        let current = self.cut();
        for (index, cut) in self.now.plan.cuts.iter().enumerate() {
            if cut.face == self.now.face && Some(index) != current {
                for (i, &a) in cut.nodes.iter().enumerate() {
                    let b = cut.nodes[(i + 1) % cut.nodes.len()];
                    line(pixel(a), pixel(b), 2.0, OTHER);
                }
            }
        }
        if self.now.face < 2 {
            // Le bord de l'objet, vu du dessus ou à travers le dessous.
            let base = &self.now.plan.base;
            let seen = |n: Node| match self.now.face {
                0 => pixel(n),
                _ => pixel((SPAN - n.0, n.1)),
            };
            for (i, &a) in base.iter().enumerate() {
                line(seen(a), seen(base[(i + 1) % base.len()]), 2.0, OTHER);
            }
        }
        let shown = self.result();
        for (i, &a) in shown.iter().enumerate().filter(|_| shown.len() > 1) {
            line(pixel(a), pixel(shown[(i + 1) % shown.len()]), 2.0, ACTIVE);
        }
        if let Some(Drag::Pen(trail)) = &self.drag {
            for pair in trail.windows(2) {
                line(pixel(pair[0]), pixel(pair[1]), 1.0, [1.0, 0.8, 0.1]);
            }
        }
        self.whole(
            (split + 14.0, TOP + 14.0, width - 20.0, height - 20.0),
            &mut line,
        );
        let mut dot = |n: Node, size: f32, color| {
            let (x, y) = pixel(n);
            block(x - size / 2.0, y - size / 2.0, size, size, color);
        };
        for &n in &shown {
            dot(n, 7.0, [1.0, 1.0, 1.0]);
        }
        if let Some((at, exact)) = self.hover {
            let free = matches!(self.tool, Tool::Pen | Tool::Arc);
            dot(if free { exact } else { at }, 6.0, [1.0, 0.8, 0.1]);
        }
        quads
    }

    /// Polygones convexes de la matière qui affleure sur cette face.
    fn matter(&self, face: &Face) -> Vec<Vec<DVec2>> {
        let Ok(pieces) = &self.solid else {
            return Vec::new();
        };
        let [u, v, n] = face.axes;
        let on = |p: &DVec3| {
            // Les morceaux sont en millièmes d'unité.
            let from = *p * 1e3 - face.origin;
            let flush = n.dot(from) > -0.01 && n.dot(from) < face.bulge + 0.01;
            flush.then(|| DVec2::new(from.dot(u), from.dot(v)))
        };
        pieces
            .iter()
            .map(|piece| piece.iter().filter_map(on).collect::<Vec<_>>())
            .filter(|polygon| polygon.len() > 2)
            .collect()
    }

    /// Fil de fer de l'objet entier dans ce cadre, face en cours en couleur.
    fn whole(
        &self,
        (left, top, right, bottom): (f32, f32, f32, f32),
        line: &mut impl FnMut((f32, f32), (f32, f32), f32, [f32; 3]),
    ) {
        let plan = &self.now.plan;
        if plan.base.is_empty() {
            return;
        }
        let faces = self.faces();
        // Vue de trois quarts, du côté de la face en cours.
        let out = faces[self.now.face].axes[2];
        let turn = if self.now.face < 2 {
            -PI / 3.0
        } else {
            out.y.atan2(out.x) + PI / 6.0
        };
        let tilt: f64 = if self.now.face == 1 { -0.6 } else { 0.5 };
        let across = DVec3::new(-turn.sin(), turn.cos(), 0.0);
        let toward = DVec3::new(turn.cos() * tilt.cos(), turn.sin() * tilt.cos(), tilt.sin());
        let up = toward.cross(across);
        let seen = |p: DVec3| DVec2::new(p.dot(across), p.dot(up));

        let mut strokes: Vec<(Vec<DVec3>, [f32; 3])> = Vec::new();
        for z in [0.0, f64::from(plan.height)] {
            let ring = plan.base.iter().map(|&n| flat(n).extend(z)).collect();
            strokes.push((ring, FRAME));
        }
        for face in &faces[2..] {
            strokes.push((
                vec![face.origin, face.at(DVec2::new(0.0, face.size.y), 0.0)],
                FRAME,
            ));
        }
        for cut in &plan.cuts {
            let face = &faces[cut.face];
            let ring = cut.nodes.iter().map(|&n| face.at(flat(n), 0.0)).collect();
            strokes.push((ring, OTHER));
        }
        let face = &faces[self.now.face];
        let border: Vec<DVec3> = match self.now.face {
            0 => plan
                .base
                .iter()
                .map(|&n| flat(n).extend(f64::from(plan.height)))
                .collect(),
            1 => plan.base.iter().map(|&n| flat(n).extend(0.0)).collect(),
            _ => face
                .whole()
                .iter()
                .map(|&n| face.at(flat(n), 0.0))
                .collect(),
        };
        strokes.push((border, ACTIVE));

        let points = || strokes.iter().flat_map(|s| &s.0).map(|&p| seen(p));
        let low = points().fold(DVec2::INFINITY, DVec2::min);
        let high = points().fold(DVec2::NEG_INFINITY, DVec2::max);
        let room = DVec2::new((right - left).into(), (bottom - top).into());
        let scale = (room / (high - low).max(DVec2::ONE)).min_element();
        let middle = DVec2::new((left + right).into(), (top + bottom).into()) / 2.0;
        let pixel = |p: DVec3| {
            let at = (seen(p) - (low + high) / 2.0) * scale;
            ((middle.x + at.x) as f32, (middle.y - at.y) as f32)
        };
        for (points, color) in &strokes {
            for (i, &a) in points.iter().enumerate() {
                line(pixel(a), pixel(points[(i + 1) % points.len()]), 2.0, *color);
            }
        }
    }
}

const PANEL: [f32; 3] = [0.09, 0.10, 0.12];
const MATTER: [f32; 3] = [0.20, 0.42, 0.62];
const FRAME: [f32; 3] = [0.40, 0.42, 0.45];
const OTHER: [f32; 3] = [0.55, 0.75, 0.90];
const ACTIVE: [f32; 3] = [1.0, 0.55, 0.15];

/// Traversée d'un polygone convexe à cette hauteur, points dans un ordre
/// quelconque.
fn crossed(polygon: &[DVec2], level: f64) -> Option<(f64, f64)> {
    let mut span: Option<(f64, f64)> = None;
    for (i, a) in polygon.iter().enumerate() {
        for b in &polygon[i + 1..] {
            if (a.y <= level) != (b.y <= level) {
                let x = a.x + (level - a.y) / (b.y - a.y) * (b.x - a.x);
                let (low, high) = span.unwrap_or((x, x));
                span = Some((low.min(x), high.max(x)));
            }
        }
    }
    span
}

#[cfg(test)]
mod tests {
    use super::*;

    const SCREEN: (f32, f32) = (960.0, 540.0);

    /// Glisse de point en point, bouton enfoncé ; un seul point est un clic.
    fn stroke(drawing: &mut Drawing, path: &[Node]) {
        for (i, &n) in path.iter().enumerate() {
            let (x, y) = Board::new(&drawing.face(), SCREEN).pixel(flat(n));
            drawing.point((x.into(), y.into()), SCREEN);
            if i == 0 {
                drawing.press();
            }
        }
        drawing.release();
    }

    /// Un pavé de 1 × 0,6 × 0,4 m dessiné au rectangle.
    fn block() -> Drawing {
        let mut drawing = Drawing::new(&Brush::default());
        drawing.choose(Tool::Rectangle);
        stroke(&mut drawing, &[(100, 100), (1100, 700)]);
        drawing
    }

    fn pieces(drawing: &Drawing) -> usize {
        drawing.solid.as_ref().unwrap().len()
    }

    #[test]
    fn clicks_stretch_or_dent_the_nearest_side() {
        let mut brush = Brush::default();
        let mut drawing = Drawing::new(&brush);
        for n in [(0, 0), (400, 0)] {
            stroke(&mut drawing, &[n]);
        }
        assert!(!drawing.finish(&mut brush));
        assert_eq!(brush.form, Form::Block);
        for n in [(400, 400), (0, 400)] {
            stroke(&mut drawing, &[n]);
        }
        assert_eq!(drawing.now.draft, [(0, 0), (400, 0), (400, 400), (0, 400)]);
        // Dehors, le côté droit s'étire ; dedans, celui du haut se creuse.
        stroke(&mut drawing, &[(800, 200)]);
        stroke(&mut drawing, &[(200, 300)]);
        let dented = [
            (0, 0),
            (400, 0),
            (800, 200),
            (400, 400),
            (200, 300),
            (0, 400),
        ];
        assert_eq!(drawing.now.draft, dented);
        // Un point se déplace, puis un simple clic le retire ; U revient.
        stroke(&mut drawing, &[(800, 200), (900, 300)]);
        assert_eq!(drawing.now.draft[2], (900, 300));
        stroke(&mut drawing, &[(900, 300)]);
        assert_eq!(drawing.now.draft.len(), 5);
        drawing.command('U');
        assert_eq!(drawing.now.draft.len(), 6);
        stroke(&mut drawing, &[(900, 300)]);
        assert!(drawing.finish(&mut brush));
        assert_eq!(brush.form, Form::Custom);
        assert!((brush.size.truncate() - DVec2::splat(0.4)).length() <= 1e-12);
        // Valider sans rien changer garde les dimensions écrites entre-temps.
        brush.size.x = 3.0;
        assert!(Drawing::new(&brush).finish(&mut brush));
        assert_eq!(brush.size.x, 3.0);
    }

    #[test]
    fn each_side_of_the_outline_has_its_own_board() {
        let mut drawing = block();
        assert_eq!(drawing.faces().len(), 6);
        drawing.turn(2);
        assert_eq!(
            drawing.now.draft,
            [(0, 0), (1000, 0), (1000, 400), (0, 400)]
        );
        // Un pignon, puis une fenêtre.
        drawing.choose(Tool::Points);
        stroke(&mut drawing, &[(0, 400), (0, 200)]);
        stroke(&mut drawing, &[(1000, 400), (1000, 200)]);
        assert_eq!(drawing.now.plan.cuts.len(), 1);
        drawing.pierce();
        drawing.choose(Tool::Rectangle);
        stroke(&mut drawing, &[(400, 0), (600, 100)]);
        assert_eq!(drawing.now.plan.cuts.len(), 2);
        assert_eq!(drawing.now.target, Target::Hole(1));
        // Tab : le tour, puis le trou.
        drawing.tab();
        assert_eq!(drawing.now.target, Target::Edge);
        drawing.tab();
        assert_eq!(drawing.now.target, Target::Hole(1));
        // Le trou s'efface seul.
        drawing.erase();
        assert_eq!(drawing.now.plan.cuts.len(), 1);
        drawing.aim(Target::Edge);
        drawing.erase();
        assert_eq!(drawing.now.draft.len(), 4);
        assert!(drawing.now.plan.cuts.is_empty());
        assert_eq!(pieces(&drawing), 1);
    }

    #[test]
    fn drawings_follow_their_side_when_the_outline_changes() {
        let mut drawing = block();
        drawing.turn(2);
        drawing.pierce();
        stroke(&mut drawing, &[(100, 100), (300, 300)]);
        drawing.turn(-2);
        drawing.choose(Tool::Points);
        // Le côté s'allonge : le trou s'étire avec lui.
        let longer = [(100, 100), (2000, 100), (2000, 700), (100, 700)];
        drawing.commit(longer.to_vec());
        assert_eq!(
            extent(&drawing.now.plan.cuts[0].nodes),
            ((190, 100), (380, 200))
        );
        // Un sommet de plus ailleurs : la face garde son dessin.
        stroke(&mut drawing, &[(1000, 1000)]);
        assert_eq!(drawing.faces().len(), 7);
        assert_eq!(drawing.now.plan.cuts.len(), 1);
        // La face elle-même est coupée en deux : son dessin part, et revient.
        stroke(&mut drawing, &[(1000, 350)]);
        assert!(drawing.now.plan.cuts.is_empty() && !drawing.note.is_empty());
        drawing.command('U');
        assert_eq!(drawing.now.plan.cuts.len(), 1);
    }

    #[test]
    fn arcs_circles_and_the_pen_make_closed_outlines() {
        // Un côté tiré au-delà du demi-cercle s'arrête au demi-cercle.
        let mut drawing = block();
        drawing.choose(Tool::Arc);
        stroke(&mut drawing, &[(600, 700), (600, 1500)]);
        let (_, (width, height)) = extent(&drawing.now.plan.base);
        assert_eq!((width, height), (1000, 1100));
        // Vers l'intérieur aussi, et peu courbé.
        drawing.command('U');
        stroke(&mut drawing, &[(600, 700), (600, 600)]);
        assert!(drawing.now.plan.base.contains(&(600, 600)));
        assert_eq!(drawing.faces().len(), 6);

        // Un cercle au stylo, tremblé.
        let mut drawing = Drawing::new(&Brush::default());
        drawing.choose(Tool::Pen);
        let path: Vec<Node> = (0..90)
            .map(|i| {
                let shake = if i % 2 == 0 { 3.0 } else { -3.0 };
                let at = DVec2::from_angle(f64::from(i) * TAU / 90.0) * (700.0 + shake);
                node(DVec2::splat(1000.0) + at, (SPAN, SPAN))
            })
            .collect();
        stroke(&mut drawing, &path);
        let base = &drawing.now.plan.base;
        assert!((8..=MOST).contains(&base.len()), "{}", base.len());
        for &n in base {
            assert!((flat(n).distance(DVec2::splat(1000.0)) - 700.0).abs() < 10.0);
        }
        // Un trou rond dedans.
        drawing.pierce();
        drawing.choose(Tool::Circle);
        stroke(&mut drawing, &[(1000, 1000), (1200, 1000)]);
        assert_eq!(drawing.now.draft.len(), 8);
        assert_eq!(extent(&drawing.now.draft).1, (400, 400));
        assert!(pieces(&drawing) <= 8);
        // Un huit est refusé et ne change rien.
        drawing.choose(Tool::Pen);
        stroke(
            &mut drawing,
            &[(500, 500), (1000, 1000), (1000, 500), (500, 1000)],
        );
        assert!(!drawing.note.is_empty());
        assert_eq!(drawing.now.draft.len(), 8);
    }

    #[test]
    fn dimensions_are_written_in_metres() {
        let write = |drawing: &mut Drawing, text: &str| {
            text.chars().for_each(|c| drawing.write(c));
        };
        let mut drawing = block();
        drawing.sizes();
        assert!(drawing.lines()[5].contains("[1.0]"));
        write(&mut drawing, "1.234");
        drawing.tab();
        write(&mut drawing, "0.5");
        drawing.sizes();
        assert_eq!(extent(&drawing.now.plan.base), ((100, 100), (1234, 500)));
        // Trop large pour la grille : refusé, la saisie reste ouverte.
        drawing.sizes();
        write(&mut drawing, "1.95");
        drawing.sizes();
        assert!(drawing.is_typing() && !drawing.note.is_empty());
        drawing.cancel_entry();
        // Une case dix fois plus petite, une taille fixe.
        drawing.set(Field::Cell, 0.01);
        drawing.command('F');
        let mut brush = Brush::default();
        assert!(drawing.finish(&mut brush));
        assert!((brush.size - DVec3::new(0.1234, 0.05, 0.04)).length() <= 1e-12);
        let before = brush.size;
        for mode in [crate::build::Mode::X, crate::build::Mode::Scale] {
            brush.adjust(mode, 3);
        }
        assert_eq!(brush.size, before);
        // La profondeur d'un trou, puis l'épaisseur.
        drawing.pierce();
        stroke(&mut drawing, &[(300, 200), (500, 400)]);
        assert!(drawing.set(Field::Depth, 0.01));
        assert_eq!(drawing.now.plan.cuts[0].depth, 100);
        assert!(drawing.set(Field::Thickness, 0.1));
        assert_eq!(drawing.now.plan.height, 1000);
    }

    #[test]
    fn the_board_fits_the_window_and_the_display_budget() {
        let mut drawing = block();
        drawing.pierce();
        drawing.choose(Tool::Circle);
        stroke(&mut drawing, &[(600, 400), (800, 400)]);
        for _ in 0..drawing.faces().len() {
            let quads = drawing.quads(SCREEN.0, SCREEN.1);
            assert!(quads.len() < 6000, "{}", quads.len());
            for q in &quads {
                assert!(q.x >= 0.0 && q.x + q.width <= SCREEN.0);
                assert!(q.y >= 0.0 && q.y + q.height <= SCREEN.1);
            }
            drawing.turn(1);
        }
        for line in drawing.lines() {
            assert!(line.len() <= 78, "{line}");
        }
    }

    #[test]
    fn a_house_drawn_face_by_face_stands_in_the_scene() {
        let mut drawing = block();
        drawing.turn(2);
        drawing.commit(vec![(0, 0), (1000, 0), (1000, 200), (500, 400), (0, 200)]);
        for window in [[(100, 100), (300, 200)], [(500, 0), (700, 200)]] {
            drawing.pierce();
            stroke(&mut drawing, &window);
        }
        let mut brush = Brush {
            snap: false,
            ..Brush::default()
        };
        assert!(drawing.finish(&mut brush), "{}", drawing.note);
        let mut scene = crate::scene::Scene::new(crate::scene::Kind::Site).unwrap();
        let eye = DVec3::new(2.0, -3.0, 2.0);
        let ready = scene.prepare(&brush, eye, -eye.normalize()).unwrap();
        scene
            .confirm(ready.unwrap_or_else(|r| panic!("{r:?}")))
            .unwrap();
        let before = scene.view().len();
        for _ in 0..240 {
            scene.step().unwrap();
        }
        assert_eq!(scene.view().len(), before);
        assert!(scene.take_broken().is_none());
    }
}
