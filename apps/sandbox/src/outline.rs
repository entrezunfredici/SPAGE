//! Forme sur mesure : un contour convexe dessiné sur une grille, puis épaissi.

use engine_core::DVec3;

use crate::build::{Brush, Form};
use crate::hud::Quad;

/// Sommet de la grille : colonne et ligne, de 0 à [`CELLS`].
pub type Node = (u8, u8);

/// Cases de la grille de dessin, dans chaque sens.
pub const CELLS: u8 = 20;
/// Côté d'une case, en mètres, pour les dimensions d'un nouveau contour.
const CELL: f64 = 0.1;
/// Sommets au plus : le moteur traite de petits polyèdres.
pub const MOST: usize = 12;

/// Contour convexe, dans le sens direct. Seules ses proportions comptent : les
/// dimensions du pinceau l'étirent.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Outline {
    /// Les places non utilisées restent à zéro.
    nodes: [Node; MOST],
    count: usize,
}

impl Default for Outline {
    /// Un trapèze.
    fn default() -> Self {
        Self::new(&[(0, 0), (8, 0), (6, 4), (2, 4)]).expect("contour valable")
    }
}

fn cross(a: Node, b: Node, c: Node) -> i32 {
    let [ax, ay, bx, by, cx, cy] = [a.0, a.1, b.0, b.1, c.0, c.1].map(i32::from);
    (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)
}

/// Enveloppe convexe dans le sens direct, sans sommet aligné : chaîne monotone
/// d'Andrew (1979, cité de mémoire). En nombres entiers, donc exacte.
fn hull(nodes: &[Node]) -> Vec<Node> {
    let mut sorted = nodes.to_vec();
    sorted.sort_unstable();
    sorted.dedup();
    if sorted.len() < 3 {
        return sorted;
    }
    let mut chain: Vec<Node> = Vec::new();
    let mut half = |nodes: &mut dyn Iterator<Item = Node>| {
        let start = chain.len();
        for node in nodes {
            while chain.len() >= start + 2
                && cross(chain[chain.len() - 2], chain[chain.len() - 1], node) <= 0
            {
                chain.pop();
            }
            chain.push(node);
        }
        // Le dernier sommet commence l'autre moitié.
        chain.pop();
    };
    half(&mut sorted.iter().copied());
    half(&mut sorted.iter().rev().copied());
    chain
}

impl Outline {
    /// Contour tendu autour de ces points ; `None` s'il est plat ou s'il a trop
    /// de sommets.
    pub fn new(nodes: &[Node]) -> Option<Self> {
        let around = hull(nodes);
        if !(3..=MOST).contains(&around.len()) || around.iter().any(|n| n.0.max(n.1) > CELLS) {
            return None;
        }
        let mut kept = [(0, 0); MOST];
        kept[..around.len()].copy_from_slice(&around);
        Some(Self {
            nodes: kept,
            count: around.len(),
        })
    }

    pub fn nodes(&self) -> &[Node] {
        &self.nodes[..self.count]
    }

    /// Coin bas et étendue, en cases.
    fn extent(&self) -> (Node, Node) {
        let of = |f: fn(&Node) -> u8| {
            let low = self.nodes().iter().map(f).min().unwrap_or(0);
            let high = self.nodes().iter().map(f).max().unwrap_or(0);
            (low, high - low)
        };
        let ((x, width), (y, depth)) = (of(|n| n.0), of(|n| n.1));
        ((x, y), (width, depth))
    }

    /// Sommets du solide de ces dimensions hors tout, épaisseur selon `z`.
    pub fn points(&self, size: DVec3) -> Vec<DVec3> {
        let (low, extent) = self.extent();
        let ratio = |value: u8, low: u8, extent: u8| f64::from(value - low) / f64::from(extent);
        [-0.5, 0.5]
            .into_iter()
            .flat_map(|z| {
                self.nodes().iter().map(move |n| {
                    size * DVec3::new(
                        ratio(n.0, low.0, extent.0) - 0.5,
                        ratio(n.1, low.1, extent.1) - 0.5,
                        z,
                    )
                })
            })
            .collect()
    }

    /// `0,0;8,0;6,4;2,4`.
    pub fn text(&self) -> String {
        let nodes: Vec<String> = self
            .nodes()
            .iter()
            .map(|(x, y)| format!("{x},{y}"))
            .collect();
        nodes.join(";")
    }

    pub fn parse(text: &str) -> Option<Self> {
        let nodes: Vec<Node> = text
            .split(';')
            .map(|node| {
                let (x, y) = node.split_once(',')?;
                Some((x.parse().ok()?, y.parse().ok()?))
            })
            .collect::<Option<_>>()?;
        Self::new(&nodes)
    }
}

/// Dessin en cours.
pub struct Drawing {
    /// Sommets gardés : toujours leur propre enveloppe convexe.
    nodes: Vec<Node>,
    /// Sommet de la grille sous la souris.
    hover: Option<Node>,
    note: &'static str,
}

/// Place de la grille à l'écran, en pixels : coin haut gauche, côté d'une case.
fn place(width: f32, height: f32) -> (f32, f32, f32) {
    /// Hauteur des lignes de texte, au-dessus.
    const TEXT: f32 = 100.0;
    let cells = f32::from(CELLS);
    // Une case de marge de chaque côté.
    let room = width.min(height - TEXT - 10.0);
    let cell = (room / (cells + 2.0)).floor().max(4.0);
    let left = ((width - cell * cells) / 2.0).floor();
    (left, TEXT + cell, cell)
}

impl Drawing {
    /// Reprend le contour du pinceau s'il est déjà sur mesure.
    pub fn new(brush: &Brush) -> Self {
        let nodes = match brush.form {
            Form::Custom => brush.outline.nodes().to_vec(),
            _ => Vec::new(),
        };
        Self {
            nodes,
            hover: None,
            note: "",
        }
    }

    /// La souris est à ce pixel.
    pub fn point(&mut self, (x, y): (f64, f64), (width, height): (f32, f32)) {
        let (left, top, cell) = place(width, height);
        let column = ((x as f32 - left) / cell).round();
        let row = f32::from(CELLS) - ((y as f32 - top) / cell).round();
        let inside = |v: f32| (0.0..=f32::from(CELLS)).contains(&v);
        self.hover = (inside(column) && inside(row)).then_some((column as u8, row as u8));
    }

    /// Clic : ajoute le sommet sous la souris, ou le retire s'il y est déjà.
    pub fn click(&mut self) {
        self.note = "";
        let Some(node) = self.hover else {
            return;
        };
        if let Some(index) = self.nodes.iter().position(|&n| n == node) {
            self.nodes.remove(index);
            return;
        }
        let mut wider = self.nodes.clone();
        wider.push(node);
        let around = hull(&wider);
        if !around.contains(&node) {
            self.note = "CE POINT EST DEJA DANS LE CONTOUR";
        } else if around.len() > MOST {
            self.note = "12 SOMMETS AU PLUS";
        } else {
            self.nodes = around;
        }
    }

    pub fn clear(&mut self) {
        self.nodes.clear();
        self.note = "";
    }

    /// Donne le contour au pinceau ; `false` s'il n'est pas encore fermé. Un
    /// contour changé prend ses dimensions sur la grille.
    pub fn finish(&mut self, brush: &mut Brush) -> bool {
        let Some(outline) = Outline::new(&self.nodes) else {
            self.note = "IL FAUT AU MOINS 3 POINTS NON ALIGNES";
            return false;
        };
        if brush.form != Form::Custom || brush.outline != outline {
            let (_, (width, depth)) = outline.extent();
            brush.size.x = f64::from(width) * CELL;
            brush.size.y = f64::from(depth) * CELL;
        }
        brush.form = Form::Custom;
        brush.outline = outline;
        true
    }

    pub fn lines(&self) -> Vec<String> {
        vec![
            "DESSIN DU CONTOUR, VU DE DESSUS   (1 CASE = 0.1 M)".into(),
            "CLIC GAUCHE: AJOUTER OU RETIRER UN POINT   RETOUR ARRIERE: EFFACER".into(),
            "ENTREE OU CLIC DROIT: VALIDER   ECHAP: ANNULER".into(),
            self.note.into(),
        ]
    }

    /// Grille, contour rempli et sommets.
    pub fn quads(&self, width: f32, height: f32) -> Vec<Quad> {
        let (left, top, cell) = place(width, height);
        let cells = f32::from(CELLS);
        let side = cell * cells;
        let quad = |x, y, width, height, color| Quad {
            x,
            y,
            width,
            height,
            color,
        };
        let mut quads = vec![quad(
            left - cell,
            top - cell,
            side + 2.0 * cell,
            side + 2.0 * cell,
            [0.09, 0.10, 0.12],
        )];
        // Bandes horizontales, larges comme le contour à leur mi-hauteur.
        const BAND: f32 = 2.0;
        let bands = if self.nodes.len() < 3 {
            0
        } else {
            (side / BAND) as usize
        };
        for band in 0..bands {
            let y = band as f32 * BAND;
            let level = cells - (y + BAND / 2.0) / cell;
            let (mut low, mut high) = (f32::INFINITY, f32::NEG_INFINITY);
            for (i, a) in self.nodes.iter().enumerate() {
                let b = self.nodes[(i + 1) % self.nodes.len()];
                let [ax, ay, bx, by] = [a.0, a.1, b.0, b.1].map(f32::from);
                if (ay <= level) != (by <= level) {
                    let x = ax + (level - ay) / (by - ay) * (bx - ax);
                    (low, high) = (low.min(x), high.max(x));
                }
            }
            if high > low {
                quads.push(quad(
                    left + low * cell,
                    top + y,
                    (high - low) * cell,
                    BAND,
                    [0.20, 0.42, 0.62],
                ));
            }
        }
        for line in 0..=CELLS {
            let at = f32::from(line) * cell;
            // Un trait plus clair tous les demi-mètres.
            let shade = if line % 5 == 0 { 0.45 } else { 0.24 };
            quads.push(quad(left + at, top, 1.0, side, [shade; 3]));
            quads.push(quad(left, top + at, side, 1.0, [shade; 3]));
        }
        let mut dot = |node: Node, size: f32, color| {
            let x = left + f32::from(node.0) * cell;
            let y = top + (cells - f32::from(node.1)) * cell;
            quads.push(quad(x - size / 2.0, y - size / 2.0, size, size, color));
        };
        for &node in &self.nodes {
            dot(node, 9.0, [1.0, 1.0, 1.0]);
        }
        if let Some(node) = self.hover {
            dot(node, 7.0, [1.0, 0.8, 0.1]);
        }
        quads
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn clicked(drawing: &mut Drawing, node: Node) {
        drawing.hover = Some(node);
        drawing.click();
    }

    #[test]
    fn the_outline_stays_convex_whatever_the_order_of_the_clicks() {
        let mut brush = Brush::default();
        let mut drawing = Drawing::new(&brush);
        for node in [(0, 0), (4, 4)] {
            clicked(&mut drawing, node);
        }
        assert!(!drawing.finish(&mut brush));
        assert_eq!(brush.form, Form::Block);
        for node in [(4, 0), (0, 4)] {
            clicked(&mut drawing, node);
        }
        // Dedans, puis sur un bord : refusés.
        for node in [(2, 1), (2, 0)] {
            clicked(&mut drawing, node);
            assert_eq!(drawing.nodes.len(), 4);
            assert!(!drawing.note.is_empty());
        }
        // Un point plus loin absorbe le coin qu'il recouvre.
        clicked(&mut drawing, (8, 8));
        assert_eq!(drawing.nodes, [(0, 0), (4, 0), (8, 8), (0, 4)]);
        // Un second clic retire.
        clicked(&mut drawing, (8, 8));
        assert_eq!(drawing.nodes.len(), 3);
        assert!(drawing.finish(&mut brush));
        assert_eq!(brush.form, Form::Custom);
        assert!((brush.size.x - 0.4).abs() <= 1e-12 && (brush.size.y - 0.4).abs() <= 1e-12);
        // Valider sans rien changer garde les dimensions écrites entre-temps.
        brush.size.x = 3.0;
        assert!(Drawing::new(&brush).finish(&mut brush));
        assert_eq!(brush.size.x, 3.0);
    }

    #[test]
    fn the_mouse_finds_the_nearest_node() {
        let screen = (960.0, 540.0);
        let mut drawing = Drawing::new(&Brush::default());
        let (left, top, cell) = place(screen.0, screen.1);
        let at = |x: f32, y: f32| (f64::from(left + x * cell), f64::from(top + y * cell));
        drawing.point(at(3.2, 0.1), screen);
        assert_eq!(drawing.hover, Some((3, CELLS)));
        drawing.point(at(20.0, 20.4), screen);
        assert_eq!(drawing.hover, Some((CELLS, 0)));
        drawing.point(at(-2.0, 5.0), screen);
        assert_eq!(drawing.hover, None);
        // La grille tient dans la fenêtre.
        assert!(top + f32::from(CELLS) * cell <= screen.1);
    }

    #[test]
    fn outlines_read_back() {
        let outline = Outline::default();
        assert_eq!(Outline::parse(&outline.text()), Some(outline));
        for bad in ["", "0,0;1,1", "0,0;1,1;2,2", "0,0;21,0;0,5", "0,0;1;2,5"] {
            assert!(Outline::parse(bad).is_none(), "{bad}");
        }
    }
}
