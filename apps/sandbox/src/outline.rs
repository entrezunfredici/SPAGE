//! Forme sur mesure : un contour dessiné sur une grille, creux ou non, puis
//! épaissi.

use engine_core::DVec3;

use crate::build::{Brush, Form};
use crate::hud::Quad;

/// Sommet de la grille : colonne et ligne, de 0 à [`CELLS`].
pub type Node = (u8, u8);

/// Cases de la grille de dessin, dans chaque sens.
pub const CELLS: u8 = 20;
/// Côté d'une case, en mètres, pour les dimensions d'un nouveau contour.
const CELL: f64 = 0.1;
/// Sommets au plus.
pub const MOST: usize = 16;

/// Contour simple (qui ne se croise pas), dans le sens direct, à partir de son
/// premier sommet dans l'ordre des colonnes. Seules ses proportions comptent : les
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

fn distance(a: Node, b: Node) -> i32 {
    let (x, y) = (
        i32::from(a.0) - i32::from(b.0),
        i32::from(a.1) - i32::from(b.1),
    );
    x * x + y * y
}

/// Deux fois l'aire signée, positive dans le sens direct. En nombres entiers,
/// donc exacte.
fn twice_area(nodes: &[Node]) -> i32 {
    let origin = (0, 0);
    let next = nodes.iter().cycle().skip(1);
    nodes
        .iter()
        .zip(next)
        .map(|(&a, &b)| cross(origin, a, b))
        .sum()
}

/// Distance d'un sommet à un segment, en cases.
fn away(p: Node, a: Node, b: Node) -> f64 {
    let [p, a, b] = [p, a, b].map(|n| glam::DVec2::new(n.0.into(), n.1.into()));
    let along = (p - a).dot(b - a) / (b - a).length_squared().max(1.0);
    p.distance(a.lerp(b, along.clamp(0.0, 1.0)))
}

/// Vrai si deux segments ont un point commun.
fn touch(a: Node, b: Node, c: Node, d: Node) -> bool {
    let side = |p, q, r| cross(p, q, r).signum();
    let within = |p: Node, q: Node, r: Node| {
        cross(p, q, r) == 0
            && (p.0.min(q.0)..=p.0.max(q.0)).contains(&r.0)
            && (p.1.min(q.1)..=p.1.max(q.1)).contains(&r.1)
    };
    (side(a, b, c) * side(a, b, d) < 0 && side(c, d, a) * side(c, d, b) < 0)
        || within(a, b, c)
        || within(a, b, d)
        || within(c, d, a)
        || within(c, d, b)
}

/// Vrai si le contour fermé ne se croise ni ne se touche, et n'est pas plat.
fn simple(nodes: &[Node]) -> bool {
    let n = nodes.len();
    let edge = |i: usize| (nodes[i], nodes[(i + 1) % n]);
    twice_area(nodes) != 0
        && (0..n).all(|i| {
            let (a, b) = edge(i);
            let (_, c) = edge((i + 1) % n);
            // Côtés voisins : pas de demi-tour sur soi-même.
            let back = cross(a, b, c) == 0 && distance(a, c) <= distance(a, b).max(distance(b, c));
            !back
                && (i + 2..n)
                    .filter(|&j| (j + 1) % n != i)
                    .all(|j| !touch(a, b, edge(j).0, edge(j).1))
        })
}

/// Réunion de deux polygones convexes qui partagent un côté, si elle est convexe.
fn merged(first: &[Node], second: &[Node]) -> Option<Vec<Node>> {
    let (n, m) = (first.len(), second.len());
    let (i, j) = (0..n)
        .flat_map(|i| (0..m).map(move |j| (i, j)))
        .find(|&(i, j)| first[i] == second[(j + 1) % m] && first[(i + 1) % n] == second[j])?;
    // Le tour du premier à partir de la fin du côté, puis celui du second.
    let mut around: Vec<Node> = (1..=n).map(|k| first[(i + k) % n]).collect();
    around.extend((2..m).map(|k| second[(j + k) % m]));
    let count = around.len();
    (0..count)
        .all(|k| cross(around[k], around[(k + 1) % count], around[(k + 2) % count]) >= 0)
        .then_some(around)
}

impl Outline {
    /// Contour qui passe par ces points dans l'ordre ; `None` s'il est plat, s'il
    /// se croise ou s'il a trop de sommets.
    pub fn new(nodes: &[Node]) -> Option<Self> {
        if nodes.len() < 3 || !simple(nodes) {
            return None;
        }
        let mut around = nodes.to_vec();
        // Sans les sommets alignés, qui ne changent pas la forme.
        while let Some(useless) = (0..around.len()).find(|&i| {
            let n = around.len();
            cross(around[(i + n - 1) % n], around[i], around[(i + 1) % n]) == 0
        }) {
            around.remove(useless);
        }
        if !(3..=MOST).contains(&around.len()) || around.iter().any(|n| n.0.max(n.1) > CELLS) {
            return None;
        }
        if twice_area(&around) < 0 {
            around.reverse();
        }
        let first = (0..around.len()).min_by_key(|&i| around[i])?;
        around.rotate_left(first);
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

    /// Polygones convexes disjoints qui couvrent le contour : triangulation par
    /// les oreilles, puis fusion tant que le résultat reste convexe (Hertel et
    /// Mehlhorn 1983, cité de mémoire : au plus quatre fois le minimum).
    pub fn convex(&self) -> Vec<Vec<Node>> {
        let mut left = self.nodes().to_vec();
        let mut pieces: Vec<Vec<Node>> = Vec::new();
        while left.len() > 3 {
            let n = left.len();
            let corner = |i: usize| [left[(i + n - 1) % n], left[i], left[(i + 1) % n]];
            let ear = (0..n)
                .filter(|&i| {
                    let [a, b, c] = corner(i);
                    cross(a, b, c) > 0
                        && !left.iter().any(|&p| {
                            ![a, b, c].contains(&p)
                                && cross(a, b, p) >= 0
                                && cross(b, c, p) >= 0
                                && cross(c, a, p) >= 0
                        })
                })
                // L'oreille à la coupe la plus courte évite les longues pointes.
                .min_by_key(|&i| {
                    let [a, _, c] = corner(i);
                    distance(a, c)
                });
            // Un polygone simple a toujours une oreille (Meisters 1975).
            let Some(ear) = ear else {
                break;
            };
            pieces.push(corner(ear).to_vec());
            left.remove(ear);
        }
        pieces.push(left);
        pieces.retain(|p| twice_area(p) > 0);
        'merge: loop {
            for i in 0..pieces.len() {
                for j in i + 1..pieces.len() {
                    if let Some(joined) = merged(&pieces[i], &pieces[j]) {
                        pieces[i] = joined;
                        pieces.remove(j);
                        continue 'merge;
                    }
                }
            }
            return pieces;
        }
    }

    /// Sommets des morceaux convexes du solide de ces dimensions hors tout,
    /// épaisseur selon `z`, autour de son centre de masse.
    pub fn solids(&self, size: DVec3) -> Vec<Vec<DVec3>> {
        let (low, extent) = self.extent();
        let scale = |n: &Node| {
            (
                f64::from(n.0 - low.0) / f64::from(extent.0),
                f64::from(n.1 - low.1) / f64::from(extent.1),
            )
        };
        // Centre de surface, par triangles depuis le premier sommet.
        let nodes: Vec<(f64, f64)> = self.nodes().iter().map(scale).collect();
        let (mut area, mut x, mut y) = (0.0, 0.0, 0.0);
        let first = nodes[0];
        for pair in nodes[1..].windows(2) {
            let (b, c) = (pair[0], pair[1]);
            let part = (b.0 - first.0) * (c.1 - first.1) - (b.1 - first.1) * (c.0 - first.0);
            area += part;
            x += part * (first.0 + b.0 + c.0) / 3.0;
            y += part * (first.1 + b.1 + c.1) / 3.0;
        }
        let (x, y) = (x / area, y / area);
        self.convex()
            .iter()
            .map(|piece| {
                [-0.5, 0.5]
                    .into_iter()
                    .flat_map(|z| {
                        piece.iter().map(move |n| {
                            let at = scale(n);
                            size * DVec3::new(at.0 - x, at.1 - y, z)
                        })
                    })
                    .collect()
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
    /// Sommets, dans l'ordre du contour.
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
        if self.nodes.len() >= MOST {
            self.note = "16 SOMMETS AU PLUS";
            return;
        }
        // Le côté le plus proche s'étire jusqu'au point : vers l'extérieur, le
        // contour grandit ; vers l'intérieur, il se creuse.
        let count = self.nodes.len();
        let with = |edge: usize| {
            let mut nodes = self.nodes.clone();
            nodes.insert(edge + 1, node);
            nodes
        };
        let mut edges: Vec<usize> = (0..count).collect();
        edges.sort_by(|&a, &b| {
            let far = |i: usize| away(node, self.nodes[i], self.nodes[(i + 1) % count]);
            far(a).total_cmp(&far(b))
        });
        let found = if count < 3 {
            // Trop tôt pour se croiser.
            Some([&self.nodes[..], &[node]].concat())
        } else {
            edges.into_iter().map(with).find(|nodes| simple(nodes))
        };
        match found {
            Some(nodes) => self.nodes = nodes,
            None => self.note = "LE CONTOUR SE CROISERAIT",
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
            self.note = "IL FAUT 3 POINTS NON ALIGNES, SANS CROISEMENT";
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
            "CLIC GAUCHE: AJOUTER (DEDANS: CREUSER) OU RETIRER UN POINT".into(),
            "ENTREE OU CLIC DROIT: VALIDER   ECHAP: ANNULER   RETOUR ARRIERE: EFFACER".into(),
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
        // Bandes horizontales, coupées au contour à leur mi-hauteur.
        const BAND: f32 = 2.0;
        let bands = if self.nodes.len() < 3 {
            0
        } else {
            (side / BAND) as usize
        };
        for band in 0..bands {
            let y = band as f32 * BAND;
            let level = cells - (y + BAND / 2.0) / cell;
            let mut crossed = Vec::new();
            for (i, a) in self.nodes.iter().enumerate() {
                let b = self.nodes[(i + 1) % self.nodes.len()];
                let [ax, ay, bx, by] = [a.0, a.1, b.0, b.1].map(f32::from);
                if (ay <= level) != (by <= level) {
                    crossed.push(ax + (level - ay) / (by - ay) * (bx - ax));
                }
            }
            crossed.sort_by(f32::total_cmp);
            // Dedans entre la première et la deuxième traversée, etc.
            for &[low, high] in crossed.as_chunks::<2>().0 {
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
    fn clicks_stretch_or_dent_the_nearest_side() {
        let mut brush = Brush::default();
        let mut drawing = Drawing::new(&brush);
        for node in [(0, 0), (4, 0)] {
            clicked(&mut drawing, node);
        }
        assert!(!drawing.finish(&mut brush));
        assert_eq!(brush.form, Form::Block);
        for node in [(4, 4), (0, 4)] {
            clicked(&mut drawing, node);
        }
        assert_eq!(drawing.nodes, [(0, 0), (4, 0), (4, 4), (0, 4)]);
        // Dehors, le côté droit s'étire ; dedans, celui du haut se creuse.
        clicked(&mut drawing, (8, 2));
        clicked(&mut drawing, (2, 3));
        let dented = [(0, 0), (4, 0), (8, 2), (4, 4), (2, 3), (0, 4)];
        assert_eq!(drawing.nodes, dented);
        // Un second clic retire.
        clicked(&mut drawing, (8, 2));
        assert_eq!(drawing.nodes.len(), 5);
        assert!(drawing.finish(&mut brush));
        assert_eq!(brush.form, Form::Custom);
        assert!((brush.size.x - 0.4).abs() <= 1e-12 && (brush.size.y - 0.4).abs() <= 1e-12);
        // Valider sans rien changer garde les dimensions écrites entre-temps.
        brush.size.x = 3.0;
        assert!(Drawing::new(&brush).finish(&mut brush));
        assert_eq!(brush.size.x, 3.0);
    }

    #[test]
    fn hollow_outlines_are_cut_into_convex_pieces_of_the_same_area() {
        let shapes: [(&[Node], usize); 5] = [
            // L, U, croix, étoile à quatre branches, carré.
            (&[(0, 0), (6, 0), (6, 2), (2, 2), (2, 8), (0, 8)], 2),
            (
                &[
                    (0, 0),
                    (9, 0),
                    (9, 9),
                    (7, 9),
                    (7, 2),
                    (2, 2),
                    (2, 9),
                    (0, 9),
                ],
                3,
            ),
            (
                &[
                    (2, 0),
                    (4, 0),
                    (4, 2),
                    (6, 2),
                    (6, 4),
                    (4, 4),
                    (4, 6),
                    (2, 6),
                    (2, 4),
                    (0, 4),
                    (0, 2),
                    (2, 2),
                ],
                5,
            ),
            (
                &[
                    (0, 5),
                    (4, 4),
                    (5, 0),
                    (6, 4),
                    (10, 5),
                    (6, 6),
                    (5, 10),
                    (4, 6),
                ],
                5,
            ),
            (&[(0, 0), (3, 0), (3, 3), (0, 3)], 1),
        ];
        for (nodes, most) in shapes {
            let outline = Outline::new(nodes).unwrap();
            let pieces = outline.convex();
            assert!(pieces.len() <= most, "{nodes:?} : {}", pieces.len());
            let area: i32 = pieces.iter().map(|p| twice_area(p)).sum();
            assert_eq!(area, twice_area(outline.nodes()));
            for piece in &pieces {
                let n = piece.len();
                assert!(
                    (0..n).all(|i| cross(piece[i], piece[(i + 1) % n], piece[(i + 2) % n]) >= 0)
                );
            }
        }
        // Le même contour dans l'autre sens, ou décalé, est le même.
        let mut turned = shapes[0].0.to_vec();
        turned.reverse();
        turned.rotate_left(2);
        assert_eq!(Outline::new(&turned), Outline::new(shapes[0].0));
        // Nœud papillon, et aller-retour.
        assert!(Outline::new(&[(0, 0), (4, 4), (4, 0), (0, 4)]).is_none());
        assert!(Outline::new(&[(0, 0), (4, 0), (2, 0), (2, 3)]).is_none());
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
