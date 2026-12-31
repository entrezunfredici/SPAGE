//! Forme sur mesure : un contour épaissi, dont chaque face peut être découpée et
//! percée par ses propres dessins.

use std::f64::consts::{PI, TAU};
use std::fmt::Write;
use std::sync::{Mutex, PoisonError};

use engine_core::{ConvexHull, DVec2, DVec3, Shape};
use physics_structures::{Structures, in_one_piece, subtract};

/// Point d'un dessin, en centièmes de case.
pub type Node = (u16, u16);

/// Centièmes de case par case.
pub const CASE: u16 = 100;
/// Côté de la grille du dessus, et hauteur la plus grande.
pub const SPAN: u16 = 20 * CASE;
/// Sommets au plus par contour.
pub const MOST: usize = 24;
/// Découpes et trous au plus.
pub const MOST_CUTS: usize = 24;
/// Côté d'une case, en mm : valeur d'un nouveau dessin et limites.
pub const CELL: u32 = 100;
pub const CELLS: std::ops::RangeInclusive<u32> = 5..=5000;
/// Une unité du dessin pendant la découpe, en m : une case y mesure 0,1 m.
const UNIT: f64 = 1e-3;
/// Dépassement des outils hors de la face, en unités.
const MARGIN: f64 = 2.0;

pub fn cross(a: Node, b: Node, c: Node) -> i32 {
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

/// Distance d'un sommet à un segment.
pub fn away(p: Node, a: Node, b: Node) -> f64 {
    let [p, a, b] = [p, a, b].map(flat);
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
pub fn simple(nodes: &[Node]) -> bool {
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

/// Polygones convexes disjoints qui couvrent le contour : triangulation par
/// les oreilles, puis fusion tant que le résultat reste convexe (Hertel et
/// Mehlhorn 1983, cité de mémoire : au plus quatre fois le minimum).
pub fn convex(contour: &[Node]) -> Vec<Vec<Node>> {
    let mut left = contour.to_vec();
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

/// Contour sans sommets alignés, dans le sens direct, à partir de son premier
/// sommet dans l'ordre des colonnes ; `None` s'il est plat, s'il se croise ou s'il
/// a trop de sommets.
pub fn tidy(nodes: &[Node]) -> Option<Vec<Node>> {
    if nodes.len() < 3 || !simple(nodes) {
        return None;
    }
    let mut around = nodes.to_vec();
    while let Some(useless) = (0..around.len()).find(|&i| {
        let n = around.len();
        cross(around[(i + n - 1) % n], around[i], around[(i + 1) % n]) == 0
    }) {
        around.remove(useless);
    }
    if !(3..=MOST).contains(&around.len()) {
        return None;
    }
    if twice_area(&around) < 0 {
        around.reverse();
    }
    let first = (0..around.len()).min_by_key(|&i| around[i])?;
    around.rotate_left(first);
    Some(around)
}

/// Coin bas et étendue.
pub fn extent(nodes: &[Node]) -> (Node, Node) {
    let of = |f: fn(&Node) -> u16| {
        let low = nodes.iter().map(f).min().unwrap_or(0);
        let high = nodes.iter().map(f).max().unwrap_or(0);
        (low, high - low)
    };
    let ((x, width), (y, depth)) = (of(|n| n.0), of(|n| n.1));
    ((x, y), (width, depth))
}

fn flat(n: Node) -> DVec2 {
    DVec2::new(n.0.into(), n.1.into())
}

/// Tableau de dessin posé sur une face, en unités du dessin.
#[derive(Debug, Clone, Copy)]
pub struct Face {
    pub origin: DVec3,
    /// Vers la droite, vers le haut, puis hors de la matière.
    pub axes: [DVec3; 3],
    pub size: DVec2,
    /// Hauteur dont une face courbe dépasse du tableau, tendu sur sa corde.
    pub bulge: f64,
}

impl Face {
    /// Le dessus, le dessous, puis un côté par segment du contour ; les petits
    /// segments d'une courbe forment ensemble un seul côté.
    pub fn all(base: &[Node], height: u16) -> Vec<Self> {
        let (span, height) = (f64::from(SPAN), f64::from(height));
        let square = DVec2::splat(span);
        let mut faces = vec![
            Self {
                origin: DVec3::Z * height,
                axes: [DVec3::X, DVec3::Y, DVec3::Z],
                size: square,
                bulge: 0.0,
            },
            Self {
                origin: DVec3::X * span,
                axes: [-DVec3::X, DVec3::Y, -DVec3::Z],
                size: square,
                bulge: 0.0,
            },
        ];
        for run in runs(base) {
            let point = |i: usize| flat(run[i]).extend(0.0);
            let (a, b) = (point(0), point(run.len() - 1));
            let along = (b - a).normalize();
            let out = along.cross(DVec3::Z);
            let beyond = (0..run.len()).map(|i| out.dot(point(i) - a));
            faces.push(Self {
                origin: a,
                axes: [along, DVec3::Z, out],
                size: DVec2::new(a.distance(b), height),
                bulge: beyond.fold(0.0, f64::max),
            });
        }
        faces
    }

    pub fn at(&self, node: DVec2, outside: f64) -> DVec3 {
        let [u, v, n] = self.axes;
        self.origin + u * node.x + v * node.y + n * outside
    }

    /// Dernier point du tableau.
    pub fn limit(&self) -> Node {
        (self.size.x.round() as u16, self.size.y.round() as u16)
    }

    /// Le contour qui garde toute la face.
    pub fn whole(&self) -> Vec<Node> {
        let (x, y) = self.limit();
        vec![(0, 0), (x, 0), (x, y), (0, y)]
    }

    /// Polygone du tableau creusé de `depth` ; 0 traverse tout. En m de découpe.
    fn tool(&self, polygon: &[DVec2], depth: u16) -> Vec<DVec3> {
        let top = self.bulge + MARGIN;
        let bottom = match depth {
            0 => -4.0 * f64::from(SPAN),
            _ => self.bulge - f64::from(depth),
        };
        let level = |z: f64| polygon.iter().map(move |&p| self.at(p, z) * UNIT);
        level(bottom).chain(level(top)).collect()
    }
}

/// Le contour coupé à ses angles : au-delà de 30° entre deux segments, ou quand
/// une courbe a déjà tourné de près d'un quart de tour.
fn runs(base: &[Node]) -> Vec<Vec<Node>> {
    let n = base.len();
    if n < 3 {
        return Vec::new();
    }
    let turn = |i: usize| {
        let (a, b, c) = (base[(i + n - 1) % n], base[i % n], base[(i + 1) % n]);
        let (one, two) = (flat(b) - flat(a), flat(c) - flat(b));
        one.angle_to(two).to_degrees().abs()
    };
    let start = (0..n).find(|&i| turn(i) > 30.0).unwrap_or(0);
    let mut found = Vec::new();
    let (mut run, mut turned) = (vec![base[start]], 0.0);
    for i in start + 1..=start + n {
        run.push(base[i % n]);
        turned += turn(i);
        if i == start + n || turn(i) > 30.0 || turned > 80.0 {
            found.push(std::mem::replace(&mut run, vec![base[i % n]]));
            turned = 0.0;
        }
    }
    found
}

/// Dessin sur une face, autre que le contour de base.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Cut {
    /// Rang dans [`Face::all`].
    pub face: usize,
    /// Creuse l'intérieur du contour ; sinon, enlève ce qui l'entoure.
    pub hole: bool,
    /// Profondeur en unités du dessin ; 0 traverse tout.
    pub depth: u16,
    pub nodes: Vec<Node>,
}

/// Ce que le joueur a dessiné.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Plan {
    /// Contour vu de dessus.
    pub base: Vec<Node>,
    pub height: u16,
    pub cuts: Vec<Cut>,
    /// Les dimensions sont celles du dessin et ne se règlent plus.
    pub fixed: bool,
    /// Côté d'une case, en mm.
    pub cell: u32,
}

impl Plan {
    /// Morceaux convexes qui forment le solide, en m de découpe.
    pub fn pieces(&self) -> Result<Vec<Vec<DVec3>>, &'static str> {
        let base = tidy(&self.base).ok_or("LE CONTOUR DU DESSUS N EST PAS FERME")?;
        let faces = Face::all(&base, self.height);
        let mut pieces: Vec<Vec<DVec3>> = convex(&base)
            .iter()
            .map(|piece| {
                [0.0, f64::from(self.height)]
                    .into_iter()
                    .flat_map(|z| piece.iter().map(move |&n| flat(n).extend(z) * UNIT))
                    .collect()
            })
            .collect();
        for cut in &self.cuts {
            let (Some(face), Some(nodes)) = (faces.get(cut.face), tidy(&cut.nodes)) else {
                return Err("UN DESSIN N EST PAS VALABLE");
            };
            for tool in tools(face, cut, &nodes) {
                pieces = pieces
                    .into_iter()
                    .flat_map(|piece| subtract(&piece, &tool).unwrap_or_else(|| vec![piece]))
                    .collect();
                if pieces.len() > 4 * Structures::MOST_PIECES {
                    return Err("TROP DE MORCEAUX : SIMPLIFIER");
                }
            }
        }
        if pieces.is_empty() {
            return Err("IL NE RESTE RIEN DE L OBJET");
        }
        if pieces.len() > Structures::MOST_PIECES {
            return Err("TROP DE MORCEAUX : SIMPLIFIER");
        }
        if !self.cuts.is_empty() && !in_one_piece(&pieces) {
            return Err("L OBJET SERAIT COUPE EN PLUSIEURS");
        }
        Ok(pieces)
    }

    /// Dimensions hors tout avant découpe des côtés, en m.
    pub fn size(&self) -> DVec3 {
        let (_, (x, y)) = extent(&self.base);
        let unit = f64::from(self.cell) * 1e-3 / f64::from(CASE);
        DVec3::new(x.into(), y.into(), self.height.into()) * unit
    }
}

/// Polyèdres convexes à retirer pour ce dessin.
fn tools(face: &Face, cut: &Cut, nodes: &[Node]) -> Vec<Vec<DVec3>> {
    let kept = convex(nodes);
    let kept = kept
        .iter()
        .map(|p| p.iter().map(|&n| flat(n)).collect::<Vec<_>>());
    if cut.hole {
        return kept.map(|p| face.tool(&p, cut.depth)).collect();
    }
    // Tout le tableau, moins le contour.
    let DVec2 { x, y } = face.size;
    let board = [(0.0, 0.0), (x, 0.0), (x, y), (0.0, y)].map(|(x, y)| DVec2::new(x, y));
    let mut left = vec![face.tool(&board, cut.depth)];
    for polygon in kept {
        // Plus long que le tableau dans la profondeur : il le traverse.
        let mut core = face.tool(&polygon, 0);
        for point in &mut core[polygon.len()..] {
            *point += face.axes[2] * (MARGIN * UNIT);
        }
        left = left
            .into_iter()
            .flat_map(|rest| subtract(&rest, &core).unwrap_or_else(|| vec![rest]))
            .collect();
    }
    left
}

/// Tronçons au plus d'une pièce tournée : percée, chacun donne au moins 8 morceaux.
pub const MOST_SECTIONS: usize = 8;
/// Côtés du rond d'une pièce tournée. L'enveloppe convexe coûtant en `n⁴`, en mettre
/// davantage ralentit vite.
const SIDES: u32 = 24;
/// Diamètres permis d'un tronçon, en mm.
pub const DIAMETERS: std::ops::RangeInclusive<u32> = 10..=2000;
/// Longueurs permises d'un tronçon, en mm.
pub const LENGTHS: std::ops::RangeInclusive<u32> = 5..=2000;

/// Pièce tournée : des tronçons empilés le long de `z`, cylindres ou cônes, avec un
/// alésage traversant éventuel. Le rond est un polygone à vingt-quatre côtés.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Lathe {
    /// Diamètre en bas, diamètre en haut et longueur de chaque tronçon, de bas en haut,
    /// en mm.
    pub sections: Vec<[u32; 3]>,
    /// Diamètre de l'alésage, en mm ; 0 : pièce pleine.
    pub bore: u32,
}

impl Default for Lathe {
    /// Un axe à épaulement.
    fn default() -> Self {
        Self {
            sections: vec![[200, 200, 50], [100, 100, 300]],
            bore: 0,
        }
    }
}

impl Lathe {
    /// Plus grand diamètre et longueur totale, en m.
    pub fn size(&self) -> DVec3 {
        let wide = self.sections.iter().map(|s| s[0].max(s[1])).max();
        let wide = f64::from(wide.unwrap_or(0)) * 1e-3;
        let long: u32 = self.sections.iter().map(|s| s[2]).sum();
        DVec3::new(wide, wide, f64::from(long) * 1e-3)
    }

    fn check(&self) -> Result<(), &'static str> {
        if self.sections.is_empty() {
            return Err("AU MOINS UN TRONCON");
        }
        if self.sections.len() > MOST_SECTIONS {
            return Err("TROP DE TRONCONS");
        }
        let fine = |s: &[u32; 3]| {
            DIAMETERS.contains(&s[0]) && DIAMETERS.contains(&s[1]) && LENGTHS.contains(&s[2])
        };
        if !self.sections.iter().all(fine) {
            return Err("DIAMETRE OU LONGUEUR HORS LIMITES");
        }
        let thinnest = self.sections.iter().map(|s| s[0].min(s[1])).min();
        // Il reste au moins 2 mm de paroi entre l'alésage et le tour, qui sont des polygones.
        let wall = f64::from(thinnest.unwrap_or(0)) * (PI / f64::from(SIDES)).cos()
            - f64::from(self.bore) / (PI / f64::from(self.sectors())).cos();
        if self.bore > 0 && (self.bore < 5 || wall < 4.0) {
            return Err("ALESAGE TROP GRAND OU TROP PETIT");
        }
        Ok(())
    }

    /// Côtés de l'alésage, et morceaux d'un tronçon percé : autant que le permettent les
    /// 64 morceaux d'une pièce.
    fn sectors(&self) -> u32 {
        match self.sections.len() {
            0..=2 => 24,
            3..=5 => 12,
            _ => 8,
        }
    }

    /// Morceaux convexes, en m, la base du premier tronçon en `z = 0`.
    fn pieces(&self) -> Vec<Vec<DVec3>> {
        let at = |angle: f64, radius: f64, z: f64| {
            DVec3::new(radius * angle.cos(), radius * angle.sin(), z)
        };
        let sectors = self.sectors();
        let step = TAU / f64::from(sectors);
        // Arcs du tour dans un secteur de l'alésage.
        let arcs = SIDES / sectors;
        let side = TAU / f64::from(SIDES);
        // Côtés tangents au rond voulu : une tige du même diamètre y entre.
        let inner = f64::from(self.bore) * 0.5e-3 / (0.5 * step).cos();
        let mut pieces = Vec::new();
        let mut low = 0.0;
        for &[bottom, top, long] in &self.sections {
            let high = low + f64::from(long) * 1e-3;
            let ends = [
                (low, f64::from(bottom) * 0.5e-3),
                (high, f64::from(top) * 0.5e-3),
            ];
            if self.bore == 0 {
                let ring = |&(z, radius): &(f64, f64)| {
                    (0..SIDES).map(move |k| at(side * f64::from(k), radius, z))
                };
                pieces.push(ends.iter().flat_map(ring).collect());
            } else {
                for k in 0..sectors {
                    let from = step * f64::from(k);
                    let sector = |&(z, radius): &(f64, f64)| {
                        let inside = [at(from, inner, z), at(from + step, inner, z)];
                        let outside = (0..=arcs).map(|j| at(from + side * f64::from(j), radius, z));
                        inside.into_iter().chain(outside).collect::<Vec<_>>()
                    };
                    pieces.push(ends.iter().flat_map(sector).collect());
                }
            }
            low = high;
        }
        pieces
    }

    /// `TOUR|alésage|bas,haut,long;…`
    fn text(&self) -> String {
        let sections: Vec<String> = (self.sections.iter())
            .map(|[a, b, c]| format!("{a},{b},{c}"))
            .collect();
        format!("TOUR|{}|{}", self.bore, sections.join(";"))
    }

    fn parse(text: &str) -> Option<Self> {
        let (bore, sections) = text.strip_prefix("TOUR|")?.split_once('|')?;
        let sections = sections.split(';').map(|section| {
            let mut numbers = section.split(',').map(|n| n.parse().ok());
            let found = [numbers.next()??, numbers.next()??, numbers.next()??];
            numbers.next().is_none().then_some(found)
        });
        Some(Self {
            sections: sections.collect::<Option<_>>()?,
            bore: bore.parse().ok()?,
        })
    }
}

/// Forme sur mesure valable. Une simple référence : chaque forme différente est
/// gardée une fois pour toute la partie, ce qui laisse le pinceau copiable.
#[derive(Debug, Clone, Copy)]
pub struct Outline(&'static Made);

#[derive(Debug)]
struct Made {
    plan: Plan,
    /// Pièce tournée ; `plan` n'est alors qu'un carré d'attente.
    lathe: Option<Lathe>,
    /// Morceaux dans une boîte unité, autour de leur centre de masse.
    pieces: Vec<Vec<DVec3>>,
}

impl PartialEq for Outline {
    fn eq(&self, other: &Self) -> bool {
        std::ptr::eq(self.0, other.0)
    }
}

impl Eq for Outline {}

impl Default for Outline {
    /// Un trapèze.
    fn default() -> Self {
        Self::new(&[(0, 0), (800, 0), (600, 400), (200, 400)]).expect("contour valable")
    }
}

impl Outline {
    /// Contour simplement épaissi.
    pub fn new(nodes: &[Node]) -> Option<Self> {
        let plan = Plan {
            base: nodes.to_vec(),
            height: 4 * CASE,
            cuts: Vec::new(),
            fixed: false,
            cell: CELL,
        };
        Self::made(plan).ok()
    }

    pub fn made(mut plan: Plan) -> Result<Self, &'static str> {
        plan.base = tidy(&plan.base).ok_or("LE CONTOUR DU DESSUS N EST PAS FERME")?;
        Self::kept(plan, None)
    }

    /// Pièce tournée.
    pub fn turned(lathe: Lathe) -> Result<Self, &'static str> {
        lathe.check()?;
        let plan = Plan {
            base: vec![(0, 0), (CASE, 0), (CASE, CASE), (0, CASE)],
            height: CASE,
            cuts: Vec::new(),
            fixed: true,
            cell: CELL,
        };
        Self::kept(plan, Some(lathe))
    }

    /// La forme déjà connue, ou construite une fois pour toute la partie.
    fn kept(plan: Plan, lathe: Option<Lathe>) -> Result<Self, &'static str> {
        static KNOWN: Mutex<Vec<&'static Made>> = Mutex::new(Vec::new());
        let mut known = KNOWN.lock().unwrap_or_else(PoisonError::into_inner);
        if let Some(made) = known
            .iter()
            .find(|made| made.plan == plan && made.lathe == lathe)
        {
            return Ok(Self(made));
        }
        let (mut pieces, low, size) = match &lathe {
            Some(lathe) => {
                let size = lathe.size();
                let low = DVec3::new(-0.5 * size.x, -0.5 * size.y, 0.0);
                (lathe.pieces(), low, size)
            }
            None => {
                let (low, (x, y)) = extent(&plan.base);
                let low = flat(low).extend(0.0) * UNIT;
                let size = DVec3::new(x.into(), y.into(), plan.height.into()) * UNIT;
                (plan.pieces()?, low, size)
            }
        };
        let (mut volume, mut moment) = (0.0, DVec3::ZERO);
        for point in pieces.iter_mut().flatten() {
            *point = (*point - low) / size;
        }
        for piece in &pieces {
            let hull = ConvexHull::new(piece.clone()).map_err(|_| "UN MORCEAU EST TROP PLAT")?;
            let part = hull.volume().unwrap_or(0.0);
            volume += part;
            moment += hull.center_offset() * part;
        }
        for point in pieces.iter_mut().flatten() {
            *point -= moment / volume;
        }
        let made: &'static Made = Box::leak(Box::new(Made {
            plan,
            lathe,
            pieces,
        }));
        known.push(made);
        Ok(Self(made))
    }

    pub fn plan(&self) -> &'static Plan {
        &self.0.plan
    }

    /// Ses tronçons, si c'est une pièce tournée.
    pub fn lathe(&self) -> Option<&'static Lathe> {
        self.0.lathe.as_ref()
    }

    /// Dimensions hors tout telles que dessinées, en m.
    pub fn size(&self) -> DVec3 {
        self.lathe().map_or_else(|| self.plan().size(), Lathe::size)
    }

    /// Sommets des morceaux convexes du solide de ces dimensions hors tout,
    /// épaisseur selon `z`, autour de son centre de masse.
    pub fn solids(&self, size: DVec3) -> Vec<Vec<DVec3>> {
        let pieces = self.0.pieces.iter();
        pieces
            .map(|piece| piece.iter().map(|&p| p * size).collect())
            .collect()
    }

    /// `contour|hauteur|case en mm|LIBRE ou FIXE`, puis un `face,TROU ou
    /// BORD,profondeur,contour` par dessin, séparés par `|`.
    /// Une pièce tournée : voir [`Lathe`].
    pub fn text(&self) -> String {
        if let Some(lathe) = self.lathe() {
            return lathe.text();
        }
        let plan = self.plan();
        let list = |nodes: &[Node]| {
            let nodes: Vec<String> = nodes.iter().map(|(x, y)| format!("{x},{y}")).collect();
            nodes.join(";")
        };
        let size = if plan.fixed { "FIXE" } else { "LIBRE" };
        let mut text = format!("{}|{}|{}|{size}", list(&plan.base), plan.height, plan.cell);
        for cut in &plan.cuts {
            let kind = if cut.hole { "TROU" } else { "BORD" };
            let nodes = list(&cut.nodes);
            let _ = write!(text, "|{},{kind},{},{nodes}", cut.face, cut.depth);
        }
        text
    }

    pub fn parse(text: &str) -> Option<Self> {
        let list = |text: &str, most: u16| -> Option<Vec<Node>> {
            text.split(';')
                .map(|node| {
                    let (x, y) = node.split_once(',')?;
                    let node: Node = (x.parse().ok()?, y.parse().ok()?);
                    (node.0.max(node.1) <= most).then_some(node)
                })
                .collect()
        };
        if text.starts_with("TOUR|") {
            return Self::turned(Lathe::parse(text)?).ok();
        }
        let mut words = text.split('|');
        let base = words.next()?;
        let Some(height) = words.next() else {
            // Premier format : le seul contour, en cases.
            let cases = list(base, SPAN / CASE)?;
            let nodes: Vec<Node> = cases.iter().map(|n| (n.0 * CASE, n.1 * CASE)).collect();
            return Self::new(&nodes);
        };
        let height = height.parse().ok()?;
        let cell = words.next()?.parse().ok()?;
        let fixed = match words.next()? {
            "FIXE" => true,
            "LIBRE" => false,
            _ => return None,
        };
        let cuts: Vec<Cut> = words
            .map(|word| {
                let mut parts = word.splitn(4, ',');
                Some(Cut {
                    face: parts.next()?.parse().ok()?,
                    hole: match parts.next()? {
                        "TROU" => true,
                        "BORD" => false,
                        _ => return None,
                    },
                    depth: parts.next()?.parse().ok()?,
                    nodes: list(parts.next()?, 2 * SPAN)?,
                })
            })
            .collect::<Option<_>>()?;
        if !(1..=SPAN).contains(&height) || !CELLS.contains(&cell) || cuts.len() > MOST_CUTS {
            return None;
        }
        Self::made(Plan {
            base: list(base, SPAN)?,
            height,
            cuts,
            fixed,
            cell,
        })
        .ok()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_turned_part_has_its_exact_volume_and_is_read_back() {
        for bore in [0, 40] {
            let lathe = Lathe {
                sections: vec![[200, 200, 50], [200, 100, 100], [100, 100, 300]],
                bore,
            };
            let outline = Outline::turned(lathe.clone()).unwrap();
            // Tronc de cône à vingt-quatre côtés, moins l'alésage à douze côtés.
            let expected: f64 = (lathe.sections.iter())
                .map(|&[a, b, long]| {
                    let [a, b, long, hole] = [a, b, long, bore].map(|v| f64::from(v) * 1e-3);
                    let (a, b, hole) = (0.5 * a, 0.5 * b, 0.5 * hole);
                    let outer = 12.0 * (PI / 12.0).sin() * (a * a + a * b + b * b) / 3.0;
                    (outer - 12.0 * (PI / 12.0).tan() * hole * hole) * long
                })
                .sum();
            let solids = outline.solids(outline.size());
            assert_eq!(solids.len(), if bore == 0 { 3 } else { 36 });
            let volume: f64 = (solids.iter())
                .map(|p| ConvexHull::new(p.clone()).unwrap().volume().unwrap())
                .sum();
            assert!((volume - expected).abs() <= 1e-9, "{volume} {expected}");
            assert_eq!(Outline::parse(&outline.text()), Some(outline));
        }
        let thin = Lathe {
            sections: vec![[100, 100, 50]],
            bore: 95,
        };
        assert!(Outline::turned(thin).is_err());
        assert!(Outline::parse("TOUR|0|100,100").is_none());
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
            let outline = tidy(nodes).unwrap();
            let pieces = convex(&outline);
            assert!(pieces.len() <= most, "{nodes:?} : {}", pieces.len());
            let area: i32 = pieces.iter().map(|p| twice_area(p)).sum();
            assert_eq!(area, twice_area(&outline));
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
        assert!(Outline::new(&turned).is_some());
        assert_eq!(Outline::new(&turned), Outline::new(shapes[0].0));
        // Nœud papillon, et aller-retour.
        assert!(Outline::new(&[(0, 0), (4, 4), (4, 0), (0, 4)]).is_none());
        assert!(Outline::new(&[(0, 0), (4, 0), (2, 0), (2, 3)]).is_none());
    }

    fn cut(face: usize, hole: bool, depth: u16, nodes: &[Node]) -> Cut {
        Cut {
            face,
            hole,
            depth,
            nodes: nodes.to_vec(),
        }
    }

    /// Pavé de 1000 × 600 × 400 unités, découpé.
    fn block(cuts: Vec<Cut>) -> Plan {
        Plan {
            base: vec![(100, 100), (1100, 100), (1100, 700), (100, 700)],
            height: 400,
            cuts,
            fixed: false,
            cell: CELL,
        }
    }

    /// Volume en unités cubes.
    fn volume(plan: &Plan) -> f64 {
        let pieces = plan.pieces().unwrap();
        let of = |p: &Vec<DVec3>| ConvexHull::new(p.clone()).unwrap().volume().unwrap();
        pieces.iter().map(of).sum::<f64>() / UNIT.powi(3)
    }

    #[test]
    fn every_face_can_be_cut_and_pierced() {
        let whole = 1000.0 * 600.0 * 400.0;
        let square: &[Node] = &[(200, 100), (300, 100), (300, 200), (200, 200)];
        let near = |plan: Plan, removed: f64| {
            let found = whole - volume(&plan);
            assert!((found - removed).abs() <= 1e-6 * whole, "{found} {removed}");
        };
        // Faces dans l'ordre : dessus, dessous, puis gauche, bas, droite, haut du
        // contour, dont le premier sommet est en bas à gauche.
        let faces = Face::all(&tidy(&block(vec![]).base).unwrap(), 400);
        assert_eq!(faces.len(), 6);
        assert_eq!(faces[2].limit(), (1000, 400));
        assert_eq!(faces[3].limit(), (600, 400));
        // Traversant : la longueur de la matière derrière chaque face.
        near(block(vec![cut(0, true, 0, square)]), 1e4 * 400.0);
        near(block(vec![cut(2, true, 0, square)]), 1e4 * 600.0);
        near(block(vec![cut(3, true, 0, square)]), 1e4 * 1000.0);
        // Borgne ; le dessous se lit vu d'en dessous.
        for face in 2..6 {
            near(block(vec![cut(face, true, 50, square)]), 1e4 * 50.0);
        }
        let under: &[Node] = &[(1500, 200), (1600, 200), (1600, 300), (1500, 300)];
        near(block(vec![cut(1, true, 50, under)]), 1e4 * 50.0);
        // Deux trous qui se croisent dans la matière.
        let crossed = vec![cut(2, true, 0, square), cut(3, true, 0, square)];
        near(block(crossed), 1e4 * 1600.0 - 1e6);
        // Un pignon : les deux coins du haut partent sur toute la profondeur.
        let gable: &[Node] = &[(0, 0), (1000, 0), (1000, 200), (500, 400), (0, 200)];
        near(block(vec![cut(2, false, 0, gable)]), 1e5 * 600.0);
        near(block(vec![cut(2, false, 100, gable)]), 1e5 * 100.0);
        // Le tour entier ne retire rien.
        near(block(vec![cut(2, false, 0, &faces[2].whole())]), 0.0);
    }

    #[test]
    fn impossible_drawings_say_why() {
        let slot: &[Node] = &[(400, 0), (500, 0), (500, 400), (400, 400)];
        let split = block(vec![cut(2, true, 0, slot)]).pieces();
        assert_eq!(split, Err("L OBJET SERAIT COUPE EN PLUSIEURS"));
        let all: &[Node] = &[(0, 0), (1000, 0), (1000, 400), (0, 400)];
        let nothing = block(vec![cut(2, true, 0, all)]).pieces();
        assert_eq!(nothing, Err("IL NE RESTE RIEN DE L OBJET"));
        assert!(block(vec![cut(6, true, 0, slot)]).pieces().is_err());
    }

    #[test]
    fn a_curve_is_one_side() {
        // Un disque à 16 côtés : quatre quarts, dont le tableau est la corde.
        let disc: Vec<Node> = (0..16)
            .map(|i| {
                let angle = std::f64::consts::TAU * f64::from(i) / 16.0;
                let at = DVec2::splat(1000.0) + DVec2::from_angle(angle) * 800.0;
                (at.x.round() as u16, at.y.round() as u16)
            })
            .collect();
        let base = tidy(&disc).unwrap();
        let faces = Face::all(&base, 400);
        assert_eq!(faces.len(), 6);
        for face in &faces[2..] {
            assert!((face.size.x - 800.0 * 2f64.sqrt()).abs() < 3.0);
            assert!((face.bulge - 800.0 * (1.0 - 0.5f64.sqrt())).abs() < 3.0);
        }
        // Un trou borgne y commence au point le plus avancé.
        let square: &[Node] = &[(500, 100), (600, 100), (600, 200), (500, 200)];
        let plan = |cuts| Plan {
            base: base.clone(),
            ..block(cuts)
        };
        let removed = volume(&plan(vec![])) - volume(&plan(vec![cut(3, true, 100, square)]));
        assert!(removed > 0.9e6 && removed <= 1.001e6, "{removed}");
    }

    #[test]
    fn a_design_fits_its_box_around_its_centre_of_mass() {
        let square: &[Node] = &[(100, 100), (300, 100), (300, 300), (100, 300)];
        let made = Outline::made(block(vec![cut(2, true, 0, square)])).unwrap();
        assert!((made.plan().size() - DVec3::new(1.0, 0.6, 0.4)).length() <= 1e-12);
        let solids = made.solids(DVec3::new(2.0, 3.0, 4.0));
        let all = solids.concat();
        let low = all.iter().copied().fold(DVec3::INFINITY, DVec3::min);
        let high = all.iter().copied().fold(DVec3::NEG_INFINITY, DVec3::max);
        assert!((high - low - DVec3::new(2.0, 3.0, 4.0)).length() <= 1e-9);
        let (mut mass, mut moment) = (0.0, DVec3::ZERO);
        for solid in solids {
            let hull = ConvexHull::new(solid).unwrap();
            mass += hull.volume().unwrap();
            moment += hull.center_offset() * hull.volume().unwrap();
        }
        assert!((moment / mass).length() <= 1e-9);
        assert!((mass - 24.0 * 0.9).abs() <= 1e-9);
        // Le trou est à gauche : le centre de masse part à droite.
        assert!(high.x < 1.0);
    }

    #[test]
    fn outlines_read_back() {
        let square: &[Node] = &[(100, 100), (300, 100), (300, 300), (100, 300)];
        let mut plan = block(vec![cut(2, true, 0, square), cut(0, true, 120, square)]);
        plan.fixed = true;
        plan.cell = 25;
        for outline in [Outline::default(), Outline::made(plan).unwrap()] {
            assert_eq!(Outline::parse(&outline.text()), Some(outline));
        }
        // Le premier format, en cases.
        assert_eq!(Outline::parse("0,0;8,0;6,4;2,4"), Some(Outline::default()));
        for bad in [
            "",
            "0,0;1,1",
            "0,0;1,1;2,2",
            "0,0;21,0;0,5",
            "0,0;1;2,5",
            "0,0;900,0;0,900|0|100|LIBRE",
            "0,0;900,0;0,900|400|100|ROND",
            "0,0;900,0;0,900|400|1|LIBRE",
            "0,0;900,0;0,900|400|100|LIBRE|9,TROU,0,0,0;100,0;0,100",
        ] {
            assert!(Outline::parse(bad).is_none(), "{bad}");
        }
    }
}
