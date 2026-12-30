//! Volumes fermés entre des corps, trouvés par remplissage d'une grille. Voir
//! `.agents/knowledge/physics/thermodynamics/enclosed-gas.md`.
//!
//! Une maille est **franchissable** si son centre est à plus d'une demi-maille de tout
//! solide : une paroi ne se traverse donc jamais, même mince ou de biais, et une fente plus
//! étroite qu'une maille ne se franchit pas. Les mailles voisines comptent pour leur part
//! libre, qui varie continûment avec la position des corps ; l'aire de chaque face est la
//! dérivée de ce volume, pour que le travail de la pression soit celui du gaz.

use std::collections::{HashMap, HashSet};
use std::sync::Arc;

use engine_core::{Compute, DMat3, DQuat, DVec3};
use physics_fluids::Panels;

/// Demi-côté de la grille, en mailles autour du départ.
const SPAN: i32 = 72;
/// Mailles franchissables au plus : au-delà, le volume compte comme ouvert.
const MOST: usize = 60_000;
/// Côté d'une case de recherche des corps, en mailles.
const BIN: i32 = 6;
/// Mailles du bord mesurées ensemble ; le résultat ne dépend pas du nombre de fils.
const BLOCK: usize = 128;
/// Décalage de la grille, en mailles : une face posée juste entre deux mailles serait
/// comptée au hasard des arrondis.
const SHIFT: DVec3 = DVec3::new(0.377, 0.291, 0.433);
/// Épaisseur du joint supposé entre deux corps, en m : il comble autant de chaque fente.
pub const SEAL: f64 = 2e-3;
/// Enfoncement du point où le jeu est mesuré, en m.
const DEEP: f64 = 5e-4;

/// Corps qui peut fermer un volume.
#[derive(Debug, Clone)]
pub struct Wall {
    /// Forme.
    pub panels: Arc<Panels>,
    /// Place du corps.
    pub position: DVec3,
    /// Orientation du corps.
    pub orientation: DQuat,
    /// Coins d'une boîte qui le contient.
    pub low: DVec3,
    /// Coin haut.
    pub high: DVec3,
}

/// Morceau de paroi touché par le volume.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Face {
    /// Rang du corps ; `None` : le sol.
    pub wall: Option<usize>,
    /// Point d'appui, dans le monde.
    pub point: DVec3,
    /// Aire (m²) dirigée du volume vers le corps : multipliée par une surpression, c'est la
    /// force.
    pub area: DVec3,
}

/// Bout de fente ou de joint entre deux corps, le long de l'arête qu'ils forment.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Slit {
    /// Point du bord, dans le monde.
    pub point: DVec3,
    /// Rangs des deux corps ; `None` : le sol.
    pub walls: [Option<usize>; 2],
    /// Normale à la face le long de laquelle la fente s'enfonce.
    pub normal: DVec3,
    /// Direction de la sortie.
    pub out: DVec3,
    /// Longueur d'arête, en m.
    pub length: f64,
    /// Jeu entre les corps, en m ; négatif s'ils se recouvrent.
    pub gap: f64,
}

impl Slit {
    /// Aire ouverte (m²), joint déduit.
    pub fn area(&self) -> f64 {
        self.length * (self.gap - SEAL).max(0.0)
    }
}

/// Volume fermé.
#[derive(Debug, Clone, PartialEq)]
pub struct Cavity {
    /// En m³.
    pub volume: f64,
    /// Parois ; la somme des aires dirigées est nulle.
    pub faces: Vec<Face>,
    /// Fentes et joints entre les corps.
    pub slits: Vec<Slit>,
    /// Points bien à l'intérieur, pour le retrouver après un mouvement.
    pub inside: Vec<DVec3>,
    /// Centres des mailles franchissables, de bas en haut.
    pub cells: Vec<DVec3>,
    /// Côté des mailles, en m.
    pub side: f64,
    memory: Box<Memory>,
}

/// Ce qu'une mesure laisse à la suivante.
#[derive(Debug, Clone)]
struct Memory {
    walls: Vec<Wall>,
    ground: Option<f64>,
    grid: Grid,
    /// Par maille de `grid` : [`UNSEEN`], [`CORE`], [`SOLID`], ou [`EDGE`] plus son rang dans
    /// `edges`, et [`SOLID`] plus ce rang si elle touche une maille franchissable par une face.
    marks: Vec<u32>,
    edges: Vec<Edge>,
    /// Faces avant [`balance`].
    faces: Vec<Face>,
    slits: Vec<Slit>,
}

/// Deux mesures du même volume sont égales, d'où qu'elles viennent.
impl PartialEq for Memory {
    fn eq(&self, _: &Self) -> bool {
        true
    }
}

/// Boîte de mailles.
#[derive(Debug, Clone, Copy)]
struct Grid {
    from: Cell,
    size: Cell,
}

impl Grid {
    fn place(&self, c: Cell) -> Option<usize> {
        let [x, y, z]: Cell = std::array::from_fn(|a| c[a] - self.from[a]);
        let inside = |k: i32, a: usize| (0..self.size[a]).contains(&k);
        (inside(x, 0) && inside(y, 1) && inside(z, 2))
            .then(|| (x + self.size[0] * (y + self.size[1] * z)) as usize)
    }
}

/// Mesure d'une maille du bord.
#[derive(Debug, Clone, Copy)]
struct Edge {
    /// Parts libres (m³), une par côté d'où elle est vue : trois directions deux à deux à
    /// plus de 120° au plus.
    parts: [f64; 3],
    /// Distance (m) au-delà de laquelle un corps n'y change rien.
    reach: f64,
    /// Mailles franchissables autour, un bit chacune.
    around: u32,
    /// Fin de ses faces et de ses fentes ; elles commencent où finissent celles d'avant.
    ends: [usize; 2],
}

/// Mailles mesurées ensemble.
#[derive(Default)]
struct Block {
    edges: Vec<Edge>,
    faces: Vec<Face>,
    slits: Vec<Slit>,
}

/// Mesure précédente, et ce qui a bougé depuis.
struct Before<'a> {
    memory: &'a Memory,
    /// Boîtes des corps apparus, partis ou déplacés, avant et après.
    changed: Vec<[DVec3; 2]>,
    /// Nouveau rang de chaque corps resté en place.
    ranks: Vec<Option<usize>>,
}

impl Before<'_> {
    /// Vrai si aucun corps à `reach` (m) de `x` au plus n'a changé.
    fn is_quiet(&self, x: DVec3, reach: f64) -> bool {
        (self.changed.iter())
            .all(|&[low, high]| x.clamp(low, high).distance_squared(x) > reach * reach)
    }

    fn renamed(&self, wall: Option<usize>) -> Option<usize> {
        wall.and_then(|rank| self.ranks[rank])
    }
}

/// Voisines d'une maille, elle comprise.
fn around(c: Cell) -> impl Iterator<Item = Cell> {
    (0..27).map(move |k| [c[0] + k % 3 - 1, c[1] + k / 3 % 3 - 1, c[2] + k / 9 - 1])
}

const UNSEEN: u32 = 0;
/// Maille franchissable.
const CORE: u32 = 1;
/// Maille du bord : ce nombre plus son rang.
const EDGE: u32 = 2;
/// Bit d'une maille du bord dont on sait qu'elle n'est pas franchissable.
const SOLID: u32 = 1 << 31;

impl Cavity {
    /// Aire des fentes entre les corps, en m².
    pub fn leak(&self) -> f64 {
        self.slits.iter().map(Slit::area).sum()
    }

    /// Hauteurs (m) du point le plus bas et du plus haut.
    pub fn heights(&self) -> [f64; 2] {
        (self.faces.iter()).fold([f64::INFINITY, f64::NEG_INFINITY], |[low, high], f| {
            [low.min(f.point.z), high.max(f.point.z)]
        })
    }

    /// Hauteur (m) de la surface d'un liquide de volume `liquid` (m³) au repos.
    pub fn level(&self, liquid: f64) -> f64 {
        let [low, high] = self.heights();
        let all = self.cells.len() as f64;
        let mut wanted = (liquid / self.volume).clamp(0.0, 1.0) * all;
        let layers = || self.cells.chunk_by(|a, b| a.z == b.z);
        let count = layers().count() as f64;
        let mut filled = 0.0;
        for layer in layers() {
            let here = layer.len() as f64;
            if wanted <= here {
                filled += wanted / here;
                break;
            }
            wanted -= here;
            filled += 1.0;
        }
        low + (high - low) * filled / count
    }

    /// Vrai si une maille est dans la colonne de `x`, entre les hauteurs `low` et `high` (m).
    pub fn crosses(&self, x: DVec3, [low, high]: [f64; 2]) -> bool {
        let near = |a: f64, b: f64| (a - b).abs() <= 0.5 * self.side;
        // Rangées de bas en haut.
        let first = self.cells.partition_point(|c| c.z < low - self.side);
        (self.cells[first..].iter())
            .take_while(|c| c.z <= high + self.side)
            .any(|c| near(c.x, x.x) && near(c.y, x.y))
    }
}

/// Résultat du suivi d'un volume.
#[derive(Debug, Clone, PartialEq)]
pub enum Trace {
    /// Toujours fermé.
    Closed(Cavity),
    /// Il communique avec le dehors, ou il est trop grand.
    Open,
    /// Plus aucune maille franchissable : il est écrasé, ou trop petit.
    Lost,
}

type Cell = [i32; 3];

/// Partie entière de chaque coordonnée.
fn whole(x: DVec3) -> Cell {
    x.to_array().map(|c| c.floor() as i32)
}

/// Distance d'un point à un corps, et normale sortante du corps.
#[derive(Clone, Copy)]
struct Gap {
    distance: f64,
    normal: DVec3,
    wall: Option<usize>,
}

/// Corps rangés pour chercher les volumes, avec une taille de maille.
pub struct Enclosure<'a> {
    walls: &'a [Wall],
    /// Hauteur du sol.
    ground: Option<f64>,
    side: f64,
    bins: HashMap<Cell, Vec<usize>>,
    low: DVec3,
    high: DVec3,
    compute: Compute,
}

impl<'a> Enclosure<'a> {
    /// Mailles de `side` (m). Les volumes plus étroits que deux mailles sont invisibles, et
    /// les ouvertures plus étroites qu'une maille sont des fentes.
    pub fn new(walls: &'a [Wall], ground: Option<f64>, side: f64) -> Self {
        let mut bins: HashMap<Cell, Vec<usize>> = HashMap::new();
        let mut low = DVec3::INFINITY;
        let mut high = DVec3::NEG_INFINITY;
        for (rank, wall) in walls.iter().enumerate() {
            (low, high) = (low.min(wall.low), high.max(wall.high));
            let size = side * f64::from(BIN);
            let [from, to] =
                [wall.low - 2.5 * side, wall.high + 2.5 * side].map(|x| whole(x / size));
            for x in from[0]..=to[0] {
                for y in from[1]..=to[1] {
                    for z in from[2]..=to[2] {
                        bins.entry([x, y, z]).or_default().push(rank);
                    }
                }
            }
        }
        Self {
            walls,
            ground,
            side,
            bins,
            low,
            high,
            compute: Compute::serial(),
        }
    }

    /// Mesure sur plusieurs fils : même résultat.
    pub fn with_compute(mut self, compute: Compute) -> Self {
        self.compute = compute;
        self
    }

    fn center(&self, cell: Cell) -> DVec3 {
        (DVec3::from_array(cell.map(f64::from)) + SHIFT) * self.side
    }

    fn cell(&self, x: DVec3) -> Cell {
        whole(x / self.side - SHIFT + 0.5)
    }

    /// Corps proches de `x`, à deux mailles et demie au plus.
    fn gaps(&self, x: DVec3, out: &mut Vec<Gap>) {
        out.clear();
        out.extend(self.within(x, 2.5));
    }

    /// Corps dont la boîte est à `reach` mailles de `x` au plus, et le sol.
    fn within(&self, x: DVec3, reach: f64) -> impl Iterator<Item = Gap> {
        let ground = self.ground.map(|z| Gap {
            distance: x.z - z,
            normal: DVec3::Z,
            wall: None,
        });
        let far = (reach * self.side).powi(2);
        let bin = whole(x / (self.side * f64::from(BIN)));
        let around = self.bins.get(&bin).into_iter().flatten();
        let near = around.filter_map(move |&rank| {
            let wall = &self.walls[rank];
            if x.clamp(wall.low, wall.high).distance_squared(x) > far {
                return None;
            }
            let back = wall.orientation.inverse();
            let local = back * (x - wall.position);
            let (distance, normal) = wall.panels.distance(local);
            Some(Gap {
                distance,
                normal: wall.orientation * normal,
                wall: Some(rank),
            })
        });
        ground.into_iter().chain(near)
    }

    fn is_free(&self, cell: Cell) -> bool {
        // Un corps est au moins aussi loin que sa boîte : les autres ne gênent pas.
        self.within(self.center(cell), 0.5)
            .all(|gap| gap.distance > 0.5 * self.side)
    }

    /// Volumes fermés autour des points `from`, chacun une fois.
    pub fn search(&self, from: &[DVec3]) -> Vec<Cavity> {
        let mut found = Vec::new();
        let mut known = HashSet::new();
        // Mailles reliées au dehors : un remplissage qui en rejoint une s'arrête là.
        let mut outside = HashSet::new();
        for &x in from {
            if known.contains(&self.cell(x)) {
                continue;
            }
            let (cells, closed, escaped) = self.fill(&[x], &outside, None);
            known.extend(cells.iter().copied());
            if escaped {
                outside.extend(cells.iter().copied());
            }
            if closed && !cells.is_empty() {
                found.push(self.measure(&cells, None));
            }
        }
        found
    }

    /// Suit un volume dont on connaît des points `inside`.
    pub fn trace(&self, inside: &[DVec3]) -> Trace {
        self.retrace(inside, None)
    }

    /// Mesure de nouveau un volume : même résultat que [`Self::trace`] depuis ses points, en
    /// ne recalculant que les mailles proches d'un corps qui a bougé.
    pub fn follow(&self, cavity: &Cavity) -> Trace {
        let memory = &cavity.memory;
        let same = |a: &Wall, b: &Wall| {
            Arc::ptr_eq(&a.panels, &b.panels)
                && (a.position, a.orientation, a.low, a.high)
                    == (b.position, b.orientation, b.low, b.high)
        };
        if cavity.side != self.side || memory.ground != self.ground {
            return self.trace(&cavity.inside);
        }
        // Les corps restés en place gardent leur ordre : à distance égale, il décide.
        let mut ranks = vec![None; memory.walls.len()];
        let mut changed = Vec::new();
        let mut next = 0;
        for (rank, wall) in self.walls.iter().enumerate() {
            match (next..ranks.len()).find(|&old| same(&memory.walls[old], wall)) {
                Some(old) => {
                    ranks[old] = Some(rank);
                    next = old + 1;
                }
                None => changed.push([wall.low, wall.high]),
            }
        }
        let gone = memory.walls.iter().zip(&ranks).filter(|(_, r)| r.is_none());
        changed.extend(gone.map(|(wall, _)| [wall.low, wall.high]));
        let before = Before {
            memory,
            changed,
            ranks,
        };
        self.retrace(&cavity.inside, Some(&before))
    }

    fn retrace(&self, inside: &[DVec3], before: Option<&Before<'_>>) -> Trace {
        match self.fill(inside, &HashSet::new(), before) {
            (_, false, _) => Trace::Open,
            (cells, true, _) if cells.is_empty() => Trace::Lost,
            (cells, true, _) => Trace::Closed(self.measure(&cells, before)),
        }
    }

    /// [`Self::is_free`], repris de la mesure précédente quand rien n'a bougé là.
    fn is_open(&self, cell: Cell, before: Option<&Before<'_>>) -> bool {
        let known = before.and_then(|before| {
            let mark = before.memory.marks[before.memory.grid.place(cell)?];
            let known = mark == CORE || mark & SOLID != 0;
            (known && before.is_quiet(self.center(cell), self.side)).then_some(mark == CORE)
        });
        known.unwrap_or_else(|| self.is_free(cell))
    }

    /// Mailles franchissables reliées au premier départ qui en est une, et vrai si le
    /// volume est fermé. Le dernier vrai : il communique avec le dehors, ce qui vaut pour
    /// tout départ, à la différence d'un volume trop grand pour la grille. `outside` : mailles
    /// dont on sait déjà qu'elles y communiquent.
    fn fill(
        &self,
        from: &[DVec3],
        outside: &HashSet<Cell>,
        before: Option<&Before<'_>>,
    ) -> (Vec<Cell>, bool, bool) {
        let Some(start) = (from.iter())
            .map(|&x| self.cell(x))
            .find(|&cell| self.is_open(cell, before))
        else {
            return (Vec::new(), true, false);
        };
        let wide = 2 * SPAN as usize + 1;
        let mut seen = vec![false; wide * wide * wide];
        let place = |cell: Cell| {
            let [x, y, z]: Cell = std::array::from_fn(|a| cell[a] - start[a] + SPAN);
            let inside = |k: i32| (0..=2 * SPAN).contains(&k);
            (inside(x) && inside(y) && inside(z))
                .then(|| x as usize + wide * (y as usize + wide * z as usize))
        };
        let mut cells = vec![start];
        seen[wide * wide * wide / 2] = true;
        let mut next = 0;
        while next < cells.len() {
            let cell = cells[next];
            next += 1;
            for a in 0..3 {
                for step in [-1, 1] {
                    let mut beside = cell;
                    beside[a] += step;
                    let Some(place) = place(beside) else {
                        return (cells, false, false);
                    };
                    if std::mem::replace(&mut seen[place], true) {
                        continue;
                    }
                    if outside.contains(&beside) {
                        return (cells, false, true);
                    }
                    if !self.is_open(beside, before) {
                        continue;
                    }
                    let x = self.center(beside);
                    let out = x.cmplt(self.low).any() || x.cmpgt(self.high).any();
                    if out || cells.len() >= MOST {
                        return (cells, false, out);
                    }
                    cells.push(beside);
                }
            }
        }
        (cells, true, false)
    }

    fn measure(&self, cells: &[Cell], before: Option<&Before<'_>>) -> Cavity {
        let h = self.side;
        // Mailles du bord, et les mailles franchissables d'où on les voit.
        // Dans une boîte pleine : bien plus rapide qu'une table de hachage.
        let from: Cell = std::array::from_fn(|a| cells.iter().map(|c| c[a]).min().unwrap_or(0) - 1);
        let size: Cell =
            std::array::from_fn(|a| cells.iter().map(|c| c[a]).max().unwrap_or(0) + 2 - from[a]);
        let grid = Grid { from, size };
        let place = |c: Cell| {
            let [x, y, z]: Cell = std::array::from_fn(|a| c[a] - from[a]);
            (x + size[0] * (y + size[1] * z)) as usize
        };
        let mut marks = vec![UNSEEN; size.iter().map(|&s| s as usize).product()];
        for &cell in cells {
            marks[place(cell)] = CORE;
        }
        let mut border = Vec::new();
        for &cell in cells {
            for (k, beside) in around(cell).enumerate() {
                let mark = &mut marks[place(beside)];
                if *mark == UNSEEN {
                    *mark = EDGE + border.len() as u32;
                    border.push(beside);
                }
                // Le remplissage l'a essayée : elle touche par une face.
                if *mark != CORE && matches!(k, 4 | 10 | 12 | 14 | 16 | 22) {
                    *mark |= SOLID;
                }
            }
        }
        let inside = |c: &Cell| grid.place(*c).is_some_and(|k| marks[k] == CORE);
        let pattern = |c: Cell| {
            (around(c).enumerate()).fold(0, |bits, (k, c)| bits | u32::from(inside(&c)) << k)
        };
        // Mesure précédente de chaque maille, si elle vaut encore.
        let kept: Vec<Option<usize>> = (border.iter())
            .map(|&cell| {
                let before = before?;
                let memory = before.memory;
                let mark = memory.marks[memory.grid.place(cell)?] & !SOLID;
                let rank = mark.checked_sub(EDGE)? as usize;
                let edge = &memory.edges[rank];
                (before.is_quiet(self.center(cell), edge.reach) && edge.around == pattern(cell))
                    .then_some(rank)
            })
            .collect();
        let new: Vec<Cell> = (border.iter().zip(&kept))
            .filter(|(_, kept)| kept.is_none())
            .map(|(&cell, _)| cell)
            .collect();
        let blocks: Vec<&[Cell]> = new.chunks(BLOCK).collect();
        let blocks =
            (self.compute).map_from(2, blocks.len(), |k| self.edges(blocks[k], inside, pattern));
        let mut measured =
            (blocks.iter()).flat_map(|block| (0..block.edges.len()).map(move |k| (block, k)));
        let mut all = Block::default();
        for kept in &kept {
            if let (Some(rank), Some(before)) = (*kept, before) {
                let memory = before.memory;
                all.take(&memory.edges, &memory.faces, &memory.slits, rank, |wall| {
                    before.renamed(wall)
                });
            } else if let Some((block, rank)) = measured.next() {
                all.take(&block.edges, &block.faces, &block.slits, rank, |wall| wall);
            }
        }
        // Par paquets fixes : la somme ne dépend pas de ce qui est repris.
        let volume = (all.edges.chunks(BLOCK))
            .map(|edges| edges.iter().flat_map(|e| e.parts).fold(0.0, |a, b| a + b))
            .fold(cells.len() as f64 * h.powi(3), |a, b| a + b);
        let (mut faces, slits) = (all.faces.clone(), all.slits.clone());
        balance(&mut faces);
        let mut centers: Vec<DVec3> = cells.iter().map(|&cell| self.center(cell)).collect();
        centers.sort_by(|a, b| a.z.total_cmp(&b.z));
        let stride = cells.len().div_ceil(24);
        // Le remplissage part du centre : les premières mailles sont les plus sûres.
        let inside = (cells.iter().step_by(stride))
            .map(|&cell| self.center(cell))
            .collect();
        Cavity {
            volume,
            faces,
            slits,
            inside,
            cells: centers,
            side: h,
            memory: Box::new(Memory {
                walls: self.walls.to_vec(),
                ground: self.ground,
                grid,
                marks,
                edges: all.edges,
                faces: all.faces,
                slits: all.slits,
            }),
        }
    }

    /// Part libre de ces mailles du bord, leurs faces et leurs fentes. `inside` : vrai pour
    /// une maille franchissable ; `pattern` : celles qui entourent une maille.
    fn edges(
        &self,
        border: &[Cell],
        inside: impl Fn(&Cell) -> bool,
        pattern: impl Fn(Cell) -> u32,
    ) -> Block {
        let h = self.side;
        let mut out = Block::default();
        // Corps vus de chaque maille franchissable : plusieurs mailles du bord s'en servent.
        let mut seen: HashMap<Cell, Vec<Gap>> = HashMap::new();
        let mut gaps = Vec::new();
        let mut probe = Vec::new();
        for &cell in border {
            let mut eyes: Vec<Cell> = around(cell).filter(|c| inside(c)).collect();
            let x = self.center(cell);
            let far = |eye: &Cell| -> i32 { (0..3).map(|a| (eye[a] - cell[a]).pow(2)).sum() };
            eyes.sort_by_key(|eye| (far(eye), *eye));
            // Une maille coupée par une cloison mince est vue de ses deux côtés.
            let mut sides: Vec<DVec3> = Vec::new();
            let mut parts = [0.0; 3];
            // Ce que la mesure de cette maille a regardé.
            let mut reach = h;
            for eye in eyes {
                if sides.len() == 1 && far(&eye) > 1 {
                    break;
                }
                // Chaque corps est remplacé par le plan de sa face la plus proche de la maille
                // franchissable : exact pour une face plane, même mince, et de l'autre côté.
                let known = seen.entry(eye).or_insert_with(|| {
                    let mut all = Vec::new();
                    self.gaps(self.center(eye), &mut all);
                    all
                });
                gaps.clone_from(known);
                let eye = self.center(eye);
                reach = reach.max(x.distance(eye) + 2.6 * h);
                for gap in &mut gaps {
                    gap.distance += gap.normal.dot(x - eye);
                }
                gaps.sort_by(|a, b| a.distance.total_cmp(&b.distance));
                // Un corps par direction, le plus proche : dans un coin, les parts libres se
                // multiplient.
                let mut around: Vec<Gap> = Vec::new();
                for gap in gaps.iter().take_while(|gap| gap.distance <= 0.5 * h) {
                    if around.len() < 3
                        && around.iter().all(|g| g.normal.dot(gap.normal).abs() < 0.5)
                    {
                        around.push(*gap);
                    }
                }
                let Some(first) = around.first() else {
                    // Rien ici : la maille est tout entière dans le volume.
                    if sides.is_empty() {
                        parts[0] = h.powi(3);
                    }
                    break;
                };
                if sides.iter().any(|n| n.dot(first.normal) > -0.5) {
                    continue;
                }
                sides.push(first.normal);
                let front = x
                    + (around.iter())
                        .map(|gap| (DEEP - gap.distance).max(0.0) * gap.normal)
                        .sum::<DVec3>();
                let share = |gap: &Gap| (0.5 + gap.distance / h).clamp(0.0, 1.0);
                parts[sides.len() - 1] = h.powi(3) * around.iter().map(share).product::<f64>();
                let edge = |gap: &Gap| gap.distance > -0.5 * h && gap.distance <= 0.5 * h;
                for (k, gap) in around.iter().enumerate() {
                    let others = |skip: &[usize]| -> f64 {
                        (around.iter().enumerate())
                            .filter(|(i, _)| !skip.contains(i))
                            .map(|(_, gap)| share(gap))
                            .product()
                    };
                    if !edge(gap) {
                        continue;
                    }
                    let area = h * h * others(&[k]);
                    if area > 0.0 {
                        // Au milieu de la part libre : au centre de la maille, un bord coupé
                        // donnerait un couple parasite.
                        let middle: DVec3 = (around.iter().enumerate())
                            .filter(|(i, gap)| *i != k && edge(gap))
                            .map(|(_, gap)| 0.5 * (0.5 * h - gap.distance) * gap.normal)
                            .sum();
                        out.faces.push(Face {
                            wall: gap.wall,
                            point: x + middle - gap.distance * gap.normal,
                            area: -area * gap.normal,
                        });
                    }
                    for (j, other) in around.iter().enumerate().skip(k + 1) {
                        if edge(other) {
                            let length = h * others(&[k, j]);
                            if length == 0.0 {
                                continue;
                            }
                            // Du côté où elle est ouverte.
                            let mut wide = |on, past| {
                                let (width, point) = self.slit(front, on, past, &mut probe);
                                reach = reach.max(x.distance(point) + 1.1 * h);
                                (width, on, past)
                            };
                            let one = wide(gap, other);
                            let two = wide(other, gap);
                            let (width, on, past) = if two.0 > one.0 { two } else { one };
                            out.slits.push(Slit {
                                point: front - on.distance.max(DEEP) * on.normal,
                                walls: [on.wall, past.wall],
                                normal: on.normal,
                                out: -past.normal,
                                length,
                                gap: width,
                            });
                        }
                    }
                }
            }
            out.edges.push(Edge {
                parts,
                reach,
                around: pattern(cell),
                ends: [out.faces.len(), out.slits.len()],
            });
        }
        out
    }

    /// Jeu (m) entre le corps `past` et la face de `on`, le long de l'arête qu'ils forment.
    /// `front` : point du volume devant leurs deux faces. Rend aussi le point sondé.
    fn slit(&self, front: DVec3, on: &Gap, past: &Gap, gaps: &mut Vec<Gap>) -> (f64, DVec3) {
        // Sur la face de `on`, un peu au-delà de celle de `past` : dans la fente s'il y en a.
        let point = front
            - on.distance.max(DEEP) * on.normal
            - (past.distance.max(DEEP) + DEEP) * past.normal;
        gaps.clear();
        gaps.extend(self.within(point, 1.0));
        let width = (gaps.iter())
            .filter(|gap| gap.wall != on.wall)
            .map(|gap| gap.distance)
            .fold(self.side, f64::min);
        (width, point)
    }
}

impl Block {
    /// Ajoute la maille `rank` d'une autre mesure, dont les corps changent de rang.
    fn take(
        &mut self,
        edges: &[Edge],
        faces: &[Face],
        slits: &[Slit],
        rank: usize,
        renamed: impl Fn(Option<usize>) -> Option<usize>,
    ) {
        let edge = edges[rank];
        let from = rank.checked_sub(1).map_or([0, 0], |k| edges[k].ends);
        (self.faces).extend(faces[from[0]..edge.ends[0]].iter().map(|face| Face {
            wall: renamed(face.wall),
            ..*face
        }));
        (self.slits).extend(slits[from[1]..edge.ends[1]].iter().map(|slit| Slit {
            walls: slit.walls.map(&renamed),
            ..*slit
        }));
        self.edges.push(Edge {
            ends: [self.faces.len(), self.slits.len()],
            ..edge
        });
    }
}

/// Annule la somme des aires et de leurs moments par la plus petite retouche : une surface
/// fermée ne se pousse pas elle-même, et la grille laisse un petit reste.
fn balance(faces: &mut [Face]) {
    let total: f64 = faces.iter().map(|f| f.area.length()).sum();
    if total == 0.0 {
        return;
    }
    let center = faces
        .iter()
        .map(|f| f.area.length() * f.point)
        .sum::<DVec3>()
        / total;
    let shift = -faces.iter().map(|f| f.area).sum::<DVec3>() / total;
    let mut spread = DMat3::ZERO;
    let mut turn = DVec3::ZERO;
    for face in faces.iter() {
        let (arm, weight) = (face.point - center, face.area.length());
        turn += arm.cross(face.area);
        spread += weight
            * (DMat3::from_diagonal(DVec3::splat(arm.length_squared()))
                - DMat3::from_cols(arm * arm.x, arm * arm.y, arm * arm.z));
    }
    let twist = if spread.determinant() > 0.0 {
        -(spread.inverse() * turn)
    } else {
        DVec3::ZERO
    };
    for face in faces {
        let weight = face.area.length();
        face.area += weight * (shift + twist.cross(face.point - center));
    }
}
