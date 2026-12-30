//! Les aimants, le fer qu'ils attirent et les courants, dans toutes les scènes. Un moteur ou un
//! générateur n'est pas une pièce : un courant près d'un aimant est poussé, et un métal qui
//! bouge près d'un aimant pousse un courant. Voir
//! `.agents/knowledge/physics/electromagnetism/magnetism.md`.

use std::collections::{BTreeMap, BTreeSet, VecDeque};

use std::sync::{Arc, Mutex, PoisonError};

use engine_core::quantities::{Force, Time};
use engine_core::{
    BodyId, BodyState, DMat3, DQuat, DVec3, ForceModel, Primitive, Shape, SimulationError,
};
use physics_electromagnetism::{
    Bit, Couplings, MU_0, Magnetism, Slab, current_field, field_of, magnetize, pull,
};
use physics_fluids::Panels;
use physics_structures::PartId;

use super::circuit::{Bar, block};
use super::{Drawn, Mesh, Object, Scene, TIME_STEP, Visual, bounds, burst, compute};

/// Courant (A) à partir duquel il aimante le fer et pousse les autres courants.
const STRONG: f64 = 10.0;
/// Portée d'une source, en fois sa taille, et au moins (m).
const REACH: f64 = 4.0;
const NEAREST: f64 = 0.3;
/// Pièces attirées suivies au plus, les plus proches d'abord.
const FOLLOWED: usize = 10;
/// Calculs lourds et indépendants à partir desquels plusieurs fils se les partagent.
pub(super) const SPREAD: usize = 4;
/// Mailles confiées à un fil d'un coup.
const CELLS: usize = 32;
/// Déplacement (m) et rotation (rad) sous lesquels rien n'a changé.
const MOVED: f64 = 2e-5;
/// Pas entre deux calculs quand seuls des courants changent.
const EVERY: u32 = 12;
/// Tours de calcul de l'aimantation au plus ; bien moins quand peu de choses ont bougé.
const ROUNDS: usize = 60;
/// Aimantation gardée (T, fois `µ₀`) à partir de laquelle du fer attire à son tour.
const REMAINS: f64 = 0.05;
/// Force, en part du poids, qui ne vaut pas de réveiller une pièce.
const WEAK: f64 = 0.02;
/// Part pleine de sa boîte au-dessus de laquelle une pièce est un pavé.
const FULL: f64 = 0.98;
/// Vitesse relative (m/s) sous laquelle un aimant n'agite plus un métal.
const SLOW: f64 = 3e-3;
/// Déplacement (m) qu'une force peut donner en un pas à une pièce libre : au-delà, elle
/// sauterait par-dessus l'endroit où la force change de sens. Au contact, cette limite monte à
/// chaque pas jusqu'à disparaître.
const HOP: f64 = 4e-3;
/// Deux pièces qui se touchent par une arête sont calées si l'une n'a pas bougé de tant (m, puis
/// rad) par rapport à l'autre pendant ce nombre de pas : le contact peut en figer deux un instant.
const WEDGED: (f64, f64, u32) = (1e-3, 0.02, 30);
/// Masse d'un appui, en fois celle de la pièce calée : deux aimants légers emmêlés seraient projetés.
const SUPPORTING: f64 = 10.0;
/// Points de contact à partir desquels deux pièces sont posées face contre face.
const FLAT: usize = 3;
const TIGHTER: f64 = 1.2;
/// Déplacement permis au plus au contact (m), soit près de 150 fois le poids de la pièce la plus
/// légère. Au-delà, le moteur de contact ne tient pas un tas serré et le relance : mesuré.
const TIGHTEST: f64 = 0.1;
/// Un bloc est vu comme un dipôle par un métal à plus de deux demi-diagonales, et si le carré de la
/// distance dépasse tant de fois l'écart entre les carrés de ses demi-côtés : 7 % d'erreur au plus
/// pour un aimant plat, 2 % pour un cube.
const UNEVEN: f64 = 20.0;
/// Portée d'un aimant sur un métal qui bouge et sur un fort courant, en fois sa demi-diagonale.
const STIRRING: f64 = 3.0;
const PUSHING: f64 = 8.0;
/// Courant (A) à partir duquel deux conducteurs se poussent : 100 A chacun à 5 cm font 0,04 N/m.
const PINCHING: f64 = 100.0;
/// Changement de courant, déplacement (m) et rotation (rad) qui font refaire cette force.
const EASED: f64 = 0.02;
const SHIFTED: f64 = 1e-3;
/// Rotation (rad) d'un conducteur au-delà de laquelle ce que les autres lui font est refait.
const TURNED: f64 = 0.1;
/// Part de son mouvement qu'un corps perdrait en un pas, au-delà de laquelle son freinage est
/// calculé pour ses six mouvements à la fois, et couples de corps au plus résolus ensemble.
const STIFF: f64 = 0.2;
const TOGETHER: usize = 4;
/// Part du champ le plus fort sous laquelle un second aimant ne compte pas dans un métal agité.
const FAINT: f64 = 0.1;
/// Freinage (m/s²) trop faible pour être calculé, et masse volumique (kg/m³) la plus faible d'une
/// pièce aimantée, celle de la ferrite.
const NEGLIGIBLE: f64 = 0.1;
const LIGHT: f64 = 4.8e3;
/// Coupes d'une pièce attirée, en fois la taille de la source : le long de la face, en profondeur.
type Marks = [&'static [f64]; 2];
const FINE: Marks = [&[0.2, 0.5, 1.2], &[0.2, 0.7]];
const COARSE: Marks = [&[0.5], &[0.2]];
/// Cran des coupes quand la source glisse, et taille d'une grande pièce, en fois la source.
const NOTCH: f64 = 0.05;
const LARGE: f64 = 2.5;
/// Grandes pièces, les plus proches d'abord, coupées finement quel que soit leur nombre.
const PLATES: usize = 2;
/// Lignes de champ dessinées par aimant, leurs points, et l'écart entre deux (m).
const LINES: usize = 9;
const POINTS: usize = 36;
const STRIDE: f64 = 0.012;

/// Une pièce, sa force (N) et le moment autour de son centre (N·m).
type Push = (PartId, [DVec3; 2]);
/// Force (N) et moment (N·m) autour de son centre que chaque métal reçoit de chaque aimant.
type Born = BTreeMap<(PartId, PartId), [DVec3; 2]>;

/// Ce qu'un corps mobile subit pendant le prochain pas.
#[derive(Debug, Clone, Copy)]
struct Pushed {
    /// Sa forme et où il est : une loi de force ne reçoit pas le numéro du corps.
    shape: usize,
    position: DVec3,
    force: DVec3,
    moment: DVec3,
}

/// Ce qui distingue une forme d'une autre : son adresse, jamais lue.
fn address(shape: &dyn Shape) -> usize {
    std::ptr::from_ref(shape).cast::<()>().addr()
}

/// Les forces magnétiques vues par le moteur physique : un champ, comme la gravité. Données en
/// impulsions, elles passeraient pour des chocs et feraient rebondir ce qui est collé.
#[derive(Debug, Clone, Default)]
struct Pull(Arc<Mutex<Vec<Pushed>>>);

impl Pull {
    fn set(&self, pushes: Vec<Pushed>) {
        *self.0.lock().unwrap_or_else(PoisonError::into_inner) = pushes;
    }

    /// La position seule tromperait : c'est celle prévue en fin de pas, qui peut dépasser l'aimant
    /// voisin. Elle ne départage que des corps qui partagent la même forme.
    fn find(&self, body: &BodyState<'_>) -> Option<Pushed> {
        let (x, shape) = (body.particle.position().0, address(body.shape?));
        let pushes = self.0.lock().unwrap_or_else(PoisonError::into_inner);
        (pushes.iter())
            .filter(|push| push.shape == shape)
            .min_by(|a, b| a.position.distance(x).total_cmp(&b.position.distance(x)))
            .copied()
    }
}

impl ForceModel for Pull {
    fn force(&self, body: &BodyState<'_>, _: Time) -> Force {
        Force(self.find(body).map_or(DVec3::ZERO, |push| push.force))
    }

    fn torque(&self, body: &BodyState<'_>, _: Time) -> DVec3 {
        self.find(body).map_or(DVec3::ZERO, |push| push.moment)
    }
}

/// Une pièce aimantée ou attirée.
struct Piece {
    /// Rang de ses blocs dans la liste.
    slabs: std::ops::Range<usize>,
    pose: (DVec3, DQuat),
    /// Vrai si elle a bougé depuis le calcul d'avant.
    moved: bool,
    /// Induction rémanente, en T ; aucune pour une matière attirée.
    remanence: Option<f64>,
    /// Le pavé qui contient la pièce, aimanté comme elle.
    whole: Slab,
}

/// Induction (T) d'une pièce dans chaque maille d'un métal, et ce dont elle dépend.
struct Seen {
    stamp: u64,
    poses: [(DVec3, DQuat); 2],
    moment: DVec3,
    fields: Vec<DVec3>,
}

/// Un conducteur qui en pousse d'autres : son courant, sa place, et ce qu'il subit.
struct Pinched {
    part: PartId,
    current: f64,
    pose: (DVec3, DQuat),
    push: [DVec3; 2],
}

/// Un corps aimanté, et les métaux d'un autre corps qui le freinent ; aucun corps s'ils sont tenus.
#[derive(Debug, Clone, PartialEq)]
struct Brake {
    magnet: BodyId,
    other: Option<BodyId>,
    metals: Vec<PartId>,
}

/// Un corps libre : centre, orientation, masse (kg) et inverse de son inertie, dans son repère.
struct Light {
    center: DVec3,
    turn: DQuat,
    mass: f64,
    inverse: DMat3,
}

/// Le mouvement d'une pièce pendant un pas.
#[derive(Clone, Copy)]
struct Motion {
    /// Centre de son corps, vitesse de ce centre (m/s) et rotation (rad/s).
    center: DVec3,
    speed: DVec3,
    spin: DVec3,
    /// Ce que la gravité y ajoutera, si rien ne la touche.
    drift: DVec3,
}

impl Motion {
    fn at(&self, x: DVec3) -> DVec3 {
        self.speed + self.drift + self.spin.cross(x - self.center)
    }
}

/// Ce que des métaux opposent aux mouvements d'un groupe de corps, et où ils étaient alors.
struct Drag {
    group: Vec<Brake>,
    poses: Vec<(DVec3, DQuat)>,
    /// Six lignes (force, moment) et six colonnes (vitesse, rotation) par couple de corps.
    matrix: Vec<Vec<f64>>,
}

/// Résout `lines · x = right` par élimination, avec pivots.
fn eliminate(mut lines: Vec<Vec<f64>>, mut right: Vec<f64>) -> Option<Vec<f64>> {
    let n = right.len();
    for k in 0..n {
        let best = (k..n).max_by(|&i, &j| lines[i][k].abs().total_cmp(&lines[j][k].abs()))?;
        lines.swap(k, best);
        right.swap(k, best);
        let (above, below) = lines.split_at_mut(k + 1);
        let top = &above[k];
        if top[k] == 0.0 {
            return None;
        }
        for (i, line) in below.iter_mut().enumerate() {
            let share = line[k] / top[k];
            (line.iter_mut().zip(top)).for_each(|(a, b)| *a -= share * b);
            right[k + 1 + i] -= share * right[k];
        }
    }
    for k in (0..n).rev() {
        let sum: f64 = (k + 1..n).map(|j| lines[k][j] * right[j]).sum();
        right[k] = (right[k] - sum) / lines[k][k];
    }
    right.iter().all(|x| x.is_finite()).then_some(right)
}

/// Un morceau d'une pièce, dans son repère : centre, demi-côtés et part pleine.
type Chunk = (DVec3, DVec3, f64);

/// Coupe selon `edges` une forme ronde ou percée, de surface `panels` : chaque morceau est le plus
/// petit pavé qui contient sa part de matière.
fn carve(panels: &Panels, edges: &[Vec<f64>; 3]) -> Vec<Chunk> {
    const FINE: usize = 5;
    let mut chunks = Vec::new();
    for x in edges[0].windows(2) {
        for y in edges[1].windows(2) {
            for z in edges[2].windows(2) {
                let low = DVec3::new(x[0], y[0], z[0]);
                let wide = (DVec3::new(x[1], y[1], z[1]) - low) / FINE as f64;
                let held: Vec<DVec3> = (0..FINE.pow(3))
                    .map(|k| [k % FINE, k / FINE % FINE, k / FINE / FINE].map(|i| i as f64))
                    .map(DVec3::from_array)
                    .filter(|k| panels.covers(low + (*k + 0.5) * wide))
                    .collect();
                let Some(first) = held.iter().copied().reduce(DVec3::min) else {
                    continue;
                };
                let last = held.iter().copied().fold(first, DVec3::max) + 1.0;
                let fill = held.len() as f64 / (last - first).element_product();
                chunks.push((
                    low + 0.5 * (first + last) * wide,
                    0.5 * (last - first) * wide,
                    fill,
                ));
            }
        }
    }
    chunks
}

/// Bords de `n` morceaux égaux entre `low` et `high`.
fn even(low: f64, high: f64, n: usize) -> Vec<f64> {
    (0..=n)
        .map(|k| low + (high - low) * k as f64 / n as f64)
        .collect()
}

#[derive(Default)]
pub struct Magnetic {
    pieces: BTreeMap<PartId, Piece>,
    pub(super) slabs: Vec<Slab>,
    /// Influences entre blocs de fer, d'un pas à l'autre.
    known: Couplings,
    /// Surface des pièces rondes ou percées, et morceaux des aimants qui le sont.
    round: BTreeMap<PartId, Panels>,
    carved: BTreeMap<PartId, Vec<Chunk>>,
    /// Énergie (J) du mouvement relatif de chaque métal et de l'aimant qui l'agite le plus.
    stirring: BTreeMap<PartId, (PartId, f64)>,
    /// Induction de chaque pièce dans les mailles de chaque métal.
    seen: BTreeMap<(PartId, PartId), Seen>,
    /// Freinage de chaque groupe de corps que des métaux arrêteraient en quelques pas.
    drags: Vec<Drag>,
    /// Conducteurs qui se poussent, et leur force et moment autour de leur centre.
    pinched: Vec<Pinched>,
    /// Aimants qui ont trop chauffé.
    lost: BTreeSet<PartId>,
    /// Aimantation que garde chaque pièce attirée : blocs, dans son repère, et aimantation (A/m).
    kept: BTreeMap<PartId, Vec<(DVec3, DVec3)>>,
    /// Force (N) de la seconde pièce sur la première, et son moment autour de l'origine (N·m).
    pairs: Vec<([PartId; 2], [DVec3; 2])>,
    /// Déplacement permis à chaque couple de pièces par sa force, en m.
    hops: BTreeMap<[PartId; 2], f64>,
    /// Place de la seconde pièce vue de la première, et depuis combien de pas elle y est.
    places: BTreeMap<[PartId; 2], (DVec3, DQuat, u32)>,
    /// Force totale reçue par chaque pièce, en N.
    forces: BTreeMap<PartId, DVec3>,
    /// Ce que le moteur physique lit, une fois branché, et la force que chaque corps éveillé
    /// recevait (N).
    pull: Option<Pull>,
    awake: BTreeMap<BodyId, DVec3>,
    /// Courant le plus fort de chaque pièce au dernier calcul, en A.
    currents: BTreeMap<PartId, f64>,
    /// Pas depuis le dernier calcul.
    waited: u32,
    /// Métaux assez proches d'un aimant pour qu'il y pousse un courant.
    stirred: BTreeSet<PartId>,
    /// Lignes de champ tracées, et rang de la suivante.
    lines: VecDeque<(usize, Vec<DVec3>)>,
    next: usize,
    /// Pas depuis que les champs ont changé, au plus ce qu'il faut pour toutes les tracer.
    traced: usize,
}

/// Coupe une boîte de côtés `size`, plus finement sous `source` (son centre dans le repère de
/// la boîte, et sa taille) : bords des morceaux le long de chaque axe.
///
/// `marks` : distances des coupes à la source, en fois sa taille, le long de la face et en
/// profondeur ; aucune, un seul morceau. L'aimantation change d'un coup sous les bords de la
/// source : une coupe y tombe.
fn cuts(size: DVec3, source: DVec3, width: f64, [along, deep]: Marks) -> [Vec<f64>; 3] {
    [0, 1, 2].map(|a| {
        let half = 0.5 * size[a];
        let mut edges = vec![-half, half];
        if size[a] > 0.7 * width {
            // Le bord ou la partie en face de la source : de fin à large en s'éloignant.
            // Les coupes avancent par crans : entre deux, les influences entre blocs resservent.
            let notch = NOTCH * width;
            let near = ((source[a] / notch).round() * notch).clamp(-half, half);
            let marks = if source[a].abs() > half { deep } else { along };
            for s in [-1.0, 1.0] {
                for far in marks {
                    let x = near + s * far * width;
                    if x.abs() < half - 0.12 * width {
                        edges.push(x);
                    }
                }
            }
        }
        edges.sort_by(f64::total_cmp);
        edges
    })
}

impl Magnetic {
    /// Force magnétique (N) sur une pièce au dernier pas.
    #[cfg(test)]
    pub(super) fn force_on(&self, id: PartId) -> DVec3 {
        self.forces.get(&id).copied().unwrap_or_default()
    }

    /// Retient l'aimantation présente des pièces attirées.
    fn remember(&mut self) {
        for (id, piece) in self.pieces.iter().filter(|(_, p)| p.remanence.is_none()) {
            let back = piece.pose.1.inverse();
            let blocks = (self.slabs[piece.slabs.clone()].iter())
                .map(|slab| (back * (slab.center - piece.pose.0), slab.magnetization));
            self.kept.insert(*id, blocks.collect());
        }
    }

    /// Métaux où un aimant peut pousser un courant.
    pub fn stirred(&self) -> BTreeSet<PartId> {
        self.stirred.clone()
    }

    /// Induction (T) des blocs d'une pièce au point `x`, un bloc lointain étant vu comme un dipôle.
    fn rough(&self, piece: &Piece, x: DVec3) -> DVec3 {
        (self.slabs[piece.slabs.clone()].iter())
            .map(|slab| {
                let to = x - slab.center;
                let r2 = to.length_squared();
                let uneven = slab.half.max_element().powi(2) - slab.half.min_element().powi(2);
                if r2 < (4.0 * slab.half.length_squared()).max(UNEVEN * uneven) {
                    return slab.induction(x);
                }
                let m = slab.moment();
                1e-7 * (3.0 * to * to.dot(m) / r2 - m) / (r2 * r2.sqrt())
            })
            .sum()
    }

    /// Induction (T) des blocs d'une pièce au point `x`.
    fn induction(&self, piece: &Piece, x: DVec3) -> DVec3 {
        let slabs = &self.slabs[piece.slabs.clone()];
        slabs.iter().map(|slab| slab.induction(x)).sum()
    }

    /// Ce que l'écran dit des aimants.
    pub fn lines(&self, name: impl Fn(PartId) -> &'static str) -> Vec<String> {
        let mut lines = Vec::new();
        let magnets = (self.pieces.iter()).filter(|(_, piece)| piece.remanence.is_some());
        for (id, piece) in magnets.take(3) {
            let slab = &piece.whole;
            let way = slab.turn * slab.magnetization.normalize_or_zero();
            let depth = slab.half.dot(slab.magnetization.normalize_or_zero().abs());
            let face = self.induction(piece, slab.center + way * (depth + 1e-3));
            let force = self.forces.get(id).map_or(0.0, |force| force.length());
            lines.push(format!(
                "{}: {:.2} T CONTRE SA FACE, SUBIT {force:.1} N",
                name(*id),
                face.length()
            ));
        }
        if !self.lost.is_empty() {
            lines.push("UN AIMANT A TROP CHAUFFE: IL N ATTIRE PLUS".into());
        }
        lines
    }

    /// Faces nord (rouge) et sud (bleue) des aimants, et lignes de champ.
    pub fn drawn(&self) -> Vec<Drawn> {
        let mut drawn = Vec::new();
        let mut put = |position, orientation, mesh, scale, color| {
            drawn.push(Drawn {
                position,
                orientation,
                visual: Visual {
                    mesh,
                    scale,
                    color,
                    opacity: 1.0,
                    material: None,
                },
            });
        };
        for piece in self.pieces.values().filter(|p| p.remanence.is_some()) {
            let slab = &piece.whole;
            let way = slab.magnetization.normalize_or_zero();
            for (side, color) in [(1.0, [0.85, 0.10, 0.10]), (-1.0, [0.10, 0.25, 0.80])] {
                let depth = slab.half.dot(way.abs());
                let at = slab.center + slab.turn * (way * side * depth);
                let flat = 2.0 * slab.half * (DVec3::ONE - way.abs()) * 0.9 + way.abs() * 2e-3;
                put(at, slab.turn, Mesh::Cube, flat, color);
            }
        }
        for (_, line) in &self.lines {
            for x in line {
                let color = [0.35, 0.85, 0.95];
                put(
                    *x,
                    DQuat::IDENTITY,
                    Mesh::Sphere,
                    DVec3::splat(0.004),
                    color,
                );
            }
        }
        drawn
    }

    /// Trace la ligne de champ suivante : une tous les trois pas, pour ne rien ralentir.
    fn trace(&mut self) {
        let magnets: Vec<Slab> = (self.pieces.values())
            .filter(|piece| piece.remanence.is_some())
            .take(4)
            .map(|piece| piece.whole)
            .collect();
        let count = magnets.len() * LINES;
        self.lines.retain(|(rank, _)| *rank < count);
        // Une fois toutes tracées, elles ne changent que si une pièce bouge.
        self.traced = (self.traced + 1).min(3 * count + 3);
        if self.traced > 3 * count || !self.traced.is_multiple_of(3) {
            return;
        }
        let rank = self.next % count;
        self.next = (rank + 1) % count;
        let slab = &magnets[rank / LINES];
        let way = slab.magnetization.normalize_or_zero();
        let across = slab.half * (DVec3::ONE - way.abs());
        let spot = rank % LINES;
        let [u, v] = [spot % 3, spot / 3].map(|k| 0.8 * (k as f64 - 1.0));
        // Les deux côtés de la face, dans l'ordre des axes.
        let mut shares = [u, v].into_iter();
        let shift = DVec3::from_array([0, 1, 2].map(|a| {
            if across[a] > 0.0 {
                across[a] * shares.next().unwrap_or(0.0)
            } else {
                0.0
            }
        }));
        let depth = slab.half.dot(way.abs()) + 2e-3;
        let mut x = slab.center + slab.turn * (way * depth + shift);
        let mut line = Vec::new();
        for _ in 0..POINTS {
            line.push(x);
            let b: DVec3 = self.slabs.iter().map(|slab| slab.field(x)).sum();
            let Some(along) = b.try_normalize() else {
                break;
            };
            x += STRIDE * along;
            if x.z < 0.0 || self.slabs.iter().any(|slab| slab.holds(x)) {
                break;
            }
        }
        self.lines.retain(|(old, _)| *old != rank);
        self.lines.push_back((rank, line));
    }
}

/// Vrai si une pièce garde assez d'aimantation pour attirer.
fn remains(blocks: &[(DVec3, DVec3)]) -> bool {
    let sum: DVec3 = blocks.iter().map(|(_, m)| *m).sum();
    MU_0 * sum.length() > REMAINS * blocks.len() as f64
}

impl Scene {
    fn magnetism(object: &Object) -> Option<Magnetism> {
        Magnetism::of(object.visual.material?.name)
    }

    /// Calcule les champs et pousse les pièces, avant le pas du moteur physique.
    pub(super) fn attract(&mut self) -> Result<(), SimulationError> {
        let sources = self
            .objects
            .values()
            .any(|object| matches!(Self::magnetism(object), Some(Magnetism::Hard { .. })));
        let strong = self
            .circuit
            .bars
            .values()
            .any(|bar| bar.current.abs() > STRONG);
        let remains = self.magnetic.kept.values().any(|blocks| remains(blocks));
        if !sources && !strong && !remains {
            if !self.magnetic.pieces.is_empty() || !self.magnetic.lost.is_empty() {
                let pull = self.magnetic.pull.take();
                if let Some(pull) = &pull {
                    pull.set(Vec::new());
                }
                self.magnetic = Magnetic {
                    pull,
                    kept: std::mem::take(&mut self.magnetic.kept),
                    ..Magnetic::default()
                };
                self.circuit.fields.clear();
            }
            return Ok(());
        }
        if self.magnetic_pieces() {
            self.magnetic_forces();
        }
        self.tighten();
        self.magnetic.trace();
        if !self.magnetic.stirred.is_empty() {
            // Les mailles de ce pas, avant d'y calculer le champ.
            let (rewired, result) = self.rewire(self.magnetic.stirred());
            self.circuit.fresh |= rewired;
            if let Err(error) = result {
                self.broken = Some(format!("COURANT: {error}"));
            }
        }
        self.induce();
        if !self.circuit.fields.is_empty() || self.circuit.emptied() {
            // Le courant de ce pas, et non celui d'avant : la force est celle de cette vitesse.
            self.conduct();
            self.circuit.ready = true;
        }
        // Le freinage d'un courant né du mouvement ne doit pas renverser le mouvement : la
        // force est celle de la fin du pas, `F / (1 + P dt / 2E)`, `P` étant la puissance prise à
        // l'aimant par tous les métaux qu'il agite.
        let mut taken: BTreeMap<PartId, f64> = BTreeMap::new();
        for (id, (magnet, _)) in &self.magnetic.stirring {
            let power = self.circuit.braking.get(id).copied().unwrap_or(0.0);
            *taken.entry(*magnet).or_default() += power;
        }
        // `P dt / 2E` de chaque pièce qui bouge, et de l'aimant qui l'agite.
        let mut shares: BTreeMap<PartId, f64> = BTreeMap::new();
        let mut softened: BTreeMap<PartId, f64> = BTreeMap::new();
        for (id, (magnet, energy)) in &self.magnetic.stirring {
            // Deux aimants s'agitent l'un l'autre : les deux courants les freinent.
            let back = (self.magnetic.stirring.get(magnet))
                .filter(|(other, _)| other == id)
                .and_then(|_| self.circuit.braking.get(magnet));
            let power = taken[magnet] + back.copied().unwrap_or(0.0);
            let share = power * TIME_STEP / (2.0 * energy.max(1e-12));
            softened.insert(*id, 1.0 / (1.0 + share));
            for part in [id, magnet] {
                let most = shares.entry(*part).or_default();
                *most = most.max(share);
            }
        }
        // Une pièce ancrée charge ses liaisons ; les autres poussent leur corps entier.
        let mut bodies: BTreeMap<BodyId, [DVec3; 2]> = BTreeMap::new();
        let mut braked: BTreeMap<BodyId, (DVec3, f64)> = BTreeMap::new();
        self.pinch();
        self.look();
        let stiff = self.stiff(&shares);
        for id in stiff.iter().flatten().flat_map(|brake| &brake.metals) {
            softened.insert(*id, 1.0);
        }
        let (mut pushes, mut stirred, born) = self.pushes(&softened);
        let mut slowed: BTreeMap<BodyId, [DVec3; 2]> = BTreeMap::new();
        let mut drags = Vec::new();
        for group in &stiff {
            let Some(changes) = self.slow_down(group, &born, &mut drags) else {
                continue;
            };
            let mut left: BTreeMap<PartId, f64> = BTreeMap::new();
            for (brake, (change, kept)) in group.iter().zip(changes) {
                let sum = slowed.entry(brake.magnet).or_default();
                (sum[0], sum[1]) = (sum[0] + change[0], sum[1] + change[1]);
                for id in &brake.metals {
                    let most = left.entry(*id).or_default();
                    *most = most.max(kept);
                }
                if let Some(other) = brake.other {
                    // Le corps des métaux reçoit l'opposé, au même endroit.
                    let [Some(here), Some(there)] = [brake.magnet, other]
                        .map(|body| Some(self.simulation.body(body)?.position().0))
                    else {
                        continue;
                    };
                    let moment = change[1] + (here - there).cross(change[0]);
                    let sum = slowed.entry(other).or_default();
                    (sum[0], sum[1]) = (sum[0] - change[0], sum[1] - moment);
                    continue;
                }
                for ((id, magnet), raw) in &born {
                    if brake.metals.contains(id)
                        && self.structures.body(*magnet) == Some(brake.magnet)
                        && let Some((_, push)) = pushes.iter_mut().find(|(part, _)| part == id)
                    {
                        push[0] -= (1.0 - kept) * raw[0];
                        push[1] -= (1.0 - kept) * raw[1];
                    }
                }
            }
            softened.extend(left);
            stirred.retain(|id, _| {
                let own = self.structures.body(*id);
                own.is_none_or(|own| {
                    (group.iter()).all(|b| b.magnet != own && b.other != Some(own))
                })
            });
        }
        self.magnetic.drags = drags;
        // Le courant de la fin du pas est plus faible d'autant, et chauffe comme son carré.
        for (id, kept) in &softened {
            if let Some(bar) = self.circuit.bars.get_mut(id) {
                bar.power *= kept * kept;
            }
        }
        self.magnetic.forces = pushes
            .iter()
            .map(|(id, [force, _])| (*id, *force))
            .collect();
        for (id, [force, moment]) in pushes {
            let Some((position, _)) = self.placed(id) else {
                continue;
            };
            let body = (self.structures.body(id)).filter(|_| !self.structures.anchored(id));
            let center = body.and_then(|body| Some((body, self.simulation.body(body)?)));
            if let Some((body, particle)) = center {
                let sum = bodies.entry(body).or_default();
                sum[0] += force;
                let arm = position - particle.position().0;
                sum[1] += moment + arm.cross(force);
                if let Some([force, moment]) = stirred.get(&id) {
                    let (sum, most) = braked.entry(body).or_default();
                    *sum += *moment + arm.cross(*force);
                    *most = most.max(shares.get(&id).copied().unwrap_or(0.0));
                }
                continue;
            }
            self.structures.press(id, position, force);
            // Un couple : deux forces opposées à un mètre de part et d'autre.
            if let Some(axis) = moment.try_normalize() {
                let arm = axis.any_orthonormal_vector();
                let half = 0.5 * moment.cross(arm);
                self.structures.press(id, position + arm, half);
                self.structures.press(id, position - arm, -half);
            }
        }
        for (body, change) in slowed {
            let sum = bodies.entry(body).or_default();
            sum[0] += change[0];
            sum[1] += change[1];
        }
        for (body, (braking, share)) in braked {
            let Some(sum) = bodies.get_mut(&body) else {
                continue;
            };
            sum[1] -= self.overshoot(body, braking, share);
        }
        let mut pushed = Vec::new();
        let mut awake = BTreeMap::new();
        for (body, [force, moment]) in bodies {
            let Some(particle) = self.simulation.body(body) else {
                continue;
            };
            let mass = particle.mass().0;
            // Endormi, un corps tient déjà sous la force qu'il recevait.
            let held = self
                .magnetic
                .awake
                .get(&body)
                .copied()
                .unwrap_or(DVec3::ZERO);
            if self.simulation.is_asleep(body) {
                if (force - held).length() > (0.05 * force.length()).max(WEAK * 9.81 * mass) {
                    self.simulation.apply_impulse(body, DVec3::ZERO)?;
                    awake.insert(body, force);
                } else {
                    awake.insert(body, held);
                }
            } else {
                awake.insert(body, force);
            }
            let Some(shape) = self.simulation.shape(body) else {
                continue;
            };
            pushed.push(Pushed {
                shape: address(&*shape),
                position: particle.position().0,
                force,
                moment,
            });
        }
        self.magnetic.awake = awake;
        if self.magnetic.pull.is_none() {
            let pull = Pull::default();
            self.simulation.add_field(Box::new(pull.clone()))?;
            self.magnetic.pull = Some(pull);
        }
        if let Some(pull) = &self.magnetic.pull {
            pull.set(pushed);
        }
        Ok(())
    }

    /// Les corps qu'un freinage arrêterait en quelques pas, chacun avec les métaux qui le freinent,
    /// rangés en groupes qui n'ont aucun corps libre en commun.
    fn stiff(&self, shares: &BTreeMap<PartId, f64>) -> Vec<Vec<Brake>> {
        let mut found: BTreeMap<(BodyId, Option<BodyId>), Vec<PartId>> = BTreeMap::new();
        // Même immobile devant le métal, un second aimant repousse les courants que l'autre y fait
        // naître : il en reçoit l'opposé.
        let strength = |seen: &Seen| seen.fields.iter().map(|b| b.length()).sum::<f64>();
        let mut most: BTreeMap<PartId, f64> = BTreeMap::new();
        let agitated: Vec<(&(PartId, PartId), f64)> = (self.magnetic.seen.iter())
            .filter(|((id, _), _)| self.magnetic.stirring.contains_key(id))
            .filter(|((id, magnet), _)| {
                [id, magnet]
                    .iter()
                    .any(|part| shares.get(part).is_some_and(|share| *share > STIFF))
            })
            .map(|(pair, seen)| (pair, strength(seen)))
            .collect();
        for ((id, _), strength) in &agitated {
            let most = most.entry(*id).or_default();
            *most = most.max(*strength);
        }
        for ((id, magnet), strength) in agitated {
            if strength < FAINT * most[id] {
                continue;
            }
            let Some(body) = self.structures.body(*magnet) else {
                continue;
            };
            let other = (self.structures.body(*id)).filter(|_| self.weight(*id).is_finite());
            if self.weight(*magnet).is_finite() && other != Some(body) {
                let metals = found.entry((body, other)).or_default();
                if !metals.contains(id) {
                    metals.push(*id);
                }
            }
        }
        let mut groups: Vec<Vec<Brake>> = Vec::new();
        for ((magnet, other), metals) in found {
            let brake = Brake {
                magnet,
                other,
                metals,
            };
            let shared = |b: &Brake| {
                [Some(b.magnet), b.other]
                    .into_iter()
                    .flatten()
                    .any(|body| body == magnet || Some(body) == other)
                    || b.metals.iter().any(|id| brake.metals.contains(id))
            };
            let (mut joined, apart): (Vec<_>, Vec<_>) =
                (groups.into_iter()).partition(|group| group.iter().any(shared));
            groups = apart;
            let mut whole: Vec<Brake> = joined.drain(..).flatten().collect();
            whole.push(brake);
            groups.push(whole);
        }
        // Un grand tas : chaque corps à part, sans quoi le temps réel serait perdu.
        groups.retain(|group| group.len() <= TOGETHER);
        groups
    }

    /// Le freinage d'un groupe de corps, à la vitesse de la **fin** du pas : `F = F₀ − dt K W F`,
    /// force et moment de tous les couples réunis, `−K` étant la force due à un mouvement unité de
    /// l'aimant vu des métaux, et `W` ce mouvement par unité d'impulsion : l'inverse des masses.
    ///
    /// `born` donne la force et le moment sur chaque métal, par aimant. Rend, pour chaque couple, ce
    /// qu'il faut ajouter à la force et au moment sur l'aimant, et la part gardée des courants.
    fn slow_down(
        &self,
        group: &[Brake],
        born: &Born,
        drags: &mut Vec<Drag>,
    ) -> Option<Vec<([DVec3; 2], f64)>> {
        let mut centers = Vec::new();
        let mut poses = Vec::new();
        for brake in group {
            let here = self.simulation.body(brake.magnet)?.position().0;
            centers.push(here);
            for body in [Some(brake.magnet), brake.other].into_iter().flatten() {
                let place = self.simulation.body(body)?.position().0;
                poses.push((place, self.simulation.rotation(body)?.orientation));
            }
        }
        // Ce que chaque aimant reçoit, autour du centre de son corps.
        let mut push = Vec::new();
        for (brake, center) in group.iter().zip(&centers) {
            let mut raw = [DVec3::ZERO; 2];
            for ((id, magnet), [force, moment]) in born {
                if brake.metals.contains(id) && self.structures.body(*magnet) == Some(brake.magnet)
                {
                    raw[0] -= *force;
                    raw[1] -= *moment + (self.placed(*id)?.0 - center).cross(*force);
                }
            }
            push.extend(raw.iter().flat_map(|v| v.to_array()));
        }
        let known = self.magnetic.drags.iter().find(|drag| {
            drag.group == group
                && (drag.poses.iter().zip(&poses))
                    .all(|(a, b)| a.0.distance(b.0) < SHIFTED && a.1.angle_between(b.1) < EASED)
        });
        let (poses, matrix) = match known {
            Some(drag) => (drag.poses.clone(), drag.matrix.clone()),
            None => {
                let matrix = self.drag(group, &centers)?;
                (poses, matrix)
            }
        };
        // Chaque corps libre : ce qu'il oppose, et les couples où il est aimant (+) ou métal (−).
        type Role = (usize, f64);
        let mut lights: Vec<(BodyId, Light, Vec<Role>)> = Vec::new();
        for (k, brake) in group.iter().enumerate() {
            for (body, sign) in [(Some(brake.magnet), 1.0), (brake.other, -1.0)] {
                let Some(body) = body else { continue };
                if let Some((.., ranks)) = lights.iter_mut().find(|(own, ..)| *own == body) {
                    ranks.push((k, sign));
                } else {
                    lights.push((body, self.light(body)?, vec![(k, sign)]));
                }
            }
        }
        let n = push.len();
        let mut lines = vec![vec![0.0; n]; n];
        for column in 0..n {
            let (from, axis) = (column / 6, DVec3::AXES[column % 3]);
            let [force, moment] = if column % 6 < 3 {
                [axis, DVec3::ZERO]
            } else {
                [DVec3::ZERO, axis]
            };
            // Mouvement de chaque aimant vu de ses métaux, donné par une impulsion unité au couple
            // `from`.
            let mut gained = vec![0.0; n];
            for (_, light, ranks) in &lights {
                let Some((_, sign)) = ranks.iter().find(|(k, _)| *k == from) else {
                    continue;
                };
                let arm = centers[from] - light.center;
                let turned = light.turn.inverse() * (moment + arm.cross(force));
                let spin = light.turn * (light.inverse * turned);
                for (k, side) in ranks {
                    let speed = force / light.mass + spin.cross(centers[*k] - light.center);
                    let both = speed.to_array().into_iter().chain(spin.to_array());
                    (gained[6 * k..].iter_mut().zip(both)).for_each(|(u, v)| *u += sign * side * v);
                }
            }
            for (row, line) in lines.iter_mut().enumerate() {
                let slowed: f64 = matrix[row].iter().zip(&gained).map(|(k, u)| k * u).sum();
                line[column] = TIME_STEP * slowed + f64::from(u8::from(row == column));
            }
        }
        let kept = eliminate(lines, push.clone())?;
        let mut changes = Vec::new();
        for ((brake, new), raw) in group.iter().zip(kept.chunks(6)).zip(push.chunks(6)) {
            let [new, raw] = [new, raw].map(|v| [0, 3].map(|k| DVec3::from_slice(&v[k..])));
            let solid = self.simulation.shape(brake.magnet)?.mass_properties()?;
            // Carré de la longueur qui rend comparables force et moment.
            let long = 0.5 * solid.inertia.x_axis.x.max(solid.inertia.z_axis.z);
            let size = |[f, m]: [DVec3; 2]| f.length_squared() + m.length_squared() / long;
            let share = (size(new) / size(raw).max(1e-12)).sqrt();
            changes.push(([new[0] - raw[0], new[1] - raw[1]], share.min(1.0)));
        }
        drags.push(Drag {
            group: group.to_vec(),
            poses,
            matrix,
        });
        Some(changes)
    }

    /// Ce qu'un corps libre oppose à une impulsion.
    fn light(&self, body: BodyId) -> Option<Light> {
        let particle = self.simulation.body(body)?;
        let solid = self.simulation.shape(body)?.mass_properties()?;
        let mass = particle.mass().0;
        Some(Light {
            center: particle.position().0,
            turn: self.simulation.rotation(body)?.orientation,
            mass,
            inverse: (solid.inertia * mass).inverse(),
        })
    }

    /// Force et moment, au signe près, que les métaux de chaque couple opposent à un mouvement unité
    /// de l'aimant d'un autre : trois translations (m/s), puis trois rotations (rad/s) par couple.
    fn drag(&self, group: &[Brake], centers: &[DVec3]) -> Option<Vec<Vec<f64>>> {
        // Induction, dans chaque métal d'un couple, des seuls aimants de ce couple.
        let mut seen: Vec<BTreeMap<PartId, Vec<DVec3>>> = vec![BTreeMap::new(); group.len()];
        for ((id, other), found) in &self.magnetic.seen {
            let body = self.structures.body(*other);
            for (brake, seen) in group.iter().zip(&mut seen) {
                if brake.metals.contains(id) && body == Some(brake.magnet) {
                    let none = || vec![DVec3::ZERO; found.fields.len()];
                    let sum = seen.entry(*id).or_insert_with(none);
                    (sum.iter_mut().zip(&found.fields)).for_each(|(a, b)| *a += *b);
                }
            }
        }
        let n = 6 * group.len();
        let mut matrix = vec![vec![0.0; n]; n];
        for column in 0..n {
            let (from, axis) = (column / 6, DVec3::AXES[column % 3]);
            let speed = |x: DVec3| {
                if column % 6 < 3 {
                    axis
                } else {
                    axis.cross(x - centers[from])
                }
            };
            let mut fields = BTreeMap::new();
            for (id, field) in &seen[from] {
                let bar = self.circuit.bars.get(id)?;
                let cells = bar.block.as_ref()?.centers();
                let back = bar.pose.1.inverse();
                let field = (cells.iter().zip(field))
                    .map(|(x, b)| back * b.cross(speed(bar.world(*x))))
                    .collect();
                fields.insert(*id, field);
            }
            for (id, flows) in self.circuit.stirred_by(&fields).ok()? {
                let bar = &self.circuit.bars[&id];
                let cells = bar.block.as_ref()?.centers();
                for (to, (seen, center)) in seen.iter().zip(centers).enumerate() {
                    let Some(field) = seen.get(&id) else { continue };
                    for ((x, b), flow) in cells.iter().zip(field).zip(&flows) {
                        // La force sur le métal est l'opposé de celle sur l'aimant.
                        let force = (bar.pose.1 * *flow).cross(*b);
                        let moment = (bar.world(*x) - center).cross(force);
                        for k in 0..3 {
                            matrix[6 * to + k][column] += force[k];
                            matrix[6 * to + 3 + k][column] += moment[k];
                        }
                    }
                }
            }
        }
        Some(matrix)
    }

    /// Ce qu'il faut ôter (N·m) au moment `braking` d'un corps dont le mouvement est freiné de
    /// `share` en un pas. Sa rotation l'est `m L² / I` fois plus, `L` étant sa demi-diagonale :
    /// une borne haute, sans quoi il basculerait dans un sens puis dans l'autre, toujours plus.
    fn overshoot(&self, body: BodyId, braking: DVec3, share: f64) -> DVec3 {
        let found = (self.simulation.rotation(body)).zip(self.simulation.shape(body));
        let Some((rotation, shape)) = found else {
            return DVec3::ZERO;
        };
        let (Some(axis), Some(solid)) = (
            (rotation.orientation.inverse() * braking).try_normalize(),
            shape.mass_properties(),
        ) else {
            return DVec3::ZERO;
        };
        let (low, high) = bounds(&*shape, DVec3::ZERO, DQuat::IDENTITY);
        let more = 0.25 * (high - low).length_squared() / axis.dot(solid.inertia * axis);
        braking * (1.0 - (1.0 + share) / (1.0 + share * more.max(1.0)))
    }

    /// Taille (m) du plus petit aimant qui peut bouger, s'il y en a.
    pub(super) fn loose_magnet(&self) -> Option<f64> {
        (self.magnetic.pieces.iter())
            .filter(|(id, piece)| piece.remanence.is_some() && !self.structures.anchored(**id))
            .map(|(_, piece)| 2.0 * piece.whole.half.max_element())
            .min_by(f64::total_cmp)
    }

    /// Range les aimants et le fer à leur portée ; vrai si quelque chose a changé.
    pub(super) fn magnetic_pieces(&mut self) -> bool {
        let heat = |id| self.fire.as_ref().and_then(|fire| fire.surface(id));
        // Sources : place et taille.
        let mut found: Vec<(PartId, Option<f64>, (DVec3, DQuat))> = Vec::new();
        let mut soft = Vec::new();
        let mut sources: Vec<(DVec3, f64)> = Vec::new();
        let mut lost = Vec::new();
        // Les pièces rondes ou percées, dont la surface sert à les couper.
        let mut round = std::mem::take(&mut self.magnetic.round);
        let mut carved = std::mem::take(&mut self.magnetic.carved);
        round.retain(|id, _| self.objects.contains_key(id));
        carved.retain(|id, _| self.objects.contains_key(id));
        self.magnetic.remember();
        let mut kept = std::mem::take(&mut self.magnetic.kept);
        kept.retain(|id, _| self.objects.contains_key(id));
        let sized = |object: &Object, pose: (DVec3, DQuat)| {
            let (low, high) = bounds(&*object.shape, DVec3::ZERO, DQuat::IDENTITY);
            (pose.0 + pose.1 * (0.5 * (low + high)), high - low)
        };
        for (&id, object) in &self.objects {
            let (Some(kind), Some(pose)) = (Self::magnetism(object), self.placed(id)) else {
                continue;
            };
            let hot = heat(id).is_some_and(|t| t >= kind.curie());
            match kind {
                Magnetism::Hard { remanence, .. } => {
                    if hot {
                        lost.push(id);
                    }
                    if !hot && !self.magnetic.lost.contains(&id) {
                        let (center, size) = sized(object, pose);
                        sources.push((center, size.max_element()));
                        found.push((id, Some(remanence), pose));
                    }
                }
                Magnetism::Soft { .. } if hot => {
                    kept.remove(&id);
                }
                Magnetism::Soft {
                    saturation,
                    coercivity,
                    ..
                } => {
                    if kept.get(&id).is_some_and(|blocks| remains(blocks)) {
                        let (center, size) = sized(object, pose);
                        sources.push((center, 0.5 * size.max_element()));
                    }
                    soft.push((id, [saturation, coercivity], pose));
                }
            }
        }
        self.magnetic.lost.extend(lost);
        let idle = self.circuit.idle();
        for bar in (self.circuit.bars.values()).filter(|bar| idle || bar.current.abs() > STRONG) {
            sources.push((bar.world(DVec3::ZERO), 0.1));
        }
        // Distance d'une boîte à une source, en portées.
        let closest = |center: DVec3, turn: DQuat, size: DVec3| {
            (sources.iter())
                .map(|(x, width)| {
                    let local = turn.inverse() * (*x - center);
                    let out = (local.abs() - 0.5 * size).max(DVec3::ZERO).length();
                    (out / (REACH * width).max(NEAREST), local, *width)
                })
                .min_by(|a, b| a.0.total_cmp(&b.0))
        };
        let mut attracted = Vec::new();
        for (id, saturation, pose) in soft {
            let (center, size) = sized(&self.objects[&id], pose);
            if let Some((far, local, width)) = closest(center, pose.1, size)
                && far < 1.0
            {
                attracted.push((far, id, saturation, pose, local, width));
            }
        }
        attracted.sort_by(|a, b| a.0.total_cmp(&b.0));
        attracted.truncate(FOLLOWED);
        let currents: BTreeMap<PartId, f64> = (self.circuit.bars.iter())
            .filter(|(_, bar)| bar.current.abs() > STRONG)
            .map(|(id, bar)| (*id, bar.current))
            .collect();
        // Rien n'a bougé ni changé : les mêmes forces.
        let old = &self.magnetic;
        let same = |id: &PartId, pose: &(DVec3, DQuat)| {
            (old.pieces.get(id)).is_some_and(|piece| {
                piece.pose.0.distance(pose.0) < MOVED && piece.pose.1.angle_between(pose.1) < MOVED
            })
        };
        let still = old.pieces.len() == found.len() + attracted.len()
            && found.iter().all(|(id, _, pose)| same(id, pose))
            && attracted.iter().all(|(_, id, _, pose, ..)| same(id, pose));
        // Des courants changent sans cesse un peu : le fer les suit dix fois par seconde.
        let steady = old.currents.len() == currents.len()
            && currents.iter().all(|(id, now)| {
                (old.currents.get(id)).is_some_and(|then| (then / now - 1.0).abs() < 0.01)
            });
        if still && (steady || old.waited < EVERY) {
            self.magnetic.waited += 1;
            (self.magnetic.round, self.magnetic.carved) = (round, carved);
            self.magnetic.kept = kept;
            return false;
        }
        let mut slabs = Vec::new();
        let mut pieces = BTreeMap::new();
        for (id, remanence, pose) in found {
            let object = &self.objects[&id];
            let (center, size) = sized(object, pose);
            // Aimanté selon son plus petit côté, comme ceux du commerce ; percé, il reste en
            // plusieurs morceaux, qui gardent l'axe du tout.
            let all = self.structures.whole(id);
            let broad = if all.len() > 1 {
                let back = pose.1.inverse();
                let (low, high) = (all.iter())
                    .filter_map(|part| Some((self.objects.get(part)?, self.placed(*part)?)))
                    .map(|(o, (x, turn))| bounds(&*o.shape, back * x, back * turn))
                    .fold(
                        (DVec3::INFINITY, DVec3::NEG_INFINITY),
                        |(a, b), (low, high)| (a.min(low), b.max(high)),
                    );
                high - low
            } else {
                size
            };
            let axis = if broad.z <= broad.x && broad.z <= broad.y {
                DVec3::Z
            } else if broad.y <= broad.x {
                DVec3::Y
            } else {
                DVec3::X
            };
            let fill = (object.volume / (size.x * size.y * size.z)).min(1.0);
            let whole = Slab {
                center,
                turn: pose.1,
                half: 0.5 * size,
                magnetization: axis * (remanence.unwrap_or(0.0) / MU_0),
                soft: None,
                coercivity: 0.0,
            };
            let start = slabs.len();
            if fill > FULL {
                slabs.push(whole);
            } else {
                let chunks = carved.entry(id).or_insert_with(|| {
                    let (low, high) = bounds(&*object.shape, DVec3::ZERO, DQuat::IDENTITY);
                    let edges =
                        [0, 1, 2].map(|a| even(low[a], high[a], if axis[a] > 0.5 { 1 } else { 4 }));
                    carve(&burst::panels(&*object.shape), &edges)
                });
                slabs.extend(chunks.iter().map(|(middle, half, fill)| Slab {
                    center: pose.0 + pose.1 * *middle,
                    half: *half,
                    magnetization: whole.magnetization * *fill,
                    ..whole
                }));
            }
            let piece = Piece {
                slabs: start..slabs.len(),
                pose,
                moved: !same(&id, &pose),
                remanence,
                whole,
            };
            pieces.insert(id, piece);
        }
        // Peu de pièces : coupées finement. Beaucoup : le temps réel d'abord.
        let (count, mut plates) = (attracted.len(), 0);
        for (_, id, [saturation, coercivity], pose, local, width) in attracted {
            let object = &self.objects[&id];
            let (center, size) = sized(object, pose);
            let fill = (object.volume / (size.x * size.y * size.z)).min(1.0);
            let start = slabs.len();
            let whole = Slab {
                center,
                turn: pose.1,
                half: 0.5 * size,
                magnetization: DVec3::ZERO,
                soft: Some(saturation / MU_0),
                coercivity,
            };
            // Une grande plaque mal coupée n'attirerait presque rien, même parmi d'autres pièces.
            let large = size.max_element() > LARGE * width;
            plates += usize::from(large);
            let marks: Marks = match count {
                0..=2 => FINE,
                _ if large && plates <= PLATES => FINE,
                3..=4 => COARSE,
                _ if large => COARSE,
                _ => [&[], &[]],
            };
            let mut edges = cuts(size, local, width, marks);
            let is_round = fill <= FULL;
            if is_round && !marks[0].is_empty() {
                // Un disque ou un anneau a besoin d'au moins trois morceaux par côté.
                for (a, edges) in edges.iter_mut().enumerate() {
                    if edges.len() < 4 && size[a] > 0.4 * size.max_element() {
                        *edges = even(-0.5 * size[a], 0.5 * size[a], 3);
                    }
                }
            }
            let chunks = if is_round {
                // Depuis le milieu de la boîte, comme les coupes.
                let middle = pose.1.inverse() * (center - pose.0);
                let panels = round
                    .entry(id)
                    .or_insert_with(|| burst::panels(&*object.shape));
                for (a, edges) in edges.iter_mut().enumerate() {
                    edges.iter_mut().for_each(|x| *x += middle[a]);
                }
                let mut chunks = carve(panels, &edges);
                chunks.iter_mut().for_each(|chunk| chunk.0 -= middle);
                chunks
            } else {
                let [xs, ys, zs] = edges;
                let mut chunks = Vec::new();
                for x in xs.windows(2) {
                    for y in ys.windows(2) {
                        for z in zs.windows(2) {
                            let low = DVec3::new(x[0], y[0], z[0]);
                            let high = DVec3::new(x[1], y[1], z[1]);
                            chunks.push((0.5 * (low + high), 0.5 * (high - low), 1.0));
                        }
                    }
                }
                chunks
            };
            slabs.extend(chunks.into_iter().map(|(middle, half, fill)| Slab {
                center: center + pose.1 * middle,
                half,
                soft: Some(fill * saturation / MU_0),
                ..whole
            }));
            // Chaque bloc repart de l'aimantation du bloc d'avant le plus proche.
            if let Some(before) = kept.get(&id) {
                let back = pose.1.inverse();
                for now in &mut slabs[start..] {
                    let x = back * (now.center - pose.0);
                    let nearest =
                        (before.iter()).min_by(|a, b| a.0.distance(x).total_cmp(&b.0.distance(x)));
                    now.magnetization = nearest.map_or(DVec3::ZERO, |(_, m)| *m);
                }
            }
            let piece = Piece {
                slabs: start..slabs.len(),
                pose,
                moved: !same(&id, &pose),
                remanence: None,
                whole,
            };
            pieces.insert(id, piece);
        }
        // Les métaux où un aimant peut pousser un courant.
        let magnets: Vec<(DVec3, f64)> = (pieces.values())
            .filter(|piece| piece.remanence.is_some())
            .map(|piece| {
                let slab = &piece.whole;
                (slab.center, 2.0 * slab.half.max_element())
            })
            .collect();
        let stirred = (self.conductors().into_iter())
            .filter(|(id, pose)| {
                let (center, size) = sized(&self.objects[id], *pose);
                magnets.iter().any(|(x, width)| {
                    let local = pose.1.inverse() * (*x - center);
                    let out = (local.abs() - 0.5 * size).max(DVec3::ZERO).length();
                    out < (2.0 * width).max(0.5 * NEAREST)
                })
            })
            .map(|(id, _)| id)
            .collect();
        let magnetic = &mut self.magnetic;
        (magnetic.round, magnetic.carved, magnetic.kept) = (round, carved, kept);
        (magnetic.pieces, magnetic.slabs) = (pieces, slabs);
        (magnetic.currents, magnetic.stirred) = (currents, stirred);
        (magnetic.waited, magnetic.traced) = (0, magnetic.traced % 3);
        let applied = self.applied();
        let magnetic = &mut self.magnetic;
        magnetic.known.share(compute());
        magnetize(&mut magnetic.slabs, &applied, ROUNDS, &mut magnetic.known);
        magnetic.remember();
        true
    }

    /// Champ `H` (A/m) des courants au centre de chaque bloc attiré.
    fn applied(&self) -> Vec<DVec3> {
        let (slabs, bars) = (&self.magnetic.slabs, &self.circuit.bars);
        let currents = &self.magnetic.currents;
        compute().map_from(4 * SPREAD, slabs.len(), |k| {
            let slab = &slabs[k];
            if slab.soft.is_none() || currents.is_empty() {
                return DVec3::ZERO;
            }
            Self::current_induction(bars, currents, slab.center) / MU_0
        })
    }

    /// Induction (T) en `x` des courants forts.
    fn current_induction(
        bars: &BTreeMap<PartId, Bar>,
        currents: &BTreeMap<PartId, f64>,
        x: DVec3,
    ) -> DVec3 {
        let mut total = DVec3::ZERO;
        for id in currents.keys() {
            let Some(bar) = bars.get(id) else {
                continue;
            };
            let Some(block) = &bar.block else { continue };
            for ((center, size), flow) in block.centers().iter().zip(block.sizes()).zip(&bar.flows)
            {
                let Some(way) = flow.try_normalize() else {
                    continue;
                };
                // Un bout de fil droit, long comme la maille.
                let length = way.abs().dot(*size);
                let half = 0.5 * length * (bar.pose.1 * way);
                let middle = bar.world(*center);
                let radius = 0.5 * (size.element_product() / length).sqrt();
                let current = flow.length() / length;
                total += current_field(middle - half, middle + half, current, x, radius);
            }
        }
        total
    }

    /// Forces entre aimants et fer, par couple ; celles des courants s'ajoutent dans
    /// [`Scene::pushes`].
    fn magnetic_forces(&mut self) {
        let magnetic = &self.magnetic;
        let pieces: Vec<(&PartId, &Piece)> = magnetic.pieces.iter().collect();
        let known: BTreeMap<[PartId; 2], [DVec3; 2]> = magnetic.pairs.iter().copied().collect();
        let mut pairs = Vec::new();
        let mut stale = Vec::new();
        for (rank, (a, one)) in pieces.iter().enumerate() {
            for (b, other) in &pieces[..rank] {
                // Deux pièces d'un même corps ne se déplacent pas l'une l'autre.
                let body = self.structures.body(**a);
                if body.is_some() && body == self.structures.body(**b) {
                    continue;
                }
                // Deux aimants qui n'ont pas bougé : la même force.
                let still = |piece: &Piece| !piece.moved && piece.remanence.is_some();
                if let Some(same) = known
                    .get(&[**a, **b])
                    .filter(|_| still(one) && still(other))
                {
                    pairs.push(([**a, **b], *same));
                    continue;
                }
                stale.push((pairs.len(), one, other));
                pairs.push(([**a, **b], [DVec3::ZERO; 2]));
            }
        }
        let found = compute().map_from(SPREAD, stale.len(), |k| {
            let (_, one, other) = stale[k];
            pull(
                &magnetic.slabs[one.slabs.clone()],
                &magnetic.slabs[other.slabs.clone()],
            )
        });
        for ((rank, ..), found) in stale.iter().zip(found) {
            pairs[*rank].1 = found;
        }
        self.magnetic.pairs = pairs;
    }

    /// Vrai si un corps d'une seule pièce s'appuie en `point` par une surface ronde.
    fn rolls_on(&self, body: BodyId, point: DVec3, push: DVec3) -> bool {
        let found = (self.simulation.shape(body)).and_then(|shape| shape.oriented_primitive());
        let pose = (self.simulation.body(body)).zip(self.simulation.rotation(body));
        let (Some((primitive, turn)), Some((particle, rotation))) = (found, pose) else {
            return false;
        };
        let back = (rotation.orientation * turn).inverse();
        let local = back * (point - particle.position().0);
        match primitive {
            Primitive::Sphere { .. } => true,
            // Couché, et non sur le bord d'un bout, où il basculerait.
            Primitive::Cylinder { radius, .. } => {
                (local.truncate().length() - radius).abs() < 0.05 * radius
                    && (back * push).normalize_or(DVec3::Z).z.abs() < 0.05
            }
            _ => false,
        }
    }

    /// Met à jour ce que chaque couple peut se déplacer : plus, tant qu'il se touche.
    fn tighten(&mut self) {
        // Par une arête, une pièce bascule encore : tirer plus fort la ferait passer au travers.
        // Une boule ou un cylindre couché, non : l'appui passe par son centre.
        let mut touching: BTreeMap<_, usize> = BTreeMap::new();
        for contact in (self.simulation.contact_impulses().iter()).filter(|c| !c.impact) {
            // Chaque contact est donné deux fois, une par corps.
            let rolls = [contact.body, contact.other.0]
                .iter()
                .any(|body| self.rolls_on(*body, contact.point, contact.impulse));
            *touching.entry((contact.body, contact.other.0)).or_default() +=
                if rolls { FLAT } else { 1 };
        }
        let mut hops = BTreeMap::new();
        let mut places = BTreeMap::new();
        for (parts, _) in &self.magnetic.pairs {
            let hop = self.magnetic.hops.get(parts).copied().unwrap_or(HOP);
            let [a, b] = parts.map(|id| self.structures.body(id));
            let still = parts.iter().any(|id| {
                !self.structures.anchored(*id) && self.structures.asleep(&self.simulation, *id)
            });
            let points = (a.zip(b))
                .and_then(|pair| touching.get(&pair).copied())
                .unwrap_or(0);
            let mut calm = 0;
            let masses = parts.map(|id| match self.structures.anchored(id) {
                true => f64::INFINITY,
                false => self.objects[&id].mass,
            });
            let supported = masses[0].max(masses[1]) >= SUPPORTING * masses[0].min(masses[1]);
            if supported
                && (1..FLAT).contains(&points)
                && let [Some((x, turn)), Some((y, other))] = parts.map(|id| self.placed(id))
            {
                let back = turn.inverse();
                let mut place = (back * (y - x), back * other, 0);
                if let Some(old) = self.magnetic.places.get(parts)
                    && old.0.distance(place.0) < WEDGED.0
                    && old.1.angle_between(place.1) < WEDGED.1
                {
                    place = (old.0, old.1, old.2.saturating_add(1));
                }
                calm = place.2;
                places.insert(*parts, place);
            }
            // Par une arête, seulement si rien ne bascule plus.
            let hop = if points >= FLAT || calm >= WEDGED.2 {
                (hop * TIGHTER).min(TIGHTEST)
            } else if still {
                hop
            } else {
                (0.5 * hop).max(HOP)
            };
            hops.insert(*parts, hop);
        }
        self.magnetic.hops = hops;
        self.magnetic.places = places;
    }

    /// Part gardée de la force d'un couple, pour que le plus léger ne saute pas trop loin.
    fn restraint(&self, parts: [PartId; 2], lightest: f64, force: DVec3) -> f64 {
        let hop = self.magnetic.hops.get(&parts).copied().unwrap_or(HOP);
        (lightest * hop / (TIME_STEP * TIME_STEP) / force.length().max(1e-9)).min(1.0)
    }

    /// Calcule l'induction de chaque pièce (la seconde) dans les mailles d'un métal (le premier),
    /// si elle a changé.
    fn see(&mut self, pairs: &[(PartId, PartId)]) {
        let magnetic = &self.magnetic;
        let mut stale = Vec::new();
        for &(id, other) in pairs {
            let (Some(bar), Some(piece)) =
                (self.circuit.bars.get(&id), magnetic.pieces.get(&other))
            else {
                continue;
            };
            let Some(block) = &bar.block else { continue };
            let slabs = &magnetic.slabs[piece.slabs.clone()];
            let moment: DVec3 = slabs.iter().map(Slab::moment).sum();
            let poses = [bar.pose, piece.pose];
            let still = 5e-3 * piece.whole.half.length();
            if let Some(seen) = magnetic.seen.get(&(id, other))
                && seen.stamp == bar.stamp
                && seen.moment.distance(moment) <= 1e-3 * moment.length()
                && (seen.poses.iter().zip(&poses))
                    .all(|(a, b)| a.0.distance(b.0) < still && a.1.angle_between(b.1) < 5e-3)
            {
                continue;
            }
            stale.push(((id, other), bar, block.centers(), piece, moment, poses));
        }
        // Un métal loin de l'aimant ne vaut pas de réveiller les fils à lui seul.
        // Par paquets de mailles : une grosse pièce ne retient pas un fil à elle seule.
        let chunks: Vec<(usize, &[DVec3])> = (stale.iter().enumerate())
            .flat_map(|(k, (_, _, centers, ..))| centers.chunks(CELLS).map(move |c| (k, c)))
            .collect();
        let found = compute().map_from(SPREAD, chunks.len(), |j| {
            let (k, centers) = chunks[j];
            let (_, bar, _, piece, ..) = &stale[k];
            (centers.iter())
                .map(|center| magnetic.rough(piece, bar.world(*center)))
                .collect::<Vec<DVec3>>()
        });
        let mut fields = vec![Vec::new(); stale.len()];
        for ((k, _), part) in chunks.iter().zip(found) {
            fields[*k].extend(part);
        }
        let found: Vec<_> = (stale.iter().zip(fields))
            .map(|((pair, bar, _, _, moment, poses), fields)| {
                let (stamp, moment, poses) = (bar.stamp, *moment, *poses);
                let seen = Seen {
                    stamp,
                    poses,
                    moment,
                    fields,
                };
                (*pair, seen)
            })
            .collect();
        self.magnetic.seen.extend(found);
    }

    /// Prépare l'induction de chaque pièce dans les métaux que [`Scene::pushes`] va pousser.
    fn look(&mut self) {
        let mut pairs = Vec::new();
        for (&id, bar) in &self.circuit.bars {
            let driven = self.circuit.fields.contains_key(&id);
            if !(driven || bar.current.abs() > 1e-3) || !self.magnetic.stirred.contains(&id) {
                continue;
            }
            let reach = if bar.current.abs() > STRONG {
                PUSHING
            } else {
                STIRRING
            };
            let middle = bar.world(DVec3::ZERO);
            for (&other, piece) in self.magnetic.pieces.iter().filter(|(o, _)| **o != id) {
                let near = 0.5 * bar.size.length() + reach * piece.whole.half.length();
                if piece.whole.center.distance(middle) < near {
                    pairs.push((id, other));
                }
            }
        }
        self.see(&pairs);
        let wanted: BTreeSet<_> = pairs.into_iter().collect();
        self.magnetic.seen.retain(|pair, _| wanted.contains(pair));
    }

    /// Force entre conducteurs traversés par de forts courants, refaite quand elle a changé.
    fn pinch(&mut self) {
        let driven = self.circuit.driven();
        let strong: Vec<(PartId, &super::circuit::Bar)> = (self.circuit.bars.iter())
            .filter(|_| driven)
            .filter(|(_, bar)| bar.current.abs() > PINCHING && bar.block.is_some())
            .map(|(id, bar)| (*id, bar))
            .collect();
        let old = &self.magnetic.pinched;
        let same = old.len() == strong.len()
            && old.iter().zip(&strong).all(|(old, (id, bar))| {
                old.part == *id
                    && (old.current / bar.current - 1.0).abs() < EASED
                    && old.pose.0.distance(bar.pose.0) < SHIFTED
                    && old.pose.1.angle_between(bar.pose.1) < TURNED
            });
        if same {
            return;
        }
        // De loin, une pièce entière est un seul bout de courant.
        let wires: Vec<(Vec<Bit>, [Bit; 1])> = (strong.iter())
            .map(|(_, bar)| {
                let bits = bar.bits();
                let lump = Bit {
                    center: bar.world(DVec3::ZERO),
                    flow: bits.iter().map(|bit| bit.flow).sum(),
                    side: bar.size.min_element(),
                };
                (bits, [lump])
            })
            .collect();
        let pinched = compute().map_from(SPREAD, strong.len(), |rank| {
            let ((part, bar), (bits, _)) = (&strong[rank], &wires[rank]);
            let mut push = [DVec3::ZERO; 2];
            for bit in bits {
                let mut field = DVec3::ZERO;
                for (k, ((_, other), (whole, lump))) in strong.iter().zip(&wires).enumerate() {
                    if k == rank {
                        continue;
                    }
                    let far = lump[0].center.distance(bit.center) > 1.5 * other.size.length();
                    field += field_of(if far { lump } else { whole }, bit.center);
                }
                let force = MU_0 * bit.flow.cross(field);
                push[0] += force;
                push[1] += (bit.center - bar.pose.0).cross(force);
            }
            Pinched {
                part: *part,
                current: bar.current,
                pose: bar.pose,
                push,
            }
        });
        self.magnetic.pinched = pinched;
    }

    /// Vitesse de rotation (rad/s) du corps d'une pièce ; tenue, elle ne tourne pas.
    fn spinning(&self, id: PartId) -> DVec3 {
        let body = (self.structures.body(id)).filter(|_| !self.structures.anchored(id));
        body.and_then(|body| self.simulation.rotation(body))
            .map_or(DVec3::ZERO, |rotation| rotation.angular_velocity)
    }

    /// Masse (kg) du corps d'une pièce ; tenue, elle pèse comme le sol.
    fn weight(&self, id: PartId) -> f64 {
        let body = (self.structures.body(id)).filter(|_| !self.structures.anchored(id));
        body.and_then(|body| Some(self.simulation.body(body)?.mass().0))
            .unwrap_or(f64::INFINITY)
    }

    /// Vrai si une pièce aimantée ne peut presque rien contre un métal qui passe à `speed` : la force
    /// est au plus `σ B² v` par volume de métal, `B` étant le champ sur l'axe, au plus près.
    fn barely(&self, bar: &Bar, piece: &Piece, speed: f64) -> bool {
        let Some(metal) = &bar.metal else {
            return false;
        };
        let (slab, half) = (&piece.whole, 0.5 * bar.size);
        let from = bar.pose.1.inverse() * (slab.center - bar.world(DVec3::ZERO));
        let gap = (from - from.clamp(-half, half)).length();
        // Au moins un demi-côté : plus près, le champ ne dépasse plus celui de la matière.
        let away = gap.max(slab.half.min_element());
        let moment = (self.magnetic.slabs[piece.slabs.clone()].iter())
            .map(Slab::moment)
            .sum::<DVec3>()
            .length();
        let b = MU_0 * moment / (2.0 * std::f64::consts::PI * away.powi(3));
        let conductivity = 1.0 / metal.resistivity(super::AMBIENT);
        let force = conductivity * b * b * speed * bar.size.element_product();
        // L'aimant peut être le plus léger des deux.
        let lightest = bar.mass.min(8.0 * slab.half.element_product() * LIGHT);
        force < NEGLIGIBLE * lightest
    }

    /// Le champ (V/m) qui pousse les charges des métaux en mouvement près d'un aimant : `v × B`,
    /// `v` étant la vitesse du métal par rapport à cet aimant.
    fn induce(&mut self) {
        let mut fields = BTreeMap::new();
        let mut swift = BTreeMap::new();
        let mut stirring = BTreeMap::new();
        // Un corps que rien ne touche tombera encore pendant ce pas : sans cela, un freinage
        // plus raide que le pas serait trop faible.
        let mut held = BTreeSet::new();
        for contact in self.simulation.contact_impulses() {
            held.extend([contact.body, contact.other.0]);
        }
        // Une fois par pièce : il y a bien plus de couples que de pièces.
        let motion = |id: PartId| {
            let still = Motion {
                center: DVec3::ZERO,
                speed: DVec3::ZERO,
                spin: DVec3::ZERO,
                drift: DVec3::ZERO,
            };
            let body = (self.structures.body(id)).filter(|_| !self.structures.anchored(id));
            let Some((body, particle)) = body.and_then(|b| Some((b, self.simulation.body(b)?)))
            else {
                return still;
            };
            let resting = held.contains(&body) || self.simulation.is_asleep(body);
            Motion {
                center: particle.position().0,
                speed: particle.velocity().0,
                spin: self.spinning(id),
                drift: if resting {
                    DVec3::ZERO
                } else {
                    super::GRAVITY * TIME_STEP
                },
            }
        };
        let magnets: Vec<(PartId, &Piece, Motion)> = (self.magnetic.pieces.iter())
            .map(|(id, piece)| (*id, piece, motion(*id)))
            .collect();
        let mut moving = Vec::new();
        for id in &self.magnetic.stirred {
            let Some(bar) = self.circuit.bars.get(id) else {
                continue;
            };
            let mine = motion(*id);
            let ends = [-0.5, 0.0, 0.5].map(|k| bar.world(k * bar.size));
            for (other, piece, theirs) in magnets.iter().filter(|(o, ..)| o != id) {
                let near = 0.5 * bar.size.length() + STIRRING * piece.whole.half.length();
                if piece.whole.center.distance(ends[1]) > near {
                    continue;
                }
                let relative = |x| mine.at(x) - theirs.at(x);
                // Vitesse en bas et en haut de la pièce : elle peut tourner sur place.
                let speed = (ends.iter())
                    .map(|x| relative(*x).length())
                    .fold(0.0, f64::max);
                if speed < SLOW || self.barely(bar, piece, speed) {
                    continue;
                }
                // Son énergie, par unité de masse : celle de l'aimant vu du métal, rotation comprise.
                let slab = &piece.whole;
                let turning = mine.spin - theirs.spin;
                let energy = 0.5
                    * (relative(slab.center).length_squared()
                        + turning.length_squared() * slab.half.length_squared() / 3.0);
                moving.push((*id, *other, [mine, *theirs], energy));
            }
        }
        let pairs: Vec<_> = moving.iter().map(|(id, other, ..)| (*id, *other)).collect();
        self.see(&pairs);
        for pairs in moving.chunk_by(|a, b| a.0 == b.0) {
            let id = &pairs[0].0;
            let bar = &self.circuit.bars[id];
            let Some(block) = &bar.block else { continue };
            let mut field = vec![DVec3::ZERO; block.centers().len()];
            let mut speeds = Vec::new();
            let mut strongest = 0.0;
            for (_, other, [mine, theirs], energy) in pairs {
                let middle = bar.pose.0;
                let slide = mine.at(middle) - theirs.at(middle);
                let turning = mine.spin - theirs.spin;
                let Some(seen) = self.magnetic.seen.get(&(*id, *other)) else {
                    continue;
                };
                let mut sum = 0.0;
                for ((e, center), b) in field.iter_mut().zip(block.centers()).zip(&seen.fields) {
                    let speed = slide + turning.cross(bar.world(*center) - middle);
                    let own = speed.cross(*b);
                    sum += own.length();
                    *e += bar.pose.1.inverse() * own;
                }
                if sum > strongest {
                    strongest = sum;
                    let back = bar.pose.1.inverse();
                    speeds = (block.centers().iter())
                        .map(|x| back * (slide + turning.cross(bar.world(*x) - middle)))
                        .collect();
                    let reduced = 1.0 / (1.0 / self.weight(*id) + 1.0 / self.weight(*other));
                    if reduced.is_finite() {
                        stirring.insert(*id, (*other, reduced * energy));
                    }
                }
            }
            if strongest > 0.0 {
                fields.insert(*id, field);
                swift.insert(*id, speeds);
            }
        }
        if fields.is_empty() {
            self.circuit.braking.clear();
        }
        (self.circuit.fields, self.circuit.speeds) = (fields, swift);
        self.magnetic.stirring = stirring;
    }

    /// Force et moment autour du centre de chaque pièce : aimants, fer, et courants, dont la
    /// force `I L × B` est multipliée par `softened`. L'aimant reçoit l'opposé.
    ///
    /// Rend aussi, à part, ce qui vient des courants que le mouvement fait naître : par pièce, puis
    /// sur chaque métal par chaque aimant.
    fn pushes(
        &self,
        softened: &BTreeMap<PartId, f64>,
    ) -> (Vec<Push>, BTreeMap<PartId, [DVec3; 2]>, Born) {
        let mut all: BTreeMap<PartId, [DVec3; 2]> = BTreeMap::new();
        let mut stirred = BTreeMap::new();
        let mut born = Born::new();
        // Une force au point `x`, et un moment autour de lui.
        type Pushes = BTreeMap<PartId, [DVec3; 2]>;
        let centers: BTreeMap<PartId, DVec3> = (self.magnetic.pieces.keys())
            .chain(self.circuit.bars.keys())
            .filter_map(|id| Some((*id, self.placed(*id)?.0)))
            .collect();
        let add = |to: &mut Pushes, id: PartId, x: DVec3, force: DVec3, moment: DVec3| {
            let Some(&position) = centers.get(&id) else {
                return;
            };
            let sum = to.entry(id).or_default();
            sum[0] += force;
            sum[1] += moment + (x - position).cross(force);
        };
        let mut seen: BTreeMap<PartId, Vec<(&PartId, &Seen)>> = BTreeMap::new();
        for ((id, other), found) in &self.magnetic.seen {
            seen.entry(*id).or_default().push((other, found));
        }
        for (id, bar) in
            self.circuit.bars.iter().filter(|(id, bar)| {
                bar.current.abs() > 1e-3 || self.circuit.fields.contains_key(id)
            })
        {
            let softened = softened.get(id).copied().unwrap_or(1.0);
            let Some(block) = &bar.block else { continue };
            let braked = self.circuit.fields.contains_key(id);
            for (other, seen) in seen.get(id).into_iter().flatten() {
                // Force et moment autour de l'origine de la pièce.
                let [mut force, mut moment] = [DVec3::ZERO; 2];
                let cells = block.centers().iter().zip(&bar.flows).zip(&seen.fields);
                for ((center, flow), b) in cells {
                    let own = softened * (bar.pose.1 * *flow).cross(*b);
                    force += own;
                    moment += (bar.world(*center) - bar.pose.0).cross(own);
                }
                if braked {
                    born.insert((*id, **other), [force, moment]);
                }
                for (part, sign) in [(*id, 1.0), (**other, -1.0)] {
                    add(&mut all, part, bar.pose.0, sign * force, sign * moment);
                    if braked {
                        add(&mut stirred, part, bar.pose.0, sign * force, sign * moment);
                    }
                }
            }
        }
        for pinched in &self.magnetic.pinched {
            let sum = all.entry(pinched.part).or_default();
            sum[0] += pinched.push[0];
            sum[1] += pinched.push[1];
        }
        let masses: BTreeMap<PartId, f64> = (self.magnetic.pieces.keys())
            .map(|id| (*id, self.weight(*id)))
            .collect();
        for ([a, b], [force, moment]) in &self.magnetic.pairs {
            let kept = self.restraint([*a, *b], masses[a].min(masses[b]), *force);
            for (id, sign) in [(*a, kept), (*b, -kept)] {
                // Le moment, compté autour de l'origine, est ramené au centre de la pièce.
                let Some(position) = centers.get(&id) else {
                    continue;
                };
                let sum = all.entry(id).or_default();
                sum[0] += sign * *force;
                sum[1] += sign * (*moment - position.cross(*force));
            }
        }
        (all.into_iter().collect(), stirred, born)
    }

    /// Ce que l'écran dit des aimants.
    pub(super) fn magnetic_lines(&self) -> Vec<String> {
        self.magnetic.lines(|id| {
            let material = self.objects.get(&id).and_then(|o| o.visual.material);
            material.map_or("AIMANT", |m| m.name)
        })
    }
}

/// La scène `aimant` : un moteur fait de deux rails, d'une barre et d'aimants, puis un aimant
/// devant un bloc d'acier, et deux aimants qui se font face.
pub fn pieces() -> Result<Vec<super::Spawn>, SimulationError> {
    let neodymium = "AIMANT NEODYME";
    // Le champ de l'aimant couché entre les rails monte : la barre part loin de la batterie.
    [
        ("BATTERIE", [0.0, -1.2, 0.1], [0.25, 0.17, 0.20]),
        ("CUIVRE", [-0.1405, -0.35, 0.015], [0.03, 1.87, 0.03]),
        ("CUIVRE", [0.1405, -0.35, 0.015], [0.03, 1.87, 0.03]),
        ("ACIER INOX", [0.0, -0.9, 0.0455], [0.36, 0.03, 0.03]),
        (neodymium, [0.0, -0.45, 0.0105], [0.12, 1.20, 0.02]),
        ("ACIER", [1.0, -0.6, 0.075], [0.15, 0.15, 0.15]),
        (neodymium, [0.89, -0.6, 0.0255], [0.02, 0.05, 0.05]),
        (neodymium, [0.85, -1.1, 0.0205], [0.02, 0.04, 0.04]),
        (neodymium, [0.92, -1.1, 0.0205], [0.02, 0.04, 0.04]),
    ]
    .into_iter()
    .map(|(name, center, size)| block(name, center, size))
    .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scene::Kind;

    const MAGNET: &str = "AIMANT NEODYME";

    fn run(scene: &mut Scene, seconds: f64) {
        for _ in 0..(seconds / TIME_STEP) as u32 {
            scene.step().unwrap();
        }
    }

    /// Pose une pièce et rend son numéro.
    fn put(scene: &mut Scene, name: &str, center: [f64; 3], size: [f64; 3]) -> PartId {
        scene.add(block(name, center, size).unwrap(), &[]).unwrap();
        *scene.objects.keys().next_back().unwrap()
    }

    fn at(scene: &Scene, id: PartId) -> DVec3 {
        scene.placed(id).unwrap().0
    }

    fn find(scene: &Scene, name: &str) -> Vec<PartId> {
        (scene.objects.iter())
            .filter(|(_, o)| o.visual.material.is_some_and(|m| m.name == name))
            .map(|(id, _)| *id)
            .collect()
    }

    /// L'acier est attiré, l'inox et le cuivre non ; l'aimant reste ensuite collé.
    #[test]
    fn a_magnet_jumps_to_steel_only() {
        for (name, jumps) in [("ACIER", true), ("ACIER INOX", false), ("CUIVRE", false)] {
            let mut scene = Scene::new(Kind::Wall).unwrap();
            let piece = put(&mut scene, name, [2.0, -2.0, 0.075], [0.15, 0.15, 0.15]);
            // Face à 2,5 cm du bloc.
            let magnet = put(&mut scene, MAGNET, [1.89, -2.0, 0.0255], [0.02, 0.05, 0.05]);
            run(&mut scene, 1.5);
            let x = at(&scene, magnet).x;
            // Le bloc, poussé par l'aimant qui se redresse, glisse un peu.
            let moved = at(&scene, piece).x - 2.0;
            println!("{name}: {x} {moved} {:?}", scene.magnetic_lines());
            assert_eq!((1.91..1.916).contains(&(x - moved)), jumps, "{name} {x}");
            assert!(moved.abs() < 3e-3, "{name} {moved}");
            if jumps {
                // Collé : de quoi porter plus de dix fois son poids.
                let force = scene.magnetic.forces[&magnet].length();
                assert!((50.0..500.0).contains(&force), "{force} N");
                // Une fois collé, il s'endort et ne coûte plus rien.
                run(&mut scene, 2.0);
                assert!(scene.structures.asleep(&scene.simulation, magnet));
            }
        }
    }

    /// Pôles opposés face à face : ils se rejoignent. Un seul retourné : ils s'écartent.
    #[test]
    fn magnets_attract_or_repel() {
        for (turned, closer) in [(false, true), (true, false)] {
            let mut scene = Scene::new(Kind::Wall).unwrap();
            let a = put(&mut scene, MAGNET, [2.0, -2.0, 0.0205], [0.02, 0.04, 0.04]);
            let mut other = block(MAGNET, [2.06, -2.0, 0.0205], [0.02, 0.04, 0.04]).unwrap();
            if turned {
                other.orientation = DQuat::from_rotation_z(std::f64::consts::PI);
            }
            scene.add(other, &[]).unwrap();
            let b = *scene.objects.keys().next_back().unwrap();
            let start = at(&scene, a) + at(&scene, b);
            run(&mut scene, 1.0);
            let gap = at(&scene, b).distance(at(&scene, a));
            println!("{gap} {:?}", scene.magnetic_lines());
            assert_eq!(gap < 0.03, closer, "{gap}");
            assert!(closer || gap > 0.065, "{gap}");
            // Personne ne part tout seul.
            let drift = (at(&scene, a) + at(&scene, b) - start).with_z(0.0) * 0.5;
            assert!(drift.length() < 0.01, "{drift}");
        }
    }

    /// Le moteur le plus simple : la barre part loin de la batterie. `F = I L B` au départ.
    #[test]
    fn a_current_pushes_the_bar_along_the_rails() {
        let mut scene = Scene::new(Kind::Magnets).unwrap();
        let bar = find(&scene, "ACIER INOX")[0];
        let start = at(&scene, bar);
        run(&mut scene, 0.05);
        let current = scene.circuit.bars[&bar].current;
        let pushes: BTreeMap<_, _> = scene.pushes(&BTreeMap::new()).0.into_iter().collect();
        let force = pushes[&bar][0];
        println!("{current} A, {force} N, {:?}", scene.magnetic_lines());
        assert!(current > 1000.0 && force.y > 10.0);
        // Rien ne se crée : la somme des forces est nulle, aux forces entre courants près.
        let sum: DVec3 = pushes.values().map(|[f, _]| *f).sum();
        assert!(sum.length() < 0.15 * force.length(), "{sum}");
        run(&mut scene, 0.4);
        let end = at(&scene, bar);
        println!("{start} puis {end}");
        assert!(end.y > start.y + 0.2, "{end}");
    }

    /// Le même montage sans batterie : la barre lancée fait passer un courant, qui la freine
    /// (Lenz) ; il ne la renvoie jamais en arrière.
    #[test]
    fn a_moving_bar_makes_a_current() {
        let slide = |magnets: bool| {
            let mut scene = Scene::new(Kind::Magnets).unwrap();
            let gone = [
                &find(&scene, "BATTERIE")[..],
                &find(&scene, "ACIER INOX")[..],
            ]
            .concat();
            for id in gone {
                scene.remove_part(id).unwrap();
            }
            if !magnets {
                for id in find(&scene, MAGNET) {
                    scene.remove_part(id).unwrap();
                }
            }
            put(
                &mut scene,
                "CUIVRE",
                [0.0, -1.2, 0.0455],
                [0.36, 0.03, 0.03],
            );
            let mut bar = block("CUIVRE", [0.0, -0.9, 0.0405], [0.36, 0.02, 0.02]).unwrap();
            bar.velocity = DVec3::Y * 3.0;
            scene.add(bar, &[]).unwrap();
            let bar = *scene.objects.keys().next_back().unwrap();
            let mut most = 0.0f64;
            let mut slowest = f64::INFINITY;
            let (mut heat, mut work) = (0.0, 0.0);
            for step in 0..24 {
                scene.step().unwrap();
                most = most.max(scene.circuit.bars.get(&bar).map_or(0.0, |b| b.current));
                let speed = scene.velocity_at(bar, at(&scene, bar)).y;
                let force = scene.magnetic.forces.get(&bar).map_or(0.0, |f| f.y);
                // Les autres aimants de la scène finissent d'abord de se poser.
                if step >= 6 {
                    heat += scene.circuit.heat() * TIME_STEP;
                    work -= force * speed * TIME_STEP;
                }
                slowest = slowest.min(speed);
            }
            (most, slowest, [heat, work])
        };
        let (current, speed, [heat, work]) = slide(true);
        let (none, free, _) = slide(false);
        // Le travail de l'aimant qui la freine chauffe le cuivre.
        println!(
            "{current} A et {speed} m/s, sans aimant {none} A et {free} m/s, {heat} J pour {work}"
        );
        assert!((0.8..1.25).contains(&(heat / work)), "{heat} J pour {work}");
        assert!(current > 20.0 && none == 0.0);
        assert!(speed < free - 0.02 && speed > -0.05);
    }

    /// Un courant dans quatre barres autour d'un barreau d'acier : un électroaimant.
    #[test]
    fn a_coil_magnetises_iron() {
        let mut scene = Scene::new(Kind::Circuit).unwrap();
        let core = put(&mut scene, "ACIER", [0.0, -0.7, 0.05], [0.08, 0.08, 0.1]);
        run(&mut scene, 0.2);
        let slabs = &scene.magnetic.slabs[scene.magnetic.pieces[&core].slabs.clone()];
        let moment: DVec3 = slabs.iter().map(Slab::moment).sum();
        // `M ≈ 3 à 4 H`, `H` étant à peu près celui de la boucle.
        let (bars, currents) = (&scene.circuit.bars, &scene.magnetic.currents);
        let x = DVec3::new(0.0, -0.7, 0.05);
        let field = Scene::current_induction(bars, currents, x) / MU_0;
        let ratio = moment.length() / (0.08 * 0.08 * 0.1) / field.length();
        assert!(field.length() > 1e3 && (2.0..6.0).contains(&ratio));
        assert!(moment.dot(field) > 0.0);
    }

    /// Dans la scène, un fort courant fait refaire les calculs : ce qui est collé le reste.
    #[test]
    fn what_sticks_stays_stuck_beside_a_current() {
        let mut scene = Scene::new(Kind::Magnets).unwrap();
        let magnets = find(&scene, MAGNET);
        let steel = find(&scene, "ACIER")[0];
        run(&mut scene, 0.3);
        for k in 0..30 {
            run(&mut scene, 0.1);
            let gap = at(&scene, steel).x - at(&scene, magnets[1]).x;
            assert!((0.08..0.09).contains(&gap), "{k} : {gap} m du bloc");
            let gap = at(&scene, magnets[2]).distance(at(&scene, magnets[3]));
            assert!(gap < 0.025, "{k} : {gap} m entre aimants");
        }
        println!("{:?}", scene.magnetic_lines());
    }

    /// Un aimant dans un tube de cuivre : il descend à vitesse constante, `m g / k`, avec
    /// `k = 45 µ₀² σ m² e / 1024 a⁴` pour un petit aimant dans un tube rond de rayon `a` : ici
    /// 0,043 m/s. Le travail du poids chauffe le cuivre.
    #[test]
    fn a_magnet_falls_slowly_in_a_copper_tube() {
        let mut scene = Scene::new(Kind::Wall).unwrap();
        let (gadget, [slat, magnet]) = crate::objects::tube();
        let parts = scene.furnish(&gadget, DVec3::new(2.0, -2.0, 0.0)).unwrap();
        scene.remove_part(parts[slat]).unwrap();
        let id = parts[magnet];
        run(&mut scene, 0.8);
        let start = at(&scene, id);
        run(&mut scene, 0.4);
        let end = at(&scene, id);
        let speed = (start.z - end.z) / 0.4;
        let weight = 9.81 * scene.objects[&id].mass;
        let ratio = scene.circuit.heat() / (weight * speed);
        println!("{speed} m/s, chaleur {ratio} fois le travail du poids");
        assert!((0.035..0.055).contains(&speed), "{speed} m/s");
        assert!((0.8..1.2).contains(&ratio), "{ratio}");
        assert!((end - DVec3::new(2.0, -2.0, end.z)).length() < 0.003);
    }

    /// Un aimant glisse devant une plaque de cuivre, tous deux en chute libre : ils finissent par
    /// aller ensemble sans jamais se dépasser, et leur quantité de mouvement ne change pas.
    #[test]
    fn two_free_bodies_brake_each_other() {
        let mut scene = Scene::new(Kind::Wall).unwrap();
        let plate = put(&mut scene, "CUIVRE", [2.0, -2.0, 6.0], [0.2, 0.1, 0.005]);
        let magnet = put(&mut scene, MAGNET, [2.0, -2.0, 6.015], [0.04, 0.04, 0.02]);
        let ids = [plate, magnet];
        let masses = ids.map(|id| scene.objects[&id].mass);
        let bodies = ids.map(|id| scene.structures.body(id).unwrap());
        (scene.simulation)
            .apply_impulse(bodies[1], DVec3::X * 0.3 * masses[1])
            .unwrap();
        let speeds = |scene: &Scene| bodies.map(|b| scene.simulation.body(b).unwrap().velocity().0);
        let mut last = 0.3;
        for step in 0..30 {
            scene.step().unwrap();
            let v = speeds(&scene);
            let sum = v[0].x * masses[0] + v[1].x * masses[1];
            assert!((sum / (0.3 * masses[1]) - 1.0).abs() < 1e-6, "{sum}");
            let slide = v[1].x - v[0].x;
            println!("{step} : {slide} m/s, {:?}", scene.magnetic.drags.len());
            assert!(slide < last + 1e-3 && slide > -0.02, "{slide} après {last}");
            last = slide;
        }
        assert!(last < 0.03, "{last}");
    }

    /// Un aimant lancé au-dessus d'une plaque de cuivre épaisse : au-delà de `w` = 2,8 m/s, elle le
    /// repousse et le freine moins que ne le ferait un freinage proportionnel à la vitesse.
    #[test]
    fn copper_lifts_a_fast_magnet() {
        let mut found = Vec::new();
        for speed in [0.4, 8.0] {
            let mut scene = Scene::new(Kind::Wall).unwrap();
            put(&mut scene, "CUIVRE", [2.0, -2.0, 0.005], [0.6, 0.3, 0.01]);
            let id = put(&mut scene, MAGNET, [1.95, -2.0, 0.05], [0.04, 0.04, 0.02]);
            let body = scene.structures.body(id).unwrap();
            let push = DVec3::X * speed * scene.objects[&id].mass;
            scene.simulation.apply_impulse(body, push).unwrap();
            // Le circuit naît au premier pas ; la force vaut au suivant.
            for _ in 0..2 {
                scene.step().unwrap();
            }
            let force = scene.magnetic.forces[&id];
            println!("{speed} m/s : {force} N");
            found.push(force);
        }
        let [slow, fast] = [found[0], found[1]];
        assert!(slow.x < 0.0 && fast.x < 0.0);
        // Vingt fois plus vite ; la chute freinée soulève aussi l'aimant lent.
        assert!(fast.x / slow.x < 10.0, "{}", fast.x / slow.x);
        assert!(fast.z > -fast.x);
    }

    /// La roue de Faraday démarre, posée droite ou de biais, et tourne encore après deux secondes.
    /// L'aimant fixé au disque ne change rien : c'est le reste du circuit qui le pousse.
    #[test]
    fn a_current_turns_the_wheel() {
        std::thread::scope(|threads| {
            for (yaw, rides) in [(0.0, false), (1.3, false), (0.0, true)] {
                threads.spawn(move || {
                    let mut scene = Scene::new(Kind::Wall).unwrap();
                    let eye = DVec3::new(3.0, -5.0, 1.7);
                    let direction = (DVec3::new(3.0, -3.0, 0.0) - eye).normalize();
                    let (gadget, _) = crate::objects::faraday(rides);
                    let placed = scene.place_gadget(&gadget, (yaw, true), eye, direction);
                    assert_eq!(placed.unwrap(), Ok(()));
                    let mark = find(&scene, "ALUMINIUM")[0];
                    let mut spins = Vec::new();
                    for _ in 0..if rides { 1 } else { 8 } {
                        run(&mut scene, 0.25);
                        spins.push(scene.spin(mark, DVec3::Z));
                    }
                    println!("{rides} {spins:?} rad/s, {} A", scene.circuit.supplied());
                    let last = spins.len() - 1;
                    assert!(spins[last.min(2)].abs() > 3.0 && spins[last].abs() > 3.0);
                });
            }
        });
    }

    /// Frottée à un aimant, une longue tige d'acier trempé attire à son tour ; un cube n'attire pas.
    #[test]
    fn a_long_rod_stays_magnetised() {
        for (long, attracts) in [(0.3, true), (0.03, false)] {
            let mut scene = Scene::new(Kind::Wall).unwrap();
            let rod = [2.0, -2.0, 0.015];
            let rod = put(&mut scene, "ACIER CR-MO", rod, [long, 0.03, 0.03]);
            let near = 2.0 + 0.5 * long;
            let magnet = [near + 0.011, -2.0, 0.0205];
            let magnet = put(&mut scene, MAGNET, magnet, [0.02, 0.04, 0.04]);
            run(&mut scene, 0.3);
            scene.remove_part(magnet).unwrap();
            run(&mut scene, 0.3);
            let nail = put(&mut scene, "ACIER", [near + 0.007, -2.0, 0.015], [0.01; 3]);
            run(&mut scene, 0.05);
            let force = scene.magnetic.forces.get(&nail).map_or(0.0, |f| f.length());
            let left: f64 = (scene.magnetic.kept[&rod].iter())
                .map(|(_, m)| MU_0 * m.length())
                .sum::<f64>()
                / scene.magnetic.kept[&rod].len() as f64;
            println!("{long} m : garde {left:.3} T, attire de {force:.4} N");
            assert_eq!(force > 0.01, attracts);
        }
    }

    /// Trop chauffé, un aimant n'en est plus un.
    #[test]
    fn heat_kills_a_magnet() {
        let mut scene = Scene::new(Kind::Wall).unwrap();
        let magnet = put(&mut scene, MAGNET, [2.0, -2.0, 0.0105], [0.05, 0.05, 0.02]);
        run(&mut scene, 0.1);
        assert_eq!(scene.magnetic.pieces.len(), 1);
        let near = scene.near(magnet).unwrap();
        let fire = scene
            .fire
            .get_or_insert_with(|| super::super::Fires::new(None));
        fire.follow(&near, || 0.009);
        fire.draw(magnet, -1e5);
        run(&mut scene, 0.3);
        assert!(scene.magnetic.pieces.is_empty() && scene.magnetic.lost.contains(&magnet));
    }

    /// Coût d'un pas : la scène, puis vingt aimants et vingt blocs d'acier en tas.
    #[test]
    #[ignore = "mesure, à lancer en release"]
    fn magnet_cost() {
        for pile in [false, true] {
            let kind = if pile { Kind::Wall } else { Kind::Magnets };
            let mut scene = Scene::new(kind).unwrap();
            for k in 0..if pile { 40 } else { 0 } {
                let [x, y, z] = [k % 4, k / 4 % 5, k / 20].map(f64::from);
                let center = [2.0 + 0.11 * x, -2.0 + 0.11 * y, 0.06 + 0.12 * z];
                if k % 2 == 0 {
                    put(&mut scene, MAGNET, center, [0.05, 0.05, 0.02]);
                } else {
                    put(&mut scene, "ACIER", center, [0.08; 3]);
                }
            }
            let (mut worst, mut total, mut pull) = (0.0f64, 0.0, 0.0);
            for _ in 0..240 {
                let clock = std::time::Instant::now();
                scene.attract().unwrap();
                pull += clock.elapsed().as_secs_f64();
                scene.electrify().unwrap();
                let took = clock.elapsed().as_secs_f64();
                (worst, total) = (worst.max(took), total + took);
                scene.step().unwrap();
            }
            println!(
                "tas {pile} : {:.2} ms par pas, dont {:.2} pour les aimants, {:.2} au pire",
                1e3 * total / 240.0,
                1e3 * pull / 240.0,
                1e3 * worst
            );
        }
    }

    /// Trois corps libres : un aimant glisse entre deux plaques de cuivre. Puis
    /// deux aimants de part et d'autre d'une plaque. Personne ne dépasse personne, et la somme des forces est nulle.
    #[test]
    fn free_bodies_brake_together() {
        let plate = |z| ("CUIVRE", [2.0, -2.0, z], [0.2, 0.1, 0.005]);
        let magnet = |z| (MAGNET, [2.0, -2.0, z], [0.04, 0.04, 0.02]);
        for bodies in [
            vec![magnet(6.0), plate(5.985), plate(6.015)],
            vec![magnet(6.0), plate(5.985), magnet(5.97)],
        ] {
            let mut scene = Scene::new(Kind::Wall).unwrap();
            let ids: Vec<PartId> = (bodies.iter())
                .map(|(name, center, size)| put(&mut scene, name, *center, *size))
                .collect();
            let masses: Vec<f64> = ids.iter().map(|id| scene.objects[id].mass).collect();
            let free: Vec<BodyId> = (ids.iter())
                .map(|id| scene.structures.body(*id).unwrap())
                .collect();
            let push = 0.3 * masses[0];
            (scene.simulation)
                .apply_impulse(free[0], DVec3::X * push)
                .unwrap();
            let mut last = 0.3;
            for step in 0..100 {
                scene.step().unwrap();
                let v: Vec<f64> = (free.iter())
                    .map(|body| scene.simulation.body(*body).unwrap().velocity().0.x)
                    .collect();
                let forces: DVec3 = ids.iter().map(|id| scene.magnetic.force_on(*id)).sum();
                assert!(forces.length() < 1e-9, "{forces}");
                let group: usize = scene.magnetic.drags.iter().map(|d| d.group.len()).sum();
                let sum: f64 = v.iter().zip(&masses).map(|(v, m)| v * m).sum();
                println!("{step} : {v:?} m/s, {group} couples, élan {}", sum / push);
                // Ni le freinage ni les contacts ne changent l'élan de l'ensemble.
                assert!((sum / push - 1.0).abs() < 1e-3, "{sum}");
                assert!(step > 0 || group >= 2);
                if masses[1] == masses[2] {
                    assert!((v[1] - v[2]).abs() < 1e-3, "{v:?}");
                    let slide = v[0] - v[1];
                    assert!(slide < last + 1e-3 && slide > -0.01, "{slide} après {last}");
                    last = slide;
                }
            }
            assert!(last < 0.02 || masses[1] != masses[2], "{last}");
        }
    }

    /// Une boule d'acier sur un aimant tient par un seul point, et de toute la force de l'aimant.
    #[test]
    fn a_ball_is_held_by_one_point() {
        let mut scene = Scene::new(Kind::Wall).unwrap();
        put(&mut scene, MAGNET, [2.0, -2.0, 0.01], [0.04, 0.04, 0.02]);
        let mut ball = block("ACIER", [2.0, -2.0, 0.0302], [0.02; 3]).unwrap();
        ball.model =
            crate::build::model(crate::build::Form::Sphere, DVec3::splat(0.02), 6).unwrap();
        ball.mass = ball.material.density * ball.model.volume;
        ball.brush = None;
        let weight = 9.81 * ball.mass;
        scene.add(ball, &[]).unwrap();
        let id = *scene.objects.keys().next_back().unwrap();
        run(&mut scene, 1.0);
        let force = scene.magnetic.force_on(id);
        println!(
            "{force} N pour un poids de {weight} N, en {}",
            at(&scene, id)
        );
        assert!(-force.z > 7.0 * weight);
        assert!((at(&scene, id).z - 0.03).abs() < 5e-4);
    }

    /// Un aimant devant du fer : la force de son image derrière une grande plaque. La même plaque
    /// attire encore quand cinq autres pièces de fer sont là.
    #[test]
    fn iron_pulls_like_a_mirror() {
        for (gap, near) in [(0.0005, 0.75), (0.003, 0.8), (0.01, 0.85), (0.025, 0.85)] {
            for others in [0, 5] {
                let mut scene = Scene::new(Kind::Wall).unwrap();
                put(&mut scene, "FER", [2.0, -2.0, 0.05], [0.3, 0.3, 0.1]);
                for k in 0..others {
                    let center = [1.9 + 0.05 * f64::from(k), -1.9, 0.11];
                    put(&mut scene, "FER", center, [0.02; 3]);
                }
                let (size, high) = ([0.04, 0.04, 0.02], 0.11 + gap);
                put(&mut scene, MAGNET, [2.0, -2.0, high], size);
                scene.step().unwrap();
                let strongest = (scene.magnetic.pairs.iter())
                    .map(|(_, [force, _])| force.z.abs())
                    .fold(0.0, f64::max);
                let whole = |z: f64| Slab {
                    center: DVec3::Z * z,
                    turn: DQuat::IDENTITY,
                    half: 0.5 * DVec3::from_array(size),
                    magnetization: DVec3::Z * 1.3 / MU_0,
                    soft: None,
                    coercivity: 0.0,
                };
                let image = pull(&[whole(0.01 + gap)], &[whole(-0.01 - gap)])[0].z.abs();
                let ratio = strongest / image;
                println!("{gap} m, {others} autres : {ratio} fois l'image");
                let least = near;
                assert!((least..1.05).contains(&ratio), "{ratio}");
            }
        }
    }

    /// Un aimant calé de biais contre un bloc d'acier ne le touche que par une arête : il finit par
    /// y être tenu bien plus fort que la limite d'une pièce libre, sans passer au travers.
    #[test]
    fn a_wedged_magnet_pulls_with_all_its_strength() {
        let mut scene = Scene::new(Kind::Wall).unwrap();
        put(&mut scene, "ACIER", [2.0, -2.0, 0.1], [0.2; 3]);
        let lean: f64 = 0.35;
        let mut magnet = block(MAGNET, [0.0; 3], [0.06, 0.04, 0.02]).unwrap();
        let turn = DQuat::from_rotation_y(lean);
        let low = 0.03 * lean.sin() + 0.01 * lean.cos();
        magnet.orientation = turn;
        magnet.position = DVec3::new(2.0, -2.0, 0.2 + low + 1e-4);
        magnet.brush = None;
        let weight = 9.81 * magnet.mass;
        scene.add(magnet, &[]).unwrap();
        let id = *scene.objects.keys().next_back().unwrap();
        // Le bout haut porte sur une cale posée dessous.
        let under = 2.0 * 0.028 * lean.sin();
        put(
            &mut scene,
            "PIN",
            [1.978, -2.0, 0.2 + 0.5 * under],
            [0.006, 0.06, under],
        );
        for k in 0..12 {
            run(&mut scene, 0.1);
            let (x, turn) = scene.placed(id).unwrap();
            let tilt = (turn * DVec3::Z).z.acos();
            let force = scene.magnetic.force_on(id);
            println!("{k} {force} N pour un poids de {weight}, {x}, penche de {tilt}");
            assert!((tilt - lean).abs() < 0.03, "{tilt}");
            assert!((x.z - 0.2 - low).abs() < 1e-3, "{x}");
        }
        assert!(-scene.magnetic.force_on(id).z > 20.0 * weight);
    }

    /// Quarante aimants et cubes d'acier lâchés en tas, depuis huit départs : tout se calme. La
    /// trajectoire est chaotique, un seul départ ne prouverait rien.
    #[test]
    #[ignore = "long : quelques minutes"]
    fn a_heap_of_magnets_settles() {
        for seed in 0..8 {
            let mut scene = Scene::new(Kind::Wall).unwrap();
            let mut ids = Vec::new();
            for k in 0..40 {
                let [x, y, z] = [k % 4, k / 4 % 5, k / 20].map(f64::from);
                // Quelques millimètres d'écart d'un départ à l'autre.
                let shift = |a: f64| {
                    let wave = (a * f64::from(seed) * 12.9898 + f64::from(k) * 78.233).sin();
                    0.004 * (wave * 43758.5453).fract() * f64::from(seed.min(1))
                };
                let center = [
                    2.0 + 0.11 * x + shift(1.0),
                    -2.0 + 0.11 * y + shift(2.0),
                    0.06 + 0.12 * z,
                ];
                ids.push(if k % 2 == 0 {
                    put(&mut scene, MAGNET, center, [0.05, 0.05, 0.02])
                } else {
                    put(&mut scene, "ACIER", center, [0.08; 3])
                });
            }
            run(&mut scene, 12.0);
            let fastest = (ids.iter())
                .filter_map(|id| scene.structures.body(*id))
                .filter_map(|body| scene.simulation.body(body))
                .map(|particle| particle.velocity().0.length())
                .fold(0.0, f64::max);
            println!("départ {seed} : {fastest} m/s au plus");
            assert!(fastest < 0.1, "départ {seed} : {fastest} m/s");
        }
    }
}
