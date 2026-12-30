//! Magnétisme des aimants, du fer et des courants : champ, aimantation et forces.
//!
//! Une matière aimantée équivaut à des charges magnétiques `M·n` sur ses faces.

use std::f64::consts::PI;

use engine_core::{Compute, DQuat, DVec3};

/// Perméabilité du vide, en T·m/A.
pub const MU_0: f64 = 4e-7 * PI;
/// Au-delà de tant de fois sa taille, un bloc est vu comme un dipôle.
const FAR: f64 = 5.0;

/// Ce qu'une matière fait du champ magnétique.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Magnetism {
    /// Aimant permanent : son induction rémanente, en T.
    Hard {
        /// En T.
        remanence: f64,
        /// Température (K) où il perd son aimantation.
        curie: f64,
    },
    /// Matière attirée : elle s'aimante dans un champ, et en garde un peu.
    Soft {
        /// Aimantation la plus forte, fois `µ₀`, en T.
        saturation: f64,
        /// Température (K) où elle cesse d'être attirée.
        curie: f64,
        /// Champ (A/m) qu'il faut pour changer son aimantation, donc aussi pour l'effacer.
        coercivity: f64,
    },
}

/// Susceptibilité du fer doux. Dès quelques centaines, la forme de la pièce décide seule.
const SUSCEPTIBILITY: f64 = 1000.0;

impl Magnetism {
    /// Matière du catalogue, par son nom ; aucune si elle ne réagit presque pas.
    pub fn of(name: &str) -> Option<Self> {
        let (saturation, curie, coercivity) = match name {
            "AIMANT NEODYME" => {
                return Some(Self::Hard {
                    remanence: 1.30,
                    curie: 583.0,
                });
            }
            "AIMANT FERRITE" => {
                return Some(Self::Hard {
                    remanence: 0.385,
                    curie: 723.0,
                });
            }
            // Coercivités : le fer va de 10 à 200 A/m selon sa pureté, le cobalt de 800 à 72 000, le
            // nickel de 56 à 23 000. Fonte grise :
            // 199 à 716 A/m selon sa structure. Acier courant : moins de 800, 400 est un choix.
            "FER" => (2.15, 1043.0, 100.0),
            "ACIER" => (2.0, 1043.0, 400.0),
            // Trempé et revenu, 2 000 à 4 000 A/m : il garde bien mieux son aimantation.
            "ACIER CR-MO" => (2.0, 1043.0, 2400.0),
            "FONTE" => (1.6, 1043.0, 500.0),
            "COBALT" | "COBALT 60" => (1.8, 1400.0, 800.0),
            "NICKEL" => (0.61, 627.0, 100.0),
            _ => return None,
        };
        Some(Self::Soft {
            saturation,
            curie,
            coercivity,
        })
    }

    /// Température de Curie, en K.
    pub fn curie(self) -> f64 {
        match self {
            Self::Hard { curie, .. } | Self::Soft { curie, .. } => curie,
        }
    }
}

/// Un bloc droit d'aimantation uniforme.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Slab {
    /// Centre et orientation dans le monde.
    pub center: DVec3,
    /// Orientation.
    pub turn: DQuat,
    /// Demi-côtés, en m.
    pub half: DVec3,
    /// Aimantation, dans son repère, en A/m.
    pub magnetization: DVec3,
    /// Aimantation la plus forte (A/m) d'une matière douce ; aucune pour un aimant.
    pub soft: Option<f64>,
    /// Coercivité (A/m) d'une matière douce : son aimantation ne change que si le champ s'écarte
    /// d'autant de celui qui la donnerait.
    pub coercivity: f64,
}

/// Lignes de la matrice `T` telle que `H = T M` au point `x` du repère d'un bloc de demi-côtés
/// `half` (Joseph et Schlömann, 1965). Au centre d'un cube, `T = −1/3`.
fn tensor(half: DVec3, x: DVec3) -> [DVec3; 3] {
    let distance = x.length();
    if distance > FAR * 2.0 * half.length() {
        let volume = 8.0 * half.x * half.y * half.z;
        let n = x / distance;
        let scale = volume / (4.0 * PI * distance.powi(3));
        return [DVec3::X, DVec3::Y, DVec3::Z].map(|axis| scale * (3.0 * n * n.dot(axis) - axis));
    }
    let mut straight = [0.0; 3];
    let mut crossed = [0.0; 3];
    for corner in 0..8 {
        let s = [0, 1, 2].map(|a| if corner >> a & 1 == 0 { -1.0 } else { 1.0 });
        let sign = s[0] * s[1] * s[2];
        let y = [0, 1, 2].map(|a| x[a] - s[a] * half[a]);
        let r = (y[0] * y[0] + y[1] * y[1] + y[2] * y[2]).sqrt();
        for a in 0..3 {
            let (b, c) = ((a + 1) % 3, (a + 2) % 3);
            let out = if y[a] < 0.0 {
                y[a].min(-1e-12)
            } else {
                y[a].max(1e-12)
            };
            straight[a] += sign * (y[b] * y[c] / (out * r.max(1e-12))).atan();
            // `ln(r + y)`, écrit sans soustraction quand `y` est négatif.
            let side = (y[b] * y[b] + y[c] * y[c]).max(1e-18);
            let sum = if y[a] >= 0.0 {
                (r + y[a]).max(1e-9)
            } else {
                side / (r - y[a])
            };
            crossed[a] -= sign * sum.ln();
        }
    }
    let [d, c] = [straight, crossed].map(|t| t.map(|v| v / (4.0 * PI)));
    [
        DVec3::new(d[0], c[2], c[1]),
        DVec3::new(c[2], d[1], c[0]),
        DVec3::new(c[1], c[0], d[2]),
    ]
}

impl Slab {
    /// Champ `H` (A/m) que ses faces créent au point `x` du monde, dedans ou dehors.
    pub fn field(&self, x: DVec3) -> DVec3 {
        let rows = tensor(self.half, self.turn.inverse() * (x - self.center));
        self.turn * DVec3::from_array(rows.map(|row| row.dot(self.magnetization)))
    }

    /// Vrai si `x` est dans le bloc.
    pub fn holds(&self, x: DVec3) -> bool {
        (self.turn.inverse() * (x - self.center))
            .abs()
            .cmplt(self.half)
            .all()
    }

    /// Induction `B` (T) au point `x` : `µ₀ H`, plus `µ₀ M` dans la matière.
    pub fn induction(&self, x: DVec3) -> DVec3 {
        let inside = if self.holds(x) {
            self.turn * self.magnetization
        } else {
            DVec3::ZERO
        };
        MU_0 * (self.field(x) + inside)
    }

    /// Potentiel vecteur (T·m) au point `x`, le bloc étant vu comme un dipôle dont le champ est
    /// adouci dans la boule de même volume.
    pub fn potential(&self, x: DVec3) -> DVec3 {
        let to = x - self.center;
        let volume = 8.0 * self.half.x * self.half.y * self.half.z;
        let r = to.length().max((3.0 * volume / (4.0 * PI)).cbrt());
        MU_0 / (4.0 * PI) * self.moment().cross(to) / r.powi(3)
    }

    /// Moment magnétique, dans le monde, en A·m².
    pub fn moment(&self) -> DVec3 {
        self.turn * self.magnetization * (8.0 * self.half.x * self.half.y * self.half.z)
    }

    /// Appelle `take` pour chaque charge magnétique de ses faces, avec sa place et sa valeur
    /// (A·m), `points` par côté de face : 1, 3 ou 6 (points de Gauss).
    fn charges(&self, points: usize, mut take: impl FnMut(DVec3, f64)) {
        const THREE: [(f64, f64); 3] = [
            (-0.774_596_669_241_483_4, 5.0 / 18.0),
            (0.0, 8.0 / 18.0),
            (0.774_596_669_241_483_4, 5.0 / 18.0),
        ];
        // Place et poids du point `k` d'un côté qui va de −1 à 1.
        let node = |k: usize| match points {
            1 => (0.0, 1.0),
            3 => THREE[k],
            _ => {
                let (x, w) = THREE[k % 3];
                (0.5 * x + if k < 3 { -0.5 } else { 0.5 }, 0.5 * w)
            }
        };
        for a in 0..3 {
            let (b, c) = ((a + 1) % 3, (a + 2) % 3);
            let whole = self.magnetization[a] * 4.0 * self.half[b] * self.half[c];
            if whole == 0.0 {
                continue;
            }
            for i in 0..points * points {
                let ((u, wu), (v, wv)) = (node(i / points), node(i % points));
                for side in [-1.0, 1.0] {
                    let mut at = DVec3::ZERO;
                    at[a] = side * self.half[a];
                    at[b] = u * self.half[b];
                    at[c] = v * self.half[c];
                    take(self.center + self.turn * at, side * whole * wu * wv);
                }
            }
        }
    }

    /// `x`, ou le point juste au-dehors de la face la plus proche s'il est dans le bloc.
    fn outside(&self, x: DVec3) -> DVec3 {
        let mut local = self.turn.inverse() * (x - self.center);
        let depth = self.half - local.abs();
        if depth.min_element() < 0.0 {
            return x;
        }
        let a = (0..3)
            .min_by(|a, b| depth[*a].total_cmp(&depth[*b]))
            .unwrap_or(0);
        local[a] = (self.half[a] + 1e-6).copysign(local[a]);
        self.center + self.turn * local
    }
}

/// Part de leur distance dont deux blocs peuvent bouger sans que leur influence soit refaite.
const STILL: f64 = 1e-3;

/// L'influence d'un bloc sur un autre, et la disposition où elle a été calculée.
#[derive(Debug, Clone, Copy, Default)]
struct Coupling {
    half: DVec3,
    place: DVec3,
    rows: [DVec3; 3],
}

/// Les influences déjà calculées entre blocs doux ([`magnetize`]).
#[derive(Debug, Default)]
pub struct Couplings {
    all: Vec<Coupling>,
    /// Qui se partage le calcul des nouvelles ; un seul fil sinon.
    compute: Option<Compute>,
}

impl Couplings {
    /// Partage le calcul des influences entre les fils de `compute`.
    pub fn share(&mut self, compute: Compute) {
        self.compute = Some(compute);
    }
}

/// Blocs doux à partir desquels plusieurs fils calculent leurs influences.
const MANY: usize = 24;

/// Aimante les blocs doux, dans le champ des autres et dans `applied` (`H` en A/m, un par
/// bloc), en partant de leur aimantation présente. Rend le plus grand changement du dernier
/// tour, rapporté à la saturation.
///
/// Chaque bloc a l'aimantation uniforme du champ en son centre (méthode des moments) :
/// `M = χ (H − h)`, `H` comprenant le champ de ses propres faces, et `|M|` borné par la saturation.
/// `h` est le champ que retiennent les défauts de la matière, `|h| ≤ Hc` : tant qu'il suffit,
/// l'aimantation ne change pas, comme un objet que retient un frottement (Bergqvist, 1997).
///
/// `known` garde d'un appel à l'autre l'influence des blocs qui n'ont presque pas bougé l'un par
/// rapport à l'autre : le plus long du calcul.
pub fn magnetize(
    slabs: &mut [Slab],
    applied: &[DVec3],
    rounds: usize,
    known: &mut Couplings,
) -> f64 {
    let soft: Vec<usize> = (0..slabs.len())
        .filter(|&i| slabs[i].soft.is_some())
        .collect();
    // Champ des aimants, qui ne change pas, puis influence de chaque bloc doux sur les autres.
    let fixed: Vec<DVec3> = (soft.iter())
        .map(|&i| {
            let x = slabs[i].center;
            let hard = slabs.iter().filter(|slab| slab.soft.is_none());
            applied[i] + hard.map(|slab| slab.field(x)).sum::<DVec3>()
        })
        .collect();
    let n = soft.len();
    known.all.resize(n * n, Coupling::default());
    let blocks: &[Slab] = slabs;
    let refresh = |k: usize, line: &mut [Coupling]| {
        let mine = &blocks[soft[k]];
        for (coupling, &j) in line.iter_mut().zip(&soft) {
            // Du repère de `j` à celui de `i`.
            let other = &blocks[j];
            let back = other.turn.inverse();
            let place = back * (mine.center - other.center);
            if coupling.half.distance_squared(other.half) > 1e-12
                || coupling.place.distance_squared(place) > (STILL * place.length()).powi(2)
            {
                *coupling = Coupling {
                    half: other.half,
                    place,
                    rows: tensor(other.half, place),
                };
            }
        }
    };
    let mut lines: Vec<&mut [Coupling]> = known.all.chunks_mut(n.max(1)).collect();
    match &known.compute {
        Some(compute) => {
            compute.for_each_mut_from(MANY, &mut lines, |k, line| refresh(k, line));
        }
        None => (lines.iter_mut().enumerate()).for_each(|(k, line)| refresh(k, line)),
    }
    let mut rows = Vec::with_capacity(n * n);
    for (line, &i) in known.all.chunks(n.max(1)).zip(&soft) {
        for (coupling, &j) in line.iter().zip(&soft) {
            let turn = slabs[i].turn.inverse() * slabs[j].turn;
            // `T` est symétrique : ses lignes sont aussi ses colonnes.
            rows.push(coupling.rows.map(|column| turn * column));
        }
    }
    let before: Vec<DVec3> = soft.iter().map(|&i| slabs[i].magnetization).collect();
    let mut change = 0.0f64;
    for _ in 0..rounds {
        change = 0.0;
        for (k, &i) in soft.iter().enumerate() {
            let mut h = slabs[i].turn.inverse() * fixed[k];
            for (l, &j) in soft.iter().enumerate().filter(|(l, _)| *l != k) {
                let [x, y, z] = rows[k * soft.len() + l];
                let m = slabs[j].magnetization;
                h += x * m.x + y * m.y + z * m.z;
            }
            // Son propre champ, diagonal en son centre, passe de l'autre côté.
            let own = rows[k * soft.len() + k];
            let stiff = DVec3::from_array([0, 1, 2].map(|a| 1.0 / SUSCEPTIBILITY - own[a][a]));
            // Ce qu'il faudrait retenir pour que rien ne change.
            let held = h - stiff * before[k];
            let mut m = if held.length() <= slabs[i].coercivity {
                before[k]
            } else {
                (h - held.clamp_length_max(slabs[i].coercivity)) / stiff
            };
            let most = slabs[i].soft.unwrap_or(0.0);
            m = m.clamp_length_max(most);
            change = change.max((m - slabs[i].magnetization).length() / most.max(1.0));
            slabs[i].magnetization = m;
        }
        if change < 1e-4 {
            break;
        }
    }
    change
}

/// Ce que répond du fer à un petit champ de plus, autour de son aimantation présente : un bloc
/// saturé ne répond plus.
#[derive(Debug, Clone)]
pub struct Response {
    /// Blocs qui répondent, et leur orientation.
    free: Vec<(usize, DQuat)>,
    count: usize,
    /// Matrice décomposée (LU, pivots partiels), trois lignes par bloc.
    lower_upper: Vec<f64>,
    pivots: Vec<usize>,
}

impl Response {
    /// `M/χ − T M = H` pour tous les blocs à la fois.
    pub fn new(slabs: &[Slab]) -> Self {
        let free: Vec<(usize, DQuat)> = (slabs.iter().enumerate())
            .filter(|(_, slab)| {
                (slab.soft).is_some_and(|most| slab.magnetization.length() < 0.99 * most)
            })
            .map(|(i, slab)| (i, slab.turn))
            .collect();
        let n = 3 * free.len();
        let mut a = vec![0.0; n * n];
        for (k, (i, turn)) in free.iter().enumerate() {
            for (l, (j, other)) in free.iter().enumerate() {
                let back = other.inverse();
                let columns = tensor(slabs[*j].half, back * (slabs[*i].center - slabs[*j].center));
                for (c, column) in columns.into_iter().enumerate() {
                    let column = turn.inverse() * (*other * column);
                    for r in 0..3 {
                        let own = if k == l && r == c {
                            1.0 / SUSCEPTIBILITY
                        } else {
                            0.0
                        };
                        a[(3 * k + r) * n + 3 * l + c] = own - column[r];
                    }
                }
            }
        }
        let mut pivots = Vec::with_capacity(n);
        for k in 0..n {
            let best = (k..n)
                .max_by(|&i, &j| a[i * n + k].abs().total_cmp(&a[j * n + k].abs()))
                .unwrap_or(k);
            pivots.push(best);
            if best != k {
                for c in 0..n {
                    a.swap(k * n + c, best * n + c);
                }
            }
            let (top, below) = a.split_at_mut((k + 1) * n);
            let line = &top[k * n..];
            for row in below.chunks_mut(n) {
                let share = row[k] / line[k];
                row[k] = share;
                for (x, y) in row[k + 1..].iter_mut().zip(&line[k + 1..]) {
                    *x -= share * y;
                }
            }
        }
        Self {
            free,
            count: slabs.len(),
            lower_upper: a,
            pivots,
        }
    }

    /// Aimantation (A/m, dans le repère de chaque bloc) due au champ `applied` (A/m, dans le
    /// monde, un par bloc).
    pub fn of(&self, applied: &[DVec3]) -> Vec<DVec3> {
        let n = 3 * self.free.len();
        let mut x: Vec<f64> = (self.free.iter())
            .flat_map(|(i, turn)| (turn.inverse() * applied[*i]).to_array())
            .collect();
        for (k, &pivot) in self.pivots.iter().enumerate() {
            x.swap(k, pivot);
        }
        for i in 0..n {
            let row = &self.lower_upper[i * n..i * n + i];
            x[i] -= row.iter().zip(&x).map(|(a, x)| a * x).sum::<f64>();
        }
        for i in (0..n).rev() {
            let row = &self.lower_upper[i * n..(i + 1) * n];
            let sum: f64 = row[i + 1..]
                .iter()
                .zip(&x[i + 1..])
                .map(|(a, x)| a * x)
                .sum();
            x[i] = (x[i] - sum) / row[i];
        }
        let mut found = vec![DVec3::ZERO; self.count];
        for (m, (i, _)) in x.chunks(3).zip(&self.free) {
            found[*i] = DVec3::from_slice(m);
        }
        found
    }
}

/// Force (N) des blocs `b` sur les blocs `a`, et son moment autour de l'origine (N·m).
///
/// Les charges d'un côté sont prises dans le champ exact de l'autre ; `b` reçoit l'opposé, aux
/// mêmes points : quantité de mouvement et moment cinétique sont conservés.
///
/// Un moteur de contact laisse deux pièces collées se recouvrir un peu. Le champ change de sens en
/// passant une face : un point rentré dans l'autre bloc est ramené à sa surface.
pub fn pull(a: &[Slab], b: &[Slab]) -> [DVec3; 2] {
    let mut total = [DVec3::ZERO; 2];
    for one in a {
        for other in b {
            let reach = one.half.length() + other.half.length();
            let gap = one.center.distance(other.center) / reach;
            // Le plus petit donne ses charges : le champ de l'autre y varie le moins.
            let swapped = one.half.length() > other.half.length();
            let (small, large, sign) = if swapped {
                (other, one, -1.0)
            } else {
                (one, other, 1.0)
            };
            // Plus de points là où le champ varie : près d'un aimant.
            let points = match (one.soft.is_some(), other.soft.is_some()) {
                (false, false) if gap < 1.5 => 6,
                (true, true) => 1,
                _ if gap < 3.0 => 3,
                _ => 1,
            };
            small.charges(points, |x, charge| {
                let force = sign * MU_0 * charge * large.field(large.outside(x));
                total[0] += force;
                total[1] += x.cross(force);
            });
        }
    }
    total
}

/// Induction (T) en `x` d'un courant `current` (A) allant droit de `from` à `to`, dans un
/// conducteur de rayon `radius` (m) où le courant est réparti (Biot et Savart).
pub fn current_field(from: DVec3, to: DVec3, current: f64, x: DVec3, radius: f64) -> DVec3 {
    let length = from.distance(to);
    if length == 0.0 {
        return DVec3::ZERO;
    }
    let along = (to - from) / length;
    let [a, b] = [x - from, x - to];
    let out = a.reject_from(along);
    let d = out.length();
    let ends = a.dot(along) / a.length().max(1e-12) - b.dot(along) / b.length().max(1e-12);
    // Dans le conducteur, seul compte le courant plus près de l'axe : le champ y croît avec `d`.
    let d2 = (d * d).max(radius * radius).max(1e-18);
    MU_0 * current / (4.0 * PI) * ends / d2 * along.cross(out)
}
